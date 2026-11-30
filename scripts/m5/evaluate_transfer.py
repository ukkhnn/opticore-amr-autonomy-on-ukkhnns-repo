"""Evaluate warehouse development actors on persistent-pose M5 routes and frozen M4 controls."""
from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys

import numpy as np

from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.envs.grid_map import named_map
from amr_lite.envs.m3_variation import measured_variation
from amr_lite.envs.m3_warehouse import DynamicsProfile, M3WarehouseEnv, _ScanGeometry, _TICK
from amr_lite.experiments.manifest import REPOSITORY_ROOT, sha256_file
from amr_lite.planning.astar import astar

sys.path.insert(0, str(REPOSITORY_ROOT / "experiments/m5"))
sys.path.insert(0, str(REPOSITORY_ROOT / "scripts/m4"))
from run_batch import GOAL_TOLERANCE_M
from run_single import scenario, stopped_sample
from evaluate import PRIMARY, PROFILE_SEED, SENSOR_SEEDS, conditions, run_episode

CASES = ("baseline", "blockage", "sequence", "transport")


def capped(command):
    return max(0., min(command[0], .45)), max(-.6, min(command[1], .6))


class TransferEnv(M3WarehouseEnv):
    """Train-geometry Lite probe with a shared robot, drive and sensor clock across waypoints."""

    def _configure_mission(self, name):
        if name not in CASES:
            raise ValueError(f"unknown development case {name}")
        self.case = scenario(name, cycles=2)
        self.grid = named_map("opticore_warehouse")
        self.geometry = _ScanGeometry(self.grid, self.case["actor"])
        self.start = self.grid.to_lite(*self.case["start"])
        self.goals = [self.grid.to_lite(*goal) for goal in self.case["goals"]]
        # Lite has exact odometry; the stricter operational stopping radius is
        # distinct from the independent physical arrival acceptance below.
        self.config["goal_tolerance"] = .10

    def _start_leg(self, start, index, clock):
        self.leg_index = index
        self.leg_started = clock
        self.timeout = clock + self.case["timeout_sec"]
        self.goal = self.goals[index]
        self.path = astar(self.grid, start, self.goal, self.config["grid_resolution"],
                          self.radius + self.config["obstacle_inflation"], self.config["astar_clearance"])
        if len(self.path) < 2:
            raise RuntimeError(f"could not plan {self.mission_id} leg {index + 1}")
        self.nearest_goal = math.dist(start, self.goal)

    def reset(self, *, seed=None, options=None):
        self.legs = []
        self.events = {}
        self.dwell_since = None
        self.release_pose = None
        self._start_leg(self.start, 0, 0.)
        return super().reset(seed=seed, options=options)

    def _advance(self, command, end):
        # M5 operational caps follow the scan shield and precede the drive. Capping
        # the delayed command here gives the same queue semantics for fixed caps.
        return super()._advance(capped(command), end)

    def _blockage_events(self, info):
        t = info["elapsed"]
        release = self.case["actor"]["remove_at"]
        cmd = info["command"]
        v, w = info["velocity"]
        x, y, _ = info["pose_lite"]
        moving = cmd[0] > .02 and v >= .03
        if t < release - 1e-9:
            if moving:
                self.events.setdefault("moving_before_obstacle", t)
            stopped = stopped_sample(t, {"cmd": cmd, "cmd_stamp": t, "motion_stamp": t,
                                          "speed": abs(v), "yaw_rate": w})
            if stopped and "moving_before_obstacle" in self.events:
                if self.dwell_since is None:
                    self.dwell_since = t
                if t - self.dwell_since >= .4 - 1e-9:
                    self.events.setdefault("stopped_before_release", t)
            else:
                self.dwell_since = None
        elif self.release_pose is None:
            if self.geometry.box is None:
                self.events["actor_removed"] = t
                self.release_pose = x, y
        elif moving and math.dist(self.release_pose, (x, y)) >= .25:
            self.events.setdefault("advanced_after_release", t)

    def step(self, action):
        obs, reward, terminated, truncated, info = super().step(action)
        if info["disposition"] == "invalid":
            return obs, reward, terminated, truncated, info
        info["command"] = capped(info["command"])
        info["applied_command"] = capped(info["applied_command"])
        if self.mission_id == "blockage":
            self._blockage_events(info)
        self.nearest_goal = min(self.nearest_goal, info["goal_error"])
        if not (terminated or truncated):
            return obs, reward, terminated, truncated, info
        self.legs.append({
            "goal_map": self.case["goals"][self.leg_index], "outcome": info["disposition"],
            "elapsed_s": info["elapsed"] - self.leg_started, "goal_error_m": info["goal_error"],
            "nearest_goal_m": self.nearest_goal, "arrival_pose_lite": list(info["pose_lite"]),
        })
        if info["disposition"] != "success" or self.leg_index + 1 == len(self.goals):
            return obs, reward, terminated, truncated, info

        # A new destination clears scan history and the safety tracker on ROS.
        # Keep heading, live drive state, clock, RNG, and physical scan cadence.
        next_goal_stamp = self.steps * _TICK
        self.io.reset()
        self.tracker.reset()
        while len(self.io.frames) < self.io.frames.maxlen:
            self.steps += 1
            self._delay.append((0., 0.))
            if self._advance(self._delay.popleft(), self.warmup + self.steps * _TICK):
                info.update(disposition="collision", phase="goal_transition")
                return obs, reward, True, False, info
        self._start_leg(self._pose()[:2], self.leg_index + 1, next_goal_stamp)
        sample = self.io.observe(self.clock, self.clock, self.robot, self.path)
        if sample.fault:
            return self._invalid(sample.fault)
        self.last_observation, self.last_stamps = sample.tensor, sample.stamps
        self.remaining = self._remaining_distance(sample.path)
        self.done = False
        return sample.tensor.copy(), reward, False, False, self._info(disposition="running", new_goal=True)


def run_trial(policy, case, sensor_seed, dynamics=None):
    env = TransferEnv(case, dynamics)
    try:
        obs, _ = env.reset(seed=sensor_seed)
        while True:
            obs, _, terminated, truncated, info = env.step(policy.predict(obs))
            if terminated or truncated:
                break
        events = {"moving_before_obstacle", "stopped_before_release", "actor_removed", "advanced_after_release"}
        arrived = (info["disposition"] == "success" and len(env.legs) == len(env.goals)
                   and all(leg["goal_error_m"] <= GOAL_TOLERANCE_M for leg in env.legs))
        passed = arrived and (case != "blockage" or events <= env.events.keys())
        return {"case": case, "sensor_seed": sensor_seed, "passed": passed, "outcome": info["disposition"],
                "elapsed_s": env.elapsed, "min_clearance_m": env.min_clearance, "fault": info.get("fault"),
                "events": env.events, "legs": env.legs}
    finally:
        env.close()


def evaluate(bundle, suite, cases_to_run, sensor_seeds):
    policy = PolicyRuntime.load(bundle)
    if policy.mode != "direct":
        raise ValueError("expected a direct actor")
    profiles = {"nominal": DynamicsProfile(), "measured": measured_variation(np.random.default_rng(PROFILE_SEED))}
    result = {"scope": "Lite development", "suite": suite, "started_at_utc": datetime.now(timezone.utc).isoformat(),
              "bundle_sha256": sha256_file(bundle / "bundle.json"), "training_seed": policy.manifest["provenance"]["seed"],
              "profiles": {name: asdict(profile) for name, profile in profiles.items()},
              "evaluator_sha256": sha256_file(Path(__file__)), "rows": []}
    if suite == "transfer":
        for case in cases_to_run:
            for seed in sensor_seeds:
                for name, profile in profiles.items():
                    result["rows"].append({"profile": name, **run_trial(policy, case, seed, profile)})
    else:
        missions = json.loads((REPOSITORY_ROOT / "experiments/m2/missions.json").read_text())["missions"]
        release = {m["id"]: (m["actor"] or {}).get("remove_at") for m in missions if m["id"] in PRIMARY}
        for mission, seed, name in conditions("primary"):
            episode = run_episode(policy, mission, seed, profiles[name], True, release[mission])
            result["rows"].append({"profile": name, **episode})
    result["finished_at_utc"] = datetime.now(timezone.utc).isoformat()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--suite", choices=("transfer", "m4-primary"), default="transfer")
    parser.add_argument("--cases", choices=CASES, nargs="+", default=CASES)
    parser.add_argument("--sensor-seeds", type=int, nargs="+", default=SENSOR_SEEDS)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists():
        parser.error(f"output already exists: {args.out}")
    result = evaluate(args.bundle, args.suite, args.cases, args.sensor_seeds)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
