"""Exercise the scan-guided operational candidate on known train and selection geometry."""
import argparse
from collections import Counter
import hashlib
import inspect
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "integrations/ros2/amr_learned_planner"))

from amr_learned_planner.core.route_guidance import RouteGuidance
from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.envs.m3_warehouse import DynamicsProfile, M3WarehouseEnv
from amr_lite.learning.action import normalize_command
from amr_lite.learning.stamped_io import StampedPolicyIO
from amr_lite.planning.scan_shield import transform_points
from amr_lite.sensors.lidar import scan_points
from select_candidate import SelectionEnv

BUNDLE = ROOT / "experiments/m6/models/return-bc-passing-v2/7/bundle"
SELECTION = ROOT / "experiments/m6/selection-protocol.json"
GUIDANCE = ROOT / "integrations/ros2/amr_learned_planner/amr_learned_planner/core/route_guidance.py"
FAMILIES = ("headon", "blockage", "static", "crossing")


class GuidanceInputs(StampedPolicyIO):
    """Keep the same LiDAR acquisition for the longer passing horizon and the original actor."""
    def __init__(self, navigation_range=RouteGuidance.scan_range):
        super().__init__()
        self.navigation_range = navigation_range

    def ingest_scan(self, namespace, frame, stamp, ranges, angle_min, angle_increment, range_min, range_max):
        accepted = super().ingest_scan(namespace, frame, stamp, ranges, angle_min, angle_increment, range_min, range_max)
        if accepted:
            mount = self.raw_scan
            self.navigation_points = scan_points(
                ranges, angle_min, angle_increment, range_min, range_max,
                mount_x=mount.mount_x, mount_y=mount.mount_y, mount_yaw=mount.mount_yaw,
                max_distance=self.navigation_range)
            values = np.asarray(ranges)
            self.coverage = (angle_min + np.arange(len(values)) * angle_increment + mount.mount_yaw,
                             np.isposinf(values) | ((range_min <= values) & (values <= range_max)))
            self.beam_depths = np.minimum(values, min(range_max, self.navigation_range))
            self.navigation_stamp = stamp
        return accepted


class OperationalTrainEnv(M3WarehouseEnv):
    def _advance(self, command, end):
        v, w = command
        return super()._advance((max(0., min(.45, v)), max(-.6, min(.6, w))), end)


def run(runtime, mission, seed, selection):
    if mission.startswith("train-"):
        env = OperationalTrainEnv(mission)
    else:
        env = SelectionEnv(mission, DynamicsProfile(), selection)
    return run_guided_episode(runtime, env, RouteGuidance(), seed)


def run_guided_episode(runtime, env, guidance, seed, observe_step=None):
    env.config["goal_tolerance"] = .10
    env.io = GuidanceInputs(guidance.scan_range)
    stamped = "scan_stamp" in inspect.signature(guidance.target).parameters
    route_parameters = inspect.signature(guidance.select_corridor).parameters
    modes = Counter()
    try:
        obs, _ = env.reset(seed=seed)
        while True:
            points = transform_points(env.io.navigation_points, env.scan_pose, env._pose())
            angles, valid = env.io.coverage
            coverage = angles + env.scan_pose[2] - env.robot.theta, valid
            straight = guidance.straight_corridor(env.path, env.goal)
            route_stamp = {"scan_stamp": env.io.navigation_stamp} if "scan_stamp" in route_parameters else {}
            if "path_revision" in route_parameters:
                route_stamp["path_revision"] = 1
            path = guidance.select_corridor(env.clock, env.robot, env.path, env.path if straight else None,
                                            points, coverage, **route_stamp)
            mount = env.io.raw_scan
            sensor_origin = transform_points(np.array([[mount.mount_x, mount.mount_y]]), env.scan_pose, env._pose())[0]
            coverage = (*coverage, sensor_origin, env.io.beam_depths)
            path = guidance.detour.select(env.clock, env.robot, path, env.goal, points, coverage,
                                          allow_entry=not guidance.retained, path_revision=1,
                                          scan_stamp=env.io.navigation_stamp)
            sample = env.io.observe(env.clock, env.clock, env.robot, path)
            # Represent the actual acquisition and control stamps at ROS nanosecond precision.
            scan_timing = {"scan_stamp": round(env.io.navigation_stamp, 9)} if stamped else {}
            now = round(env.clock, 9)
            previous = env.robot
            plan = None
            if hasattr(guidance, "prepare"):
                plan = guidance.prepare(now, previous, path, sample.path, env.goal, points, coverage=coverage,
                                        **scan_timing)
                policy_path = getattr(plan, "policy_path", None)
                if policy_path is not None:
                    sample = env.io.observe(env.clock, env.clock, previous, policy_path)
            proposal = env.io.actuate(runtime.predict(sample.tensor), previous)
            if proposal.fault:
                raise RuntimeError(proposal.fault)
            if plan is not None:
                v, w = guidance.command(plan, proposal.target)
            else:
                v, w = guidance.target(now, previous, path, sample.path, env.goal, points, proposal.target,
                                       coverage=coverage, **scan_timing)
            modes[guidance.mode] += 1
            obs, _, done, timeout, info = env.step(normalize_command(v, w, 1.5, 1.5))
            if observe_step is not None:
                observe_step(previous, sample.path, env, guidance)
            if done or timeout:
                return {"mission": env.mission_id, "sensor_seed": seed, "outcome": info["disposition"],
                        "elapsed_s": info["elapsed"], "physical_goal_error_m": info["goal_error"],
                        "minimum_clearance_m": info["min_clearance"], "guide_mode_ticks": dict(modes)}
    finally:
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensor-seed", type=int, default=871)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    runtime = PolicyRuntime.load(BUNDLE)
    selection = json.loads(SELECTION.read_text())
    missions = [f"{split}-{family}" for split in ("train", "selection") for family in FAMILIES]
    rows = [run(runtime, m, args.sensor_seed, selection) for m in missions]
    report = {"scope": "Lite development only, exact odometry, known training and selection routes",
              "sensor_seed": args.sensor_seed, "goal_tolerance_m": .10, "linear_cap_m_s": .45,
              "beam_depth_horizon_m": RouteGuidance.scan_range, "global_route_revisions": 1,
              "angular_cap_rad_s": .60, "source_sha256": hashlib.sha256(GUIDANCE.read_bytes()).hexdigest(),
              "visible_rejoin_sha256": hashlib.sha256(GUIDANCE.with_name("visible_rejoin.py").read_bytes()).hexdigest(),
              "crossing_link_sha256": hashlib.sha256(GUIDANCE.with_name("crossing_link.py").read_bytes()).hexdigest(),
              "static_aisle_return_sha256": hashlib.sha256(GUIDANCE.with_name("static_aisle_return.py").read_bytes()).hexdigest(),
              "crossing_pass_sha256": hashlib.sha256(GUIDANCE.with_name("crossing_pass.py").read_bytes()).hexdigest(),
              "detour_sha256": hashlib.sha256(GUIDANCE.with_name("scan_detour.py").read_bytes()).hexdigest(),
              "aisle_rejoin_sha256": hashlib.sha256(GUIDANCE.with_name("aisle_rejoin.py").read_bytes()).hexdigest(),
              "weights_sha256": hashlib.sha256((BUNDLE / "weights.npz").read_bytes()).hexdigest(),
              "trials": rows}
    encoded = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.out:
        with args.out.open("x") as out:
            out.write(encoded)
    else:
        print(encoded, end="")


if __name__ == "__main__":
    main()
