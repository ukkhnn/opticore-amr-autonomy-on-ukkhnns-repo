"""Compare head-on motion on the two original Lite development routes.

From the repository root with the Lite and rosbags dependencies installed:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/probe_headon_motion.py \
    --baseline b4a6d24 --candidate 5cdd27a --out /tmp/headon-comparison.json
"""
import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

import numpy as np

from probe_route_guidance import (BUNDLE, GUIDANCE, ROOT, SELECTION, OperationalTrainEnv, RouteGuidance,
                                  SelectionEnv, run_guided_episode)
from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.envs.m3_warehouse import DynamicsProfile, _ScanGeometry
from amr_lite.experiments.manifest import sha256_file
from replay_forklift_replan import load_controller


@dataclass(frozen=True)
class Condition:
    seed: int
    profile: str = "nominal"
    start_cross_m: float = 0.
    start_yaw_offset_deg: float = 0.
    actor_start_cross_m: float = 0.
    actor_course_deg: float = 0.
    actor_speed_factor: float = 1.


CONDITIONS = {
    "original-871": Condition(871), "original-1904": Condition(1904),
    "left-offset": Condition(871, "measured", .32, 10), "right-offset": Condition(871, "measured", -.32, -10),
    "closing-left": Condition(1904, "measured", -.24, 8, .75, -5, 1.18),
    "closing-right": Condition(1904, "measured", .24, -8, -.75, 5, 1.18),
    "diagonal-left": Condition(871, "measured", .20, -10, 1.5, -9, .88),
    "diagonal-right": Condition(871, "measured", -.20, 10, -1.5, 9, .88),
}


def environment(mission, case, profile, protocol):
    env = (OperationalTrainEnv(mission, profile) if mission == "train-headon"
           else SelectionEnv(mission, profile, protocol))
    axis = np.asarray(env.goal) - env.start
    axis /= np.linalg.norm(axis)
    normal = np.array([-axis[1], axis[0]])
    env.start = tuple(np.asarray(env.start) + case.start_cross_m * normal)
    env.start_yaw += math.radians(case.start_yaw_offset_deg)
    if case.actor_start_cross_m or case.actor_course_deg or case.actor_speed_factor != 1.:
        actor = env.geometry.actor
        original = actor["knots"]
        origin = original[0][1:]
        motion_start = original[1][0]
        knots = []
        for stamp, x, y in original:
            distance = math.dist((x, y), origin)
            shift = case.actor_start_cross_m + distance * math.tan(math.radians(case.actor_course_deg))
            xy = np.array([x, y]) + shift * normal
            t = stamp if stamp <= motion_start else motion_start + (stamp - motion_start) / case.actor_speed_factor
            knots.append([t, *xy])
        env.geometry = _ScanGeometry(env.geometry.grid, {**actor, "knots": knots})
    return env, axis


class Measurements:
    def __init__(self, start, axis):
        self.start, self.axis = np.asarray(start), axis
        self.last_elapsed = 0.
        self.first_15m = None
        self.minimum_actor = math.inf
        self.closest_actor_cross = None
        self.max_xte = 0.
        self.active_max_xte = None
        self.active_ticks = 0

    def observe(self, before, path_state, env, guidance):
        position = np.array([env.robot.x, env.robot.y])
        previous = np.array([before.x, before.y])
        old_progress = (previous - self.start) @ self.axis
        progress = (position - self.start) @ self.axis
        if self.first_15m is None and old_progress < 15. <= progress:
            fraction = (15. - old_progress) / (progress - old_progress)
            self.first_15m = round(self.last_elapsed + fraction * (env.elapsed - self.last_elapsed), 3)
        self.last_elapsed = env.elapsed
        separation = env.geometry.actor_clearance(*position, env.radius)
        if separation < self.minimum_actor:
            self.minimum_actor = separation
            xmin, ymin, xmax, ymax = env.geometry.box
            centre = np.array([(xmin + xmax) / 2., (ymin + ymax) / 2.])
            normal = np.array([-self.axis[1], self.axis[0]])
            self.closest_actor_cross = round(float((position - centre) @ normal), 4)
        xte = math.dist(previous, path_state.projection)
        self.max_xte = max(self.max_xte, xte)
        oncoming = getattr(guidance, "oncoming", None)
        if oncoming is not None and oncoming.track_id is not None:
            self.active_ticks += 1
            self.active_max_xte = max(self.active_max_xte or 0., xte)


def controller(source):
    if source != "worktree":
        return load_controller(source, with_guidance=True)
    paths = [GUIDANCE, GUIDANCE.with_name("aisle_rejoin.py"), GUIDANCE.with_name("scan_detour.py"),
             GUIDANCE.with_name("crossing_pass.py"), GUIDANCE.with_name("visible_rejoin.py"),
             GUIDANCE.with_name("crossing_link.py"), GUIDANCE.with_name("static_aisle_return.py"),
             GUIDANCE.with_name("passed_aisle.py"), GUIDANCE.with_name("oncoming_band.py")]
    return RouteGuidance, {"revision": "worktree", "source_sha256":
                          {str(p.relative_to(ROOT)): sha256_file(p) for p in paths}}


def compare(baseline, candidate):
    policy = PolicyRuntime.load(BUNDLE)
    protocol = json.loads(SELECTION.read_text())
    profile_source = ROOT / "experiments/m6/return-selection.json"
    profiles = json.loads(profile_source.read_text())["profiles"]
    versions = {"baseline": controller(baseline), "candidate": controller(candidate)}
    counts = {arm: Counter() for arm in versions}
    rows = []
    for mission in ("train-headon", "selection-headon"):
        for name, case in CONDITIONS.items():
            row = {"mission": mission, "condition": name}
            for arm, (cls, _) in versions.items():
                env, axis = environment(mission, case, DynamicsProfile(**profiles[case.profile]), protocol)
                measured = Measurements(env.start, axis)
                result = run_guided_episode(policy, env, cls(), case.seed, measured.observe)
                counts[arm][result["outcome"]] += 1
                row[arm] = {"outcome": result["outcome"], "elapsed_s": round(result["elapsed_s"], 3),
                            "first_15m_s": measured.first_15m, "goal_error_m": round(result["physical_goal_error_m"], 4),
                            "minimum_clearance_m": round(result["minimum_clearance_m"], 4),
                            "minimum_actor_clearance_m": round(measured.minimum_actor, 4),
                            "robot_minus_actor_cross_at_closest_m": measured.closest_actor_cross,
                            "max_path_offset_m": round(measured.max_xte, 4), "tracked_ticks": measured.active_ticks,
                            "max_tracked_path_offset_m": (round(measured.active_max_xte, 4)
                                                          if measured.active_max_xte is not None else None)}
            rows.append(row)
    lite = ROOT / "packages/amr_lite/amr_lite"
    files = [Path(__file__).resolve(), ROOT / "scripts/m6/probe_route_guidance.py",
             ROOT / "scripts/m6/select_candidate.py",
             ROOT / "experiments/m2/missions.json", SELECTION, profile_source, BUNDLE / "weights.npz",
             lite / "envs/m3_warehouse.py", lite / "envs/dynamics.py", lite / "planning/scan_shield.py",
             lite / "sensors/lidar.py", lite / "learning/stamped_io.py"]
    maxima = {}
    for arm in versions:
        tracked = [r[arm]["max_tracked_path_offset_m"] for r in rows if r[arm]["tracked_ticks"]]
        maxima[arm] = {"whole_episode_m": max(r[arm]["max_path_offset_m"] for r in rows),
                       "during_oncoming_tracking_m": max(tracked, default=None)}
    return {"scope": "Closed-loop Lite with exact odometry, a circular robot footprint and a fixed A* route. "
                     "Original cases use the registered development actors. Stress cases change the robot and actor "
                     "approaches on the same train and selection routes.",
            "method": "The shared actor, LiDAR, shield and drive model run in closed loop. Lateral offsets are positive "
                      "to the left of robot travel. Actor course is lateral displacement per metre of original actor "
                      "travel. First 15 m is elapsed time at the first forward axial crossing from launch. "
                      "Path offsets and actor clearance are measured at 20 Hz. Overall clearance uses 100 Hz physics. "
                      "Tracked ticks count the oncoming controller's retained track. Null denotes no observation.",
            "controllers": {arm: data for arm, (_, data) in versions.items()},
            "inputs_sha256": {str(p.relative_to(ROOT)): sha256_file(p) for p in files},
            "profiles": profiles, "conditions": {name: asdict(c) for name, c in CONDITIONS.items()},
            "outcomes": counts, "maximum_path_offsets": maxima,
            "conditions_with_identical_reported_measurements": sum(r["baseline"] == r["candidate"] for r in rows),
            "trials": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", required=True, help="Git controller revision or worktree")
    parser.add_argument("--candidate", required=True, help="Git controller revision or worktree")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    report = compare(args.baseline, args.candidate)
    with args.out.open("x") as f:
        f.write(json.dumps(report, indent=2, allow_nan=False) + "\n")
