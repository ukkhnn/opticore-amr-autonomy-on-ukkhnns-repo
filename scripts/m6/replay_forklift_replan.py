"""Replay two frozen local bypass controllers on six original selection-static recordings.

Run from the repository with rosbags 0.10.11 installed:
    python scripts/m6/replay_forklift_replan.py --out NEW.json
"""
import argparse
from bisect import bisect_left
from collections import defaultdict
from copy import deepcopy
from dataclasses import dataclass, replace
import hashlib
import importlib.util
from importlib.metadata import version
from itertools import groupby
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/m5"))
from replay_localization import insert, interpolate, planar, seconds, sha256_file
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.scan_shield import transform_points
from amr_lite.sensors.lidar import RawLidarSpec, scan_points

SESSIONS = ("live-EnMHU9lI", "live-QJ0vWdeP", "live-OhnWnhvL", "live-DcC4TKMb", "live-RSU6ZMa5", "live-X9rU09gi")
REPEAT = SESSIONS[0]
CORE = "integrations/ros2/amr_learned_planner/amr_learned_planner/core"
CONDITIONS = ("measured", "negative_calibration_offset", "positive_calibration_offset", "blind")


def frozen_modules(revision, *, with_guidance=False):
    """Import the detour and its matching aisle geometry from the same Git revision."""
    revision = subprocess.check_output(["git", "rev-parse", revision + "^{commit}"], cwd=ROOT, text=True).strip()
    modules, sources = {}, {}
    with TemporaryDirectory() as temporary:
        names = ["aisle_rejoin", "scan_detour"]
        if with_guidance:
            optional = ("crossing_pass", "visible_rejoin", "crossing_link", "static_aisle_return", "passed_aisle", "oncoming_band")
            paths = [f"{CORE}/{name}.py" for name in optional]
            files = subprocess.check_output(["git", "ls-tree", "--name-only", revision, "--", *paths],
                                            cwd=ROOT, text=True).splitlines()
            present = [name for name, path in zip(optional, paths) if path in files]
            names.extend(("visible_rejoin", "crossing_link", "crossing_pass") if "crossing_link" in present else present)
            if "static_aisle_return" in present:
                names.append("static_aisle_return")
            if "passed_aisle" in present:
                names.append("passed_aisle")
            if "oncoming_band" in present:
                names.append("oncoming_band")
            names.append("route_guidance")
        for name in names:
            path = CORE + "/" + name + ".py"
            data = subprocess.check_output(["git", "show", f"{revision}:{path}"], cwd=ROOT)
            sources[path] = hashlib.sha256(data).hexdigest()
            local = Path(temporary) / (name + ".py")
            local.write_bytes(data)
            module_name = "amr_learned_planner.core." + name
            spec = importlib.util.spec_from_file_location(module_name, local)
            module = importlib.util.module_from_spec(spec)
            modules[module_name] = module
            with patch.dict(sys.modules, modules):
                spec.loader.exec_module(module)
    return modules, {"revision": revision, "source_sha256": sources}


def load_controller(revision, *, with_guidance=False):
    modules, sources = frozen_modules(revision, with_guidance=with_guidance)
    cls = (modules["amr_learned_planner.core.route_guidance"].RouteGuidance if with_guidance else
           modules["amr_learned_planner.core.scan_detour"].ScanDetour)
    return cls, sources


@dataclass
class Frame:
    elapsed: float
    now: float
    robot: RobotState
    path: list
    goal: tuple
    points: np.ndarray
    coverage: tuple
    recorded_mode: str
    revision: int
    scan_stamp: float
    active_path: list
    actor_target: tuple
    measured_target: tuple
    retained: bool
    shield_mode: str
    published_command: tuple
    map_to_odom: tuple


def frames(directory, run, begin=73., end=108., *, include_retained=False, raw_beams=False, include_warmup=False):
    store = get_typestore(Stores.ROS2_HUMBLE)
    transforms, odometry, paths, health = [], [], {}, {}
    channels = {"/tf", "/amr1/odometry/filtered", "/amr1/global_path", "/amr1/learned_planner/health"}
    with Reader(directory / "bag") as bag:
        for c, _, data in bag.messages(connections=[c for c in bag.connections if c.topic in channels]):
            msg = store.deserialize_cdr(data, c.msgtype)
            if c.topic == "/tf":
                for tr in msg.transforms:
                    if (tr.header.frame_id, tr.child_frame_id) == ("map", "amr1/odom_filtered"):
                        insert(transforms, seconds(tr.header), planar(tr.transform.translation, tr.transform.rotation))
            elif c.topic.endswith("/global_path"):
                coords = [(q.pose.position.x, q.pose.position.y) for q in msg.poses]
                paths[round(seconds(msg.header), 6)] = np.asarray([xy for xy, _ in groupby(coords)])
            elif c.topic.endswith("/filtered"):
                pose = msg.pose.pose
                insert(odometry, seconds(msg.header), planar(pose.position, pose.orientation))
            else:
                h = json.loads(msg.data)
                health[round(h["stamp"], 6)] = h

    times = [t for t, _ in odometry]
    scans = {}
    mount = RawLidarSpec()
    active_path = []
    with (directory / "replay.jsonl").open() as stream:
        for line in stream:
            tick = json.loads(line)
            if tick["event"] == "scan":
                scans[round(tick["stamp"], 6)] = tick
                continue
            if tick["event"] == "path":
                active_path = tick["points"]
                continue
            if tick["event"] != "tick" or (not include_warmup and tick["action"] is None):
                continue
            elapsed = tick["now"] - run["goal_stamp"]
            if not begin <= elapsed <= end:
                continue
            report = health[round(tick["now"], 6)]
            ready = report["status"] == "NORMAL" and tick["command"] is not None and report["target"] is not None
            if not ready and (not include_warmup or report["path_stamp"] is None or report["shield_scan_stamp"] is None
                              or report["odom_stamp"] is None or report["path_waiting"]):
                continue
            # The test window uses the actual new A* route. A retained corridor
            # would require replaying the earlier corridor arbitration as well.
            if report["retained_corridor"] and not include_retained:
                raise ValueError(f"unexpected retained corridor in {directory}")
            path_stamp = round(report["path_stamp"], 6)
            if include_warmup and (path_stamp not in paths or len(paths[path_stamp]) < 2):
                continue
            tr = interpolate(transforms, report["odom_stamp"])
            if include_warmup and (tr is None or round(report["shield_scan_stamp"], 6) not in scans):
                continue
            c, s = math.cos(tr[2]), math.sin(tr[2])
            rotation = np.array([[c, -s], [s, c]])
            path = (paths[path_stamp] - tr[:2]) @ rotation
            goal = (np.asarray(run["goal"]) - tr[:2]) @ rotation

            stamp = report["shield_scan_stamp"]
            scan = scans[round(stamp, 6)]
            i = bisect_left(times, stamp)
            capture_time, pose = min(odometry[max(0, i - 1):i + 1], key=lambda v: abs(v[0] - stamp))
            if abs(capture_time - stamp) > .08:
                raise ValueError("missing scan pose")
            values = np.asarray(scan["ranges"], dtype=float)
            low, high = scan["range_min"], scan["range_max"]
            angle, increment = scan["angle_min"], scan["angle_increment"]
            robot = RobotState(**tick["robot"])
            points = scan_points(values, angle, increment, low, high, mount_x=mount.mount_x,
                                 mount_y=mount.mount_y, mount_yaw=mount.mount_yaw, max_distance=8.)
            points = transform_points(points, pose, (robot.x, robot.y, robot.theta))
            angles = angle + np.arange(len(values)) * increment + mount.mount_yaw + pose[2] - robot.theta
            valid = np.isposinf(values) | ((low <= values) & (values <= high))
            coverage = angles, valid
            if raw_beams:
                origin = transform_points(np.array([[mount.mount_x, mount.mount_y]]), pose,
                                          (robot.x, robot.y, robot.theta))[0]
                coverage = (*coverage, origin, np.minimum(values, min(high, 8.)))
            yield Frame(elapsed, report["stamp"], robot, list(map(tuple, path)), tuple(goal),
                        points, coverage, report["navigation_mode"], report["path_revision"], stamp,
                        active_path, tuple(tick["command"]["target"]) if ready else (), tuple(report["target"]) if ready else (),
                        report["retained_corridor"],
                        report["shield_mode"], tuple(report["command"]), tr)


def step(controller, frame):
    controller.select(frame.now, frame.robot, frame.path, frame.goal, frame.points, frame.coverage,
                      True, path_revision=frame.revision, scan_stamp=frame.scan_stamp)
    if controller.withdrawn is not None:
        return "withdrawn"
    if controller.blocked:
        return "blocked"
    return "bypass" if controller.origin is not None else "original"


def perturb(frame, condition):
    angles, valid = frame.coverage
    if condition == "measured":
        return frame
    if condition == "blind":
        return replace(frame, points=frame.points[:0], coverage=(angles, np.zeros_like(valid)))
    sign = -1 if condition == "negative_calibration_offset" else 1
    angle = math.radians(.4 * sign)
    c, s = math.cos(angle), math.sin(angle)
    points = frame.points @ np.array([[c, s], [-s, c]]) + [0., .02 * sign]
    return replace(frame, points=points, coverage=(angles + angle, valid))


def sequences(frames, cls):
    groups = defaultdict(list)
    for condition in CONDITIONS:
        controller, transitions = cls(), []
        for frame in frames:
            phase = step(controller, perturb(frame, condition))
            if not transitions or phase != transitions[-1][1]:
                transitions.append((round(frame.elapsed, 3), phase, frame.revision))
        groups[tuple(transitions)].append(condition)
    return [{"conditions": names, "elapsed_phase_revision": trace} for trace, names in groups.items()]


def reject_cases(frames, cls):
    """Fork the measured controller state immediately before revision 16 of the failed repeat."""
    state = cls()
    for f in frames:
        if f.revision == 16:
            break
        step(state, f)
    if f.revision != 16 or state.aisle_anchor is None:
        raise ValueError("missing original bypass and replan")
    other = np.asarray(f.path) - [0., 2.5]
    cases = {
        "blind": perturb(f, "blind"), "no_obstruction": replace(f, points=f.points[:0]),
        "stale_scan": replace(f, scan_stamp=f.now - 1.), "wrong_goal": replace(f, goal=np.asarray(f.goal) + [2., 2.]),
        "other_aisle": replace(f, path=[f.path[0], *map(tuple, other[1:-1]), f.path[-1]]),
        "older_revision": replace(f, revision=f.revision - 2),
        "blocked_immediate_flank": replace(f, points=np.vstack((f.points, [[.25, 0.], [.35, 0.], [.45, 0.]]))),
    }
    result = {name: step(deepcopy(state), case) for name, case in cases.items()}
    if step(deepcopy(state), f) != "bypass" or any(
            phase != ("blocked" if name == "blocked_immediate_flank" else "withdrawn") for name, phase in result.items()):
        raise ValueError(f"unexpected rejection behavior: {result}")
    return {"elapsed_s": round(f.elapsed, 3), "revision": f.revision, "unchanged_input": "bypass", "variants": result}


def acquisition(name, mission="selection-static"):
    directory = ROOT / ".cowork/m5" / name / "output/study/development" / mission
    run = json.loads((directory / "run.json").read_text())
    report = json.loads((directory.parent / "report.json").read_text())
    trial, = (t for t in report["trials"] if t["mission"] == mission)
    bag = {p.name: sha256_file(p) for p in (directory / "bag").iterdir() if p.is_file()}
    if (run["id"] != mission or run["split"] not in {"train", "selection"} or run["status"] != "recorded"
            or run["run_id"] != trial["run_id"] or sha256_file(directory / "run.json") != trial["run_sha256"]
            or bag != trial["bag_sha256"]):
        raise ValueError(f"development acquisition mismatch in {directory}")
    row = {"directory": str(directory.relative_to(ROOT)), "run_id": run["run_id"],
           "recorded_revision": report["autonomy_revision"], "recorded_outcome": trial["outcome"],
           "recorded_physical_goal_error_m": trial["physical_goal_error_m"],
           "sha256": {"bag": bag, "run.json": trial["run_sha256"], "replay.jsonl": sha256_file(directory / "replay.jsonl")}}
    return directory, run, row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    old, baseline = load_controller("93d2ef0")
    new, candidate = load_controller("6534a28")
    results = []
    for name in SESSIONS:
        directory, run, row = acquisition(name)
        data = list(frames(directory, run))
        row.update(frames=len(data), baseline=sequences(data, old), candidate=sequences(data, new))
        if name == REPEAT:
            row["candidate_rejection_checks"] = reject_cases(data, new)
            nominal = next(group["elapsed_phase_revision"] for group in row["baseline"]
                           if "measured" in group["conditions"])
            row["recorded_health_at_baseline_transition"] = [
                [elapsed, min(data, key=lambda f: abs(f.elapsed - elapsed)).recorded_mode]
                for elapsed, _, _ in nominal]
        results.append(row)
    result = {"scope": "Fixed recorded approaches only. Each 73-108 s window begins with an empty bypass state. "
                       "At active policy ticks, reconstruct the measured map route in EKF coordinates, and transform "
                       "the captured 8 m LiDAR cloud to the tick pose. Apply four input variations to both Git revisions. "
                       "Only bypass state transitions are replayed. Later poses and scans remain from the recorded "
                       "trajectory after the first changed decision. Physical outcomes belong to the original recordings.",
              "variations": "Measured input, paired lateral +/-0.02 m and angular +/-0.4 degree offsets in robot "
                            "coordinates, or an empty cloud with all bearings marked invalid.",
              "reader": "rosbags " + version("rosbags"), "numpy": np.__version__,
              "replay_source_sha256": {p: sha256_file(ROOT / p) for p in (
                  str(Path(__file__).resolve().relative_to(ROOT)), "scripts/m5/replay_localization.py",
                  "packages/amr_lite/amr_lite/planning/scan_shield.py", "packages/amr_lite/amr_lite/planning/path_utils.py",
                  "packages/amr_lite/amr_lite/envs/dynamics.py", "packages/amr_lite/amr_lite/sensors/lidar.py")},
              "baseline": baseline, "candidate": candidate, "trials": results}
    with args.out.open("x") as f:
        f.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
