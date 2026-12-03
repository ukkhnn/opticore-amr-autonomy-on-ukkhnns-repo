"""Replay two frozen guidance revisions on six recorded head-on approaches.

With rosbags 0.10.11 and the native archives present, run from the repository root:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_headon_aisle.py --out NEW.json
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from rosbags.typesys import Stores, get_typestore

from amr_lite.planning.path_utils import path_state
from diagnose_confirmation_motion import measure
from replay_crossing_exit import PRIMARY, PUBLISHED
from replay_forklift_replan import ROOT, frames, frozen_modules, sha256_file
from replay_moving_pass import in_map, in_odom, rotation

REPEATS = ROOT / ".cowork/m5/live-qqRzxJON/output/study/development"
PREFIX = "amr_learned_planner.core."


def advance(guide, f, previous, stamp):
    route = f.path
    if 0. <= f.now - f.scan_stamp <= .5:
        route = guide.select_corridor(f.now, f.robot, route, previous, f.points, f.coverage[:2])
        route = guide.detour.select(f.now, f.robot, route, f.goal, f.points, f.coverage, not guide.retained,
                                    path_revision=f.revision, scan_stamp=f.scan_stamp)
    if f.actor_target:
        return guide.target(f.now, f.robot, route, path_state(route, f.robot, .65), f.goal,
                            f.points, f.actor_target, coverage=f.coverage, **stamp)
    return None


def check_passage(f, aisle, observed):
    """Check raw finite swept legs independently on each targeted axial PASS."""
    position = np.array([f.robot.x, f.robot.y])
    normal = np.array([-aisle.axis[1], aisle.axis[0]])
    along, cross = (position - aisle.origin) @ np.column_stack((aisle.axis, normal))
    lane = normal * (aisle.offset - cross)
    # Body coordinates at the command stamp; coverage includes scan capture motion and mount.
    body = rotation(-f.robot.theta)
    if not (0. <= f.now - f.scan_stamp <= .5 and 0. <= along and abs(cross) <= 1.):
        raise ValueError("uncertified active passing pose or stale scan")
    if along + 1.38 <= 6. and observed(f.points, f.coverage, body @ (lane + .7 * aisle.axis),
                                        body @ (lane + 1.38 * aisle.axis)):
        return "two_legs_to_1p38m"
    if (along + 1. <= 6. and abs(aisle.offset - cross) < .24
            and observed(f.points, f.coverage, body @ (lane + aisle.axis))):
        return "aligned_1m_only"
    raise ValueError("active axial PASS has no measured finite passage")


def fixed_replay(directory, run, end, baseline, candidate, observed):
    old, new = baseline(), candidate()
    previous_map = None
    transitions, passages, far = Counter(), Counter(), Counter()
    ticks, yielding = [], []
    aisle_map = None
    for f in frames(directory, run, begin=0., end=end, include_retained=True, raw_beams=True, include_warmup=True):
        if previous_map is None and old.straight_corridor(f.path, f.goal):
            previous_map = in_map(f.path, f)
        previous = in_odom(previous_map, f) if previous_map is not None else None
        before = advance(old, f, previous, {})
        after = advance(new, f, previous, {"scan_stamp": f.scan_stamp})
        if before is None:
            continue
        matched = np.max(np.abs(np.subtract(before, f.measured_target))) <= .0002
        changed = np.max(np.abs(np.subtract(before, after))) > .0002
        if changed:
            transitions[f"{old.mode} to {new.mode}"] += 1
        ticks.append((f.elapsed, matched, changed, after[0] - before[0]))
        aisle = new.oncoming.aisle
        if aisle is None or new.oncoming.track_id is None:
            continue
        if aisle_map is None or aisle.acquired != aisle_map[0]:
            origin, end_axis = in_map([aisle.origin, aisle.origin + aisle.axis], f)
            aisle_map = (aisle.acquired, origin, end_axis - origin)
        if not aisle.intervened:
            continue
        if new.mode == "YIELD":
            yielding.append((f.elapsed, float(after[0])))
        if new.mode == "PASS":
            passages[check_passage(f, aisle, observed)] += 1
        # First later waypoint that is within 1 m laterally of the acquired map aisle
        # and over 1.8 m ahead of this pose. Preserve route order on backtracking A*.
        _, origin, axis = aisle_map
        current = in_map(f.path, f)
        pose = in_map([[f.robot.x, f.robot.y]], f)[0]
        station = (current - pose) @ axis
        lateral = (current - origin) @ np.array([-axis[1], axis[0]])
        downstream = station[(station > 1.8) & (np.abs(lateral) < 1.)]
        if downstream.size and 16. <= downstream[0] <= 20.:
            far[new.mode] += 1
    trace = np.asarray(ticks)
    dt = np.diff(trace[:, 0])
    if np.any(dt < 0.):
        raise ValueError("nonmonotonic replay clock")
    eligible = dt <= .25
    return {"ticks": len(ticks), "baseline_matches_recorded_target": int(sum(trace[:, 1])),
            "changed_target_ticks": int(sum(trace[:, 2])), "changed_targets_by_mode": dict(sorted(transitions.items())),
            "delta_pre_shield_forward_target_integral_m": round(float(trace[:-1, 3][eligible] @ dt[eligible]), 4),
            "axial_pass_raw_checks": dict(sorted(passages.items())), "far_astar_return_modes": dict(sorted(far.items())),
            "axial_yield": {"ticks": len(yielding), "positive_forward_target_ticks": sum(v > .0002 for _, v in yielding),
                            "first_elapsed_s": round(yielding[0][0], 3) if yielding else None}}


def group(root, index, source_key, repeats, baseline, candidate, observed, store):
    document = json.loads(index.read_text())
    rows = [r for r in document[source_key] if r.get("mission") == "confirm-head_on" and
            r["arm"] == "operational" and r["repeat"] in repeats]
    if sorted(r["repeat"] for r in rows) != list(repeats):
        raise ValueError(f"missing or repeated source rows in {index}")
    out = []
    for r in sorted(rows, key=lambda item: item["repeat"]):
        directory = root / r["directory"]
        run = json.loads((directory / "run.json").read_text())
        physical = measure(directory, r, store)  # Checks original bag, actor, run and terminal ground truth.
        hashes = {name: sha256_file(directory / name) for name in
                  ("run.json", "actor.jsonl", "episodes.csv", "episodes.events.jsonl", "replay.jsonl")}
        if hashes["episodes.events.jsonl"] != r["events_sha256"]:
            raise ValueError(f"event digest mismatch in {directory}")
        first15 = physical["time_to_15m_progress"]
        out.append({"directory": str(directory.relative_to(ROOT)), "run_id": run["run_id"],
                    "acquisition_revision": run["autonomy_commit"], "repeat": r["repeat"],
                    "hashes": {**hashes, "bag": r["bag_sha256"]},
                    "recorded": {"outcome": r["detail"], "elapsed_s": round(physical["elapsed"], 3),
                                 "goal_error_m": round(physical["distance"], 4),
                                 "travel_m": round(physical["travel"], 4),
                                 "first_15m_s": round(first15, 3) if first15 is not None else None,
                                 "nearest_actor_centres_m": round(physical["nearest_actor"], 4)},
                    "fixed_pose": fixed_replay(directory, run, r["elapsed_s"], baseline, candidate, observed)})
    return {"index": str(index.relative_to(ROOT)), "index_sha256": sha256_file(index), "trials": out}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if sha256_file(PRIMARY / "results.json") != sha256_file(PUBLISHED):
        raise ValueError("published primary rows differ from the raw study index")
    old, old_source = frozen_modules("aa013d6", with_guidance=True)
    new, new_source = frozen_modules("ded2c93", with_guidance=True)
    inputs = (old[PREFIX + "route_guidance"].RouteGuidance, new[PREFIX + "route_guidance"].RouteGuidance,
              new[PREFIX + "scan_detour"].observed_passage, get_typestore(Stores.ROS2_HUMBLE))
    result = {
        "method": "Replay original filtered poses, stamped A*, raw LiDAR angles, validity, depth and mount, and "
                  "recorded learned proposals through each frozen controller until the native episode ended. "
                  "Compare pre-shield (v,w) at absolute tolerance 0.0002. Integrate candidate minus baseline forward "
                  "targets over adjacent recorded ticks up to 0.25 s apart. This integral does not predict time saved. "
                  "Audit axial PASS against the measured footprint and count modes when the first downstream A* "
                  "return to the acquired aisle (within 1 m lateral, over 1.8 m ahead) is 16–20 m ahead. "
                  "Recorded travel, first 15 m of projected start–goal progress, and actor-centre distances use "
                  "original Gazebo ground truth. A null crossing means the run ended before 15 m. "
                  "YIELD is a guidance mode and may still carry a decelerating forward target. Shield, contact and "
                  "vehicle dynamics are not resimulated.",
        "baseline": old_source, "candidate": new_source,
        "development_repeats": group(REPEATS, REPEATS / "report.json", "trials", range(4), *inputs),
        "published_primary_witnesses": group(PRIMARY, PUBLISHED, "rows", (2, 13), *inputs)}
    with args.out.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
