"""Replay two frozen guidance revisions on six recorded head-on approaches.

With rosbags 0.10.11 and the native archives present, run from the repository root:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_headon_aisle.py --out NEW.json
Add --corridor-hold to use the four integrated development recordings and the later tracker revision.
"""
import argparse
from collections import Counter
import json
import math
from functools import cache
from inspect import signature
from itertools import groupby
from pathlib import Path

import numpy as np
from rosbags.typesys import Stores, get_typestore

from amr_lite.planning.path_utils import path_state
from audit_hybrid_commands import signals
from diagnose_confirmation_motion import measure
from replay_crossing_exit import PRIMARY, PUBLISHED
from replay_forklift_replan import ROOT, frames, frozen_modules, sha256_file
from replay_moving_pass import in_map, in_odom, rotation

REPEATS = ROOT / ".cowork/m5/live-qqRzxJON/output/study/development"
PREFIX = "amr_learned_planner.core."


@cache
def takes_scan_stamp(method):
    return "scan_stamp" in signature(method).parameters


@cache
def takes_path_revision(method):
    return "path_revision" in signature(method).parameters


@cache
def takes_swept_coverage(method):
    return "swept_coverage" in signature(method).parameters


def select_route(guide, f, previous, stamp):
    methods = type(guide)
    route = f.path
    if 0. <= f.now - f.scan_stamp <= .5:
        route_stamp = dict(stamp) if takes_scan_stamp(methods.select_corridor) else {}
        if takes_path_revision(methods.select_corridor):
            route_stamp["path_revision"] = f.revision
        if takes_swept_coverage(methods.select_corridor):
            route_stamp.update(swept_coverage=f.coverage, goal_key=tuple(np.round(in_map(f.goal, f), 6)))
        route = guide.select_corridor(f.now, f.robot, route, previous, f.points, f.coverage[:2], **route_stamp)
        route = guide.detour.select(f.now, f.robot, route, f.goal, f.points, f.coverage, not guide.retained,
                                    path_revision=f.revision, scan_stamp=f.scan_stamp)
    return route


def advance(guide, f, previous, stamp=None, *, return_route=False):
    if stamp is None:
        stamp = {"scan_stamp": f.scan_stamp}
    methods = type(guide)
    route = select_route(guide, f, previous, stamp)
    target = None
    if f.actor_target:
        target_stamp = stamp if takes_scan_stamp(methods.target) else {}
        target = guide.target(f.now, f.robot, route, path_state(route, f.robot, .65), f.goal,
                              f.points, f.actor_target, coverage=f.coverage, **target_stamp)
    return (target, route) if return_route else target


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


def recorded_windows(directory, row, run, at15):
    health = signals(directory / "bag", row["bag_sha256"])["learned_planner/health"]
    samples = sorted((h for h in health if 0. <= h["stamp"] - run["goal_stamp"] <= at15),
                     key=lambda h: h["stamp"])
    holds, yields = {}, {}
    after_hold = False
    for condition, stream in groupby(zip(samples, samples[1:]), key=lambda pair: (
            "hold" if "OUTSIDE_DEVELOPMENT_CORRIDOR" in pair[0]["faults"] else
            "yield" if pair[0]["status"] == "NORMAL" and pair[0]["navigation_mode"] == "YIELD" else "other")):
        if condition == "hold":
            after_hold = True
            selected = holds
        elif condition == "yield" and after_hold:
            after_hold = False
            selected = yields
        else:
            continue
        for h, following in stream:
            if condition == "hold" and (h["status"] != "STOPPED" or h["command"] != [0., 0.]):
                raise ValueError("recorded corridor hold had a nonzero command")
            selected[round(h["stamp"], 6)] = following["stamp"] - h["stamp"]
    return holds, yields


def hold_summary(windows, held, resumed):
    holds, yields = windows
    if len(holds) != len(held) or len(yields) != len(resumed):
        raise ValueError("not every native hold and following YIELD was reconstructed")
    result = {"held_ticks": len(held), "first_following_yield_ticks": len(resumed)}
    if held:
        samples = np.asarray(held)
        result.update(held_elapsed_range_s=np.round(samples[[0, -1], 0], 3).tolist(),
                      held_duration_s=round(sum(holds.values()), 3),
                      min_finite_path_distance_m_old_new=np.round(samples[:, 1:3].min(axis=0), 4).tolist(),
                      distinct_raw_scan_stamps=len(set(samples[:, 3])),
                      distinct_track_observation_stamps_old_new=[len(set(stamps)) for stamps in samples[:, 4:6].T],
                      distinct_active_track_ids_old_new=[len(set(ids)) for ids in samples[:, 6:8].T],
                      observed_at_current_scan_ticks_old_new=np.sum(samples[:, 4:6] == samples[:, 3:4], axis=0).tolist(),
                      held_ticks_with_no_target_and_zero_published_command=len(held))
    if resumed:
        result.update(yield_elapsed_range_s=[round(resumed[0][0], 3), round(resumed[-1][0], 3)],
                      yield_duration_s=round(sum(yields.values()), 3),
                      baseline_yield_ticks=sum(old == "YIELD" for _, old, _, _ in resumed),
                      new_modes=dict(Counter(new for _, _, new, _ in resumed)),
                      new_forward_target_mps_range=np.round(np.quantile([v for _, _, _, v in resumed], [0, 1]), 4).tolist(),
                      new_forward_target_above_0p03_ticks=sum(v > .03 for _, _, _, v in resumed))
    return result


def fixed_replay(directory, run, end, baseline, candidate, observed, *, windows=None):
    old, new = baseline(), candidate()
    previous_map = None
    transitions, passages, far = Counter(), Counter(), Counter()
    ticks, yielding, held, resumed = [], [], [], []
    aisle_map = None
    for f in frames(directory, run, begin=0., end=end, include_retained=True, raw_beams=True, include_warmup=True):
        if previous_map is None and old.straight_corridor(f.path, f.goal):
            previous_map = in_map(f.path, f)
        previous = in_odom(previous_map, f) if previous_map is not None else None
        before, old_route = advance(old, f, previous, return_route=True)
        after, new_route = advance(new, f, previous, return_route=True)
        stamp = round(f.now, 6)
        if windows and stamp in windows[0]:
            distances = [math.dist((f.robot.x, f.robot.y), path_state(route, f.robot, .65).projection)
                         for route in (old_route, new_route)]
            if (min(distances) <= 1. or before is not None or after is not None
                    or f.published_command != (0., 0.)):
                raise ValueError("finite-path inhibit was not preserved on the original stopped pose")
            seen = [next(t.last_seen for t in guide.oncoming.tracker.tracks if t.track_id == guide.oncoming.track_id)
                    for guide in (old, new)]
            held.append((f.elapsed, *distances, f.scan_stamp, *seen, old.oncoming.track_id, new.oncoming.track_id))
        if windows and stamp in windows[1]:
            resumed.append((f.elapsed, old.mode, new.mode, float(after[0])))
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
    result = {"ticks": len(ticks), "baseline_matches_recorded_target": int(sum(trace[:, 1])),
            "changed_target_ticks": int(sum(trace[:, 2])), "changed_targets_by_mode": dict(sorted(transitions.items())),
            "delta_pre_shield_forward_target_integral_m": round(float(trace[:-1, 3][eligible] @ dt[eligible]), 4),
            "axial_pass_raw_checks": dict(sorted(passages.items())), "far_astar_return_modes": dict(sorted(far.items())),
            "axial_yield": {"ticks": len(yielding), "positive_forward_target_ticks": sum(v > .0002 for _, v in yielding),
                            "first_elapsed_s": round(yielding[0][0], 3) if yielding else None}}
    if windows is not None:
        result["recorded_approach_hold"] = hold_summary(windows, held, resumed)
    return result


def group(root, index, source_key, repeats, baseline, candidate, observed, store, *, audit_hold=False):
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
        windows = recorded_windows(directory, r, run, first15) if audit_hold else None
        out.append({"directory": str(directory.relative_to(ROOT)), "run_id": run["run_id"],
                    "acquisition_revision": run["autonomy_commit"], "repeat": r["repeat"],
                    "hashes": {**hashes, "bag": r["bag_sha256"]},
                    "recorded": {"outcome": r["detail"], "elapsed_s": round(physical["elapsed"], 3),
                                 "goal_error_m": round(physical["distance"], 4),
                                 "travel_m": round(physical["travel"], 4),
                                 "first_15m_s": round(first15, 3) if first15 is not None else None,
                                 "nearest_actor_centres_m": round(physical["nearest_actor"], 4)},
                    "fixed_pose": fixed_replay(directory, run, r["elapsed_s"], baseline, candidate, observed, windows=windows)})
    return {"index": str(index.relative_to(ROOT)), "index_sha256": sha256_file(index), "trials": out}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--corridor-hold", action="store_true", help="replay the four integrated native development repeats")
    args = parser.parse_args()
    if not args.corridor_hold and sha256_file(PRIMARY / "results.json") != sha256_file(PUBLISHED):
        raise ValueError("published primary rows differ from the raw study index")
    old_rev, new_rev = ("6626d1d", "c53d616") if args.corridor_hold else ("aa013d6", "ded2c93")
    old, old_source = frozen_modules(old_rev, with_guidance=True)
    new, new_source = frozen_modules(new_rev, with_guidance=True)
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
        "baseline": old_source, "candidate": new_source}
    if args.corridor_hold:
        development = ROOT / ".cowork/m5/live-aCvuNfmb/output/study/development"
        result["hold_method"] = (
            "On the first 15 m of recorded axial progress, use native health to identify inhibited ticks and the "
            "first later consecutive normal YIELD interval. Recalculate the 1.0 m finite-path distance gate for "
            "both frozen routes even when no actor proposal exists. Count distinct last_seen stamps of the "
            "identified LiDAR track during the hold. Compare post-hold pre-shield targets at the original poses.")
        result["development_repeats"] = group(development, development / "report.json", "trials", range(4),
                                              *inputs, audit_hold=True)
    else:
        result["development_repeats"] = group(REPEATS, REPEATS / "report.json", "trials", range(4), *inputs)
        result["published_primary_witnesses"] = group(PRIMARY, PUBLISHED, "rows", (2, 13), *inputs)
    with args.out.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
