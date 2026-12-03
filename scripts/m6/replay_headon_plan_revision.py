"""Replay the head-on handoff on seven archived native poses/scan streams.

PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_headon_plan_revision.py --out NEW.json
Requires the original bags and rosbags 0.10.11.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from rosbags.typesys import Stores, get_typestore

from amr_lite.planning.path_utils import path_state, sample_ahead
from diagnose_confirmation_motion import physical_track
from replay_crossing_exit import PRIMARY, PUBLISHED
from replay_forklift_handoff import beam_margin
from replay_forklift_replan import ROOT, frames, frozen_modules, sha256_file
from replay_headon_aisle import PREFIX, check_passage
from replay_moving_pass import in_map, in_odom, rotation
from replay_policy_path import prepare


def reverse_travel(directory, run):
    """Integrate motion against the goal axis during the archived Zj03 reversal window."""
    first, last = 25.62, 37.30
    track = physical_track(directory, get_typestore(Stores.ROS2_HUMBLE))
    t = track[:, 0] - run["goal_stamp"]
    times = np.r_[first, t[(first < t) & (t < last)], last]
    xy = np.column_stack([np.interp(times, t, column) for column in track[:, 1:].T])
    axis = np.subtract(run["goal"], run["start"])
    axis /= np.linalg.norm(axis)
    steps = np.diff(xy, axis=0)
    return {"elapsed_s": [round(first, 3), last], "travel_m": round(float(np.linalg.norm(steps, axis=1).sum()), 3),
            "travel_opposing_goal_axis_m": round(float(np.maximum(0., -(steps @ axis)).sum()), 3)}


def replay(directory, row, sources, *, reverse_window=False):
    run = json.loads((directory / "run.json").read_text())
    bag = {p.name: sha256_file(p) for p in (directory / "bag").iterdir() if p.is_file()}
    if (bag != row["bag_sha256"] or sha256_file(directory / "run.json") != row["run_sha256"]
            or run["run_id"] != row["run_id"] or run["id"] != "confirm-head_on"):
        raise ValueError(f"native input identity or digest mismatch in {directory}")
    old, new = (source[PREFIX + "route_guidance"].RouteGuidance() for source in sources)
    scan = sources[1][PREFIX + "scan_detour"]
    previous_map = None
    watched, changed, counts = [], [], Counter()
    ticks = same_revision_changes = 0
    max_same_revision_delta = 0.
    for f in frames(directory, run, 0., row["elapsed_s"], include_retained=True, raw_beams=True, include_warmup=True):
        if previous_map is None and old.straight_corridor(f.path, f.goal):
            previous_map = in_map(f.path, f)
        previous = in_odom(previous_map, f) if previous_map is not None else None
        plans = [prepare(guide, f, previous) for guide in (old, new)]
        if not f.actor_target:
            continue
        # These head-on cases retain the recorded policy input in both versions.
        if any(plan is None or getattr(plan, "policy_path", None) is not None for plan in plans):
            raise ValueError(f"cannot reuse the recorded proposal at {directory}, {f.elapsed}")
        before, after = [guide.command(plan, f.actor_target) for guide, plan in zip((old, new), plans)]
        ticks += 1
        delta = np.max(np.abs(np.subtract(before, after)))
        aisle = new.oncoming.aisle
        if new.oncoming.watch_id is not None and aisle.handoff_revision == f.revision:
            watched.append(f.elapsed)
            same_revision_changes += int(delta > .0002)
            max_same_revision_delta = max(max_same_revision_delta, delta)
        if delta <= .0002:
            continue
        if (new.mode != "PASS" or new.oncoming.track_id is None or aisle.handoff_revision is None
                or f.revision <= aisle.handoff_revision
                or check_passage(f, aisle, scan.observed_passage) != "two_legs_to_1p38m"):
            raise ValueError("changed target lacks a newer A* revision and complete measured passage")
        pos = np.array([f.robot.x, f.robot.y])
        normal = np.array([-aisle.axis[1], aisle.axis[0]])
        lane = normal * (aisle.offset - (pos - aisle.origin) @ normal)
        body = rotation(-f.robot.theta)
        ends = [body @ (lane + length * aisle.axis) for length in (.70, 1.38)]
        state = path_state(f.path, f.robot, .65)
        ahead = np.asarray(sample_ahead(f.path, state.segment_index, state.projection, 1.35)) - state.projection
        alignment = float(ahead @ aisle.axis / np.linalg.norm(ahead))
        if alignment >= 0. or ends[0][0] < abs(ends[0][1]) or np.linalg.norm(pos - state.projection) > 1.:
            raise ValueError("changed target is outside the reversed-path, bearing or corridor limits")
        clearance = min(scan.clearance(f.points, ends[0]), scan.clearance(f.points - ends[0], ends[1] - ends[0]))
        changed.append((f.elapsed, aisle.handoff_revision, f.revision, beam_margin(f, ends), clearance, f.now - f.scan_stamp))
        counts[old.mode + " to " + new.mode] += 1
    result = {"source": str(directory.relative_to(ROOT)), "run_id": run["run_id"], "acquisition": run["autonomy_commit"],
              "run_sha256": row["run_sha256"], "bag_sha256": bag, "trace_sha256": sha256_file(directory / "replay.jsonl"),
              "recorded_outcome": row["detail"], "recorded_elapsed_s": round(row["elapsed_s"], 3),
              "recorded_goal_error_m": round(row["physical_goal_error_m"], 4), "compared": ticks,
              "changed": len(changed), "watch_on_same_revision_ticks": len(watched), "changed_on_same_revision": same_revision_changes,
              "same_revision_max_abs_target_delta": float(max_same_revision_delta)}
    if changed:
        result["changed_passage"] = {"first_watch_s": round(watched[0], 3), "first_last_s": [round(changed[i][0], 3) for i in (0, -1)],
                                     "watched_to_reopened_revisions": sorted({(row[1], row[2]) for row in changed}),
                                     "modes": dict(counts), "two_leg_checks": len(changed),
                                     "min_depth_beyond_swept_edge_m": round(min(v[3] for v in changed), 4),
                                     "min_return_to_segment_m": round(min(v[4] for v in changed), 4),
                                     "max_scan_age_s": round(max(v[5] for v in changed), 3)}
    if reverse_window:
        result["recorded_reverse_window"] = reverse_travel(directory, run)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    pairs = [frozen_modules(rev, with_guidance=True) for rev in ("5ea98a0", "d49e988")]
    report = {"method": "Complete recorded episodes, replayed on their original filtered poses, scans, A* revisions "
                        "and policy proposals. Both versions use the recorded policy geometry on every compared tick. "
                        "Changed pre-shield velocity targets exceed 0.0002 on either component. For each change check both "
                        "swept legs to 0.70 and 1.38 m on the 0.82 m wide footprint against the translated raw rays. "
                        "Physical outcomes and reverse travel belong to the acquisition revision. Candidate travel, contact "
                        "and arrival time are not simulated.", "baseline": pairs[0][1], "candidate": pairs[1][1], "groups": {}}
    archives = [("published", PRIMARY, PUBLISHED, "rows", [2, 13])]
    for name, session, repeats in (("visible_rejoin", "live-ZjKLDhIO", list(range(4))),
                                   ("prior_corridor_hold", "live-aCvuNfmb", [2])):
        root = ROOT / ".cowork/m5" / session / "output/study/development"
        archives.append((name, root, root / "report.json", "trials", repeats))
    sources = [source for source, _ in pairs]
    for name, root, index, key, repeats in archives:
        rows = [r for r in json.loads(index.read_text())[key] if r.get("mission") == "confirm-head_on"
                and r["arm"] == "operational" and r["repeat"] in repeats]
        if sorted(r["repeat"] for r in rows) != repeats:
            raise ValueError(f"incomplete original rows in {index}")
        trials = []
        for row in sorted(rows, key=lambda item: item["repeat"]):
            witness = name == "visible_rejoin" and row["repeat"] == 3
            trials.append(replay(root / row["directory"], row, sources, reverse_window=witness))
        report["groups"][name] = {"index": str(index.relative_to(ROOT)), "sha256": sha256_file(index), "trials": trials}
    with args.out.open("x") as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
