"""Measure the crossing delay and replay lateral motion at the published development poses.

Run from the repository with rosbags 0.10.11 and the archived Gazebo bags:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_crossing_motion.py --out NEW.json
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from rosbags.typesys import Stores, get_typestore

from diagnose_confirmation_motion import physical_track
from replay_crossing_exit import PRIMARY, PUBLISHED
from replay_forklift_replan import ROOT, frames, load_controller, sha256_file
from replay_headon_aisle import advance
from replay_moving_pass import in_map, in_odom, rotation


def physical_interval(directory, run, store):
    track = physical_track(directory, store)
    track[:, 0] -= run["goal_stamp"]
    track = track[(track[:, 0] >= 0.) & (track[:, 0] <= 120.)]
    boundaries = []
    for x in (11., 13.):
        indices = np.flatnonzero(track[:, 1] >= x)
        if not len(indices) or indices[0] == 0:
            return None
        a, b = track[indices[0]-1:indices[0]+1]
        boundaries.append(a + (b-a) * ((x-a[1]) / (b[1]-a[1])))
    start, end = boundaries
    section = np.vstack((start, track[(track[:, 0] > start[0]) & (track[:, 0] < end[0])], end))
    return {"elapsed_at_x11_s": round(float(start[0]), 3), "elapsed_at_x13_s": round(float(end[0]), 3),
            "duration_s": round(float(end[0]-start[0]), 3), "y_at_x11_m": round(float(start[2]), 3),
            "y_at_x13_m": round(float(end[2]), 3),
            "travel_m": round(float(np.linalg.norm(np.diff(section[:, 1:], axis=0), axis=1).sum()), 3)}


def replay(directory, row, versions, store, *, count_alignment=False, count_rejoin=False):
    run = json.loads((directory / "run.json").read_text())
    if (run["run_id"] != row["run_id"] or sha256_file(directory / "run.json") != row["run_sha256"]
            or any(sha256_file(directory / "bag" / f) != digest for f, digest in row["bag_sha256"].items())):
        raise ValueError(f"raw archive differs from the completed report in {directory}")
    old, new = (cls() for cls in versions)
    prior, first = None, None
    counts = Counter()
    for f in frames(directory, run, begin=0., end=45., include_retained=True, raw_beams=True, include_warmup=True):
        if prior is None and old.straight_corridor(f.path, f.goal):
            prior = in_map(f.path, f)
        previous = in_odom(prior, f) if prior is not None else None
        before, after = (advance(g, f, previous, {"scan_stamp": f.scan_stamp}) for g in (old, new))
        if before is None:
            continue
        counts["compared_ticks"] += 1
        counts["changed_pre_shield_target_ticks"] += int(np.max(np.abs(np.subtract(before, after))) > .0002)
        counts["crossing_target_ticks"] += int(new.mode == "CROSS")
        if count_rejoin:
            counts["measured_target_matches_baseline"] += int(np.max(np.abs(np.subtract(f.measured_target, before))) <= .0002)
            if new.mode == "REJOIN":
                counts["rejoin_ticks"] += 1
                counts["rejoin_positive_target_ticks"] += int(after[0] > .03)
                counts["recorded_yield_to_rejoin_ticks"] += int(f.recorded_mode == "YIELD")
                counts["active_crossing_rejoin_ticks"] += int(new.crossing is not None)
                if after[0] > min(.45, max(0., f.actor_target[0])) + .0002:
                    raise ValueError("rejoin exceeded its velocity authority")
        if new.crossing is None:
            continue
        counts["crossing_wait_ticks"] += int(new.mode == "YIELD")
        if count_alignment:
            counts["crossing_alignment_ticks"] += int(new.mode == "ALIGN")
        if first is None:
            track = next(t for t in new.oncoming.tracker.tracks if t.track_id == new.crossing.track_id)
            velocity = rotation(f.map_to_odom[2]) @ [track.vx, track.vy]
            first = {"elapsed_s": round(f.elapsed, 3), "track_map_xy_m": np.round(in_map([track.x, track.y], f), 3).tolist(),
                     "track_velocity_map_mps": np.round(velocity, 3).tolist(),
                     "passing_side": "left" if new.crossing.side > 0 else "right",
                     "scan_history_s": round(f.scan_stamp-new.oncoming.history[track.track_id][0][0], 3),
                     "path_revision": f.revision, "recorded_v_mps_w_radps": f.measured_target,
                     "candidate_v_mps_w_radps": np.round(after, 4).tolist()}
    return {"source": str(directory.relative_to(ROOT)), "run_id": run["run_id"], "bag_sha256": row["bag_sha256"],
            "trace_sha256": sha256_file(directory / "replay.jsonl"), "recorded_disposition": row["detail"],
            "recorded_goal_error_m": round(row["physical_goal_error_m"], 4),
            "physical_x11_to_x13": physical_interval(directory, run, store),
            "first_crossing_track": first, "fixed_pose_counts": dict(counts)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--curved-approaches", action="store_true",
                        help="compare the measured A* connector with its straight-aisle predecessor")
    mode.add_argument("--rejoin", action="store_true",
                      help="isolate the measured shortcut against its immediate Git parent")
    args = parser.parse_args()
    revisions = ("6626d1d", "6f2b2c7") if args.curved_approaches else ("ded2c93", "6626d1d")
    if args.rejoin:
        revisions = "456db02", "5529e80"
    versions = [load_controller(rev, with_guidance=True) for rev in revisions]
    store = get_typestore(Stores.ROS2_HUMBLE)
    groups = {"published_arrivals": (PRIMARY, PUBLISHED, "rows", "confirm-crossing", {1, 7, 36})}
    for session, group, mission, repeats in (
            ("qqRzxJON", "baseline_review", "confirm-crossing", set(range(4))),
            ("uwObjbiN", "integrated_timeout", "confirm-crossing", {0}),
            ("j5CNjldf", "shifted_development", "dev-forklift-crossing", {0})):
        directory = ROOT / f".cowork/m5/live-{session}/output/study/development"
        groups[group] = directory, directory/"report.json", "trials", mission, repeats
    if args.curved_approaches or args.rejoin:
        directory = ROOT / ".cowork/m5/live-aCvuNfmb/output/study/development"
        repeats = set(range(4)) if args.rejoin else {0, 1}
        groups["curved_approaches"] = directory, directory / "report.json", "trials", "confirm-crossing", repeats
    if args.rejoin:
        directory = ROOT / ".cowork/m5/live-2jAyzIUN/output/study/development"
        groups["crossing_handoffs"] = directory, directory / "report.json", "trials", "confirm-crossing", {0, 1}
    report = {"scope": "Frozen controller replay at recorded poses and velocities through 45 seconds. "
                       "Physical timing and disposition belong to the original runs. X coordinates are map metres. "
                       "The new vehicle motion, shield and arrival time are not simulated.",
              "baseline": versions[0][1], "candidate": versions[1][1], "groups": {}}
    for name, (directory, index, key, mission, repeats) in groups.items():
        rows = [r for r in json.loads(index.read_text())[key] if r["mission"] == mission
                and r["arm"] == "operational" and r["repeat"] in repeats]
        if sorted(r["repeat"] for r in rows) != sorted(repeats):
            raise ValueError(f"incomplete development group {name}")
        report["groups"][name] = [
            replay(directory / r.get("directory", r["mission"]), r, [v[0] for v in versions], store,
                   count_alignment=args.curved_approaches or args.rejoin, count_rejoin=args.rejoin) for r in rows]
    with args.out.open("x") as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
