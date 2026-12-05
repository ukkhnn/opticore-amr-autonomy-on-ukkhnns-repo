"""Reproduce the measured 689d234 binary brake decision on one completed development encounter.

PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_oncoming_brake_miss.py --out NEW.json
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from rosbags.typesys import Stores, get_typestore

from audit_hybrid_commands import signals
from diagnose_confirmation_motion import physical_track
from replay_forklift_replan import ROOT, frames, frozen_modules
from replay_headon_aisle import PREFIX, advance
from replay_localization import MAP_IN_WORLD
from replay_moving_pass import in_map, in_odom
from verify_headon_passage import digest, measure_row, positions, read

REVISION = "689d234228f4149276d3b4c783b11247c5c6b145"
DIRECTORY = ROOT / ".cowork/m5/live-IM2svyyb/output/study/development/replicate-head_on-01"
MANIFEST = ROOT / "experiments/m6/replication/missions.json"
WITNESS_SCANS = (20.132, 20.232, 20.332, 20.432)


def inspect_braking(guide, start):
    """Observe returns from the frozen method without altering its inputs, state or result."""
    original = guide.oncoming.band.hold
    result = {"calls": 0, "true_returns": 0, "evaluated_margin_calls": 0,
              "both_margins_at_least_0p49m": 0, "samples": []}
    seen = set()

    def capture(frame, event, returned):
        if event != "return" or frame.f_code is not original.__func__.__code__:
            return
        result["calls"] += 1
        result["true_returns"] += int(returned)
        values = frame.f_locals
        if "distance" not in values:
            return
        wall = values["gap_wall"] - values["outward"] * values["distance"].sum() - values["swing"]
        mover = (values["gap_actor"] - max(0., values["rate_error"] - values["rate"]) * values["to_rear"]
                 - values["uncertainty"] - values["swing"])
        result["evaluated_margin_calls"] += 1
        result["both_margins_at_least_0p49m"] += int(min(wall, mover) >= .49)
        scan = round(values["stamp"] - start, 3)
        if scan in WITNESS_SCANS and scan not in seen:
            result["samples"].append([scan, values["track"].track_id, round(values["v"], 4),
                                      round(float(wall), 4), round(float(mover), 4)])
            seen.add(scan)

    def observed(*args, **kwargs):
        saved = sys.getprofile()
        sys.setprofile(capture)
        try:
            return original(*args, **kwargs)
        finally:
            sys.setprofile(saved)

    guide.oncoming.band.hold = observed
    return result


def report():
    index = DIRECTORY.parent / "report.json"
    doc = read(index)
    if len(doc["trials"]) != 9 or doc["verdict"] != "development_only":
        raise ValueError("expected the completed nine-run development index")
    row, = [r for r in doc["trials"] if r["directory"] == DIRECTORY.name]
    run = read(DIRECTORY / "run.json")
    if (run["autonomy_commit"] != doc["autonomy_revision"] or doc["autonomy_revision"] != REVISION
            or doc["source_overrides"] or row["arm"] != "operational" or row["repeat"] != 1
            or row["mission"] != "replicate-head_on" or doc["retired_manifest_sha256"] != digest(MANIFEST)):
        raise ValueError("unexpected native source")
    store = get_typestore(Stores.ROS2_HUMBLE)
    scored = measure_row(DIRECTORY, row, digest(MANIFEST), store)
    start = run["goal_stamp"]
    end = row["elapsed_s"]
    gt = physical_track(DIRECTORY, store)
    actor = np.array(sorted((start + r["elapsed"], *r["world_xy"]) for line in (DIRECTORY / "actor.jsonl").read_text().splitlines()
                            if (r := json.loads(line))["action"] == "observed"))
    actor[:, 1:] -= MAP_IN_WORLD[:2]
    modules, source = frozen_modules(REVISION, with_guidance=True)
    guide = modules[PREFIX + "route_guidance"].RouteGuidance()
    brake = inspect_braking(guide, start)
    prior_map = registration = None
    mismatches = []
    compared = 0
    for f in frames(DIRECTORY, run, 0., end, include_retained=True, include_warmup=True, raw_beams=True):
        if prior_map is None and guide.straight_corridor(f.path, f.goal):
            prior_map = in_map(f.path, f)
        target = advance(guide, f, in_odom(prior_map, f) if prior_map is not None else None)
        if target is not None:
            compared += 1
            if np.max(np.abs(np.subtract(target, f.measured_target))) > .0002:
                mismatches.append(round(f.elapsed, 3))
        active = guide.oncoming
        if registration is None and active.track_id is not None and active.aisle and active.aisle.measured_entry:
            track = next(t for t in active.tracker.tracks if t.track_id == active.track_id)
            error = np.linalg.norm(in_map([track.x, track.y], f) - positions(actor, [track.last_seen])[0])
            registration = {"elapsed_s": round(f.elapsed, 3), "track_id": track.track_id,
                            "signed_offset_m": round(float(active.offset), 4), "mode": f.recorded_mode,
                            "centre_error_at_observation_m": round(float(error), 4),
                            "recorded_target_vw": np.round(f.measured_target, 4).tolist()}
    if not registration or [s[0] for s in brake["samples"]] != list(WITNESS_SCANS):
        raise ValueError("missing tracked encounter or selected brake samples")

    raw = signals(DIRECTORY / "bag", row["bag_sha256"])
    first = registration["elapsed_s"]
    health = [v for v in raw["learned_planner/health"] if first <= round(v["stamp"] - start, 3) <= end]
    zero = next(v for v in health if v["target"] == [0., 0.])
    yielded = next(v for v in health if v["navigation_mode"] == "YIELD")
    pairs = list(zip(raw["cmd_arbiter/state"], raw["cmd_vel"]))
    if (pairs[-1][0]["stamp"] < start + end - .15
            or any(state["command"] != twist for state, twist in pairs)):
        raise ValueError("arbiter and published Twist do not match through episode end")
    final_zero = next(state for state, twist in pairs if zero["stamp"] <= state["stamp"] <= start + end
                      and twist == [0., 0.])
    last = positions(gt, [start + end])[0]
    return {"source": str(DIRECTORY.relative_to(ROOT)), "revision": REVISION, "run_id": row["run_id"],
            "sha256": {"index": digest(index), "manifest": digest(MANIFEST), "run": row["run_sha256"],
                       "actor": row["actor_sha256"], "events": row["events_sha256"], "bag": row["bag_sha256"],
                       "replay": digest(DIRECTORY / "replay.jsonl"), "band_source": source["source_sha256"][
                           "integrations/ros2/amr_learned_planner/amr_learned_planner/core/oncoming_band.py"]},
            "native": {"outcome": row["detail"], "elapsed_s": round(end, 3), "collision": row["outcome"] == "collision",
                       "endpoint_map_xy_m": np.round(last, 4).tolist(), "goal_error_m": round(row["physical_goal_error_m"], 4),
                       "required_post_abeam_forward_m": 1., "passage": scored,
                       "first_zero_target_after_registration_s": round(zero["stamp"] - start, 3),
                       "first_yield_after_registration_s": round(yielded["stamp"] - start, 3),
                       "published_policy_command_at_first_zero_target_vw": np.round(zero["command"], 4).tolist(),
                       "first_zero_arbiter_command_after_zero_target_s": round(final_zero["stamp"] - start, 3)},
            "fixed_replay": {"compared_pre_shield_targets": compared, "mismatch_elapsed_s_at_absolute_0p0002": mismatches,
                             "measured_registration": registration, "binary_braking": brake},
            "sample_fields": ["elapsed_scan_s", "track_id", "measured_forward_mps", "wall_after_braking_m", "mover_after_braking_m"],
            "method": "Replay once per recorded control stamp through termination. The four samples use the first call per "
                      "distinct scan stamp. Both stopping margins must reach 0.49 m on the same call before the 360-degree "
                      "swept check. Track error uses the public map transform and measured actor position at LiDAR observation "
                      "time. The native passage and endpoint use recorded Gazebo poses."}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = report()
    with args.out.open("x") as out:
        out.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
