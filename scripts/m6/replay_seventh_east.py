"""Reconstruct the four named, closed public development approaches from the repo root."""
import argparse
import csv
import json
import sys
from collections import Counter
from functools import cache
from itertools import groupby
from pathlib import Path
from unittest.mock import patch

import numpy as np
from rosbags.typesys import Stores, get_typestore
from rosbags.rosbag2 import reader

from audit_hybrid_commands import signals
from diagnose_confirmation_motion import physical_track
from replay_forklift_replan import ROOT, frames, frozen_modules, sha256_file
from replay_headon_aisle import advance
from replay_moving_pass import in_map, in_odom, rotation
from verify_headon_passage import measure_passage, positions
from replay_localization import MAP_IN_WORLD

OLD = "ee91d19a8eaf4a87e26ae4fba95b3e3bf0279dfb"
NEW = "480799ef932e337cfea3cf9a0ac4a4a2e44dd3c2"
TRIALS = [
    ("live-WhBKNSox", "02", NEW), ("live-WhBKNSox", "00", NEW),
    ("live-WhBKNSox", "01", NEW), ("live-NnuZnqZh", "01", OLD),
]
TOL = .0002
STORE = get_typestore(Stores.ROS2_HUMBLE)
CORE = "amr_learned_planner.core.route_guidance"


def rounded(value):
    return round(float(value), 6)


@cache
def guidance(revision):
    return frozen_modules(revision, with_guidance=True)[0][CORE].RouteGuidance


def sequence(rows, field, begin):
    return [[rounded(next(group)["stamp"] - begin), value] for value, group in
            groupby(rows, key=lambda row: row.get(field))]


def traced_step(guide, frame, previous, begin, actor, evidence):
    """Read locals of the original frozen code at returns without altering values."""
    acquire = guide.oncoming.acquire.__func__
    scope = acquire.__globals__
    aisle = scope["PassingAisle"]
    crossing = scope["crossing_at_track"]
    observed = scope["observed_passage"]
    current = {}

    def trace(call, event, result):
        if event != "return":
            return
        loc = call.f_locals
        code = call.f_code
        if code is aisle.from_route.__func__.__code__ and "local" in loc:
            current["straight_six_m"] = {
                "classified_straight": result is not None,
                "max_abs_lateral_m": rounded(max(abs(loc["local"] @ loc["normal"]))),
                "forward_extent_m": rounded(loc["forward"][-1]),
            }
        if code is crossing.__code__:
            current["downstream_crossing"] = {
                "supported": result, "station_m": rounded(loc["station"]) if "station" in loc else None,
                "lateral_steps_m": [rounded(x) for x in loc.get("steps", [])],
            }
        if code.co_name == "clears_incumbent":
            current["retention_check"] = {
                "retains_side": bool(result), "required_margin_m": rounded(loc["margin"]),
                "entry_speed_mps": rounded(loc["entry_speed"]), "entry_time_s": rounded(loc["join_time"]),
                "remaining_at_join_m": rounded(loc["along"] - loc["closing"] * loc["join_time"] - loc["station"]),
                "rear_clear_time_s": rounded(loc["until_rear"]),
                "required_forward_m": rounded(max(np.linalg.norm(loc["velocity"]), .45) * loc["until_rear"]),
                "visible_forward_m": rounded(loc["exit_point"] @ loc["self"].axis),
                "signed_final_lane_gap_m": rounded(np.sign(loc["offset"]) * (loc["offset"] - loc["final_cross"])),
            }
            evidence["retention_check_calls"] += 1
        if code is acquire.__code__ and "encounter" in loc:
            acquired = loc["self"].track_id is not None
            if not acquired and "retention_check" not in current:
                return
            if "first_tracked_pass_or_retention" in evidence:
                return
            times = np.array([t - begin for t, _ in loc["samples"]])
            normal = rotation(frame.map_to_odom[2]) @ loc["normal"]
            delta_t = times - times.mean()
            if times[0] < actor[0, 0] or times[-1] > actor[-1, 0]:
                raise ValueError("actor time coverage")
            true_lateral_v = (delta_t @ positions(actor, times) / (delta_t @ delta_t)) @ normal
            horizon = loc["self"].stamp - begin + loc["encounter"]
            if not actor[0, 0] <= horizon <= actor[-1, 0]:
                raise ValueError("future verification time outside observed actor track")
            actual = (positions(actor, [horizon])[0] - in_map(loc["state"].projection, frame)) @ normal
            current.update({
                "control_elapsed_s": rounded(frame.elapsed), "scan_elapsed_s": rounded(frame.scan_stamp - begin),
                "path_revision": frame.revision, "track_id": int(loc["track"].track_id),
                "acquired": acquired, "proposed_side_sign": int(loc["sign"]),
                "incumbent_m": rounded(loc["incumbent"]), "acquired_side_m": rounded(loc["self"].offset) if acquired else None,
                "fit_span_s": rounded(np.ptp(times)), "fit_samples": len(times),
                "measured_track_radius_m": rounded(loc["track"].radius), "along_m": rounded(loc["along"]),
                "cross_m": rounded(loc["cross"]), "closing_mps": rounded(loc["closing"]),
                "estimated_lateral_mps": rounded(loc["lateral"]), "observed_actor_lateral_mps": rounded(true_lateral_v),
                "encounter_horizon_s": rounded(loc["encounter"]), "predicted_lateral_m": rounded(loc["predicted"]),
                "observed_actor_lateral_at_horizon_m": rounded(actual),
                "observed_actor_to_incumbent_at_horizon_m": rounded(abs(actual - loc["incumbent"])),
                "prior_visible": bool(loc["prior_visible"]) if "prior_visible" in loc else None,
                "sustained": bool(loc["sustained"]) if "sustained" in loc else None,
                "threatens": bool(loc["threatens"]) if "threatens" in loc else None,
            })
            evidence["first_tracked_pass_or_retention"] = dict(current)
        if (code is observed.__code__ and result is False and frame.recorded_mode == "YIELD"
                and "first_yield_failed_sweep" not in evidence
                and call.f_back.f_code is scope["visible_passing_aim"].__code__):
            evidence["first_yield_failed_sweep"] = {
                "control_elapsed_s": rounded(frame.elapsed), "source": "scan_detour.py",
                "return_line": call.f_lineno, "leg_index_zero_based": loc.get("index"),
                "observed_segment_clearance_m": rounded(call.f_globals["clearance"](loc["points"] - loc["start"], loc["leg"])),
            }

    def wrap(method):
        def invoke(*args, **kwargs):
            sys.setprofile(trace)
            try:
                return method(*args, **kwargs)
            finally:
                sys.setprofile(None)
        return invoke

    with patch.object(guide.oncoming, "target", wrap(guide.oncoming.target)):
        return advance(guide, frame, previous)


def replay(directory, run, end, actor):
    guides = {rev: guidance(rev)() for rev in (OLD, NEW)}
    findings = {rev: {"retention_check_calls": 0} for rev in guides}
    previous_map = None
    errors = []
    modes = Counter()
    changed = []
    pass_starts = []
    previous_mode = None
    native = run["autonomy_commit"]
    begin = run["goal_stamp"]
    cutoff = min(28., end - begin)
    for frame in frames(directory, run, 0., cutoff, include_retained=True, raw_beams=True, include_warmup=True):
        if previous_map is None and guides[native].straight_corridor(frame.path, frame.goal):
            previous_map = in_map(frame.path, frame)
        previous = in_odom(previous_map, frame) if previous_map is not None else None
        targets = {rev: traced_step(guide, frame, previous, begin, actor, findings[rev])
                   for rev, guide in guides.items()}
        if not frame.actor_target or any(v is None for v in targets.values()):
            continue
        if frame.recorded_mode == "PASS" and previous_mode != "PASS":
            pass_starts.append({"elapsed_s": rounded(frame.elapsed), "replayed_incumbent_m": rounded(guides[native].offset)})
        previous_mode = frame.recorded_mode
        modes[(frame.recorded_mode, guides[native].mode)] += 1
        errors.append(np.abs(np.subtract(targets[native], frame.measured_target)))
        if max(abs(np.subtract(targets[OLD], targets[NEW]))) > TOL:
            changed.append(frame.elapsed)
    errors = np.asarray(errors)
    return {
        "window_elapsed_s": [0., rounded(cutoff)], "compared_ready_target_ticks": len(errors),
        "recorded_pass_onsets_on_ready_targets": pass_starts,
        "native_revision_vs_recorded_target": {
            "matching_ticks": int(np.sum(np.max(errors, axis=1) <= TOL)),
            "max_abs_error_linear_mps_angular_radps": [float(v) for v in errors.max(axis=0)],
            "native_vs_replayed_navigation_mode_mismatch_ticks": sum(n for (a, b), n in modes.items() if a != b),
        },
        "across_revisions_different_target_ticks": len(changed),
        "across_revisions_first_difference_elapsed_s": rounded(changed[0]) if changed else None,
        "diagnostics_by_revision": {rev[:7]: evidence for rev, evidence in findings.items()},
    }


def trial(session, suffix, revision):
    rel = Path(".cowork/m5") / session / "output/study/development" / ("dev-passage-east-" + suffix)
    directory = ROOT / rel
    run = json.loads((directory / "run.json").read_bytes())
    episode, = csv.DictReader((directory / "episodes.csv").read_text().splitlines())
    assert (run["status"] == "recorded" and episode["run_id"] == run["run_id"]
            and run["autonomy_commit"] == revision and run["comparison"]["source_overrides"] == {})
    raw = [directory / name for name in ("run.json", "actor.jsonl", "episodes.csv", "episodes.events.jsonl", "replay.jsonl")]
    bag = sorted(p for p in (directory / "bag").iterdir() if p.is_file())
    hashes = {str(p.relative_to(directory)): sha256_file(p) for p in raw + bag}
    streams = signals(directory / "bag", {p.name: hashes["bag/" + p.name] for p in bag})
    begin = run["goal_stamp"]
    end = float(episode["ended"])
    assert begin == float(episode["started"])
    cutoff = min(begin + 28., end)
    health = [r for r in streams["learned_planner/health"] if begin <= r["stamp"] <= cutoff]
    arbiter = [r for r in streams["cmd_arbiter/state"] if begin <= r["stamp"] <= cutoff]
    course = physical_track(directory, STORE)
    observed = {r["elapsed"]: r["world_xy"] for line in (directory / "actor.jsonl").read_text().splitlines()
                if (r := json.loads(line))["action"] == "observed"}
    actor = np.array(sorted((t, *xy) for t, xy in observed.items()))
    actor[:, 1:] -= MAP_IN_WORLD[:2]
    contact = episode["collision"] == "1"
    actor_abs = actor.copy()
    actor_abs[:, 0] += begin
    measured = measure_passage(course, actor_abs, run["start"], run["goal"], run["actor"]["size"], begin, end, contact)
    if contact:
        recent = np.r_[end - .2, course[(end - .2 < course[:, 0]) & (course[:, 0] < end), 0], end]
        speed = np.sum(np.linalg.norm(np.diff(positions(course, recent), axis=0), axis=1)) / .2
        measured.update(robot_speed_before_contact_mps=rounded(speed), stationary_contact=bool(speed < .03))
    events = [e for line in (directory / "episodes.events.jsonl").read_text().splitlines()
              if (e := json.loads(line)).get("collision") is True and e.get("kind") == "contact"]
    return {
        "raw_directory": str(rel), "run_id": run["run_id"], "revision": revision, "sha256": hashes,
        "runtime": {k: run["comparison"][k] for k in ("docker_image_id", "upstream", "seed", "hashes", "candidate_launch")},
        "goal_stamp_sim_s": begin, "terminal_elapsed_s": rounded(end - begin), "termination": episode["termination_reason"],
        "arrived": episode["arrived"] == "1", "contact_pairs_at_first_event": events[0]["pairs"] if events else [],
        "first_contact_elapsed_s": rounded(events[0]["time"] - begin) if events else None,
        "physical": measured,
        "health_navigation_mode": sequence(health, "navigation_mode", begin),
        "health_shield_mode": sequence(health, "shield_mode", begin),
        "arbiter_authority": sequence(arbiter, "state", begin),
        "last_command_above_0p02_mps_before_contact_elapsed_s": rounded(max(r["stamp"] - begin for r in arbiter if r["command"][0] > .02)) if contact else None,
        "fixed_input": replay(directory, run, end, actor),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    entries = [trial(*item) for item in TRIALS]
    assert all(entry["runtime"] == entries[0]["runtime"] for entry in entries)
    report = {
        "schema": "m6-seventh-public-east-posthoc-v1",
        "scope": "Four selected closed public native development trials. No new trajectories, admission evidence or prospective performance estimates.",
        "clock": "Times are Gazebo simulation seconds after the recorded goal stamp. Actor fits use original scan stamps. Native health and arbiter transitions are shown through min(28 s, terminal).",
        "units": "Lateral coordinates use the signed normal to the frozen local route tangent at acquisition. Actor positions are observed Gazebo poses in the map frame. Actor and robot separations are centre-to-centre.",
        "finding": "The actor moved longitudinally in all four trials. At side selection, the estimated lateral velocity of the visible LiDAR face reversed the proposed side on the two native collisions. The seventh guard retained the original side on the sixth collision tape. The seventh collision tape had a curved local A*; the straight-aisle guard was never called and the downstream crossing test accepted the apparent lateral drift. The robot subsequently lost measured clearance and stopped before contact. The two seventh arrivals kept their original side.",
        "interpretation": "These development recordings identify an estimation and side-selection failure under the fixed model and safety limits. Same-route arrivals demonstrate feasible passage in the simulator. Fixed-tape replay does not establish an alternate outcome, a retraining benefit, or a need for GPU compute.",
        "replay": {"command_from_repository_root": "PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner:scripts/m6 python /path/to/replay_seventh_east.py --out RESULT.json",
                   "helper_snapshot": "1e2c05feb87d860dff3e4a90c9aeba15c1b0f611",
                   "rosbags_tested_version": "0.10.11", "rosbags_reader_sha256": sha256_file(Path(reader.__file__)),
                   "numpy_version": np.__version__, "target_match_abs_tolerance_per_component": TOL,
                   "limitation": "Replay reuses recorded policy proposals, TF, odometry, LiDAR and A*. A different command on these inputs does not establish a different closed-loop outcome."},
        "common_runtime": entries[0].pop("runtime"), "rows": entries,
    }
    for entry in entries[1:]:
        entry.pop("runtime")
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
