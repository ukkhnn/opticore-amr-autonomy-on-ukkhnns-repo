"""Inspect two completed native development passes of candidate 126ac73.

With rosbags 0.10.11 installed, run from the repository root:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/audit_native_passes.py --out NEW.json
"""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path

import numpy as np

from audit_hybrid_commands import signals
from forklift_distance_budget import first_crossing
from replay_forklift_replan import acquisition, frames, load_controller, sha256_file
from replay_moving_pass import in_map, in_odom, selected_target
from replay_survey_reacquisition import MAP_IN_WORLD, interpolate, observations

SESSION = "live-UP3DUPdB"


def approach(directory, run, start, end, truth):
    times = np.array([start, *(t for t, _ in truth if start < t < end), end])
    xy = np.array([interpolate(truth, t)[:2] for t in times])
    dist = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    speed = dist / np.diff(times)
    if run["id"] == "train-headon":
        x = -xy[:, 0]
        first, last = (first_crossing(x, -v, times) for v in (7., 12.))
        with (directory / "actor.jsonl").open() as stream:
            measured = [a for line in stream if (a := json.loads(line))["action"] == "observed"
                        and start <= run["goal_stamp"] + a["elapsed"] <= end]
        nearest = None
        for a in measured:
            t = run["goal_stamp"] + a["elapsed"]
            centre = np.asarray(a["world_xy"]) - MAP_IN_WORLD[:2]
            robot = np.asarray(interpolate(truth, t)[:2])
            separation = math.dist(robot, centre)
            if nearest is None or separation < nearest[0]:
                nearest = separation, t, robot, centre
        if nearest is None:
            raise ValueError("missing actor observations within the episode")
        separation, t, robot, centre = nearest
        detail = {"elapsed_at_closest_observed_actor_s": round(t - start, 3),
                  "robot_map_xy_m": np.round(robot, 4).tolist(), "actor_map_xy_m": np.round(centre, 4).tolist(),
                  "minimum_observed_centre_separation_m": round(separation, 4), "actor_samples": len(measured),
                  "physical_pass_side": "south" if robot[1] < centre[1] else "north"}
        section = [7., 12.]
    else:
        first, last = (first_crossing(xy[:, 0], x, times) for x in (14., 7.))
        if last is None:
            raise ValueError("missing physical crossing at the forklift")
        robot = interpolate(truth, last)[:2]
        detail = {"elapsed_at_forklift_x7_s": round(last - start, 3), "robot_map_xy_m": np.round(robot, 4).tolist(),
                  "forklift_map_xy_m": [7., 15.], "physical_pass_side": "south" if robot[1] < 15. else "north"}
        section = [14., 7.]
    if first is None or last is None or first >= last:
        raise ValueError("missing ordered physical approach crossings")
    weights = np.maximum(0., np.minimum(times[1:], last) - np.maximum(times[:-1], first))
    forward_x = np.sign(section[1] - section[0])
    reverse_speed = np.maximum(-forward_x * np.diff(xy[:, 0]) / np.diff(times), 0.)
    within_section = (times >= first) & (times <= last)
    section_y = [interpolate(truth, first)[1], *xy[within_section, 1], interpolate(truth, last)[1]]
    return {"elapsed_s": round(end - start, 3), "terminal_ground_truth_map_xy_m": np.round(xy[-1], 4).tolist(),
            "physical_goal_error_m": round(math.dist(xy[-1], run["goal"]), 4), "section_x_m": section,
            "section_duration_s": round(last - first, 3), "section_travel_m": round(float(speed @ weights), 3),
            "section_travel_against_goal_x_m": round(float(reverse_speed @ weights), 3),
            "section_min_max_map_y_m": np.round([min(section_y), max(section_y)], 4).tolist(),
            "section_seconds_below_0p03mps": round(float(weights[speed < .03].sum()), 3), **detail}


def replay(directory, run, start, end, baseline, candidate):
    old, new = baseline(), candidate()
    previous_map = None
    counts = Counter()
    recorded_modes, sides = Counter(), Counter()
    errors, disagreements = [], []
    for f in frames(directory, run, begin=0., end=end - run["goal_stamp"], include_retained=True, raw_beams=True):
        if previous_map is None and old.straight_corridor(f.path, f.goal):
            previous_map = in_map(f.path, f)
        previous = in_odom(previous_map, f) if previous_map is not None else None
        before = selected_target(old, f, previous, False)
        after = selected_target(new, f, previous, True)
        if not start <= f.now <= end:
            continue
        recorded_modes[f.recorded_mode] += 1
        counts["normal_ticks"] += 1
        counts["mode_matches_health"] += new.mode == f.recorded_mode
        counts["different_target_from_baseline"] += int(np.any(np.abs(np.subtract(before, after)) > .0002))
        counts["moving_side_lock_active"] += new.moving_pass is not None and new.moving_pass.active
        counts["wide_detour_active"] += new.detour.origin is not None
        counts["live_astar_handoff_active"] += new.detour.live_passage and not new.detour.blocked
        if new.mode == "PASS" and new.offset:
            sides["positive_route_offset" if new.offset > 0. else "negative_route_offset"] += 1
        error = np.abs(np.subtract(after, f.measured_target))
        errors.append(error)
        if np.max(error) > .0002:
            disagreements.append({"elapsed_s": round(f.now - start, 3), "recorded_mode": f.recorded_mode,
                                  "replayed_v_w": np.round(after, 5).tolist(),
                                  "recorded_v_w": np.round(f.measured_target, 5).tolist()})
    error = np.asarray(errors)
    return {**dict(counts), "recorded_modes": dict(recorded_modes),
            "reconstructed_pass_signs": dict(sides), "target_matches_health_within_0p0002":
                int(np.count_nonzero(np.max(error, axis=1) <= .0002)),
            "max_abs_target_error_v_w": np.round(error.max(axis=0), 6).tolist(),
            "out_of_tolerance_targets": disagreements}


def audit(mission, baseline, candidate, revision):
    directory, run, source = acquisition(SESSION, mission)
    trial, = (t for t in json.loads((directory.parent / "report.json").read_text())["trials"] if t["run_id"] == run["run_id"])
    with (directory / "episodes.csv").open() as stream:
        episode, = csv.DictReader(stream)
    extra = {p: sha256_file(directory / p) for p in ("episodes.csv", "episodes.events.jsonl", "actor.jsonl")}
    if (run["comparison"]["autonomy_revision"] != revision or run["comparison"]["source_overrides"]
            or run["comparison"]["arm"] != "operational" or episode["run_id"] != run["run_id"]
            or extra["episodes.events.jsonl"] != trial["events_sha256"] or extra["actor.jsonl"] != trial["actor_sha256"]):
        raise ValueError("development raw sources differ from finalized acquisition")
    with (directory / "episodes.events.jsonl").open() as stream:
        contacts = [e for line in stream if (e := json.loads(line))["kind"] in {"contact", "initial_contact"}]
    if (episode["collision_known"] != "1" or not contacts
            or any(e["run_id"] != run["run_id"] or e["source"] != "gazebo_contacts" for e in contacts)):
        raise ValueError("incomplete contact witness")
    start, end = float(episode["started"]), float(episode["ended"])
    _, _, truth, _, _ = observations(directory)
    physical = approach(directory, run, start, end, truth)
    if abs(physical["physical_goal_error_m"] - source["recorded_physical_goal_error_m"]) > .0001:
        raise ValueError("physical terminal geometry differs from report")
    command = signals(directory / "bag", source["sha256"]["bag"])
    if [a["command"] for a in command["cmd_arbiter/state"]] != command["cmd_vel"]:
        raise ValueError("final actuator commands differ from the stamped arbiter stream")
    source["sha256"].update(extra)
    return {**source, "physical": physical, "recorded_arbiter_commands_matching_cmd_vel": len(command["cmd_vel"]),
            "minimum_scan_clearance_m": round(float(episode["minimum_clearance"]), 4),
            "fallbacks": int(episode["fallback_count"]), "missed_inference_deadlines": int(episode["deadline_misses"]),
            "gazebo_contact_samples": len(contacts), "samples_in_contact": sum(e["collision"] for e in contacts),
            "maximum_cumulative_contacts": max(e["collision_events"] for e in contacts),
            "replay": replay(directory, run, start, end, baseline, candidate)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    old, baseline = load_controller("acab8b4", with_guidance=True)
    new, candidate = load_controller("126ac73", with_guidance=True)
    result = {
        "method": "Physical times and distances use the original Gazebo ground-truth stream. Compare the robot and "
                  "observed moving actor at the same ROS stamp. Determine forklift flank at the first decreasing x=7 m "
                  "crossing in map coordinates. Planner health records the navigation mode and pre-shield target. The "
                  "moving-pass latch is internal, so reconstruct it from the recorded A*, LiDAR, actor proposals and "
                  "poses using frozen code and check its output against health at all normal in-episode ticks.",
        "baseline": baseline, "candidate": candidate,
        "replay_sha256": {p: sha256_file(Path(__file__).with_name(p)) for p in
                          ("audit_native_passes.py", "forklift_distance_budget.py", "replay_forklift_replan.py",
                           "replay_survey_reacquisition.py", "replay_moving_pass.py", "audit_hybrid_commands.py")},
        "trials": [audit(mission, old, new, candidate["revision"]) for mission in ("train-headon", "selection-static")]}
    with args.out.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
