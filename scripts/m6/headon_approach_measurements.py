"""Physical measurements from the four archived train-headon approaches."""
import csv
import json
import math

import numpy as np

from forklift_distance_budget import first_crossing
from replay_forklift_replan import ROOT, sha256_file
from replay_survey_reacquisition import MAP_IN_WORLD, interpolate, observations


def measure(directory, run, row):
    run_id = run["run_id"]
    archive = json.loads((ROOT / "experiments/m6/confirmation-pilots.json").read_text())
    trial, = (t for session in archive["sessions"] for t in session["trials"] if t.get("run_id") == run_id)
    report = json.loads((directory.parent / "report.json").read_text())
    acquired, = (t for t in report["trials"] if t["run_id"] == run_id)
    names = ("actor.jsonl", "episodes.events.jsonl", "episodes.csv")
    hashes = {name: sha256_file(directory / name) for name in names}
    if (run["id"] != "train-headon" or row["run_id"] != run_id
            or hashes["actor.jsonl"] != acquired["actor_sha256"]
            or hashes["episodes.events.jsonl"] != acquired["events_sha256"]
            or any(hashes[name] != trial["raw_files_sha256"][name] for name in names)):
        raise ValueError(f"head-on acquisition identity or file digest mismatch in {directory}")
    with (directory / "episodes.csv").open(newline="") as stream:
        episode, = csv.DictReader(stream)
    if episode["run_id"] != run_id or episode["collision_known"] != "1":
        raise ValueError(f"missing episode identity or contact coverage in {directory}")
    start, end = float(episode["started"]), float(episode["ended"])
    with (directory / "episodes.events.jsonl").open() as stream:
        events = [json.loads(line) for line in stream]
    if any(event["run_id"] != run_id for event in events):
        raise ValueError(f"event stream contains a different run in {directory}")
    contact = [e for e in events if e["kind"] in {"initial_contact", "contact"}]
    if not contact or any(e["source"] != "gazebo_contacts" for e in contact):
        raise ValueError(f"missing Gazebo contacts in {directory}")
    clearance = min(e["minimum_clearance"] for e in events if e["kind"] == "scan" and e["minimum_clearance"] is not None)
    if not math.isclose(clearance, float(episode["minimum_clearance"]), abs_tol=1e-6):
        raise ValueError(f"scan minimum differs from episode score in {directory}")

    _, _, truth, _, _ = observations(directory)
    times = np.array([start] + [t for t, _ in truth if start < t < end] + [end])
    xy = np.array([interpolate(truth, t)[:2] for t in times])
    delta = np.diff(xy, axis=0)
    durations = np.diff(times)
    v = np.linalg.norm(delta, axis=1) / durations
    westward_speed = np.maximum(0., -delta[:, 0] / durations)
    elapsed = times - start
    splits = [first_crossing(-xy[:, 0], -x, elapsed) for x in (7, 12, 47)]
    if any(t is None for t in splits) or not splits[0] < splits[1] < splits[2]:
        raise ValueError(f"missing eastward section crossing in {directory}")
    segments = {}
    for label, begin, finish in zip(("x7_to_12", "x12_to_47"), splits, splits[1:]):
        weights = np.maximum(0., np.minimum(elapsed[1:], finish) - np.maximum(elapsed[:-1], begin))
        segments[label] = {"time_s": round(finish - begin, 3), "travel_m": round(float(weights @ v), 3),
                           "westward_travel_m": round(float(weights @ westward_speed), 3),
                           "speed_below_0.03_s": round(float(weights[v < .03].sum()), 3)}
    goal_error = math.dist(xy[-1], run["goal"])
    if not math.isclose(goal_error, row["recorded_physical_goal_error_m"], abs_tol=1e-4):
        raise ValueError(f"terminal ground truth differs from acquisition score in {directory}")

    # Use observed actor positions from Gazebo, paired to interpolated robot truth at that stamp.
    with (directory / "actor.jsonl").open() as stream:
        actors = [a for line in stream if (a := json.loads(line))["action"] == "observed"
                  and start <= run["goal_stamp"] + a["elapsed"] <= end]
    closest = None
    for a in actors:
        stamp = run["goal_stamp"] + a["elapsed"]
        robot = interpolate(truth, stamp)[:2]
        actor = np.asarray(a["world_xy"]) - MAP_IN_WORLD[:2]
        separation = math.dist(robot, actor)
        if closest is None or separation < closest[0]:
            closest = separation, stamp - start, robot, actor
    if closest is None:
        raise ValueError(f"missing measured actor positions in {directory}")
    separation, time, robot, actor = closest
    return {"sha256": hashes, "actor_specification": run["actor"], "observed_actor_poses": len(actors),
            "closest_observed_actor": {"centre_distance_m": round(separation, 4), "elapsed_s": round(time, 3),
                                       "robot_map_xy_m": np.round(robot, 4).tolist(),
                                       "actor_map_xy_m": np.round(actor, 4).tolist()},
            "contact_samples": len(contact), "active_contact_samples": sum(bool(e["collision"]) for e in contact),
            "maximum_cumulative_contact_events": max(e["collision_events"] for e in contact),
            "minimum_scan_clearance_m": round(clearance, 4), "physical_goal_error_m": round(goal_error, 4),
            "physical_sections": segments}
