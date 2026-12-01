"""Reconstruct the measured Gazebo contact from a completed confirmation row."""
import csv
import json
import math

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

from audit_hybrid_commands import signals
from replay_survey_reacquisition import MAP_IN_WORLD, interpolate, observations, sha256_file


def contact_stream(bag):
    store = get_typestore(Stores.ROS2_HUMBLE)
    with Reader(bag) as reader:
        channels = [c for c in reader.connections if c.topic == "/amr1/m2/contacts"]
        return [json.loads(store.deserialize_cdr(raw, connection.msgtype).data)
                for connection, _, raw in reader.messages(connections=channels)]


def measure(directory, row):
    run = json.loads((directory / "run.json").read_text())
    names = {"run.json": "run_sha256", "episodes.events.jsonl": "events_sha256", "actor.jsonl": "actor_sha256"}
    hashes = {name: sha256_file(directory / name) for name in names}
    if (row["directory"] != directory.name or row["run_id"] != run["run_id"] or row["outcome"] != "collision"
            or any(hashes[name] != row[key] for name, key in names.items())):
        raise ValueError(f"collision row or acquisition hash mismatch in {directory}")
    with (directory / "episodes.csv").open() as stream:
        episode, = csv.DictReader(stream)
    if episode["run_id"] != run["run_id"] or episode["termination_reason"] != "COLLISION":
        raise ValueError("recorder and confirmation result disagree")
    hashes["episodes.csv"] = sha256_file(directory / "episodes.csv")
    begin, end = float(episode["started"]), float(episode["ended"])
    data = signals(directory / "bag", row["bag_sha256"])
    arbiter = data["cmd_arbiter/state"]
    if [a["command"] for a in arbiter] != data["cmd_vel"]:
        raise ValueError("recorded arbiter commands disagree with final Twist messages")
    health = {round(h["stamp"], 6): h for h in data["learned_planner/health"]}
    truth = observations(directory)[2]
    contacts = [c for c in contact_stream(directory / "bag") if c["stamp"] >= begin - 1e-7]
    if any(c["source"] != "gazebo_contacts" or not c["actor_pose_valid"] or c["actor_world_xy"] is None
           for c in contacts):
        raise ValueError("incomplete Gazebo contact or actor observations")
    with (directory / "actor.jsonl").open() as stream:
        actor_records = [json.loads(line) for line in stream]
    by_stamp = {round(c["stamp"], 6): c["actor_world_xy"] for c in contacts}
    measured = [a for a in actor_records if a["action"] == "observed"]
    if not measured or any(by_stamp.get(round(run["goal_stamp"] + a["elapsed"], 6)) != a["world_xy"] for a in measured):
        raise ValueError("actual actor observations differ between contact bag and actor log")
    with (directory / "episodes.events.jsonl").open() as stream:
        reported = [e for line in stream if (e := json.loads(line))["kind"] == "contact" and e["collision"]]
    active = [c for c in contacts if c["collision"]]
    onset, last = active[0], active[-1]
    hit = onset["stamp"]
    if (not reported or abs(reported[0]["time"] - hit) > 1e-6 or abs(end - hit) > 1e-6 or
            reported[0]["pairs"] != onset["pairs"] or reported[0]["collision_events"] != onset["collision_events"]):
        raise ValueError("episode termination differs from the first recorded contact")

    def latest(items, t):
        return next(item for item in reversed(items) if item["stamp"] <= t + 1e-7)

    def robot_at(c):
        return np.array(interpolate(truth, c["stamp"]))

    def actor_at(c):
        return np.asarray(c["actor_world_xy"]) - MAP_IN_WORLD[:2]

    def separation(c):
        return math.dist(robot_at(c)[:2], actor_at(c))

    def sample(c):
        t = c["stamp"]
        pose, actor = robot_at(c), actor_at(c)
        approach = actor - pose[:2]
        bearing = math.remainder(math.atan2(approach[1], approach[0]) - pose[2], math.tau)
        previous_pose = interpolate(truth, t - .2)
        prior_actor = latest(contacts, t - 1.)
        actor_velocity = (actor - actor_at(prior_actor)) / (t - prior_actor["stamp"])
        command = latest(arbiter, t)
        producer = health[round(command["report_stamp"], 6)]
        return {"elapsed_s": round(t - begin, 3), "robot_map_xy_yaw": np.round(pose, 4).tolist(),
                "robot_centre_speed_mps": round(math.dist(previous_pose[:2], pose[:2]) / .2, 4),
                "robot_yaw_rate_radps": round(math.remainder(pose[2] - previous_pose[2], math.tau) / .2, 4),
                "actor_map_xy_m": np.round(actor, 4).tolist(), "actor_map_velocity_mps": np.round(actor_velocity, 4).tolist(),
                "centre_distance_m": round(separation(c), 4), "actor_bearing_in_robot_deg": round(math.degrees(bearing), 2),
                "contact": c["collision"], "counter": c["collision_events"], "mode": producer["navigation_mode"],
                "shield": command["shield_mode"], "arbiter": command["state"],
                "target_v_w": np.round(producer["target"], 4).tolist(),
                "final_v_w": np.round(command["command"], 4).tolist()}

    last_clear = latest([c for c in contacts if not c["collision"]], hit)
    nearest = min(contacts, key=separation)
    inside = min((c for c in contacts if c["stamp"] <= end), key=separation)
    preimpact = [a for a in arbiter if begin <= a["stamp"] <= hit]
    last_forward = max(i for i, a in enumerate(preimpact) if a["command"][0] != 0.)
    zero_since = preimpact[last_forward + 1]["stamp"] if last_forward + 1 < len(preimpact) else None
    times = [latest(contacts, hit - 3.), latest(contacts, hit - 1.), last_clear, onset, nearest, last]
    release = next((c["stamp"] for c in contacts if c["stamp"] > last["stamp"] and not c["collision"]), None)
    last_step = next(a for a in reversed(actor_records)
                     if a["action"] == "set_pose" and run["goal_stamp"] + a["elapsed"] <= hit)
    return {"sha256": {**hashes, "bag": row["bag_sha256"]}, "matched_actor_observations": len(measured),
            "method": "Centre separation at Gazebo contact-message stamps with interpolated robot ground truth. "
                      "Robot speed and yaw rate use the preceding 0.2 s. Actor velocity averages observed set-pose "
                      "motion from the last sample at least 1 s earlier. Health is joined to the published Twist "
                      "through the producing report stamped by the arbiter.",
            "actor_step_before_first_contact": {"elapsed_s": round(run["goal_stamp"] + last_step["elapsed"] - begin, 3),
                                                 "requested_map_xy_m": np.round(last_step["map_xy"], 4).tolist()},
            "matched_final_twists": len(arbiter), "pairs": onset["pairs"], "active_samples": len(active),
            "counters_before_first_last": [last_clear["collision_events"], onset["collision_events"], last["collision_events"]],
            "first_last_active_elapsed_s": [round(hit - begin, 3), round(last["stamp"] - begin, 3)],
            "first_observed_clear_after_last_active_s": round(release - begin, 3) if release is not None else None,
            "final_contact_stream_elapsed_s": round(contacts[-1]["stamp"] - begin, 3),
            "continuous_zero_linear_command_before_contact_s": round(hit - zero_since, 3) if zero_since is not None else 0.,
            "minimum_centre_separation_through_episode_m": round(separation(inside), 4),
            "minimum_centre_separation_through_recording_m": round(separation(nearest), 4),
            "minimum_centre_separation_elapsed_s": round(nearest["stamp"] - begin, 3),
            "samples": [sample(c) for c in times]}
