"""Post-study motion diagnosis of the completed 192-pair primary confirmation.

PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/diagnose_confirmation_motion.py --out NEW.json
Requires the original study directory and rosbags 0.10.11.
"""
import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

from audit_hybrid_commands import signals
from forklift_distance_budget import first_crossing
from replay_forklift_replan import ROOT, sha256_file
from replay_localization import MAP_IN_WORLD, seconds

STUDY = ROOT / ".cowork/m6/confirmation/primary"
MISSIONS = ("confirm-crossing", "confirm-head_on")


def distribution(values):
    lo, q1, median, q3, hi = np.quantile(values, [0., .25, .5, .75, 1.])
    return [round(float(x), 4) for x in (lo, q1, median, q3, hi)]


def physical_track(directory, store):
    with Reader(directory / "bag") as reader:
        matches = [c for c in reader.connections if c.topic == "/amr1/ground_truth"]
        if not matches or any(c.msgtype != "nav_msgs/msg/Odometry" for c in matches):
            raise ValueError(f"missing ground truth in {directory}")
        track = {}
        for connection, _, raw in reader.messages(connections=matches):
            msg = store.deserialize_cdr(raw, connection.msgtype)
            if msg.header.frame_id.lstrip("/") != "world":
                raise ValueError("ground truth not in world frame")
            p = msg.pose.pose.position
            track[seconds(msg.header)] = (p.x - MAP_IN_WORLD[0], p.y - MAP_IN_WORLD[1])
    return np.asarray(sorted((t, *point) for t, point in track.items()))


def measure(directory, row, store):
    run = json.loads((directory / "run.json").read_text())
    with (directory / "episodes.csv").open() as stream:
        episode, = csv.DictReader(stream)
    start, end = float(episode["started"]), float(episode["ended"])
    if (run["run_id"] != row["run_id"] or episode["run_id"] != row["run_id"] or run["id"] != row["mission"]
            or episode["termination_reason"] != row["detail"] or sha256_file(directory / "run.json") != row["run_sha256"]
            or not math.isclose(end-start, row["elapsed_s"], abs_tol=1e-6)):
        raise ValueError(f"episode differs from primary result in {directory}")
    data = signals(directory / "bag", row["bag_sha256"])
    arbiter = data["cmd_arbiter/state"]
    common = min(len(arbiter), len(data["cmd_vel"]))
    commands_match = [a["command"] for a in arbiter[:common]] == data["cmd_vel"][:common]
    arbiter = sorted((a for a in arbiter if start <= a["stamp"] <= end), key=lambda a: a["stamp"])
    health = sorted((h for h in data["learned_planner/health"] if start <= h["stamp"] <= end), key=lambda h: h["stamp"])
    recent = [h for h in health if h["stamp"] >= end - 5.]
    track = physical_track(directory, store)
    t = track[:, 0]
    if not t[0] <= start < end <= t[-1] or min(abs(t - end)) > .10:
        raise ValueError("missing terminal ground truth bracket")
    query = np.r_[start, t[(t > start) & (t < end)], end]
    xy = np.column_stack([np.interp(query, t, track[:, i]) for i in (1, 2)])
    steps = np.diff(query)
    distance = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    speed = distance / steps
    error = math.dist(xy[-1], run["goal"])
    if not math.isclose(error, row["physical_goal_error_m"], abs_tol=1e-5):
        raise ValueError("physical terminal distance differs from published result")
    weights = np.maximum(0., query[1:] - np.maximum(query[:-1], end - .5))
    modes = Counter(h["navigation_mode"] for h in recent)
    with (directory / "actor.jsonl").open() as stream:
        actor = [a for line in stream if (a := json.loads(line))["action"] == "observed"
                 and start <= run["goal_stamp"] + a["elapsed"] <= end]
    if not actor or sha256_file(directory / "actor.jsonl") != row["actor_sha256"]:
        raise ValueError("missing original actor observations")
    stamps = run["goal_stamp"] + np.array([a["elapsed"] for a in actor])
    centres = np.asarray([a["world_xy"] for a in actor]) - MAP_IN_WORLD[:2]
    robot = np.column_stack([np.interp(stamps, t, track[:, i]) for i in (1, 2)])
    actor_distance = np.linalg.norm(centres - robot, axis=1)
    if end - stamps[-1] > .25:
        raise ValueError("stale terminal actor position")
    axis = np.asarray(run["goal"]) - run["start"]
    axis /= np.linalg.norm(axis)
    progress = (xy - run["start"]) @ axis
    at15 = first_crossing(-progress, -15., query - start)
    at30 = first_crossing(-progress, -30., query - start)
    return {"time_to_15m_progress": at15,
            "time_between_15m_and_30m_progress": at30 - at15 if at30 is not None and at15 is not None else None,
            "repeat": row["repeat"], "command_prefix_match": commands_match, "distance": error, "elapsed": end-start, "travel": float(sum(distance)),
            "last_speed": float(speed @ weights / .5),
            "last5_stationary": float(speed @ np.maximum(0., query[1:] - np.maximum(query[:-1], end-5.))) < .10,
            "last5_mode": modes.most_common(1)[0][0],
            "last5_zero_target_fraction": sum(h["target"] is not None and abs(h["target"][0]) < .03 for h in recent) / len(recent),
            "nearest_actor": float(actor_distance.min()), "end_actor": float(actor_distance[-1]),
            "end_arbiter": arbiter[-1]["state"]}


def summarize(observations):
    stats = {"count": len(observations)}
    for name, field in (("physical_goal_distance_m", "distance"), ("elapsed_s", "elapsed"),
                        ("physical_travel_m", "travel"), ("speed_final_half_second_mps", "last_speed"),
                        ("nearest_observed_actor_centres_m", "nearest_actor"), ("final_observed_actor_centres_m", "end_actor")):
        stats[name] = distribution([v[field] for v in observations])
    for key in ("time_to_15m_progress", "time_between_15m_and_30m_progress"):
        values = [v[key] for v in observations if v[key] is not None]
        if values:
            stats[key + "_s"] = {"reached": len(values), "quantiles": distribution(values)}
    if len(observations) > 1:
        ordered = sorted(observations, key=lambda r: r["distance"])
        middle = stats["physical_goal_distance_m"][2]
        stats["repeats_at_min_nearest_median_max_goal_distance"] = [
            ordered[0]["repeat"], min(ordered, key=lambda r: abs(r["distance"] - middle))["repeat"], ordered[-1]["repeat"]]
    stats["count_goal_distance_at_most_m"] = {
        str(b): sum(v["distance"] <= b for v in observations) for b in (.4, 1, 2, 5, 10)}
    stats["episodes_with_terminal_speed_at_least_0p35mps"] = sum(v["last_speed"] >= .35 for v in observations)
    stats["episodes_with_terminal_speed_below_0p03mps"] = sum(v["last_speed"] < .03 for v in observations)
    stats["episodes_travelling_under_0p10m_in_last_5s"] = sum(v["last5_stationary"] for v in observations)
    stats["episodes_with_target_below_0p03_on_at_least_90pct_of_last_5s_ticks"] = sum(
        v["last5_zero_target_fraction"] >= .9 for v in observations)
    stats["dominant_navigation_mode_in_last_5s"] = dict(Counter(v["last5_mode"] for v in observations))
    stats["matching_common_prefix_of_bag_arbiter_and_cmd_vel"] = sum(v["command_prefix_match"] for v in observations)
    stats["last_in_episode_arbiter_state"] = dict(Counter(v["end_arbiter"] for v in observations))
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    results = STUDY / "results.json"
    recorded = json.loads(results.read_text())
    rows = recorded["rows"]
    evidence = recorded["plan"]["evidence"]
    chosen = [r for r in rows if r["arm"] == "operational" and r["mission"] in MISSIONS]
    if len(rows) != 384 or len(chosen) != 96 or any(
            sorted(r["repeat"] for r in chosen if r["mission"] == m) != list(range(48)) for m in MISSIONS):
        raise ValueError("not the completed primary confirmation")
    groups = defaultdict(lambda: defaultdict(list))
    store = get_typestore(Stores.ROS2_HUMBLE)
    for row in chosen:
        groups[row["mission"]][row["detail"]].append(measure(STUDY / row["directory"], row, store))
    from confirmation_contact_witness import measure as contact_witness
    collision, = (r for r in rows if r["arm"] == "operational" and r["outcome"] == "collision")
    output = {
        "scope": "Post-study description of the frozen candidate's 96 head-on and crossing slots within the completed "
                 "192-pair primary stage. The original outcomes and goal criteria are retained. Each slot uses the "
                 "final attempt and is identified by mission, arm and repeat in the hash-pinned primary results.",
        "method": "Interpolate map-frame Gazebo ground truth at recorder start/end, summing displacement between "
                  "successive samples. Compute terminal speed from travel over the final 0.5 s. Actor distances pair "
                  "observed Gazebo actor centres at their own stamps with interpolated robot centres. Last-five-second "
                  "mode uses the most frequent recorded health mode. Progress is displacement along the actual start–goal axis. Compare recorded arbiter and final cmd_vel sequences over their common bag prefix.",
        "primary": {"directory": str(STUDY.relative_to(ROOT)), "results_sha256": sha256_file(results),
                    "plan_sha256": sha256_file(STUDY / "plan.json"), "assessment_sha256": sha256_file(STUDY / "assessment.json"),
                    "acquisition_revision": evidence["autonomy_revision"], "manifest_sha256": evidence["mission_manifest_sha256"],
                    "protocol_sha256": evidence["protocol_sha256"], "operational_weights_sha256": evidence["hashes"]["weights.npz"]},
        "quantile_order": ["min", "p25", "p50", "p75", "max"],
        "mission_by_recorded_termination": {m: {d: summarize(v) for d, v in sorted(groups[m].items())} for m in MISSIONS},
        "candidate_contact": {"directory": collision["directory"], "mission": collision["mission"],
                              "repeat": collision["repeat"], "run_id": collision["run_id"],
                              **contact_witness(STUDY / collision["directory"], collision)},
        "analysis_sha256": {p: sha256_file(Path(__file__).with_name(p)) for p in
                            ("diagnose_confirmation_motion.py", "confirmation_contact_witness.py", "audit_hybrid_commands.py", "forklift_distance_budget.py")}}
    with args.out.open("x") as stream:
        stream.write(json.dumps(output, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
