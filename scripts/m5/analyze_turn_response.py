#!/usr/bin/env python3
"""Measure wheel and EKF twist lag against independent development-bag ground truth."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


def digest(path):
    with path.open("rb") as src:
        checksum = hashlib.sha256()
        for block in iter(lambda: src.read(1048576), b""):
            checksum.update(block)
    return checksum.hexdigest()


def analyze(run):
    with (run / "episodes.csv").open() as stream:
        legs = list(csv.DictReader(stream))
    if not legs or any(r["scenario_id"] != "m5-train-transport" for r in legs):
        raise ValueError("expected a development transport run")
    start, end = float(legs[-1]["started"]), float(legs[-1]["ended"])
    channels = {"/amr1/" + suffix: [] for suffix in ("odom", "odometry/filtered", "ground_truth")}
    store = get_typestore(Stores.ROS2_HUMBLE)
    with Reader(run / "bag") as reader:
        for conn, _, raw in reader.messages(connections=[c for c in reader.connections if c.topic in channels]):
            msg = store.deserialize_cdr(raw, conn.msgtype)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            channels[conn.topic].append((stamp, msg.twist.twist.linear.x, msg.twist.twist.angular.z))
    history = {key: np.asarray(rows) for key, rows in channels.items()}
    times = np.arange(start + 1., end - 1., .05)
    truth = history["/amr1/ground_truth"]
    lag = {}
    for topic in ("/amr1/odom", "/amr1/odometry/filtered"):
        obs = history[topic]
        stats = {}
        for i, component in enumerate(("linear_mps", "yaw_radps"), 1):
            reference = np.interp(times, truth[:,0], truth[:,i])
            errors = np.interp(times, obs[:,0], obs[:,i]) - reference
            offsets = np.arange(-.80,.805,.01)
            shifted = [np.mean((np.interp(times + d, obs[:,0], obs[:,i]) - reference)**2) for d in offsets]
            stats[component] = {"mean_absolute_error": round(float(np.mean(abs(errors))), 6),
                                "best_observation_lag_s": round(float(offsets[np.argmin(shifted)]), 3)}
        lag[topic] = stats
    ticks = []
    with (run / "replay.jsonl").open() as stream:
        for row in map(json.loads, stream):
            if row["event"] != "tick" or not start <= row["now"] <= end or not row["command"]:
                continue
            obs = row["observation"]["tensor"]
            if obs is None:
                continue
            command = row["command"]
            ticks.append((row["now"], row["robot"]["w"], command["target"][1], command["command"][1],
                          math.degrees(math.atan2(obs[-7], obs[-6]))))
    ticks = np.asarray(ticks)
    opposing = (np.abs(ticks[:,2]) > .2) & (ticks[:,2] * ticks[:,3] < 0.)
    return {"scope": "M5 train transport, final attempted leg", "run_directory": str(run),
            "evidence_sha256": {name: digest(run/name) for name in (
                "episodes.csv", "replay.jsonl", "bag/bag_0.db3")},
            "legs": [{"duration_s": round(float(r["episode_time"]),3), "reason": r["termination_reason"],
                      "estimated_final_goal_error_m": round(float(r["final_goal_distance"]),3)} for r in legs],
            "velocity_lag": lag, "lag_search": "Whole final leg with 1 s trimmed at both ends. Interpolate at 20 Hz. Positive lag means the sensor signal follows independent Gazebo motion; minimize RMSE over -0.80..0.80 s.",
            "actor_ticks": len(ticks),
            "fraction_opposing_slew_for_abs_target_above_0p2": round(float(np.sum(opposing)/np.sum(abs(ticks[:,2])>.2)),4),
            "median_absolute_lookahead_bearing_degrees": round(float(np.median(abs(ticks[:,4]))), 2)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    with args.out.open("x") as out:
        json.dump(analyze(args.run), out, indent=2, allow_nan=False)
        out.write("\n")
