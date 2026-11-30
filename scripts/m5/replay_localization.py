#!/usr/bin/env python3
"""Replay survey registration on finalized development bags with rosbags 0.10.11."""
from __future__ import annotations

import argparse
from bisect import bisect_left
from collections import Counter
from importlib.metadata import version
import json
import math
from pathlib import Path
import platform
import sys
from time import perf_counter

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "integrations/ros2/amr_learned_planner"))
sys.path.insert(0, str(ROOT / "experiments/m2"))
sys.path.insert(0, str(ROOT / "packages/amr_lite"))
from amr_learned_planner.core import survey_registration
from amr_lite.experiments.manifest import sha256_file
from scene import MAP_IN_WORLD


def seconds(header):
    return header.stamp.sec + 1e-9 * header.stamp.nanosec


def planar(position, orientation):
    yaw = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                     1 - 2 * (orientation.y ** 2 + orientation.z ** 2))
    return position.x, position.y, yaw


def interpolate(history, stamp, *, max_lag=0.):
    """Interpolate SE(2) samples already received, allowing bounded odometry lag."""
    i = bisect_left(history, (stamp,))
    if i < len(history) and history[i][0] == stamp:
        return history[i][1]
    if i == 0:
        return None
    t0, p0 = history[i - 1]
    if i == len(history):
        return p0 if stamp - t0 <= max_lag else None
    t1, p1 = history[i]
    f = (stamp - t0) / (t1 - t0)
    return (p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1]),
            p0[2] + f * math.remainder(p1[2] - p0[2], math.tau))


def compose(parent, child):
    x, y, a = parent
    u, v, b = child
    c, s = math.cos(a), math.sin(a)
    return x + c * u - s * v, y + s * u + c * v, math.remainder(a + b, math.tau)


def insert(history, stamp, pose):
    i = bisect_left(history, (stamp,))
    if i < len(history) and history[i][0] == stamp:
        history[i] = stamp, pose
    else:
        history.insert(i, (stamp, pose))


def statistics(values):
    if not values:
        return {}
    percentiles = np.percentile(values, [50, 95, 100])
    return {k: round(float(v), 5) for k, v in zip(("p50", "p95", "max"), percentiles)}


def summarize(samples):
    return {"scored_scans": len(samples),
            "accepted": sum(s["accepted"] for s in samples),
            "abstained": sum(not s["accepted"] for s in samples),
            "amcl_position_error_m": statistics([s["before"] for s in samples]),
            "registered_or_amcl_position_error_m": statistics([s["after"] for s in samples]),
            "accepted_fix_position_error_m": statistics([s["after"] for s in samples if s["accepted"]]),
            "prior_error_on_abstention_m": statistics([s["before"] for s in samples if not s["accepted"]]),
            "registration_ms": statistics([s["runtime_ms"] for s in samples])}


def replay(directory):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    run = json.loads((directory / "run.json").read_text())
    case = run["case"]
    if (case["split"] != "train" or case["id"] not in {"m5-train-transport", "m5-train-sequence"}
            or run["status"] != "recorded" or not run["legs"]):
        raise ValueError(f"expected a finalized development sequence or transport: {directory}")
    start, end = run["goals"][0]["stamp"], float(run["legs"][-1]["row"]["ended"])
    store = get_typestore(Stores.ROS2_HUMBLE)
    estimates, truth, local, global_tf = [], [], [], []
    missing = Counter()
    channels = {"/tf", "/amr1/odometry/filtered", "/amr1/lidar", "/amr1/ground_truth"}
    with Reader(directory / "bag") as reader:
        connections = [c for c in reader.connections if c.topic in channels]
        if {c.topic for c in connections} != channels:
            raise ValueError(f"missing replay topics in {directory}")
        for conn, _, raw in reader.messages(connections=connections):
            msg = store.deserialize_cdr(raw, conn.msgtype)
            if conn.topic == "/tf":
                for tf in msg.transforms:
                    if (tf.header.frame_id, tf.child_frame_id) == ("map", "amr1/odom_filtered"):
                        insert(global_tf, seconds(tf.header), planar(tf.transform.translation, tf.transform.rotation))
            elif conn.topic == "/amr1/odometry/filtered":
                if (msg.header.frame_id, msg.child_frame_id) != ("amr1/odom_filtered", "amr1/base_footprint"):
                    raise ValueError("unexpected odometry frames")
                pose = msg.pose.pose
                insert(local, seconds(msg.header), planar(pose.position, pose.orientation))
            elif conn.topic == "/amr1/ground_truth":
                if msg.header.frame_id.lstrip("/") != "world":
                    raise ValueError("unexpected scoring frame")
                pose = msg.pose.pose
                insert(truth, seconds(msg.header), planar(pose.position, pose.orientation))
            elif start <= seconds(msg.header) <= end:
                if msg.header.frame_id != "amr1/base_footprint/lidar_sensor":
                    raise ValueError("unexpected scan frame")
                stamp = seconds(msg.header)
                odom = interpolate(local, stamp, max_lag=.05)
                frame = interpolate(global_tf, stamp)
                if odom is None or frame is None:
                    missing["odometry" if odom is None else "map_tf"] += 1
                    continue
                prior = compose(frame, odom)
                tic = perf_counter()
                fix = survey_registration.register_scan(msg.ranges, msg.angle_min, msg.angle_increment,
                                                        msg.range_min, msg.range_max, prior)
                estimates.append((stamp, prior, fix, (perf_counter() - tic) * 1000))
    # Neither reference poses nor the static dock locations enter registration.
    samples = []
    for stamp, prior, fix, ms in estimates:
        ref = interpolate(truth, stamp)
        if ref is None:
            missing["reference"] += 1
            continue
        xy = ref[0] - MAP_IN_WORLD[0], ref[1] - MAP_IN_WORLD[1]
        samples.append({"before": math.dist(prior[:2], xy), "after": math.dist((fix or prior)[:2], xy),
                        "accepted": fix is not None, "runtime_ms": ms, "xy": xy, "stamp": stamp})
    if not samples:
        raise ValueError(f"no synchronized scans for {directory}")
    result = {"case": case["id"], "run_id": run["run_id"], "seed": run["training_seed"],
              "source_commit": run["autonomy_commit"], "run_sha256": sha256_file(directory / "run.json"),
              "bags": {p.name: sha256_file(p) for p in sorted((directory / "bag").glob("*.db3"))},
              "missing": dict(missing), "all": summarize(samples), "docks": {}}
    for label, point in ((case["from"], case["start"]), (case["to"], case["goal"])):
        result["docks"][label] = summarize([s for s in samples if math.dist(point, s["xy"]) <= 2.])
    result["arrivals"] = []
    for leg in run["legs"]:
        end = float(leg["row"]["ended"])
        s = min(samples, key=lambda s: abs(s["stamp"] - end))
        if abs(s["stamp"] - end) <= .15:
            result["arrivals"].append({k: round(s[k], 5) for k in ("stamp", "before", "after")} |
                                      {"accepted": s["accepted"], "termination": leg["row"]["termination_reason"]})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = {"scope": "M5 development-only localization replay", "host": platform.machine(),
              "reader": "ROS2 Humble message definitions, rosbags " + version("rosbags"),
              "protocol": "Recorded delivery order. Each sensor acquisition uses only previously delivered "
                          "map TF and odometry. Odometry may lag by up to 50 ms. Position reference is "
                          "interpolated separately. Abstentions retain the AMCL prior. Docks use a 2 m scoring radius.",
              "replay_sha256": sha256_file(Path(__file__)), "matcher_sha256": sha256_file(Path(survey_registration.__file__)),
              "trials": [replay(directory) for directory in args.trials]}
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
