#!/usr/bin/env python3
"""Re-register recorded development scans and score the inferred poses against independent truth."""
import argparse
import csv
from importlib.metadata import version
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/m5"))
from replay_localization import MAP_IN_WORLD, compose, insert, interpolate, planar, seconds, sha256_file, statistics
from replay_survey_relay import fake_ros, measure as measure_relay


def observations(directory):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS2_HUMBLE)
    frames, odometry, truth, scans = [], [], [], []
    channels = {"/tf", "/amr1/lidar", "/amr1/odometry/filtered", "/amr1/ground_truth"}
    with Reader(directory / "bag") as reader:
        connections = [c for c in reader.connections if c.topic in channels]
        if {c.topic for c in connections} != channels:
            raise ValueError(f"incomplete scan replay in {directory}")
        for connection, _, raw in reader.messages(connections=connections):
            msg = store.deserialize_cdr(raw, connection.msgtype)
            if connection.topic == "/tf":
                for tr in msg.transforms:
                    if (tr.header.frame_id, tr.child_frame_id) == ("map", "amr1/odom_filtered"):
                        insert(frames, seconds(tr.header), planar(tr.transform.translation, tr.transform.rotation))
            elif connection.topic == "/amr1/lidar":
                scans.append((seconds(msg.header), msg))
            elif connection.topic == "/amr1/odometry/filtered":
                odometry.append((seconds(msg.header), msg))
            else:
                p = msg.pose.pose
                insert(truth, seconds(msg.header), planar(p.position, p.orientation))
    return frames, odometry, truth, scans


def measure(directory, relay):
    run = json.loads((directory / "run.json").read_text())
    if run["split"] not in {"train", "selection"} or run["status"] != "recorded":
        raise ValueError(f"expected a final development training or selection record in {directory}")
    with (directory / "episodes.csv").open() as f:
        episode, = csv.DictReader(f)
    begin, end = float(episode["started"]), float(episode["ended"])
    frames, odometry, truth, scans = observations(directory)
    relay.SurveyLocalizationNode.get_namespace = lambda self: "/amr1"
    fake_ros.Clock.time = 0.
    node = relay.SurveyLocalizationNode()
    rows = []
    index = 0
    for t, scan in scans:
        if not begin <= t <= end:
            continue
        while index < len(odometry) and (not node.odom or node.odom[-1][0] < t):
            stamp, msg = odometry[index]
            fake_ros.Clock.time = stamp
            node.receive_odom(msg)
            index += 1
        local = relay.odom_at(node.odom, t)
        prior = interpolate(frames, t)
        if local is None or prior is None:
            raise ValueError(f"missing scan-time prior or bracket in {directory} at {t}")
        odom, travelled = local[:3], local[3]
        original = relay.match_observation(scan, t, odom, travelled, prior, None)
        updated = original or relay.match_observation(scan, t, odom, travelled, prior, node.seed)
        if updated:
            node.seed = updated
        measured = interpolate(truth, t)
        xy = (measured[0] - MAP_IN_WORLD[0], measured[1] - MAP_IN_WORLD[1])
        public_xy = compose(prior, odom)[:2]
        predicted = compose(updated.transform, odom)[:2] if updated else public_xy
        rows.append((t, original is not None, updated is not None,
                     math.dist(predicted, xy), math.dist(public_xy, xy)))
    terminal = [r for r in rows if r[0] >= end - 15.]
    missing_start = None
    longest_gap = 0.
    for t, _, accepted, *_ in rows:
        if accepted:
            missing_start = None
        else:
            if missing_start is None:
                missing_start = t
            longest_gap = max(longest_gap, t - missing_start)
    return {
        "directory": str(directory.relative_to(ROOT)),
        "revision": run["comparison"]["autonomy_revision"], "run_id": run["run_id"],
        "sha256": {str(p.relative_to(directory)): sha256_file(p)
                   for p in (directory / "run.json", directory / "episodes.csv", *sorted((directory / "bag").glob("*.db3")))},
        "scans": len(rows), "original_fits": sum(r[1] for r in rows), "with_seed_fits": sum(r[2] for r in rows),
        "longest_continuous_abstention_s": round(longest_gap, 3),
        "newly_recovered_position_error_m": statistics([r[3] for r in rows if r[2] and not r[1]]),
        "all_accepted_position_error_m": statistics([r[3] for r in rows if r[2]]),
        "last_15s_scans": len(terminal), "last_15s_original_fits": sum(r[1] for r in terminal),
        "last_15s_with_seed_fits": sum(r[2] for r in terminal),
        "last_scan_public_position_error_m": round(rows[-1][4], 5),
        "last_scan_registered_or_public_position_error_m": round(rows[-1][3], 5),
    }


def raw_amcl_callback_checks(trials, relay):
    reference = ROOT / "experiments/m5/survey-relay-public.json"
    original = {t["run_id"]: t for t in json.loads(reference.read_text())["trials"]}
    checks = []
    for directory in trials:
        observed = measure_relay(directory, ["published"], relay)
        previous = original[observed["run_id"]]
        if any(previous[k] != observed[k] for k in ("run_sha256", "bag_sha256")):
            raise ValueError(f"development bag differs from the archived reference: {directory}")
        old, new = (r["sources"]["survey"]["published"]["all"] for r in (previous, observed))
        checks.append({"directory": str(directory.relative_to(ROOT)), "run_sha256": observed["run_sha256"],
                       "bag_sha256": observed["bag_sha256"], "original_queries": old["queries"],
                       "original_available": old["available"], "updated_queries": new["queries"],
                       "updated_available": new["available"], "original_position_error_m": old["position_error_m"],
                       "updated_position_error_m": new["position_error_m"]})
    return {"method": "Production relay callbacks receive recorded raw AMCL map transforms from M5 runs "
                      "that predate survey localization. Query public transforms on each EKF delivery.",
            "original_reference": str(reference.relative_to(ROOT)), "reference_sha256": sha256_file(reference),
            "trials": checks}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path, nargs="+")
    parser.add_argument("--m5-raw", type=Path, nargs="+")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    if not fake_ros.install():
        raise RuntimeError("run the offline replay without rclpy")
    from amr_learned_planner import survey_localization_node as relay
    from amr_learned_planner.core import survey_registration
    result = {
        "scope": "Scan-time counterfactual on fixed recorded development trajectories, using filtered odometry "
                 "and the archived public TF as a proxy for the unrecorded private AMCL prior. Fresh scans are "
                 "scored at acquisition stamps with bracketing EKF data. Ground truth is used only for scoring. "
                 "This replay does not simulate publication timing, commands or changed physical arrivals.",
        "reader": "rosbags " + version("rosbags"),
        "source_sha256": {Path(p).name: sha256_file(Path(p)) for p in (__file__, relay.__file__, survey_registration.__file__)},
        "trials": [measure(d.resolve(), relay) for d in args.trials],
    }
    if args.m5_raw:
        result["m5_raw_amcl_callback_regression"] = raw_amcl_callback_checks([p.resolve() for p in args.m5_raw], relay)
    with args.out.open("x") as f:
        f.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
