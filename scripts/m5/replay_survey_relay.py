#!/usr/bin/env python3
"""Measure TF lookup age and estimator errors via operational ROS callbacks on a host CPU."""
from __future__ import annotations

import argparse
from bisect import bisect_right
from importlib.metadata import version
import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

from replay_localization import (MAP_IN_WORLD, ROOT, compose, insert, interpolate, planar,
                                 seconds, sha256_file, statistics)

# A host replay uses production callbacks and published messages with recorded /clock
# in place of a running ROS graph. Readiness and TF interpolation are scored separately.
sys.path.insert(0, str(ROOT / "integrations/ros2/amr_learned_planner/test"))
import fake_ros


def scores(rows):
    return {"queries": len(rows), "available": sum(s is not None for s in rows),
            "missing": sum(s is None for s in rows),
            "position_error_m": statistics([s[0] for s in rows if s is not None]),
            "along_aisle_abs_error_m": statistics([s[1] for s in rows if s is not None]),
            "across_aisle_abs_error_m": statistics([s[2] for s in rows if s is not None]),
            "oldest_bracket_source_age_s": statistics([s[3] for s in rows if s is not None])}


def measure(directory, horizons, relay_module):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore
    SurveyLocalizationNode = relay_module.SurveyLocalizationNode

    SurveyLocalizationNode.get_namespace = lambda self: "/amr1"
    fake_ros.Clock.time = 0.
    node = SurveyLocalizationNode()
    run = json.loads((directory / "run.json").read_text())
    case = run["case"]
    if (run["status"] != "recorded" or case["split"] != "train" or
            case["id"] not in {"m5-train-sequence", "m5-train-transport"}):
        raise ValueError("expected a finalized M5 development sequence or transport")
    start, end = run["goals"][0]["stamp"], float(run["legs"][-1]["row"]["ended"])
    store = get_typestore(Stores.ROS2_HUMBLE)
    channels = {"/clock", "/amr1/lidar", "/amr1/ground_truth", "/amr1/odometry/filtered", "/tf"}
    truth, queries = [], []
    histories = {(source, h): [] for source in ("amcl", "survey") for h in horizons}
    sources = {k: [] for k in histories}
    last_private = None
    delivered = 0

    def add_edge(source, tr, capture, acquired):
        p = planar(tr.transform.translation, tr.transform.rotation)
        for h in horizons:
            stamp = seconds(tr.header) if h == "published" else capture + h
            insert(histories[source, h], stamp, p)
            insert(sources[source, h], stamp, acquired)

    def capture_public():
        nonlocal delivered
        for published in node.public.messages[delivered:]:
            for tr in published.transforms:
                capture = seconds(last_private.header) - node.tolerance
                is_fix = node.fit and tr.transform != last_private.transform
                acquired = node.fit[0] if is_fix else capture
                add_edge("survey", tr, capture, acquired)
        delivered = len(node.public.messages)

    with Reader(directory / "bag") as reader:
        connections = [c for c in reader.connections if c.topic in channels]
        if {c.topic for c in connections} != channels:
            raise ValueError("incomplete bag")
        for conn, _, raw in reader.messages(connections=connections):
            msg = store.deserialize_cdr(raw, conn.msgtype)
            if conn.topic == "/clock":
                fake_ros.Clock.time = msg.clock.sec + msg.clock.nanosec * 1e-9
            elif conn.topic == "/amr1/ground_truth":
                p = msg.pose.pose
                insert(truth, seconds(msg.header), planar(p.position, p.orientation))
            elif conn.topic == "/amr1/lidar":
                node.receive_scan(msg)
                capture_public()
            elif conn.topic == "/tf":
                for private in msg.transforms:
                    if not node.own_map_edge(private):
                        continue
                    # Preserve the original scan/update time for all horizon comparisons,
                    # including when the installed node itself uses a shorter public horizon.
                    capture = seconds(private.header) - node.tolerance
                    last_private = private
                    add_edge("amcl", private, capture, capture)
                    node.receive_prior(SimpleNamespace(transforms=[private]))
                    capture_public()
            elif conn.topic == "/amr1/odometry/filtered":
                node.receive_odom(msg)
                capture_public()
                stamp = seconds(msg.header)
                if start <= stamp <= end:
                    odom = planar(msg.pose.pose.position, msg.pose.pose.orientation)
                    predictions = {}
                    for mode, history in histories.items():
                        frame = interpolate(history, stamp)
                        if frame is not None:
                            i = bisect_right(sources[mode], (stamp, math.inf)) - 1
                            predictions[mode] = compose(frame, odom), stamp - sources[mode][i][1]
                    queries.append((stamp, predictions))
    groups = {k: {g: [] for g in ("all", "dock1", "dockA", "central_aisle")} for k in histories}
    for stamp, predictions in queries:
        g = interpolate(truth, stamp)
        if g is None:
            raise ValueError("missing independent truth at filtered odometry stamp")
        xy = g[0] - MAP_IN_WORLD[0], g[1] - MAP_IN_WORLD[1]
        regions = ["all"]
        for dock, point in ((case["from"], case["start"]), (case["to"], case["goal"])):
            if math.dist(xy, point) <= 2.:
                regions.append(dock)
        # The central third of the surveyed 60m west-east aisle is farther from
        # both exterior side walls. Region membership is used only for scoring.
        if 17. <= xy[0] <= 37.:
            regions.append("central_aisle")
        for mode, buckets in groups.items():
            row = None
            if mode in predictions:
                pose, age = predictions[mode]
                row = (math.dist(xy, pose[:2]), abs(pose[0] - xy[0]), abs(pose[1] - xy[1]), age)
            for region in regions:
                buckets[region].append(row)
    return {"trial": directory.name, "run_id": run["run_id"], "run_sha256": sha256_file(directory / "run.json"),
            "bag_sha256": {p.name: sha256_file(p) for p in sorted((directory / "bag").glob("*.db3"))},
            "sources": {source: {str(h): {r: scores(rows) for r, rows in groups[source, h].items() if rows}
                                 for h in horizons} for source in ("amcl", "survey")}}


def main():
    if not fake_ros.install():
        raise RuntimeError("run the callback replay in a host Python environment without rclpy")
    from amr_learned_planner import survey_localization_node
    from amr_learned_planner.core import survey_registration
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path, nargs="+")
    parser.add_argument("--horizons", type=float, nargs="+", default=[1., .25, .20, .18])
    parser.add_argument("--relay-source", type=Path, help="Replay a historical production module from a checkout")
    parser.add_argument("--actual-only", action="store_true", help="Use the actual TF publication stamps only")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    if any(not 0 < h <= 1 for h in args.horizons):
        parser.error("expected positive horizons no longer than the original AMCL tolerance")
    relay = survey_localization_node
    if args.relay_source:
        spec = importlib.util.spec_from_file_location("archived_survey_relay", args.relay_source)
        relay = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(relay)
    modes = ["published"] if args.actual_only else args.horizons
    result = {"scope": "M5 development-only causal public TF query replay", "reader": "rosbags " + version("rosbags"),
              "protocol": "On each recorded filtered odometry delivery, query the public map transform at "
                          "its stamp with interpolation and no extrapolation. Numeric horizons restamp raw "
                          "and corrected messages uniformly while published uses actual output stamps. The "
                          "age metric uses the older contributing measurement at each available query.",
              "source_sha256": {Path(p).name: sha256_file(Path(p)) for p in
                                (__file__, relay.__file__, survey_registration.__file__)},
              "trials": [measure(t, modes, relay) for t in args.trials]}
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
