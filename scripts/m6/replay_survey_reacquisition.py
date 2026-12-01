#!/usr/bin/env python3
"""Re-register development scans and compare recorded poses against independent truth.

replay_survey_reacquisition.py M6_TRIAL... --m5-raw M5_TRIAL... --native-development DIR --out NEW.json
"""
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


def observations(directory, *, amcl_tolerance=None):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS2_HUMBLE)
    frames, odometry, truth, scans, priors = [], [], [], [], []
    private = "/amr1/amcl_prior_tf"
    channels = {"/tf", "/amr1/odometry/filtered", "/amr1/ground_truth",
                "/amr1/lidar" if amcl_tolerance is None else private}
    with Reader(directory / "bag") as reader:
        connections = [c for c in reader.connections if c.topic in channels]
        if {c.topic for c in connections} != channels:
            raise ValueError(f"incomplete scan replay in {directory}")
        for connection, _, raw in reader.messages(connections=connections):
            msg = store.deserialize_cdr(raw, connection.msgtype)
            if connection.topic in ("/tf", private):
                for tr in msg.transforms:
                    if (tr.header.frame_id, tr.child_frame_id) == ("map", "amr1/odom_filtered"):
                        pose = planar(tr.transform.translation, tr.transform.rotation)
                        if connection.topic == private:
                            insert(priors, seconds(tr.header) - amcl_tolerance, pose)
                        else:
                            insert(frames, seconds(tr.header), pose)
            elif connection.topic == "/amr1/lidar":
                scans.append((seconds(msg.header), msg))
            elif connection.topic == "/amr1/odometry/filtered":
                odometry.append((seconds(msg.header), msg))
            else:
                if msg.header.frame_id.lstrip("/") != "world":
                    raise ValueError(f"unexpected ground truth frame: {msg.header.frame_id}")
                p = msg.pose.pose
                x, y, yaw = planar(p.position, p.orientation)
                insert(truth, seconds(msg.header), (x - MAP_IN_WORLD[0], y - MAP_IN_WORLD[1], yaw))
    return frames, odometry, truth, scans, priors


def episode_record(directory):
    run = json.loads((directory / "run.json").read_text())
    if run["split"] not in {"train", "selection"} or run["status"] != "recorded":
        raise ValueError(f"expected a final development training or selection record in {directory}")
    with (directory / "episodes.csv").open() as f:
        episode, = csv.DictReader(f)
    if episode["run_id"] != run["run_id"] or episode["scenario_id"] != run["id"]:
        raise ValueError(f"episode identity differs from the run: {directory}")
    return run, episode


def measure(directory, relay):
    run, episode = episode_record(directory)
    begin, end = float(episode["started"]), float(episode["ended"])
    frames, odometry, truth, scans, _ = observations(directory)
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
        xy = interpolate(truth, t)[:2]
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


def native_trial(directory, trial, revision):
    """Compare both map transforms from one closed, independently scored recording."""
    import yaml

    run, episode = episode_record(directory)
    if (run["id"] != trial["mission"] or run["run_id"] != trial["run_id"]
            or run["comparison"]["autonomy_revision"] != revision
            or sha256_file(directory / "run.json") != trial["run_sha256"]):
        raise ValueError(f"development provenance mismatch in {directory}")
    bag_hashes = {p.name: sha256_file(p) for p in (directory / "bag").iterdir() if p.is_file()}
    if bag_hashes != trial["bag_sha256"]:
        raise ValueError(f"bag differs from finalized development acquisition in {directory}")
    params = directory / "parameters/survey_localization.yaml"
    if sha256_file(params) != run["effective_parameter_sha256"]["/amr1/survey_localization"]:
        raise ValueError(f"survey parameters changed in {directory}")
    settings = yaml.safe_load(params.read_text())["/amr1/survey_localization"]["ros__parameters"]
    tolerance = settings["amcl_transform_tolerance"]
    public, messages, truth, _, private = observations(directory, amcl_tolerance=tolerance)
    odometry = []
    for t, msg in messages:
        p = msg.pose.pose
        if (msg.header.frame_id, msg.child_frame_id) != ("amr1/odom_filtered", "amr1/base_footprint"):
            raise ValueError(f"unexpected EKF frame in {directory}")
        insert(odometry, t, planar(p.position, p.orientation))

    def comparison(t, odom):
        raw, corrected, physical = (interpolate(h, t) for h in (private, public, truth))
        if any(p is None for p in (raw, corrected, physical, odom)):
            return None
        return compose(raw, odom)[:2], compose(corrected, odom)[:2], physical[:2]

    begin, end = float(episode["started"]), float(episode["ended"])
    stamps = {name: [t for t, _ in points if begin <= t <= end] for name, points in
              (("raw_amcl", private), ("public_tf", public), ("ground_truth", truth), ("ekf", odometry))}
    if any(len(ts) < 2 for ts in stamps.values()):
        raise ValueError(f"too few in-episode observations in {directory}")
    raw_errors, public_errors = [], []
    for t, odom in odometry:
        if begin <= t <= end:
            sample = comparison(t, odom)
            if sample is not None:
                raw, corrected, physical = sample
                raw_errors.append(math.dist(raw, physical))
                public_errors.append(math.dist(corrected, physical))
    terminal = comparison(end, interpolate(odometry, end))
    if not raw_errors or terminal is None:
        raise ValueError(f"missing private, public, or physical pose brackets in {directory}")
    raw, corrected, physical = terminal
    goal_error = math.dist(physical, run["goal"])
    if not math.isclose(goal_error, trial["physical_goal_error_m"], abs_tol=1e-8):
        raise ValueError(f"independent physical endpoint disagrees with the native scorer: {directory}")
    return {"mission": run["id"], "outcome": trial["outcome"], "run_id": run["run_id"],
            "sha256": {"run.json": trial["run_sha256"], "episodes.csv": sha256_file(directory / "episodes.csv"),
                       "bag": bag_hashes, "parameters/survey_localization.yaml": sha256_file(params)},
            "samples_in_episode": {k: len(ts) for k, ts in stamps.items()}, "paired_ekf_samples": len(raw_errors),
            "longest_in_episode_sample_gap_s": {k: round(max(b - a for a, b in zip(ts, ts[1:])), 6)
                                                for k, ts in stamps.items()},
            "private_transform_tolerance_s": tolerance, "raw_amcl_position_error_m": statistics(raw_errors),
            "public_position_error_m": statistics(public_errors),
            "terminal": {"stamp": end, "raw_amcl_xy_m": raw, "public_xy_m": corrected, "ground_truth_xy_m": physical,
                         "raw_amcl_position_error_m": math.dist(raw, physical),
                         "public_position_error_m": math.dist(corrected, physical),
                         "episode_estimated_goal_error_m": float(episode["final_goal_distance"]),
                         "physical_goal_error_m": goal_error}}


def native_session(directory):
    path = directory / "report.json"
    report = json.loads(path.read_text())
    manifest = json.loads((ROOT / "experiments/m2/missions.json").read_text())
    eligible = {m["id"] for m in manifest["missions"] if m["split"] in {"train", "selection"}}
    trials = report["trials"]
    if (report["scope"] != "M6 development checkpoint verification" or report["source_overrides"]
            or report["verdict"] not in {"passed", "failed"} or len(trials) != len(eligible)
            or {t["mission"] for t in trials} != eligible):
        raise ValueError(f"expected a finalized committed train/selection batch: {directory}")
    revision = report["autonomy_revision"]
    return {"method": "At each EKF stamp, interpolate the private AMCL transform at its acquisition stamp "
                      "(header minus the recorded tolerance), the public TF at its published validity stamp, "
                      "and independent ground truth. Pair only bracketed poses. Validate physical goal error "
                      "at episode end against the acquisition report.",
            "development_report": str(path.relative_to(ROOT)), "report_sha256": sha256_file(path),
            "revision": revision, "verdict": report["verdict"],
            "trials": [native_trial(directory / t["mission"], t, revision) for t in trials]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path, nargs="+")
    parser.add_argument("--m5-raw", type=Path, nargs="+")
    parser.add_argument("--native-development", type=Path,
                        help="Finalized original development batch recording both private AMCL and public TF")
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
    if args.native_development:
        result["native_development"] = native_session(args.native_development.resolve())
        result["scope"] = ("The trials array contains historical scan-time counterfactuals using public TF as "
                           "a proxy for the unrecorded private prior. The native_development section compares "
                           "recorded private AMCL and public TF to ground truth on the measured physical runs. "
                           "All mission conditions are from the original train and selection splits.")
    with args.out.open("x") as f:
        f.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
