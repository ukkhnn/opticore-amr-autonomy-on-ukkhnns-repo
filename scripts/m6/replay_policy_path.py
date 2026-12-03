"""Replay seed7 on the measured local policy path at archived development poses."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

import numpy as np

from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.learning.observation import build_observation
from amr_lite.learning.stamped_io import StampedPolicyIO
from amr_lite.planning.path_utils import path_state
from probe_route_guidance import BUNDLE
from replay_crossing_exit import PRIMARY, PUBLISHED
from replay_forklift_replan import ROOT, frames, load_controller, sha256_file
from replay_headon_aisle import advance, takes_path_revision
from replay_moving_pass import in_map, in_odom


def prepare(guide, frame, previous, *, return_route=False):
    route = frame.path
    if 0. <= frame.now - frame.scan_stamp <= .50:
        metadata = {"path_revision": frame.revision} if takes_path_revision(type(guide).select_corridor) else {}
        route = guide.select_corridor(frame.now, frame.robot, route, previous, frame.points,
                                      frame.coverage[:2], scan_stamp=frame.scan_stamp, **metadata)
        route = guide.detour.select(frame.now, frame.robot, route, frame.goal, frame.points, frame.coverage,
                                    not guide.retained, path_revision=frame.revision, scan_stamp=frame.scan_stamp)
    plan = None
    if frame.actor_target:
        plan = guide.prepare(frame.now, frame.robot, route, path_state(route, frame.robot, .65), frame.goal,
                             frame.points, coverage=frame.coverage, scan_stamp=frame.scan_stamp)
    return (plan, route) if return_route else plan


def measured_inputs(path, end):
    result = {}
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row["event"] != "tick":
                continue
            if row["now"] > end:
                break
            if row["action"] is not None and row["command"]["target"] is not None:
                # A simulator clock stamp may recur across two different odometry
                # samples. Match the actual prediction and pose as well as time.
                pose = tuple(row["robot"][k] for k in ("x", "y", "theta", "v", "w"))
                key = round(row["now"], 6), pose, tuple(row["command"]["target"])
                result[key] = np.asarray(row["observation"]["tensor"], dtype=np.float32)
    return result


def summarise(samples):
    low = [sample for sample in samples if sample[1] < .15]
    def means(values):
        if not values:
            return None
        return {key: round(float(v), 5) for key, v in zip(
            ("recorded_actor_mps", "new_actor_mps", "guarded_mps"), np.mean(np.asarray(values)[:, 1:], axis=0))}

    return {"ticks": len(samples), "mean_mps": means(samples), "recorded_actor_below_0p15_ticks": len(low),
            "low_mean_mps": means(low),
            "low_elapsed_range_s": [round(low[0][0], 3), round(low[-1][0], 3)] if low else None}


def replay(directory, row, controllers, policy, bundle_hashes):
    run = json.loads((directory / "run.json").read_text())
    if (run["run_id"] != row["run_id"] or run["comparison"]["hashes"] != bundle_hashes
            or sha256_file(directory / "run.json") != row["run_sha256"]
            or any(sha256_file(directory / "bag" / name) != digest for name, digest in row["bag_sha256"].items())):
        raise ValueError(f"source mismatch in {directory}")
    vectors = measured_inputs(directory / "replay.jsonl", run["goal_stamp"] + 45.)
    old, new = (cls() for cls in controllers)
    prior_map = None
    counts = Counter()
    modes = defaultdict(list)
    first_crossing = None
    for f in frames(directory, run, begin=0., end=45., include_retained=True, raw_beams=True, include_warmup=True):
        if prior_map is None and old.straight_corridor(f.path, f.goal):
            prior_map = in_map(f.path, f)
        prior = in_odom(prior_map, f) if prior_map is not None else None
        baseline = advance(old, f, prior)
        plan = prepare(new, f, prior)
        if plan is None:
            continue
        counts["normal_ticks"] += 1
        if first_crossing is None and new.crossing is not None:
            first_crossing = {"elapsed_s": round(f.elapsed, 3), "path_revision": f.revision,
                              "side": "left" if new.crossing.side > 0 else "right"}
        if np.max(np.abs(np.subtract(baseline, f.measured_target))) <= .0002:
            counts["baseline_guarded_target_matches_recording"] += 1
        policy_path = getattr(plan, "policy_path", None)
        if policy_path is None:
            target = new.command(plan, f.actor_target)
            if f.recorded_mode == "DETOUR_BLOCKED":
                counts["recorded_detour_blocked_ticks"] += 1
                counts["recorded_detour_blocked_still_zero"] += int(target == (0., 0.))
            if old.mode == "CROSS" and new.mode == "YIELD":
                counts["additional_crossing_holds"] += 1
            continue
        mode = new.mode
        pose = f.robot.x, f.robot.y, f.robot.theta, f.robot.v, f.robot.w
        vector = vectors[round(f.now, 6), pose, f.actor_target]
        historical = StampedPolicyIO.actuate(policy.predict(vector), f.robot).target
        counts["recorded_actor_recomputed"] += 1
        counts["recorded_actor_matches_at_0p0002"] += int(
            np.max(np.abs(np.subtract(historical, f.actor_target))) <= .0002)
        # The recorded first 288 values are four stamped scans normalized by 8m.
        # Rebuild the contract on the accepted geometry and the same measured v,w.
        scans = vector[:288].reshape(4, 72) * 8.
        candidate = build_observation(scans, path_state(policy_path, f.robot, .65), f.robot, 8., 8., 1.5, 1.5, 2.)
        if not np.array_equal(candidate[:288], vector[:288]) or not np.array_equal(candidate[-5:-3], vector[-5:-3]):
            raise ValueError(f"scan or velocity reconstruction mismatch at {directory} {f.elapsed}")
        proposal = StampedPolicyIO.actuate(policy.predict(candidate), f.robot).target
        target = new.command(plan, proposal)
        if not 0. <= target[0] <= min(.45, proposal[0]) + .0002 or abs(target[1]) > .6002:
            raise ValueError("guarded target exceeded its authority")
        modes[mode].append((f.elapsed, f.actor_target[0], proposal[0], target[0]))
    return {"source": str(directory.relative_to(ROOT)), "recorded_revision": run["comparison"]["autonomy_revision"],
            "recorded_disposition": row["detail"], "recorded_goal_error_m": round(row["physical_goal_error_m"], 4),
            "run_sha256": row["run_sha256"], "bag_sha256": row["bag_sha256"],
            "trace_sha256": sha256_file(directory / "replay.jsonl"), "counts": dict(counts),
            "first_registered_crossing": first_crossing,
            "policy_input": {mode: summarise(samples) for mode, samples in sorted(modes.items())}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    versions = [load_controller(rev, with_guidance=True) for rev in ("5529e80", "5ea98a0")]
    policy = PolicyRuntime.load(BUNDLE)
    hashes = {name: sha256_file(BUNDLE / name) for name in ("bundle.json", "weights.npz", "golden.npz")}
    report = {"scope": "First 45 seconds at fixed recorded poses. Commands precede the final physical shield. "
                       "Only the original physical run has a measured disposition.",
              "baseline": versions[0][1], "candidate": versions[1][1], "policy_bundle_sha256": hashes, "groups": {}}
    groups = {"published_arrivals": (PRIMARY, PUBLISHED, "rows", "confirm-crossing", {1, 7, 36})}
    for session, group, mission, repeats in (
        ("2jAyzIUN", "before_visible_rejoin", "confirm-crossing", {0, 1, 2, 3}),
        ("ZjKLDhIO", "visible_rejoin", "confirm-crossing", {0, 1, 2, 3}),
        ("j5CNjldf", "shifted_development", "dev-forklift-crossing", {0}),
    ):
        directory = ROOT / f".cowork/m5/live-{session}/output/study/development"
        groups[group] = directory, directory / "report.json", "trials", mission, repeats
    for label, (directory, index, key, mission, repeats) in groups.items():
        rows = [row for row in json.loads(index.read_text())[key] if row["mission"] == mission
                and row["arm"] == "operational" and row["repeat"] in repeats]
        if sorted(r["repeat"] for r in rows) != sorted(repeats):
            raise ValueError(f"missing completed development rows in {label}")
        report["groups"][label] = [replay(directory / r.get("directory", r["mission"]), r,
                                          [v[0] for v in versions], policy, hashes) for r in rows]
    with args.out.open("x") as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
