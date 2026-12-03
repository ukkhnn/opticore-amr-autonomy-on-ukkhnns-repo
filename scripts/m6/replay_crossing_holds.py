"""Replay crossing holds and rejoin commands at the original development poses."""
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
from replay_forklift_replan import ROOT, frames, load_controller, sha256_file
from replay_moving_pass import in_map, in_odom
from replay_policy_path import measured_inputs, prepare


def rebuild(vector, f, path):
    scans = vector[:288].reshape(4, 72) * 8.
    return build_observation(scans, path_state(path, f.robot, .65), f.robot, 8., 8., 1.5, 1.5, 2.)


def decide(guide, f, previous, vector, runtime):
    plan, selected = prepare(guide, f, previous, return_route=True)
    if plan is None:
        return None
    actual = getattr(plan, "policy_path", None) or selected
    tensor = rebuild(vector, f, actual)
    proposal = StampedPolicyIO.actuate(runtime.predict(tensor), f.robot).target
    return tensor, guide.command(plan, proposal)


def compare(directory, row, versions, runtime, weights):
    run = json.loads((directory / "run.json").read_text())
    if (run["run_id"] != row["run_id"] or run["comparison"]["hashes"]["weights.npz"] != weights
            or sha256_file(directory / "run.json") != row["run_sha256"]
            or any(sha256_file(directory / "bag" / name) != digest for name, digest in row["bag_sha256"].items())):
        raise ValueError(f"source mismatch {directory}")
    vectors = measured_inputs(directory / "replay.jsonl", run["goal_stamp"] + 45.)
    guides = [v[0]() for v in versions]
    previous_map = None
    counts = Counter()
    changes = defaultdict(list)
    for f in frames(directory, run, begin=0., end=45., include_warmup=True, include_retained=True, raw_beams=True):
        if previous_map is None and guides[0].straight_corridor(f.path, f.goal):
            previous_map = in_map(f.path, f)
        previous = in_odom(previous_map, f) if previous_map is not None else None
        vector = None
        if f.actor_target:
            r = f.robot
            vector = vectors[round(f.now, 6), (r.x, r.y, r.theta, r.v, r.w), f.actor_target]
            if not np.allclose(rebuild(vector, f, f.active_path), vector, atol=1e-7, rtol=0.):
                raise ValueError("the actual recorded effective path did not reproduce the policy input")
        old, new = [decide(g, f, previous, vector, runtime) for g in guides]
        if old is None:
            if new is not None:
                raise ValueError("candidate commanded during a recorded hold")
            counts["no_prediction_or_command"] += 1
            continue
        counts["reconstructed_recorded_input_ticks"] += 1
        counts["frozen_baseline_input_matches_0p0002"] += int(np.max(np.abs(old[0] - vector)) <= .0002)
        counts["frozen_baseline_target_matches_0p0002"] += int(np.max(np.abs(np.subtract(old[1], f.measured_target))) <= .0002)
        if np.max(np.abs(np.subtract(old[1], new[1]))) > .0002:
            changes[f"{guides[0].mode}_to_{guides[1].mode}"].append((f.elapsed, *new[1]))
    return {"directory": str(directory.relative_to(ROOT)), "recorded_disposition": row["detail"],
            "goal_error_m": round(row["physical_goal_error_m"], 4), "bag_sha256": row["bag_sha256"],
            "trace_sha256": sha256_file(directory / "replay.jsonl"), "run_sha256": row["run_sha256"],
            "counts": dict(counts), "changed_guarded_targets": {
                k: {"ticks": len(v), "first_s": round(v[0][0], 3), "last_s": round(v[-1][0], 3),
                    "mean_mps": round(float(np.mean([speed for _, speed, _ in v])), 4)}
                for k, v in changes.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    versions = [load_controller(rev, with_guidance=True) for rev in ("5ea98a0", "193afde")]
    runtime = PolicyRuntime.load(BUNDLE)
    weights = sha256_file(BUNDLE / "weights.npz")
    root = ROOT / ".cowork/m5/live-ASSutAtE/output/study/development"
    rows = [r for r in json.loads((root / "report.json").read_text())["trials"]
            if r["mission"] == "confirm-crossing" and r["arm"] == "operational"]
    if sorted(r["repeat"] for r in rows) != list(range(4)):
        raise ValueError("requires all four completed development repeats")
    result = {"scope": "Replay through 45 seconds at recorded poses. Physical outcomes belong to the original runs. "
                       "Both frozen controllers rebuild the full seed7 input from their effective routes before "
                       "producing pre-shield targets. Recorded holds skip prediction and retain sensor updates.",
              "baseline": versions[0][1], "candidate": versions[1][1], "weights_sha256": weights,
              "rows": [compare(root / r["directory"], r, versions, runtime, weights) for r in rows]}
    with args.out.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
