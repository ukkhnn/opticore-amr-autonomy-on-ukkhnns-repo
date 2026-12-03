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
    return tensor, guide.command(plan, proposal), actual


def compare(directory, row, versions, runtime, weights, *, inspect_flank=False):
    run = json.loads((directory / "run.json").read_text())
    if (run["run_id"] != row["run_id"] or run["comparison"]["hashes"]["weights.npz"] != weights
            or sha256_file(directory / "run.json") != row["run_sha256"]
            or any(sha256_file(directory / "bag" / name) != digest for name, digest in row["bag_sha256"].items())):
        raise ValueError(f"source mismatch {directory}")
    end = min(45., row["elapsed_s"]) if inspect_flank else 45.
    vectors = measured_inputs(directory / "replay.jsonl", run["goal_stamp"] + end)
    guides = [v[0]() for v in versions]
    previous_map = None
    counts = Counter()
    changes = defaultdict(list)
    steps = []
    for f in frames(directory, run, begin=0., end=end, include_warmup=True, include_retained=True, raw_beams=True):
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
        if inspect_flank and guides[1].detour.partial:
            route = np.asarray(new[2])
            if len(route) != 2 or not np.array_equal(route[0], [f.robot.x, f.robot.y]):
                raise ValueError("partial route must start at the actual position and end on its single finite leg")
            length = float(np.linalg.norm(route[1] - route[0]))
            if not .9999 <= length <= 1.3501 or not 0. <= new[1][0] <= .3001:
                raise ValueError("step exceeded its limited distance or speed")
            steps.append((f.elapsed, length, new[1][0]))
        if np.max(np.abs(np.subtract(old[1], new[1]))) > .0002:
            changes[f"{guides[0].mode}_to_{guides[1].mode}"].append((f.elapsed, *new[1]))
    return {"directory": str(directory.relative_to(ROOT)), "recorded_disposition": row["detail"],
            "goal_error_m": round(row["physical_goal_error_m"], 4), "bag_sha256": row["bag_sha256"],
            "trace_sha256": sha256_file(directory / "replay.jsonl"), "run_sha256": row["run_sha256"],
            "counts": dict(counts), **({"window_end_elapsed_s": round(end, 3), "observed_steps": {
                "ticks": len(steps), "first_s": round(steps[0][0], 3) if steps else None,
                "last_s": round(steps[-1][0], 3) if steps else None,
                "max_length_m": round(max(s[1] for s in steps), 4) if steps else None,
                "max_mps": round(max(s[2] for s in steps), 4) if steps else None}} if inspect_flank else {}),
            "changed_guarded_targets": {
                k: {"ticks": len(v), "first_s": round(v[0][0], 3), "last_s": round(v[-1][0], 3),
                    "mean_mps": round(float(np.mean([speed for _, speed, _ in v])), 4)}
                for k, v in changes.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    stage = parser.add_mutually_exclusive_group()
    stage.add_argument("--flank", action="store_true", help="replay the bounded approach to the static flank")
    stage.add_argument("--near-turn", action="store_true", help="replay the fully measured near-lidar departure")
    args = parser.parse_args()
    if args.near_turn:
        revisions = ("13b664a", "c5d84a5")
    elif args.flank:
        revisions = ("7e43cc9", "13b664a")
    else:
        revisions = ("5ea98a0", "193afde")
    check_steps = args.flank or args.near_turn
    versions = [load_controller(rev, with_guidance=True) for rev in revisions]
    runtime = PolicyRuntime.load(BUNDLE)
    weights = sha256_file(BUNDLE / "weights.npz")
    groups = [("ASSutAtE", "confirm-crossing", {0, 1, 2, 3})]
    if check_steps:
        repeats = {0, 1, 2, 3} if args.near_turn else {0, 1}
        groups.extend([("RXreumyS", "confirm-crossing", repeats), ("2jAyzIUN", "confirm-crossing", {2}),
                       ("j5CNjldf", "dev-forklift-crossing", {0})])
    sources = []
    for session, mission, repeats in groups:
        root = ROOT / f".cowork/m5/live-{session}/output/study/development"
        rows = [r for r in json.loads((root / "report.json").read_text())["trials"]
                if r["mission"] == mission and r["arm"] == "operational" and r["repeat"] in repeats]
        if sorted(r["repeat"] for r in rows) != sorted(repeats):
            raise ValueError(f"requires all specified completed development repeats in {session}")
        sources.extend((root / r.get("directory", mission), r) for r in rows)
    result = {"scope": "Replay through 45 seconds at recorded poses. Physical outcomes belong to the original runs. "
                       "Both frozen controllers rebuild the full seed7 input from their effective routes before "
                       "producing pre-shield targets. Recorded holds skip prediction and retain sensor updates.",
              "baseline": versions[0][1], "candidate": versions[1][1], "weights_sha256": weights,
              "rows": [compare(directory, row, versions, runtime, weights, inspect_flank=check_steps)
                       for directory, row in sources]}
    if check_steps:
        result["scope"] += " Each flank comparison ends at 45 seconds or recorded mission termination, whichever comes first."
    with args.out.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
