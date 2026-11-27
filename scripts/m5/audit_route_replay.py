"""Measure the effect of removing repeated ROS path vertices on archived M5 inputs."""
from __future__ import annotations

import argparse
from collections import defaultdict
from itertools import groupby
import json
import math
from pathlib import Path

import numpy as np

from amr_lite.deploy.runtime import GOLDEN_TOLERANCE, PolicyRuntime
from amr_lite.envs.dynamics import RobotState
from amr_lite.experiments.manifest import REPOSITORY_ROOT, sha256_file
from amr_lite.learning.observation import build_observation
from amr_lite.planning.path_utils import path_state


def replay_trial(trace, trial, runtime):
    goals = {leg["goal_id"]: leg for leg in trial["legs"]}
    samples = defaultdict(list)
    contract = runtime.manifest["observation_contract"]
    raw_path = clean_path = []
    with trace.open() as stream:
        for line in stream:
            record = json.loads(line)
            if record["event"] == "path":
                raw_path = record["points"]
                clean_path = [p for p, _ in groupby(raw_path)]
            if record["event"] != "tick" or record["action"] is None:
                continue
            goal = goals[record["goal_id"]]
            start = float(goal["goal_id"].split(":")[1])
            if record["now"] > start + goal["elapsed_sim_s"] + 1e-9:
                continue
            if len(clean_path) < 2:
                raise ValueError(f"Archived policy tick has no directed path in {trace}")
            robot = RobotState(**record["robot"])
            obs = np.asarray(record["observation"]["tensor"], dtype=np.float32)
            action = np.asarray(record["action"], dtype=np.float32)
            original_error = np.max(np.abs(runtime.predict(obs) - action))
            if original_error > GOLDEN_TOLERANCE:
                raise ValueError(f"Archived actor output mismatch in {trace} at {record['now']}")
            old = path_state(raw_path, robot, contract["lookahead_distance"])
            new = path_state(clean_path, robot, contract["lookahead_distance"])
            rays = obs[:-8].reshape(contract["history_frames"], contract["lidar_rays"])
            frames = list(rays * contract["lidar_max_range"])
            scales = (contract["lidar_max_range"], contract["goal_distance_scale"],
                      *runtime.action_limits, contract["max_cross_track_error"])
            if not np.allclose(build_observation(frames, old, robot, *scales), obs, atol=1e-7, rtol=0):
                raise ValueError(f"Archived observation geometry mismatch in {trace} at {record['now']}")
            alt = build_observation(frames, new, robot, *scales)
            yaw_delta = abs(math.remainder(new.heading_error - old.heading_error, math.tau))
            zero_edge = raw_path[old.segment_index] == raw_path[old.segment_index + 1]
            samples[goal["goal_id"]].append((zero_edge, yaw_delta, original_error, *action, *runtime.predict(alt)))
    result = []
    for goal_id, leg in goals.items():
        # Report changes to the actor's normalized forward/turn proposal on the
        # same recorded states. A new trajectory requires a closed-loop trial.
        if not samples[goal_id]:
            raise ValueError(f"No archived actor output for goal {goal_id} in {trace}")
        arr = np.asarray(samples[goal_id])
        forward_turn = arr[:, 3:5]
        corrected = arr[:, 5:7]
        changed_heading = arr[:, 1] > math.radians(90)
        metrics = {
            "goal_id": goal_id, "recorded_outcome": leg["outcome"], "ticks": len(arr),
            "zero_length_edge_ticks": int(sum(arr[:, 0])),
            "heading_change_over_90deg_ticks": int(sum(changed_heading)),
            "archived_actor_max_abs_error": float(max(arr[:, 2])),
            "normalized_action_change_over_0.05_ticks": int(
                np.count_nonzero(np.max(np.abs(forward_turn - corrected), axis=1) > 0.05)),
        }
        if changed_heading.any():
            metrics["mean_action_on_heading_changes_over_90deg"] = {
                "recorded": np.round(forward_turn[changed_heading].mean(axis=0), 6).tolist(),
                "deduplicated_path": np.round(corrected[changed_heading].mean(axis=0), 6).tolist(),
            }
        result.append(metrics)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("m4_runs", type=Path, help="parent of the archived candidate seed directories")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    inventory = REPOSITORY_ROOT / "experiments/m5/live-development.json"
    archive = json.loads(inventory.read_text())
    trials = {row["local_directory"]: row for row in archive["trials"]}
    runtimes = {}
    for seed, hashes in archive["models"].items():
        bundle = args.m4_runs / seed / "bundle"
        if sha256_file(bundle / "bundle.json") != hashes["bundle.json"]:
            raise ValueError(f"Seed {seed} bundle differs from the archived M5 candidate")
        runtimes[int(seed)] = PolicyRuntime.load(bundle)
    report = {
        "scope": "Frozen actor on recorded M5 development states, before and after removing adjacent duplicate path vertices",
        "inventory_sha256": sha256_file(inventory),
        "trials": [],
    }
    for final in archive["final_trials"]:
        if final["case"] not in {"baseline", "blockage", "sequence", "transport"}:
            continue
        trial = trials[final["local_directory"]]
        trace = REPOSITORY_ROOT / trial["local_directory"] / "replay.jsonl"
        digest = sha256_file(trace)
        if digest != trial["raw_sha256"]["replay.jsonl"]:
            raise ValueError(f"Archived trace digest mismatch for {trace}")
        report["trials"].append({
            "case": trial["case"], "seed": trial["seed"], "run_id": trial["run_id"],
            "replay_sha256": digest, "legs": replay_trial(trace, trial, runtimes[trial["seed"]]),
        })
    with args.out.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
