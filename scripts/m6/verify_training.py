"""Prepare the two additional CPU runs or verify all five frozen training seeds."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/m4"))

from collect_training import read_json, require, sha256_file, utc_time, verify_run

PLAN = ROOT / "experiments/m6/training-plan.json"


def recipe(settings):
    # Original runs used dev and the new runs use a detached worktree of that commit.
    variable = {"seed", "started_at_utc", "command", "worker_seeds_by_stage", "ppo", "git"}
    return {
        **{key: value for key, value in settings.items() if key not in variable},
        "ppo": {key: value for key, value in settings["ppo"].items() if key != "seed"},
        "git": {key: value for key, value in settings["git"].items() if key != "branch"},
    }


def verify_seed(root, seed, plan, reference, source):
    run = root / str(seed)
    settings = read_json(run / "resolved.json")
    require(recipe(settings) == reference, f"seed {seed}: training settings differ")
    require(settings["ppo"]["seed"] == seed, f"seed {seed}: PPO seed differs")
    require(settings["git"]["commit"] == plan["training_revision"]
            and settings["source"]["sha256"] == plan["training_source_sha256"]
            and settings["randomization"] == plan["randomization"]
            and settings["stage_steps"] == plan["transitions_per_stage"]
            and settings["cpu_threads"] == plan["cpu_threads_per_seed"]
            and settings["ppo"]["n_envs"] == plan["workers_per_seed"],
            f"seed {seed}: frozen recipe or training source differs")
    stages = read_json(run / "stages.json")
    require([stage["checkpoint"] for stage in stages] == plan["preserve_checkpoints"]
            and len(stages) == plan["stages"], f"seed {seed}: checkpoint schedule differs")
    return verify_run(run, plan["variant"], seed, {}, source, mixed=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reused", type=Path, required=True, help="verified M4 mixed run directory")
    parser.add_argument("--additional", type=Path, required=True, help="two additional seed runs")
    parser.add_argument("--source", type=Path, required=True, help="clean frozen training checkout")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--prepare", action="store_true", help="verify reused runs and stamp a new directory")
    mode.add_argument("--out", type=Path, help="write the verified five-seed training inventory")
    args = parser.parse_args()

    plan = read_json(PLAN)
    plan_hash = sha256_file(PLAN)
    archive = ROOT / plan["m4_training_report"]
    require(sha256_file(archive) == plan["m4_training_report_sha256"], "M4 reference changed")
    reference = recipe(read_json(args.reused / str(plan["reuse_seeds"][0]) / "resolved.json"))
    reused = [verify_seed(args.reused, seed, plan, reference, args.source) for seed in plan["reuse_seeds"]]
    require(reused == read_json(archive)["training"], "reused training evidence differs from M4")

    launch_path = args.additional / "launch.json"
    copy_path = args.additional / PLAN.name
    if args.prepare:
        args.additional.mkdir(parents=True, exist_ok=False)
        copy_path.write_bytes(PLAN.read_bytes())
        launch = {"recorded_at_utc": datetime.now(timezone.utc).isoformat(), "plan_sha256": plan_hash}
        launch_path.write_text(json.dumps(launch, indent=2) + "\n")
        print(f"Verified {len(reused)} archived runs. Launch plan SHA-256 {plan_hash}")
        return

    launch = read_json(launch_path)
    require(launch["plan_sha256"] == sha256_file(copy_path) == plan_hash, "launch plan digest differs")
    additional = [verify_seed(args.additional, seed, plan, reference, args.source)
                  for seed in plan["additional_seeds"]]
    require(all(utc_time(launch["recorded_at_utc"]) <= utc_time(run["started_at_utc"])
                for run in additional), "the launch plan must predate each additional run")
    runs = reused + additional
    result = {
        "scope": "training", "launch": launch,
        "training_revision": plan["training_revision"], "training_source_sha256": plan["training_source_sha256"],
        "dependencies": reference["dependencies"], "reused_seeds": plan["reuse_seeds"],
        "additional_seeds": plan["additional_seeds"],
        "additional_transitions": sum(row["total_transitions"] for row in additional),
        "total_transitions": sum(row["total_transitions"] for row in runs),
        "runs": runs,
    }
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(f"Verified {len(runs)} seeds and {result['total_transitions']:,} transitions.")


if __name__ == "__main__":
    main()
