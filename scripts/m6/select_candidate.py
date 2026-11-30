"""Freeze five eligible development actors and select one on paired Lite selection missions."""
from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
from functools import lru_cache
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.envs.grid_map import named_map
from amr_lite.envs.m3_variation import measured_variation
from amr_lite.envs.m3_warehouse import (
    MANIFEST, MAP_ASSET, DynamicsProfile, M3WarehouseEnv, _ScanGeometry, environment_config,
)
from amr_lite.experiments.manifest import REPOSITORY_ROOT as ROOT, sha256_file
from amr_lite.planning.astar import astar

sys.path.insert(0, str(ROOT / "experiments/m5"))
from candidate_set import FILES, committed_file, load_candidate_set
from run_batch import cases

sys.path.insert(0, str(ROOT / "experiments/m6"))
from selection_scores import rank

PROTOCOL = ROOT / "experiments/m6/selection-protocol.json"


def read(path):
    return json.loads(path.read_bytes())


def write_new(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def freeze_stage(runs, candidates, revision, seeds, parent=None):
    source = candidates.evidence["training_source"]
    registry = json.loads(committed_file(revision, candidates.evidence["path"]))
    expected_parent = registry.get("parent_candidate_set")
    if expected_parent is not None and expected_parent != (parent["candidate_set"]["path"] if parent else None):
        raise ValueError("supplied parent stage differs from the frozen training lineage")
    models = {}
    recipe = None
    for seed in seeds:
        key = str(seed)
        directory = runs / key
        bundle = directory / "bundle"
        hashes = {name: sha256_file(bundle / name) for name in FILES}
        record_hash = sha256_file(directory / "training.json")
        if key in candidates.models and (candidates.models[key] != hashes
                or registry["training"][key]["training_record_sha256"] != record_hash):
            raise ValueError(f"seed {seed} differs from its frozen M5 training record or actor")
        manifest = PolicyRuntime.load(bundle).manifest
        history = read(directory / "training.json")
        provenance = manifest["provenance"]
        checkpoint = sha256_file(directory / "final.zip")
        parent_hash = parent["models"][key]["bundle.json"] if parent else None
        if (provenance["checkpoint"] != "final.zip" or any(
                doc["seed"] != seed or doc["split"] != "train" or doc["checkpoint_sha256"] != checkpoint
                or doc["training_source_sha256"] != source["sha256"] or doc.get("parent_bundle_sha256") != parent_hash
                for doc in (provenance, history))):
            raise ValueError(f"seed {seed} has inconsistent training provenance or parent lineage")
        common = {k: manifest[k] for k in ("observation_contract", "action_contract", "policy",
                                            "robot_profile", "normalization", "safety")}
        common["training"] = {k: v for k, v in provenance.items() if k not in {
            "seed", "checkpoint_sha256", "parent_bundle_sha256"}}
        for field in ("dependencies", "cpu_threads", "optimizer_steps", "batch_size", "supervised_examples"):
            common[field] = history[field]
        if recipe is not None and recipe != common:
            raise ValueError(f"seed {seed} has a different training recipe")
        recipe = common
        models[key] = {**hashes, "checkpoint_sha256": checkpoint, "training_record_sha256": record_hash}
    return models


def freeze_pool(runs, report_path, revision, protocol, parent_stages=()):
    source = read(report_path)["by_source"][revision]
    expected = set(cases("all"))
    conditions = source["conditions"]
    if (len(conditions) != len(expected) or {(c["case"], c["seed"]) for c in conditions} != expected
            or any(c["followup_outcome"] != "passed" for c in conditions)):
        raise ValueError("M5 operational matrix has missing, invalid, mixed or failed conditions")

    evidence = source["sessions"][0]["candidate_set"]
    selected = load_candidate_set(evidence["path"], revision)
    if any(s.get("candidate_set") != selected.evidence for s in source["sessions"]):
        raise ValueError("M5 sessions have inconsistent candidate evidence")
    # Current Lite and the operational ROS support must match the code used in the passing run.
    subprocess.run(["git", "-C", str(ROOT), "diff", "--quiet", revision, "--", "packages/amr_lite",
                    "integrations/ros2/amr_learned_planner"], check=True)
    if sha256_file(MANIFEST) != protocol["mission_manifest_sha256"]:
        raise ValueError("warehouse mission manifest differs from the frozen selection protocol")

    parent = None
    lineage = []
    for manifest_path, parent_runs in parent_stages:
        stage = load_candidate_set(manifest_path, revision)
        frozen_models = freeze_stage(Path(parent_runs), stage, revision, protocol["training_seeds"], parent)
        parent = {"candidate_set": stage.evidence, "models": frozen_models}
        lineage.append(parent)
    models = freeze_stage(runs, selected, revision, protocol["training_seeds"], parent)
    return {"schema": "m6-selection-pool-v1", "m5_revision": revision, "m5_candidate_set": selected.evidence,
            "m5_report_sha256": sha256_file(report_path), "protocol_sha256": sha256_file(PROTOCOL),
            "map_sha256": sha256_file(MAP_ASSET), "evaluator_sha256": sha256_file(Path(__file__)),
            "checkpoint_role": protocol["checkpoint_role"], "parent_stages": lineage,
            "ranking_code_sha256": sha256_file(ROOT / "experiments/m6/selection_scores.py"), "models": models}


@lru_cache(maxsize=4)
def selection_route(mission):
    spec = read(MANIFEST)
    case = next((c for c in spec["missions"] if c["id"] == mission and c["split"] == "selection"), None)
    if case is None:
        raise ValueError("only a registered selection mission can run in this evaluator")
    grid = named_map("opticore_warehouse")
    start, goal = (grid.to_lite(*spec["stations"][case[key]]) for key in ("from", "to"))
    config = environment_config()
    path = astar(grid, start, goal, config["grid_resolution"],
                 config["robot_radius"] + config["obstacle_inflation"], config["astar_clearance"])
    if len(path) < 2:
        raise ValueError(f"no selection route for {mission}")
    return case, grid, start, goal, tuple(path)


class SelectionEnv(M3WarehouseEnv):
    def __init__(self, mission, profile, protocol):
        self.protocol = protocol
        super().__init__(mission, profile)

    def _configure_mission(self, mission):
        case, grid, self.start, self.goal, self.path = selection_route(mission)
        self.geometry = _ScanGeometry(grid, case["actor"])
        self.config["goal_tolerance"] = self.protocol["arrival_radius_m"]
        self.config["shield_enabled"] = True
        if self.timeout != self.protocol["deadline_seconds"]:
            raise ValueError("mission deadline differs from frozen selection protocol")

    def _advance(self, command, end):
        v, w = command
        cap = self.protocol["yaw_cap_rad_s"]
        return super()._advance((min(max(0., v), self.protocol["speed_cap_m_s"]), min(max(-cap, w), cap)), end)


def run_episode(policy, mission, sensor_seed, dynamics, protocol):
    env = SelectionEnv(mission, dynamics, protocol)
    try:
        obs, _ = env.reset(seed=sensor_seed)
        while True:
            obs, _, terminated, truncated, info = env.step(policy.predict(obs))
            if terminated or truncated:
                return {"outcome": info["disposition"], "elapsed_s": info["elapsed"],
                        "goal_error_m": info["goal_error"], "min_clearance_m": info["min_clearance"],
                        "shield_interventions": info["shield_interventions"], "fault": info.get("fault")}
    finally:
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", required=True, type=Path)
    parser.add_argument("--parent-stage", nargs=2, action="append", default=[], metavar=("COMMITTED_SET", "RUNS"),
                        help="add a frozen parent stage, earliest first")
    parser.add_argument("--m5-report", required=True, type=Path)
    parser.add_argument("--m5-revision", required=True, help="full hash of the passing operational run")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--freeze", type=Path, help="write a new pool before any selection run")
    mode.add_argument("--pool", type=Path, help="read the frozen pool and run selection only")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if bool(args.pool) != bool(args.out):
        parser.error("--out is required only with --pool")
    if (args.freeze or args.out).exists():
        parser.error("supply a new output file")
    protocol = read(PROTOCOL)
    pool = freeze_pool(args.runs, args.m5_report, args.m5_revision, protocol, args.parent_stage)
    if args.freeze:
        write_new(args.freeze, pool)
        return
    if read(args.pool) != pool:
        raise ValueError("selection pool or evaluation inputs changed after freeze")
    profiles = {"nominal": DynamicsProfile(),
                "measured": measured_variation(np.random.default_rng(protocol["profile_seed"]))}
    report = {"scope": "M6 Lite selection", "started_at_utc": datetime.now(timezone.utc).isoformat(),
              "pool_file": args.pool.name, "pool_sha256": sha256_file(args.pool), "pool": pool,
              "profiles": {name: asdict(value) for name, value in profiles.items()}, "rows": []}
    for seed in protocol["training_seeds"]:
        policy = PolicyRuntime.load(args.runs / str(seed) / "bundle")
        for mission in protocol["missions"]:
            for sensor_seed in protocol["sensor_seeds"]:
                for profile in protocol["profiles"]:
                    episode = run_episode(policy, mission, sensor_seed, profiles[profile], protocol)
                    report["rows"].append({"training_seed": seed, "mission": mission, "sensor_seed": sensor_seed,
                                           "profile": profile, **episode})
    report["ranking"], report["selected_seed"] = rank(report["rows"], protocol)
    report["finished_at_utc"] = datetime.now(timezone.utc).isoformat()
    write_new(args.out, report)
    if report["selected_seed"] is None:
        raise SystemExit("invalid selection evidence; no checkpoint selected")


if __name__ == "__main__":
    main()
