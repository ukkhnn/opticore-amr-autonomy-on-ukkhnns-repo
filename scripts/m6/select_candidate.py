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
from candidate_set import FILES, load_candidate_set
from run_batch import cases

PROTOCOL = ROOT / "experiments/m6/selection-protocol.json"


def read(path):
    return json.loads(path.read_bytes())


def write_new(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def freeze_pool(runs, report_path, revision, protocol):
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

    models = {}
    recipe = None
    for seed in protocol["training_seeds"]:
        directory = runs / str(seed)
        bundle = directory / "bundle"
        hashes = {name: sha256_file(bundle / name) for name in FILES}
        if str(seed) in selected.models and selected.models[str(seed)] != hashes:
            raise ValueError(f"seed {seed} differs from the M5 actor")
        manifest = PolicyRuntime.load(bundle).manifest
        history = read(directory / "training.json")
        provenance = manifest["provenance"]
        checkpoint = sha256_file(directory / "final.zip")
        if (provenance["seed"] != seed or history["seed"] != seed or provenance["split"] != "train"
                or provenance["checkpoint"] != "final.zip"
                or checkpoint != provenance["checkpoint_sha256"] or checkpoint != history["checkpoint_sha256"]
                or provenance["training_source_sha256"] != selected.evidence["training_source"]["sha256"]
                or history["training_source_sha256"] != provenance["training_source_sha256"]):
            raise ValueError(f"seed {seed} has inconsistent training provenance")
        common = {k: manifest[k] for k in ("observation_contract", "action_contract", "policy",
                                            "robot_profile", "normalization", "safety")}
        common.update(training={k: v for k, v in provenance.items() if k not in {
            "seed", "checkpoint_sha256"}}, dependencies=history["dependencies"],
                      optimizer_steps=history["optimizer_steps"], batch_size=history["batch_size"])
        if recipe is not None and recipe != common:
            raise ValueError(f"seed {seed} has a different training recipe")
        recipe = common
        models[str(seed)] = {**hashes, "checkpoint_sha256": checkpoint,
                             "training_record_sha256": sha256_file(directory / "training.json")}
    return {"schema": "m6-selection-pool-v1", "m5_revision": revision, "m5_candidate_set": selected.evidence,
            "m5_report_sha256": sha256_file(report_path), "protocol_sha256": sha256_file(PROTOCOL),
            "map_sha256": sha256_file(MAP_ASSET), "evaluator_sha256": sha256_file(Path(__file__)),
            "checkpoint_role": protocol["checkpoint_role"], "models": models}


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


def rank(rows, protocol):
    seeds = protocol["training_seeds"]
    keys = {(m, s, p) for m in protocol["missions"] for s in protocol["sensor_seeds"] for p in protocol["profiles"]}
    by_seed = {s: {} for s in seeds}
    for row in rows:
        key = row["mission"], row["sensor_seed"], row["profile"]
        target = by_seed[row["training_seed"]]
        if key not in keys or key in target:
            raise ValueError("unexpected or duplicate selection trial")
        target[key] = row
    if any(set(trials) != keys for trials in by_seed.values()):
        raise ValueError("selection matrix incomplete")
    if any(r["outcome"] not in {"success", "collision", "timeout"} for r in rows):
        return [], None
    common = sorted(k for k in keys if all(t[k]["outcome"] == "success" for t in by_seed.values()))
    scores = []
    for seed, trials in by_seed.items():
        scores.append({
            "seed": seed,
            "dynamic_success": sum(t["outcome"] == "success" for k, t in trials.items() if k[0] != "selection-static"),
            "collisions": sum(t["outcome"] == "collision" for t in trials.values()),
            "static_success": sum(t["outcome"] == "success" for k, t in trials.items() if k[0] == "selection-static"),
            "static_timeouts": sum(t["outcome"] == "timeout" for k, t in trials.items() if k[0] == "selection-static"),
            "common_successes": len(common),
            "common_success_time": sum(trials[k]["elapsed_s"] for k in common),
        })

    def sort_key(score):
        ordered = []
        for criterion in protocol["ranking"]:
            name, direction = criterion.rsplit("_", 1)
            ordered.append(-score[name] if direction == "desc" else score[name])
        return ordered

    scores.sort(key=sort_key)
    return scores, scores[0]["seed"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", required=True, type=Path)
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
    pool = freeze_pool(args.runs, args.m5_report, args.m5_revision, protocol)
    if args.freeze:
        write_new(args.freeze, pool)
        return
    if read(args.pool) != pool:
        raise ValueError("selection pool or evaluation inputs changed after freeze")
    profiles = {"nominal": DynamicsProfile(),
                "measured": measured_variation(np.random.default_rng(protocol["profile_seed"]))}
    report = {"scope": "M6 Lite selection", "started_at_utc": datetime.now(timezone.utc).isoformat(),
              "pool_sha256": sha256_file(args.pool), "pool": pool,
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
