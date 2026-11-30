"""Exercise selection accounting on synthetic scores without running reserved missions."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import select_candidate as selector
from select_candidate import PROTOCOL, freeze_pool, freeze_stage, rank, read, sha256_file


def scores(protocol):
    return [{"training_seed": seed, "mission": m, "sensor_seed": s, "profile": p,
             "outcome": "success", "elapsed_s": float(seed)}
            for seed in protocol["training_seeds"] for m in protocol["missions"]
            for s in protocol["sensor_seeds"] for p in protocol["profiles"]]


def test_rank_pairs_same_missions_and_refuses_incomplete_or_invalid_evidence():
    protocol = read(PROTOCOL)
    rows = scores(protocol)
    ordered, chosen = rank(rows, protocol)
    assert chosen == 7 and ordered[0]["common_successes"] == 16
    row = next(row for row in rows if row["training_seed"] == 7 and row["mission"] == "selection-crossing")
    row["outcome"] = "collision"
    ordered, chosen = rank(rows, protocol)
    assert chosen == 19 and ordered[-1]["seed"] == 7 and ordered[0]["common_successes"] == 15
    row["outcome"] = "invalid"
    assert rank(rows, protocol) == ([], None)
    with pytest.raises(ValueError, match="incomplete"):
        rank(rows[1:], protocol)
    with pytest.raises(ValueError, match="duplicate"):
        rank(rows + [rows[0]], protocol)


def test_freeze_stops_before_any_model_or_mission_if_m5_incomplete(tmp_path):
    report = tmp_path / "report.json"
    report.write_text(json.dumps({"by_source": {"dev": {"conditions": []}}}))
    with pytest.raises(ValueError, match="M5 operational matrix"):
        freeze_pool(tmp_path / "unopened-runs", report, "dev", read(PROTOCOL))


def test_stage_freezes_distinct_parent_by_seed_and_rejects_a_mismatched_parent(tmp_path, monkeypatch):
    seeds = (7, 43)
    parent = {"candidate_set": {"path": "parents.json"}, "models": {}}
    for seed in seeds:
        directory = tmp_path / str(seed)
        bundle = directory / "bundle"
        bundle.mkdir(parents=True)
        (directory / "final.zip").write_bytes(f"checkpoint {seed}".encode())
        parent_hash = str(seed) * 3
        parent["models"][str(seed)] = {"bundle.json": parent_hash}
        provenance = {"seed": seed, "split": "train", "training_source_sha256": "trainer",
                      "parent_bundle_sha256": parent_hash, "checkpoint": "final.zip",
                      "checkpoint_sha256": sha256_file(directory / "final.zip")}
        manifest = {k: {} for k in ("observation_contract", "action_contract", "robot_profile",
                                    "normalization", "safety", "policy")}
        (bundle / "bundle.json").write_text(json.dumps({**manifest, "provenance": provenance}))
        (bundle / "golden.npz").write_bytes(b"golden")
        (bundle / "weights.npz").write_bytes(str(seed).encode())
        (directory / "training.json").write_text(json.dumps({**provenance, "dependencies": {},
            "cpu_threads": 1, "optimizer_steps": 2, "batch_size": 8, "supervised_examples": 16}))
    candidates = SimpleNamespace(evidence={"path": "stage.json", "training_source": {"sha256": "trainer"}}, models={})
    monkeypatch.setattr(selector, "committed_file", lambda *a: b'{"parent_candidate_set":"parents.json"}')
    monkeypatch.setattr(selector.PolicyRuntime, "load", lambda b: SimpleNamespace(manifest=read(Path(b) / "bundle.json")))
    models = freeze_stage(tmp_path, candidates, "dev", seeds, parent)
    assert models["7"]["checkpoint_sha256"] != models["43"]["checkpoint_sha256"]
    with pytest.raises(ValueError, match="supplied parent"):
        freeze_stage(tmp_path, candidates, "dev", seeds)
    parent["models"]["43"] = parent["models"]["7"]
    with pytest.raises(ValueError, match="parent lineage"):
        freeze_stage(tmp_path, candidates, "dev", seeds, parent)
