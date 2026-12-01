"""Keep new development candidates tied to their training code and bundle bytes."""
import hashlib
import json

import pytest

import candidate_set
from candidate_set import FILES, candidate_identity, load_candidate_set


def sha(data):
    return hashlib.sha256(data).hexdigest()


@pytest.fixture
def frozen(tmp_path, monkeypatch):
    trainer = b"train candidate"
    models = {}
    for seed in candidate_set.SEEDS:
        bundle = tmp_path / str(seed) / "bundle"
        bundle.mkdir(parents=True)
        for name in FILES[1:]:
            (bundle / name).write_bytes(f"{seed}-{name}".encode())
        files = {n: sha((bundle / n).read_bytes()) for n in FILES[1:]}
        manifest = {"files": files, "provenance": {"seed": seed, "training_source_sha256": sha(trainer)}}
        (bundle / "bundle.json").write_text(json.dumps(manifest))
        models[str(seed)] = {"bundle.json": sha((bundle / "bundle.json").read_bytes()), **files}
    spec = {"format": "m5-development-candidates-v1", "split": "train", "models": models,
            "training_source": {"path": "train.py", "sha256": sha(trainer)}}
    raw = {"set.json": json.dumps(spec).encode(), "train.py": trainer}
    monkeypatch.setattr(candidate_set, "committed_file", lambda rev, path: raw[path])
    return tmp_path, raw


def test_frozen_set_checks_all_bundle_bytes_and_source(frozen):
    runs, raw = frozen
    selection = load_candidate_set("set.json")
    for seed in candidate_set.SEEDS:
        got, hashes = candidate_identity(runs / str(seed) / "bundle", selection)
        assert (got, hashes) == (seed, selection.models[str(seed)])
    assert selection.evidence["sha256"] == sha(raw["set.json"])
    (runs / "7/bundle/weights.npz").write_bytes(b"other weights")
    with pytest.raises(ValueError, match="files differ"):
        candidate_identity(runs / "7/bundle", selection)
    raw["train.py"] += b"changes"
    with pytest.raises(ValueError, match="training source differs"):
        load_candidate_set("set.json")


def test_edited_bundle_and_wrong_split_or_incomplete_set_are_rejected(frozen):
    runs, raw = frozen
    selection = load_candidate_set("set.json")
    bundle = runs / "19/bundle"
    spec = json.loads((bundle / "bundle.json").read_bytes())
    spec["provenance"]["training_source_sha256"] = "0" * 64
    # Even a bundle whose own weights and checksum entry agree needs the pinned source.
    (bundle / "bundle.json").write_text(json.dumps(spec))
    selection.models["19"]["bundle.json"] = sha((bundle / "bundle.json").read_bytes())
    with pytest.raises(ValueError, match="frozen M5 candidate"):
        candidate_identity(bundle, selection)
    manifest = json.loads(raw["set.json"])
    raw["set.json"] = json.dumps({**manifest, "split": "selection"}).encode()
    with pytest.raises(ValueError, match="train-split"):
        load_candidate_set("set.json")
    del manifest["models"]["31"]
    raw["set.json"] = json.dumps(manifest).encode()
    with pytest.raises(ValueError, match="each M5 seed"):
        load_candidate_set("set.json")


@pytest.mark.parametrize("scenario", ["sequence", "pair", "fleet"])
def test_batch_forwards_manifest_and_rejects_wrong_driver_seed(frozen, monkeypatch, scenario):
    import subprocess
    from run_batch import run_case

    runs, _ = frozen
    selection = load_candidate_set("set.json")
    out = runs / "trial"

    def other_seed(command, **kwargs):
        assert command[command.index("--candidate-set") + 1] == "set.json"
        assert command[command.index("--bundle") + 1] == str(runs / "7/bundle")
        assert command[1].endswith(f"run_{scenario if scenario != 'sequence' else 'single'}.py")
        out.mkdir()
        (out / "run.json").write_text(json.dumps({
            "status": "verified", "seed": 19, "candidate_set": selection.evidence,
            "candidate_hashes": selection.models["19"],
        }))
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(subprocess, "run", other_seed)
    report = run_case(out, runs, scenario, 7, 0, selection)
    assert report["status"] == "invalid"
    assert "candidate identity differs" in report["error"]


def test_selected_suite_recomputes_ranking_and_sends_only_winner_to_all_seven(frozen, monkeypatch):
    import run_batch
    runs, blobs = frozen
    spec_path = "experiments/m6/selection-protocol.json"
    files = [spec_path, "scripts/m6/select_candidate.py", "experiments/m6/selection_scores.py"]
    blobs.update({p: (candidate_set.ROOT / p).read_bytes() for p in files})
    monkeypatch.setattr(candidate_set, "committed_file", lambda rev, path: blobs[str(path)])
    monkeypatch.setattr(candidate_set.subprocess, "run", lambda *a, **k: None)
    base = load_candidate_set("set.json")
    protocol = json.loads(blobs[spec_path])
    pool = {"schema": "m6-selection-pool-v1", "m5_revision": "dev", "m5_candidate_set": base.evidence,
            "evaluator_sha256": sha(blobs[files[1]]), "ranking_code_sha256": sha(blobs[files[2]]),
            "protocol_sha256": sha(blobs[spec_path]),
            "models": {str(seed): base.models["7"] for seed in protocol["training_seeds"]}}
    rows = [{"training_seed": seed, "mission": mission, "sensor_seed": sensor, "profile": profile,
             "outcome": "success", "elapsed_s": float(100 - seed)}
            for seed in protocol["training_seeds"] for mission in protocol["missions"]
            for sensor in protocol["sensor_seeds"] for profile in protocol["profiles"]]
    monkeypatch.syspath_prepend(str(candidate_set.ROOT / "experiments/m6"))
    from selection_scores import rank
    ranking, winner = rank(rows, protocol)
    assert winner == 55
    blobs["pool.json"] = json.dumps(pool).encode()
    report = {"scope": "M6 Lite selection", "pool": pool, "pool_file": "pool.json",
              "pool_sha256": sha(blobs["pool.json"]), "ranking": ranking, "rows": rows,
              "selected_seed": winner}
    blobs["report.json"] = json.dumps(report).encode()
    winner_set = candidate_set.load_selected_report("report.json")
    assert winner_set.evidence["selected_seed"] == winner and set(winner_set.models) == {"55"}
    seen = []
    def record(folder, candidates, case, seed, index, selected, followup_navigation):
        assert not followup_navigation
        assert selected == winner_set
        seen.append((case, seed))
        return {"status": "recorded", "passed": True}
    monkeypatch.setattr(run_batch, "run_case", record)
    monkeypatch.setattr(run_batch, "candidate_identity", lambda *a: (winner, None))
    monkeypatch.setattr(run_batch.sys, "argv", ["batch", "--suite", "selected", "--selection-report",
            "report.json", "--out", str(runs / "work"), "--candidates", str(runs)])
    assert run_batch.main() == 0
    assert seen == [(name, winner) for name in (*run_batch.SINGLE_CASES, "pair", "fleet")]
    blobs["report.json"] = json.dumps({**report, "selected_seed": 7}).encode()
    with pytest.raises(ValueError, match="reported winner"):
        candidate_set.load_selected_report("report.json")


def test_selection_receipt_accepts_exact_sums_from_both_python_runtimes():
    import math

    times = [100.] + [1e-15] * 10
    compensated = math.fsum(times)
    rows = [{"mission": "s", "profile": "p", "sensor_seed": i, "training_seed": 7,
             "outcome": "success", "elapsed_s": t} for i, t in enumerate(times)]
    computed = [{"seed": 7, "common_success_time": 100., "dynamic_success": 4}]
    reported = [{**computed[0], "common_success_time": compensated}]
    assert compensated != 100.
    assert candidate_set.rankings_match(computed, reported, rows)
    assert candidate_set.rankings_match(reported, computed, rows)
    assert not candidate_set.rankings_match(computed, [{**reported[0], "dynamic_success": 5}], rows)
    assert not candidate_set.rankings_match(computed, [{**reported[0], "common_success_time": 100.05}], rows)
