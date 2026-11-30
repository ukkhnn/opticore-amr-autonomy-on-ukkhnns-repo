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
