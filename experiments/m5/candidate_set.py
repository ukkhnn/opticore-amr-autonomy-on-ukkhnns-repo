"""Verify frozen candidate identities for the M5 train-split warehouse trials."""
import hashlib
import json
from pathlib import Path
import re
import subprocess
from typing import NamedTuple

ROOT = Path(__file__).resolve().parents[2]
SEEDS = (7, 19, 31)
FILES = ("bundle.json", "weights.npz", "golden.npz")


class CandidateSet(NamedTuple):
    models: dict
    evidence: dict


def committed_file(revision, path):
    relative = Path(path)
    if relative.is_absolute() or ".." in relative.parts or not relative.parts:
        raise ValueError("expected a repository-relative file path")
    return subprocess.check_output(["git", "-C", str(ROOT), "cat-file", "blob", f"{revision}:{relative}"])


def load_candidate_set(path, revision="HEAD"):
    if path is None:
        return None
    raw = committed_file(revision, path)
    manifest = json.loads(raw)
    if manifest.get("format") != "m5-development-candidates-v1" or manifest.get("split") != "train":
        raise ValueError("expected a frozen M5 train-split candidate set")
    models = manifest["models"]
    if set(models) != {str(seed) for seed in SEEDS} or any(
        set(files) != set(FILES) or any(not re.fullmatch(r"[0-9a-f]{64}", h) for h in files.values())
        for files in models.values()
    ):
        raise ValueError("expected hashes of all three bundle files for each M5 seed")
    source = manifest["training_source"]
    if hashlib.sha256(committed_file(revision, source["path"])).hexdigest() != source["sha256"]:
        raise ValueError("training source differs from candidate-set manifest")
    return CandidateSet(models, {"path": str(path), "sha256": hashlib.sha256(raw).hexdigest(),
                                 "training_source": source})


def candidate_identity(bundle, candidate_set=None):
    hashes = {name: hashlib.sha256((bundle / name).read_bytes()).hexdigest() for name in FILES}
    manifest = json.loads((bundle / "bundle.json").read_text())
    provenance = manifest["provenance"]
    seed = provenance["seed"]
    if manifest["files"] != {name: hashes[name] for name in ("weights.npz", "golden.npz")}:
        raise ValueError("candidate files differ from bundle manifest")
    if candidate_set is None:
        score = json.loads((ROOT / "experiments/m4/followup/mixed.json").read_text())
        approved = {entry["seed"]: entry["bundle_sha256"] for entry in score["training"]}
        if not score["mixed"]["gate"]["eligible"] or approved.get(seed) != hashes["bundle.json"]:
            raise ValueError("expected an M4 candidate from the promoted three-seed configuration")
    elif (candidate_set.models.get(str(seed)) != hashes
          or provenance.get("training_source_sha256") != candidate_set.evidence["training_source"]["sha256"]):
        raise ValueError("bundle or training source differs from the frozen M5 candidate")
    return seed, hashes
