"""Record a trained development policy set and verify its complete model lineage."""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def freeze(source, runs, parent_path=None):
    digest = sha(source)
    parent = json.loads(parent_path.read_text()) if parent_path is not None else None
    models = {}
    evidence = {}
    for seed in (7, 19, 31):
        run = runs / str(seed)
        manifest = json.loads((run / "bundle/bundle.json").read_text())
        record = json.loads((run / "training.json").read_text())
        origin = manifest["provenance"]
        if any(meta["seed"] != seed or meta["split"] != "train"
               or meta["training_source_sha256"] != digest for meta in (origin, record)):
            raise ValueError(f"source, split or seed mismatch in {run}")
        if sha(run / "final.zip") != origin["checkpoint_sha256"] or origin["checkpoint_sha256"] != record["checkpoint_sha256"]:
            raise ValueError(f"checkpoint mismatch in {run}")
        model = {name: sha(run / "bundle" / name) for name in ("bundle.json", "golden.npz", "weights.npz")}
        if any(model[name] != expected for name, expected in manifest["files"].items()):
            raise ValueError(f"invalid actor files in {run}")
        parent_digest = origin.get("parent_bundle_sha256")
        if parent_digest != (parent["models"][str(seed)]["bundle.json"] if parent is not None else None):
            raise ValueError(f"parent checkpoint lineage differs in {run}")
        models[str(seed)] = model
        evidence[str(seed)] = {**record, "training_record_sha256": sha(run / "training.json")}
    lineage = {"parent_candidate_set": str(parent_path.resolve().relative_to(ROOT))} if parent else {}
    return {**lineage, "format": "m5-development-candidates-v1", "split": "train",
            "training_source": {"path": str(source.resolve().relative_to(ROOT)), "sha256": digest},
            "models": models, "training": evidence}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--parent-set", type=Path)
    args = parser.parse_args()
    payload = freeze(args.source, args.runs, args.parent_set)
    with args.out.open("x") as stream:
        json.dump(payload, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
