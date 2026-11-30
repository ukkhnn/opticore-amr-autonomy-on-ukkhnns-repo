"""Record a trained development policy set and verify its complete model lineage."""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def freeze(source, runs):
    digest = sha(source)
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
        models[str(seed)] = model
        evidence[str(seed)] = {**record, "training_record_sha256": sha(run / "training.json")}
    return {"format": "m5-development-candidates-v1", "split": "train",
            "training_source": {"path": str(source.resolve().relative_to(ROOT)), "sha256": digest},
            "models": models, "training": evidence}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    payload = freeze(args.source, args.runs)
    with args.out.open("x") as stream:
        json.dump(payload, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
