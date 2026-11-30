"""Compare fixed Lite development conditions across local candidate revisions."""
from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path

from evaluate_transfer import CASES, PRIMARY, REPOSITORY_ROOT, SENSOR_SEEDS, sha256_file


def load_revision(directory, suites, archive=None):
    rows = []
    sources = []
    for seed in (7, 19, 31):
        bundle = None
        for suite, prefix in suites.items():
            path = directory / f"{prefix}-{seed}.json"
            report = json.loads(path.read_text())
            if report["scope"] != "Lite development" or report["suite"] != suite or report["training_seed"] != seed:
                raise ValueError(f"unexpected report identity: {path}")
            if bundle is not None and report["bundle_sha256"] != bundle:
                raise ValueError(f"bundle changed between suites: {path}")
            bundle = report["bundle_sha256"]
            if archive is not None:
                reference = archive["reports"][f"primary-full-{seed}.json"]
                if bundle != reference["bundle_sha256"] or (suite == "m4-primary" and report["rows"] != reference["rows"]):
                    raise ValueError(f"baseline differs from archived M4 development control: {path}")
            key = "case" if suite == "transfer" else "mission"
            families = CASES if suite == "transfer" else PRIMARY
            expected = {(name, s, p) for name in families for s in SENSOR_SEEDS for p in ("nominal", "measured")}
            actual = {(r[key], r["sensor_seed"], r["profile"]) for r in report["rows"]}
            if expected != actual or len(actual) != len(report["rows"]):
                raise ValueError(f"incomplete or duplicate conditions: {path}")
            for r in report["rows"]:
                outcome = r["outcome"]
                if outcome not in ("success", "collision", "timeout", "invalid"):
                    raise ValueError(f"unknown outcome: {outcome}")
                rows.append({"training_seed": seed, "sensor_seed": r["sensor_seed"], "suite": suite,
                             "profile": r["profile"], "case": r[key], "outcome": outcome,
                             "passed": r.get("passed", outcome == "success")})
            sources.append({"report": str(path), "sha256": sha256_file(path), "bundle_sha256": bundle,
                            "evaluator_sha256": report["evaluator_sha256"], "suite": suite, "training_seed": seed,
                            "started_at_utc": report["started_at_utc"], "finished_at_utc": report["finished_at_utc"]})
    counts = {}
    for family in (*CASES, *PRIMARY):
        selected = [r for r in rows if r["case"] == family]
        counts[family] = {"trials": len(selected), "passed": sum(r["passed"] for r in selected),
                          "outcomes": dict(Counter(r["outcome"] for r in selected))}
    return {"raw_reports": sources, "by_case": counts, "rows": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_directory", type=Path)
    parser.add_argument("--baseline-transfer", required=True, help="filename prefix before -SEED.json")
    parser.add_argument("--baseline-primary", required=True)
    parser.add_argument("--candidate", nargs="+", required=True, help="prefix before -SUITE-SEED.json")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    archive = REPOSITORY_ROOT / "experiments/m4/followup/mixed.json"
    baseline = load_revision(args.input_directory, {"transfer": args.baseline_transfer, "m4-primary": args.baseline_primary},
                             json.loads(archive.read_text()))
    revisions = {}
    for name in args.candidate:
        revisions[name] = load_revision(args.input_directory, {s: f"{name}-{s}" for s in ("transfer", "m4-primary")})
    hashes = {r["evaluator_sha256"] for revision in (baseline, *revisions.values()) for r in revision["raw_reports"]}
    if len(hashes) != 1:
        raise ValueError("development reports used different evaluation sources")
    result = {"scope": "Lite development", "original_m4_control_sha256": sha256_file(archive),
              "baseline": baseline, "candidates": revisions}
    with args.out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
