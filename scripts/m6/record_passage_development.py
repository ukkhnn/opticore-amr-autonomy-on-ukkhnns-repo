"""Publish one complete native development session with measured passage and raw evidence hashes."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from verify_headon_passage import digest, read


ROOT = Path(__file__).resolve().parents[2]
GEOMETRY = ROOT / "experiments/m6"
SCORER = Path(__file__).with_name("verify_headon_passage.py")


def record(session):
    output = session / "output"
    directory = output / "study/development"
    index = directory / "report.json"
    report = read(index)
    published = GEOMETRY / "replication/missions.json"
    variants = GEOMETRY / "headon-passage-development-missions.json"
    if ((output / "trials/exit-status").read_text().strip() != "complete 0"
            or report["scope"] != "Development head-on passage on the published replication and two training routes"
            or report["source_overrides"]
            or (session / "input/revision").read_text().strip() != report["autonomy_revision"]
            or read(session / "input/source-overrides.json") != {}
            or report["retired_manifest_sha256"] != digest(published)
            or report["variant_manifest_sha256"] != digest(variants)):
        raise ValueError("incomplete session or development acquisition identity mismatch")
    routes = ["replicate-head_on", *(r["id"] for r in read(variants)["missions"])]
    schedule = [(mission, rep) for rep in range(3) for mission in routes]
    if [(r["mission"], r["repeat"]) for r in report["trials"]] != schedule:
        raise ValueError("development session does not contain all nine scheduled trials in order")
    with TemporaryDirectory() as tmp:
        measurements = Path(tmp) / "measurements.json"
        subprocess.run([sys.executable, str(SCORER), "--index", str(index), "--manifest", str(published),
                        "--manifest", str(variants), "--out", str(measurements)], check=True)
        measured = read(measurements)
    if measured["index_sha256"] != digest(index) or len(measured["trials"]) != len(schedule):
        raise ValueError("passage measurements do not cover the native index")
    for row, original in zip(measured["trials"], report["trials"]):
        if any(row[key] != original.get(key) for key in ("directory", "mission", "repeat", "outcome", "arm", "run_id")):
            raise ValueError("measured passage identity differs from its native slot")
        source = directory / row["directory"]
        # Preserve evidence even for a dispatched trial whose outcome could not be measured.
        hashes = {name: digest(source / name) for name in
                  ("run.json", "actor.jsonl", "episodes.csv", "episodes.events.jsonl") if (source / name).is_file()}
        hashes["bag"] = {p.name: digest(p) for p in sorted((source / "bag").glob("*")) if p.is_file()}
        if original.get("bag_sha256") and hashes["bag"] != original["bag_sha256"]:
            raise ValueError("native bag hash differs from the acquisition scorer")
        row.update(raw_sha256=hashes, termination=original["detail"],
                   elapsed_s=original.get("elapsed_s"), physical_goal_error_m=original.get("physical_goal_error_m"))
    return {**{k: v for k, v in report.items() if k != "trials"}, "session": session.name,
            "passage_scorer_sha256": digest(SCORER), **measured}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="one sealed .cowork/m5/live-* development directory")
    parser.add_argument("--out", type=Path, required=True, help="new evidence JSON")
    args = parser.parse_args()
    receipt = record(args.session)
    with args.out.open("x") as stream:
        stream.write(json.dumps(receipt, indent=2, allow_nan=False) + "\n")
