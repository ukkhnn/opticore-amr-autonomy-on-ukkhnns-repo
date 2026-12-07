"""Verify one completed six-run development regression with the registered native passage scorer."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiments/m6"))
import stationary_contact_review as review

SCORER = Path(__file__).with_name("verify_headon_passage.py")


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(session, out):
    index = session / "output/study/development/report.json"
    report = read(index)
    revision = (session / "input/revision").read_text().strip()
    registered = json.loads(subprocess.check_output(
        ["git", "show", f"{review.REGISTRATION}:{review.REGISTERED_POLICY}"], cwd=ROOT))
    expected_hashes = {str(review.RETIRED): registered["mission_manifest_sha256"],
                       str(review.EASTBOUND): registered["registered_inputs"][str(review.EASTBOUND)]}
    expected = [(mission, n, "operational", f"{mission}-{n:02d}") for n in range(review.REPEATS)
                for mission in review.MANIFESTS]
    rows = report["trials"]
    keys = ("mission", "repeat", "arm", "directory")
    env = session / "output/trials"
    gate = read(ROOT / registered["development_gate_path"])
    if ((env / "exit-status").read_text().strip() != "complete 0"
            or [tuple(row[k] for k in keys) for row in rows] != expected
            or report["scope"] != review.SCOPE or report["verdict"] != "development_only"
            or revision != report["autonomy_revision"] or revision != (env / "autonomy.sha").read_text().strip()
            or read(session / "input/source-overrides.json") != report["source_overrides"]
            or (env / "upstream.sha").read_text().strip() != report["upstream"] or report["upstream"] != gate["upstream"]
            or (env.parent / "docker-image-id").read_text().strip() != report["docker_image_id"]
            or report["docker_image_id"] != gate["docker_image_id"] or report["seed"] != 7
            or report["bundle_hashes"] != gate["bundle_hashes"] or report["candidate_launch"] != registered["candidate_launch"]
            or report["manifest_sha256"] != expected_hashes
            or any(digest(ROOT / path) != value for path,value in expected_hashes.items())
            or digest(SCORER) != registered["registered_inputs"]["scripts/m6/verify_headon_passage.py"]):
        raise ValueError("development run, schedule, or physical evidence identity mismatch")
    with TemporaryDirectory() as tmp:
        metrics = Path(tmp) / "passages.json"
        args = [sys.executable, str(SCORER), "--index", str(index), "--out", str(metrics)]
        for manifest in review.MANIFESTS.values():
            args.extend(("--manifest", str(ROOT / manifest)))
        subprocess.run(args, check=True)
        verified = read(metrics)
    if (verified["index_sha256"] != digest(index) or set(verified["by_route"]) != set(review.MANIFESTS)
            or [tuple(r[k] for k in keys) for r in verified["trials"]] != expected
            or any(verified["manifest_sha256_by_mission"][mission] != expected_hashes[str(path)]
                   for mission,path in review.MANIFESTS.items())):
        raise ValueError("passage measurements differ from the completed six-run schedule")
    # The generic scorer also lists unrelated IDs found in the same manifests.
    verified["manifest_sha256_by_mission"] = {m: expected_hashes[str(p)] for m, p in review.MANIFESTS.items()}
    result = {**verified, "scope": review.SCOPE, "verdict": "development_only", "autonomy_revision":revision,
              "source_overrides":report["source_overrides"], "scorer_sha256":digest(SCORER)}
    with out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    verify(args.session.resolve(), args.out)
