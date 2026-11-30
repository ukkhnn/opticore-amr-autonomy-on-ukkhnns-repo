"""Archive the selected checkpoint's seven Gazebo operational trials and raw hashes."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts/m5"), str(ROOT / "experiments/m5")]
from candidate_set import load_selected_report
from run_batch import SINGLE_CASES
from summarize_followup import display_path, sha256, trial


def summarize(output):
    base = output / "trials"
    summary_path = base / "development/summary.json"
    summary = json.loads(summary_path.read_bytes())
    revision = (base / "autonomy.sha").read_text().strip()
    selected = load_selected_report(summary["candidate_set"]["path"], revision)
    seed = selected.evidence["selected_seed"]
    expected = {(case, seed) for case in (*SINGLE_CASES, "pair", "fleet")}
    rows = summary["results"]
    if (summary["suite"] != "selected" or summary["candidate_set"] != selected.evidence
            or {(r["case"], r["seed"]) for r in rows} != expected or len(rows) != len(expected)):
        raise ValueError("selected operational matrix or actor identity is incomplete")
    trials = [trial(r, summary_path.parent / r["directory"], revision, selected.models[str(seed)],
                    selected.evidence) for r in rows]
    outcomes = {t["outcome"] for t in trials}
    verdict = "invalid" if "invalid" in outcomes else "failed" if "failed" in outcomes else "passed"
    return {"scope": "M6 selected-checkpoint M5 operational verification", "selection": selected.evidence,
            "autonomy_revision": revision, "upstream": (base / "upstream.sha").read_text().strip(),
            "docker_image_id": (output / "docker-image-id").read_text().strip(), "output": display_path(output),
            "session_sha256": {display_path(p): sha256(p) for p in (
                summary_path, base / "contact-calibration.log", output / "session.log")},
            "trials": trials, "verdict": verdict}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="run_local output directory")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    report = summarize(args.session.resolve())
    with args.out.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    raise SystemExit({"passed": 0, "failed": 3, "invalid": 1}[report["verdict"]])
