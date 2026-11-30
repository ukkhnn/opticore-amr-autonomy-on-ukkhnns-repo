"""Compare explicit Gazebo development sessions with the original M5 conditions."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiments/m5"))
from candidate_set import load_candidate_set
from run_batch import assess_single, cases


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def display_path(path):
    return str(path.relative_to(ROOT) if path.is_relative_to(ROOT) else path)


def raw_hashes(directory):
    paths = [directory / filename for filename in (
        "run.json", "control.jsonl", "witness.jsonl", "episodes.csv",
        "episodes.events.jsonl", "replay.jsonl", "launch.log")]
    for folder in ("policies", "bag"):
        paths.extend(sorted((directory / folder).glob("*")))
    return {str(path.relative_to(directory)): sha256(path) for path in paths if path.is_file()}


def contact_witness(path):
    contacts = {name: {"samples": 0, "hit_samples": 0, "max_collision_events": None}
                for name in ("amr1", "amr2")}
    with path.open() as stream:
        for line in stream:
            event = json.loads(line)
            if event.get("kind") == "contact":
                data = event["value"]
                robot = contacts[event["robot"]]
                robot["samples"] += 1
                robot["hit_samples"] += int(data["collision"])
                robot["max_collision_events"] = max(robot["max_collision_events"] or 0,
                                                    data["collision_events"])
    return contacts


def trial(row, directory, commit, model, evidence=None):
    result = {"case": row["case"], "seed": row["seed"], "directory": display_path(directory),
              "raw_sha256": raw_hashes(directory), "outcome": "invalid"}
    if row.get("error"):
        result["error"] = row["error"]
    try:
        report = json.loads((directory / "run.json").read_text())
        if report.get("autonomy_commit") != commit:
            raise ValueError("driver revision missing or different from build")
        if report.get("training_seed", report.get("seed")) != row["seed"]:
            raise ValueError("driver seed differs from batch")
        if report.get("candidate_set") != evidence:
            raise ValueError("driver candidate set differs from batch")
        case = row["case"]
        result["bundle_sha256"] = report["bundle_sha256"]
        actual_model = report.get("candidate_hashes", report["bundle_sha256"])
        expected_model = model if isinstance(actual_model, dict) else model["bundle.json"]
        if (actual_model != expected_model or (evidence and actual_model != model)):
            raise ValueError("driver bundle differs from the frozen candidate")
        if case in ("pair", "fleet"):
            result.update({k: report[k] for k in (
                "started_at_utc", "finished_at_utc", "phase", "phases_passed", "hold",
                "hold_duration_live_scans_s", "hold_displacement_m", "forward_progress_m",
                "min_separation_m", "manager_sha256") if k in report})
            result["contacts"] = contact_witness(directory / "witness.jsonl")
            if row["status"] == "recorded":
                if report["status"] == "verified" and row["exit_code"] == 0:
                    result["outcome"] = "passed"
                elif report["status"] == "failed" and row["exit_code"] != 0:
                    result["outcome"] = "failed"
        else:
            if report["case"]["id"] != f"m5-train-{case}":
                raise ValueError("driver scenario differs from batch")
            result["started_at_utc"] = datetime.fromtimestamp(report["wall_started_unix"], timezone.utc).isoformat()
            result["finished_at_utc"] = datetime.fromtimestamp(report["wall_finished_unix"], timezone.utc).isoformat()
            result["planned_legs"] = len(report["case"]["goals"])
            result["legs"] = []
            for leg in report["legs"]:
                csv = leg["row"]
                result["legs"].append({
                    "goal_id": csv["goal_id"], "termination": csv["termination_reason"],
                    "collision": csv["collision"] == "1" if csv["collision_known"] == "1" else None,
                    "physical_goal_error_m": leg["physical_goal_error_m"],
                    "learned_ticks": leg["states"].get("LEARNED", 0), "events": list(leg["events"]),
                })
            assessment = assess_single(report, case)
            result["checks"] = assessment["checks"]
            if not result["legs"] or any(leg["collision"] is None for leg in result["legs"]):
                result["error"] = "incomplete contact coverage"
            elif row["status"] == report["status"] == "recorded" and row["exit_code"] == 0:
                result["outcome"] = "passed" if assessment["passed"] else "failed"
    except (OSError, TypeError, KeyError, ValueError) as exc:
        result["error"] = str(exc)
    return result


def summarize(outputs):
    baseline_path = ROOT / "experiments/m5/live-development.json"
    baseline = json.loads(baseline_path.read_text())
    original = {(row["case"], row["seed"]): row for row in baseline["final_trials"]}
    planned = cases("all")
    if len(original) != len(baseline["final_trials"]) or set(original) != set(planned):
        raise ValueError("original M5 condition list differs from development protocol")
    groups = defaultdict(list)
    for output in sorted(outputs):
        base = output / "trials"
        summary_path = base / "development/summary.json"
        summary = json.loads(summary_path.read_text())
        revision = (base / "autonomy.sha").read_text().strip()
        evidence = summary.get("candidate_set")
        models = baseline["models"]
        if evidence is not None:
            selected = load_candidate_set(evidence["path"], revision)
            if selected.evidence != evidence:
                raise ValueError(f"{summary_path}: candidate set differs from the committed manifest")
            models = selected.models
        if groups[revision] and groups[revision][0].get("candidate_set") != evidence:
            raise ValueError("summarize each candidate set separately for this revision")
        attempts = []
        for row in summary["results"]:
            if (row["case"], row["seed"]) not in original:
                raise ValueError(f"{summary_path}: unknown condition {row}")
            directory = summary_path.parent / row["directory"]
            attempts.append(trial(row, directory, revision, models[str(row["seed"])], evidence))
        groups[revision].append({
            "directory": display_path(output), "suite": summary["suite"],
            "started_at_utc": summary["started_at_utc"], "finished_at_utc": summary["finished_at_utc"],
            "batch_verdict": summary["suite_verdict"], "upstream": (base / "upstream.sha").read_text().strip(),
            "docker_image_id": (output / "docker-image-id").read_text().strip(),
            "session_sha256": {str(path.relative_to(output)): sha256(path) for path in
                               (summary_path, base / "contact-calibration.log", output / "session.log")},
            "trials": attempts,
        })
        if evidence is not None:
            groups[revision][-1]["candidate_set"] = evidence
    sources = {}
    for revision, sessions in groups.items():
        attempts = defaultdict(list)
        for session in sorted(sessions, key=lambda item: item["started_at_utc"]):
            for item in session["trials"]:
                attempts[(item["case"], item["seed"])].append(item)
        conditions = []
        for key in planned:
            rows = attempts[key]
            observed = Counter(r["outcome"] for r in rows)
            valid = {r["outcome"] for r in rows if r["outcome"] != "invalid"}
            bundles = {json.dumps(r["bundle_sha256"], sort_keys=True) for r in rows
                       if "bundle_sha256" in r and r["outcome"] != "invalid"}
            if len(valid) > 1 or len(bundles) > 1:
                outcome = "mixed"
            elif valid:
                outcome = valid.pop()
            else:
                outcome = "invalid" if rows else "missing"
            conditions.append({"case": key[0], "seed": key[1],
                               "original_outcome": "passed" if original[key]["passed"] else "failed",
                               "followup_outcome": outcome, "attempts": dict(observed)})
        sources[revision] = {"conditions": conditions, "counts": dict(Counter(
            row["followup_outcome"] for row in conditions)), "sessions": sessions}
    return {"scope": "M5 development", "original": {"path": display_path(baseline_path),
            "sha256": sha256(baseline_path), "counts": baseline["counts"]}, "by_source": sources}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", type=Path, nargs="+", help="explicit run_local output directories")
    parser.add_argument("--output", type=Path, required=True, help="new report path")
    args = parser.parse_args()
    sessions = [path.resolve() for path in args.sessions]
    if len(sessions) != len(set(sessions)):
        parser.error("the same session was supplied twice")
    result = json.dumps(summarize(sessions), ensure_ascii=False, indent=2, allow_nan=False)
    with args.output.open("x") as stream:
        stream.write(result + "\n")


if __name__ == "__main__":
    main()
