"""Run a serial M5 development batch and keep measured failures distinct from missing data."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import subprocess
import sys

from candidate_set import SEEDS, add_candidate_arguments, candidate_identity, load_requested_candidates

SINGLE_CASES = ("baseline", "blockage", "sequence", "faults", "transport")
GOAL_TOLERANCE_M = 0.25
BLOCKAGE_EVENTS = {"moving_before_obstacle", "stopped_before_release", "actor_removed", "advanced_after_release"}
FAULT_EVENTS = {"drop_scans", "stale_stop", "restored_scans_motion", "fallback_motion",
                "learned_recovery", "cancel_sent", "cancelled_stop"}


def cases(suite):
    if suite == "all":
        names = (*SINGLE_CASES, "pair", "fleet")
    elif suite == "paired":
        names = ("baseline", "blockage")
    else:
        names = (suite,)
    return [(case, seed) for case in names for seed in ((7,) if case in ("pair", "fleet") else SEEDS)]


def assess_single(report, case):
    legs = report["legs"]
    expected = len(report["case"]["goals"])
    # A failed leg can stop the driver before the remaining waypoints are issued.
    all_issued = len(legs) == expected
    statuses = [leg["row"]["termination_reason"] for leg in legs]
    successes = [tuple(leg["row"][k] for k in ("termination_reason", "success", "collision_known", "collision"))
                 == ("ARRIVED", "1", "1", "0") for leg in legs]
    for i, leg in enumerate(legs):
        if statuses[i] == "ARRIVED":
            error = leg["physical_goal_error_m"]
            successes[i] = (successes[i] and math.isfinite(error) and 0 <= error <= GOAL_TOLERANCE_M
                            and leg["states"].get("LEARNED", 0) > 0)
    checks = {"all_legs_recorded": all_issued}
    if case == "faults":
        checks["cancel_and_replacement"] = (all_issued and len(legs) == 2 and statuses[0] == "CANCELLED"
                                             and legs[0]["row"]["collision_known"] == "1"
                                             and legs[0]["row"]["collision"] == "0" and successes[1])
        checks["fault_sequence_observed"] = bool(legs) and FAULT_EVENTS <= legs[0]["events"].keys()
    else:
        checks["collision_free_arrivals"] = bool(legs) and all(successes)
    if case == "blockage":
        checks["stop_and_restart_observed"] = bool(legs) and BLOCKAGE_EVENTS <= legs[0]["events"].keys()
    return {"checks": checks, "passed": all(checks.values()), "leg_outcomes": statuses}


def run_case(folder, candidates, case, seed, index, selected=None, followup_navigation=False):
    here = Path(__file__).resolve().parent
    two_robots = case in ("pair", "fleet")
    command = [sys.executable, str(here / (f"run_{case}.py" if two_robots else "run_single.py")),
               "--bundle", str(candidates / str(seed) / "bundle"), "--out", str(folder),
               "--domain", str(70 + index)]
    if selected:
        flag = "--selection-report" if "selected_seed" in selected.evidence else "--candidate-set"
        command.extend((flag, selected.evidence["path"]))
    if not two_robots:
        command.extend(("--case", case))
    if followup_navigation:
        command.append("--followup-navigation")
    with folder.with_suffix(".log").open("x") as log:
        rc = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT).returncode
    path = folder / "run.json"
    result = {"case": case, "seed": seed, "directory": folder.name, "exit_code": rc}
    if not path.exists():
        return {**result, "status": "invalid", "error": "missing run.json"}
    try:
        report = json.loads(path.read_text())
        if followup_navigation and report.get("followup_navigation") is not True:
            raise ValueError("operational regression did not request the follow-up controller")
        if selected and (report.get("candidate_set") != selected.evidence
                         or report.get("training_seed", report.get("seed")) != seed
                         or report.get("candidate_hashes", report.get("bundle_sha256")) != selected.models[str(seed)]):
            raise ValueError("driver candidate identity differs from frozen batch")
        if not two_robots and rc == 0 and report["status"] == "recorded":
            assessment = assess_single(report, case)
            if not report["legs"] or any(leg["row"]["collision_known"] != "1" for leg in report["legs"]):
                return {**result, **assessment, "status": "invalid", "error": "incomplete contact coverage"}
            return {**result, "status": "recorded", **assessment}
        if two_robots and rc == 0 and report["status"] == "verified":
            return {**result, "status": "recorded", "passed": True}
        if two_robots and rc != 0 and report["status"] == "failed":
            return {**result, "status": "recorded", "passed": False, "phase": report.get("phase"),
                    "error": report.get("error")}
    except (OSError, TypeError, KeyError, ValueError, AttributeError) as exc:
        return {**result, "status": "invalid", "error": f"invalid run.json: {exc}"}
    return {**result, "status": "invalid", "driver_status": report.get("status"), "error": report.get("error")}


def verdict(results):
    if any(row["status"] != "recorded" for row in results):
        return "invalid", 1
    if any(not row["passed"] for row in results):
        return "failed", 3
    return "passed", 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_candidate_arguments(parser)
    parser.add_argument("--candidates", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--suite", choices=("all", "paired", *SINGLE_CASES, "pair", "fleet", "selected"), default="all")
    parser.add_argument("--seed", choices=SEEDS, type=int, help="rerun only this candidate")
    args = parser.parse_args()
    if (args.suite == "selected") != bool(args.selection_report) or (args.selection_report and args.seed is not None):
        parser.error("the selected suite requires --selection-report and chooses its seed from that report")
    selected = load_requested_candidates(args)
    if args.selection_report:
        seed = selected.evidence["selected_seed"]
        jobs = [(i, case, seed) for i, case in enumerate((*SINGLE_CASES, "pair", "fleet"))]
    else:
        jobs = [(i, case, seed) for i, (case, seed) in enumerate(cases(args.suite))
                if args.seed is None or seed == args.seed]
    if not jobs:
        parser.error("this suite has no trial for the requested seed")
    if selected:
        for seed in map(int, selected.models):
            bundle_seed, _ = candidate_identity(args.candidates / str(seed) / "bundle", selected)
            if bundle_seed != seed:
                raise ValueError(f"candidate directory {seed} contains another training seed")
    args.out.mkdir(parents=True, exist_ok=False)
    output = args.out.resolve()
    report = {"suite": args.suite, "expected_trials": len(jobs), "started_at_utc": datetime.now(timezone.utc).isoformat(),
              "results": []}
    if selected:
        report["candidate_set"] = selected.evidence
    for index, case, seed in jobs:
        name = f"{index+1:02d}-{case}-{seed}"
        print(f"Starting {name}", flush=True)
        result = run_case(output / name, args.candidates.resolve(), case, seed, index,
                          selected, args.followup_navigation)
        report["results"].append(result)
        report["finished_trials"] = len(report["results"])
        report["finished_at_utc"] = datetime.now(timezone.utc).isoformat() if len(report["results"]) == len(jobs) else None
        report["suite_verdict"] = verdict(report["results"])[0] if report["finished_at_utc"] else "running"
        pending = output / "summary.tmp"
        pending.write_text(json.dumps(report, indent=2) + "\n")
        pending.replace(output / "summary.json")
        print(f"{name}: {result['status']}, passed={result.get('passed')}", flush=True)
    return verdict(report["results"])[1]


if __name__ == "__main__":
    sys.exit(main())
