"""Audit seed 7's five single-robot and two fleet regressions on the qualified M6 candidate."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / path) for path in ("experiments/m6", "experiments/m5", "experiments/m2", "scripts/m5")]
from candidate_set import committed_file, load_candidate_set, load_selected_report
from confirmation_study import PROTOCOL, validate_gate
from run_batch import SINGLE_CASES, cases
from run_single import scenario
from scene import world_xy
from summarize_followup import display_path, sha256, trial

CASES = (*SINGLE_CASES, "pair", "fleet")


def read(path):
    return json.loads(path.read_bytes())


def require(ok, message):
    if not ok:
        raise ValueError(message)


def namespace_modes(path, robots, dual):
    counts = {r: Counter() for r in robots}
    active_without_mode = Counter()
    phases = []
    with path.open() as stream:
        for line in stream:
            event = json.loads(line)
            if event["kind"] == "phase_passed":
                phases.append(event["value"])
            if event["kind"] != "health":
                continue
            robot = event["robot"] if dual else "amr1"
            health = event["value"] if dual else event["payload"]
            if health.get("goal_id") and health.get("status") == "NORMAL":
                mode = health.get("navigation_mode")
                if isinstance(mode, str) and mode:
                    counts[robot][mode] += 1
                else:
                    active_without_mode[robot] += 1
    if any(not v for v in counts.values()) or active_without_mode:
        raise ValueError(f"missing active opt-in mode on a robot namespace in {path}")
    return counts, phases


def check_single(directory, case, run):
    expected = json.loads(json.dumps(scenario(case, 2)))
    require(run["case"] == expected, f"{case}: published scenario differs from the original M5 condition")
    require(run["driver_sha256"] == hashlib.sha256(committed_file(run["autonomy_commit"],
            "experiments/m5/run_single.py")).hexdigest(), f"{case}: driver source mismatch")
    manifests = run["effective_parameter_sha256"]
    for name, checksum in manifests.items():
        path = directory/"parameters"/(name.rsplit("/", 1)[-1]+".yaml")
        require(sha256(path) == checksum, f"{name}: effective parameter hash mismatch")
    for node in ("m3_policy", "cmd_arbiter"):
        name = "/amr1/" + node
        params = yaml.safe_load((directory/"parameters"/(node+".yaml")).read_bytes())[name]["ros__parameters"]
        require(name in manifests and params.get("followup_navigation") is True, f"{name}: hybrid mode disabled")
    with (directory/"episodes.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    require([leg["row"] for leg in run["legs"]] == rows, f"{case}: episode records differ")
    for leg, goal in zip(run["legs"], expected["goals"]):
        require(math.isclose(math.dist(leg["world_xy"], world_xy(goal)), leg["physical_goal_error_m"], abs_tol=1e-12)
                and leg["row"]["run_id"] == run["run_id"], f"{case}: wrong world-space arrival or episode ID")
    modes, _ = namespace_modes(directory/"control.jsonl", ["amr1"], False)
    return {"active_health_modes": modes, "effective_parameter_sha256": manifests}


def check_dual(directory, case, run, summary, map_hash, manager_hash):
    robots = ("amr1", "amr2")
    for name in ("initial_graph", "final_graph"):
        graph = run[name]
        publishers = (graph["graph"] if case == "fleet" else graph)["publishers"]
        for robot in robots:
            for topic, owner in (("cmd_vel", "cmd_arbiter"), ("learned_planner/health", "m3_policy")):
                require(publishers[f"/{robot}/{topic}"] == [f"/{robot}/{owner}"],
                        f"{case}: incorrect ROS authority for {robot}/{topic}")
    require(run["map_sha256"] == map_hash, f"{case}: map mismatch")
    if case == "fleet":
        require(run["manager_sha256"] == manager_hash and run["min_separation_m"] > run["separation_stop_m"],
                "fleet manager or separation bound differs")
    modes, phases = namespace_modes(directory/"witness.jsonl", robots, True)
    require(phases == run["phases_passed"], f"{case}: completed phases differ from witness")
    for robot in robots:
        samples = summary["contacts"][robot]
        require(samples["samples"] > 0 and samples["hit_samples"] == samples["max_collision_events"] == 0,
                f"{case}: missing clear physical contact witness for {robot}")
        require(summary["raw_sha256"].get(f"policies/{robot}.jsonl"),
                f"{case}: missing policy trace on {robot}")
    return {"active_health_modes": modes, "phases_witnessed": phases}


def summarize(output, gate_path, replication=False, multiroute=False):
    base = output/"trials"
    summary_path = base/"development/summary.json"
    batch = read(summary_path)
    revision = (base/"autonomy.sha").read_text().strip()
    image = (output/"docker-image-id").read_text().strip()
    upstream = (base/"upstream.sha").read_text().strip()
    if replication or multiroute:
        from replication import study
        protocol = study.PROTOCOL
        if multiroute:
            from multiroute.study import PROTOCOL as protocol
        prereg = read(protocol)
        old = prereg["previous_release_revision"]
        ready, selected = study.inherited_model(prereg)
    else:
        prereg = read(PROTOCOL)
        old = prereg["previous_release_revision"]
        ready = json.loads(committed_file(old, "experiments/m6/return-readiness.json"))
        selected = load_selected_report(ready["model_source"]["path"], old)
    gate = read(gate_path)
    validate_gate(gate, prereg, ready["hashes"], image)
    # The gate and M5 batch may finish in either order. Compare the software that drives the robots.
    subprocess.run(["git", "-C", str(ROOT), "diff", "--quiet", gate["autonomy_revision"], revision, "--",
                    "integrations/ros2", "packages/amr_lite", "experiments/m6/models"], check=True)
    require(image == ready["docker_image_id"] and upstream == ready["upstream"], "M5 environment mismatch")
    require("100% tests passed, 0 tests failed out of 2" in (base/"contact-calibration.log").read_text(),
            "M5 session did not pass both contact calibrations")
    require((output.parent/"input/revision").read_text().strip() == revision, "M5 input and built revisions differ")
    seed = ready["seed"]
    candidates = load_candidate_set(batch["candidate_set"]["path"], revision)
    require(batch["candidate_set"] == candidates.evidence
            and candidates.models[str(seed)] == selected.models[str(seed)] == ready["hashes"], "wrong seed 7 bundle")
    acquired = output.parent/"input/candidates"/str(seed)/"bundle"
    for name, checksum in ready["hashes"].items():
        require(sha256(acquired/name) == checksum, "acquired input differs from selected " + name)
    require(batch["suite"] == "all" and batch["expected_trials"] == batch["finished_trials"] == len(CASES)
            and [(row["case"], row["seed"]) for row in batch["results"]] == [(case, seed) for case in CASES]
            and batch["finished_at_utc"], "expected a finished, one-seed M5 all suite")
    prior = json.loads(committed_file(old, "experiments/m6/return-selected-warehouse.json"))
    manager_hash = next(t["manager_sha256"] for t in prior["trials"] if t["case"] == "fleet")
    map_hash = json.loads(committed_file(old, "experiments/m2/missions.json"))["map_sha256"]
    rows = []
    partitions = set()
    expected_dirs = {case: f"{i+1:02d}-{case}-{seed}" for i, (case, s) in enumerate(cases("all")) if s == seed}
    for row in batch["results"]:
        case = row["case"]
        name = row["directory"]
        require(name == expected_dirs[case], f"{case}: unexpected batch directory")
        directory = summary_path.parent/name
        result = trial(row, directory, revision, ready["hashes"], candidates.evidence)
        rows.append(result)
        if result["outcome"] != "passed":
            continue
        try:
            run = read(directory/"run.json")
            require(run.get("followup_navigation") is True, f"{case}: follow-up controller not selected")
            require(run["ign_partition"] not in partitions, f"{case}: reused simulator partition")
            partitions.add(run["ign_partition"])
            if case in ("pair", "fleet"):
                proof = check_dual(directory, case, run, result, map_hash, manager_hash)
            else:
                proof = check_single(directory, case, run)
            result.update(proof)
        except (ValueError, KeyError, OSError, TypeError) as exc:
            result.update(outcome="invalid", error=str(exc))
    outcomes = {r["outcome"] for r in rows}
    verdict = "invalid" if "invalid" in outcomes else "failed" if "failed" in outcomes else "passed"
    native_exit = (base/"exit-status").read_text().strip()
    if verdict == "passed":
        require(batch["suite_verdict"] == "passed" and native_exit == "complete 0", "M5 suite exit disagrees with passes")
    return {"scope": "M6 follow-up seed 7 M5 operational verification", "verdict": verdict,
            "autonomy_revision": revision, "upstream": upstream, "docker_image_id": image,
            "native_exit": native_exit, "native_verdict": batch["suite_verdict"],
            "candidate_launch": gate["candidate_launch"], "seed": seed, "bundle_hashes": ready["hashes"],
            "selection": selected.evidence, "candidate_set": candidates.evidence, "output": display_path(output),
            "development_gate": {"path": display_path(gate_path), "sha256": sha256(gate_path),
                                 "autonomy_revision": gate["autonomy_revision"]},
            "session_sha256": {display_path(p): sha256(p) for p in (summary_path, base/"contact-calibration.log",
                               base/"exit-status", output/"session.log")}, "trials": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="run_local's output directory for a finished all suite, M5_SEED=7")
    parser.add_argument("--gate", required=True, type=Path, help="the qualified eight-mission development report")
    parser.add_argument("--out", required=True, type=Path)
    phase = parser.add_mutually_exclusive_group()
    phase.add_argument("--multiroute", action="store_true", help="use the fourth study model and qualification")
    phase.add_argument("--replication", action="store_true", help="verify the bundle from the audited post-squash release")
    args = parser.parse_args()
    report = summarize(args.session.resolve(), args.gate.resolve(), args.replication, args.multiroute)
    with args.out.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")
    raise SystemExit({"passed": 0, "failed": 3, "invalid": 1}[report["verdict"]])


if __name__ == "__main__":
    main()
