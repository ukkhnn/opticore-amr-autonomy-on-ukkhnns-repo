"""Verify frozen candidate identities for the M5 train-split warehouse trials."""
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import sys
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


def add_candidate_arguments(parser):
    parser.add_argument("--followup-navigation", action="store_true",
                        help="exercise the optional M6 route and LiDAR guidance")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--candidate-set", help="repository-relative committed M5 development manifest")
    group.add_argument("--selection-report", help="repository-relative committed M6 selection result")


def load_requested_candidates(args):
    if args.selection_report is None:
        return load_candidate_set(args.candidate_set)
    return load_selected_report(args.selection_report)


def rankings_match(computed, reported, rows):
    """Preserve every rank and integer count across Python 3.10/3.12 float sums."""
    if computed == reported:
        return True
    if len(computed) != len(reported):
        return False
    by_case = {}
    for row in rows:
        key = row["mission"], row["sensor_seed"], row["profile"]
        by_case.setdefault(key, {})[row["training_seed"]] = row
    common = [by_case[k] for k in sorted(by_case)
              if all(row["outcome"] == "success" for row in by_case[k].values())]
    for actual, saved in zip(computed, reported):
        times = [case[actual["seed"]]["elapsed_s"] for case in common]
        # Humble adds left-to-right. Newer CPython uses compensated summation.
        sequential = 0.0
        for time_s in times:
            sequential += time_s
        if (saved.get("common_success_time") not in (sequential, math.fsum(times))
                or {**actual, "common_success_time": saved["common_success_time"]} != saved):
            return False
    return True


def load_selected_report(path, revision="HEAD"):
    sys.path.insert(0, str(ROOT / "experiments/m6"))
    from selection_scores import rank

    raw = committed_file(revision, path)
    report = json.loads(raw)
    pool_name = report["pool_file"]
    if Path(pool_name).name != pool_name or report["scope"] != "M6 Lite selection":
        raise ValueError("expected the M6 selection report and adjacent frozen pool")
    pool_raw = committed_file(revision, Path(path).with_name(pool_name))
    pool = json.loads(pool_raw)
    if (pool["schema"] != "m6-selection-pool-v1" or pool != report["pool"]
            or hashlib.sha256(pool_raw).hexdigest() != report["pool_sha256"]):
        raise ValueError("selection report differs from the frozen five-model pool")
    protocol_raw = committed_file(revision, "experiments/m6/selection-protocol.json")
    for code, key in (("scripts/m6/select_candidate.py", "evaluator_sha256"),
                      ("experiments/m6/selection_scores.py", "ranking_code_sha256")):
        if hashlib.sha256(committed_file(revision, code)).hexdigest() != pool[key]:
            raise ValueError("selection source differs from the frozen pool")
    protocol = json.loads(protocol_raw)
    if (hashlib.sha256(protocol_raw).hexdigest() != pool["protocol_sha256"]
            or set(pool["models"]) != set(map(str, protocol["training_seeds"]))):
        raise ValueError("selection protocol or models differ from the frozen pool")
    ranking, seed = rank(report["rows"], protocol)
    if seed is None or seed != report["selected_seed"] or not rankings_match(ranking, report["ranking"], report["rows"]):
        raise ValueError("reported winner differs from the frozen selection ranking")
    candidates = load_candidate_set(pool["m5_candidate_set"]["path"], pool["m5_revision"])
    if candidates.evidence != pool["m5_candidate_set"]:
        raise ValueError("M5 development evidence differs from the selection pool")
    subprocess.run(["git", "-C", str(ROOT), "diff", "--quiet", pool["m5_revision"], revision, "--",
                    "packages/amr_lite", "integrations/ros2/amr_learned_planner"], check=True)
    key = str(seed)
    return CandidateSet({key: {name: pool["models"][key][name] for name in FILES}}, {
        "path": str(path), "sha256": hashlib.sha256(raw).hexdigest(), "pool_sha256": report["pool_sha256"],
        "selected_seed": seed, "training_source": candidates.evidence["training_source"],
    })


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
