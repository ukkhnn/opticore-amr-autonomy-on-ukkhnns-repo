"""Qualify the selected warehouse controller on train and selection missions in Gazebo."""
import argparse
import os
from pathlib import Path
from types import SimpleNamespace

import run_comparison as compare
import stationary_contact_review as stationary

REVIEW_MANIFEST = Path("experiments/m6/confirmation/missions.json")
REVIEW_MISSIONS = ("confirm-crossing", "confirm-head_on")
VARIANT_MANIFEST = Path("experiments/m6/motion-development-missions.json")
PASSAGE_MANIFEST = Path("experiments/m6/headon-passage-development-missions.json")
REPLICATION_MANIFEST = Path("experiments/m6/replication/missions.json")


def return_blockages(spec):
    """Reverse only the original development aisles, keeping the box and its timer fixed."""
    cases = [{**case, "id": case["id"] + "-return", "from": case["to"], "to": case["from"]}
             for case in spec["missions"] if case["split"] in ("train", "selection") and case["family"] == "blockage"]
    stations = {name: spec["stations"][name] for case in cases for name in (case["from"], case["to"])}
    return {**spec, "missions": cases, "stations": stations}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--environment", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    spec = compare.load_cases()
    available = {r["id"] for r in spec["missions"] if r["split"] in ("train", "selection")}
    reverse = return_blockages(spec)
    diagnostics = {r["id"] for r in reverse["missions"]}
    mode = os.environ.get("M6_DEV_MODE", "candidate")
    review = mode in ("motion-pilot", "motion-review")
    variants = mode == "motion-variants"
    passage = mode == "passage-review"
    regression = mode == stationary.MODE
    if mode not in ("candidate", "baseline") and not (review or variants or passage or regression):
        raise ValueError(f"unknown development mode: {mode}")
    launch = ["command:=operational"]
    if mode != "baseline":
        launch.append("followup_navigation:=true")
    requested = os.environ.get("M6_DEV_MISSIONS", "").split()
    eligible = set(REVIEW_MISSIONS) if review else available | diagnostics
    missions = requested or (list(REVIEW_MISSIONS) if review else sorted(available))
    if variants:
        names = [row["id"] for row in compare.load_cases(compare.ROOT / VARIANT_MANIFEST)["missions"]]
        eligible = set(names)
        missions = requested or names
    if passage:
        # The original stationary-axis encounter has been published in full.
        released = compare.read(compare.ROOT / "experiments/m6/replication-results/verification.json")
        published_hash = compare.digest(compare.ROOT / REPLICATION_MANIFEST)
        if published_hash != released["evidence"]["mission_manifest_sha256"]:
            raise ValueError("passage review requires the published replication geometry")
        new_cases = compare.load_cases(compare.ROOT / PASSAGE_MANIFEST)["missions"]
        if any(c["split"] != "train" or c["family"] != "head_on" for c in new_cases):
            raise ValueError("passage development routes must be train head-on missions")
        passage_paths = {"replicate-head_on": REPLICATION_MANIFEST, **{c["id"]: PASSAGE_MANIFEST for c in new_cases}}
        eligible = set(passage_paths)
        missions = requested or list(passage_paths)
    if regression:
        passage_paths = stationary.MANIFESTS
        eligible = set(passage_paths)
        missions = list(passage_paths)
        if requested and requested != missions:
            raise ValueError("stationary-contact review has a fixed two-route schedule")
    if not set(missions) <= eligible or len(missions) != len(set(missions)):
        raise ValueError("mission is duplicated or outside the selected development suite")
    policy = compare.read(compare.PROTOCOL)
    evidence, bundle = compare.setup(SimpleNamespace(mode="smoke", operations_report=None, environment=args.environment), policy)
    overrides = compare.read(Path("/input/source-overrides.json"))
    for name, sha in overrides.items():
        if compare.digest(compare.ROOT / name) != sha:
            raise ValueError(f"development snapshot differs: {name}")
    environment = {**evidence, "source_overrides": overrides, "candidate_launch": launch}
    report = {"scope": "M6 development checkpoint verification", "candidate_launch": launch,
              "autonomy_revision": evidence["autonomy_revision"], "docker_image_id": evidence["docker_image_id"],
              "upstream": evidence["upstream"], "protocol_sha256": evidence["protocol_sha256"], "seed": evidence["seed"],
              "bundle_hashes": evidence["hashes"], "source_overrides": overrides,
              "contact_calibration_sha256": compare.digest(args.environment / "contact-calibration.log"),
              "verdict": "development_only", "trials": []}
    if review:
        manifest = compare.ROOT / REVIEW_MANIFEST
        released = compare.read(compare.ROOT / "experiments/m6/confirmation-results/verification.json")
        checksum = compare.digest(manifest)
        if checksum != released["evidence"]["mission_manifest_sha256"]:
            raise ValueError("review requires the already published mission geometry")
        policy = {**policy, "mission_manifest_path": str(REVIEW_MANIFEST)}
        report.update(scope="Development regression on the published 192-pair study",
                      retired_manifest_sha256=checksum)
    if variants:
        policy = {**policy, "mission_manifest_path": str(VARIANT_MANIFEST)}
        report.update(scope="Moving-obstacle development variants",
                      variant_manifest_sha256=compare.digest(compare.ROOT / VARIANT_MANIFEST))
    if passage:
        report.update(scope="Development head-on passage on the published replication and two training routes",
                      retired_manifest_sha256=published_hash,
                      variant_manifest_sha256=compare.digest(compare.ROOT / PASSAGE_MANIFEST))
    if regression:
        checksums = stationary.check_inputs(compare, evidence, policy, launch)
        report.update(scope=stationary.SCOPE, manifest_sha256=checksums)
        policy = {**policy, "candidate_launch": launch}
    args.out.mkdir(parents=True, exist_ok=False)
    reverse_path = args.out.resolve() / "return-blockages.json"
    if set(missions) & diagnostics:
        compare.save(reverse_path, reverse)
    repeats = {"motion-review": 4, "passage-review": 3, stationary.MODE: stationary.REPEATS}.get(mode, 1)
    jobs = [(mission, repeat) for repeat in range(repeats) for mission in missions]
    for i, (mission, repeat) in enumerate(jobs):
        folder = args.out / (f"{mission}-{repeat:02d}" if review or passage or regression else mission)
        arm = "operational"
        print(f"{i+1}/{len(jobs)} {folder.name} {mode}", flush=True)
        options = [policy["localization"], policy["navigation_tuning"],
                   f"m3_bundle:={bundle}", f"m3_trace:={folder / 'replay.jsonl'}", *launch]
        job = (mission, arm, repeat)
        case_policy = {**policy, "mission_manifest_path": str(reverse_path)} if mission in diagnostics else policy
        if passage or regression:
            case_policy = {**policy, "mission_manifest_path": str(passage_paths[mission])}
        try:
            compare.run_trial(compare.resolve_case(mission, case_policy), "b1", repeat, 81, folder, extra_launch=options,
                              extra_nodes=["survey_localization", "m3_policy"], evidence={**environment, "arm": arm},
                              persistent_actor=mode != "baseline")
        except (RuntimeError, OSError, ValueError) as exc:
            print(f"{mission}: {exc}", flush=True)
        try:
            result = compare.score(folder, job, case_policy, environment)
            if mode != "baseline" and result["outcome"] in compare.MEASURED:
                import yaml
                params = yaml.safe_load((folder / "parameters/m3_policy.yaml").read_bytes())["/amr1/m3_policy"]["ros__parameters"]
                if params["followup_navigation"] is not True:
                    raise ValueError("follow-up navigation not active")
        except (RuntimeError, OSError, ValueError, KeyError, TypeError) as exc:
            result = {"outcome": "unknown", "detail": str(exc)}
        row = {"mission": mission, "repeat": repeat, "arm": arm, **result}
        if review or passage or regression:
            row["directory"] = folder.name
        report["trials"].append(row)
        if mode == "candidate" and set(missions) == available and i + 1 == len(missions):
            report["verdict"] = "passed" if all(t["outcome"] == "success" for t in report["trials"]) else "failed"
        compare.save(args.out / "report.json", report)
        print(f"{mission}: {result['outcome']} {result.get('detail', '')}", flush=True)


if __name__ == "__main__":
    main()
