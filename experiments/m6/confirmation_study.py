"""Verify the frozen follow-up design, the original weights and the revised system's development trials."""
import hashlib
import json
from pathlib import Path
import re
import subprocess

from candidate_set import candidate_identity, committed_file, load_selected_report
from mission_spec import MANIFEST, digest

ROOT = Path(__file__).resolve().parents[2]
DIRECTORY = Path(__file__).with_name("confirmation")
PROTOCOL = DIRECTORY / "protocol.json"
PREREGISTERED = "f24b8b4a439bfe27811f16b86d4755187c7a2072"
SHA256 = re.compile(r"[0-9a-f]{64}")


def validate_gate(gate, policy, hashes, image):
    expected = set(policy["gate_missions"])
    if (gate["scope"] != "M6 development checkpoint verification" or gate["verdict"] != "passed"
            or gate["candidate_launch"] != policy["candidate_launch"] or gate["source_overrides"]
            or gate["docker_image_id"] != image or gate["upstream"] != policy["upstream_revision"]
            or gate["seed"] != 7 or gate["bundle_hashes"] != hashes
            or gate["protocol_sha256"] != policy["original_protocol_sha256"]
            or not re.fullmatch("[0-9a-f]{40}", gate["autonomy_revision"])
            or not SHA256.fullmatch(gate["contact_calibration_sha256"])):
        raise ValueError("wrong development candidate, configuration, environment or calibration")
    trials = gate["trials"]
    if len(trials) != len(expected) or {r["mission"] for r in trials} != expected:
        raise ValueError("development gate requires every original train and selection mission once")
    ids, bags = set(), set()
    for row in trials:
        recorded = row["bag_sha256"]
        evidence = [row["run_sha256"], row["actor_sha256"], row["events_sha256"], *recorded.values()]
        bag = tuple(sorted(h for name, h in recorded.items() if name != "metadata.yaml"))
        if (row["arm"] != "operational" or row["outcome"] != "success"
                or not 0 <= row["physical_goal_error_m"] <= policy["physical_arrival_radius_m"]
                or not 0 < row["elapsed_s"] < policy["deadline_sim_s"]
                or not row["run_id"] or row["run_id"] in ids or not bag or bag in bags
                or "metadata.yaml" not in recorded or not all(SHA256.fullmatch(h) for h in evidence)):
            raise ValueError("development evidence failed physical criteria or provenance checks")
        ids.add(row["run_id"])
        bags.add(bag)


def check_runtime(gate_revision, revision):
    subprocess.run(["git", "-C", str(ROOT), "merge-base", "--is-ancestor",
                    gate_revision, revision], check=True)
    # The evidence report is committed after acquisition. Keep the exact runtime,
    # acquisition scripts, mission specifications and weights from its executable revision.
    subprocess.run(["git", "-C", str(ROOT), "diff", "--quiet", gate_revision, revision, "--",
                    "integrations/ros2", "packages/amr_lite", "experiments/m6/models",
                    "experiments/m2/mission_spec.py", "experiments/m2/missions.json", "experiments/m2/scene.py",
                    "experiments/m2/run_mission.py", "experiments/m5/candidate_set.py",
                    "experiments/m6/run_comparison.py", "experiments/m6/run_development.py",
                    "experiments/m6/comparison_scores.py", "experiments/m6/confirmation",
                    "scripts/m2/summarize_baseline.py", "scripts/m5/run_on_humble.sh",
                    "scripts/m5/run_local.sh", "scripts/m6/snapshot_development.py"], check=True)


def setup(args, policy):
    if PROTOCOL.read_bytes() != committed_file(PREREGISTERED, PROTOCOL.relative_to(ROOT)):
        raise ValueError("confirmation protocol differs from preregistration")
    manifest = ROOT / policy["mission_manifest_path"]
    checks = {manifest: policy["mission_manifest_sha256"], MANIFEST: policy["original_manifest_sha256"],
              DIRECTORY / "generate_missions.py": policy["generator_sha256"],
              DIRECTORY.parent / "gazebo-protocol.json": policy["original_protocol_sha256"],
              DIRECTORY.parent / "comparison_scores.py": policy["scoring_sha256"]}
    if any(digest(path) != expected for path, expected in checks.items()):
        raise ValueError("changed confirmation geometry, scoring or original protocol")
    revision = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()
    env = args.environment
    calibration = env / "contact-calibration.log"
    image = (env.parent / "docker-image-id").read_text().strip()
    prior = policy["previous_release_revision"]
    ready = json.loads(committed_file(prior, "experiments/m6/return-readiness.json"))
    if (image != ready["docker_image_id"] or (env / "autonomy.sha").read_text().strip() != revision
            or (env / "upstream.sha").read_text().strip() != policy["upstream_revision"]
            or "100% tests passed, 0 tests failed out of 2" not in calibration.read_text()):
        raise ValueError("confirmation requires the pinned calibrated acquisition environment")
    # The winning model was trained and selected before its opt-in operating logic changed.
    selected = load_selected_report(ready["model_source"]["path"], prior)
    bundle = ROOT / "experiments/m6/models/return-bc-passing-v2/7/bundle"
    seed, hashes = candidate_identity(bundle, selected)
    if seed != 7 or hashes != ready["hashes"]:
        raise ValueError("follow-up uses the previously selected seed 7 weights")
    raw = committed_file(revision, args.confirmation_gate)
    gate = json.loads(raw)
    validate_gate(gate, policy, hashes, image)
    check_runtime(gate["autonomy_revision"], revision)
    evidence = {"autonomy_revision": revision, "preregistered_revision": PREREGISTERED,
                "docker_image_id": image, "upstream": policy["upstream_revision"],
                "seed": seed, "hashes": hashes, "model_source": selected.evidence,
                "protocol_sha256": digest(PROTOCOL), "mission_manifest_sha256": digest(manifest),
                "candidate_launch": policy["candidate_launch"], "persistent_actor": policy["persistent_actor"],
                "development_gate": {"path": args.confirmation_gate, "sha256": hashlib.sha256(raw).hexdigest(),
                                     "autonomy_revision": gate["autonomy_revision"]}}
    return evidence, bundle
