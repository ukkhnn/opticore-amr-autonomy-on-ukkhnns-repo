"""The closed head-on encounter and the existing eastbound control for a six-run development review."""
from pathlib import Path

MODE = "stationary-contact-review"
SCOPE = "Development regression of stationary contact on the retired fifth-study and eastbound training routes"
RETIRED = Path("experiments/m6/worldchecked/missions.json")
EASTBOUND = Path("experiments/m6/headon-passage-development-missions.json")
MANIFESTS = {"worldchecked-head_on-2": RETIRED, "dev-passage-east": EASTBOUND}
REGISTRATION = "994a3dcc7dcd198b8b708d8364fee2e259cc263a"
REGISTERED_POLICY = Path("experiments/m6/worldchecked/protocol.json")
REPEATS = 3


def check_inputs(compare, evidence, policy, launch):
    import json
    registration = json.loads(compare.committed_file(REGISTRATION, REGISTERED_POLICY))
    checksums = {str(RETIRED): registration["mission_manifest_sha256"],
                 str(EASTBOUND): registration["registered_inputs"][str(EASTBOUND)]}
    if any(compare.digest(compare.ROOT / name) != sha for name, sha in checksums.items()):
        raise ValueError("retired or training regression geometry differs from its registered source")
    gate_path = registration["development_gate_path"]
    if compare.digest(compare.ROOT / gate_path) != registration["registered_inputs"][gate_path]:
        raise ValueError("different original seed-7 qualification")
    gate = compare.read(compare.ROOT / gate_path)
    if (evidence["seed"] != gate["seed"] or evidence["hashes"] != gate["bundle_hashes"]
            or evidence["docker_image_id"] != gate["docker_image_id"]
            or evidence["upstream"] != gate["upstream"] or launch != registration["candidate_launch"]
            or evidence["protocol_sha256"] != registration["original_protocol_sha256"]
            or policy["physical_arrival_radius_m"] != .25 or policy["deadline_sim_s"] != 120):
        raise ValueError("development review requires the qualified seed-7 bundle and physical settings")
    for mission, manifest in MANIFESTS.items():
        case = compare.resolve_case(mission, {"mission_manifest_path": str(manifest)})
        if case["timeout_sec"] != 120 or case["family"] != "head_on" or not case["actor"]:
            raise ValueError("unexpected development regression case")
    return checksums
