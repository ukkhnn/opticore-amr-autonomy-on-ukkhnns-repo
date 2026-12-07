"""Admit only the frozen sixth candidate, all four measured development gates and its eight clear starts."""
import json
import subprocess
import sys
from pathlib import Path

from confirmation_study import SHA256
from replication import study as shared
from worldchecked.study import check_primary_closed
sys.path.insert(0, str(shared.ROOT / "scripts/m6"))
from verify_headon_passage import summarize as summarize_passage

PROTOCOL = Path(__file__).with_name("protocol.json")
PREREGISTERED = "3c9cc3f607ca0a406230d86faba1d634c8f655f5"
STORAGE_REGISTRATION = "fece071394c0ef965ab3de65cd97e9a38e8076fd"
STORAGE_POLICY = "experiments/m6/sixth/storage.json"
PASSAGE_SCRIPT = "scripts/m6/verify_headon_passage.py"
SCOPES = {
    "stationary_contact": "Development regression of stationary contact on the retired fifth-study and eastbound training routes",
    "original_passage": "Development head-on passage on the published replication and two training routes",
}


def validate_passage(report, kind, policy, image, hashes):
    limits = policy["development_passage_gates"][kind]
    routes = limits["routes"]
    expected = [(mission, n, "operational", f"{mission}-{n:02d}") for n in range(limits["repeats"]) for mission in routes]
    keys = ("mission", "repeat", "arm", "directory")
    rows = report["trials"]
    scorer = policy["registered_inputs"][PASSAGE_SCRIPT]
    sha_key = "scorer_sha256" if kind == "stationary_contact" else "passage_scorer_sha256"
    shared.require(report["scope"] == SCOPES[kind] and report["verdict"] == "development_only"
                   and report["autonomy_revision"] == policy["frozen_candidate"] and not report["source_overrides"]
                   and report[sha_key] == scorer and SHA256.fullmatch(report["index_sha256"])
                   and [tuple(row[k] for k in keys) for row in rows] == expected,
                   "wrong development passage source, schedule, or scorer")
    if kind == "original_passage":
        shared.require(report["seed"] == 7 and report["bundle_hashes"] == hashes
                       and report["docker_image_id"] == image and report["upstream"] == policy["upstream_revision"]
                       and report["candidate_launch"] == policy["candidate_launch"], "wrong passage deployment")
    manifests = {"replicate-head_on":"experiments/m6/replication/missions.json",
                 "worldchecked-head_on-2":"experiments/m6/worldchecked/missions.json",
                 "dev-passage-east":"experiments/m6/headon-passage-development-missions.json",
                 "dev-passage-west":"experiments/m6/headon-passage-development-missions.json"}
    shared.require(report["manifest_sha256_by_mission"] == {m:policy["registered_inputs"][manifests[m]] for m in routes},
                   "incorrect development geometry")
    ids = [r["run_id"] for r in rows]
    shared.require(all(ids) and len(set(ids)) == len(ids), "missing or duplicate passage run")
    for row in rows:
        shared.require(row["outcome"] in ("success", "timeout", "collision", "arrival_outside_radius")
                       and "measurement_error" not in row and type(row.get("moving_lateral_pass")) is bool
                       and (row["outcome"] != "collision" or
                            (not row["moving_lateral_pass"] and type(row.get("stationary_contact")) is bool)),
                       "missing or inconsistent physical passage measurement")
    counts = {m:{"operational":summarize_passage([r for r in rows if r["mission"] == m])} for m in routes}
    shared.require(report["by_route"] == counts, "development passage totals differ from measured trials")
    for m in routes:
        metrics = counts[m]["operational"]
        shared.require(metrics["unmeasured"] == metrics["stationary_contact"] == 0, "unmeasured or stationary collision")
        if kind == "stationary_contact":
            shared.require(metrics["contact"] == 0, "contact in retired-route regression")
        if kind == "stationary_contact" or m in ("dev-passage-east", "dev-passage-west"):
            shared.require(metrics["pass_and_arrive"] >= 1, "no clean moving passage and arrival on required route")
    return ids


def storage_registration(revision, *, addendum=STORAGE_REGISTRATION, storage_policy=STORAGE_POLICY,
                         registration=PREREGISTERED, protocol=PROTOCOL):
    subprocess.run(["git", "-C", str(shared.ROOT), "merge-base", "--is-ancestor", addendum, revision], check=True)
    raw = shared.committed_file(addendum, storage_policy)
    shared.require(raw == (shared.ROOT/storage_policy).read_bytes() == shared.committed_file(revision, storage_policy),
                   "changed sixth trace registration")
    registered = json.loads(raw)
    codec = registered["encoder_source"]
    expected = registered["encoder_sha256"]
    shared.require(registered["study_registration"] == registration
                   and registered["protocol_sha256"] == shared.digest(protocol)
                   and shared.digest(shared.ROOT/codec) == expected == shared.hexdigest(shared.committed_file(revision, codec)),
                   "wrong sixth replay encoder or study")
    return {"registration_revision":addendum, "path":storage_policy, "sha256":shared.hexdigest(raw),
            "format":registered["format"], "encoder_source_revision":registered["encoder_source_revision"],
            "encoder_sha256":expected}


def evidence_at(revision, gate, operations, policy, image, *, protocol=PROTOCOL, registration=PREREGISTERED,
                storage=storage_registration, excluded_runs=()):
    shared.require((gate,operations) == (policy["development_gate_path"],policy["operations_report_path"]),
                   "sixth study requires its own eight-mission and seven-condition gates")
    pins = {**policy["registered_inputs"],policy["mission_manifest_path"]:policy["mission_manifest_sha256"],
            "experiments/m6/comparison_scores.py":policy["scoring_sha256"],
            "experiments/m6/sixth/geometry.py":policy["generator_sha256"],
            "experiments/m6/gazebo-protocol.json":policy["original_protocol_sha256"]}
    result = shared.evidence_at(revision,gate,operations,policy,image,protocol=protocol,registration=registration,pins=pins)
    shared.require(all(result[k]["autonomy_revision"] == policy["frozen_candidate"] for k in ("development_gate","operations_report")),
                   "sixth study requires the registered newly qualified runtime")
    reports = {}
    ids = {r["run_id"] for r in json.loads(shared.committed_file(revision,gate))["trials"]}
    shared.require(not ids.intersection(excluded_runs), "new development gate contains an earlier run")
    ids.update(excluded_runs)
    for kind, field in (("stationary_contact","stationary_contact_gate_path"),("original_passage","passage_gate_path")):
        path = policy[field]
        raw = shared.committed_file(revision,path)
        used = validate_passage(json.loads(raw),kind,policy,image,result["hashes"])
        shared.require(not ids.intersection(used), "reused run in the two separate development passage gates")
        ids.update(used)
        reports[kind] = {"path":path,"sha256":shared.hexdigest(raw),"autonomy_revision":policy["frozen_candidate"]}
    return {**result,"development_passage_reports":reports,"replay_storage":storage(revision)}


def with_preflight(evidence, directory, policy, verify_raw):
    if verify_raw:
        from sixth.preflight import verify
        checksum = verify(directory,evidence,policy)
    else:
        checksum = shared.digest(directory/"report.json")
    return {**evidence, "preflight_report":{"path":"preflight/report.json","sha256":checksum}}


def admission(args, policy):
    return shared.setup(args,policy,operations=args.sixth_operations,resolver=evidence_at)


def setup(args, policy, *, admit=None):
    evidence,bundle = (admit or admission)(args,policy)
    evidence = with_preflight(evidence,args.out.parent/"preflight",policy,args.trial is None)
    if args.mode == "reference" and args.trial is None:
        check_primary_closed(args.out.parent/"primary",evidence)
    return evidence,bundle
