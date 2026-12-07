"""Bind the single seventh candidate to four new qualifications and a previously unopened schedule."""
import json
from pathlib import Path

from sixth import study as sixth
from sixth.study import PASSAGE_SCRIPT, with_preflight
from replication import study as shared

PROTOCOL = Path(__file__).with_name("protocol.json")
PREREGISTERED = "c5d1376284ca2de1917fbc4906af259ad858a687"
STORAGE_REGISTRATION = "b007d9bd521e4f53a067c99550b619e0f33bb5fe"
STORAGE_POLICY = "experiments/m6/seventh/storage.json"


def unopened_predecessor(policy):
    info = policy["previous_unopened_study"]
    source = shared.committed_file(info["closure_revision"], info["closure_path"])
    checksum = shared.hexdigest(source)
    closed = json.loads(source)
    previous = json.loads(shared.committed_file(info["registration"], "experiments/m6/sixth/protocol.json"))
    shared.require(checksum == policy["registered_inputs"][info["closure_path"]]
                   and info["registration"] == closed["registered"] == sixth.PREREGISTERED
                   and closed["candidate"] == previous["frozen_candidate"] != policy["frozen_candidate"]
                   and closed["protocol_sha256"] == policy["registered_inputs"]["experiments/m6/sixth/protocol.json"]
                   and closed["decision"] == "candidate_not_admitted_retain_b1"
                   and closed["independent"] == {"preflight_starts":0, "primary_slots":0, "primary_pairs":0,
                                                "reference_slots":0, "raw_directory_created":False, "goal_dispatches":0},
                   "previous protocol, non-admission or zero independent observations do not verify")
    mutable = {"schema", "frozen_candidate", "development_gate_path", "operations_report_path",
               "stationary_contact_gate_path", "passage_gate_path", "registered_inputs", "previous_unopened_study"}
    shared.require({k:v for k,v in policy.items() if k not in mutable} ==
                   {k:v for k,v in previous.items() if k not in mutable}
                   and all(policy["registered_inputs"].get(k) == v for k,v in previous["registered_inputs"].items()),
                   "seventh route, schedule, criteria, collection policy or analysis differs")
    excluded = set()
    for kind in ("six", "nine"):
        item = closed["development"][kind]
        raw = shared.committed_file(info["closure_revision"], item["file"])
        shared.require(shared.hexdigest(raw) == item["sha256"] == policy["registered_inputs"][item["file"]],
                       "previous development evidence differs")
        excluded.update(row["run_id"] for row in json.loads(raw)["trials"])
    return {"closure_revision":info["closure_revision"], "path":info["closure_path"], "sha256":checksum,
            "independent":closed["independent"], "development_blinding":info["development_blinding"]}, excluded


def storage_registration(revision):
    storage = sixth.storage_registration(revision, addendum=STORAGE_REGISTRATION, storage_policy=STORAGE_POLICY,
                                         registration=PREREGISTERED, protocol=PROTOCOL)
    registered = json.loads(shared.committed_file(revision, STORAGE_POLICY))
    codec = registered["codec_source"]
    checksum = registered["codec_sha256"]
    shared.require(checksum == shared.hexdigest(shared.committed_file(revision, codec)) == shared.digest(shared.ROOT/codec)
                   and registered["prior_storage_registration_sha256"] == shared.digest(shared.ROOT/sixth.STORAGE_POLICY),
                   "different underlying lossless codec or original storage registration")
    return {**storage, "codec_sha256":checksum, "codec_source_revision":registered["codec_source_revision"]}


def evidence_at(revision, gate, operations, policy, image):
    prior, excluded = unopened_predecessor(policy)
    evidence = sixth.evidence_at(revision, gate, operations, policy, image, protocol=PROTOCOL, registration=PREREGISTERED,
                                 storage=storage_registration, excluded_runs=excluded)
    return {**evidence, "previous_unopened_study":prior}


def admission(args, policy):
    return shared.setup(args, policy, operations=args.seventh_operations, resolver=evidence_at)


def setup(args, policy):
    return sixth.setup(args, policy, admit=admission)
