"""Check that the seventh study reuses an unopened schedule and only admits its own exact candidate."""
import json
import sys

import pytest
import run_comparison as runner
from sixth import preflight, study as previous
from seventh import study

P = runner.read(study.PROTOCOL)


def test_exact_unopened_design_and_no_pooled_runs():
    assert json.loads(runner.committed_file(study.PREREGISTERED, study.PROTOCOL.relative_to(runner.ROOT))) == P
    closed, excluded = study.unopened_predecessor(P)
    assert closed["independent"]["goal_dispatches"] == 0 and len(excluded) == 15
    prior = runner.read(previous.PROTOCOL)
    assert P["mission_manifest_path"] == prior["mission_manifest_path"]
    for mode, slots in (("primary",1040),("reference",80)):
        scheduled = runner.jobs(mode, P)
        assert scheduled == runner.jobs(mode,prior) and len(scheduled) == slots
    for key in ("schedule_seed","mission_manifest_sha256","physical_arrival_radius_m","deadline_sim_s",
                "maximum_contact_increase","raw_storage","development_passage_gates"):
        altered = {**P,key:None}
        with pytest.raises(ValueError, match="route, schedule, criteria"):
            study.unopened_predecessor(altered)
    with pytest.raises(ValueError, match="own eight-mission"):
        study.evidence_at(study.PREREGISTERED, prior["development_gate_path"], prior["operations_report_path"], P, "image")
    with pytest.raises(ValueError, match="own eight-mission"):
        previous.evidence_at(study.PREREGISTERED, P["development_gate_path"], P["operations_report_path"], prior, "image")
    for previous_report, kind in (("sixth-passage", "original_passage"), ("sixth-stationary-contact", "stationary_contact")):
        previous_data=runner.read(runner.ROOT/f"experiments/m6/{previous_report}.json")
        with pytest.raises(ValueError, match="wrong development passage source"):
            previous.validate_passage(previous_data,kind,P,"image",{})


def test_missing_new_gate_blocks_first_observation(monkeypatch,tmp_path):
    out = tmp_path/"preflight"
    cli = ["preflight","--environment",str(tmp_path),"--out",str(out),"--confirmation-gate",
           P["development_gate_path"],"--seventh-operations",P["operations_report_path"]]
    monkeypatch.setattr(sys,"argv",cli)
    def deny(args, policy):
        assert args.seventh_operations == policy["operations_report_path"]
        raise ValueError("new gates unavailable")
    monkeypatch.setattr(study, "admission", deny)
    with pytest.raises(ValueError, match="new gates unavailable"):
        preflight.main(study, "--seventh-operations")
    assert not out.exists()


def test_earlier_gates_scores_and_codec_still_reproduce():
    prior = runner.read(previous.PROTOCOL)
    assert previous.storage_registration(previous.STORAGE_REGISTRATION)["encoder_sha256"] == P["registered_inputs"]["experiments/m6/sixth/replay_storage.py"]
    assert runner.file_hash(previous.PROTOCOL) == P["registered_inputs"]["experiments/m6/sixth/protocol.json"]
    assert P["frozen_candidate"] != prior["frozen_candidate"]
    for route in ("experiments/m6/worldchecked/missions.json",P["mission_manifest_path"],"experiments/m6/sixth/replay_storage.py"):
        assert (runner.ROOT/route).read_bytes() == runner.committed_file(P["previous_unopened_study"]["closure_revision"],route)


def test_storage_adapter_binds_both_registrations_and_studies():
    storage = study.storage_registration(study.STORAGE_REGISTRATION)
    assert storage["codec_sha256"] == previous.storage_registration(previous.STORAGE_REGISTRATION)["encoder_sha256"]
    assert runner.trace_storage(P).STORAGE == ".seventh-replay"
    assert runner.trace_storage(runner.read(previous.PROTOCOL)).STORAGE == ".sixth-replay"
