"""Verify sixth-study admission and compatibility with earlier frozen studies without physics."""
import json
import os
from pathlib import Path

import pytest
import run_comparison as runner
from sixth import geometry, preflight, study
from worldchecked import study as fifth

ROOT = runner.ROOT
P = runner.read(study.PROTOCOL)


def test_preregistered_geometry_and_schedule_exclude_prior_cases():
    assert json.loads(runner.committed_file(study.PREREGISTERED,"experiments/m6/sixth/protocol.json")) == P
    old = runner.read(fifth.PROTOCOL)
    for key in ("families","repeats_by_family","reference_repeats_per_family","physical_arrival_radius_m","deadline_sim_s",
                "bootstrap_seed","bootstrap_draws","maximum_contact_increase","maximum_static_timeout_increase",
                "maximum_static_completion_loss","required_dynamic_completion_gain","operations_headon_requirements"):
        assert old[key] == P[key]
    for name in geometry.USED:
        assert runner.file_hash(ROOT/name) == P["registered_inputs"][name]
    spec = runner.load_cases(ROOT/P["mission_manifest_path"])
    kit = Path(os.environ.get("M5_PILOT_KIT",geometry.KIT))
    if kit.is_file():
        assert geometry.generate(kit) == spec
    for m in spec["missions"]:
        a,b = [spec["stations"][m[k]] for k in ("from","to")]
        for source in geometry.USED:
            prior = runner.read(ROOT/source)
            for last in prior["missions"]:
                u,v=(prior["stations"][last[k]] for k in ("from","to"))
                assert not geometry.previous.lateral_duplicate(a,b,u,v) and not geometry.previous.lateral_duplicate(u,v,a,b)
    for mode,n in (("primary",1040),("reference",80)):
        jobs = runner.jobs(mode,P)
        assert len(jobs) == len(set(jobs)) == n and len({m for m,_,_ in jobs}) == 8
        assert P["schedule_sha256"][mode] != old["schedule_sha256"][mode]
    with pytest.raises(ValueError,match="own eight-mission"):
        study.evidence_at(study.PREREGISTERED,old["development_gate_path"],old["operations_report_path"],P,"image")


def fixture(kind):
    cfg=P["development_passage_gates"][kind]
    orig=runner.read(ROOT/"experiments/m6/headon-passage-689d234.json")
    routes=cfg["routes"]
    rows=[{"mission":m,"repeat":n,"directory":f"{m}-{n:02d}","arm":"operational","run_id":f"{kind}-{m}-{n}",
           "moving_lateral_pass":True,"outcome":"success"} for n in range(3) for m in routes]
    measurement_sources = dict(orig["manifest_sha256_by_mission"])
    measurement_sources["worldchecked-head_on-2"]=P["registered_inputs"]["experiments/m6/worldchecked/missions.json"]
    report={**orig,"trials":rows,"autonomy_revision":P["frozen_candidate"],"scope":study.SCOPES[kind],
            "scorer_sha256":P["registered_inputs"][study.PASSAGE_SCRIPT],
            "manifest_sha256_by_mission":{m:measurement_sources[m] for m in routes}}
    def recount():
        report["by_route"]={m:{"operational":study.summarize_passage([r for r in rows if r["mission"]==m])} for m in routes}
    recount()
    return report,recount


@pytest.mark.parametrize("kind", ["original_passage","stationary_contact"])
def test_development_gates_bind_measured_trials_to_candidate(kind):
    report,recount=fixture(kind)
    args=(kind,P,report["docker_image_id"],report["bundle_hashes"])
    assert len(study.validate_passage(report,*args)) == len(report["trials"])
    for delta in ({"autonomy_revision":"0"*40},{"trials":report["trials"][:-1]},{"scope":"M6 independent comparison"},
                  {"by_route":{}},{"source_overrides":{"robot":"override"}}):
        with pytest.raises(ValueError):
            study.validate_passage({**report,**delta},*args)
    target=next(r for r in report["trials"] if r["mission"] == "dev-passage-east")
    target.update(outcome="collision",moving_lateral_pass=False,stationary_contact=True)
    recount()
    with pytest.raises(ValueError,match="stationary"):
        study.validate_passage(report,*args)
    target["stationary_contact"]=False
    recount()
    if kind=="stationary_contact":
        with pytest.raises(ValueError,match="contact in retired"):
            study.validate_passage(report,*args)
    target.pop("moving_lateral_pass")
    with pytest.raises(ValueError,match="physical passage"):
        study.validate_passage(report,*args)


def test_missing_gate_cannot_start_a_zero_goal_observer(tmp_path,monkeypatch):
    import sys
    out=tmp_path/"preflight"
    args=["preflight","--environment",str(tmp_path),"--out",str(out),"--confirmation-gate",P["development_gate_path"],
          "--sixth-operations",P["operations_report_path"]]
    monkeypatch.setattr(sys,"argv",args)
    def deny(*args):
        raise ValueError("candidate missing new development gates")
    monkeypatch.setattr(study,"admission",deny)
    with pytest.raises(ValueError, match="missing new"):
        preflight.main()
    assert not out.exists()


def test_native_scoring_functions_and_old_preflight_are_unchanged():
    import ast
    shared={"score","resolve_case","acquire_one","physical_evidence","check_span","file_hash","read"}
    def unit(source):
        return {n.name:ast.dump(n) for n in ast.parse(source).body if isinstance(n,ast.FunctionDef) and n.name in shared}
    assert unit(Path(runner.__file__).read_bytes())==unit(runner.committed_file(geometry.SEED,"experiments/m6/run_comparison.py"))
    for name in ("experiments/m6/worldchecked/preflight.py","experiments/m6/worldchecked/study.py",
                 "experiments/m6/worldchecked/protocol.json","experiments/m6/worldchecked/missions.json"):
        assert (ROOT/name).read_bytes()==runner.committed_file(geometry.SEED,name)


def test_real_previous_nine_have_registered_format_but_cannot_qualify_new_candidate():
    archived = runner.read(ROOT/"experiments/m6/headon-passage-689d234.json")
    args = (archived["docker_image_id"], archived["bundle_hashes"])
    archived_policy = {**P, "frozen_candidate":archived["autonomy_revision"]}
    assert len(set(study.validate_passage(archived, "original_passage", archived_policy, *args))) == 9
    with pytest.raises(ValueError, match="wrong development passage source"):
        study.validate_passage(archived, "original_passage", P, *args)


def test_registered_codec_and_reference_scope(tmp_path, monkeypatch):
    from sixth import replay_storage
    registered = study.storage_registration(study.STORAGE_REGISTRATION)
    assert registered["format"] == replay_storage.FORMAT
    assert registered["encoder_sha256"] == runner.file_hash(Path(replay_storage.__file__))
    def invalid(*args):
        raise ValueError("archive integrity failure")
    monkeypatch.setattr(replay_storage, "materialized", invalid)
    monkeypatch.setattr(runner, "score", lambda *args: {"outcome":"timeout"})
    for arm in ("b0","b1"):
        assert runner.score_attempt(tmp_path, ("mission",arm,0), P, {}) == {"outcome":"timeout"}
    with pytest.raises(ValueError, match="archive integrity"):
        runner.score_attempt(tmp_path, ("mission","operational",0), P, {})
