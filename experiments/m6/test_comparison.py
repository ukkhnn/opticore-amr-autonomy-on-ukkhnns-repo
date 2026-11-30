"""Exercise the final protocol on synthetic outcomes; no independent missions are resolved."""
from types import SimpleNamespace

import pytest

import run_comparison as runner
from comparison_scores import summarize


def proposed(monkeypatch):
    policy = runner.read(runner.PROTOCOL)
    synthetic = [{"family": f, "id": "fixture-" + f, "split": "test"} for f in policy["families"]]
    monkeypatch.setattr(runner, "load_cases", lambda: {"missions": synthetic})
    return policy, runner.jobs("primary", policy)


def test_frozen_schedule_covers_both_arms_and_keeps_b0_separate(monkeypatch):
    policy, primary = proposed(monkeypatch)
    assert len(primary) == len(set(primary)) == 160
    assert [arm for _, arm, _ in primary[:2]] == ["b1", "operational"]
    assert [arm for _, arm, _ in primary[8:10]] == ["operational", "b1"]
    ref = runner.jobs("reference", policy)
    assert len(ref) == 80 and {arm for _, arm, _ in ref} == {"b0"}
    assert {m for m, _, _ in runner.jobs("smoke", policy)} == {"train-crossing"}


def test_paired_scoring_and_unknown_bounds(monkeypatch):
    policy, schedule = proposed(monkeypatch)
    rows = [{"mission": m, "arm": a, "repeat": r, "elapsed_s": 6., "shared_configuration": "same",
             "run_id": f"id-{m}-{a}-{r}", "bag_sha256": {"db": f"sha-{m}-{a}-{r}"},
             "outcome": "success" if a == "operational" else "timeout" if m.endswith("static") else "collision"}
            for m, a, r in schedule]
    result = summarize(rows, schedule, "primary", policy)
    assert result["decision"] == "meets_preregistered_thresholds_on_this_warehouse"
    assert result["metrics"]["dynamic_completion"]["bootstrap_95"] == [1., 1.]
    for row in rows:
        if row["mission"].endswith("static"):
            row["outcome"] = "success"
    invariant = summarize(rows, schedule, "primary", policy)
    assert invariant["metrics"]["static_completion"]["interval_95"][0] < 0
    assert invariant["metrics"]["static_completion"]["interval_95"][1] > 0
    assert invariant["decision"] == "insufficient"
    rows[2]["outcome"] = "unknown"
    result = summarize(rows, schedule, "primary", policy)
    assert result["decision"] == "insufficient"
    assert result["metrics"]["dynamic_completion"]["worst_best"] == pytest.approx([59/60, 1.])
    rows[0]["shared_configuration"] = "different map"
    result = summarize(rows, schedule, "primary", policy)
    assert result["integrity_errors"] and result["decision"] == "insufficient"
    rows[3]["bag_sha256"] = rows[1]["bag_sha256"]
    result = summarize(rows, schedule, "primary", policy)
    assert any("reused run or bag" in item for item in result["integrity_errors"])


def test_sensor_span_requires_boundaries_and_bounded_gap():
    runner.check_span([9.95, 10.5, 11., 11.8], 10., 12., 1.)
    for stamps in ([], [10., 10.5], [10., 11.4, 12.]):
        with pytest.raises(ValueError, match="coverage|gap"):
            runner.check_span(stamps, 10., 12., 1.)


def test_study_rejects_failed_operational_evidence_before_opening_selection_or_schedules(tmp_path, monkeypatch):
    env = tmp_path / "trials"
    env.mkdir()
    policy = runner.read(runner.PROTOCOL)
    monkeypatch.setattr(runner.subprocess, "check_output", lambda *a, **k: "fixture\n")
    (tmp_path / "docker-image-id").write_text("image")
    (env / "autonomy.sha").write_text("fixture")
    (env / "upstream.sha").write_text(policy["upstream_revision"])
    (env / "contact-calibration.log").write_text("100% tests passed, 0 tests failed out of 2")
    monkeypatch.setattr(runner, "committed_file", lambda *a: b'{"scope":"M6 selected-checkpoint M5 operational verification","verdict":"failed"}')
    monkeypatch.setattr(runner, "load_selected_report", lambda *a: pytest.fail("opened selection"))
    with pytest.raises(ValueError, match="has not passed"):
        runner.setup(SimpleNamespace(environment=env, mode="primary", operations_report="ops.json"), policy)


def test_train_smoke_uses_shared_localization_and_only_candidate_gets_bundle(monkeypatch, tmp_path):
    policy = runner.read(runner.PROTOCOL)
    recorded = []
    monkeypatch.setattr(runner, "resolve", lambda m: {"id": m, "timeout_sec": 120})
    monkeypatch.setattr(runner, "run_trial", lambda *a, **kw: recorded.append((a, kw)))
    for job in runner.jobs("smoke", policy):
        runner.acquire_one(tmp_path / job[1], job, tmp_path / "bundle", policy, {}, 81)
    assert [args[1] for args, _ in recorded] == ["b1", "b1", "b0"]
    for _, kw in recorded:
        assert "survey_registration:=true" in kw["extra_launch"] and "survey_localization" in kw["extra_nodes"]
        assert ("m3_policy" in kw["extra_nodes"]) == (kw["evidence"]["arm"] == "operational")


def test_preflight_verifies_winner_without_creating_schedule_or_dispatching(monkeypatch, tmp_path):
    env = tmp_path / "trials"
    env.mkdir()
    (env / "contact-calibration.log").write_text("calibration fixture")
    out = tmp_path / "study" / "preflight"
    args = ["comparison", "preflight", "--environment", str(env), "--out", str(out),
            "--operations-report", "winner.json"]
    calls = []
    evidence = {"autonomy_revision": "source", "docker_image_id": "image", "hashes": {"weights.npz": "weights"},
                "operations_report": {"path": "winner.json", "sha256": "ops"}}
    def setup(options, policy):
        calls.append((options.mode, options.operations_report))
        return evidence, tmp_path / "bundle"
    monkeypatch.setattr(runner, "setup", setup)
    for name in ("jobs", "execute", "acquire_one", "score", "summarize"):
        monkeypatch.setattr(runner, name, lambda *a: pytest.fail("entered study scheduling, dispatch or scoring"))
    monkeypatch.setattr(runner.sys, "argv", args)
    runner.main()
    assert calls == [("preflight", "winner.json")]
    report = runner.read(out / "readiness.json")
    assert report["verified"] and report["independent_trials_dispatched"] == 0
    assert all(report[k] == v for k, v in evidence.items())
    assert list(out.iterdir()) == [out / "readiness.json"] and not (out.parent / "primary").exists()
    monkeypatch.setattr(runner.sys, "argv", args + ["--trial", "0"])
    with pytest.raises(SystemExit):
        runner.main()
    assert len(calls) == 1
