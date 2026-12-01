"""Check fresh-study isolation and admission without dispatching Gazebo missions."""
import copy
import hashlib
import json
from pathlib import Path

import pytest
import run_comparison as runner
import confirmation_study as confirmation
from confirmation.generate_missions import generate


def test_confirmation_geometry_and_schedule_are_frozen():
    policy = runner.read(confirmation.PROTOCOL)
    manifest = runner.ROOT / policy["mission_manifest_path"]
    assert runner.digest(manifest) == policy["mission_manifest_sha256"]
    assert generate() == runner.read(manifest)
    original = runner.load_cases()
    before = set(tuple(x) for x in original["stations"].values())
    fresh = runner.load_cases(manifest)
    assert before.isdisjoint(tuple(x) for x in fresh["stations"].values())
    assert set(m["id"] for m in fresh["missions"]).isdisjoint(m["id"] for m in original["missions"])
    primary = runner.jobs("primary", policy)
    ref = runner.jobs("reference", policy)
    assert len(primary) == len(set(primary)) == 384
    assert len(ref) == len(set(ref)) == 80
    assert all(a == "b0" and r < 20 for _, a, r in ref)
    assert [a for _, a, _ in primary[:2]] == ["b1", "operational"]
    assert [a for _, a, _ in primary[8:10]] == ["operational", "b1"]
    assert all(runner.resolve_case(m, policy)["split"] == "test" for m, _, _ in primary[:8])


def test_fresh_all_arms_share_actor_transport_only_candidate_enables_navigation(tmp_path, monkeypatch):
    policy = runner.read(confirmation.PROTOCOL)
    calls = []
    monkeypatch.setattr(runner, "run_trial", lambda *args, **kw: calls.append((args, kw)))
    for arm in ("b1", "operational", "b0"):
        runner.acquire_one(tmp_path, ("confirm-head_on", arm, 0), "/model", policy, {}, 81)
    assert all(kw["persistent_actor"] is True for _, kw in calls)
    assert [a[0]["id"] for a, _ in calls] == ["confirm-head_on"]*3
    assert ["followup_navigation:=true" in kw["extra_launch"] for _, kw in calls] == [False, True, False]


def gate_fixture():
    policy = runner.read(confirmation.PROTOCOL)
    hashes = {"bundle.json": "a"*64, "weights.npz": "b"*64, "golden.npz": "c"*64}
    gate = {"scope": "M6 development checkpoint verification", "verdict": "passed",
            "candidate_launch": list(policy["candidate_launch"]), "source_overrides": {},
            "seed": 7, "bundle_hashes": hashes.copy(), "upstream": policy["upstream_revision"],
            "protocol_sha256": policy["original_protocol_sha256"], "docker_image_id": "image",
            "autonomy_revision": "a"*40, "contact_calibration_sha256": "c"*64, "trials": []}
    for i, mission in enumerate(policy["gate_missions"]):
        sha = hashlib.sha256(mission.encode()).hexdigest()
        gate["trials"].append({"mission": mission, "arm": "operational", "outcome": "success",
                               "elapsed_s": 40., "physical_goal_error_m": .04, "run_id": str(i),
                               "run_sha256": sha, "events_sha256": sha, "actor_sha256": sha,
                               "bag_sha256": {"metadata.yaml": sha, "bag_0.db3": sha}})
    return gate, policy, hashes


def test_gate_rejects_wrong_source_model_coverage_or_duplicated_observations():
    gate, policy, hashes = gate_fixture()
    confirmation.validate_gate(gate, policy, hashes, "image")
    for amend in (
        lambda x: x.update(source_overrides={"changed.py": "a"*64}),
        lambda x: x.update(candidate_launch=["command:=operational"]),
        lambda x: x["bundle_hashes"].update({"weights.npz": "d"*64}),
        lambda x: x["trials"].pop(),
        lambda x: x["trials"][2].update(outcome="collision"),
        lambda x: x["trials"][4].update(physical_goal_error_m=.3),
        lambda x: x["trials"][6].update(bag_sha256=x["trials"][0]["bag_sha256"]),
    ):
        changed = copy.deepcopy(gate)
        amend(changed)
        with pytest.raises(ValueError):
            confirmation.validate_gate(changed, policy, hashes, "image")


def test_rate_margin_sample_size_calculation_uses_frozen_scorer():
    from comparison_scores import paired_metric
    policy = runner.read(confirmation.PROTOCOL)
    for repeats, b1_only, expected_pp in [(20, 20, 6.32), (48, 48, -10.85), (48, 41, -5.38)]:
        no_contact = [("success", "success")] * repeats
        head_on = [("collision", "success")] * b1_only + no_contact[b1_only:]
        contrast = paired_metric([no_contact, no_contact, head_on, no_contact], "collision", policy)
        assert contrast["interval_95"][1] * 100 == pytest.approx(expected_pp, abs=.005)
