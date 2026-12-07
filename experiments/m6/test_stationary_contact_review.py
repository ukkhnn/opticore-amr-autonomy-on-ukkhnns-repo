"""Exercise the full development entrypoint and raw-verifier contract without starting ROS or Gazebo."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest
import run_development as driver
import stationary_contact_review as review

sys.path.insert(0, str(driver.compare.ROOT / "scripts/m6"))
from verify_stationary_contact_review import verify


def test_six_native_dispatch_arguments_and_unknown_measurements(tmp_path, monkeypatch):
    compare = driver.compare
    gate = compare.read(compare.ROOT / "experiments/m6/multiroute-development.json")
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=compare.ROOT, text=True).strip()
    inputs = tmp_path / "input"
    inputs.mkdir()
    (inputs / "revision").write_text(revision)
    (inputs / "source-overrides.json").write_text("{}")
    env = tmp_path / "output/trials"
    env.mkdir(parents=True)
    for filename, contents in (("autonomy.sha", revision), ("upstream.sha", gate["upstream"]),
                               ("contact-calibration.log", "100% tests passed, 0 tests failed out of 2"),
                               ("exit-status", "complete 0")):
        (env/filename).write_text(contents)
    (env.parent/"docker-image-id").write_text(gate["docker_image_id"])
    out = tmp_path / "output/study/development"
    monkeypatch.setattr(sys, "argv", ["run_development", "--out",str(out),"--environment",str(env)])
    monkeypatch.setenv("M6_DEV_MODE", review.MODE)
    monkeypatch.delenv("M6_DEV_MISSIONS", raising=False)
    native_read = compare.read
    monkeypatch.setattr(compare, "read", lambda p: {} if p == Path("/input/source-overrides.json") else native_read(p))

    observed = []
    def intercept(case, planner, seed, domain, folder, *, extra_launch, extra_nodes, evidence, persistent_actor):
        assert case["manifest_sha256"] == compare.digest(compare.ROOT / review.MANIFESTS[case["id"]])
        assert case["family"] == "head_on" and case["timeout_sec"] == 120 and planner == "b1"
        assert domain == 81 and persistent_actor is True and extra_nodes == ["survey_localization", "m3_policy"]
        assert extra_launch == ["survey_registration:=true", "tuning:=resolved",
                                 f"m3_bundle:={compare.ROOT}/experiments/m6/models/return-bc-passing-v2/7/bundle",
                                 f"m3_trace:={folder}/replay.jsonl", "command:=operational", "followup_navigation:=true"]
        assert evidence["seed"] == 7 and evidence["hashes"] == gate["bundle_hashes"]
        observed.append((case["id"], seed))
        raise RuntimeError("synthetic transport unavailable")
    monkeypatch.setattr(compare, "run_trial", intercept)
    driver.main()
    assert observed == [(mission, repeat) for repeat in range(3) for mission in review.MANIFESTS]
    report = native_read(out/"report.json")
    assert report["verdict"] == "development_only" and all(r["outcome"] == "unknown" for r in report["trials"])
    if importlib.util.find_spec("rosbags"):
        metrics = tmp_path/"passage.json"
        verify(tmp_path,metrics)
        result = native_read(metrics)
        assert result["scope"] == review.SCOPE and result["verdict"] == "development_only"
        for mission in review.MANIFESTS:
            assert result["by_route"][mission]["operational"]["unmeasured"] == 3
        report["trials"].pop()
        (out/"report.json").write_text(json.dumps(report))
        with pytest.raises(ValueError, match="schedule"):
            verify(tmp_path,tmp_path/"partial.json")


def test_other_route_cannot_enter_regression(tmp_path,monkeypatch):
    monkeypatch.setattr(sys,"argv",["run_development","--out",str(tmp_path/"out"),"--environment",str(tmp_path)])
    monkeypatch.setenv("M6_DEV_MODE",review.MODE)
    monkeypatch.setenv("M6_DEV_MISSIONS","worldchecked-head_on-1 dev-passage-east")
    with pytest.raises(ValueError,match="fixed two-route"):
        driver.main()
    assert not (tmp_path/"out").exists()
