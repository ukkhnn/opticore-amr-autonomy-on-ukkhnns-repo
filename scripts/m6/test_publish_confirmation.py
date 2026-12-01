"""Exercise missing, pre-dispatch and interrupted fresh-study evidence without any simulator."""
import pytest

import publish_confirmation as publication


def fixture(tmp_path, mode, attempted):
    runner = publication.runner
    policy = runner.read(publication.design.PROTOCOL)
    jobs = runner.jobs(mode, policy)
    evidence = {"fixture": True}
    plan = {"mode": mode, "evidence": evidence, "schedule": [list(j) for j in jobs]}
    rows = [{"mission": m, "arm": a, "repeat": r, "outcome": "missing"} for m, a, r in jobs]
    folder = tmp_path/mode
    folder.mkdir()
    if attempted:
        case = runner.resolve_case(jobs[0][0], policy)
        initial = {"id": case["id"], "planner": "b1", "goal": case["goal"], "seed": 0,
                   "comparison": {**evidence, "arm": "b1"}, "actor_transport": "persistent-set-pose-v1",
                   "status": "invalid"}
        for n, extra in enumerate(({"error": "unavailable parameter"}, {"error": "stopped", "goal_stamp": 3.})):
            path = folder/f"000-{case['id']}-b1-00-attempt-{n}"
            path.mkdir()
            path.with_suffix(".started").touch()
            runner.save(path/"run.json", {**initial, **extra, "run_id": f"raw-{n}"})
        rows[0].update(outcome="unknown", detail="stopped", attempt=1, directory=path.name)
    runner.save(folder/"plan.json", {"plan": plan})
    runner.save(folder/"results.json", {"plan": plan, "rows": rows})
    runner.save(folder/"assessment.json", runner.summarize(rows, jobs, mode, policy))
    return folder, policy, evidence


def test_missing_budget_and_interrupted_retry_can_be_published(tmp_path, monkeypatch):
    root = publication.runner
    def received(path, run, target):
        ids = ["map:3.000000000"] if "goal_stamp" in run else []
        return {"bag_goal_ids": ids, "recorder_goal_ids": ids, "warnings": []}
    monkeypatch.setattr(publication, "receipts", received)
    p, policy, evidence = fixture(tmp_path, "primary", True)
    primary = publication.verify_phase(p, "primary", policy, evidence, set(), set())
    assert primary["native_decision"] == "insufficient" and primary["pairs_both_measured"] == 0
    assert primary["schedule_slots"] == 384 and primary["pairs_with_both_goals_confirmed"] == 0
    assert primary["counts"]["pre_dispatch_retries"] == primary["counts"]["slots_with_goal"] == 1
    assert len(primary["exceptions"]) == 2 and all("run.json" in r["raw_sha256"] for r in primary["exceptions"])
    r, policy, evidence = fixture(tmp_path, "reference", False)
    reference = publication.verify_phase(r, "reference", policy, evidence, set(), set())
    assert reference["schedule_slots"] == 80 and reference["native_assessment_reproduced"]
    for obj in (primary, reference):
        obj["session"] = {"started_unix": 1.}
    md = publication.markdown({"primary": primary, "reference": reference}, ("primary", "reference"))
    assert "0/192" in md and "산출 불가" in md and "채택을 보류" in md
    mission = next(iter(primary["raw_counts_by_mission"]))
    assert f"| `{mission}` | B1 | 0 | 0 | 0 | 0 | 1 | 0 | 47 |" in md
    assert f"| `{mission}` | B0 | 0 | 0 | 0 | 0 | 0 | 0 | 20 |" in md
    file = next(p.glob("*-attempt-0/run.json"))
    old = root.read(file)
    root.save(file, {**old, "goal_stamp": 3.})
    with pytest.raises(ValueError, match="retry after possible dispatch"):
        publication.verify_phase(p, "primary", policy, evidence, set(), set())


def test_mismatched_native_schedule_rejected(tmp_path):
    folder, policy, evidence = fixture(tmp_path, "reference", False)
    path = folder/"results.json"
    data = publication.runner.read(path)
    data["rows"].reverse()
    publication.runner.save(path, data)
    with pytest.raises(ValueError, match="slot sequence"):
        publication.verify_phase(folder, "reference", policy, evidence, set(), set())
