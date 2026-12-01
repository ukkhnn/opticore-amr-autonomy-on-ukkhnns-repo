import json

import pytest

from summarize_confirmation_operations import namespace_modes


def write_health(path, records):
    path.write_text("".join(json.dumps(r) + "\n" for r in records))


def test_measured_hybrid_mode_observed_in_both_fleet_namespaces(tmp_path):
    path = tmp_path/"witness.jsonl"
    health = {"status": "NORMAL", "goal_id": "map:4", "navigation_mode": "TRACK"}
    records = [{"kind": "health", "robot": r, "value": health.copy()} for r in ("amr1", "amr2")]
    records.append({"kind": "phase_passed", "robot": "fleet", "value": "moving"})
    write_health(path, records)
    counts, phases = namespace_modes(path, ("amr1", "amr2"), True)
    assert counts["amr1"] == counts["amr2"] == {"TRACK": 1}
    assert phases == ["moving"]
    del records[1]["value"]["navigation_mode"]
    write_health(path, records)
    with pytest.raises(ValueError, match="namespace"):
        namespace_modes(path, ("amr1", "amr2"), True)


def test_idle_unqualified_health_cannot_substitute_for_active_goal(tmp_path):
    path = tmp_path/"control.jsonl"
    write_health(path, [{"kind": "health", "payload": {"status": "NORMAL", "goal_id": None, "navigation_mode": "TRACK"}}])
    with pytest.raises(ValueError, match="namespace"):
        namespace_modes(path, ("amr1",), False)
