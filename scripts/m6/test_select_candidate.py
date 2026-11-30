"""Exercise selection accounting on synthetic scores without running reserved missions."""
import json

import pytest

from select_candidate import PROTOCOL, freeze_pool, rank, read


def scores(protocol):
    return [{"training_seed": seed, "mission": m, "sensor_seed": s, "profile": p,
             "outcome": "success", "elapsed_s": float(seed)}
            for seed in protocol["training_seeds"] for m in protocol["missions"]
            for s in protocol["sensor_seeds"] for p in protocol["profiles"]]


def test_rank_pairs_same_missions_and_refuses_incomplete_or_invalid_evidence():
    protocol = read(PROTOCOL)
    rows = scores(protocol)
    ordered, chosen = rank(rows, protocol)
    assert chosen == 7 and ordered[0]["common_successes"] == 16
    row = next(row for row in rows if row["training_seed"] == 7 and row["mission"] == "selection-crossing")
    row["outcome"] = "collision"
    ordered, chosen = rank(rows, protocol)
    assert chosen == 19 and ordered[-1]["seed"] == 7 and ordered[0]["common_successes"] == 15
    row["outcome"] = "invalid"
    assert rank(rows, protocol) == ([], None)
    with pytest.raises(ValueError, match="incomplete"):
        rank(rows[1:], protocol)
    with pytest.raises(ValueError, match="duplicate"):
        rank(rows + [rows[0]], protocol)


def test_freeze_stops_before_any_model_or_mission_if_m5_incomplete(tmp_path):
    report = tmp_path / "report.json"
    report.write_text(json.dumps({"by_source": {"dev": {"conditions": []}}}))
    with pytest.raises(ValueError, match="M5 operational matrix"):
        freeze_pool(tmp_path / "unopened-runs", report, "dev", read(PROTOCOL))
