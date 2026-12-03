"""Reconstruct the candidate's published crossing inputs and compare local commands at recorded poses."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from amr_lite.planning.path_utils import path_state
from replay_forklift_replan import ROOT, frames, load_controller, sha256_file
from replay_moving_pass import in_map, in_odom

PRIMARY = ROOT / ".cowork/m6/confirmation/primary"
PUBLISHED = ROOT / "experiments/m6/confirmation-results/primary/results.json"


def advance(guide, frame, previous):
    route = guide.select_corridor(frame.now, frame.robot, frame.path, previous, frame.points, frame.coverage[:2])
    route = guide.detour.select(frame.now, frame.robot, route, frame.goal, frame.points, frame.coverage,
                                not guide.retained, path_revision=frame.revision, scan_stamp=frame.scan_stamp)
    if not frame.actor_target:
        return None
    return guide.target(frame.now, frame.robot, route, path_state(route, frame.robot, .65), frame.goal,
                        frame.points, frame.actor_target, coverage=frame.coverage)


def compare(row, baseline, candidate):
    directory = PRIMARY / row["directory"]
    run = json.loads((directory / "run.json").read_text())
    if (run["run_id"] != row["run_id"] or sha256_file(directory / "run.json") != row["run_sha256"]
            or any(sha256_file(directory / "bag" / file) != digest for file, digest in row["bag_sha256"].items())):
        raise ValueError(f"raw inputs differ from the published trial {row['repeat']}")
    guides = [baseline(), candidate()]
    previous_map = None
    ticks = []
    for frame in frames(directory, run, begin=0., end=120., include_retained=True, raw_beams=True, include_warmup=True):
        if previous_map is None and guides[0].straight_corridor(frame.path, frame.goal):
            previous_map = in_map(frame.path, frame)
        previous = in_odom(previous_map, frame) if previous_map is not None else None
        old, new = (advance(g, frame, previous) for g in guides)
        if old is not None:
            ticks.append((frame.elapsed, frame.measured_target, old, new, guides[1].mode))
    final = [tick for tick in ticks if tick[0] >= ticks[-1][0] - 5.]
    return {"repeat": row["repeat"], "run_id": row["run_id"], "recorded_termination": row["detail"],
            "input_trace_sha256": sha256_file(directory / "replay.jsonl"), "compared_ticks": len(ticks),
            "baseline_matches_recorded_target": int(sum(np.max(np.abs(np.subtract(raw, old))) <= .0002
                                                       for _, raw, old, _, _ in ticks)),
            "changed_targets": int(sum(np.max(np.abs(np.subtract(old, new))) > .0002 for _, _, old, new, _ in ticks)),
            "final_five_seconds_ticks": len(final),
            "recorded_stationary_targets": sum(abs(raw[0]) < .03 for _, raw, _, _, _ in final),
            "baseline_stationary_targets": int(sum(abs(old[0]) < .03 for _, _, old, _, _ in final)),
            "candidate_stationary_targets": int(sum(abs(new[0]) < .03 for _, _, _, new, _ in final)),
            "candidate_stationary_turn_targets": int(sum(abs(new[0]) < .03 and abs(new[1]) >= .12
                                                        for _, _, _, new, _ in final)),
            "candidate_final_modes": dict(Counter(mode for _, _, _, _, mode in final))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    baseline, first = load_controller("b4a6d24", with_guidance=True)
    candidate, second = load_controller("ecf017c", with_guidance=True)
    rows = [r for r in json.loads(PUBLISHED.read_text())["rows"] if r["arm"] == "operational" and r["mission"] == "confirm-crossing"]
    if sorted(r["repeat"] for r in rows) != list(range(48)):
        raise ValueError("expected all 48 published crossing episodes")
    report = {"scope": "Fixed-pose replay of the published crossing trials with their recorded model proposals. "
                       "Motion, shield responses and physical outcomes are not resimulated.",
              "published_results_sha256": sha256_file(PUBLISHED), "baseline": first, "candidate": second,
              "rows": [compare(row, baseline, candidate) for row in rows]}
    args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
