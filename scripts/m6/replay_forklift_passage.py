"""Replay beam-verified aisle selection on archived development poses.

Run python scripts/m6/replay_forklift_passage.py --out NEW.json with rosbags 0.10.11.
"""
import argparse
from collections import Counter
import csv
from dataclasses import replace
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from replay_forklift_replan import ROOT, acquisition, frames, frozen_modules, load_controller, sha256_file
from replay_forklift_return import target
from replay_localization import compose


def check_fixture(modules, revision):
    """Execute the original two-sided, occlusion and partial-FOV assertions with the same frozen core."""
    path = "integrations/ros2/amr_learned_planner/test/test_route_guidance.py"
    test = "test_measured_passage_tracks_the_same_physical_opening_from_shifted_astar_axes"
    data = subprocess.check_output(["git", "show", f"{revision}:{path}"], cwd=ROOT)
    with TemporaryDirectory() as tmp:
        local = Path(tmp) / "frozen_forklift_fixture.py"
        local.write_bytes(data)
        spec = importlib.util.spec_from_file_location("frozen_forklift_fixture", local)
        fixture = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(fixture)
            getattr(fixture, test)()
    return {"path": path, "function": test, "sha256": hashlib.sha256(data).hexdigest(), "passed": True}


def observed_gap(f, g, lane_fn):
    """Retrieve the two bounding LiDAR surfaces used by the frozen connected-opening check."""
    xy = np.array([f.robot.x, f.robot.y])
    c, s = math.cos(f.robot.theta), math.sin(f.robot.theta)
    base = np.array([[c, s], [-s, c]])
    sign = math.copysign(1., g.offset)
    side, direction = base @ (sign * g.normal), base @ g.axis
    front = max(g.front - (xy - g.origin) @ g.axis, .85)
    previous = sign * (g.offset - (xy - g.origin) @ g.normal)
    centre = lane_fn(f.points, direction, side, front, previous)
    if centre is None:
        return None
    lateral = f.points[np.abs(f.points @ direction - front) <= 1.25] @ side
    low = float(lateral[lateral < centre].max())
    high = float(lateral[lateral > centre].min())
    return {"elapsed_s": round(f.elapsed, 3), "projected_edges_from_robot_m": [round(low, 4), round(high, 4)],
            "edge_hits_within_0p25_m": [int(np.count_nonzero((low - .25 <= lateral) & (lateral <= low))),
                                        int(np.count_nonzero((high <= lateral) & (lateral <= high + .25)))],
            "opening_width_m": round(high - low, 4), "chosen_lateral_from_robot_m": round(float(centre), 4),
            "ray_count": len(f.coverage[0]), "mount_origin_in_current_base_m": np.round(f.coverage[2], 4).tolist()}


def evaluate(name, mission, old_cls, new_cls, lane_fn):
    directory, run, source = acquisition(name, mission)
    with (directory / "episodes.csv").open() as stream:
        episode, = csv.DictReader(stream)
    begin, end = float(episode["started"]), float(episode["ended"])
    if episode["run_id"] != run["run_id"]:
        raise ValueError("episode identity differs from the recorded mission")
    old, new = old_cls(), new_cls()
    counts = Counter()
    entry = first_gap = near_stop = close_pose = None
    for f in frames(directory, run, begin=0., end=120., include_retained=True, raw_beams=True):
        before = target(old, replace(f, coverage=f.coverage[:2]))
        after = target(new, f)
        in_episode = begin <= f.now <= end
        counts["active_ticks"] += 1
        counts["episode_ticks"] += in_episode
        counts["changed_targets"] += int(np.any(np.abs(np.subtract(before, after)) > .0002))
        counts["baseline_stops"] += before[0] == 0.
        counts["candidate_stops"] += after[0] == 0.
        counts["any_stop_released"] += before[0] == 0. and after[0] > 0.
        counts["any_stop_added"] += after[0] == 0. and before[0] > 0.
        counts["baseline_detour_blocked"] += old.mode == "DETOUR_BLOCKED"
        counts["candidate_detour_blocked"] += new.mode == "DETOUR_BLOCKED"
        counts["stops_to_forward"] += before[0] == 0. and after[0] > .20
        counts["episode_stops_to_forward"] += in_episode and before[0] == 0. and after[0] > .20
        counts["forward_to_stops"] += before[0] > .20 and after[0] == 0.
        if f.elapsed >= 106.:
            counts["late_baseline_blocked"] += old.mode == "DETOUR_BLOCKED"
            counts["late_candidate_blocked"] += new.mode == "DETOUR_BLOCKED"
        if mission == "selection-static" and old.detour.origin is not None and entry is None:
            position = np.array([f.robot.x, f.robot.y])
            station = (position - old.detour.origin) @ old.detour.axis
            xy = old.detour.origin + station * old.detour.axis - old.detour.start_cross * old.detour.normal
            entry = {"elapsed_s": round(f.elapsed, 3), "baseline_astar_axis_map_xy_m":
                     np.round(compose(f.map_to_odom, (*xy, 0.))[:2], 4).tolist()}
        if (mission == "selection-static" and new.detour.flank_gate is not None and
                new.detour.last_adjustment == f.now and first_gap is None):
            first_gap = observed_gap(f, new.detour, lane_fn)
        if name == "live-sYo8sEw4" and near_stop is None and old.mode == "DETOUR_BLOCKED" and after[0] > .20:
            near_stop = observed_gap(f, new.detour, lane_fn)
        if name == "live-El5ZnV5l" and f.elapsed >= 106. and new.mode == "DETOUR_BLOCKED":
            radial = float(np.min(np.linalg.norm(f.points, axis=1), initial=8.))
            if close_pose is None or radial < close_pose["robot_center_to_nearest_return_m"]:
                close_pose = {"elapsed_s": round(f.elapsed, 3), "robot_center_to_nearest_return_m": radial,
                              "baseline_mode": old.mode, "candidate_mode": new.mode,
                              "baseline_target": before, "candidate_target": after}
    result = {**source, "episodes_sha256": sha256_file(directory / "episodes.csv"), "counts": dict(counts)}
    if entry:
        result["original_axis_at_entry"] = entry
    if first_gap:
        result["first_scan_verified_gate"] = first_gap
    if near_stop:
        result["opening_when_previous_controller_stopped"] = near_stop
    if close_pose:
        result["closest_late_blocked_pose"] = close_pose
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    old_cls, baseline = load_controller("db44cc6", with_guidance=True)
    modules, candidate = frozen_modules("b123bd1", with_guidance=True)
    new_cls = modules["amr_learned_planner.core.route_guidance"].RouteGuidance
    lane_fn = modules["amr_learned_planner.core.scan_detour"].measured_lane
    fixture = check_fixture(modules, candidate["revision"])
    reference = ROOT / "experiments/m6/hybrid-qualified-development-command-audit.json"
    reference_trials = json.loads(reference.read_text())["trials"]
    results = []
    for trial in reference_trials:
        row = evaluate("live-QJ0vWdeP", trial["mission"], old_cls, new_cls, lane_fn)
        if row["sha256"]["bag"] != trial["sha256"]["bag"] or row["counts"]["active_ticks"] != trial["matched_episode_actor_ticks"]:
            raise ValueError("qualified acquisition differs from the command audit")
        results.append(row)
    for name in ("live-5ujtHkks", "live-EnMHU9lI", "live-sYo8sEw4", "live-El5ZnV5l"):
        results.append(evaluate(name, "selection-static", old_cls, new_cls, lane_fn))
    acquisition_source = "integrations/ros2/amr_learned_planner/amr_learned_planner/m3_policy_node.py"
    data = subprocess.check_output(["git", "show", f"{candidate['revision']}:{acquisition_source}"], cwd=ROOT)
    candidate["source_sha256"][acquisition_source] = hashlib.sha256(data).hexdigest()
    by_session = {row["directory"].split("/")[2]: row for row in results if row["directory"].endswith("selection-static")}
    qj = by_session["live-QJ0vWdeP"]["original_axis_at_entry"]["baseline_astar_axis_map_xy_m"]
    sy = by_session["live-sYo8sEw4"]["original_axis_at_entry"]["baseline_astar_axis_map_xy_m"]
    result = {"scope": "Pre-shield targets on fixed original train/selection poses and scans from dispatch through "
                       "120 s. A zero speed is a stop. Stops-to-forward requires a new target above 0.20 m/s. "
                       "Episode counts use the recorder start and end. Late means at least 106 s after dispatch. "
                       "Reported physical outcomes belong to the original acquisition revisions.",
              "method": "Both revisions receive the recorded A* geometry, actor input and odometry. The baseline uses "
                        "angles and ray validity. The candidate also receives individual ranges capped at the lesser of "
                        "scan range_max and 8 m, and the translated LiDAR origin from the nearest EKF acquisition pose "
                        "to the current base. Compare both target components with absolute tolerance 0.0002.",
              "baseline": baseline, "candidate": candidate, "gate_fixture": fixture,
              "nominal_flank_limit_m": 3.,
              "syo_minus_qj_entry_astar_y_m": round(sy[1] - qj[1], 4),
              "qualified_command_audit_sha256": sha256_file(reference),
              "replay_sha256": {p.name: sha256_file(p) for p in (Path(__file__), Path(__file__).with_name("replay_forklift_replan.py"),
                                                                  Path(__file__).with_name("replay_forklift_return.py"))},
              "trials": results}
    with args.out.open("x") as output:
        output.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
