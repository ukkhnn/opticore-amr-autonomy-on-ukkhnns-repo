"""Compare frozen return controllers on the original development trajectories.

With rosbags installed, run python scripts/m6/replay_forklift_return.py --out NEW.json
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from replay_forklift_replan import ROOT, acquisition, frames, load_controller, sha256_file
from amr_lite.planning.path_utils import path_state, sample_ahead
from amr_learned_planner.core.scan_detour import clearance


def target(guidance, f):
    source = f.active_path if f.retained else f.path
    path = guidance.detour.select(f.now, f.robot, source, f.goal, f.points, f.coverage, not f.retained,
                                  path_revision=f.revision, scan_stamp=f.scan_stamp)
    if f.retained:
        if guidance.detour.origin is not None or path is not source:
            raise ValueError("retained route changed during replay")
        return f.measured_target
    state = path_state(path, f.robot, .65)
    return guidance.target(f.now, f.robot, path, state, f.goal, f.points, f.actor_target)


def first_changed_stop(f, old_target, new_target):
    state = path_state(f.active_path, f.robot, .65)
    position = np.array([f.robot.x, f.robot.y])
    c, s = math.cos(f.robot.theta), math.sin(f.robot.theta)
    base = np.array([[c, s], [-s, c]])
    direction = np.asarray(f.active_path[-1]) - state.projection
    remaining = np.linalg.norm(direction)
    start = base @ (np.asarray(state.projection) - position)
    ray = base @ (direction * min(1., 1.5 / remaining))
    native = path_state(f.path, f.robot, 1.1)
    # Reconstruct the two collision corridors used by RouteGuidance.target.
    axis = base @ (direction / remaining)
    normal = np.array([-axis[1], axis[0]])
    aim = np.asarray(sample_ahead(f.active_path, state.segment_index, state.projection, 1.35)) - position
    error = math.remainder(math.atan2(aim[1], aim[0]) - f.robot.theta, math.tau)
    turn = abs(error) + .5 * abs(old_target[1])
    envelope = .43 if turn > .35 else .24 * math.cos(turn) + .30 * math.sin(turn) + .075
    along = f.points @ axis
    route_hits = along[(along > 0.) & (np.abs((f.points - start) @ normal) < envelope)]
    bearing = np.clip(error, -.7, .7)
    forward = np.array([math.cos(bearing), math.sin(bearing)])
    straight = f.points @ forward
    drive_hits = straight[(straight > 0.) & (np.abs(f.points @ [-forward[1], forward[0]]) < min(.40, envelope))]
    return {"elapsed_s": round(f.elapsed, 3), "global_route_revision": f.revision, "global_route_points": len(f.path),
            "recorded_return_points": len(f.active_path), "recorded_mode": f.recorded_mode,
            "projected_corridor_half_width_m": round(envelope, 4), "projected_corridor_hits": len(route_hits),
            "projected_corridor_nearest_forward_m": round(float(min(route_hits)), 4) if len(route_hits) else None,
            "drive_corridor_hits_in_8m_scan": len(drive_hits),
            "distance_from_stored_return_m": round(math.dist(position, state.projection), 4),
            "old_projected_lead_clearance_m": round(clearance(f.points - start, ray), 4),
            "current_to_rejoin_clearance_m": round(clearance(f.points, base @ (np.asarray(f.active_path[-1]) - position)), 4),
            "current_global_route_lead_clearance_m": round(clearance(f.points, base @ (np.asarray(native.local_goal) - position)), 4),
            "recorded_target": f.measured_target, "baseline_target": old_target, "candidate_target": new_target}


def compare(name, mission, baseline, candidate):
    directory, run, row = acquisition(name, mission)
    old, new = baseline(), candidate()
    counts = Counter()
    max_difference = np.zeros(2)
    sample = None
    return_start = None
    for f in frames(directory, run, begin=0., end=120., include_retained=True):
        before, after = target(old, f), target(new, f)
        diff = np.abs(np.subtract(after, before))
        counts["active_ticks"] += 1
        counts["unchanged_retained_ticks"] += f.retained
        counts["changed_targets"] += int(np.any(diff > .0002))
        max_difference = np.maximum(max_difference, diff)
        if f.elapsed >= 106. and len(f.active_path) == 2 and f.recorded_mode in ("YIELD", "DETOUR"):
            return_start = f.elapsed if return_start is None else return_start
            if f.elapsed < return_start + 2.:
                counts["recorded_first_2s_return_ticks"] += 1
                counts["recorded_first_2s_opposing_clamp_ticks"] += int(
                    f.shield_mode == "CLAMP" and f.measured_target[1] * f.published_command[1] < 0)
            counts["recorded_return_ticks"] += 1
            counts["baseline_return_speeds_matching_bag"] += int(abs(before[0] - f.measured_target[0]) <= .0002)
        if before[0] < .01 and after[0] > .10:
            counts["baseline_stops_with_new_forward_target"] += 1
            if sample is None:
                sample = first_changed_stop(f, before, after)
    result = {**row, **counts, "max_abs_target_change_mps_radps": np.round(max_difference, 6).tolist()}
    result.setdefault("baseline_stops_with_new_forward_target", 0)
    if sample is not None:
        result["first_changed_stop"] = sample
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    old, baseline = load_controller("6534a28", with_guidance=True)
    new, candidate = load_controller("db44cc6", with_guidance=True)
    qualified = "live-QJ0vWdeP"
    reference = ROOT / "experiments/m6/hybrid-qualified-development-command-audit.json"
    report = json.loads(reference.read_text())
    results = []
    for trial in report["trials"]:
        row = compare(qualified, trial["mission"], old, new)
        if row["sha256"]["bag"] != trial["sha256"]["bag"] or row["active_ticks"] != trial["matched_episode_actor_ticks"]:
            raise ValueError("qualified trial provenance or active tick count mismatch")
        results.append(row)
    results.extend(compare(name, "selection-static", old, new) for name in ("live-EnMHU9lI", "live-5ujtHkks"))
    result = {"scope": "Pre-shield target comparison on fixed original development observations, 0-120 s from dispatch. "
                       "Both revisions receive the same A* route, scan, EKF pose and recorded actor target. On retained "
                       "corridors verify both bypass controllers return the unmodified input and use its measured target. "
                       "Changed means over 0.0002 m/s or rad/s. Counts after a changed decision describe the recorded "
                       "trajectory. Physical outcomes below belong to the acquisition revisions.",
              "baseline": baseline, "candidate": candidate,
              "qualified_command_audit_sha256": sha256_file(reference),
              "replay_sha256": {p.name: sha256_file(p) for p in
                                (Path(__file__), Path(__file__).with_name("replay_forklift_replan.py"))},
              "trials": results}
    with args.out.open("x") as output:
        output.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
