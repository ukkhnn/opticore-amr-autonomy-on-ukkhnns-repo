"""Audit a live A* handoff on four archived selection-static trajectories.

With the repository's Python packages and rosbags 0.10.11 installed, run
python scripts/m6/replay_forklift_handoff.py --out NEW.json
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import subprocess

import numpy as np

from forklift_distance_budget import SEGMENT_COLUMNS, measure
from amr_lite.planning.path_utils import path_state
from replay_forklift_replan import ROOT, acquisition, frames, load_controller, sha256_file
from replay_forklift_return import target
from replay_localization import compose


def cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def beam_margin(frame, ends):
    """Independently intersect each scan ray with all four edges of each swept rectangle."""
    angles, valid, origin, depths = frame.coverage
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    margin = math.inf
    start = np.zeros(2)
    for end in ends:
        leg = end - start
        side = np.array([-leg[1], leg[0]]) * (.41 / np.linalg.norm(leg))
        corners = np.array([start - side, start + side, end + side, end - side])
        far = np.zeros(len(rays))
        for a, b in zip(corners, np.roll(corners, -1, axis=0)):
            edge = b - a
            denom = cross(rays, edge)
            ok = np.abs(denom) > 1.e-9
            den = np.where(ok, denom, 1.)
            distance, fraction = cross(a - origin, edge) / den, cross(a - origin, rays) / den
            hits = ok & (fraction >= -1.e-10) & (fraction <= 1. + 1.e-10)
            far = np.maximum(far, np.where(hits, distance, 0.))
        swept = far > .49
        if not np.any(swept) or not np.all(valid[swept]):
            raise ValueError("accepted route has missing swept rays")
        margin = min(margin, float(np.min(depths[swept] - far[swept])))
        start = end
    if margin < .05 - 1.e-8:
        raise ValueError("a measured beam ends before the swept rectangle")
    return margin


def witness(f, detour):
    route = detour.join_visible_route(f.robot, f.path, f.goal, f.points, f.coverage)
    if route is None:
        raise ValueError("accepted handoff cannot be reconstructed")
    tail = 0
    for live, actual in zip(reversed(route), reversed(f.path)):
        if tuple(live) != tuple(actual):
            break
        tail += 1
    prefix = len(route) - tail
    if not tail or prefix not in (1, 2) or tuple(route[0]) != (f.robot.x, f.robot.y):
        raise ValueError("missing contiguous suffix of the recorded A*")
    index = len(f.path) - tail
    end = np.asarray(f.path[index])
    position = np.array([f.robot.x, f.robot.y])
    station = float((end - detour.origin) @ detour.axis)
    progress = float((position - detour.origin) @ detour.axis)
    offset = float((end - detour.origin) @ detour.normal)
    terminal = tail == 1
    if math.dist(f.path[-1], f.goal) > .12 or station < max(progress + .25, detour.front + .60):
        raise ValueError("stale endpoint or backward connection")
    if terminal:
        if math.dist(detour.fixed_anchor, f.goal) > 1.:
            raise ValueError("terminal from a different aisle")
    elif offset * detour.offset <= 0. or abs(offset - detour.offset) >= 1.:
        raise ValueError("live A* joins outside the selected side")
    if prefix == 2:
        gate = np.asarray(route[1])
        if abs((gate - detour.origin) @ detour.normal - detour.offset) > 1.e-8:
            raise ValueError("connector outside the measured opening")
    elif progress < detour.front + .45:
        raise ValueError("direct connection before passing the measured face")
    c, s = math.cos(f.robot.theta), math.sin(f.robot.theta)
    base = np.array([[c, s], [-s, c]])
    ends = [base @ (p - position) for p in np.asarray(route[1:prefix + 1])]
    lead = path_state(route, f.robot, 1.35).local_goal
    margin = min(beam_margin(f, ends), beam_margin(f, [base @ (lead - position)]))
    age = f.now - f.scan_stamp
    if not 0. <= age <= .50:
        raise ValueError("stale scan authorized a live handoff")
    return ("dock" if terminal else "flank"), margin, {
        "elapsed_s": round(f.elapsed, 3), "revision": f.revision, "scan_age_s": round(age, 3),
        "astar_join_index": index, "astar_suffix_vertices": tail, "connector_legs": prefix,
        "join_map_xy_m": np.round(compose(f.map_to_odom, (*end, 0.))[:2], 3).tolist(),
        "join_lateral_m": round(offset, 3), "acquired_passage_lateral_m": round(detour.offset, 3),
        "goal_to_astar_endpoint_m": round(math.dist(f.path[-1], f.goal), 4)}


def rejects_measured_frame(f, detour):
    angles, valid, origin, depths = f.coverage
    variants = {
        "invalid_beams": (f.goal, (angles, np.zeros_like(valid), origin, depths)),
        "occluded_at_0p6m": (f.goal, (angles, valid, origin, np.minimum(depths, .6))),
        "different_goal": (np.asarray(f.goal) + [2., 2.], f.coverage)}
    for name, (goal, coverage) in variants.items():
        if detour.join_visible_route(f.robot, f.path, goal, f.points, coverage) is not None:
            raise ValueError(f"unsafe handoff accepted with {name}")
    return list(variants)


def evaluate(session, baseline, candidate):
    directory, run, row = acquisition(session)
    old, new = baseline(), candidate()
    counts, kinds, samples = Counter(), Counter(), {}
    margin = math.inf
    negatives = {}
    recorded_differences = []
    for f in frames(directory, run, begin=0., end=120., include_retained=True, raw_beams=True):
        before, after = target(old, f), target(new, f)
        if row["recorded_revision"].startswith("b123bd1"):
            recorded_differences.append(np.max(np.abs(np.subtract(before, f.measured_target))))
        counts["active_ticks"] += 1
        counts["changed_targets"] += int(np.any(np.abs(np.subtract(before, after)) > .0002))
        for name, guide in (("baseline", old), ("candidate", new)):
            counts[name + "_detour_blocked"] += guide.mode == "DETOUR_BLOCKED"
            counts[name + "_align_after_106s"] += f.elapsed >= 106. and guide.mode == "ALIGN"
        counts["stop_to_above_0p20_mps"] += before[0] == 0. and after[0] > .20
        counts["forward_to_zero"] += before[0] > 0. and after[0] == 0.
        if not new.detour.live_passage or new.detour.blocked:
            continue
        kind, depth, sample = witness(f, new.detour)
        kinds[kind] += 1
        margin = min(margin, depth)
        if kind not in samples:
            samples[kind] = sample
            negatives[kind] = rejects_measured_frame(f, new.detour)
    row["sha256"]["episodes.csv"] = sha256_file(directory / "episodes.csv")
    row["fixed_pose_replay"] = {"counts": dict(counts), "accepted_ticks_by_actual_astar_join": dict(kinds),
                                "first_accepted": samples, "first_frame_rejections_per_join_type": negatives,
                                "minimum_swept_beam_depth_margin_m": round(margin, 5) if kinds else None}
    if recorded_differences:
        row["fixed_pose_replay"]["baseline_vs_recorded_target"] = {
            "matched_within_0p0002": int(np.sum(np.asarray(recorded_differences) <= .0002)),
            "max_component_error": round(float(max(recorded_differences)), 8)}
    if session != "live-EnMHU9lI":
        row["recorded_physical_timing"] = measure(directory, run)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    old, baseline = load_controller("b123bd1", with_guidance=True)
    new, candidate = load_controller("ca22394", with_guidance=True)
    shared = {}
    for path in ("packages/amr_lite/amr_lite/planning/path_utils.py", "packages/amr_lite/amr_lite/planning/scan_shield.py",
                 "packages/amr_lite/amr_lite/sensors/lidar.py"):
        original = subprocess.check_output(["git", "show", f"{baseline['revision']}:{path}"], cwd=ROOT)
        current = subprocess.check_output(["git", "show", f"{candidate['revision']}:{path}"], cwd=ROOT)
        if original != current or current != (ROOT / path).read_bytes():
            raise ValueError(f"shared reconstruction dependency differs from the frozen revisions: {path}")
        shared[path] = sha256_file(ROOT / path)
    result = {
        "scope": "Pre-shield targets from two frozen controllers on fixed historical poses, raw scans and actor inputs. "
                 "Physical timings are measured on original trajectories and revisions only.",
        "method": "Compare v,w at absolute tolerance 0.0002. For every accepted live handoff verify the unmodified "
                  "suffix of the latest recorded A*, forward progress, measured flank or local dock, and all intersecting "
                  "raw rays for each 0.82 m wide connecting leg and its 1.35 m lookahead. A dock join can use a visible "
                  "terminal even when earlier A* vertices turn away. All data use the original selection split.",
        "physical_method": "Interpolate the original 50 Hz world ground-truth poses at the dispatch and terminal bounds. "
                    "Integrate travelled planar distance and time in speed bands at the first decreasing map-x crossings. "
                    "Pair all final cmd_vel values to arbiter messages and integrate the stamped commands. The forklift "
                    "region scan time requires three returns within 8 m in the open map box x=(5.9,8.1), y=(12.9,17.1).",
        "baseline": baseline, "candidate": candidate, "shared_reconstruction_sha256": shared,
        "recorded_physical_segment_columns": SEGMENT_COLUMNS,
        "replay_sha256": {p: sha256_file(Path(__file__).with_name(p)) for p in
                          ("replay_forklift_handoff.py", "forklift_distance_budget.py", "replay_forklift_replan.py",
                           "replay_forklift_return.py", "audit_hybrid_commands.py", "replay_survey_reacquisition.py")},
        "trials": [evaluate(name, old, new) for name in
                   ("live-QJ0vWdeP", "live-EnMHU9lI", "live-u7iOUNtD", "live-Y9hW04nr")]}
    with args.out.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
