"""Replay the moving-obstacle passing decision on archived train and selection inputs.

With rosbags 0.10.11 installed, run from the repository root:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_moving_pass.py --out NEW.json
"""
import argparse
from copy import deepcopy
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import subprocess

import numpy as np

from amr_lite.planning.path_utils import path_state, sample_ahead
from replay_forklift_handoff import beam_margin
from replay_forklift_replan import ROOT, acquisition, frames, load_controller, sha256_file

QJ = "live-QJ0vWdeP"
FAILURE = "live-IeQ9Q5Od"


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def in_map(path, frame):
    return np.asarray(path) @ rotation(frame.map_to_odom[2]).T + frame.map_to_odom[:2]


def in_odom(path, frame):
    return list(map(tuple, (path - frame.map_to_odom[:2]) @ rotation(frame.map_to_odom[2])))


def selected_target(g, f, previous, candidate):
    route = g.select_corridor(f.now, f.robot, f.path, previous, f.points, f.coverage[:2])
    route = g.detour.select(f.now, f.robot, route, f.goal, f.points, f.coverage, not g.retained,
                            path_revision=f.revision, scan_stamp=f.scan_stamp)
    args = (f.now, f.robot, route, path_state(route, f.robot, .65), f.goal, f.points, f.actor_target)
    return g.target(*args, coverage=f.coverage) if candidate else g.target(*args)


def route_aim(f, offset):
    state = path_state(f.path, f.robot, .65)
    lead = sample_ahead(f.path, state.segment_index, state.projection, 1.35)
    axis = np.asarray(lead) - state.projection
    axis /= np.linalg.norm(axis)
    normal = np.array([-axis[1], axis[0]])
    near = sample_ahead(f.path, state.segment_index, state.projection, .65)
    return near + normal * offset, normal, state.projection


def first_change(f, last, g_before, old, new, previous, old_target, new_target):
    # Replace only the live A* polyline, expressed in the current odometry frame.
    prior = replace(f, path=in_odom(in_map(last.path, last), f))
    previous_target = selected_target(g_before, prior, previous, False)
    old_aim, normal, foot = route_aim(f, old.offset)
    prior_aim = route_aim(prior, g_before.offset)[0]
    track = new.moving_pass
    new_aim = track.aim(f.robot, .65)
    pos = np.array([f.robot.x, f.robot.y])
    world = f.points @ rotation(f.robot.theta).T + pos
    cluster = world[np.linalg.norm(world - track.center, axis=1) < .45]
    lateral = (cluster - foot) @ normal

    def sample(aim, v, offset):
        relative = (aim - pos) @ rotation(f.robot.theta)
        return {"offset_m": round(float(offset), 4), "aim_map_xy_m": np.round(in_map(aim, f), 4).tolist(),
                "bearing_deg": round(math.degrees(math.atan2(relative[1], relative[0])), 3),
                "target_v_w": np.round(v, 5).tolist()}

    return {"elapsed_s": round(f.elapsed, 3), "previous_revision": last.revision, "actual_revision": f.revision,
            "candidate_matched_surface_points": len(cluster), "surface_lateral_m_on_new_route":
                np.round([lateral.min(), lateral.max()], 4).tolist(),
            "old_same_side_required_offset_m": round(float(min(-.8, lateral.min() - .53)), 4),
            "unchanged_offset_limit_m": .95,
            "baseline_previous_astar": sample(prior_aim, previous_target, g_before.offset),
            "baseline_actual_astar": sample(old_aim, old_target, old.offset),
            "candidate_actual_astar": sample(new_aim, new_target, new.offset),
            "recorded_pre_shield_v_w": np.round(f.measured_target, 5).tolist()}


def blocked_inputs(f, guidance):
    angles, valid, origin, depths = f.coverage
    pos = np.array([f.robot.x, f.robot.y])
    track = guidance.moving_pass
    normal = np.array([-track.axis[1], track.axis[0]])
    other_path = list(map(tuple, [pos, pos + 8. * normal, pos + 14. * normal]))
    cases = {"unknown_beams": (f.path, (angles, np.zeros_like(valid), origin, depths)),
             "occluded_at_0p6m": (f.path, (angles, valid, origin, np.minimum(depths, .6))),
             "missing_coverage": (f.path, None), "departing_aisle": (other_path, f.coverage)}
    for name, (path, coverage) in cases.items():
        g = deepcopy(guidance)
        result = g.target(f.now, f.robot, path, path_state(path, f.robot, .65), f.goal, f.points,
                          f.actor_target, coverage=coverage)
        if result != (0., 0.) or g.mode != "YIELD" or g.moving_pass:
            raise ValueError(f"passing side persisted under {name}")
    return list(cases)


def evaluate(session, mission, old_cls, new_cls):
    directory, run, source = acquisition(session, mission)
    old, new = old_cls(), new_cls()
    reference_map = last = snapshot = first = released = None
    changes = []
    locked = total = wide = 0
    margin = math.inf
    for f in frames(directory, run, begin=0., end=120., include_retained=True, raw_beams=True):
        if reference_map is None and old.straight_corridor(f.path, f.goal):
            reference_map = in_map(f.path, f)
        previous = in_odom(reference_map, f) if reference_map is not None else None
        if session == FAILURE and first is None and last and last.revision != f.revision:
            snapshot = deepcopy(old)
        was_active = new.moving_pass is not None and new.moving_pass.active
        before = selected_target(old, f, previous, False)
        after = selected_target(new, f, previous, True)
        total += 1
        wide += int(new.detour.origin is not None)
        if np.max(np.abs(np.subtract(before, after))) > .0002:
            changes.append((round(f.elapsed, 3), np.round(before, 4).tolist(), np.round(after, 4).tolist()))
        if new.moving_pass is not None and new.moving_pass.active:
            locked += 1
            pos = np.array([f.robot.x, f.robot.y])
            ends = [(new.moving_pass.aim(f.robot, step) - pos) @ rotation(f.robot.theta) for step in (.65, 2.1)]
            margin = min(margin, beam_margin(f, ends))
            if session == FAILURE and first is None:
                if not snapshot or last.revision == f.revision:
                    raise ValueError("first changed side does not coincide with the recorded A* update")
                first = first_change(f, last, snapshot, old, new, previous, before, after)
                first["rejected_inputs_on_same_pose"] = blocked_inputs(f, new)
        elif was_active and released is None:
            released = {"elapsed_s": round(f.elapsed, 3), "mode": new.mode,
                        "baseline_v_w": np.round(before, 4).tolist(), "candidate_v_w": np.round(after, 4).tolist()}
        last = f
    row = {"active_ticks": total, "changed_target_ticks": len(changes), "physical_side_held_ticks": locked}
    if mission == "train-headon":
        from headon_approach_measurements import measure

        row.update(source)
        row["recorded_approach"] = measure(directory, run, source)
        row["mission_geometry"] = {"start": run["start"], "goal": run["goal"],
                                   "actor": row["recorded_approach"].pop("actor_specification")}
        row["wide_detour_ticks"] = wide
        if len(changes) <= 1:
            row["all_changed_targets_elapsed_baseline_candidate"] = changes
        if first:
            row.update(first_changed_side=first, first_release=released,
                       minimum_swept_beam_margin_m=round(margin, 5))
    return source, row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    old, baseline = load_controller("acab8b4", with_guidance=True)
    new, candidate = load_controller("126ac73", with_guidance=True)
    audit = ROOT / "experiments/m6/hybrid-qualified-development-command-audit.json"
    controls, headon = [], []
    for trial in json.loads(audit.read_text())["trials"]:
        source, row = evaluate(QJ, trial["mission"], old, new)
        if source["sha256"]["bag"] != trial["sha256"]["bag"] or row["active_ticks"] != trial["matched_episode_actor_ticks"]:
            raise ValueError("QJ original does not match its qualified command audit")
        controls.append([trial["mission"], row["active_ticks"], row["changed_target_ticks"], source["sha256"]["replay.jsonl"]])
        if trial["mission"] == "train-headon":
            headon.append(row)
    for session in ("live-5ujtHkks", "live-sYo8sEw4", FAILURE):
        headon.append(evaluate(session, "train-headon", old, new)[1])
    geometry = headon[0]["mission_geometry"]
    for row in headon:
        if row.pop("mission_geometry") != geometry:
            raise ValueError("original train-headon start, goal or actor differs")
    for version in (baseline, candidate):
        node = "integrations/ros2/amr_learned_planner/amr_learned_planner/m3_policy_node.py"
        data = subprocess.check_output(["git", "show", f"{version['revision']}:{node}"], cwd=ROOT)
        version["source_sha256"][node] = hashlib.sha256(data).hexdigest()
    deps = ("replay_moving_pass.py", "headon_approach_measurements.py", "replay_forklift_replan.py",
            "replay_forklift_handoff.py", "replay_survey_reacquisition.py", "forklift_distance_budget.py")
    result = {
        "scope": "Replay of frozen pre-shield velocity targets on previous development poses, scans, global A* paths "
                 "and actor proposals. Physical measurements describe the original runs. Branched inputs use a fixed "
                 "pose, scan and controller state. New candidate acquisitions are assessed separately.",
        "method": "Compare both components at absolute tolerance 0.0002. Reconstruct the previous straight corridor in "
                  "map coordinates and select live A* and detour on each tick. The candidate also receives raw per-ray "
                  "depths and validity, translated scanner origin, and scan angles in the current base. For every held "
                  "side, check all beams crossing both 0.82 m wide legs to the 0.65 m aim and 2.1 m escape point.",
        "baseline": baseline, "candidate": candidate, "code_sha256": {p: sha256_file(Path(__file__).with_name(p)) for p in deps},
        "qualified_command_audit": {"path": str(audit.relative_to(ROOT)), "sha256": sha256_file(audit)},
        "qj_columns": ["mission", "active_ticks", "changed_targets", "replay_sha256"], "qj": controls,
        "original_mission_geometry": geometry, "headon": headon}
    with args.out.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
