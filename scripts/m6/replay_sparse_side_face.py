"""Replay sparse LiDAR returns on eight archived head-on approaches. Requires rosbags 0.10.11.

PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_sparse_side_face.py --out NEW.json
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
import yaml
from rosbags.typesys import Stores, get_typestore

from amr_lite.envs.grid_map import read_pgm
from amr_lite.planning.path_utils import path_state
from audit_hybrid_commands import signals
from diagnose_confirmation_motion import physical_track
from forklift_distance_budget import first_crossing
from replay_crossing_exit import PRIMARY, PUBLISHED
from replay_forklift_replan import ROOT, frames, frozen_modules, sha256_file
from replay_headon_aisle import PREFIX
from replay_localization import MAP_IN_WORLD
from replay_moving_pass import in_map, in_odom, rotation
from replay_policy_path import prepare

MAP = ROOT / "packages/amr_lite/assets/maps/opticore_warehouse/warehouse_map.yaml"


def dock_times(directory, run, row):
    start = run["goal_stamp"]
    track = physical_track(directory, get_typestore(Stores.ROS2_HUMBLE))
    distance = np.linalg.norm(track[:, 1:] - run["goal"], axis=1)
    data = signals(directory / "bag", row["bag_sha256"])
    times = {"physical_first_0p10m": first_crossing(distance, .10, track[:, 0] - start)}
    for label, topic, field in (("policy_reached", "learned_planner/health", "status"),
                                ("arbiter_reached", "cmd_arbiter/state", "state")):
        times[label] = min(h["stamp"] - start for h in data[topic] if h["stamp"] >= start and h[field] == "REACHED")
    return {key: round(float(t), 3) for key, t in times.items()}


def sparse_witness(guide, old_type, module, run, directory):
    """Capture the qualifying returns without advancing the live replay a second time."""
    meta = yaml.safe_load(MAP.read_text())
    pgm = MAP.with_name(meta["image"])
    if (sha256_file(pgm) != run["map_sha256"] or sha256_file(MAP) != run["installed_hashes"]["maps/warehouse_map.yaml"]
            or meta["origin"][2] != 0. or meta["negate"]):
        raise ValueError("surveyed map does not match the acquisition")
    pixels = read_pgm(pgm)
    with (directory / "actor.jsonl").open() as stream:
        actor = np.array([[a["elapsed"], *a["world_xy"]] for line in stream if (a := json.loads(line))["action"] == "observed"])
    actor[:, 1:] -= MAP_IN_WORLD[:2]
    found, snapshots = {}, {}
    native = guide.sparse_surface_on_route

    def inspect(now, robot, route, state, group, front, cloud=None):
        earlier = guide.sparse_surface
        result = native(now, robot, route, state, group, front, cloud)
        f = snapshots["frame"]
        stamp = round(f.scan_stamp - run["goal_stamp"], 3)
        if stamp not in (24.920, 25.020) or str(stamp) in found:
            return result
        position = np.array([robot.x, robot.y])
        world = position + group @ rotation(robot.theta).T
        mapped = in_map(world, f)
        grid = np.floor((mapped - meta["origin"][:2]) / meta["resolution"]).astype(int)
        values = pixels[pixels.shape[0] - 1 - grid[:, 1], grid[:, 0]]
        actor_xy = np.array([np.interp(stamp, actor[:, 0], actor[:, i]) for i in (1, 2)])
        initial = guide.sparse_surface[3]
        vertices = np.asarray([state.projection, *route[state.segment_index + 1:]])
        observation = {"control_elapsed_s": round(f.elapsed, 3), "scan_elapsed_s": stamp, "returns": len(group),
                       "map_centroid_xy_m": np.round(mapped.mean(axis=0), 4).tolist(),
                       "grid_cells_xy": grid.tolist(), "pgm_values": values.tolist(),
                       "actor_map_xy_m": np.round(actor_xy, 4).tolist(),
                       "distance_to_actor_m": round(float(np.linalg.norm(mapped.mean(axis=0) - actor_xy)), 4),
                       "front_m": round(float(front), 4), "min_route_gap_m": round(module.route_gap(world, vertices), 4),
                       "displacement_from_tracked_first_centroid_m": round(float(np.linalg.norm(world.mean(axis=0) - initial)), 4),
                       "early_passing_requested": bool(result)}
        if stamp == 25.020:
            baseline = old_type()
            baseline.sparse_surface = earlier
            observation["baseline_early_response_on_same_pose"] = bool(
                baseline.sparse_surface_on_route(now, robot, route, state, group, front))

            def check(front_distance=front, scan=cloud, path=route, prior=earlier):
                probe = type(guide)()
                probe.sparse_surface = prior
                return bool(probe.sparse_surface_on_route(now, robot, path, path_state(path, robot, .65),
                                                         group, front_distance, scan))
            center = world.mean(axis=0)
            normal = np.linalg.svd(world - center, full_matrices=False)[2][1]
            lateral_motion = (*earlier[:3], center + .30 * normal)
            observation["early_response_on_same_pose"] = {
                "measured_extended_face": check(), "at_3p4m": check(front_distance=3.4),
                "compact_returns_only": check(scan=group), "no_surrounding_scan": check(scan=None),
                "moved_across_face": check(prior=lateral_motion),
                "route_through_face": check(path=[tuple(position), tuple(center), route[-1]])}
        found[str(stamp)] = observation
        return result

    guide.sparse_surface_on_route = inspect
    return found, snapshots


def replay(directory, row, modules, witness):
    run = json.loads((directory / "run.json").read_text())
    hashes = {p: sha256_file(directory / p) for p in ("run.json", "actor.jsonl", "replay.jsonl")}
    bag = {p.name: sha256_file(p) for p in (directory / "bag").iterdir() if p.is_file()}
    if (bag != row["bag_sha256"] or run["run_id"] != row["run_id"] or hashes["run.json"] != row["run_sha256"]
            or hashes["actor.jsonl"] != row["actor_sha256"]):
        raise ValueError(f"native input mismatch in {directory}")
    old, new = (module.RouteGuidance() for module in modules)
    observations, context = sparse_witness(new, type(old), modules[1], run, directory) if witness else ({}, {})
    previous_map = None
    counts, modes = Counter(), Counter()
    changed = []
    for f in frames(directory, run, 0., min(50., row["elapsed_s"]), raw_beams=True, include_retained=True, include_warmup=True):
        context["frame"] = f
        if previous_map is None and old.straight_corridor(f.path, f.goal):
            previous_map = in_map(f.path, f)
        prior = in_odom(previous_map, f) if previous_map is not None else None
        plans = [prepare(g, f, prior) for g in (old, new)]
        if not f.actor_target:
            continue
        if any(plan is None or getattr(plan, "policy_path", None) is not None for plan in plans):
            raise ValueError("recorded actor inputs cannot be reused")
        before, after = [g.command(plan, f.actor_target) for g, plan in zip((old, new), plans)]
        counts["compared_ticks"] += 1
        counts["baseline_matches_recorded_target"] += int(np.max(np.abs(np.subtract(before, f.measured_target))) <= .0002)
        counts["zero_forward_targets_raised_above_0p03"] += int(before[0] <= .0002 and after[0] > .03)
        if np.max(np.abs(np.subtract(before, after))) > .0002:
            changed.append(f.elapsed)
            modes[old.mode + " to " + new.mode] += 1
    result = {"source": str(directory.relative_to(ROOT)), "run_id": run["run_id"], "acquisition": run["autonomy_commit"],
              "sha256": {**hashes, "bag": bag}, "recorded_outcome": row["detail"], "recorded_elapsed_s": round(row["elapsed_s"], 3),
              "recorded_goal_error_m": round(row["physical_goal_error_m"], 4), **counts,
              "changed_ticks": len(changed), "old_to_new_mode": dict(modes)}
    if changed:
        result["first_last_change_s"] = [round(changed[i], 3) for i in (0, -1)]
    if witness:
        if len(observations) != 2:
            raise ValueError("missing archived sparse return")
        result.update(dock_elapsed_s=dock_times(directory, run, row), scan_witnesses=list(observations.values()),
                      map_sha256=run["map_sha256"], map_yaml_sha256=sha256_file(MAP), map_path=str(MAP.relative_to(ROOT)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    pairs = [frozen_modules(rev, with_guidance=True) for rev in ("c5d84a5", "ef60e45")]
    modules = [m[PREFIX + "route_guidance"] for m, _ in pairs]
    report = {"method": "Original native outcomes describe the full recorded episodes. Frozen target comparison uses the "
                        "first 50 s or the earlier recorded termination, the same estimated poses, A* routes, LiDAR and "
                        "learned proposals; the pre-shield v,w absolute tolerance is 0.0002. The PGM and measured "
                        "Gazebo actor identify which surface was sampled post hoc. The controller consumes the scan. "
                        "Goal times use interpolated ground truth and the first native policy/arbiter REACHED stamps, "
                        "including bag samples after the deadline. Candidate travel and arrival time are not simulated.",
              "baseline": pairs[0][1], "candidate": pairs[1][1], "groups": {}}
    archives = [("published", PRIMARY, PUBLISHED, "rows", [2, 13])]
    for name, session, repeats in (("rx_development", "live-RXreumyS", [0, 1, 2, 3]),
                                   ("earlier_reversal", "live-ZjKLDhIO", [3]), ("earlier_hold", "live-aCvuNfmb", [2])):
        root = ROOT / ".cowork/m5" / session / "output/study/development"
        archives.append((name, root, root / "report.json", "trials", repeats))
    for name, root, index, key, repeats in archives:
        rows = [r for r in json.loads(index.read_text())[key] if r.get("mission") == "confirm-head_on"
                and r["arm"] == "operational" and r["repeat"] in repeats]
        if sorted(r["repeat"] for r in rows) != repeats:
            raise ValueError(f"incomplete source group in {index}")
        trials = [replay(root / r["directory"], r, modules, name == "rx_development" and r["repeat"] == 1)
                  for r in sorted(rows, key=lambda r: r["repeat"])]
        report["groups"][name] = {"index": str(index.relative_to(ROOT)), "index_sha256": sha256_file(index), "trials": trials}
    with args.out.open("x") as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
