#!/usr/bin/env python3
"""Replay the 20 recorded Lite head-on selection trials and one development control.

PYTHONPATH=packages/amr_lite python scripts/m6/replay_selected_headon.py --out /tmp/headon.json
"""
import argparse
from itertools import product
import math
from pathlib import Path
import subprocess

from select_candidate import (
    DynamicsProfile, FILES, M3WarehouseEnv, PolicyRuntime, PROTOCOL, ROOT, SelectionEnv,
    read, sha256_file, write_new,
)

SELECTION_REVISION = "12b0139a75924b6812e6247d6f1d2698f13c817d"
DIRECTORY = ROOT / "experiments/m6"
SELECTION = DIRECTORY / "return-selection.json"
POOL = DIRECTORY / "return-selection-pool.json"
DEVELOPMENT = ROOT / "experiments/m5/return-development.json"
FAMILY = "return-bc-passing-v2"


def contact_geometry(env, info):
    x, y, heading = env._pose()
    left, bottom, right, top = env.geometry.box
    actor_x, actor_y = (left + right) / 2, (bottom + top) / 2
    dx, dy = env.goal[0] - env.start[0], env.goal[1] - env.start[1]
    length = math.hypot(dx, dy)
    rx, ry = x - env.start[0], y - env.start[1]
    return {
        "elapsed_s": info["elapsed"],
        "robot_map_xy_m": env.geometry.grid.to_map(x, y),
        "actor_map_xy_m": env.geometry.grid.to_map(actor_x, actor_y),
        "heading_deg": math.degrees(heading) % 360,
        "route_progress_m": (dx * rx + dy * ry) / length,
        "route_lateral_offset_m": (dx * ry - dy * rx) / length,
        "actor_lateral_separation_m": abs(dx * (y - actor_y) - dy * (x - actor_x)) / length,
        "linear_speed_m_s": info["velocity"][0], "yaw_rate_rad_s": info["velocity"][1],
        "actor_clearance_m": env.geometry.actor_clearance(x, y, env.radius),
        "static_clearance_m": env.geometry.grid.clearance(x, y, env.radius),
        "shield_mode": info["shield_mode"],
    }


def replay(env, actor, sensor_seed):
    try:
        observation, _ = env.reset(seed=sensor_seed)
        first_intervention = closest = None
        while True:
            observation, _, terminated, truncated, info = env.step(actor.predict(observation))
            if info["shield_mode"] != "PASS" and first_intervention is None:
                first_intervention = info["elapsed"]
            gap = env.geometry.actor_clearance(*env._pose()[:2], env.radius)
            if closest is None or gap < closest["actor_clearance_m"]:
                closest = contact_geometry(env, info)
            if terminated or truncated:
                break
        return info, closest, first_intervention
    finally:
        env.close()


def check_selection(row, info):
    for key, actual in (("outcome", info["disposition"]), ("shield_interventions", info["shield_interventions"]),
                        ("fault", info.get("fault"))):
        if row[key] != actual:
            raise ValueError(f"selection replay {key} differs: {actual} != {row[key]}")
    for key, actual in (("elapsed_s", info["elapsed"]), ("goal_error_m", info["goal_error"]),
                        ("min_clearance_m", info["min_clearance"])):
        if not math.isclose(row[key], actual, rel_tol=0., abs_tol=1e-6):
            raise ValueError(f"selection replay {key} differs: {actual} != {row[key]}")


def run():
    # The archive also pins transitive code/config inputs of the original Lite evaluator.
    sources = ["packages/amr_lite", "scripts/m6/select_candidate.py", "scripts/m4/evaluate.py",
               "scripts/m5/evaluate_transfer.py", "experiments/m2/missions.json",
               *(str(path.relative_to(ROOT)) for path in (SELECTION, POOL, PROTOCOL, DEVELOPMENT))]
    subprocess.run(["git", "-C", str(ROOT), "diff", "--quiet", SELECTION_REVISION, "--", *sources], check=True)
    report, pool, protocol = read(SELECTION), read(POOL), read(PROTOCOL)
    if report["pool"] != pool or sha256_file(POOL) != report["pool_sha256"]:
        raise ValueError("selection report refers to a different pool")
    conditions = [r for r in report["rows"] if r["mission"] == "selection-headon"]
    expected = set(product(protocol["training_seeds"], protocol["sensor_seeds"], protocol["profiles"]))
    observed = {(r["training_seed"], r["sensor_seed"], r["profile"]) for r in conditions}
    if observed != expected or len(conditions) != 20 or len(observed) != len(conditions):
        raise ValueError("expected all 20 distinct frozen head-on conditions")

    actors = {}
    for seed in protocol["training_seeds"]:
        bundle = DIRECTORY / "models" / FAMILY / str(seed) / "bundle"
        if any(sha256_file(bundle / name) != pool["models"][str(seed)][name] for name in FILES):
            raise ValueError(f"seed {seed} bundle differs from frozen selection inputs")
        actors[seed] = PolicyRuntime.load(bundle)

    rows = []
    for condition in conditions:
        seed, sensor, profile = (condition[k] for k in ("training_seed", "sensor_seed", "profile"))
        env = SelectionEnv("selection-headon", DynamicsProfile(**report["profiles"][profile]), protocol)
        info, geometry, intervention = replay(env, actors[seed], sensor)
        check_selection(condition, info)
        if info["disposition"] != "collision":
            raise ValueError("the original selection condition did not terminate in collision")
        if geometry["actor_clearance_m"] > 0. or geometry["static_clearance_m"] <= 0.:
            raise ValueError("contact is not exclusively with the moving actor")
        rows.append({"training_seed": seed, "sensor_seed": sensor, "profile": profile,
                     "first_shield_intervention_s": intervention, **geometry})

    control = read(DEVELOPMENT)["candidates"][FAMILY]
    original = [r for r in control["rows"] if r["case"] == "train-headon" and r["training_seed"] == 7
                and r["sensor_seed"] == 100 and r["profile"] == "nominal" and r["suite"] == "m4-primary"]
    env = M3WarehouseEnv("train-headon", DynamicsProfile())
    env.config["shield_enabled"] = True
    info, closest, intervention = replay(env, actors[7], 100)
    if len(original) != 1 or original[0]["outcome"] != info["disposition"]:
        raise ValueError("development reference differs from the recorded control")
    return {
        "scope": "M6 Lite selection-headon, plus one M4 train-headon control",
        "selection_revision": SELECTION_REVISION,
        "selection_sha256": sha256_file(SELECTION), "selection_pool_sha256": sha256_file(POOL),
        "selection_protocol_sha256": sha256_file(PROTOCOL), "development_reference_sha256": sha256_file(DEVELOPMENT),
        "replay_source_sha256": sha256_file(Path(__file__)),
        "geometry": "Map coordinates in metres. Signed route offset is positive to the left of start-to-goal. Actor separation is absolute and perpendicular to the same line. Clearances subtract the AMR radius.",
        "selection_trials": len(rows),
        "stopped_at_contact": sum(row["linear_speed_m_s"] == row["yaw_rate_rad_s"] == 0. for row in rows),
        "selection_contacts": rows,
        "development_control": {"training_seed": 7, "sensor_seed": 100, "profile": "nominal",
                                "outcome": info["disposition"], "elapsed_s": info["elapsed"],
                                "first_shield_intervention_s": intervention,
                                "closest_actor_at_control_sample": closest},
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    write_new(parser.parse_args().out, run())
