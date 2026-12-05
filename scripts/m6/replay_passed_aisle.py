"""Replay observed post-passage route selection on archived development poses."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.learning.stamped_io import StampedPolicyIO
from amr_lite.planning.path_utils import path_state
from probe_route_guidance import BUNDLE
from replay_crossing_holds import rebuild
from replay_forklift_replan import ROOT, frames, load_controller, sha256_file
from replay_headon_aisle import select_route
from replay_moving_pass import in_map, in_odom

REVISION = "eacc1b8"
DEVELOPMENT = ROOT / ".cowork/m5/live-OjRTgO8O/output/study/development"
PUBLISHED = ROOT / ".cowork/m6/replication/primary"


def observations(trace, end):
    vectors = {}
    with trace.open() as stream:
        for line in stream:
            tick = json.loads(line)
            if tick["event"] != "tick":
                continue
            if tick["now"] > end:
                break
            tensor = tick["observation"]["tensor"]
            if tensor is not None:
                pose = tuple(tick["robot"][key] for key in ("x", "y", "theta", "v", "w"))
                vectors[round(tick["now"], 6), pose] = np.asarray(tensor, dtype=np.float32)
    return vectors


def replay(case):
    folder, row = case
    directory = folder / row["directory"]
    run = json.loads((directory / "run.json").read_text())
    if (run["run_id"] != row["run_id"] or sha256_file(directory / "run.json") != row["run_sha256"]
            or any(sha256_file(directory / "bag" / name) != digest for name, digest in row["bag_sha256"].items())
            or sha256_file(BUNDLE / "weights.npz") != run["comparison"]["hashes"]["weights.npz"]):
        raise ValueError(f"source identity mismatch in {directory}")
    end = min(60., row["elapsed_s"])
    trace = directory / "replay.jsonl"
    vectors = observations(trace, run["goal_stamp"] + end)
    runtime = PolicyRuntime.load(BUNDLE)
    guide = load_controller(REVISION, with_guidance=True)[0]()
    prior_map = None
    counts, elapsed, speeds, stops = Counter(), {}, [], []
    stopped_last_tick = False
    for f in frames(directory, run, begin=0., end=end, raw_beams=True, include_retained=True, include_warmup=True):
        if prior_map is None and guide.straight_corridor(f.path, f.goal):
            prior_map = in_map(f.path, f)
        earlier = in_odom(prior_map, f) if prior_map is not None else None
        route = select_route(guide, f, earlier, {"scan_stamp": f.scan_stamp})
        passage = guide.passed_aisle
        selected = passage.aim is not None and passage.chosen_at == f.now
        stopped = passage.blocked and passage.chosen_at == f.now
        if stopped and not stopped_last_tick:
            stops.append(round(f.elapsed, 3))
        stopped_last_tick = stopped
        for name, active in (("front_identity", passage.track_id is not None),
                             ("confirmed", passage.passed is not None and f.now - passage.passed <= 35.),
                             ("selected", selected), ("held", stopped)):
            if active:
                counts[name] += 1
                elapsed.setdefault(name, [round(f.elapsed, 3), None])[1] = round(f.elapsed, 3)
        if not f.actor_target and not (selected or stopped):
            continue
        robot = f.robot
        plan = guide.prepare(f.now, robot, route, path_state(route, robot, .65), f.goal, f.points,
                             coverage=f.coverage, scan_stamp=f.scan_stamp)
        if stopped and plan != (0., 0.):
            raise ValueError("retained forward authority after losing the measured sweep")
        if selected:
            pose = robot.x, robot.y, robot.theta, robot.v, robot.w
            vector = vectors.get((round(f.now, 6), pose))
            if vector is None:
                continue
            tensor = rebuild(vector, f, route)
            if not np.array_equal(vector[:288], tensor[:288]) or not np.array_equal(vector[-5:-3], tensor[-5:-3]):
                raise ValueError("recorded scan or measured velocity changed")
            proposal = StampedPolicyIO.actuate(runtime.predict(tensor), robot).target
            target = guide.command(plan, proposal)
            if not 0 <= target[0] <= min(.45, proposal[0]) + 1.e-6 or abs(target[1]) > .600001:
                raise ValueError("guarded target exceeded its authority")
            counts["recomputed_inputs"] += 1
            counts["guarded_above_0p03"] += int(target[0] > .03)
            speeds.append(target[0])
        elif f.actor_target:
            guide.command(plan, f.actor_target)
    return {"directory": row["directory"], "recorded_disposition": row["detail"],
            "recorded_goal_error_m": round(row["physical_goal_error_m"], 4),
            "run_sha256": row["run_sha256"], "bag_sha256": row["bag_sha256"], "replay_sha256": sha256_file(trace),
            "ticks": counts, "elapsed_range_s": elapsed, "hold_onsets_s": stops,
            "mean_guarded_target_mps": round(float(np.mean(speeds)), 4) if speeds else None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    manifests = (DEVELOPMENT / "report.json", PUBLISHED / "results.json")
    development = [(DEVELOPMENT, r) for r in json.loads(manifests[0].read_bytes())["trials"]
                   if r["arm"] == "operational" and r["mission"] in
                   ("replicate-head_on", "dev-passage-east", "dev-passage-west")]
    closed = [(PUBLISHED, r) for r in json.loads(manifests[1].read_bytes())["rows"] if
              r["mission"] == "replicate-head_on" and r["arm"] == "operational" and r["outcome"] == "timeout"]
    if len(development) != 9 or len(closed) != 24:
        raise ValueError("requires the closed nine development runs and 24 published head-on timeouts")
    _, code = load_controller(REVISION, with_guidance=True)
    with ProcessPoolExecutor(max_workers=2) as pool:
        rows = list(pool.map(replay, development + closed))
    result = {"scope": "First 60 seconds at archived poses. Selected paths and seed7 targets precede the "
                       "final shield. Physical outcomes belong to the recorded controller.",
              "candidate": code, "source_indexes": {str(p.relative_to(ROOT)): sha256_file(p) for p in manifests},
              "development": rows[:len(development)], "closed_replication": rows[len(development):]}
    args.out.write_text(json.dumps(result, indent=2, sort_keys=True, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
