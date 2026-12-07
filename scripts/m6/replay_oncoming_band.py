"""Replay 604be73 and 689d234 on 24 completed development runs.

With the original archives, rosbags 0.10.11 and the project dependencies installed:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_oncoming_band.py --out NEW.json
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import cache
import hashlib
from itertools import islice
import json
from pathlib import Path

import numpy as np

from replay_forklift_replan import ROOT, frames, frozen_modules, sha256_file
from replay_headon_aisle import PREFIX, advance
from replay_localization import MAP_IN_WORLD
from replay_moving_pass import in_map, in_odom
from verify_headon_passage import read

VERSIONS = ("604be73d9f195cd827c9db429c4da5a5429c6651", "689d234228f4149276d3b4c783b11247c5c6b145")
SESSIONS = (
    ("live-OjRTgO8O", 3, "44695ac83947fa35d5ac0255a62dee13de04d718114621c2de2bae04d8d0d80e"),
    ("live-Mu1OdnFP", 3, "2a886aa448228f6fdba03ccb99639d1e5139949ab2620c6a8fcd96888f728b80"),
    ("live-GEleW2EH", 2, "e55a3d1e25708642d3036ab7d38b861816d99da388586874ad33e9329e76e4f9"),
)
MANIFESTS = ("experiments/m6/replication/missions.json", "experiments/m6/headon-passage-development-missions.json")
ROUTES = ("replicate-head_on", "dev-passage-east", "dev-passage-west")


@cache
def controllers():
    return [frozen_modules(version, with_guidance=True)[0][PREFIX + "route_guidance"].RouteGuidance
            for version in VERSIONS]


def inputs(archive_root=ROOT):
    manifest_hashes = {name: sha256_file(ROOT / name) for name in MANIFESTS}
    sessions, tasks = [], []
    for name, repeats, expected in SESSIONS:
        index = Path(".cowork/m5") / name / "output/study/development/report.json"
        report = read(archive_root / index)
        rows = [row for row in report["trials"] if row["repeat"] < repeats]
        schedule = [(mission, rep) for rep in range(repeats) for mission in ROUTES]
        # The last session was still collecting repeat 02 when these 24 runs were selected.
        # Pin the original header and selected rows so appended trials do not change the evidence.
        view = {k: v for k, v in report.items() if k not in ("verdict", "trials")}
        raw = json.dumps({**view, "trials": rows}, sort_keys=True, separators=(",", ":")).encode()
        if (hashlib.sha256(raw).hexdigest() != expected or report["source_overrides"]
                or [(r["mission"], r["repeat"]) for r in rows] != schedule
                or [report["retired_manifest_sha256"], report["variant_manifest_sha256"]] != [manifest_hashes[name] for name in MANIFESTS]):
            raise ValueError(f"development index or manifest mismatch in {index}")
        sessions.append({"index": str(index), "acquisition": report["autonomy_revision"], "selected_index_sha256": expected})
        for row in rows:
            manifest = MANIFESTS[0] if row["mission"] == ROUTES[0] else MANIFESTS[1]
            tasks.append((archive_root / index.parent / row["directory"], row, report["autonomy_revision"], manifest_hashes[manifest]))
    return sessions, tasks, manifest_hashes


def replay(task):
    directory, row, acquisition, manifest = task
    run = read(directory / "run.json")
    bag = {p.name: sha256_file(p) for p in (directory / "bag").iterdir() if p.is_file()}
    if (bag != row["bag_sha256"] or run["run_id"] != row["run_id"] or run["autonomy_commit"] != acquisition
            or run["id"] != row["mission"] or run["manifest_sha256"] != manifest or row["arm"] != "operational"
            or any(sha256_file(directory / name) != row[key] for name, key in
                   (("run.json", "run_sha256"), ("actor.jsonl", "actor_sha256"), ("episodes.events.jsonl", "events_sha256")))):
        raise ValueError(f"native identity or raw acquisition hash mismatch in {directory}")
    with (directory / "actor.jsonl").open() as stream:
        actor = np.array(sorted((run["goal_stamp"] + v["elapsed"], *v["world_xy"]) for line in stream
                                if (v := json.loads(line))["action"] == "observed"))
    actor[:, 1:] -= MAP_IN_WORLD[:2]

    guides = [controller() for controller in controllers()]
    previous_map = None
    ticks = 0
    observations = [[], []]
    changes, band = [], []
    for f in frames(directory, run, 0., min(30., row["elapsed_s"]), raw_beams=True,
                    include_retained=True, include_warmup=True):
        if previous_map is None and guides[0].straight_corridor(f.path, f.goal):
            previous_map = in_map(f.path, f)
        prior = in_odom(previous_map, f) if previous_map is not None else None
        before, after = [advance(guide, f, prior) for guide in guides]
        for guide, history in zip(guides, observations):
            active = guide.oncoming
            if active.track_id is None:
                continue
            offset = round(float(active.offset), 4)
            if history and history[-1][1:3] == [active.track_id, offset]:
                continue
            track = next(v for v in active.tracker.tracks if v.track_id == active.track_id)
            k = int(np.argmin(np.abs(actor[:, 0] - track.last_seen)))
            if abs(actor[k, 0] - track.last_seen) > .15:
                raise ValueError(f"missing contemporaneous physical actor at {directory} {f.elapsed}")
            error = np.linalg.norm(in_map([track.x, track.y], f) - actor[k, 1:])
            history.append([round(f.elapsed, 3), active.track_id, offset, round(float(error), 4)])
        if (before is None) != (after is None):
            raise ValueError(f"controller input availability differs at {directory} {f.elapsed}")
        if before is None:
            continue
        ticks += 1
        if np.max(np.abs(np.subtract(before, after))) <= .0002:
            continue
        changes.append((round(f.elapsed, 3), f.recorded_mode, guides[0].mode, guides[1].mode))
        guard = guides[1].oncoming.band
        if guard.holding and not guard.finished and guides[1].mode == "YIELD":
            if tuple(after) != (0., 0.):
                raise ValueError("braking hold issued a nonzero target")
            band.append(round(f.elapsed, 3))

    result = {"directory": directory.name, "run_id": row["run_id"], "native": row["detail"],
              "run_sha256": row["run_sha256"], "bag_sha256": bag, "trace_sha256": sha256_file(directory / "replay.jsonl"),
              "compared_ticks": ticks, "changed_ticks": len(changes), "tracks_604": observations[0]}
    if observations[1] != observations[0]:
        result["tracks_689"] = observations[1]
    if changes:
        result["first_last_change"] = [changes[0], changes[-1]]
        result["mode_changes"] = dict(Counter(f"{old} to {new}" for _, _, old, new in changes))
    if band:
        result["band_hold"] = {"changed_ticks": len(band), "first_last_elapsed_s": [band[0], band[-1]]}
    return result


def counts(rows):
    return {"runs": len(rows), "compared_ticks": sum(v["compared_ticks"] for v in rows),
            "changed_ticks": sum(v["changed_ticks"] for v in rows)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    sessions, tasks, manifests = inputs()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        trials = pool.map(replay, tasks)
        for session, (_, repeats, _) in zip(sessions, SESSIONS):
            session["trials"] = list(islice(trials, repeats * len(ROUTES)))
    all_rows = [r for s in sessions for r in s["trials"]]
    arrivals = [r for r in all_rows if r["native"] == "ARRIVED"]
    last = sessions[-1]["trials"][-1]
    if last["directory"] != "dev-passage-west-01" or last["native"] != "ARRIVED":
        raise ValueError("missing final indexed arrival")
    result = {"baseline": VERSIONS[0], "candidate": VERSIONS[1],
              "method": "From mission start through 30 s or native termination, replay both controllers on the same "
                        "acquisition-stamped pose, A*, raw LiDAR and recorded learned proposal. Compare pre-shield "
                        "targets at absolute tolerance 0.0002. Native outcomes describe the original recordings.",
              "fields": {"tracks": "Rows give elapsed seconds, scan track ID, signed route-relative offset in metres "
                                   "(positive left) and centre error in metres against the nearest recorded actor sample "
                                   "at track observation time using the public map TF. Absent tracks_689 equals tracks_604.",
                         "first_last_change": "Elapsed seconds, native mode, 604 mode and 689 mode.",
                         "selected_index_sha256": "Canonical JSON of the acquisition header and selected ordered rows, "
                                                  "sorted keys, compact separators, excluding verdict."},
              "manifest_sha256": manifests, "all": counts(all_rows), "first_23_runs": counts(all_rows[:-1]),
              "arrivals_in_first_23_runs": counts(arrivals[:-1]),
              "additional_arrival": counts([last]), "all_arrivals": counts(arrivals), "sessions": sessions}
    with args.out.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
