"""Recheck the two frozen passing controllers on 147 closed recordings.

Install rosbags 0.10.11 and the project dependencies, then run from the repository root:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_straight_passing.py --out replay.jsonl
Pass --archive-root when the original .cowork archives are in a separate checkout.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import cache
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np

from replay_forklift_replan import CORE, ROOT, frames, frozen_modules, sha256_file
from replay_headon_aisle import PREFIX, advance
from replay_moving_pass import in_map, in_odom
from verify_headon_passage import read

RECEIPT = ROOT / "experiments/m6/straight-passing-replay.json"
RECEIPT_SHA256 = "09a2548b12ef8d8ba0be458b98915c87406ea6d139ab232f7fd38f942a12e743"
WITNESS = ROOT / "experiments/m6/straight-passing-witness.json"
WITNESS_SHA256 = "f750d17d060a0ad774e7909cc0ce0421dc73027ddc7a3967ee403a9b44252750"
BASELINE = "ee91d19a8eaf4a87e26ae4fba95b3e3bf0279dfb"
CANDIDATE = "e6230fa7201e042bc72c6aea74ad369c345c2bb5"
CANDIDATE_CORE = "fdea7030147c5a81f5a7afb133c4d3eec0c0ee6b"


@cache
def controllers():
    # The temporary commit and its published cherry-pick have identical core trees.
    revisions = [CANDIDATE]
    if subprocess.run(["git", "cat-file", "-e", CANDIDATE + "^{commit}"], cwd=ROOT,
                      capture_output=True).returncode:
        revisions = subprocess.check_output(["git", "log", "--all", "--format=%H", "--",
                                             CORE + "/route_guidance.py"], cwd=ROOT, text=True).splitlines()
    for revision in revisions:
        tree = subprocess.run(["git", "rev-parse", "--verify", f"{revision}:{CORE}"], cwd=ROOT,
                              capture_output=True, text=True)
        if tree.returncode == 0 and tree.stdout.strip() == CANDIDATE_CORE:
            return [frozen_modules(v, with_guidance=True)[0][PREFIX + "route_guidance"].RouteGuidance
                    for v in (BASELINE, revision)]
    raise ValueError("the recorded candidate core tree is unavailable")


def inputs(root, receipt):
    indexes = {}
    for name, expected in receipt["index_sha256"].items():
        if sha256_file(root / name) != expected:
            raise ValueError(f"native index mismatch: {name}")
        index = read(root / name)
        records = index["rows"] if "rows" in index else index["trials"]
        indexes[name] = {r.get("directory") or r["mission"]: r for r in records}
    for recorded in receipt["rows"]:
        folder = Path(recorded["folder"])
        index = recorded["index"]
        row = indexes[index][folder.name]
        if (Path(index).parent != folder.parent or row["arm"] != "operational"
                or row["run_id"] != recorded["run_id"] or row["outcome"] != recorded["outcome"]):
            raise ValueError(f"unexpected source row: {folder}")
        yield root / folder, row, recorded


def replay(task):
    directory, row, recorded = task
    run = read(directory / "run.json")
    hashes = {name: sha256_file(directory / name) for name in
              ("run.json", "actor.jsonl", "episodes.events.jsonl", "replay.jsonl")}
    hashes["bag"] = {p.name: sha256_file(p) for p in (directory / "bag").iterdir() if p.is_file()}
    if (hashes != recorded["sha256"] or hashes["bag"] != row["bag_sha256"]
            or any(hashes[file] != row[key] for file, key in
                   (("run.json", "run_sha256"), ("actor.jsonl", "actor_sha256"),
                    ("episodes.events.jsonl", "events_sha256")))
            or run["run_id"] != row["run_id"] or run["autonomy_commit"] != recorded["recorded_revision"]):
        raise ValueError(f"raw recording or acquisition differs: {directory}")

    guides = [controller() for controller in controllers()]
    registrations = [[], []]
    previous_registration = [None, None]
    prior = None
    changed = []
    compared = 0
    for frame in frames(directory, run, 0., 28., include_retained=True, include_warmup=True, raw_beams=True):
        if prior is None and guides[0].straight_corridor(frame.path, frame.goal):
            prior = in_map(frame.path, frame)
        corridor = in_odom(prior, frame) if prior is not None else None
        before, after = [advance(guide, frame, corridor) for guide in guides]
        for i, guide in enumerate(guides):
            track = guide.oncoming
            label = (track.track_id, round(float(track.offset), 3)) if track.track_id is not None else None
            if label is not None and label != previous_registration[i]:
                registrations[i].append([round(frame.elapsed, 3), *label])
            previous_registration[i] = label
        if before is None or after is None:
            continue
        compared += 1
        if not np.allclose(before, after, atol=.0002, rtol=0):
            changed.append([round(frame.elapsed, 3), *map(float, before), *map(float, after)])

    result = {"folder": recorded["folder"], "outcome": row["outcome"], "registrations": registrations,
              "changed": len(changed), "n": compared, "first": changed[:1], "last": changed[-1:]}
    if any(value != recorded[key] for key, value in result.items()):
        raise ValueError(f"controller replay differs: {directory}")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", default=ROOT, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--workers", default=2, type=int)
    args = parser.parse_args()
    if sha256_file(RECEIPT) != RECEIPT_SHA256 or sha256_file(WITNESS) != WITNESS_SHA256:
        raise ValueError("the fixed receipt or motion witness differs")
    receipt = read(RECEIPT)
    by_folder = {r["folder"]: r for r in receipt["rows"]}
    witness = read(WITNESS)
    if (len(by_folder) != 147 or receipt["candidate_sha"] != CANDIDATE or receipt["baseline_sha"] != BASELINE
            or witness["receipt_sha256"] != RECEIPT_SHA256
            or any(r["source_sha256"] != by_folder[r["folder"]]["sha256"] for r in witness["witnesses"])):
        raise ValueError("the receipts disagree about their original recordings")
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = pool.map(replay, inputs(args.archive_root.resolve(), receipt))
        raw = "".join(json.dumps(result) + "\n" for result in results).encode()
    if hashlib.sha256(raw).hexdigest() != receipt["final_jsonl_sha256"]:
        raise ValueError("the complete replay differs from the recorded JSONL")
    with args.out.open("xb") as output:
        output.write(raw)


if __name__ == "__main__":
    main()
