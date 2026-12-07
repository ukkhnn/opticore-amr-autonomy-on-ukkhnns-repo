"""Reproduce the downstream motion check on the 55 retired fifth-study and 24 development runs.

Install rosbags 0.10.11 and the project dependencies, then run from the repository root:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/replay_downstream_crossing.py --out NEW.json
Use --archive-root for a separate repository directory containing the original .cowork archives.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import cache
import json
from pathlib import Path
import subprocess

import numpy as np

from replay_forklift_replan import CORE, ROOT, frames, frozen_modules, sha256_file
from replay_headon_aisle import PREFIX, advance
from replay_moving_pass import in_map, in_odom
from replay_oncoming_band import inputs as development_inputs
from verify_headon_passage import read

BASELINE = "e2f8ff885f052e7e589adace5d64fa70be8c8843"
CANDIDATE = "e5b38b5440c78a407f06b5f5c97ec8d5d665a26c"
INTEGRATED_CANDIDATE = "ee91d19a8eaf4a87e26ae4fba95b3e3bf0279dfb"
CANDIDATE_CORE = "fb9616b854fcba4375779d0c86b3c27aa58980af"
PRIMARY_INDEX_SHA256 = "d192564ddd53020958818e68f28cd71c9623743bb9e100616c98116c897b5b69"
TOLERANCE = 0.0002
SCOPE = ("First 28 seconds at fixed recorded filtered poses, angular motion, A* and raw LiDAR. "
         "Uses the recorded actor proposal; compares the guarded target before the final shield. "
         "Archived physical outcomes do not estimate candidate outcomes.")


@cache
def controllers():
    # The integrated cherry-pick is reachable on the published branch. Both core trees are identical.
    for candidate in (INTEGRATED_CANDIDATE, CANDIDATE):
        tree = subprocess.run(["git", "rev-parse", "--verify", f"{candidate}:{CORE}"], cwd=ROOT,
                              capture_output=True, text=True)
        if tree.returncode == 0 and tree.stdout.strip() == CANDIDATE_CORE:
            break
    else:
        raise ValueError("the recorded candidate core tree is unavailable")
    return [frozen_modules(revision, with_guidance=True)[0][PREFIX + "route_guidance"].RouteGuidance
            for revision in (BASELINE, candidate)]


def inputs(archive_root):
    primary = archive_root / ".cowork/m6/worldchecked/primary"
    index = primary / "results.json"
    if sha256_file(index) != PRIMARY_INDEX_SHA256:
        raise ValueError(f"fifth-study native index changed: {index}")
    retired = [row for row in read(index)["rows"]
               if row["mission"] == "worldchecked-head_on-2" and row["arm"] == "operational"]
    _, development, _ = development_inputs(archive_root)
    if len(retired) != 55 or len(development) != 24:
        raise ValueError("unexpected retired or development roster")
    return [(primary / row["directory"], row, archive_root) for row in retired] + [
        (directory, row, archive_root) for directory, row, _, _ in development]


def replay(task):
    directory, row, archive_root = task
    run = read(directory / "run.json")
    bag = {p.name: sha256_file(p) for p in (directory / "bag").iterdir() if p.is_file()}
    if (sha256_file(directory / "run.json") != row["run_sha256"] or run["run_id"] != row["run_id"]
            or bag != row["bag_sha256"]):
        raise ValueError(f"run identity or bag bytes differ from the native index: {directory}")

    baseline, candidate = (controller() for controller in controllers())
    previous = None
    registrations = [None, None]
    compared = matches = changed = 0
    for f in frames(directory, run, 0., 28., include_retained=True, include_warmup=True, raw_beams=True):
        if previous is None and baseline.straight_corridor(f.path, f.goal):
            previous = in_map(f.path, f)
        corridor = in_odom(previous, f) if previous is not None else None
        before = advance(baseline, f, corridor)
        after = advance(candidate, f, corridor)
        for i, guide in enumerate((baseline, candidate)):
            oncoming = guide.oncoming
            if registrations[i] is None and oncoming.track_id is not None and oncoming.offset < 0:
                registrations[i] = [round(f.elapsed, 3), round(float(oncoming.offset), 3)]
        if before is None or after is None:
            continue
        compared += 1
        matches += bool(np.allclose(before, f.measured_target, atol=TOLERANCE, rtol=0))
        changed += not np.allclose(before, after, atol=TOLERANCE, rtol=0)

    return {"source": str(directory.relative_to(archive_root)), "run_sha256": row["run_sha256"],
            "bag_sha256": row["bag_sha256"], "trace_sha256": sha256_file(directory / "replay.jsonl"),
            "source_revision": run["autonomy_commit"], "recorded_outcome": row["outcome"],
            "compared_targets": compared, "baseline_matches_recording": matches, "changed_targets": changed,
            "baseline_first_negative_registration": registrations[0],
            "candidate_first_negative_registration": registrations[1]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive-root", type=Path, default=ROOT)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=2)
    args = parser.parse_args()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(replay, inputs(args.archive_root.resolve())))
    result = {"baseline": BASELINE, "candidate": CANDIDATE, "scope": SCOPE,
              "comparison_tolerance": TOLERANCE, "rows": rows}
    args.out.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
