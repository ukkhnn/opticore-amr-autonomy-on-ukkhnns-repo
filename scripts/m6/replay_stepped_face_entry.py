"""Replay the first six seconds of forklift recognition on released and development inputs."""
import argparse
import json
from pathlib import Path

import numpy as np

from replay_crossing_exit import PRIMARY, PUBLISHED
from replay_forklift_replan import ROOT, frames, load_controller, sha256_file


def adjacent_returns(points):
    """Describe adjacent split faces in the robot frame on the two failing approaches."""
    groups = np.split(points, np.flatnonzero(np.linalg.norm(np.diff(points, axis=0), axis=1) > .28) + 1)
    for first, second in zip(groups, groups[1:]):
        if min(len(first), len(second)) < 8:
            continue
        joined = np.vstack((first, second))
        x, y = joined.T
        step = np.abs(second[0] - first[-1])
        if (1.6 < x.min() < 7.4 and np.ptp(x) <= .65 and y.min() < -.38 and y.max() > .38
                and step[0] <= .45 and step[1] <= .12
                and not any(g[:, 1].min() < -.38 and g[:, 1].max() > .38 for g in (first, second))):
            return {"returns": [len(first), len(second)], "endpoint_delta_xy_m": np.round(step, 3).tolist(),
                    "lateral_extents_m": [[round(float(g[:, 1].min()), 3), round(float(g[:, 1].max()), 3)]
                                          for g in (first, second)]}
    return None


def compare(directory, row, controllers, witness):
    run = json.loads((directory / "run.json").read_text())
    if (run["run_id"] != row["run_id"] or sha256_file(directory / "run.json") != row["run_sha256"]
            or any(sha256_file(directory / "bag" / name) != digest for name, digest in row["bag_sha256"].items())):
        raise ValueError(f"recorded input hashes differ in {directory}")
    detours = [cls() for cls in controllers]
    first = [None, None]
    seam = None
    for f in frames(directory, run, begin=0., end=120., include_retained=True, raw_beams=True, include_warmup=True):
        if f.elapsed > 6.:
            break
        for i, detour in enumerate(detours):
            if first[i] is not None:
                continue
            detour.select(f.now, f.robot, f.path, f.goal, f.points, f.coverage, not f.retained,
                          path_revision=f.revision, scan_stamp=f.scan_stamp)
            if detour.origin is not None:
                first[i] = {"elapsed_s": round(f.elapsed, 3), "astar_revision": f.revision,
                            "front_m": round(detour.front, 3), "offset_m": round(detour.offset, 3)}
        if witness and seam is None and detours[0].last_face is None and detours[1].last_face is not None:
            measured = adjacent_returns(f.points)
            if measured:
                seam = {"elapsed_s": round(f.elapsed, 3), "astar_revision": f.revision, **measured}
        if all(first):
            break
    result = {"directory": directory.name, "input_trace_sha256": sha256_file(directory / "replay.jsonl"),
              "baseline_first": first[0], "candidate_first": first[1]}
    if witness:
        if not seam or first[0] or not first[1]:
            raise ValueError(f"missing split-face witness in {directory}")
        result["split_face_in_robot_frame"] = seam
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    old, baseline = load_controller("c53d616")
    new, candidate = load_controller("067fdd8")
    surveys = []
    for session in ("live-aCvuNfmb", "live-UP3DUPdB"):
        base = ROOT / ".cowork/m5" / session / "output/study/development"
        report = base / "report.json"
        surveys.append((session, base, report, json.loads(report.read_text())["trials"]))
    released = [row for row in json.loads(PUBLISHED.read_text())["rows"]
                if row["arm"] == "operational" and row["mission"] == "confirm-crossing"]
    if sorted(row["repeat"] for row in released) != list(range(48)):
        raise ValueError("expected all 48 previously published crossing repeats")
    surveys.append(("published_crossing", PRIMARY, PUBLISHED, released))
    results = []
    for label, base, manifest, trials in surveys:
        rows = []
        for row in trials:
            directory = base / row.get("directory", row["mission"])
            witness = ((label == "live-aCvuNfmb" and directory.name == "confirm-crossing-03")
                       or (label == "published_crossing" and row["repeat"] == 30))
            rows.append(compare(directory, row, (old, new), witness))
        results.append({"cohort": label, "manifest_sha256": sha256_file(manifest), "rows": rows})
    report = {"scope": "First acquisition within six seconds of the goal on frozen recorded poses, EKF-aligned raw "
                       "beams and original A* revisions. The recorded retained-corridor flag inhibits entry. A null "
                       "first acquisition means the controller did not select a wide bypass in this window. Later "
                       "motion and goal outcomes require closed-loop verification.",
              "baseline": baseline, "candidate": candidate, "cohorts": results}
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
