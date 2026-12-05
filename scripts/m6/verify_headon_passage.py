"""Measure a robot's lateral passage of an oncoming actor from closed Gazebo bags."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np


class IncompleteTrack(ValueError):
    """The signed encounter or terminal speed cannot be reconstructed."""


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    checksum = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(chunk)
    return checksum.hexdigest()


def positions(series, stamps):
    if stamps[0] < series[0, 0] - 1e-7 or stamps[-1] > series[-1, 0] + 1e-7:
        raise IncompleteTrack("position interpolation would extrapolate")
    return np.column_stack([np.interp(stamps, series[:, 0], x) for x in series[:, 1:].T])


def checked_track(series, begin, end):
    times = series[:, 0]
    if (not np.isfinite(series).all() or np.any(np.diff(times) <= 0)
            or begin < times[0] - 1e-7 or end > times[-1] + 1e-7):
        raise IncompleteTrack("missing physical track coverage")
    overlaps = (times[:-1] < end) & (begin < times[1:])
    if np.any(np.diff(times)[overlaps] > .25):
        raise IncompleteTrack("gap in physical track")


def measure_passage(robot, actor, start_xy, goal_xy, size, begin, end, contact):
    # The actor recorder starts at the first post-goal contact sample. Use the
    # observed common interval, but keep the robot's actual initial position
    # as the lateral reference. No nominal actor waypoint is used as a pose.
    if len(robot) < 2 or len(actor) < 2 or not begin < end:
        raise IncompleteTrack("insufficient physical track coverage")
    observed_from = max(begin, actor[0, 0])
    observed_until = min(end, actor[-1, 0])
    if (observed_from - begin > .25 or end - observed_until > .25
            or observed_from >= observed_until):
        raise IncompleteTrack("actor observations do not span the encounter")
    checked_track(robot, begin, end)
    checked_track(actor, observed_from, observed_until)
    times = np.unique(np.r_[observed_from, robot[:, 0], actor[:, 0], observed_until])
    times = times[(observed_from <= times) & (times <= observed_until)]
    robot_xy = positions(robot, times)
    actor_xy = positions(actor, times)
    axis = np.subtract(goal_xy, start_xy, dtype=float)
    length = np.linalg.norm(axis)
    if not length > 0:
        raise ValueError("invalid mission axis")
    axis /= length
    normal = np.array([-axis[1], axis[0]])
    gap = (actor_xy - robot_xy) @ axis
    if gap[0] < 1.:
        raise IncompleteTrack("actor was not observed ahead of the robot")
    differences = actor_xy - robot_xy
    # Minimise separation on each interval of the piecewise-linear tracks.
    steps = np.diff(differences, axis=0)
    fractions = np.clip(-np.sum(differences[:-1] * steps, axis=1) /
                        np.maximum(1e-20, np.sum(steps ** 2, axis=1)), 0., 1.)
    closest = np.linalg.norm(differences[:-1] + fractions[:, None] * steps, axis=1).min()
    need = math.hypot(.30, .24) + math.hypot(*size[:2]) / 2 + .05
    result = {"minimum_centre_distance_m": round(float(closest), 4),
              "required_lateral_separation_m": round(need, 4), "abeam_elapsed_s": None,
              "actor_approach_speed_mps": None, "robot_side_displacement_m": None,
              "signed_lateral_separation_m": None, "forward_clearance_after_abeam_m": None,
              "moving_lateral_pass": False}
    crossings = np.flatnonzero((gap[:-1] > 0.) & (gap[1:] <= 0.))
    if not len(crossings):
        return result
    i = crossings[0]
    when = times[i] + (times[i + 1] - times[i]) * gap[i] / (gap[i] - gap[i + 1])
    if when - .5 < observed_from:
        raise IncompleteTrack("insufficient approach-speed history")
    r0, alongside = positions(robot, [begin, when])
    earlier, obstacle = positions(actor, [when - .5, when])
    separation = float((alongside - obstacle) @ normal)
    shift = float((alongside - r0) @ normal) * np.sign(separation)
    speed = float((earlier - obstacle) @ axis / .5)
    # Use terminal ground truth even if the final actor sample precedes it.
    after = robot[robot[:, 0] > when]
    subsequent = np.vstack((alongside, after[after[:, 0] < end, 1:], positions(robot, [end])))
    cleared = float(np.max((subsequent - alongside) @ axis))
    result.update(abeam_elapsed_s=round(float(when - begin), 4),
                  actor_approach_speed_mps=round(speed, 4), robot_side_displacement_m=round(float(shift), 4),
                  signed_lateral_separation_m=round(separation, 4), forward_clearance_after_abeam_m=round(cleared, 4),
                  moving_lateral_pass=bool(not contact and speed >= .10 and shift >= .45
                                           and abs(separation) >= need and cleared >= 1.))
    return result


def measure_row(directory, row, manifest_hash, store):
    from diagnose_confirmation_motion import physical_track
    from replay_localization import MAP_IN_WORLD

    run = read(directory / "run.json")
    with (directory / "episodes.csv").open(newline="") as stream:
        episode, = csv.DictReader(stream)
    if not (run["run_id"] == episode["run_id"] == row["run_id"] and run["id"] == row["mission"]
            and run["family"] == "head_on" and run["manifest_sha256"] == manifest_hash
            and episode["termination_reason"] == row["detail"] and episode["collision_known"] == "1"
            and episode["contact_source"] == "gazebo_contacts"
            and (episode["collision"] == "1") == (row["outcome"] == "collision")):
        raise ValueError("identity, manifest or contact recorder mismatch")
    for fname, key in (("run.json", "run_sha256"), ("actor.jsonl", "actor_sha256"),
                       ("episodes.events.jsonl", "events_sha256")):
        if digest(directory / fname) != row[key]:
            raise ValueError(f"raw hash mismatch: {directory / fname}")
    if {p.name: digest(p) for p in (directory / "bag").iterdir() if p.is_file()} != row["bag_sha256"]:
        raise ValueError(f"bag mismatch: {directory}")
    begin, end = float(episode["started"]), float(episode["ended"])
    if not math.isclose(end - begin, row["elapsed_s"], abs_tol=1e-5):
        raise ValueError("episode clock differs from the published result")
    trajectory = physical_track(directory, store)
    if len(trajectory) < 2:
        raise IncompleteTrack("insufficient recorded ground truth")
    if not math.isclose(math.dist(positions(trajectory, [end])[0], run["goal"]),
                        row["physical_goal_error_m"], abs_tol=1e-5):
        raise ValueError("physical goal distance differs from the published result")
    with (directory / "actor.jsonl").open() as stream:
        observations = {run["goal_stamp"] + e["elapsed"]: e["world_xy"]
                        for line in stream if (e := json.loads(line))["action"] == "observed"}
    if len(observations) < 2:
        raise IncompleteTrack("insufficient observed actor poses")
    actor = np.asarray(sorted((t, *xy) for t, xy in observations.items()), dtype=float)
    actor[:, 1:] -= MAP_IN_WORLD[:2]
    collision = row["outcome"] == "collision"
    measurements = measure_passage(trajectory, actor, run["start"], run["goal"], run["actor"]["size"],
                                   begin, end, collision)
    if collision:
        if end - begin < .2:
            raise IncompleteTrack("insufficient movement history before contact")
        stamps = trajectory[:, 0]
        recent = np.r_[end - .2, stamps[(end - .2 < stamps) & (stamps < end)], end]
        travel = np.linalg.norm(np.diff(positions(trajectory, recent), axis=0), axis=1).sum()
        measurements["robot_speed_before_contact_mps"] = round(float(travel / .2), 5)
        measurements["stationary_contact"] = bool(travel / .2 < .03)
    return measurements


def summarize(rows):
    counts = Counter(scheduled=len(rows))
    for row in rows:
        counts["unmeasured"] += row.get("moving_lateral_pass") is None
        counts["pass"] += bool(row.get("moving_lateral_pass"))
        counts["pass_and_arrive"] += bool(row.get("moving_lateral_pass") and row["outcome"] == "success")
        counts["arrive"] += row["outcome"] == "success"
        counts["contact"] += row["outcome"] == "collision"
        counts["stationary_contact"] += bool(row.get("stationary_contact"))
    return dict(counts)


def main():
    from rosbags.typesys import Stores, get_typestore
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--index", type=Path, required=True, help="closed native report.json or results.json")
    parser.add_argument("--manifest", type=Path, action="append", required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    missions = {}
    for manifest in args.manifest:
        for case in read(manifest)["missions"]:
            if case["family"] == "head_on":
                if case["id"] in missions:
                    raise ValueError("duplicate head-on mission")
                missions[case["id"]] = digest(manifest)
    index = read(args.index)
    rows = index["trials"] if "trials" in index else index["rows"]
    observations = []
    store = get_typestore(Stores.ROS2_HUMBLE)
    for row in rows:
        if row["mission"] not in missions:
            continue
        result = {k: row[k] for k in ("mission", "arm", "repeat", "outcome")}
        result.update(directory=row.get("directory", row["mission"]), run_id=row.get("run_id"))
        if row["outcome"] in ("collision", "success", "timeout", "arrival_outside_radius"):
            source = args.index.parent / result["directory"]
            try:
                result.update(measure_row(source, row, missions[row["mission"]], store))
            except IncompleteTrack as exc:
                result["measurement_error"] = str(exc)
        observations.append(result)
    if not observations:
        raise ValueError("no head-on trials in the supplied index and manifests")
    by_route = {}
    for mission, arm in sorted({(r["mission"], r["arm"]) for r in observations}):
        group = [r for r in observations if (r["mission"], r["arm"]) == (mission, arm)]
        by_route.setdefault(mission, {})[arm] = summarize(group)
    with args.out.open("x") as stream:
        json.dump({"index_sha256": digest(args.index), "manifest_sha256_by_mission": missions,
                   "by_route": by_route, "trials": observations}, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
