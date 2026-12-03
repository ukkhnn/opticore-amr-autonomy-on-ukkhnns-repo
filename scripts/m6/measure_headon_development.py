"""Measure native Gazebo head-on episodes from three completed development reports.

With rosbags 0.10.11 installed, run from the repository root:
PYTHONPATH=packages/amr_lite:integrations/ros2/amr_learned_planner python scripts/m6/measure_headon_development.py --out NEW.json
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from rosbags.typesys import Stores, get_typestore

from audit_hybrid_commands import signals
from diagnose_confirmation_motion import measure, physical_track
from forklift_distance_budget import first_crossing
from replay_forklift_replan import ROOT, sha256_file

STATIONS = (5, 8, 15, 30)


def overlap(times, begin, end):
    return np.maximum(0., np.minimum(times[1:], end) - np.maximum(times[:-1], begin))


def held_seconds(rows, start, end, fields):
    rows = sorted(rows, key=lambda row: row["stamp"])
    times = np.array([row["stamp"] for row in rows])
    durations = overlap(times, start, end)
    if abs(durations.sum() - (end - start)) > 1e-6 or max(np.diff(times)[durations > 0]) > .25:
        raise ValueError("incomplete or stale command reporting through the measured interval")
    answer = {}
    for field in fields:
        totals = {}
        for row, dt in zip(rows, durations):
            if dt > 0.:
                value = row[field]
                if field == "faults" and not value:
                    continue
                key = "+".join(value) if field == "faults" else str(value or "unreported")
                totals[key] = totals.get(key, 0.) + dt
        answer[field + "_s"] = {key: round(dt, 3) for key, dt in sorted(totals.items())}
    return answer


def trial(directory, row, run, store):
    with (directory / "episodes.csv").open() as stream:
        episode, = csv.DictReader(stream)
    original = measure(directory, row, store)  # Checks bag, run, actor hashes and terminal physical distance.
    if not original["command_prefix_match"] or episode["collision_known"] != "1":
        raise ValueError(f"unverified physical commands or contact coverage in {directory}")
    start, end = float(episode["started"]), float(episode["ended"])
    trace = physical_track(directory, store)
    stamps = np.r_[start, trace[(start < trace[:, 0]) & (trace[:, 0] < end), 0], end]
    poses = np.column_stack([np.interp(stamps, trace[:, 0], trace[:, k]) for k in (1, 2)])
    elapsed = stamps - start
    axis = np.subtract(run["goal"], run["start"])
    axis /= np.linalg.norm(axis)
    progress = (poses - run["start"]) @ axis
    speeds = np.linalg.norm(np.diff(poses, axis=0), axis=1) / np.diff(stamps)
    times = [first_crossing(-progress, -station, elapsed) for station in STATIONS]
    if times[2] != original["time_to_15m_progress"]:
        raise ValueError("inconsistent physical crossing calculation")
    section = None
    if times[0] is not None:
        begin, finish = start + times[0], end if times[2] is None else start + times[2]
        dt = overlap(stamps, begin, finish)
        data = signals(directory / "bag", row["bag_sha256"])
        health = held_seconds(data["learned_planner/health"], begin, finish, ("navigation_mode", "shield_mode", "faults"))
        arbiter = sorted(data["cmd_arbiter/state"], key=lambda state: state["stamp"])
        cmd_time = np.array([s["stamp"] for s in arbiter])
        authority = held_seconds(arbiter, begin, finish, ("state",))["state_s"]
        v = np.array([abs(s["command"][0]) for s in arbiter])
        cmd_dt = overlap(cmd_time, begin, finish)
        section = {"end": "15m" if times[2] is not None else "episode_end", "duration_s": round(finish-begin, 3),
                   "physical_travel_m": round(float(speeds @ dt), 3),
                   "physical_stopped_s": round(float(dt[speeds < .03].sum()), 3),
                   "physical_slow_moving_s": round(float(dt[(.03 <= speeds) & (speeds < .30)].sum()), 3),
                   "final_forward_command_below_0p03_s": round(float(cmd_dt[v[:-1] < .03].sum()), 3),
                   "arbiter_state_s": authority, **health}
    hashes = {name: sha256_file(directory / name) for name in ("run.json", "episodes.csv", "actor.jsonl", "episodes.events.jsonl")}
    if hashes["episodes.events.jsonl"] != row["events_sha256"]:
        raise ValueError(f"contact event hash differs from development report in {directory}")
    with (directory / "episodes.events.jsonl").open() as stream:
        contacts = [e for line in stream if (e := json.loads(line))["kind"] in {"initial_contact", "contact"}]
    if not contacts or any(e["source"] != "gazebo_contacts" or e["run_id"] != row["run_id"] for e in contacts):
        raise ValueError("missing Gazebo contact source or wrong episode")
    return {"mission": run["id"], "repeat": row["repeat"], "directory": directory.name, "run_id": run["run_id"],
            "raw_sha256": {**hashes, "bag": row["bag_sha256"]}, "termination": row["detail"],
            "elapsed_s": round(original["elapsed"], 3), "goal_error_m": round(original["distance"], 4),
            "nearest_actor_centres_m": round(original["nearest_actor"], 4),
            "contact_samples": len(contacts), "active_contacts": sum(bool(e["collision"]) for e in contacts),
            "max_contact_events": max(e["collision_events"] for e in contacts),
            "first_station_elapsed_s": [round(t, 3) if t is not None else None for t in times],
            "from_5m": section}


def group(session, expected, store):
    directory = ROOT / ".cowork/m5" / session / "output/study/development"
    index = directory / "report.json"
    report = json.loads(index.read_text())
    rows = [r for r in report["trials"] if r["arm"] == "operational" and (r["mission"], r["repeat"]) in expected]
    if (report["verdict"] != "development_only" or report["source_overrides"]
            or sorted((r["mission"], r["repeat"]) for r in rows) != sorted(expected)):
        raise ValueError(f"development report is incomplete or has source overrides in {directory}")
    result, geometry = [], {}
    for r in sorted(rows, key=lambda r: (r["mission"], r["repeat"])):
        source = directory / r.get("directory", r["mission"])
        run = json.loads((source / "run.json").read_text())
        layout = {key: run[key] for key in ("start", "goal", "actor")}
        if run["autonomy_commit"] != report["autonomy_revision"] or layout != geometry.setdefault(r["mission"], layout):
            raise ValueError(f"mixed controller revisions or mission geometries in {directory}")
        result.append(trial(source, r, run, store))
    return {"directory": str(directory.relative_to(ROOT)), "report_sha256": sha256_file(index),
            "acquisition_revision": report["autonomy_revision"], "geometry": geometry, "trials": result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    store = get_typestore(Stores.ROS2_HUMBLE)
    repeats = [("confirm-head_on", i) for i in range(4)]
    baseline = group("live-qqRzxJON", repeats, store)
    candidate = group("live-aCvuNfmb", repeats, store)
    if candidate["geometry"] != baseline["geometry"]:
        raise ValueError("paired straight approaches have different mission geometry")
    oblique = group("live-j5CNjldf", [("dev-oncoming-north", 0), ("dev-oncoming-south", 0)], store)
    report = {"scope": "Native Gazebo development runs. The straight comparison repeats the same published mission. "
                       "The oblique approaches use separate development geometry and runtime.",
              "method": "Interpolate ground-truth progress along the recorded start–goal axis. Report elapsed time at "
                        "the first crossing of each station. Between 5 and 15 m use travelled distance and each "
                        "ground-truth sample interval's speed magnitude: stopped below 0.03 m/s, slow from 0.03 to "
                        "below 0.30 m/s. Integrate recorded health and final arbiter states until their next "
                        "timestamps. Nearest actor distance pairs observed Gazebo centres at actor timestamps. "
                        "Count active Gazebo contact samples and the maximum cumulative counter.",
              "first_stations_m": STATIONS, "straight_baseline": baseline, "straight_candidate": candidate,
              "oblique_development": oblique}
    with args.out.open("x") as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
