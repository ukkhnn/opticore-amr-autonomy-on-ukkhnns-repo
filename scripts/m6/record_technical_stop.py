"""Attest the closed fourth study without scoring or deserializing its dispatched goals."""
import argparse
from contextlib import closing
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiments/m6"))
from multiroute.design import jobs

REGISTRATION = "f698e321a04bbb69a659157f8a12a91d350d2e9f"
EXECUTION = "fe48bc5a65b120fa944584966024ec73813ca70f"
SESSION = "live-0Gb4mWUg"
FAILED = "multiroute-crossing-1"
CONTACT = "/amr1/m2/contacts"
GOAL = "/amr1/goal_pose"
REASON = "RuntimeError: startup deadline: awaiting fresh clear collision measurement"


def digest(path):
    checksum = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(block)
    return checksum.hexdigest()


def sha(data):
    return hashlib.sha256(data).hexdigest()


def blob(revision, name):
    return subprocess.check_output(["git", "show", f"{revision}:{name}"], cwd=ROOT)


def files(root):
    if root.is_symlink():
        raise ValueError(f"input must be the original directory: {root}")
    entries = sorted(root.rglob("*"))
    if any(p.is_symlink() or not (p.is_dir() or p.is_file()) for p in entries):
        raise ValueError(f"unexpected non-regular source in {root}")
    return {str(p.relative_to(root)): digest(p) for p in entries if p.is_file()}


def count_topic(db, topic, msgtype):
    rows = db.execute("SELECT id, type, serialization_format FROM topics WHERE name=?", (topic,)).fetchall()
    if len(rows) != 1 or rows[0][1:] != (msgtype, "cdr"):
        raise ValueError(f"missing or ambiguous topic {topic}")
    return db.execute("SELECT count(*) FROM messages WHERE topic_id=?", (rows[0][0],)).fetchone()[0]


def contact_sample(raw):
    # ROS 2 Humble std_msgs/String is a CDR encapsulation followed by a uint32
    # length, UTF-8 bytes and a NUL. Ignore trailing CDR alignment padding.
    if raw[:4] not in (b"\x00\x00\x00\x00", b"\x00\x01\x00\x00"):
        raise ValueError("unexpected ROS string encapsulation")
    length = struct.unpack_from("<I" if raw[1] else ">I", raw, 4)[0]
    if length < 2 or 8 + length > len(raw) or raw[7 + length] != 0:
        raise ValueError("truncated contact sample")
    return json.loads(raw[8:7 + length])


def failed_start(db, folder, job, evidence):
    mission, arm, repeat = job
    run = json.loads((folder / "run.json").read_bytes())
    if (run["id"] != mission or run["seed"] != repeat or run["comparison"] != {**evidence, "arm": arm}
            or run["status"] != "invalid" or "goal_stamp" in run or run["error"] != REASON
            or not folder.with_suffix(".log").read_text().rstrip().endswith(REASON)
            or (folder / "episodes.events.jsonl").stat().st_size or (folder / "episodes.csv").exists()):
        raise ValueError(f"not a verified pre-dispatch readiness failure: {folder}")
    counts = {name: count_topic(db, name, typ) for name, typ in {
        CONTACT: "std_msgs/msg/String", "/amr1/ground_truth": "nav_msgs/msg/Odometry",
        "/amr1/lidar": "sensor_msgs/msg/LaserScan", "/amr1/odom": "nav_msgs/msg/Odometry",
        "/amr1/global_path": "nav_msgs/msg/Path"}.items()}
    if counts["/amr1/global_path"] != 0 or min(counts[k] for k in counts if k != "/amr1/global_path") <= 0:
        raise ValueError("missing startup observations or unexpected navigation path")
    stamps = []
    query = ("SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) "
             "ORDER BY timestamp, id")
    for (payload,) in db.execute(query, (CONTACT,)):
        msg = contact_sample(payload)
        if (msg["source"] != "gazebo_contacts" or msg["collision"] is not True
                or msg["pairs"] != [["amr1", "forklift_1"]] or msg["actor_world_xy"] is not None
                or not math.isfinite(msg["stamp"]) or stamps and msg["stamp"] <= stamps[-1]):
            raise ValueError("startup contact or timestamp disagrees with the forklift witness")
        stamps.append(msg["stamp"])
    if len(stamps) != counts[CONTACT] or len(stamps) < 2:
        raise ValueError("contact witness stream is incomplete")
    return {"run_id": run["run_id"], "reason": run["error"], "sensor_message_counts": counts,
            "contact_pair": ["amr1", "forklift_1"], "active_contact_samples": len(stamps),
            "clear_contact_samples": 0, "contact_simulation_seconds": [stamps[0], stamps[-1]]}


def inspect(folder, index, attempt, job, evidence):
    if (not (folder / "bag/metadata.yaml").is_file() or not folder.with_suffix(".log").is_file()
            or sorted(p.name for p in (folder / "bag").iterdir()) != ["bag_0.db3", "metadata.yaml"]):
        raise ValueError(f"missing closed single-file ROS bag or attempt log: {folder}")
    bag = folder / "bag/bag_0.db3"
    with closing(sqlite3.connect(bag.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)) as db:
        goals = count_topic(db, GOAL, "geometry_msgs/msg/PoseStamped")
        result = {"slot_index": index, "attempt": attempt, "directory": folder.name,
                  "mission": job[0], "arm": job[1], "repeat": job[2], "goal_messages": goals,
                  "bag_sha256": digest(bag)}
        if job[0] == FAILED:
            if goals != 0:
                raise ValueError("goal was sent for a claimed startup failure")
            result["readiness"] = failed_start(db, folder, job, evidence)
        elif goals != 1 or attempt != 0:
            raise ValueError("unexpected goal receipt or retry on the sealed pair")
    return result


def native_row_count(path):
    # The frozen acquisition writer uses json.dumps(indent=2), with rows as
    # its last top-level key. Count its object delimiters without decoding a
    # row, field, scalar, timing, outcome or metric.
    count, in_rows, complete = 0, False, False
    with path.open("rb") as stream:
        for line in stream:
            if line == b'  "rows": [\n' and not in_rows and not complete:
                in_rows = True
            elif in_rows and line == b"    {\n":
                count += 1
            elif in_rows and line == b"  ]\n":
                complete, in_rows = True, False
            elif complete and line != b"}\n":
                raise ValueError("unexpected content after original result index")
    if not complete:
        raise ValueError("incomplete original result index")
    return count


def record(primary, session, closed):
    frozen = json.loads((primary / "plan.json").read_bytes())
    plan = frozen["plan"]
    evidence = plan["evidence"]
    protocol_bytes = blob(REGISTRATION, "experiments/m6/multiroute/protocol.json")
    protocol = json.loads(protocol_bytes)
    if (session.name != SESSION or plan["mode"] != "primary" or evidence["preregistered_revision"] != REGISTRATION
            or evidence["autonomy_revision"] != EXECUTION or sha(protocol_bytes) != evidence["protocol_sha256"]
            or digest(ROOT / "experiments/m6/multiroute/design.py") != sha(blob(REGISTRATION, "experiments/m6/multiroute/design.py"))
            or sha(blob(REGISTRATION, protocol["mission_manifest_path"])) != evidence["mission_manifest_sha256"]
            or (session / "input/revision").read_text().strip() != EXECUTION
            or (session / "output/trials/autonomy.sha").read_text().strip() != EXECUTION
            or (session / "output/trials/upstream.sha").read_text().strip() != evidence["upstream"]
            or (session / "output/docker-image-id").read_text().strip() != evidence["docker_image_id"]
            or (primary.parent / "reference").exists() or (primary / "assessment.json").exists()):
        raise ValueError("fourth-study acquisition identity or closure differs")
    assignments = {phase: jobs(phase, protocol) for phase in ("primary", "reference")}
    schedule_hashes = {k: sha((json.dumps(v, indent=2) + "\n").encode()) for k, v in assignments.items()}
    if (assignments["primary"] != list(map(tuple, plan["schedule"]))
            or schedule_hashes != protocol["schedule_sha256"] or schedule_hashes != evidence["schedule_sha256"]):
        raise ValueError("both schedules must reproduce the original registration")
    if (sum(j[0] == FAILED for j in assignments["primary"]) != 104
            or sum(j[0] == FAILED for j in assignments["reference"]) != 10):
        raise ValueError("affected assignments differ from the registered design")
    # Validate the complete dispatch-marker set. No performance index or result
    # row is read. Only goal-topic counts are queried on the two sealed bags.
    attempts = []
    expected = set()
    for index, job in enumerate(assignments["primary"][:4]):
        for attempt in range(1 + (protocol["pre_dispatch_retries"] if job[0] == FAILED else 0)):
            folder = primary / f"{index:03d}-{job[0]}-{job[1]}-{job[2]:02d}-attempt-{attempt}"
            expected.add(folder.name)
            attempts.append(inspect(folder, index, attempt, job, evidence))
    if (expected != {p.stem for p in primary.glob("*.started")}
            or expected != {p.name for p in primary.iterdir() if p.is_dir()}
            or expected != {p.stem for p in primary.glob("*.log")}
            or [j[1] for j in assignments["primary"][2:4]] != ["b1", "operational"]
            or len(attempts) != 6 or sum("readiness" in a for a in attempts) != 4):
        raise ValueError("dispatch census differs from the six closed attempts")
    marker = session / "output/trials/exit-status"
    marker_time = datetime.fromtimestamp(marker.stat().st_mtime, tz=timezone.utc)
    native_rows = native_row_count(primary / "results.json")
    if marker.read_text().strip() != "trials 143" or closed != marker_time or native_rows != 3:
        raise ValueError("dispatcher exit, confirmed closure time or sealed row count differs")
    session_start = (session / "output/trials/started-at-utc").read_text().strip()
    if (datetime.fromisoformat(session_start.replace("Z", "+00:00")).timestamp() != frozen["started_unix"]
            or closed.tzinfo is None or not frozen["started_unix"] < closed.timestamp()):
        raise ValueError("invalid closure clock or acquisition origin")
    return {"disposition": "technical_stop_before_full_acquisition", "default_planner": "B1",
            "performance_assessed": False, "operator_confirmed_closed_utc": closed.astimezone(timezone.utc).isoformat(),
            "dispatcher_exit": {"marker": "output/trials/exit-status", "contents": "trials 143",
                                "mtime_ns": marker.stat().st_mtime_ns, "sha256": digest(marker)},
            "started_utc": session_start, "session": session.name, "execution": evidence,
            "registered_schedule_sha256": schedule_hashes, "affected_mission": FAILED,
            "affected_assignments": {"primary_pairs": 52, "primary_slots": 104, "reference_slots": 10},
            "primary": {"scheduled": len(assignments["primary"]), "started_slots": 4, "started_attempts": len(attempts),
                        "native_index_rows": native_rows, "goal_dispatched_sealed_slots": 2, "invalid_pre_goal_slots": 2, "invalid_pre_goal_attempts": 4,
                        "unstarted_slots": len(assignments["primary"]) - 4},
            "reference": {"scheduled": len(assignments["reference"]), "started_slots": 0,
                          "unstarted_slots": len(assignments["reference"])}, "attempts": attempts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--primary", type=Path, required=True)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--closed-utc", required=True, help="operator-confirmed UTC closure timestamp")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    closed = datetime.fromisoformat(args.closed_utc.replace("Z", "+00:00"))
    primary, session = args.primary.resolve(), args.session.resolve()
    out = args.out.resolve()
    if any(out == p or out.is_relative_to(p) or p.is_relative_to(out) for p in (primary.parent, session)):
        raise ValueError("output must be separate from both read-only acquisition roots")
    receipt = record(primary, session, closed)
    # Hash the entire original index as opaque bytes, alongside every retained
    # ROS bag, log, trace, model input, environment pin and dispatch marker.
    manifest = {"study/primary": files(primary), session.name: files(session)}
    manifest_bytes = (json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode()
    receipt["raw_manifest_sha256"] = sha(manifest_bytes)
    out.mkdir(parents=True, exist_ok=False)
    (out / "raw-sha256.json").write_bytes(manifest_bytes)
    (out / "receipt.json").write_text(json.dumps(receipt, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
