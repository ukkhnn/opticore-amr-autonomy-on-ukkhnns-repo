"""Replay a completed train/selection session and verify the hybrid's recorded command chain.

PYTHONPATH=packages/amr_lite python scripts/m6/audit_hybrid_commands.py DEVELOPMENT_DIR --out NEW.json
"""
import argparse
from collections import Counter, defaultdict, deque
from contextlib import closing
import csv
import json
from pathlib import Path
import sqlite3
import struct
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiments/m6"))
from run_comparison import committed_file, file_hash, load_cases, read
from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.learning.stamped_replay import replay

BUNDLE = ROOT / "experiments/m6/models/return-bc-passing-v2/7/bundle"
NODE = "integrations/ros2/amr_learned_planner/amr_learned_planner/m3_policy_node.py"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def signals(directory, hashes):
    """Decode the recorded std_msgs/String and six-float64 Twist from Humble CDR."""
    names = {"learned_planner/health": "std_msgs/msg/String", "cmd_arbiter/state": "std_msgs/msg/String",
             "cmd_vel": "geometry_msgs/msg/Twist"}
    result = defaultdict(list)
    require({path.name: file_hash(path) for path in directory.iterdir() if path.is_file()} == hashes,
            f"{directory}: bag files differ from the acquisition report")
    for path in sorted(directory.glob("*.db3")):
        require(not Path(str(path) + "-wal").exists(), f"{path}: open WAL")
        with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)) as db:
            for topic, expected in names.items():
                query = ("SELECT t.type,t.serialization_format,m.data FROM messages m JOIN topics t "
                         "ON t.id=m.topic_id WHERE t.name=? ORDER BY m.timestamp,m.id")
                for kind, encoding, data in db.execute(query, ("/amr1/" + topic,)):
                    require((kind, encoding, data[:2]) == (expected, "cdr", b"\x00\x01"), "unexpected ROS encoding")
                    if topic == "cmd_vel":
                        values = struct.unpack("<6d", data[4:])
                        require(all(x == 0 for x in values[1:5]), "unexpected non-planar Twist")
                        result[topic].append([values[0], values[5]])
                    else:
                        size, = struct.unpack_from("<I", data, 4)
                        require(0 < size <= len(data) - 8 and data[7 + size] == 0, "invalid CDR string length")
                        result[topic].append(json.loads(data[8:7 + size]))
    require(all(result[name] for name in names), f"{directory}: missing ROS topic")
    return result


def audit_trial(folder, trial, revision, actor):
    run = read(folder / "run.json")
    require(run["id"] == trial["mission"] and run["autonomy_commit"] == revision
            and run["run_id"] == trial["run_id"] and file_hash(folder / "run.json") == trial["run_sha256"],
            f"{folder}: mismatched acquisition")
    with (folder / "episodes.csv").open(newline="") as stream:
        row, = csv.DictReader(stream)
    require(row["run_id"] == run["run_id"], f"{folder}: episode identity differs")
    start, end = float(row["started"]), float(row["ended"])

    def in_episode(stamp, goal_id):
        return goal_id == row["goal_id"] and start <= stamp <= end

    raw = signals(folder / "bag", trial["bag_sha256"])
    health = defaultdict(list)
    waiting = defaultdict(deque)
    for report in raw["learned_planner/health"]:
        if in_episode(report["stamp"], report["goal_id"]):
            health[report["stamp"]].append(report)
            if report["action"] is not None:
                waiting[report["stamp"], tuple(report["action"])].append(report)
    modes, shields, active = Counter(), Counter(), Counter()
    changed = proposals = matched = misses = 0
    actor_max = health_max = 0.
    trace = folder / "replay.jsonl"
    with trace.open() as stream:
        # Rebuild tensors from the recorded scan/path/odom inputs, and reconstruct
        # every actor output and unassisted physical target using the frozen bundle.
        rebuilt = replay(stream, actor)
        stream.seek(0)
        for line in stream:
            tick = json.loads(line)
            if tick["event"] != "tick" or tick["action"] is None or not in_episode(tick["now"], tick["goal_id"]):
                continue
            queue = waiting[tick["now"], tuple(tick["action"])]
            require(queue, f"{folder}: replay action missing from bag at {tick['now']}")
            report = queue.popleft()
            matched += 1
            modes[report["navigation_mode"]] += 1
            actor_max = max(actor_max, tick["inference_ms"])
            health_max = max(health_max, report["inference_ms"])
            misses += report["inference_ms"] > tick["deadline_ms"]
            if report["target"] is not None:
                v, w = tick["command"]["target"]
                guided_v, guided_w = report["target"]
                proposals += 1
                different_v = abs(min(.45, max(0., v)) - guided_v) > .01
                different_w = abs(min(.6, max(-.6, w)) - guided_w) > .01
                changed += different_v or different_w
            shields[report["shield_mode"] or "unavailable"] += 1
    require(matched and not any(waiting.values()), f"{folder}: unmatched health or replay samples")
    # The sole final publisher emits one Twist then one arbiter state per cycle.
    # Compare in publication order within each topic, preserving repeated clock stamps.
    for state, command in zip(raw["cmd_arbiter/state"], raw["cmd_vel"], strict=True):
        if not in_episode(state["stamp"], state["goal_id"]):
            continue
        require(command == state["command"], f"{folder}: final Twist differs from arbiter")
        active[state["active"]] += 1
        if state["active"] == "learned":
            require(any(h["command"] == command and h["shield_mode"] == state["shield_mode"]
                        for h in health[state["report_stamp"]]), f"{folder}: no matching policy report for final Twist")
    require(active["learned"] > 0, f"{folder}: no measured hybrid authority")
    return {"mission": trial["mission"], "outcome": trial["outcome"], "run_id": run["run_id"],
            "sha256": {"bag": trial["bag_sha256"], **{name: file_hash(folder / name) for name in
                       ("run.json", "episodes.csv", "replay.jsonl")}},
            "actor_replay": rebuilt, "matched_episode_actor_ticks": matched, "navigation_mode": modes,
            "shield_mode": shields, "matched_final_commands_by_authority": active,
            "valid_target_comparisons": proposals, "guided_target_changed_beyond_threshold": changed,
            "max_actor_ms": actor_max,
            "max_health_inference_ms": health_max, "health_deadline_misses": misses}


def audit(directory):
    report_path = directory / "report.json"
    report = read(report_path)
    require(report["scope"] == "M6 development checkpoint verification" and not report["source_overrides"]
            and report["candidate_launch"] == ["command:=operational", "followup_navigation:=true"],
            "expected a committed hybrid development session")
    eligible = {m["id"] for m in load_cases()["missions"] if m["split"] in ("train", "selection")}
    missions = [t["mission"] for t in report["trials"]]
    require(missions and set(missions) <= eligible and len(missions) == len(set(missions)),
            "empty or unexpected development missions")
    require(report["seed"] == 7 and report["bundle_hashes"] == {name: file_hash(BUNDLE / name) for name in
            ("weights.npz", "golden.npz", "bundle.json")}, "development weights do not match the selected seed")
    actor = PolicyRuntime.load(BUNDLE)
    revision = report["autonomy_revision"]
    route_timed = b"self.route_compute_ms + 1000.0" in committed_file(revision, NODE)
    trials = [audit_trial(directory / t["mission"], t, revision, actor) for t in report["trials"]]
    return {"scope": "Recorded command provenance on original train and selection missions",
            "development_report": str(report_path.relative_to(ROOT) if report_path.is_relative_to(ROOT) else report_path),
            "development_report_sha256": file_hash(report_path), "development_verdict": report["verdict"],
            "source": revision, "bundle_sha256": report["bundle_hashes"],
            "health_timing": {"actor_and_guided_target": True, "extra_route_selection_included": route_timed,
                              "coverage": "Excludes shared sensor acquisition, TF lookup, observation assembly, final shield, actuator slew, arbiter and DDS."},
            "target_comparison": "Compare the guided pre-shield target to the actor target clipped to 0–0.45 m/s and ±0.6 rad/s. Count ticks differing by >0.01 m/s or >0.01 rad/s.",
            "interpretation": "Replay verifies the participating actor and applied commands on the recorded states. Mission-level causal attribution requires a closed-loop ablation.",
            "trials": trials}


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("development", type=Path)
    args.add_argument("--out", type=Path, required=True)
    options = args.parse_args()
    result = audit(options.development.resolve())
    with options.out.open("x") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
