"""Run the preregistered paired Gazebo comparison, or validate its driver on train."""
import argparse
import csv
from contextlib import nullcontext
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "experiments/m2"), str(ROOT / "experiments/m5"), str(ROOT / "scripts/m2")]
from candidate_set import candidate_identity, committed_file, load_candidate_set, load_selected_report
from mission_spec import MANIFEST, digest, load_cases, resolve
from run_batch import SINGLE_CASES
from run_mission import run_trial, seconds
from scene import world_xy
from summarize_baseline import recorded_result
from comparison_scores import MEASURED, summarize as summarize_original

PROTOCOL = Path(__file__).with_name("gazebo-protocol.json")


def read(path):
    return json.loads(path.read_bytes())


def file_hash(path):
    checksum = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(chunk)
    return checksum.hexdigest()


def resolve_case(mission_id, policy):
    path = policy.get("mission_manifest_path")
    return resolve(mission_id, ROOT / path) if path else resolve(mission_id)


def summarize(rows, schedule, mode, policy):
    if "routes_by_family" in policy:
        from multiroute.design import summarize as summarize_routes
        return summarize_routes(rows, schedule, mode, policy)
    if "repeats_by_family" in policy:
        from replication.scores import summarize as summarize_replication
        return summarize_replication(rows, schedule, mode, policy)
    return summarize_original(rows, schedule, mode, policy)


def jobs(mode, policy):
    if mode == "smoke":
        return [(policy["smoke_mission"], arm, 0) for arm in (*policy["primary_arms"], policy["reference_arm"])]
    by_family = {}
    path = policy.get("mission_manifest_path")
    manifest = load_cases(ROOT / path) if path else load_cases()
    if "routes_by_family" in policy:
        from multiroute.design import jobs as route_jobs
        routes = {family: [c["id"] for c in manifest["missions"] if c["family"] == family and c["split"] == policy["split"]]
                  for family in policy["families"]}
        if routes != policy["routes_by_family"] or any(len(ids) != 2 for ids in routes.values()):
            raise ValueError("changed multiroute manifest or families")
        schedule = route_jobs(mode, policy)
        raw = (json.dumps(schedule, indent=2) + "\n").encode()
        if hashlib.sha256(raw).hexdigest() != policy["schedule_sha256"][mode]:
            raise ValueError("changed multiroute assignment")
        return schedule
    for case in manifest["missions"]:
        if case["split"] == policy["split"]:
            if case["family"] in by_family:
                raise ValueError("ambiguous family in the frozen split")
            by_family[case["family"]] = case["id"]
    if set(by_family) != set(policy["families"]):
        raise ValueError("incomplete or unexpected independent mission family")
    if "repeats_by_family" in policy:
        from replication.schedule import jobs as replication_jobs
        if by_family != policy["mission_by_family"]:
            raise ValueError("replication families differ from the preregistration")
        schedule = replication_jobs(mode, policy, by_family)
        raw = (json.dumps(schedule, indent=2) + "\n").encode()
        if hashlib.sha256(raw).hexdigest() != policy["schedule_sha256"][mode]:
            raise ValueError("randomized schedule differs from the preregistration")
        return schedule
    result = []
    repeats = policy["repeats_per_family"]
    if mode == "reference":
        repeats = policy.get("reference_repeats_per_family", repeats)
    for repeat in range(repeats):
        arms = policy["primary_arms"][::(-1 if repeat % 2 else 1)]
        for family in policy["families"]:
            for arm in arms if mode == "primary" else [policy["reference_arm"]]:
                result.append((by_family[family], arm, repeat))
    return result


def setup(args, policy):
    if digest(MANIFEST) != policy["mission_manifest_sha256"]:
        raise ValueError("mission manifest differs from the frozen study")
    env = args.environment
    revision = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()
    image = (env.parent / "docker-image-id").read_text().strip()
    if ((env / "autonomy.sha").read_text().strip() != revision
            or (env / "upstream.sha").read_text().strip() != policy["upstream_revision"]
            or "100% tests passed, 0 tests failed out of 2" not in (env / "contact-calibration.log").read_text()):
        raise ValueError("source or physical contact calibration differs from the study environment")
    evidence = {"autonomy_revision": revision, "docker_image_id": image,
                "upstream": policy["upstream_revision"], "protocol_sha256": digest(PROTOCOL)}
    if args.mode == "smoke":
        if args.operations_report:
            raise ValueError("train smoke uses the three-seed development registry")
        selected = load_candidate_set("experiments/m5/candidates/return-bc-passing-v2.json")
        seed = 7
    else:
        if not args.operations_report:
            raise ValueError("independent study requires a committed seven-condition operational report")
        raw = committed_file(revision, args.operations_report)
        ops = json.loads(raw)
        if ops["scope"] != "M6 selected-checkpoint M5 operational verification" or ops["verdict"] != "passed":
            raise ValueError("winner has not passed the seven-condition operational suite")
        selected = load_selected_report(ops["selection"]["path"], revision)
        seed = selected.evidence["selected_seed"]
        trials = ops["trials"]
        if (ops["selection"] != selected.evidence or ops["docker_image_id"] != image
                or ops["upstream"] != policy["upstream_revision"]
                or len(trials) != 7 or {r["case"] for r in trials} != {*SINGLE_CASES, "pair", "fleet"}
                or any(r["seed"] != seed or r["outcome"] != "passed" or not r["raw_sha256"].get("run.json")
                       or r["bundle_sha256"] != (selected.models[str(seed)]["bundle.json"]
                            if r["case"] in ("pair", "fleet") else selected.models[str(seed)]) for r in trials)):
            raise ValueError("winner operational evidence, calibration environment, or model identity mismatch")
        subprocess.run(["git", "-C", str(ROOT), "diff", "--quiet", ops["autonomy_revision"], revision, "--",
                        "integrations/ros2", "packages/amr_lite"], check=True)
        evidence["operations_report"] = {"path": args.operations_report, "sha256": hashlib.sha256(raw).hexdigest()}
    bundle = ROOT / "experiments/m6/models/return-bc-passing-v2" / str(seed) / "bundle"
    actual_seed, hashes = candidate_identity(bundle, selected)
    if actual_seed != seed:
        raise ValueError("physical deployment bundle has another seed")
    evidence.update(model_source=selected.evidence, seed=seed, hashes=hashes)
    return evidence, bundle


def acquire_one(out, job, bundle, policy, evidence, domain):
    mission, arm, repeat = job
    case = resolve_case(mission, policy)
    if case["timeout_sec"] != policy["deadline_sim_s"]:
        raise ValueError("mission deadline differs from the frozen protocol")
    launch = [policy["localization"], policy["navigation_tuning"]]
    nodes = ["survey_localization"]
    if arm == "operational":
        launch += [*policy.get("candidate_launch", ["command:=operational"]), f"m3_bundle:={bundle}", f"m3_trace:={out / 'replay.jsonl'}"]
        nodes.append("m3_policy")
    else:
        launch += ["command:=pass"]
    run_trial(case, "b0" if arm == "b0" else "b1", repeat, domain, out, extra_launch=launch,
              extra_nodes=nodes, evidence={**evidence, "arm": arm}, persistent_actor=policy.get("persistent_actor", False))


def check_span(stamps, start, end, max_gap):
    active = sorted({t for t in stamps if start - max_gap <= t <= end + max_gap})
    if not active or active[0] > start + max_gap or active[-1] < end - max_gap:
        raise ValueError("missing sensor or transform coverage at an episode boundary")
    if any(b - a > max_gap for a, b in zip(active, active[1:]) if a < end and b > start):
        raise ValueError("sensor or transform gap within the episode")


def physical_evidence(out, start, stamp, goal, policy):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    import rosbag2_py
    import numpy as np

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(out / "bag"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/amr1/ground_truth", "/amr1/lidar", "/tf"]))
    before = after = None
    stamps = {"lidar": [], "map": [], "amr1/odom_filtered": []}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic == "/amr1/lidar":
            scan = deserialize_message(raw, LaserScan)
            ranges = np.asarray(scan.ranges)
            returns = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
            if (scan.header.frame_id.lstrip("/") in ("amr1/lidar_link", "amr1/base_footprint/lidar_sensor")
                    and np.any(returns) and np.count_nonzero(returns | np.isposinf(ranges)) >= .5 * len(ranges)):
                stamps["lidar"].append(seconds(scan.header.stamp))
            continue
        if topic == "/tf":
            for tr in deserialize_message(raw, TFMessage).transforms:
                link = tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/")
                if link in (("map", "amr1/odom_filtered"), ("amr1/odom_filtered", "amr1/base_footprint")):
                    p, q = tr.transform.translation, tr.transform.rotation
                    if (all(map(math.isfinite, (p.x, p.y, p.z))) and
                            abs(math.hypot(q.w, q.x, q.y, q.z) - 1.) <= .001):
                        stamps[link[0]].append(seconds(tr.header.stamp))
            continue
        msg = deserialize_message(raw, Odometry)
        if msg.header.frame_id.lstrip("/") != "world":
            raise ValueError("unexpected physical pose frame")
        t = seconds(msg.header.stamp)
        p = msg.pose.pose.position
        if not all(map(math.isfinite, (t, p.x, p.y))):
            raise ValueError("nonfinite physical pose")
        if t <= stamp and (before is None or t > before[0]):
            before = (t, p.x, p.y)
        if t >= stamp and (after is None or t < after[0]):
            after = (t, p.x, p.y)
    for stream in stamps.values():
        check_span(stream, start, stamp, policy["max_sensor_tf_gap_s"])
    if before is None or after is None or after[0] - before[0] > policy["max_truth_interpolation_span_s"]:
        raise ValueError("physical pose does not bracket the terminal stamp")
    f = (stamp - before[0]) / (after[0] - before[0]) if before[0] != after[0] else 0.
    xy = [lo + f * (hi - lo) for lo, hi in zip(before[1:], after[1:])]
    return math.dist(xy, world_xy(goal))


def score(out, job, policy, evidence):
    mission, arm, repeat = job
    run = read(out / "run.json")
    if run["comparison"] != {**evidence, "arm": arm} or run["id"] != mission or run["seed"] != repeat:
        raise ValueError("run identity differs from the scheduled attempt")
    if run["status"] != "recorded":
        before = run["status"] == "invalid" and "goal_stamp" not in run
        return {"outcome": "pre_dispatch_failure" if before else "unknown",
                "detail": run.get("error", run["status"])}
    case = resolve_case(mission, policy)
    outcome, detail = recorded_result(out, run, case, recorder_label=arm, early_timeouts=("BLOCKED_TIMEOUT", "PATH_TIMEOUT"))
    with (out / "episodes.csv").open(newline="") as stream:
        row = next(csv.DictReader(stream))
    if row["contact_source"] != "gazebo_contacts":
        raise ValueError("missing calibrated Gazebo contact stream")
    error = physical_evidence(out, float(row["started"]), float(row["ended"]), case["goal"], policy)
    import yaml
    expected = {"dwa_planner": ("goal_tolerance", policy["b1_dwa_arrival_tolerance_m"])}
    if arm == "operational":
        expected["m3_policy"] = ("goal_tolerance_m", policy["operational_arrival_tolerance_m"])
    for node, (name, value) in expected.items():
        params = yaml.safe_load((out / "parameters" / (node + ".yaml")).read_bytes())["/amr1/" + node]["ros__parameters"]
        if params[name] != value:
            raise ValueError(f"effective {node}/{name} differs from the frozen active configuration")
        if node == "m3_policy" and "candidate_launch" in policy:
            if (params["followup_navigation"] is not True or digest(out / "parameters/m3_policy.yaml")
                    != run["effective_parameter_sha256"]["/amr1/m3_policy"]):
                raise ValueError("follow-up operating mode was not active in the measured candidate")
    info = yaml.safe_load((out / "bag/metadata.yaml").read_bytes())["rosbag2_bagfile_information"]
    counts = {r["topic_metadata"]["name"]: r["message_count"] for r in info["topics_with_message_count"]}
    required = ["/amr1/lidar", "/amr1/odometry/filtered", "/tf"]
    if arm == "operational":
        required += ["/amr1/learned_planner/health", "/amr1/cmd_arbiter/state"]
        if not (out / "replay.jsonl").stat().st_size:
            raise ValueError("missing operational policy trace")
    if counts.get("/amr1/goal_pose") != 1 or not all(counts.get(topic) for topic in required):
        raise ValueError("incomplete physical trial signals or extra goals")
    if outcome == "success" and error > policy["physical_arrival_radius_m"]:
        outcome = "arrival_outside_radius"
    if outcome not in {"success", "collision", "timeout", "arrival_outside_radius"}:
        outcome = "unknown"
    shared = {}
    for node in ("survey_localization", "amcl", "astar_planner", "dwa_planner"):
        actual = digest(out / "parameters" / (node + ".yaml"))
        if actual != run["effective_parameter_sha256"]["/amr1/" + node]:
            raise ValueError(f"effective {node} parameter file differs from its acquisition hash")
        shared[node] = actual
    latency = float(row["max_inference_ms"])
    return {"outcome": outcome, "detail": detail, "physical_goal_error_m": error, "elapsed_s": float(row["episode_time"]),
            "fallback_count": int(row["fallback_count"]), "fallback_time_s": float(row["fallback_time"]),
            "max_inference_ms": latency if math.isfinite(latency) else None, "deadline_misses": int(row["deadline_misses"]),
            "shared_configuration": {"installed": run["installed_hashes"], "parameters": shared},
            "faults": row["faults"], "run_id": run["run_id"], "run_sha256": digest(out / "run.json"),
            "events_sha256": digest(out / "episodes.events.jsonl"), "actor_sha256": digest(out / "actor.jsonl"),
            "bag_sha256": {name: file_hash(out / "bag" / name) for name in ["metadata.yaml", *info["relative_file_paths"]]}}


def save(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    temp.replace(path)


def trace_storage(policy):
    if policy.get("schema") == "m6-warehouse-sixth-v1":
        from sixth import replay_storage
        return replay_storage
    if policy.get("schema") == "m6-warehouse-seventh-v1":
        from seventh import replay_storage
        return replay_storage
    return None


def score_attempt(folder, job, policy, evidence):
    # Keep archive failures outside the native unknown-outcome handling. Resolve the original
    # filename for the frozen scorer; do not change any older study or either nonlearned arm.
    storage = trace_storage(policy) if job[1] == "operational" else None
    if storage:
        scope = storage.materialized(folder)
    else:
        scope = nullcontext(folder)
    with scope as source:
        try:
            result = score(source, job, policy, evidence)
        except (ValueError, KeyError, RuntimeError, OSError, TypeError) as exc:
            return {"outcome":"unknown", "detail":str(exc)}
        if storage and result["outcome"] in MEASURED:
            replay = source/"replay.jsonl"
            result.update(replay_bytes=replay.stat().st_size, replay_sha256=file_hash(replay))
    return result


def execute(args, policy, evidence, bundle, schedule):
    import fcntl
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    with (out / "worker.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        plan = {"mode": args.mode, "evidence": evidence, "schedule": [list(j) for j in schedule]}
        frozen = out / "plan.json"
        if frozen.exists():
            manifest = read(frozen)
            if manifest["plan"] != plan:
                raise ValueError("cannot resume a different frozen study")
        else:
            stamp = (args.environment / "started-at-utc").read_text().strip().replace("Z", "+00:00")
            manifest = {"plan": plan, "started_unix": datetime.fromisoformat(stamp).timestamp()}
            save(frozen, manifest)
        limit = policy["reference_wall_hours"] if args.mode == "reference" else policy["primary_wall_hours"]
        deadline = manifest["started_unix"] + 3600 * limit
        rows = []
        prior_rows = []
        if trace_storage(policy) and (out/"results.json").is_file():
            previous = read(out/"results.json")
            prior_rows = previous["rows"]
            if (previous["plan"] != plan or
                    [(r["mission"],r["arm"],r["repeat"]) for r in prior_rows] != schedule[:len(prior_rows)]):
                raise ValueError("invalid registered resume index")
        for index, job in enumerate(schedule):
            result = {"outcome": "missing"}
            for attempt in range(1 + policy["pre_dispatch_retries"]):
                folder = out / f"{index:03d}-{job[0]}-{job[1]}-{job[2]:02d}-attempt-{attempt}"
                intent = folder.with_suffix(".started")
                log = folder.with_suffix(".log")
                if not intent.exists():
                    left = deadline - time.time()
                    if left <= 0:
                        break
                    intent.touch(exist_ok=False)
                    cmd = [sys.executable, str(Path(__file__).resolve()), args.mode, "--out", str(out),
                           "--environment", str(args.environment), "--trial", str(index), "--attempt", str(attempt)]
                    if args.operations_report:
                        cmd.extend(("--operations-report", args.operations_report))
                    if args.confirmation_gate:
                        cmd.extend(("--confirmation-gate", args.confirmation_gate))
                    if getattr(args, "replication_operations", None):
                        cmd.extend(("--replication-operations", args.replication_operations))
                    if getattr(args, "seventh_operations", None):
                        cmd.extend(("--seventh-operations", args.seventh_operations))
                    if getattr(args, "sixth_operations", None):
                        cmd.extend(("--sixth-operations", args.sixth_operations))
                    if getattr(args, "worldchecked_operations", None):
                        cmd.extend(("--worldchecked-operations", args.worldchecked_operations))
                    if getattr(args, "multiroute_operations", None):
                        cmd.extend(("--multiroute-operations", args.multiroute_operations))
                    print(f"{index+1}/{len(schedule)} {job} attempt {attempt}", flush=True)
                    with log.open("x") as stream:
                        proc = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT)
                        try:
                            proc.wait(timeout=left)
                        except (subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
                            proc.send_signal(signal.SIGINT)
                            proc.wait()
                            if isinstance(exc, KeyboardInterrupt):
                                raise
                result = score_attempt(folder, job, policy, evidence)
                result["attempt"] = attempt
                result["directory"] = folder.name
                if result["outcome"] != "pre_dispatch_failure":
                    break
            rows.append({"mission": job[0], "arm": job[1], "repeat": job[2], **result})
            if index < len(prior_rows) and prior_rows[index]["outcome"] in MEASURED and rows[-1] != prior_rows[index]:
                raise ValueError("observations differ from the sealed study slot")
            # Keep the complete prior index available to the archiver across an interrupted resume.
            if len(rows) >= len(prior_rows):
                save(out / "results.json", {"plan": plan, "rows": rows})
        findings = summarize(rows, schedule, args.mode, policy)
        save(out / "assessment.json", findings)
        if findings.get("integrity_errors") or any(r["outcome"] not in MEASURED for r in rows):
            raise SystemExit("incomplete or invalid comparison evidence; see results.json")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("smoke", "preflight", "primary", "reference"))
    gates = parser.add_mutually_exclusive_group()
    gates.add_argument("--confirmation-gate", help="committed development gate for the fresh follow-up study")
    gates.add_argument("--operations-report", help="committed operational evidence for the selected winner")
    operations = parser.add_mutually_exclusive_group()
    operations.add_argument("--seventh-operations", help="operational verification for the registered seventh candidate")
    operations.add_argument("--sixth-operations", help="new operational report for the registered sixth study")
    operations.add_argument("--worldchecked-operations", help="verified M5 report for the world-validated eight-route study")
    operations.add_argument("--multiroute-operations", help="verified M5 report for the registered eight-route study")
    operations.add_argument("--replication-operations", help="M5 report for the new 256-pair replication")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--environment", required=True, type=Path, help="calibrated run_on_humble trials directory")
    parser.add_argument("--trial", type=int, help=argparse.SUPPRESS)
    parser.add_argument("--attempt", type=int, default=0, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.mode == "preflight" and (args.trial is not None or args.attempt):
        parser.error("preflight does not accept a trial or attempt")
    if args.seventh_operations or args.sixth_operations or args.worldchecked_operations or args.multiroute_operations or args.replication_operations:
        if not args.confirmation_gate or args.mode not in ("primary", "reference"):
            parser.error("replication requires the development gate and a primary or reference phase")
        if args.seventh_operations:
            from seventh import study
        elif args.sixth_operations:
            from sixth import study
        elif args.worldchecked_operations:
            from worldchecked import study
        elif args.multiroute_operations:
            from multiroute import study
        else:
            from replication import study
        policy = read(study.PROTOCOL)
        evidence, bundle = study.setup(args, policy)
    elif args.confirmation_gate:
        if args.mode not in ("primary", "reference"):
            parser.error("fresh confirmation supports primary and reference only")
        import confirmation_study
        policy = read(confirmation_study.PROTOCOL)
        evidence, bundle = confirmation_study.setup(args, policy)
    else:
        policy = read(PROTOCOL)
        evidence, bundle = setup(args, policy)
    if args.mode == "preflight":
        args.out.mkdir(parents=True, exist_ok=False)
        save(args.out / "readiness.json", {"scope": "M6 independent Gazebo readiness", "verified": True,
            "independent_trials_dispatched": 0, "contact_calibration_sha256": digest(args.environment / "contact-calibration.log"),
            **evidence})
        return
    schedule = jobs(args.mode, policy)
    if args.trial is None:
        return execute(args, policy, evidence, bundle, schedule)
    index = args.trial
    if not 0 <= index < len(schedule) or not 0 <= args.attempt <= policy["pre_dispatch_retries"]:
        parser.error("trial outside frozen schedule")
    job = schedule[index]
    out = args.out.resolve() / f"{index:03d}-{job[0]}-{job[1]}-{job[2]:02d}-attempt-{args.attempt}"
    plan = read(args.out / "plan.json")["plan"]
    if (plan != {"mode": args.mode, "evidence": evidence, "schedule": [list(j) for j in schedule]}
            or not out.with_suffix(".started").exists()):
        raise ValueError("trial has no matching batch dispatch intent")
    return acquire_one(out, job, bundle, policy, evidence, 81)


if __name__ == "__main__":
    main()
