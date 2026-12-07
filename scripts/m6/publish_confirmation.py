"""Re-score completed follow-up runs and publish their native files and verified provenance."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from contextlib import closing
from datetime import datetime, timedelta, timezone
import hashlib
import json
import math
from pathlib import Path
import shutil
import sqlite3
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiments/m6"))
import run_comparison as runner
import confirmation_study as design

ARTIFACTS = ("plan.json", "results.json", "assessment.json")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_source(revision, gate_path, policy, image):
    """Rebuild the identities from Git even if a subsequent publication changed HEAD."""
    # These are the local modules and inputs used for post-acquisition scoring.
    for name in ("experiments/m2/mission_spec.py", "experiments/m2/scene.py", "experiments/m2/run_mission.py",
                 "scripts/m2/summarize_baseline.py", "experiments/m6/run_comparison.py",
                 "experiments/m6/comparison_scores.py", "experiments/m6/confirmation/protocol.json",
                 policy["mission_manifest_path"]):
        require((ROOT/name).read_bytes() == runner.committed_file(revision, name), f"score with the acquisition version of {name}")
    require(design.PROTOCOL.read_bytes() == runner.committed_file(design.PREREGISTERED, design.PROTOCOL.relative_to(ROOT)),
            "protocol differs from preregistration")
    ready = json.loads(runner.committed_file(policy["previous_release_revision"], "experiments/m6/return-readiness.json"))
    require(image == ready["docker_image_id"], "image differs from original selection/preflight")
    gate_raw = runner.committed_file(revision, gate_path)
    gate = json.loads(gate_raw)
    hashes = ready["hashes"]
    design.validate_gate(gate, policy, hashes, image)
    design.check_runtime(gate["autonomy_revision"], revision)
    base = Path("experiments/m6/models/return-bc-passing-v2/7/bundle")
    for name, checksum in hashes.items():
        require(hashlib.sha256(runner.committed_file(revision, base/name)).hexdigest() == checksum, f"wrong frozen {name}")
    return {"autonomy_revision": revision, "preregistered_revision": design.PREREGISTERED,
            "docker_image_id": image, "upstream": policy["upstream_revision"], "seed": 7, "hashes": hashes,
            "model_source": ready["model_source"], "protocol_sha256": runner.digest(design.PROTOCOL),
            "mission_manifest_sha256": runner.digest(ROOT/policy["mission_manifest_path"]),
            "candidate_launch": policy["candidate_launch"], "persistent_actor": policy["persistent_actor"],
            "development_gate": {"path": gate_path, "sha256": hashlib.sha256(gate_raw).hexdigest(),
                                 "autonomy_revision": gate["autonomy_revision"]}}


def receipts(folder, run, target):
    """Compare actual PoseStamped messages with the episode-qualified recorder callback."""
    from geometry_msgs.msg import PoseStamped
    from rclpy.serialization import deserialize_message

    ros, recorder, errors = [], [], []
    stamp = run.get("goal_stamp")
    def matches(t, frame, x, y):
        return (stamp is not None and math.isclose(t, stamp, rel_tol=0, abs_tol=1e-7)
                and frame == "map" and [x, y] == target)
    for db in sorted((folder/"bag").glob("*.db3")):
        try:
            if Path(str(db) + "-wal").exists():
                raise ValueError("uncheckpointed SQLite WAL")
            with closing(sqlite3.connect(db.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)) as conn:
                query = ("SELECT topics.type, topics.serialization_format, messages.data FROM messages "
                         "JOIN topics ON messages.topic_id=topics.id WHERE topics.name='/amr1/goal_pose'")
                for msg_type, encoding, payload in conn.execute(query):
                    if (msg_type, encoding) != ("geometry_msgs/msg/PoseStamped", "cdr"):
                        raise ValueError("unexpected goal type")
                    msg = deserialize_message(payload, PoseStamped)
                    t = msg.header.stamp
                    if matches(runner.seconds(t), msg.header.frame_id, msg.pose.position.x, msg.pose.position.y):
                        ros.append(f"map:{t.sec}.{t.nanosec:09d}")
                    else:
                        errors.append("unmatched ROS goal")
        except (sqlite3.Error, OSError, RuntimeError, ValueError) as exc:
            errors.append(f"{db.name}: {exc}")
    path = folder/"episodes.events.jsonl"
    if path.is_file():
        with path.open("rb") as stream:
            for line in stream:
                if b'"goal"' not in line:
                    continue
                try:
                    e = json.loads(line)
                    if e["kind"] == "goal":
                        if (e["run_id"] == run.get("run_id") and e["scenario_id"] == run.get("id")
                                and e["seed"] == run.get("seed") and matches(e["time"], e["frame"], e["x"], e["y"])):
                            recorder.append(e["goal_id"])
                        else:
                            errors.append("unmatched recorder goal")
                except (KeyError, ValueError, TypeError) as exc:
                    errors.append(f"recorder: {exc}")
    if len(ros) > 1 or len(recorder) > 1 or (ros and recorder and ros != recorder):
        errors.append("duplicate or inconsistent goal receipts")
    return {"bag_goal_ids": ros, "recorder_goal_ids": recorder, "warnings": errors}


def exception_hashes(folder):
    paths = [folder/name for name in ("run.json", "episodes.csv", "episodes.events.jsonl", "actor.jsonl", "launch.log")]
    paths.extend(sorted((folder/"bag").glob("*")))
    hashes = {str(p.relative_to(folder)): runner.file_hash(p) for p in paths if p.is_file()}
    for ext in (".started", ".log"):
        path = folder.with_suffix(ext)
        if path.is_file():
            hashes[path.name] = runner.file_hash(path)
    return hashes


def trace_receipt(folder, row, storage=None):
    if storage is None:
        from sixth import replay_storage as storage
    previous = {"directory":folder.name, "run_id":row["run_id"], "bytes":row["replay_bytes"], "sha256":row["replay_sha256"]}
    archive = folder/storage.STORAGE
    if not archive.exists():
        return {**previous, "representation":"native"}
    raw = folder/storage.TRACE
    try:
        # The just-completed raw re-score verified the decoded bytes of an archive-only trial.
        # If both forms survived, check which one is valid before publishing the archive receipt.
        receipt = storage.verify_archive(folder, archive) if raw.exists() else storage.read_json(archive/"receipt.json")
        packed = archive/storage.ARCHIVE
        require((receipt["bytes"], receipt["sha256"], receipt["run_sha256"], receipt["archive_bytes"], receipt["archive_sha256"])
                == (row["replay_bytes"], row["replay_sha256"], row["run_sha256"], packed.stat().st_size, runner.file_hash(packed)),
                "archive receipt differs from native trace or stored archive")
        return {**previous, "representation":"archive", "receipt_sha256":runner.file_hash(archive/"receipt.json"),
                "archive_bytes":receipt["archive_bytes"], "archive_sha256":receipt["archive_sha256"]}
    except (OSError, ValueError, TypeError, KeyError) as exc:
        require(raw.is_file() and raw.stat().st_size == row["replay_bytes"] and runner.file_hash(raw) == row["replay_sha256"],
                f"{folder}: neither trace representation verifies")
        return {**previous, "representation":"verified_surviving_native", "archive_error":str(exc)}


def verify_phase(directory, mode, policy, evidence, seen_ids, seen_bags):
    native = {name: runner.read(directory/name) for name in ARTIFACTS}
    schedule = runner.jobs(mode, policy)
    plan = {"mode": mode, "evidence": evidence, "schedule": [list(j) for j in schedule]}
    require(native["plan.json"]["plan"] == native["results.json"]["plan"] == plan, f"{mode}: wrong frozen plan")
    rows = native["results.json"]["rows"]
    require([(r["mission"], r["arm"], r["repeat"]) for r in rows] == schedule, f"{mode}: slot sequence")
    markers = {p.stem for p in directory.glob("*.started")}
    cases = {m: runner.resolve_case(m, policy) for m in dict.fromkeys(job[0] for job in schedule)}
    counts, by_mission = Counter(), defaultdict(lambda: defaultdict(Counter))
    confirmed_pairs, exceptions, integrity = defaultdict(set), [], []
    op_rows = []
    storage = runner.trace_storage(policy)
    trace_receipts = []
    received = []
    for index, (job, row) in enumerate(zip(schedule, rows)):
        mission, arm, repeat = job
        outcome = row["outcome"]
        by_mission[mission][arm][outcome] += 1
        seen_goal = False
        if outcome == "missing":
            require("attempt" not in row and "directory" not in row, "missing slot claims an attempt")
            continue
        attempt = row["attempt"]
        require(0 <= attempt <= policy["pre_dispatch_retries"], f"{mode}:{index}: retry count")
        for number in range(attempt + 1):
            folder = directory/f"{index:03d}-{mission}-{arm}-{repeat:02d}-attempt-{number}"
            require(folder.name in markers, f"missing attempt marker {folder}")
            markers.remove(folder.name)
            counts["attempts"] += 1
            if storage and (folder/storage.STORAGE).exists():
                require(mode == "primary" and arm == "operational" and number == attempt and outcome in runner.MEASURED,
                        f"{folder}: archive outside the registered measured M6 arm")
            file = folder/"run.json"
            try:
                raw = runner.read(file)
            except (OSError, ValueError):
                raw = {}
            if raw:
                require((raw["id"], raw["seed"], raw["planner"], raw["goal"], raw["comparison"]) ==
                        (mission, repeat, "b0" if arm == "b0" else "b1", cases[mission]["goal"],
                         {**evidence, "arm": arm}), f"{folder}: wrong acquisition identity")
                require(raw.get("actor_transport") == "persistent-set-pose-v1", f"{folder}: different actor transport")
                if raw["run_id"] in seen_ids:
                    integrity.append(f"{folder.name}: duplicate run_id")
                seen_ids.add(raw["run_id"])
            receipt = receipts(folder, raw, cases[mission]["goal"])
            got = bool(receipt["bag_goal_ids"] or receipt["recorder_goal_ids"])
            both = bool(receipt["bag_goal_ids"] and receipt["recorder_goal_ids"])
            counts["goal_intents"] += "goal_stamp" in raw
            if number != attempt:
                require(raw.get("status") == "invalid" and "goal_stamp" not in raw and not got
                        and not receipt["warnings"], f"{folder}: retry after possible dispatch")
                counts["pre_dispatch_retries"] += 1
            else:
                require(row["directory"] == folder.name, f"{folder}: wrong final attempt")
                if outcome in runner.MEASURED:
                    require(got and both and not receipt["warnings"], f"{folder}: measured goal not corroborated")
                seen_goal = got
                if got:
                    received.append({"directory": folder.name, "run_id": raw["run_id"], **receipt})
                counts["slots_both_goal_sources"] += both
            if number != attempt or outcome not in runner.MEASURED:
                exceptions.append({"directory": folder.name, "run_id": raw.get("run_id"), "error": raw.get("error"),
                                   "status": raw.get("status"), "goal_stamp": raw.get("goal_stamp"), "goal": receipt,
                                   "native_outcome": outcome if number == attempt else "pre_dispatch_failure",
                                   "native_detail": row.get("detail") if number == attempt else None,
                                   "raw_sha256": exception_hashes(folder)})
        if seen_goal:
            confirmed_pairs[mission, repeat].add(arm)
            counts["slots_with_goal"] += 1
        scored = runner.score_attempt(folder, job, policy, evidence)
        require(scored["outcome"] == outcome, f"{folder}: outcome differs on raw replay")
        if outcome in runner.MEASURED:
            stored = {k: v for k, v in row.items() if k not in ("mission", "arm", "repeat", "directory", "attempt")}
            require(stored == scored, f"{folder}: measured values or raw SHA differ")
            require({p.name for p in (folder/"bag").iterdir() if p.is_file()} == set(scored["bag_sha256"]),
                    f"{folder}: extra or missing bag file")
            for node, checksum in raw["effective_parameter_sha256"].items():
                require(runner.digest(folder/"parameters"/(node.rsplit("/", 1)[-1]+".yaml")) == checksum,
                        f"{folder}: changed effective parameters for {node}")
            bag = tuple(sorted(v for k,v in scored["bag_sha256"].items() if k != "metadata.yaml"))
            if bag in seen_bags:
                integrity.append(f"{folder.name}: duplicate bag")
            seen_bags.add(bag)
            counts["measured_rows_rescored"] += 1
            if arm == "operational":
                op_rows.append(scored)
                if storage:
                    trace_receipts.append(trace_receipt(folder, scored, storage))
    require(not markers, f"unexpected attempts outside schedule: {sorted(markers)}")
    assess = runner.summarize(rows, schedule, mode, policy)
    require(assess == native["assessment.json"], f"{mode}: native assessment differs from recomputation")
    result = {"schedule_slots": len(schedule), "counts": counts, "native_assessment_reproduced": True,
              "native_sha256": {name: runner.digest(directory/name) for name in ARTIFACTS},
              "raw_counts_by_mission": by_mission, "goal_receipts": received, "exceptions": exceptions, "additional_integrity_findings": integrity}
    if storage:
        result["operational_replay_receipts"] = trace_receipts
    if mode == "primary":
        result.update(pairs_with_both_goals_confirmed=sum(len(arms) == 2 for arms in confirmed_pairs.values()),
                      pairs_both_measured=sum(c["known_pairs"] for c in assess["metrics"]["all_contacts"]["discordant_by_mission"]),
                      operational={"measured": len(op_rows),
                                   "fallback_count": sum(r["fallback_count"] for r in op_rows),
                                   "fallback_time_s": math.fsum(r["fallback_time_s"] for r in op_rows),
                                   "trials_with_fallback": sum(bool(r["fallback_count"]) for r in op_rows),
                                   "max_inference_ms": max((r["max_inference_ms"] for r in op_rows
                                                           if r["max_inference_ms"] is not None), default=None),
                                   "deadline_misses": sum(r["deadline_misses"] for r in op_rows)},
                      metrics=assess["metrics"], arrival_radius_sensitivity=assess["arrival_radius_sensitivity"],
                      paired_success_times=assess["paired_success_times"], native_decision=assess["decision"])
    return result


def check_session(env, plan, policy, mode):
    evidence = plan["plan"]["evidence"]
    require((env/"autonomy.sha").read_text().strip() == evidence["autonomy_revision"]
            and (env/"upstream.sha").read_text().strip() == evidence["upstream"]
            and (env.parent/"docker-image-id").read_text().strip() == evidence["docker_image_id"],
            f"{mode}: environment provenance mismatch")
    calibration = env/"contact-calibration.log"
    require("100% tests passed, 0 tests failed out of 2" in calibration.read_text(), f"{mode}: uncalibrated")
    started = datetime.fromisoformat((env/"started-at-utc").read_text().strip().replace("Z","+00:00")).timestamp()
    require(plan["started_unix"] <= started, f"{mode}: session predates initial build")
    session_log = env.parent/"session.log"
    if started != plan["started_unix"]:
        scheduled = {f"{i+1}/{len(plan['plan']['schedule'])} {tuple(job)} attempt"
                     for i, job in enumerate(plan["plan"]["schedule"])}
        logged = session_log.read_text()
        require(any(job in logged for job in scheduled) or f"/study/{mode}/" in logged,
                f"{mode}: resume session has no link to frozen phase")
    return {"session": env.parent.parent.name, "started_unix": plan["started_unix"],
            "session_started_unix": started, "budget_hours": policy[mode+"_wall_hours"],
            "exit_status": (env/"exit-status").read_text().strip(),
            "calibration_sha256": runner.digest(calibration), "session_log_sha256": runner.file_hash(env.parent/"session.log")}


def markdown(report, phases):
    main = report["primary"]
    pairs = main["schedule_slots"] // 2
    decision = main["native_decision"]
    verdict = {"insufficient": "채택을 보류하고 기존 B1을 유지한다.",
               "does_not_meet_preregistered_thresholds": "사전 기준에 미달해 기존 B1을 유지한다.",
               "meets_preregistered_thresholds_on_this_warehouse": "이 Gazebo 창고의 확인 경로에서 학습 구성을 채택한다."}[decision]
    if any(report[phase]["additional_integrity_findings"] for phase in phases):
        verdict = "추가 무결성 발견 사항을 확인할 때까지 채택을 보류한다."
    title = "# 독립 Gazebo 재현 시험" if "operations_report" in report.get("evidence", {}) else "# 후속 독립 Gazebo 확인 시험"
    multiroute = "operational_adoption" in report
    if multiroute:
        title = "# 여덟 경로 독립 Gazebo 시험"
        verdict = ("등록한 창고 경로에서 학습 구성을 채택한다." if
                   report["operational_adoption"]["decision"] == "adopt_on_registered_warehouse" else
                   "기본 운용에 기존 B1을 유지한다.")
    if "preflight_report" in report.get("evidence", {}):
        title = ("# 여섯 번째 독립 Gazebo 시험" if "development_passage_reports" in report["evidence"] else
                 "# 다섯 번째 독립 Gazebo 시험")
    if "previous_unopened_study" in report.get("evidence", {}):
        title = "# 일곱 번째 독립 Gazebo 시험"
    scope_note = "B0는 같은 여덟 경로의 별도 참조 측정이다." if multiroute else "B0는 같은 네 경로의 별도 참조 측정이다."
    lines = [title, "", f"**{verdict}** 평가기의 원본 판정은 `{decision}`이다.",
             "", f"주 비교 {main['pairs_with_both_goals_confirmed']}/{pairs}쌍에서 양쪽 목표 수신이 확인됐다. "
             f"양쪽 결과가 모두 유효한 쌍은 {main['pairs_both_measured']}/{pairs}쌍이다. {scope_note}", "",
             "| 단계 | 최초 빌드 시작 KST | 계획 시행 | 목표 수신 | 원본 재채점 시행 | 발행 전 재시도 |",
             "| --- | --- | --- | --- | --- | --- |"]
    kst = timezone(timedelta(hours=9))
    for phase in phases:
        r = report[phase]
        started = datetime.fromtimestamp(r["session"]["started_unix"], kst).strftime("%Y-%m-%d %H:%M:%S")
        c = r["counts"]
        lines.append(f"| {phase} | {started} | {r['schedule_slots']} | {c.get('slots_with_goal',0)} | "
                     f"{c.get('measured_rows_rescored',0)} | {c.get('pre_dispatch_retries',0)} |")
    lines += ["", "각 경로의 원본 시행을 종료 사유별로 집계했다. B0는 별도 참조다.", "",
              "| 임무 | 구성 | 완료 | 접촉 | 시간 초과 | 도착 반경 밖 | 불명 | 발행 전 실패 | 미실행 |",
              "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    outcomes = ("success", "collision", "timeout", "arrival_outside_radius", "unknown", "pre_dispatch_failure", "missing")
    configurations = (("primary", "operational", "M6 후보"), ("primary", "b1", "B1"), ("reference", "b0", "B0"))
    for mission in main["raw_counts_by_mission"]:
        for phase, arm, label in configurations:
            counts = report[phase]["raw_counts_by_mission"][mission][arm]
            totals = " | ".join(str(counts.get(outcome, 0)) for outcome in outcomes)
            lines.append(f"| `{mission}` | {label} | {totals} |")
    labels = {"dynamic_completion": "동적 완료율", "all_contacts": "전체 접촉률",
              "static_completion": "정적 완료율", "static_timeout": "정적 시간 초과율"}
    def pp(x):
        return "산출 불가" if x is None else f"{100*x:+.1f}"
    lines += ["", "학습 구성에서 B1을 뺀 차이를 퍼센트포인트(%p)로 표시한다. 동적 임무 세 종류를 같은 비중으로 집계했다.", "",
              "| 물리 반경 | 지표 | 짝 차이 | 판정용 95% 구간 | 미측정 최악·최선 |", "| --- | --- | --- | --- | --- |"]
    for radius, metrics in ((0.25, main["metrics"]), (0.40, main["arrival_radius_sensitivity"])):
        for key, value in metrics.items():
            if key not in labels:
                continue
            ci = value["interval_95"]
            lo, hi = value["worst_best"]
            interval = "산출 불가" if ci is None else f"[{pp(ci[0])}, {pp(ci[1])}]"
            lines.append(f"| {radius:.2f}m | {labels[key]} | {pp(value['paired_estimate'])} | {interval} | [{pp(lo)}, {pp(hi)}] |")
    if multiroute:
        lines += ["", "정면 경로의 실제 측면 통과와 정지 상태 피격을 원자료에서 검산했다.", "",
                  "| 경로 | 구성 | 시행 | 측면 통과 | 통과 후 도착 | 접촉 | 정지피격 | 계측불명 |",
                  "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
        for mission in main["passages"]["by_route"]:
            for phase,arm,label in configurations:
                c = report[phase]["passages"]["by_route"][mission][arm]
                totals = " | ".join(str(c[k]) for k in ("scheduled","pass","pass_and_arrive","contact","stationary_contact","unmeasured"))
                lines.append(f"| `{mission}` | {label} | {totals} |")
        lines += ["", "[주 비교 교행별 실측](primary/passages.json) · [B0 교행별 실측](reference/passages.json)"]
    op = main["operational"]
    latency = "산출 불가" if op["max_inference_ms"] is None else f"{op['max_inference_ms']:.3f}ms"
    lines += ["", f"학습 구성 {op['measured']}회에서 DWA 복귀 총 {op['fallback_count']}회, "
              f"누적 {op['fallback_time_s']:.2f}초, 최대 추론 시간 {latency}, 기한 초과 {op['deadline_misses']}회였다. "
              f"양쪽 무접촉 도착을 비교할 수 있는 운송 시간은 {len(main['paired_success_times'])}쌍에서 얻었다.", "",
              "[주 비교 판정](primary/assessment.json) · [B0 참조 판정](reference/assessment.json) · "
              "[임무별 집계·목표 수신·불명 기록 및 원본 재검산](verification.json)", ""]
    if "preflight_report" in report.get("evidence", {}):
        lines += ["[여덟 출발점의 목표 발행 전 물리 검증](preflight/report.json)", ""]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("study", "primary-environment", "reference-environment", "out"):
        parser.add_argument("--"+name, type=Path, required=True)
    suites = parser.add_mutually_exclusive_group()
    suites.add_argument("--seventh", action="store_true", help="audit the separately qualified candidate on the unopened schedule")
    suites.add_argument("--sixth", action="store_true", help="audit the sixth study, newly qualified candidate and all goal-free starts")
    suites.add_argument("--worldchecked", action="store_true", help="audit the fifth study and all eight goal-free preflights")
    suites.add_argument("--multiroute", action="store_true", help="audit the registered 520-pair study")
    parser.add_argument("--primary-passage", type=Path, help="closed primary head-on measurements")
    parser.add_argument("--reference-passage", type=Path, help="closed B0 head-on measurements")
    suites.add_argument("--replication", action="store_true", help="audit the registered 256-pair independent study")
    args = parser.parse_args()
    four_gates = args.sixth or args.seventh
    spawn_study = args.worldchecked or four_gates
    passage_study = args.multiroute or spawn_study
    if passage_study != bool(args.primary_passage and args.reference_passage) or (not passage_study and (args.primary_passage or args.reference_passage)):
        parser.error("both physical passage reports are required for the multiroute publication only")
    require(not args.out.exists(), "use a new publication directory")
    primary = runner.read(args.study/"primary/plan.json")["plan"]["evidence"]
    revision = primary["autonomy_revision"]
    if args.replication or passage_study:
        if passage_study:
            import audit_multiroute
            if four_gates:
                if args.seventh:
                    from seventh import study
                else:
                    from sixth import study
                study_sources = ("experiments/m6/sixth/study.py", "experiments/m6/sixth/preflight.py",
                                 "experiments/m6/worldchecked/preflight.py", "experiments/m6/sixth/replay_storage.py")
                if args.seventh:
                    study_sources += ("experiments/m6/seventh/study.py", "experiments/m6/seventh/preflight.py",
                                      "experiments/m6/seventh/replay_storage.py", "scripts/m6/publish_confirmation.py")
            elif args.worldchecked:
                from worldchecked import study
                study_sources = ("experiments/m6/worldchecked/study.py", "experiments/m6/worldchecked/preflight.py")
            else:
                from multiroute import study
                study_sources = ("experiments/m6/multiroute/study.py",)
            for name in (*study_sources, "scripts/m6/audit_multiroute.py", study.PASSAGE_SCRIPT):
                require((ROOT/name).read_bytes() == runner.committed_file(revision, name), f"audit with acquisition version of {name}")
        else:
            from replication import study
        policy = runner.read(study.PROTOCOL)
        # Use the acquisition versions for raw ROS decoding, physical criteria and study inputs.
        for name in ("experiments/m2/mission_spec.py", "experiments/m2/scene.py", "experiments/m2/run_mission.py",
                     "scripts/m2/summarize_baseline.py", "experiments/m6/run_comparison.py", "experiments/m6/replication/study.py",
                     "experiments/m6/confirmation_study.py", "experiments/m5/candidate_set.py"):
            require((ROOT/name).read_bytes() == runner.committed_file(revision, name), f"audit with acquisition version of {name}")
        evidence = study.evidence_at(revision, primary["development_gate"]["path"], primary["operations_report"]["path"],
                                     policy, primary["docker_image_id"])
        scope = "M6 independent eight-route warehouse study" if passage_study else "M6 preregistered warehouse replication"
        if spawn_study:
            evidence = study.with_preflight(evidence,args.study/"preflight",policy,verify_raw=True)
            scope = ("M6 seventh independent warehouse study on previously unopened routes" if args.seventh else
                     "M6 sixth independent warehouse study with four candidate qualifications" if args.sixth else
                     "M6 fifth independent warehouse study with physical spawn verification")
    else:
        policy = runner.read(design.PROTOCOL)
        evidence = check_source(revision, primary["development_gate"]["path"], policy, primary["docker_image_id"])
        scope = "M6 follow-up fresh Gazebo confirmation"
    report = {"scope": scope, "evidence": evidence}
    seen_ids, seen_bags = set(), set()
    for mode, env in (("primary", args.primary_environment), ("reference", args.reference_environment)):
        folder = args.study/mode
        require((folder/"assessment.json").is_file(), f"{mode}: phase is not final")
        session = check_session(env, runner.read(folder/"plan.json"), policy, mode)
        report[mode] = verify_phase(folder, mode, policy, evidence, seen_ids, seen_bags)
        report[mode]["session"] = session
        if passage_study:
            passage_path = args.primary_passage if mode == "primary" else args.reference_passage
            report[mode]["passages"] = audit_multiroute.verify(folder,passage_path,policy,mode)
    if passage_study:
        report["operational_adoption"] = audit_multiroute.deployment(report, policy)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.out.parent) as temp:
        publication = Path(temp)/"publication"
        publication.mkdir()
        if spawn_study:
            item = evidence["preflight_report"]
            dest = publication/item["path"]
            dest.parent.mkdir()
            shutil.copyfile(args.study/item["path"],dest)
            require(runner.digest(dest)==item["sha256"], "changed preflight report during publication")
            if four_gates:
                registered = evidence["replay_storage"]
                storage_copy = publication/"storage.json"
                shutil.copyfile(ROOT/registered["path"],storage_copy)
                require(runner.digest(storage_copy) == registered["sha256"], "changed registered replay storage policy")
                if args.seventh:
                    previous = evidence["previous_unopened_study"]
                    closure_copy = publication/"sixth-qualification-closure.json"
                    shutil.copyfile(ROOT/previous["path"], closure_copy)
                    require(runner.file_hash(closure_copy) == previous["sha256"], "changed previous qualification closure")
                source = args.study/"preflight/qualification.json"
                qualification = dest.parent/"qualification.json"
                shutil.copyfile(source,qualification)
                require(runner.digest(qualification) == runner.read(dest)["qualification_sha256"],
                        "changed preflight candidate qualification during publication")
        for mode in ("primary", "reference"):
            (publication/mode).mkdir()
            if passage_study:
                path = args.primary_passage if mode == "primary" else args.reference_passage
                dest = publication/report[mode]["passages"]["file"]
                shutil.copyfile(path,dest)
                require(runner.file_hash(dest) == report[mode]["passages"]["sha256"], "changed after passage audit")
            for name in ARTIFACTS:
                dest = publication/mode/name
                shutil.copyfile(args.study/mode/name, dest)
                require(runner.digest(dest) == report[mode]["native_sha256"][name], f"changed during audit: {name}")
        runner.save(publication/"verification.json", report)
        (publication/"README.md").write_text(markdown(report, ("primary", "reference")))
        publication.rename(args.out)
    print(f"Published {report['primary']['native_decision']} under {args.out}.")


if __name__ == "__main__":
    main()
