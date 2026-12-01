"""Operational ROS callbacks driven by stamped development fixtures."""
import json
import math

import pytest

import fake_ros

INSTALLED = fake_ros.install()
pytestmark = pytest.mark.skipif(not INSTALLED, reason="requires fake clock")


def string(value):
    msg = fake_ros.String()
    msg.data = value
    return msg


def goal(node, t):
    fake_ros.Clock.time = t
    msg = fake_ros.PoseStamped()
    msg.header.frame_id = "map"
    node.deliver("goal_pose", msg)
    return node.goal_id


def tick(node, t, **updates):
    fake_ros.Clock.time = t
    data = {"stamp": t, "goal_id": node.goal_id, "path_stamp": node.goal_stamp, "odom_stamp": t,
            "shield_scan_stamp": t, "support_ready": True, "odom_xy": [0, 0],
            "command": [0.22, -0.20], "faults": [], "healthy": True, "status": "NORMAL", **updates}
    node.deliver("learned_planner/health", string(json.dumps(data)))
    return fire(node)


def fire(node):
    node.fire(0.05)
    state = json.loads(node.publishers["cmd_arbiter/state"].messages[-1].data)
    msg = node.publishers["cmd_vel"].messages[-1]
    assert node.publishers["dwa/status"].messages
    return state["state"], (msg.linear.x, msg.angular.z)


def dwa(node, t, v=0.8, w=-1.2):
    fake_ros.Clock.time = t
    cmd = fake_ros.Twist()
    cmd.linear.x, cmd.angular.z = v, w
    node.deliver("dwa_fallback/cmd_vel", cmd)


@pytest.fixture
def node():
    from amr_learned_planner.operational_arbiter_node import OperationalArbiter
    fake_ros.Node.parameter_overrides = {}
    fake_ros.Clock.time = 1.
    return OperationalArbiter()


def test_replace_cancel_and_ignore_old_reports(node):
    first = goal(node, 1.)
    moving = ("LEARNED", (0.22, -0.2))
    assert tick(node, 1.1) == moving
    second = goal(node, 1.2)
    assert second != first
    assert tick(node, 1.25, goal_id=first, status="REACHED") == ("WAIT_INPUT", (0., 0.))
    node.deliver("cancel_goal", string(first))
    assert tick(node, 1.3) == moving
    node.deliver("cancel_goal", string(second))
    assert tick(node, 1.4) == ("CANCELLED", (0., 0.))
    goal(node, 1.6)
    assert tick(node, 1.7) == moving
    fake_ros.Clock.time = 0.
    assert fire(node) == ("WAIT_INPUT", (0., 0.))
    assert node.goal_id is None


def test_followup_blockage_wait_requires_fresh_observation_and_expires_at_goal_deadline(node):
    node.followup_navigation = True
    goal(node, 1.)
    blocked = {"navigation_mode": "WAIT_CLEARANCE", "target": [0., 0.], "shield_mode": "PASS"}
    assert tick(node, 2., **blocked) == ("WAIT_CLEARANCE", (0., 0.))
    assert tick(node, 22., **blocked) == ("WAIT_CLEARANCE", (0., 0.))
    assert tick(node, 22.1, **blocked, shield_scan_stamp=21.)[0] == "WAIT_INPUT"
    assert tick(node, 22.2, path_stamp=22.1) == ("LEARNED", (.22, -.2))
    yielding = {**blocked, "shield_mode": "AVOID", "command": [0., .35]}
    assert tick(node, 22.3, path_stamp=22.2, **yielding) == ("LEARNED", (0., .35))
    assert tick(node, 121., **blocked) == ("BLOCKED_TIMEOUT", (0., 0.))


def test_followup_wait_cannot_replace_measured_progress_by_default(node):
    goal(node, 1.)
    data = {"navigation_mode": "WAIT_CLEARANCE", "target": [0., 0.], "command": [0., 0.]}
    assert tick(node, 1.1, **data)[0] == "LEARNED"
    assert tick(node, 17., **data)[0] == "BLOCKED_TIMEOUT"


def test_measured_initial_turn_toward_route_counts_as_progress_within_eight_seconds(node):
    node.followup_navigation = True
    goal(node, 1.)
    rotate = dict(navigation_mode="ALIGN", shield_mode="PASS", command=[0., .60])
    for t, yaw, error in ((1.1, 2.9, 3.1), (2.1, -2.8, 2.52), (3.1, -2.2, 1.92), (4.2, -1.85, 1.58)):
        assert tick(node, t, odom_yaw_rad=yaw, navigation_turn_error_rad=error, **rotate)[0] == "LEARNED"
    # Elapsed time alone does not credit another rotation late in the mission.
    assert tick(node, 9.5, odom_yaw_rad=-1., navigation_turn_error_rad=1.35, **rotate)[0] == "WAIT_REPLAN"
    assert tick(node, 9.6, odom_yaw_rad=-.9, navigation_turn_error_rad=1.35, **rotate)[0] == "WAIT_REPLAN"


@pytest.mark.parametrize("opt_in,yaw,error,shield", [
    (True, 0., 2., "PASS"), (True, .9, 3., "PASS"), (True, -.9, 2., "PASS"),
    (True, .9, 2., "CLAMP"), (False, .9, 2., "PASS"),
])
def test_yaw_or_aim_alone_cannot_acknowledge_rotation(node, opt_in, yaw, error, shield):
    node.followup_navigation = opt_in
    goal(node, 1.)
    rotate = dict(navigation_mode="ALIGN", shield_mode=shield, command=[0., .60])
    tick(node, 1.1, odom_yaw_rad=0., navigation_turn_error_rad=3., **rotate)
    assert tick(node, 4.2, odom_yaw_rad=yaw, navigation_turn_error_rad=error, **rotate)[0] == "WAIT_REPLAN"


def test_policy_fault_dwell_fallback_recovery_and_stale_hard_stop(node):
    goal(node, 1.)
    assert tick(node, 1.1)[0] == "LEARNED"
    fault = dict(faults=["INFERENCE_DEADLINE"], healthy=False, status="STOPPED", command=[0., 0.])
    dwa(node, 1.19)
    assert tick(node, 1.2, **fault) == ("FALLBACK_HOLD", (0., 0.))
    assert tick(node, 1.51, **fault) == ("FALLBACK_HOLD", (0., 0.))
    dwa(node, 1.52)
    assert tick(node, 1.55, **fault) == ("FALLBACK", (0.45, -0.6))
    dwa(node, 1.56)
    assert tick(node, 1.6, odom_stamp=0.8, **fault) == ("WAIT_INPUT", (0., 0.))
    assert tick(node, 1.65, **fault) == ("FALLBACK_HOLD", (0., 0.))
    dwa(node, 2.)
    assert tick(node, 2.05, **fault)[0] == "FALLBACK"
    assert tick(node, 2.1)[0] == "FALLBACK"
    for i in range(1, 12):
        t = 2.1 + 0.1 * i
        dwa(node, t)
        last = tick(node, t)
    assert last == ("LEARNED", (0.22, -0.2))
    fake_ros.Clock.time = 3.5
    assert fire(node) == ("WAIT_INPUT", (0., 0.))


def test_replan_requires_new_goal_aligned_path_and_progress(node):
    goal(node, 1.)
    assert tick(node, 1.1)[0] == "LEARNED"
    assert tick(node, 4.15) == ("WAIT_REPLAN", (0., 0.))
    assert node.publishers["dwa/status"].messages[-1].data == "DYNAMIC_BLOCKED"
    assert tick(node, 4.2, path_stamp=4.0)[0] == "WAIT_REPLAN"
    assert tick(node, 4.3, path_stamp=4.25)[0] == "LEARNED"
    assert tick(node, 4.4, odom_xy=[0.18, 0.], path_stamp=4.25)[0] == "LEARNED"
    assert node.request_stamp is None
    assert tick(node, 7.5, odom_xy=[0.18, 0.], path_stamp=4.25)[0] == "WAIT_REPLAN"
    assert tick(node, 19.5, odom_xy=[0.18, 0.], path_stamp=19.4) == ("BLOCKED_TIMEOUT", (0., 0.))
    assert tick(node, 19.6, status="REACHED")[0] == "BLOCKED_TIMEOUT"
    goal(node, 20.)
    assert tick(node, 20.2, status="REACHED") == ("REACHED", (0., 0.))


@pytest.mark.parametrize("bad", [
    dict(support_ready=False), dict(shield_scan_stamp=-1.),
    dict(path_stamp=0.5), dict(odom_xy=[float("nan"), 0.0]),
    dict(faults=["SCAN_STALE"], healthy=False), dict(command=[0.1, float("nan")]),
])
def test_shared_input_failures_stop_both_sources(node, bad):
    goal(node, 1.)
    dwa(node, 1.1)
    assert tick(node, 1.15, **bad) == ("WAIT_INPUT", (0., 0.))


def test_recorder_finishes_only_matching_terminal():
    from amr_learned_planner.core.recorder import EpisodeRecorder
    recorder = EpisodeRecorder()
    recorder.on_contact(0.99, False, "gazebo_contacts", count=0, epoch=0)
    recorder.start(1., (1., 0.), goal_id="map:1.000000000")
    snapshot = {"state":"CANCELLED", "mode":"learned", "goal_id":"map:0.000000000"}
    recorder.on_arbiter(1.05, snapshot)
    assert not recorder.rows
    recorder.on_arbiter(1.1, {**snapshot, "goal_id":"map:1.000000000"})
    assert not recorder.rows
    recorder.on_contact(1.12, False, "gazebo_contacts", count=0, epoch=0)
    assert recorder.rows[-1]["ended"] == 1.1 and recorder.rows[-1]["collision_known"] == 1
    assert recorder.rows[-1]["termination_reason"] == "CANCELLED"
    assert recorder.rows[-1]["success"] == 0


def test_missing_route_requests_astar_and_ends_when_unresolved(node):
    goal(node, 1.)
    invalid_path = dict(path_waiting=True, support_ready=False,
                        healthy=False, faults=["PATH_UNAVAILABLE"], status="STOPPED")
    assert tick(node, 1.1, **invalid_path)[0] == "WAIT_PATH"
    assert tick(node, 4.2, **invalid_path)[0] == "WAIT_REPLAN"
    assert node.publishers["dwa/status"].messages[-1].data == "DYNAMIC_BLOCKED"
    assert tick(node, 16.2, **invalid_path)[0] == "PATH_TIMEOUT"


@pytest.mark.parametrize("mismatch", [
    dict(faults=["PATH_UNAVAILABLE"], path_waiting=True, support_ready=False),
    dict(faults=["OUTSIDE_DEVELOPMENT_CORRIDOR"], support_ready=True),
])
def test_missing_or_unusable_route_requires_a_post_request_path(node, mismatch):
    goal(node, 1.)
    assert tick(node, 1.1, healthy=False, **mismatch)[0] == "WAIT_PATH"
    assert tick(node, 4.2, healthy=False, **mismatch)[0] == "WAIT_REPLAN"
    assert tick(node, 4.3, path_stamp=4.0)[0] == "WAIT_REPLAN"
    assert tick(node, 4.4, path_stamp=4.35)[0] == "LEARNED"


def test_sensor_glitch_and_odometry_drift_cannot_acknowledge_pending_replan(node):
    goal(node, 1.)
    tick(node, 1.1)
    assert tick(node, 4.2)[0] == "WAIT_REPLAN"
    assert tick(node, 4.3, odom_xy=[0.2, 0.0])[0] == "WAIT_REPLAN"
    assert tick(node, 4.4, healthy=False, faults=["SCAN_STALE"], shield_scan_stamp=2.)[0] == "WAIT_INPUT"
    assert tick(node, 4.5, odom_xy=[0.2, 0.0])[0] == "WAIT_REPLAN"
    assert tick(node, 4.6, odom_xy=[0.2, 0.0], path_stamp=4.55)[0] == "LEARNED"


def test_operational_fault_controls_reject_partial_updates_and_allow_recovery():
    from collections import deque
    from types import SimpleNamespace
    from amr_learned_planner.m3_policy_node import M3PolicyNode

    policy = M3PolicyNode.__new__(M3PolicyNode)
    policy.params = {"operational": False}
    policy.pending_scans = deque()
    policy.namespace = "amr1"
    policy.scan_frames = ("amr1/lidar_link",)
    def setting(name, value):
        return SimpleNamespace(name=name, value=value)

    drop = setting("diagnostic_drop_scans", True)
    latency = setting("diagnostic_inference_delay_ms", 35.0)
    assert not policy.update_diagnostics([drop]).successful
    policy.params["operational"] = True
    assert not policy.update_diagnostics([drop, setting(latency.name, float("nan"))]).successful
    assert drop.name not in policy.params
    assert policy.update_diagnostics([drop, latency]).successful
    scan = fake_ros.LaserScan()
    scan.header.frame_id = "amr1/lidar_link"
    policy.receive_scan(scan)
    assert not policy.pending_scans
    assert policy.update_diagnostics([setting(drop.name, False), setting(latency.name, 0.0)]).successful
    policy.receive_scan(scan)
    assert len(policy.pending_scans) == 1


def test_operational_and_policy_goals_share_clock_epoch_and_future_filter(node):
    from collections import deque
    from amr_learned_planner.m3_policy_node import M3PolicyNode

    policy = M3PolicyNode.__new__(M3PolicyNode)
    policy.goal = policy.path = policy.odom = policy.last_clock = None
    policy.path_revision = 0
    policy.odom_history = deque()
    policy.reset_history = lambda: None

    def dispatch(t, stamp):
        fake_ros.Clock.time = t
        msg = fake_ros.PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp.sec, msg.header.stamp.nanosec = stamp, 0
        node.deliver("goal_pose", msg)
        policy.receive_goal(msg)

    dispatch(10., 10)
    dispatch(10.1, 100)
    assert policy.goal[2] == node.goal_id == "map:10.000000000"
    fake_ros.Clock.time = 10.1
    path = fake_ros.Path()
    path.header.stamp.sec = 999
    policy.receive_path(path)
    assert policy.path is None
    dispatch(0., 0)
    assert policy.goal[2] == node.goal_id == "map:0.000000000"
    assert node.clock_time() == policy.clock_time() == 0.
    assert policy.goal[2] == node.goal_id


def test_goal_scoped_health_counts_each_missed_deadline_and_stale_input_fault():
    from amr_learned_planner.core.recorder import EpisodeRecorder
    recorder = EpisodeRecorder()
    recorder.on_contact(0.99, False, "gazebo_contacts", count=0, epoch=0)
    recorder.start(1., (1., 0.), goal_id="map:1.000000000")
    fault = {"goal_id":"map:1.000000000", "stamp":1.05,
             "faults":["INFERENCE_DEADLINE"], "inference_ms":29.25}
    recorder.on_health(1.05, {**fault, "goal_id":"old"})
    recorder.on_health(1.05, fault)
    recorder.on_health(1.06, fault)
    recorder.on_health(1.15, {**fault, "stamp":1.14, "faults":["ODOM_STALE"], "inference_ms":None})
    row = recorder.finish(1.2, "INTERRUPTED")
    assert row["deadline_misses"] == 1 and row["max_inference_ms"] == 29.25
    assert row["faults"] == "INFERENCE_DEADLINE;ODOM_STALE"


def test_refresh_same_destination_keeps_scans_but_requires_a_new_path():
    from unittest.mock import Mock
    from amr_learned_planner.m3_policy_node import M3PolicyNode

    policy = M3PolicyNode.__new__(M3PolicyNode)
    policy.params = {"operational": True}
    policy.clock_time = lambda: 2.
    policy.goal = (1., (3., 0.), "map:1.000000000")
    policy.path = (1.5, [(2., 0.), (3., 0.)])
    policy.reset_history = Mock()
    msg = fake_ros.PoseStamped()
    msg.header.frame_id = "map"
    msg.header.stamp.sec = 2
    msg.pose.position.x = 3.
    policy.receive_goal(msg)
    assert policy.goal[2] == "map:2.000000000" and not policy.path_matches_goal(2.)
    policy.reset_history.assert_not_called()
    msg.header.stamp.nanosec = 1
    msg.pose.position.x = 4.
    policy.receive_goal(msg)
    policy.reset_history.assert_called_once()


def test_return_path_uses_real_heading_and_finite_corridor():
    from amr_lite.envs.dynamics import RobotState
    from amr_lite.planning.path_utils import path_state
    from amr_learned_planner.m3_policy_node import M3PolicyNode

    policy = M3PolicyNode.__new__(M3PolicyNode)
    policy.params = {"operational": True}
    fake_ros.Clock.time = 2.
    policy.clock_time = lambda: 2.
    policy.goal = (1., (0., 0.), "map:1.000000000")
    policy.path = None
    policy.path_revision = 0
    msg = fake_ros.Path()
    msg.header.frame_id = "map"
    for x in (6., 6., 6., 5.95, 5.95, 0., 0.):
        pose = fake_ros.PoseStamped()
        pose.pose.position.x = x
        msg.poses.append(pose)
    policy.receive_path(msg)
    assert policy.path_matches_goal(2.)
    assert policy.path[1] == ((6., 0.), (5.95, 0.), (0., 0.))
    for x, outside in ((6.1, False), (7.1, True), (-1.1, True)):
        robot = RobotState(x, 0., 0., 0., 0.)
        state = path_state(policy.path[1], robot, 0.65)
        assert math.cos(state.heading_error) == pytest.approx(-1.)
        assert state.cross_track_error == pytest.approx(0.)
        assert policy.outside_corridor(robot, state) is outside

    msg.poses = msg.poses[-2:]
    policy.receive_path(msg)
    assert not policy.path_matches_goal(2.)


@pytest.mark.parametrize("hit", [False, True])
def test_contact_samples_straddle_a_late_goal_callback(hit):
    from amr_learned_planner.core.recorder import EpisodeRecorder

    recorder = EpisodeRecorder()
    recorder.on_contact(.98, False, "gazebo_contacts", count=0, epoch=0)
    recorder.on_contact(1.03, hit, "gazebo_contacts", count=int(hit), epoch=0)
    recorder.start(1., (2., 0.), goal_id="g", received_at=1.04)
    if not hit:
        recorder.on_arbiter(1.05, {"goal_id":"g", "state":"CANCELLED", "mode":"learned"})
        recorder.on_contact(1.08, False, "gazebo_contacts", count=0, epoch=0)
    row, = recorder.rows
    assert row["collision_known"] == 1
    assert row["termination_reason"] == ("COLLISION" if hit else "CANCELLED")


def test_applied_feedback_follows_only_the_current_goal_learned_unshielded_twist(node):
    from types import SimpleNamespace
    from amr_learned_planner.m3_policy_node import M3PolicyNode

    policy = M3PolicyNode.__new__(M3PolicyNode)
    policy.goal = (1., (2., 0.), goal(node, 1.))
    policy.guidance = None
    policy.speed_cap, policy.yaw_cap = .45, .6
    policy.clock_time = lambda: fake_ros.Clock.time
    policy.reset_slew(1.)
    proposal = SimpleNamespace(command=(.09, .075), target=(.45, -.6))
    policy.slew_command(1.05, proposal)
    assert tick(node, 1.10, shield_mode="PASS", command=[.22, .45])[0] == "LEARNED"
    ack = node.state_pub.messages[-1]
    actual = node.cmd.messages[-1]
    assert json.loads(ack.data)["command"] == [actual.linear.x, actual.angular.z]
    policy.receive_applied(ack)
    assert policy.slew_command(1.104, proposal) == pytest.approx((.27,.375))

    # Even if the measured EKF rate stays positive, ten consecutive applied
    # outputs carry the physical ramp through zero without exceeding 1.5 rad/s².
    v, w = .27, .375
    for i in range(1, 11):
        t = 1.104 + i * .05
        tick(node, t, shield_mode="PASS", command=[v,w])
        policy.receive_applied(node.state_pub.messages[-1])
        new_v, new_w = policy.slew_command(t, proposal)
        assert -.075001 <= new_w - w <= 0
        assert 0 <= new_v <= .45
        v, w = new_v, new_w
    assert w == pytest.approx(-.375)

    # Fallback, shield changes, replaced goals and stale inputs all re-anchor.
    for i, bad in enumerate([{"state":"FALLBACK", "active":"dwa"}, {"shield_mode":"BRAKE"},
                             {"goal_id":"other"}, {"command":[.3,1.5]}]):
        t = 2. + i * .2
        tick(node, t, shield_mode="PASS")
        raw = json.loads(node.state_pub.messages[-1].data)
        policy.receive_applied(string(json.dumps({**raw,**bad})))
        assert policy.slew_command(t, proposal) == proposal.command
        # Reordered healthy reports generated before the fault cannot re-arm the ramp.
        policy.receive_applied(string(json.dumps(raw)))
        assert policy.applied is None
    tick(node, 3., shield_mode="PASS")
    policy.receive_applied(node.state_pub.messages[-1])
    policy.slew_tick = 3.18
    assert policy.slew_command(3.2, proposal) == proposal.command


def test_followup_ignores_a_late_ack_without_restarting_the_stop_epoch(node):
    from amr_learned_planner.m3_policy_node import M3PolicyNode

    policy = M3PolicyNode.__new__(M3PolicyNode)
    goal_id = goal(node, 1.)
    policy.goal = (1., (2., 0.), goal_id)
    policy.guidance = object()
    policy.speed_cap, policy.yaw_cap = .45, .6
    policy.clock_time = lambda: fake_ros.Clock.time
    policy.reset_slew(1.)

    def acknowledge(stamp, report, **changes):
        fake_ros.Clock.time = stamp
        state = {"stamp": stamp, "report_stamp": report, "goal_id": goal_id,
                 "state": "LEARNED", "active": "learned", "shield_mode": "PASS",
                 "command": [0., -.075], **changes}
        policy.receive_applied(string(json.dumps(state)))

    for stop in ({"state": "WAIT_INPUT"}, {"state": "FALLBACK", "active": "dwa"},
                 {"shield_mode": "STOP"}, {"goal_id": "another-goal"}):
        t = policy.authority_stamp + .2
        acknowledge(t, t - .05, **stop)
        assert policy.slew_epoch == t and policy.applied is None
        acknowledge(t + .05, t)
        assert policy.slew_epoch == t and policy.applied is None
        # A delayed earlier arbiter state cannot restore authority either.
        acknowledge(t + .02, t + .01)
        assert policy.applied is None and policy.authority_stamp == t + .05
        acknowledge(t + .10, t + .05)
        assert policy.applied == (t + .10, (0., -.075))


def test_hybrid_route_computation_counts_toward_the_command_deadline(monkeypatch):
    from types import SimpleNamespace
    import numpy as np
    from amr_learned_planner import m3_policy_node as module
    from amr_lite.envs.dynamics import RobotState
    from amr_lite.learning.stamped_io import ObservationSample, StampedPolicyIO

    node = module.M3PolicyNode.__new__(module.M3PolicyNode)
    node.clock_time = lambda: 1.
    node.consume_scans = lambda now: None
    node.odom_history = [(1., RobotState(0., 0., 0.))]
    node.hold = node.reached = False
    node.goal = (0., (8., 0.), "goal")
    node.goal_tolerance_m = .1
    node.path_revision = 1
    node.active_route = lambda now: ([(0., 0.), (8., 0.)], (8., 0.))
    node.route_compute_ms = 24.
    node.guidance = object()
    node.navigation_scan = None
    node.params = {}
    node.io = StampedPolicyIO()
    node.io.observe = lambda *args: ObservationSample(np.zeros(296), (1.,), None)
    node.runtime = SimpleNamespace(predict=lambda obs: np.array([0., 0.]))
    times = iter([100., 100.002])
    monkeypatch.setattr(module.time, "perf_counter", lambda: next(times))
    reports, traces = [], []
    node.publish = lambda *args: reports.append(args)
    node.trace = SimpleNamespace(tick=lambda *args, **kwargs: traces.append((args, kwargs)))
    node.control()
    assert reports[0][2] == "INFERENCE_DEADLINE" and reports[0][6] == (0., 0.)
    assert reports[0][7] == pytest.approx(26.)
    assert traces[0][1]["inference_ms"] == pytest.approx(2.)
    assert traces[0][0][6].fault is None
