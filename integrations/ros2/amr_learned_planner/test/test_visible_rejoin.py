import math
from types import SimpleNamespace

import numpy as np
import pytest

from amr_learned_planner.core.visible_rejoin import VisibleRejoin
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


ANGLES = np.linspace(-math.pi, math.pi, 720)
VIEW = ANGLES, np.ones(720, dtype=bool), np.array([.25, 0.]), np.full(720, 8.)
ROBOT = RobotState(0., 0., 0., .4, 0.)


def route(side):
    return [(0., 0.), (1., side*.8), (2., side*1.3), (3., side*1.1), (8., side*1.1), (20., side*1.1)]


def tick(rejoin, path, *, now=2., stamp=2., coverage=VIEW, cloud=None, tracks=(), robot=ROBOT):
    if cloud is None:
        cloud = np.empty((0, 2))
    return rejoin.target(now, stamp, robot, path, path_state(path, robot, 1.35), cloud, coverage, tracks)


@pytest.mark.parametrize("side", [-1., 1.])
def test_measured_rejoin_ends_on_the_revised_path_and_releases_to_a_clear_straight_segment(side):
    rejoin = VisibleRejoin(np.array([-1., 0.]), np.array([1., 0.]), 1.)
    mode, target = tick(rejoin, route(side))
    assert mode == "REJOIN" and 4. < target[0] < 6. and target[1] == side*1.1
    assert tick(rejoin, [(0., 0.), (20., 0.)]) == (None, None)


def test_does_not_cut_a_blind_corner_or_step_into_a_predicted_crossing_track():
    rejoin = VisibleRejoin(np.array([-1., 0.]), np.array([1., 0.]), 1.)
    path = route(1)
    hidden = (*VIEW[:3], np.full(720, .60))
    assert tick(rejoin, path, coverage=hidden) == (None, None)
    wall = np.array([[.75, .16], [.76, .18], [.77, .20]])
    assert tick(rejoin, path, cloud=wall) == (None, None)
    pedestrian = SimpleNamespace(x=1.3, y=2.1, vx=0., vy=-.60, radius=.33, last_seen=2.)
    assert tick(rejoin, path, tracks=[pedestrian]) == (None, None)
    assert tick(rejoin, path)[0] == "REJOIN"
    assert tick(rejoin, path, stamp=1.) == ("WAIT", None)
    assert tick(rejoin, path, coverage=hidden) == ("WAIT", None)


def test_rejoin_authority_is_bounded_by_the_observed_passage_and_does_not_override_docking():
    rejoin = VisibleRejoin(np.array([-1., 0.]), np.array([1., 0.]), 1.)
    path = route(1)
    assert tick(rejoin, path, now=40., stamp=40.) == (None, None)
    assert tick(rejoin, path, robot=RobotState(8., 0., 0.)) == (None, None)
    assert tick(rejoin, [*path[:-1], (6., 1.1)]) == (None, None)
    assert tick(rejoin, [(0., 0.), (0., 1.), (-2., 1.), (-20., 0.)]) == (None, None)


def test_integrated_rejoin_preserves_the_learned_stop_and_releases_on_a_new_goal():
    from amr_learned_planner.core.route_guidance import RouteGuidance

    guide = RouteGuidance()
    guide.rejoin = VisibleRejoin(np.array([-1., 0.]), np.array([1., 0.]), 1.)
    path = route(1.)
    state = path_state(path, ROBOT, 1.35)
    v, w = guide.target(2., ROBOT, path, state, path[-1], np.empty((0, 2)), (0., 0.),
                        coverage=VIEW, scan_stamp=2.)
    assert guide.mode == 'REJOIN' and v == 0. and 0. < w <= .60
    guide.reset()
    assert guide.rejoin is None


@pytest.mark.parametrize('side', (-1., 1.))
def test_crossing_handoff_can_follow_a_long_astar_bend_only_on_the_observed_trailing_side(side):
    rejoin = VisibleRejoin(np.array([-1., 0.]), np.array([1., 0.]), 1.)
    path = [(-.3, 0.), (-.3, 1.4*side), (1., 2.5*side), (2.3, 4.2*side),
            (3.7, 4.3*side), (5.3, 2.9*side), (8., 2.9*side), (15., 2.9*side)]
    robot = RobotState(0., 0., .20*side, .2, 0.)
    state = path_state(path, robot, 1.35)
    crossing = SimpleNamespace(track_id=8, axis=np.array([1., 0.]), side=side)
    track = SimpleNamespace(track_id=8, x=2.9, y=.4*side, vx=0., vy=-.55*side, radius=.35, last_seen=2.)
    cloud = np.empty((0, 2))
    args = 2., 2., robot, path, state, cloud
    mode, anchor = rejoin.target(*args, VIEW, [track], crossing)
    assert mode == 'REJOIN' and np.linalg.norm(anchor) <= 6.
    assert anchor[0] > track.x+.65 and (anchor[1]-track.y)*side > track.radius+.49
    crossing.side = -side
    assert rejoin.target(*args, VIEW, [track], crossing)[0] != 'REJOIN'
    crossing.side = side
    hidden = (*VIEW[:3], np.full(720, 3.))
    assert rejoin.target(*args, hidden, [track], crossing)[0] != 'REJOIN'
    assert rejoin.target(*args, VIEW, [], crossing)[0] == 'WAIT'


def policy_node(view=VIEW):
    import fake_ros
    if not fake_ros.install():
        pytest.skip("requires fake clock")
    from amr_learned_planner.core.route_guidance import RouteGuidance
    from amr_learned_planner.m3_policy_node import M3PolicyNode
    from amr_lite.learning.stamped_io import StampedPolicyIO

    path = route(1.)
    node = M3PolicyNode.__new__(M3PolicyNode)
    node.clock_time = lambda: 2.
    node.consume_scans = lambda now: None
    node.odom_history = [(2., ROBOT)]
    node.hold = node.reached = False
    node.goal = (1., path[-1], "target")
    node.goal_tolerance_m = .10
    node.path_revision = 4
    node.route_compute_ms = .5
    node.params = {"operational": True}
    node.speed_cap, node.yaw_cap = .45, .60
    node.guidance = RouteGuidance()
    node.guidance.rejoin = VisibleRejoin(np.array([-1., 0.]), np.array([1., 0.]), 1.)

    def active_route(now):
        node.guidance_coverage = view
        return path, path[-1]

    node.active_route = active_route
    node.io = StampedPolicyIO()
    for t in (1.7, 1.8, 1.9, 2.):
        node.io.ingest_bins('amr1', 'lidar', t, np.linspace(.5, 4., 72) + (t - 1.7))
    node.navigation_scan = node.shield_scan = 2., (0., 0., 0.), np.empty((0, 2))
    node.tracker = SimpleNamespace(relative_tracks=lambda *args: [])
    node.shield = SimpleNamespace(settings={"track_min_speed": .1}, apply=lambda *args:
                                  SimpleNamespace(mode="STOP", v=0., w=0.))
    inputs, reports, traces = [], [], []
    def predict(vector):
        inputs.append(vector.copy())
        return np.array([0., 0.], dtype=np.float32)

    node.runtime = SimpleNamespace(predict=predict)
    node.publish = lambda *args: reports.append(args)
    node.trace = SimpleNamespace(tick=lambda *args, **kwargs: traces.append((args, kwargs)))
    return node, path, inputs, reports, traces


@pytest.mark.parametrize("visible", (True, False))
def test_policy_and_replay_use_one_currently_visible_route_with_the_original_scan_history(visible):
    node, path, inputs, reports, traces = policy_node(VIEW if visible else (*VIEW[:3], np.full(720, .60)))
    nominal = node.io.observe(2., 2., ROBOT, path)
    node.control()
    assert len(inputs) == len(reports) == len(traces) == 1
    trace, _ = traces[0]
    effective, observation = trace[3:5]
    assert effective[-1] == path[-1] and observation.stamps == nominal.stamps
    np.testing.assert_array_equal(inputs[0], observation.tensor)
    np.testing.assert_array_equal(inputs[0][:288], nominal.tensor[:288])
    np.testing.assert_array_equal(inputs[0][-5:-3], nominal.tensor[-5:-3])
    if visible:
        assert node.guidance.mode == "REJOIN"
        assert effective[:1] == [(ROBOT.x, ROBOT.y)] and 4. < effective[1][0] < 6.
        assert effective[1][1] == 1.1 and effective[2:] == path[-2:]
        assert observation.path.local_goal == pytest.approx(path_state(effective[:2], ROBOT, .65).local_goal)
        assert not np.array_equal(inputs[0][-8:], nominal.tensor[-8:])
    else:
        assert node.guidance.mode != "REJOIN" and effective == path
        np.testing.assert_array_equal(inputs[0], nominal.tensor)
    assert reports[0][5][0] > 0. and reports[0][6] == (0., 0.) and reports[0][8].mode == "STOP"


def test_cost_of_rejoin_observation_is_inside_the_command_deadline(monkeypatch):
    node, _, inputs, reports, traces = policy_node()
    from amr_learned_planner import m3_policy_node
    times = iter([10., 10.025, 10.027])
    monkeypatch.setattr(m3_policy_node.time, "perf_counter", lambda: next(times))
    node.control()
    assert len(inputs) == 1 and reports[0][2] == "INFERENCE_DEADLINE"
    assert reports[0][6] == (0., 0.) and reports[0][7] == pytest.approx(27.5)
    assert traces[0][1]["inference_ms"] == pytest.approx(2.)


def test_invalid_rejoin_observation_stops_before_prediction():
    from amr_lite.learning.stamped_io import ObservationSample

    node, path, inputs, reports, traces = policy_node()
    observe = node.io.observe
    node.io.observe = lambda now, stamp, robot, selected: (
        observe(now, stamp, robot, path) if selected == path else ObservationSample(None, (), "PATH_UNAVAILABLE"))
    node.control()
    assert len(inputs) == 0 and reports[0][1:3] == ("STOPPED", "PATH_UNAVAILABLE")
    assert traces[0][0][5:7] == (None, None)
