from types import SimpleNamespace

import numpy as np
import pytest

from amr_learned_planner.core.crossing_link import crossing_link, moving_clearance, register_crossing_route
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


@pytest.mark.parametrize("sign", [-1., 1.])
def test_registered_gate_needs_a_fresh_visible_forward_exit_after_passing_the_object(sign):
    robot = RobotState(0., 0., 0.)
    old = [(0., 0.), (2., .5*sign), (10., .5*sign), (20., 0.)]
    live = [(0., 0.), (.3, -1.9*sign), (2.2, -2.8*sign), (4.4, -1.25*sign), (10., -1.25*sign), (20., 0.)]
    registered = register_crossing_route(old, path_state(old, robot, .65))
    crossing = SimpleNamespace(registered=registered, side=sign, axis=np.array([1., 0.]), track_id=3, started=1.)
    track = SimpleNamespace(track_id=3, x=2., y=-1.4*sign, vx=0., vy=0., last_seen=3., radius=.35)
    angles = np.linspace(-np.pi, np.pi, 720)
    scan = (angles, np.ones(720, bool), np.array([.25, 0.]), np.full(720, 8.))

    def select(path=live, view=scan, tracks=(track,), points=np.empty((0, 2)), stamp=3.):
        return crossing_link(crossing, 3., stamp, robot, path, path_state(path, robot, .65), points, view, tracks)

    link = select()
    assert link and link[1] in list(map(tuple, registered)) and link[-1] == live[-1]
    assert link[1][0] > track.x + .84 and link[2][0] > link[1][0]
    assert np.isclose(link[2][1], -1.25*sign)
    assert select(path=[(0., 0.), (.1, -3.*sign), (-3., -3.*sign), (-12., -3.*sign)]) is None
    assert select(view=(*scan[:3], np.full(720, 2.))) is None
    assert select(points=np.array([[.9, .12*sign]])) is None
    assert select(tracks=()) is None
    assert select(stamp=2.) is None
    assert select(tracks=(SimpleNamespace(**{**vars(track), "last_seen": 2.9}),)) is None
    other = SimpleNamespace(track_id=11, x=4.1, y=.7*sign, vx=0., vy=0., last_seen=3., radius=.55)
    assert select(tracks=(track, other)) is None
    track.y = .3*sign
    assert select() is None


def test_second_track_predicted_to_enter_the_forward_exit_blocks_the_link():
    legs = np.array([[0., 0.], [2., 0.], [4., 0.], [5., 0.]])
    other = SimpleNamespace(x=3., y=-3., vx=0., vy=.45, radius=.25, last_seen=3.)
    assert not moving_clearance(legs, [other], 3.)
    other.vy = -.45
    assert moving_clearance(legs, [other], 3.)


@pytest.mark.parametrize("side", (-1., 1.))
def test_reobserve_the_original_same_goal_corridor_only_through_the_live_rejoin(side):
    from amr_learned_planner.core.route_guidance import RouteGuidance

    robot = RobotState(0., 0., 0.)
    goal = (20., side*.65)
    original = [(-2., side*.65), goal]
    live = [(0., 0.), (.3, -side*1.9), (2.2, -side*2.8), (4.4, -side*1.25), (10., -side*1.25), goal]
    blocked_gates = [(0., -side*.8), (15., -side*.8)]
    angles = np.linspace(-np.pi, np.pi, 720)
    view = (angles, np.ones(720, bool), np.array([.25, 0.]), np.full(720, 8.))
    centre = SimpleNamespace(track_id=3, x=2., y=-side*.95, vx=0., vy=0., radius=.35, last_seen=3.)
    def prepare(previous, *, route=live, stamp=3., coverage=view, points=np.empty((0, 2))):
        guide = RouteGuidance()
        guide.oncoming.target = lambda *args: (None, None)
        guide.oncoming.tracker.tracks = [centre]
        guide.oncoming.stamp = stamp
        guide.crossing = SimpleNamespace(
            track_id=3, origin=np.array([-.5, 0.]), axis=np.array([1., 0.]), side=side, started=1.,
            registered=register_crossing_route(blocked_gates, path_state(blocked_gates, robot, .65)),
            target=lambda *args: ("REPLAN", None))
        guide.select_corridor(3., robot, route, previous, points, coverage[:2], scan_stamp=stamp)
        plan = guide.prepare(3., robot, route, path_state(route, robot, .65), goal, points,
                             coverage=coverage, scan_stamp=3.)
        return plan, guide

    assert prepare(None)[0] == (0., 0.)
    plan, guide = prepare(original)
    assert guide.mode == "REJOIN" and plan.policy_path[1][1] == pytest.approx(side*.65)
    assert plan.policy_path[-1] == goal and plan.policy_path[2][1] == pytest.approx(-side*1.25)
    guide.reset()
    assert guide.crossing_corridor is None and guide.crossing is None
    assert prepare(original, stamp=2.9)[0] == (0., 0.)
    assert prepare([(-2., side*2.5), (20., side*2.5)])[0] == (0., 0.)
    assert prepare([(-2., side*.65), (3., side*1.8), goal])[0] == (0., 0.)
    assert prepare(original, coverage=(*view[:3], np.full(720, 2.)))[0] == (0., 0.)
    assert prepare(original, points=np.array([[1., side*.25]]))[0] == (0., 0.)
    assert prepare(original, route=[(0., 0.), (0., -side*5.), (-5., -side*5.), goal])[0] == (0., 0.)
