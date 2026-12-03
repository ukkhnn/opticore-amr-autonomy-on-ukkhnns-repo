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
