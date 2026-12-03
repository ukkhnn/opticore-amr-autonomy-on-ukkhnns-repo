import math

import numpy as np
import pytest

from amr_learned_planner.core.route_guidance import RouteGuidance
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


ROUTE = [(0., 0.), (20., 0.)]
ANGLES = np.linspace(-math.pi, math.pi, 720)
VIEW = ANGLES, np.ones(720, dtype=bool), np.array([.25, 0.]), np.full(720, 8.)


def cloud(x, y):
    return np.column_stack((np.full(11, x), y + np.linspace(-.24, .24, 11)))


def tick(guide, now, surface, *, coverage=VIEW, path=ROUTE, stamp=None, robot=None):
    robot = robot or RobotState(0., 0., 0., .4, 0.)
    return guide.target(now, robot, path, path_state(path, robot, .65), path[-1], surface, (.45, 0.),
                        coverage=coverage, scan_stamp=now if stamp is None else stamp)


def acquire(sign, vx=0., vy=-.60, y=4.0):
    guide = RouteGuidance()
    for i in range(13):
        t = i * .1
        tick(guide, t, cloud(2.8 + vx*t, sign*(y + vy*t)))
    return guide


@pytest.mark.parametrize("sign", [-1., 1.])
def test_transverse_track_follows_the_departing_side_with_a_measured_sweep(sign):
    guide = acquire(sign)
    actor = cloud(2.8, sign*3.15)
    assert guide.crossing is not None
    v, w = tick(guide, 1.4, actor)
    assert guide.mode == 'CROSS' and 0. < v <= .45 and sign*w > 0.
    # A new A* steers toward the crossing return; the downstream aisle is unchanged.
    curved = [(0., 0.), (1., -.4*sign), (2.5, -.4*sign), (5., 0.), ROUTE[-1]]
    v, w = tick(guide, 1.5, actor, path=curved)
    assert v > 0. and w*sign > 0.
    wall = np.vstack((cloud(.7, .35*sign), actor))
    assert tick(guide, 1.6, wall) == (0., 0.)
    unknown = (ANGLES, VIEW[1], VIEW[2], np.full(720, .5))
    assert tick(guide, 1.7, actor, coverage=unknown) == (0., 0.)
    assert tick(guide, 2.5, actor, stamp=1.7) == (0., 0.)
    assert tick(guide, 2.6, actor, path=[(0., 0.), (0., 10.)]) == (0., 0.)


@pytest.mark.parametrize(("vx", "vy", "y"), [(0., 0., 4.), (-.7, -.1, 4.), (0., .65, 4.), (0., -.6, 7.)])
def test_unconfirmed_static_axial_departing_and_distant_objects_keep_the_route(vx, vy, y):
    assert acquire(1., vx, vy, y).crossing is None


def test_loss_of_crossing_track_holds_then_releases_without_a_blind_passing_command():
    guide = acquire(1.)
    for now in (1.3, 1.4, 1.5, 1.6, 1.7):
        assert tick(guide, now, np.empty((0, 2))) == (0., 0.)
    assert guide.crossing is None
    guide = acquire(1.)
    guide.reset()
    assert guide.crossing is None


def test_crossing_respects_a_learned_stop_and_checks_the_live_rejoin():
    guide = acquire(1.)
    robot = RobotState(0., 0., 0., .4, 0.)
    state = path_state(ROUTE, robot, .65)
    v, _ = guide.target(1.3, robot, ROUTE, state, ROUTE[-1], cloud(2.8, 3.20), (0., 0.),
                        coverage=VIEW, scan_stamp=1.3)
    assert guide.mode == 'CROSS' and v == 0.
    crossing = guide.crossing
    # Robot beyond the crossing, still on the acquired side. The actual
    # downstream route remains in the aisle. Its rejoin chord must be visible.
    robot = RobotState(3.8, .8, 0., .3, 0.)
    state = path_state(ROUTE, robot, .65)
    actor = cloud(-1., 2.4)
    blocked = np.vstack((actor, cloud(.6, -.3)))
    assert crossing.target(guide.oncoming, 1.3, 1.3, robot, ROUTE, state, blocked, VIEW)[0] == 'WAIT'
    assert crossing.target(guide.oncoming, 1.3, 1.3, robot, ROUTE, state, actor, VIEW)[0] == 'RELEASE'
