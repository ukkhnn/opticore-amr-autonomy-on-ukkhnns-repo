import math

import numpy as np
import pytest

from amr_learned_planner.core.route_guidance import RouteGuidance
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


ROUTE = [(0., 0.), (18., 0.)]
ANGLES = np.linspace(-math.pi, math.pi, 720)
VIEW = ANGLES, np.ones(720, dtype=bool), np.array([.25, 0.]), np.full(720, 8.)


def returns(x, y):
    return np.column_stack((np.full(11, x), y + np.linspace(-.19, .19, 11)))


def tick(guide, t, cloud, *, stamp=None, view=VIEW, route=ROUTE, pose=None):
    robot = pose or RobotState(0., 0., 0., .42, 0.)
    return guide.target(t, robot, route, path_state(route, robot, .65), route[-1],
                        cloud, (.45, 0.), coverage=view, scan_stamp=t if stamp is None else stamp)


def approaching(guide, sign, *, vx=-.75, vy=.14):
    for i in range(13):
        t = i * .1
        cloud = returns(7.5 + vx*t, sign*(.72 - vy*t))
        command = tick(guide, t, cloud)
    return command


@pytest.mark.parametrize('side', (-1, 1))
def test_diagonal_approach_uses_the_side_the_obstacle_is_leaving(side):
    guide = RouteGuidance()
    _, yaw = approaching(guide, side)
    assert guide.oncoming.track_id is not None
    assert guide.mode == 'PASS' and yaw * side > 0.
    assert guide.oncoming.offset * side > 0.
    # A temporary new A* tangent leaves the physically selected side intact.
    curved = [(0., 0.), (2., .3*side), (6., 0.), (18., 0.)]
    v, w = tick(guide, 1.3, returns(6.525, side*.53), route=curved)
    assert v > 0. and w * side > 0.
    # A closed or unseen departure chord may issue neither a drive nor a pivot.
    wall = np.vstack((returns(1., side*.55), returns(6.45, side*.52)))
    assert tick(guide, 1.4, wall) == (0., 0.)
    assert tick(guide, 1.5, returns(6.375, side*.51), view=(ANGLES, ~VIEW[1], *VIEW[2:])) == (0., 0.)
    assert tick(guide, 1.6, returns(6.3, side*.50), route=[(0., 0.), (0., 12.)]) == (0., 0.)
    assert tick(guide, 2.3, returns(5.8, side*.40), stamp=1.6) == (0., 0.)


@pytest.mark.parametrize(('vx', 'vy'), [(0., 0.), (-.75, 0.), (.7, .14), (-.12, .7)])
def test_static_axial_receding_and_cross_traffic_keep_existing_guidance(vx, vy):
    guide = RouteGuidance()
    approaching(guide, 1, vx=vx, vy=vy)
    assert guide.oncoming.track_id is None


def test_reused_or_discontinuous_scan_cannot_establish_velocity():
    guide = RouteGuidance()
    for i in range(9):
        t = i * .05
        tick(guide, t, returns(7.5 - t, .55 - .14*t), stamp=0.)
    assert [len(history) for history in guide.oncoming.history.values()] == [1]
    tick(guide, 1., returns(6.5, .41))
    assert guide.oncoming.track_id is None
    assert [len(history) for history in guide.oncoming.history.values()] == [1]
