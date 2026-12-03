from types import SimpleNamespace

import numpy as np
import pytest

from amr_learned_planner.core.static_aisle_return import static_aisle_return
from amr_learned_planner.core.visible_rejoin import VisibleRejoin
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


@pytest.mark.parametrize("sign", (-1., 1.))
def test_return_requires_a_passed_measured_corner_an_open_connection_and_a_shorter_same_goal_aisle(sign):
    robot = RobotState(2.2, -1.9*sign, 0.)
    original = [(-3., 0.), (12., 0.), (36., 0.)]
    live = [(2.2, -1.9*sign), (20., -1.9*sign), (21., 0.), (36., 0.)]
    rejoin = VisibleRejoin(np.zeros(2), np.array([1., 0.]), 3., flank_edge=-.78*sign)
    side = np.column_stack((np.linspace(.1, 1.6, 40), np.full(40, -.78*sign)))
    back = np.column_stack((np.full(20, 1.6), sign*np.linspace(-.70, .50, 20)))
    face = np.vstack((side, back))
    scan = np.linspace(-np.pi, np.pi, 720), np.ones(720, bool), np.array([.25, 0.]), np.full(720, 8.)

    def select(route=live, r=robot, points=face, coverage=scan, tracks=(), stamp=5.):
        local = points - [r.x, r.y]
        return static_aisle_return(rejoin, original, 5., stamp, r, route, path_state(route, r, .65),
                                   local, coverage, tracks)

    selected = select()
    assert selected and selected[1][0] > robot.x + 2.5 and selected[1][1] == 0.
    assert selected[2:] == original[1:]
    assert select(points=side) is None
    assert select(points=back) is None
    assert select(r=RobotState(1.85, robot.y, 0.)) is None
    assert select(route=original) is None
    assert select(route=[live[0], (7., 0.), *live[1:]]) is None
    assert select(route=[live[0], live[1], (36., -1.9*sign)]) is None
    assert select(coverage=(*scan[:3], np.full(720, 2.))) is None
    assert select(stamp=4.) is None
    obstacle = SimpleNamespace(x=5., y=-.85*sign, vx=0., vy=0., last_seen=5., radius=.35)
    assert select(tracks=[obstacle]) is None
