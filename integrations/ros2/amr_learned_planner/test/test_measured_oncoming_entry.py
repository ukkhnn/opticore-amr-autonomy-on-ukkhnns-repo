import math
from types import SimpleNamespace

import numpy as np
import pytest

from amr_learned_planner.core.route_guidance import OncomingPass, PassingAisle
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


@pytest.mark.parametrize("heading", [0., 2.1])
@pytest.mark.parametrize("open_side", [-1., 1.])
def test_axial_track_without_incumbent_enters_the_only_clear_lane(heading, open_side):
    guide = OncomingPass()
    robot = RobotState(4., 3., heading)
    axis = np.array([math.cos(heading), math.sin(heading)])
    path = [(robot.x, robot.y), tuple([robot.x, robot.y] + 15. * axis)]
    state = path_state(path, robot, .65)
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(720, dtype=bool), np.array([.25, 0.]), np.full(720, 8.)
    shelf = np.column_stack((np.linspace(1.8, 3.5, 20), np.full(20, -.88 * open_side)))
    def observe(t, shelf_points, rays):
        obj = np.column_stack((np.full(11, 7.7 - .75 * t), np.linspace(-.22, .22, 11)))
        return guide.target(t, t, robot, path, state, np.vstack((obj, shelf_points)),
                            rays, heading, 15., 0.)
    # Static shelf returns and repeated use of the same scan cannot establish
    # a moving identity. The compact object closes over distinct observations.
    for _ in range(12):
        assert observe(0., shelf, coverage)[0] is None
    for t in np.arange(.1, 1.21, .1):
        mode, aim = observe(float(t), shelf, coverage)
    assert mode == "PASS" and guide.aisle.measured_entry
    assert np.sign(guide.offset) == open_side
    assert np.dot(aim - [robot.x, robot.y], axis) == pytest.approx(1.2)
    previous_id = guide.track_id
    # Preselection and control can round the same LiDAR timestamp independently.
    guide.observe(guide.stamp - 1.e-14, robot, shelf)
    assert guide.track_id == previous_id
    # New obstruction straight across both possible chords gets no forward target.
    closed = np.vstack((shelf, [[.35, y] for y in np.linspace(-1.1, 1.1, 21)]))
    assert observe(1.3, closed, coverage) == ("YIELD", None)


def test_measured_entry_rejects_unseen_lanes_and_a_conflicting_actor_course():
    robot = RobotState(0., 0., 0.)
    route = [(0., 0.), (12., 0.)]
    state = path_state(route, robot, .65)
    angles = np.linspace(-math.pi, math.pi, 720)
    valid = np.ones(720, dtype=bool)
    depths = np.full(720, 8.)
    shelf = np.array([[2.5, -.90]])
    track = SimpleNamespace(x=7., y=0., radius=.25)

    def entry(points, moving_across=0., rays=valid):
        coverage = angles, rays, np.array([.25, 0.]), depths
        return PassingAisle.for_approach(robot, route, state, np.array([1., 0.]), track,
                                         .8, moving_across, .9, points, coverage)

    assert entry(shelf) is not None
    assert entry(np.empty((0, 2))) is None
    assert entry(np.vstack((shelf, [2.5, .90]))) is None
    assert entry(shelf, rays=np.zeros_like(valid)) is None
    assert entry(shelf, moving_across=.10) is None


def test_existing_pass_on_the_measured_side_keeps_its_own_approach():
    guide = OncomingPass()
    robot = RobotState(0., 0., 0.)
    route = [(0., 0.), (12., 0.)]
    state = path_state(route, robot, .65)
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(720, dtype=bool), np.array([.25, 0.]), np.full(720, 8.)
    for t in np.arange(0., 1.21, .1):
        obstacle = np.column_stack((np.full(11, 7.7 - .75*t), np.linspace(-.22, .22, 11)))
        points = np.vstack((obstacle, [[2.5, -.90]]))
        mode, aim = guide.target(t, t, robot, route, state, points, coverage, 0., 12., .8)
    assert guide.track_id is not None and not guide.aisle.measured_entry
    assert mode is None and aim is None
