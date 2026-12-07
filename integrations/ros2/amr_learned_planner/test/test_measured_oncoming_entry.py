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


@pytest.mark.parametrize("side", [-1., 1.])
def test_reversing_an_established_lane_needs_motion_and_a_visible_sweep(side):
    robot = RobotState(0., 0., 0., .4, 0.)
    route = [(0., 0.), (15., 0.)]
    state = path_state(route, robot, .65)
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(720, dtype=bool), np.array([.25, 0.]), np.full(720, 8.)

    def choose(cross, lateral, *, blocked=False, yaw=0., curved=False):
        guide = OncomingPass()
        guide.stamp = 1.2
        track = SimpleNamespace(track_id=3, x=6.5, y=side * cross, radius=.23,
                                vx=-.75, vy=side*lateral, last_seen=1.2)
        guide.tracker.tracks = [track]
        guide.history[3] = [(float(t), (track.x + .75*(1.2-t), side*(cross + lateral*(t-1.2))))
                            for t in np.linspace(0., 1.2, 13)]
        cloud = np.array([[2.5, -.92*side]]) if blocked else np.empty((0, 2))
        pose = RobotState(robot.x, robot.y, yaw*side, robot.v, 0.)
        candidate = [(0., 0.), (2., 0.), (4., .35*side), (15., 0.)] if curved else route
        guide.acquire(pose, candidate, state, 0., 15., .8*side, cloud, coverage)
        return guide

    # A changing view can move the centre a few centimetres on a perfectly
    # axial object. Both corridors are observable in this first example.
    assert choose(-.20, .078).track_id is None
    changed = choose(-.85, .21)
    assert changed.track_id == 3 and changed.offset * side < 0.
    assert choose(-.85, .21, blocked=True).track_id is None
    # Sustained crossing motion can require a larger turn. The shorter
    # observed chord with its downstream exit remains available.
    assert choose(-.85, .21, yaw=.25).track_id == 3
    assert choose(-.20, .078, yaw=.25).track_id is None
    assert choose(-.20, .078, curved=True).track_id is None
    assert choose(-.85, .21, curved=True).track_id == 3
    assert choose(-.85, .21, blocked=True, curved=True).track_id is None


@pytest.mark.parametrize("heading", [0., 2.3])
@pytest.mark.parametrize("side", [-1., 1.])
def test_reversing_a_visible_lane_at_a_bend_uses_motion_across_the_downstream_aisle(heading, side):
    c, s = math.cos(heading), math.sin(heading)
    world = np.array([[c, -s], [s, c]])
    robot = RobotState(1., -1., heading, .35, 0.)
    position = np.array([robot.x, robot.y])
    path = [tuple(position + world @ [x, side * y])
            for x, y in ((0., 0.), (1.7, 0.), (5., -.825), (12., -2.575))]
    state = path_state(path, robot, .65)
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(720, dtype=bool), np.array([.25, 0.]), np.full(720, 8.)

    def choice(lateral, *, blocked_side=0.):
        guide = OncomingPass()
        stamp = guide.stamp = 1.5
        center = position + world @ [6.4, side * -1.17]
        velocity = world @ [-.8, side * lateral]
        track = SimpleNamespace(track_id=4, x=center[0], y=center[1], vx=velocity[0],
                                vy=velocity[1], radius=.23, last_seen=stamp)
        guide.tracker.tracks = [track]
        guide.history[4] = [(t, center + velocity * (t-stamp)) for t in np.linspace(0., stamp, 16)]
        points = np.array([[.8, side * blocked_side]]) if blocked_side else np.empty((0, 2))
        guide.acquire(robot, path, state, heading, 13., side * .8, points, coverage)
        return guide

    # Both exits are visible. The measured object is approaching directly
    # along the actual downstream A*, despite crossing the robot's tangent.
    assert choice(.2).track_id is None
    # A real transfer across both tangents can still require reversing.
    crossing = choice(.36)
    assert crossing.track_id == 4 and crossing.offset * side < 0.
    # A newly closed incumbent cannot claim to be a retained open lane.
    assert choice(.2, blocked_side=.68).track_id == 4
    # The opposite exit still requires the ordinary full raw sweep.
    assert choice(.36, blocked_side=-.68).track_id is None


@pytest.mark.parametrize("heading", [0., 2.3])
@pytest.mark.parametrize("side", [-1., 1.])
def test_straight_lane_retains_a_visible_exit_clear_of_the_predicted_track(heading, side):
    c, s = math.cos(heading), math.sin(heading)
    rotation = np.array([[c, -s], [s, c]])
    robot = RobotState(1., -2., heading, .4, 0.)
    origin = np.array([robot.x, robot.y])
    route = [tuple(origin), tuple(origin + rotation @ [15., 0.])]
    state = path_state(route, robot, .65)
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(720, dtype=bool), np.array([.25, 0.]), np.full(720, 8.)

    def choose(lateral, *, blocked=None, speed=.4):
        guide = OncomingPass()
        stamp = guide.stamp = 1.2
        center = origin + rotation @ [6.5, side * 1.04]
        velocity = rotation @ [-.75, side * lateral]
        track = SimpleNamespace(track_id=4, x=center[0], y=center[1], vx=velocity[0],
                                vy=velocity[1], radius=.23, last_seen=stamp)
        guide.tracker.tracks = [track]
        guide.history[4] = [(t, center + velocity * (t - stamp)) for t in np.linspace(0., stamp, 13)]
        points = np.empty((0, 2)) if blocked is None else np.array([[2.5, blocked * side]])
        moving = RobotState(robot.x, robot.y, heading, speed, 0.)
        guide.acquire(moving, route, state, heading, 15., -.8 * side, points, coverage)
        return guide

    assert choose(-.15).track_id is None
    assert choose(-.15, speed=.15).track_id == 4
    # The centre clears the lane at abeam, but its radius still overlaps at the rear.
    assert choose(-.17).track_id == 4
    hazard = choose(-.27)
    assert hazard.track_id == 4 and hazard.offset * side > 0.
    assert choose(-.15, blocked=-.8).track_id == 4
    assert choose(-.27, blocked=.92).track_id is None
