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


def test_straight_passing_lane_survives_a_temporary_backtracking_astar():
    guide = RouteGuidance()
    # A centred obstacle moves axially. The existing controller picks its side.
    for i in range(12):
        t = i * .1
        tick(guide, t, returns(7.1 - .8*t, 0.))
    aisle = guide.oncoming.aisle
    assert aisle is not None and not aisle.intervened
    sign = np.sign(aisle.offset)
    robot = RobotState(1., .72*sign, 0., .42, 0.)
    shifted = [(robot.x, robot.y), (.1, robot.y), (0., 3.), (8., 3.), ROUTE[-1]]
    cloud = returns(5., -robot.y)
    v, _ = tick(guide, 1.2, cloud, route=shifted, pose=robot)
    assert aisle.intervened and v > 0 and guide.mode == 'PASS'
    # The revised A* points backward, yet the finite, observed forward chord is clear.
    blocked = np.vstack((returns(.8, 0.), cloud))
    assert tick(guide, 1.3, blocked, route=shifted, pose=robot) == (0., 0.)
    hidden = (ANGLES, VIEW[1], VIEW[2], np.full(720, .55))
    assert tick(guide, 1.4, cloud, route=shifted, pose=robot, view=hidden) == (0., 0.)
    assert tick(guide, 1.5, cloud, route=[*shifted[:-1], (-15., 0.)], pose=robot) == (0., 0.)


def test_passing_aisle_requires_the_full_original_polyline_and_bounds_its_authority():
    from amr_learned_planner.core.route_guidance import PassingAisle

    robot = RobotState(0., 0., 0.)
    axis = np.array([1., 0.])
    kink = [(0., 0.), (2., 0.), (2.6, 0.), (3., .3), (3.4, 0.), (7., 0.)]
    assert PassingAisle.from_route(kink, path_state(kink, robot, .65), axis, .86, 0.) is None
    aisle = PassingAisle.from_route(ROUTE, path_state(ROUTE, robot, .65), axis, .86, 0.)
    aisle.intervened = True
    cloud = np.empty((0, 2))
    for x, y in ((.8, 1.1), (5.4, .8)):
        pose = RobotState(x, y, 0.)
        mode, _ = aisle.target(1., pose, ROUTE, path_state(ROUTE, pose, .65), cloud, VIEW, 0., 1.)
        assert mode == 'YIELD'
    across = RobotState(1., .8, math.pi/2.)
    assert aisle.target(2., across, ROUTE, path_state(ROUTE, across, .65), cloud, VIEW, 0., .4)[0] == 'YIELD'
    assert aisle.target(12.1, robot, ROUTE, path_state(ROUTE, robot, .65), cloud, VIEW, 0., 1.)[0] == 'RELEASE'


def test_new_scans_maintain_a_passing_track_while_commands_are_held():
    guide = RouteGuidance()
    robot = RobotState(0., 0., 0., .42, 0.)
    for i in range(12):
        stamp = .1 * i
        tick(guide, stamp, returns(7. - .8*stamp, 0.))
    track = guide.oncoming.track_id
    assert track is not None and guide.oncoming.aisle is not None
    # Route selection receives valid LiDAR while the outer gate inhibits commands.
    for i in range(12, 21):
        stamp = .1 * i
        guide.select_corridor(stamp, robot, ROUTE, None, returns(7. - .8*stamp, 0.), VIEW[:2],
                              scan_stamp=stamp)
    assert guide.oncoming.track_id == track and guide.oncoming.stamp == 2.
    assert guide.oncoming.tracker.tracks[0].last_seen == 2.
    guide.select_corridor(3., robot, ROUTE, None, returns(4., 0.), VIEW[:2], scan_stamp=2.1)
    assert guide.oncoming.stamp == 2.


def test_axial_handoff_needs_a_full_visible_leg_behind_the_robot():
    from amr_learned_planner.core.route_guidance import PassingAisle

    robot = RobotState(1., .88, 0.)
    state = path_state(ROUTE, robot, .65)
    aisle = PassingAisle(np.zeros(2), np.array([1., 0.]), .88, 0., np.asarray(ROUTE[-1]), True)
    cloud = np.empty((0, 2))
    assert aisle.target(1., robot, ROUTE, state, cloud, VIEW, 0., -.8)[0] == 'PASS'
    assert aisle.target(1.2, robot, ROUTE, state, cloud, VIEW, math.pi, -2.1)[0] == 'PASS'
    assert aisle.target(1.3, robot, ROUTE, state, cloud, VIEW, 0., -2.1)[0] == 'RELEASE'


def test_handoff_reopens_only_on_a_new_backward_plan_and_two_visible_legs():
    from amr_learned_planner.core.route_guidance import PassingAisle

    robot = RobotState(2., .88, 0.)
    state = path_state(ROUTE, robot, .65)
    cloud = np.empty((0, 2))
    aisle = PassingAisle(np.zeros(2), np.array([1., 0.]), .88, 0., np.asarray(ROUTE[-1]), True)
    def handoff(stamp, revision, heading, view=VIEW, points=cloud):
        return aisle.target(stamp, robot, ROUTE, state, points, view, heading, -2.2, revision)[0]

    assert handoff(2., 11, 0.) == 'WATCH'
    # A different nearest segment on the very same A* is not a new revision.
    assert handoff(2.2, 11, math.pi) == 'WATCH'
    assert handoff(2.4, 12, math.pi) == 'PASS'
    # Even a clear short leg cannot certify the full 1.38 m handoff when the
    # scan reports an obstacle 1.25 m ahead of the base at its 0.25 m mount.
    shallow = (ANGLES, VIEW[1], VIEW[2], np.full(720, 1.))
    assert handoff(2.5, 12, math.pi, shallow) == 'YIELD'
    assert handoff(2.6, 12, math.pi, points=returns(.8, 0.)) == 'YIELD'
    assert handoff(2.7, 13, 0.) == 'RELEASE'

    # Handoff watches time out at the same rear-clearance and acquisition bounds.
    assert handoff(5.21, 12, math.pi) == 'RELEASE'
    assert handoff(12.1, 12, math.pi) == 'RELEASE'


def test_forward_handoff_releases_command_authority_until_the_actual_reversal():
    from amr_learned_planner.core.route_guidance import PassingAisle
    from amr_lite.planning.scan_shield import ScanTrack

    guide = RouteGuidance()
    robot = RobotState(2., .88, 0.)
    state = path_state(ROUTE, robot, .65)
    watch = guide.oncoming
    watch.axis, watch.origin, watch.offset = np.array([1., 0.]), np.zeros(2), .88
    watch.aisle = PassingAisle(watch.origin, watch.axis, .88, 0., np.asarray(ROUTE[-1]), True)
    watch.track_id = 7
    watch.stamp = 2.
    watch.tracker.tracks = [ScanTrack(7, -.2, 0., -.75, 0., .2, 12, 2.)]
    watch.history[7] = []
    points = np.empty((0, 2))
    for revision, heading, expected in ((11, 0., None), (11, math.pi, None), (12, math.pi, 'PASS')):
        guide.select_corridor(2., robot, ROUTE, None, points, VIEW[:2], scan_stamp=2., path_revision=revision)
        mode, _ = watch.target(2., 2., robot, ROUTE, state, points, VIEW, heading, 16., 0.)
        assert mode == expected
        assert (watch.track_id, watch.watch_id) == ((7, None) if expected else (None, 7))
