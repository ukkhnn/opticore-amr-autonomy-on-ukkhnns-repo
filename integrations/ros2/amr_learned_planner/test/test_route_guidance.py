import math

import numpy as np

from amr_learned_planner.core.route_guidance import RouteGuidance
from amr_learned_planner.core.scan_detour import measured_lane, measured_return_target, observed_passage
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


def surface(x, low, high):
    return np.column_stack((np.full(15, x), np.linspace(low, high, 15)))


def test_compact_obstacle_sets_lane_early_and_releases_after_passing():
    guide = RouteGuidance()
    path = [(0., 0.), (30., 0.)]
    robot = RobotState(0., 0., 0.)
    state = path_state(path, robot, .65)
    # The left alternative is obstructed; the right lane is visible.
    hits = np.vstack((surface(7, -.22, .22), surface(4, .6, 1.1)))
    _, w = guide.target(1., robot, path, state, path[-1], hits, (.55, .4))
    assert guide.mode == "PASS" and -.95 <= guide.offset < -.75 and w < 0
    guide.target(1.8, robot, path, state, path[-1], np.empty((0, 2)), (.55, 0))
    assert guide.mode == "PASS"
    guide.target(2.5, robot, path, state, path[-1], np.empty((0, 2)), (.55, 0))
    assert guide.mode == "TRACK"


def test_spanning_surface_requires_yield_until_scan_clears():
    guide = RouteGuidance()
    robot = RobotState(0., 0., 0.)
    path = [(0., 0.), (6., 0.)]
    state = path_state(path, robot, .65)
    v, _ = guide.target(5., robot, path, state, path[-1], surface(.67, -.9, .9), (.55, 0))
    assert v == 0 and guide.mode == "YIELD"
    v, _ = guide.target(6., robot, path, state, path[-1], np.empty((0, 2)), (.55, 0))
    assert v > .43 and guide.mode == "TRACK"


def test_reversal_choice_is_stable_and_terminal_uses_exact_goal():
    guide = RouteGuidance()
    path = [(0., 0.), (-10., 0.)]
    empty = np.empty((0, 2))
    turns = []
    for theta in (-.001, .001):
        robot = RobotState(0., 0., theta)
        v, w = guide.target(1., robot, path, path_state(path, robot, .65), path[-1], empty, (.55, 0))
        assert guide.mode == "ALIGN" and guide.turn_error > 3.13
        assert v == 0 and abs(w) == .6
        turns.append(w)
    assert turns[0]*turns[1] > 0
    robot = RobotState(-9.6, 0., math.pi)
    # The valid grid path may end some distance short of the requested dock.
    v, w = guide.target(3., robot, path, path_state(path, robot, .65), (-9.7, .2), empty, (.5, .2))
    assert guide.mode == "DOCK" and w < 0 and v < .2
    assert guide.turn_error is None


def test_new_surface_in_selected_side_brakes_before_changing_lanes():
    guide = RouteGuidance()
    path = [(0., 0.), (30., 0.)]
    clear = np.empty((0, 2))
    obstacle = surface(6, -.2, .2)
    robot = RobotState(0., 0., 0.)
    state = path_state(path, robot, .65)
    v, _ = guide.target(0., robot, path, state, path[-1], clear, (0., 0.))
    assert v == 0
    guide.target(1., robot, path, state, path[-1], obstacle, (0., 0.))
    assert guide.offset < 0
    new_surface = surface(1.0, guide.offset - .2, guide.offset + .2)
    v, _ = guide.target(1.1, robot, path, state, path[-1], new_surface, (.60, 0.))
    assert guide.mode == "YIELD" and guide.offset == 0 and v == 0
    v, _ = guide.target(1.2, robot, path, state, path[-1], clear, (.60, 0.))
    assert v == 0


def test_backtracking_detour_uses_previous_route_only_with_measured_blockage():
    guide = RouteGuidance()
    robot = RobotState(2., 0., 0.)
    original = [(0., 0.), (15., 0.)]
    detour = [(2., 0.), (0., 0.), (0., 6.), (15., 6.), (15., 0.)]
    assert guide.straight_corridor(original, original[-1])
    assert not guide.straight_corridor(detour, original[-1])
    beams = np.linspace(-math.pi, math.pi, 720)
    coverage = beams, np.ones_like(beams, dtype=bool)
    empty = np.empty((0, 2))
    assert guide.select_corridor(1., robot, detour, original, empty, coverage) is detour
    sensor = surface(4.5, -.9, .9)
    assert guide.select_corridor(1.1, robot, detour, original, sensor, coverage) is original
    assert guide.select_corridor(2., robot, detour, original, empty, (beams, beams > .28)) is detour
    assert guide.select_corridor(2.3, robot, detour, original, surface(.75, -.9, .9), coverage) is original
    state = path_state(original, robot, .65)
    assert guide.target(2.3, robot, original, state, original[-1], surface(.75, -.9, .9), (.6, .4)) == (0., 0.)
    assert guide.mode == "WAIT_CLEARANCE"
    assert guide.select_corridor(3., robot, detour, original, empty, coverage) is original
    v, _ = guide.target(3., robot, original, state, original[-1], empty, (.6, .4))
    assert v > .4 and guide.mode == "TRACK"
    assert guide.select_corridor(37., robot, detour, original, sensor, coverage) is detour
    assert not guide.retained


def test_shelf_lip_leaves_transit_clearance_when_aligned_but_a_central_wall_stops():
    robot = RobotState(0., 0., 0.)
    path = [(0., 0.), (6., 0.)]
    state = path_state(path, robot, .65)
    guide = RouteGuidance()
    # The original centreline has 0.12 m beyond the wheels on its left.
    # Shift into the measured free side before reaching the corner.
    lip = surface(.65, .36, 1.45)
    v, w = guide.target(1., robot, path, state, path[-1], lip, (.55, 0))
    assert v > .15 and w < -.10 and guide.mode == "CENTER"
    wall = surface(.59, -.65, .65)
    v, _ = guide.target(2., robot, path, state, path[-1], wall, (.55, 0))
    assert v == 0 and guide.mode == "YIELD"


def test_wide_surface_needs_a_clear_flank_and_rechecks_the_next_segment():
    guide = RouteGuidance()
    robot = RobotState(0., 0., 0.)
    route = [(0., 0.), (10., 0.)]
    face = surface(5.5, -1.55, 1.55)
    beams = np.linspace(-math.pi, math.pi, 720)
    coverage = beams, np.ones_like(beams, dtype=bool)
    # One flank is closed even though the face alone leaves two possible sides.
    closed = np.vstack((face, surface(4., 1.1, 2.4)))
    for t in (0., .1):
        assert guide.detour.select(t, robot, route, route[-1], closed, coverage, True) is route
    updated = guide.detour.select(.7, robot, route, route[-1], closed, coverage, True)
    assert guide.detour.origin is not None and guide.detour.offset < -2
    assert not guide.detour.blocked and updated[1][1] < -2
    # A new obstacle in the local path cancels motion even when the original
    # broad face remains stable.
    hazard = np.vstack((closed, surface(.6, -.55, .05)))
    updated = guide.detour.select(.8, robot, route, route[-1], hazard, coverage, True)
    assert guide.detour.blocked
    v, w = guide.target(.8, robot, updated, path_state(updated, robot, .65), route[-1], hazard, (.45, .35))
    assert (v, w) == (0., 0.)
    guide.reset()
    for t in (0., 1.):
        closed_both = np.vstack((closed, surface(4., -2.5, -1.1)))
        assert guide.detour.select(t, robot, route, route[-1], closed_both, coverage, True) is route


def test_flank_moves_outward_when_the_far_side_of_a_wide_object_comes_into_view():
    guide = RouteGuidance()
    route = [(0., 0.), (12., 0.)]
    beams = np.linspace(-math.pi, math.pi, 720)
    coverage = beams, np.ones_like(beams, dtype=bool)
    robot = RobotState(0., 0., 0.)
    # Keep the left flank occupied so that approach chooses the right.
    face = np.vstack((surface(5.5, -1.55, 1.55), surface(4., 1.1, 2.5)))
    for t in (0., .8):
        guide.detour.select(t, robot, route, route[-1], face, coverage, True)
    chosen = guide.detour.offset
    robot = RobotState(5.4, chosen, 0.)
    # The far side protrudes to 0.39 m of our currently planned segment.
    side = np.column_stack((np.linspace(.65, 1.5, 25), np.full(25, .39)))
    guide.detour.select(10., robot, route, route[-1], side, coverage, True)
    assert chosen > guide.detour.offset >= -3.
    assert not guide.detour.blocked
    assert guide.detour.flank_from == (robot.x, robot.y)
    # A new central hazard must still stop movement.
    hazard = surface(.5, -.35, .35)
    guide.detour.select(11., robot, route, route[-1], hazard, coverage, True)
    assert guide.detour.blocked


def test_dock_diagonal_allows_a_measured_flank_but_aisle_bends_still_use_astar():
    robot = RobotState(0., 0., 0.)
    beams = np.linspace(-math.pi, math.pi, 720)
    coverage = beams, np.ones_like(beams, dtype=bool)
    face = np.vstack((surface(5.5, -1.55, 1.55), surface(4., 1.1, 2.5)))
    route = [(0., 0.), (11.68, 0.), (11.84, .13), (12., .26)]

    def acquire(path, hits, scan_coverage):
        guide = RouteGuidance()
        for t in (0., .7):
            guide.detour.select(t, robot, path, path[-1], hits, scan_coverage, True)
        return guide.detour

    detour = acquire(route, face, coverage)
    assert detour.origin is not None and detour.offset < -2.
    assert np.allclose(detour.axis, [1., 0.]) and detour.dock_offset == .26
    around_shelf = [(0., 0.), (3., 0.), (4., .36), (6., .36), *route[1:]]
    assert acquire(around_shelf, face, coverage).origin is None
    # A long diagonal is preserved beyond a local rejoin; it cannot claim
    # the docking exception just because it ends in the terminal disk.
    prefix = acquire([(0., 0.), (9., 0.), route[-1]], face, coverage)
    assert np.allclose(prefix.aisle_anchor, (9., 0.)) and prefix.dock_offset == 0.
    both_blocked = np.vstack((face, surface(4., -2.5, -1.1)))
    assert acquire(route, both_blocked, coverage).origin is None
    assert acquire(route, face, (beams, np.zeros_like(beams, dtype=bool))).origin is None


def test_far_flank_corner_uses_remaining_measured_room_before_reaching_it():
    detour = RouteGuidance().detour
    detour.origin = np.array([0., 0.])
    detour.axis, detour.normal = np.array([1., 0.]), np.array([0., 1.])
    detour.front, detour.offset, detour.start_cross = 6., -2.9, 0.
    robot = RobotState(5., -2.9, 0.)
    path = [(0., 0.), (12., 0.)]
    beams = np.linspace(-math.pi, math.pi, 720)
    coverage = beams, np.ones_like(beams, dtype=bool)
    # The lip clears the immediate 1.1 m segment but narrows the next metre.
    lip = np.column_stack((np.linspace(1.55, 1.9, 20), np.full(20, .54)))
    detour.select(1., robot, path, path[-1], lip, coverage, True)
    assert detour.offset == -3. and detour.flank_from == (robot.x, robot.y)
    assert not detour.blocked


def test_changed_astar_tail_is_revalidated_and_withdrawn_flank_requires_a_new_safe_route():
    robot = RobotState(0., 0., 0.)
    goal = (14., 3.)
    route = [(0., 0.), (10., 0.), (10., 3.), goal]
    replacement = [(0., 0.), (10., 0.), (10., -2.), goal]
    disconnected = [(0., 0.), (7., 0.), (7., -2.), goal]
    face = surface(5., -1.55, 1.55)
    clear = np.empty((0, 2))
    beams = np.linspace(-math.pi, math.pi, 720)
    coverage = beams, np.ones_like(beams, dtype=bool)
    detour = RouteGuidance().detour

    def select(t, path, revision, stamp, hits=face, pose=robot):
        return detour.select(t, pose, path, goal, hits, coverage, True,
                             path_revision=revision, scan_stamp=stamp)

    select(0., route, 1, 0.)
    original = select(.7, route, 1, .7)
    assert route[-2] in original and detour.aisle_anchor is not None
    updated = select(.8, replacement, 2, .8)
    assert replacement[-2] in updated and route[-2] not in updated and not detour.blocked
    assert select(1., disconnected, 3, 1.) is disconnected and detour.blocked
    for t, revision, stamp, hits, pose in (
        (1.3, 3, 1.3, clear, robot), (1.4, 4, 1., clear, robot),
        (1.5, 4, 1.5, clear, RobotState(0., 1., 0.)),
        (1.6, 4, 1.6, np.array([[.6, .2]]), robot),
        (1.65, 4, 1.65, face, robot),
    ):
        select(t, disconnected, revision, stamp, hits, pose)
        assert detour.withdrawn and detour.blocked
    assert select(1.7, disconnected, 4, 1.7, clear) is disconnected
    assert detour.origin is None and not detour.blocked


def test_measured_wall_still_crosses_same_aisle_replan_in_both_directions():
    beams = np.linspace(-math.pi, math.pi, 720)
    coverage = beams, np.ones_like(beams, dtype=bool)
    face = np.column_stack((np.full(61, 5.), np.linspace(-1.55, 1.55, 61)))
    for sign in (-1, 1):
        robot = RobotState(0., 0., math.pi if sign < 0 else 0.)
        def coordinates(vertices):
            return [(sign * x, sign * y) for x, y in vertices]
        origin = coordinates([(0., 0.), (10., 0.), (10., 3.), (14., 3.)])
        update = coordinates([(0., 0.), (5., 0.), (7., .65), (11., .65), (11., 3.), (14., 3.)])
        for cloud, accept in ((face, True), (np.empty((0, 2)), False)):
            detour = RouteGuidance().detour
            for t in (0., .7):
                detour.select(t, robot, origin, origin[-1], face, coverage, True,
                              path_revision=1, scan_stamp=t)
            assert np.allclose(detour.fixed_anchor, [sign * 10., 0.])
            route = detour.select(.9, robot, update, update[-1], cloud, coverage, True,
                                  path_revision=2, scan_stamp=.9)
            assert detour.blocked != accept
            if accept:
                assert np.allclose(detour.aisle_anchor, [sign * 10., sign * .65])
                assert update[-2] in route and origin[-2] not in route
                # A new obstacle across the retained local flank still stops it.
                newly_closed = np.vstack((face, surface(.55, -.8, .8)))
                detour.select(1., robot, update, update[-1], newly_closed, coverage, True,
                              path_revision=2, scan_stamp=1.)
                assert detour.blocked


def test_late_return_uses_current_pose_only_for_a_measured_clear_connection():
    angles = np.linspace(-math.pi, math.pi, 720)
    observed = np.ones_like(angles, dtype=bool)
    old_corner = np.array([[.1, -.86], [.2, -.86], [.3, -.86]])
    for sign in (-1, 1):
        robot = RobotState(sign * 7.3, sign * .70, math.pi if sign < 0 else 0.)
        position, base = np.array([robot.x, robot.y]), sign * np.eye(2)
        old, goal = (sign * 6., 0.), (sign * 10., 0.)
        path = [(0., 0.), goal]
        def target(cloud, rays=observed, join=goal, reference=old, latest=path):
            return measured_return_target(robot, position, base, reference, np.asarray(join),
                                          goal, latest, cloud, (angles, rays))

        assert np.allclose(target(old_corner), goal)
        assert target(np.empty((0, 2))) is None
        assert target(np.vstack((old_corner, [1., -.25]))) is None
        assert target(np.vstack((old_corner, [.0, .42]))) is None
        assert target(old_corner, np.zeros_like(observed)) is None
        # A missing outside edge also prevents taking a diagonal that looks
        # clear at its centre. The measured route still has to reach the latest A*.
        missing_side = observed.copy()
        missing_side[(angles > .01) & (angles < .60)] = False
        assert target(old_corner, missing_side) is None
        join = (sign * 9.5, 0.)
        assert np.allclose(target(old_corner, join=join), join)
        other_aisle = [(sign * 4., sign * 2.), (sign * 10., sign * 2.)]
        assert target(old_corner, join=join, latest=other_aisle) is None


def test_only_a_distant_sparse_static_surface_defers_to_a_clear_astar_bend():
    robot = RobotState(0., 0., 0.)
    straight = [(0., 0.), (12., 0.)]
    bend = [(0., 0.), (2., 0.), (3., 1.), (5., 1.), (6., 0.), (12., 0.)]

    def hits(x):
        return np.column_stack((np.full(4, x), np.linspace(-.06, .06, 4)))

    def observe(guide, t, route, cloud):
        guide.target(t, robot, route, path_state(route, robot, .65), route[-1], cloud, (.42, 0.))
        return guide.mode

    guide = RouteGuidance()
    assert observe(guide, 0., straight, hits(4.2)) == "TRACK"
    for t in np.arange(.2, 2., .2):
        assert observe(guide, t, bend, hits(4.2)) == "TRACK"
    guide.reset()
    modes = [observe(guide, t, straight, hits(4.2)) for t in np.arange(0., 1.5, .2)]
    assert modes[0] == "TRACK" and modes[-1] == "PASS"
    guide.reset()
    assert observe(guide, 0., straight, hits(3.2)) == "PASS"
    guide.reset()
    observe(guide, 0., straight, hits(4.2))
    assert observe(guide, .2, straight, hits(3.9)) == "PASS"


def test_measured_passage_tracks_the_same_physical_opening_from_shifted_astar_axes():
    robot = RobotState(1., 0., 0.)
    angles = np.linspace(-math.pi, math.pi, 720)
    valid = np.ones(len(angles), dtype=bool)
    depths = np.full(len(angles), 8.)
    coverage = angles, valid, np.array([.25, 0.]), depths
    for sign in (-1, 1):
        # Face and outer rack enclose a 2 m-wide passage at the robot's side.
        face = np.column_stack((np.full(65, 4.), sign * np.linspace(.1, 2.4, 65)))
        rack = np.column_stack((np.linspace(3.2, 5.1, 50), np.full(50, sign * 4.4)))
        cloud = np.vstack((face, rack))
        for axis_y in (0., sign * .6):
            detour = RouteGuidance().detour
            detour.origin = np.array([0., axis_y])
            detour.front, detour.start_cross = 5., 0.
            detour.axis, detour.normal = np.array([1., 0.]), np.array([0., 1.])
            detour.offset = sign * 2.9 - axis_y
            path = [(0., axis_y), (12., axis_y)]
            updated = detour.select(1., robot, path, path[-1], cloud, coverage, True)
            assert math.isclose(updated[1][1], sign * 3.4) and not detour.blocked
            assert updated[-1] == path[-1]
            # Invalidating a beam on the next drive chord must stop the
            # previously accepted lane even when all endpoint returns look clear.
            aim = np.asarray(path_state(updated, robot, 1.35).local_goal) - [robot.x, robot.y]
            bearing = math.atan2(aim[1], aim[0] - .25)
            missing = valid.copy()
            missing[np.argmin(np.abs(angles - bearing))] = False
            detour.select(1.1, robot, path, path[-1], cloud, (angles, missing, coverage[2], depths), True)
            assert detour.blocked
        assert measured_lane(face, np.array([1., 0.]), np.array([0., sign]), 4., 2.9) is None

    # A side surface can hide an otherwise clear outgoing leg. Only the raw
    # rays intersecting the swept footprint can establish visibility.
    cloud = np.empty((0, 2))
    near, far = np.array([1.4, .3]), np.array([2.4, .7])
    assert observed_passage(cloud, coverage, near, far)
    obscured = depths.copy()
    obscured[np.argmin(np.abs(angles - .29))] = 1.45
    assert not observed_passage(cloud, (angles, valid, coverage[2], obscured), near, far)
    assert not observed_passage(cloud, coverage[:2], near, far)
    assert not observed_passage(np.array([[.45, .38]]), coverage, near, far)
    partial = np.abs(angles) < .15
    assert not observed_passage(cloud, (angles[partial], valid[partial], coverage[2], depths[partial]), near, far)


def test_a_same_side_replanned_astar_can_connect_inside_the_observed_passage():
    angles = np.linspace(-math.pi, math.pi, 720)
    valid = np.ones(len(angles), dtype=bool)
    depths = np.full(len(angles), 8.)
    coverage = angles, valid, np.array([.25, 0.]), depths

    def active(sign):
        detour = RouteGuidance().detour
        detour.origin = np.array([0., 0.])
        detour.axis = np.array([1., 0.])
        detour.normal = np.array([0., 1.])
        detour.front, detour.start_cross, detour.offset = 5., 0., sign * 3.
        detour.aisle_anchor = detour.fixed_anchor = np.array([9., 0.])
        detour.aisle_approach = np.array([8.35, 0.])
        detour.flank_gate = (4.15, sign * 3.)
        detour.aisle_revision, detour.last_anchor_scan = 1, 0.
        return detour

    for sign in (-1, 1):
        robot = RobotState(1., sign * .4, 0.)
        wall = np.column_stack((np.full(60, 4.), sign * np.linspace(-1.5, 1.55, 60) - robot.y))
        goal = (13., 0.)
        path = [(1., robot.y), (5., sign * 2.65), (5.75, sign * 2.65),
                (6.6, sign * 2.85), (8., sign * 2.85), (9., sign * 2.), goal]
        detour = active(sign)
        route = detour.select(1., robot, path, goal, wall, coverage, True, path_revision=2, scan_stamp=1.)
        assert detour.live_passage and not detour.blocked
        assert route[-2:] == path[-2:]
        assert tuple(detour.fixed_anchor) not in route
        assert route[1][1] == sign * 3.
        # The tail is live, and stale data cannot extend command authority.
        detour.select(1.6, robot, path, goal, wall, coverage, True, path_revision=2, scan_stamp=1.)
        assert detour.blocked
        detour.select(1.7, robot, path, goal, wall, coverage, True, path_revision=2, scan_stamp=1.7)
        assert detour.live_passage and not detour.blocked
        # A newly obscured exit stays stopped even with a valid opening before it.
        hidden = np.vstack((wall, surface(4.6, sign * 2.7 - robot.y - .4, sign * 2.7 - robot.y + .4),
                            surface(5.4, sign * 2.8 - robot.y - .4, sign * 2.8 - robot.y + .4)))
        detour.select(1.8, robot, path, goal, hidden, coverage, True, path_revision=2, scan_stamp=1.8)
        assert detour.blocked
        opposite = [(x, -y) for x, y in path]
        detour = active(sign)
        detour.select(1., robot, opposite, goal, wall, coverage, True, path_revision=2, scan_stamp=1.)
        assert detour.blocked and not detour.live_passage


def test_visible_terminal_bridge_uses_actual_goal_and_releases_to_docking():
    detour = RouteGuidance().detour
    detour.origin = np.zeros(2)
    detour.axis, detour.normal = np.array([1., 0.]), np.array([0., 1.])
    detour.front, detour.offset, detour.start_cross = 4., -2.9, 0.
    detour.flank_gate = (3.15, -2.9)
    detour.aisle_anchor = detour.fixed_anchor = np.array([7.6, 0.])
    detour.aisle_approach = np.array([6.95, 0.])
    detour.live_passage, detour.aisle_revision, detour.last_anchor_scan = True, 2, 1.
    robot = RobotState(4.6, -2.9, 0.)
    goal = (8., 0.)
    path = [(4.6, -2.9), (3.1, -2.9), (3.1, 2.), (7.5, 2.), goal]
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(len(angles), dtype=bool), np.array([.25, 0.]), np.full(len(angles), 8.)
    cloud = np.empty((0, 2))
    route = detour.select(1.1, robot, path, goal, cloud, coverage, True, path_revision=3, scan_stamp=1.1)
    assert route == [(robot.x, robot.y), goal] and not detour.blocked
    robot = RobotState(7.1, 0., 0.)
    detour.select(2., robot, path, goal, cloud, coverage, True, path_revision=4, scan_stamp=2.)
    assert detour.origin is None


def test_displaced_astar_witness_requires_a_continuous_face_in_both_scans():
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(len(angles), dtype=bool)
    robot = RobotState(0., 0., 0.)
    for sign in (-1, 1):
        face = np.column_stack((np.full(100, 5.), sign * np.linspace(-2.4, 1.8, 100)))
        route = [(0., 0.), (5., 0.), (6.5, -1.25 * sign), (9., -1.25 * sign), (11., -1.25 * sign)]
        detour = RouteGuidance().detour
        detour.origin = np.zeros(2)
        detour.axis, detour.normal = np.array([1., 0.]), np.array([0., 1.])
        detour.front, detour.start_cross = 5., 0.
        detour.fixed_anchor = np.array([9., 0.])
        detour.face_span = tuple(sorted((-2.4 * sign, 1.8 * sign)))
        assert detour.observed_replacement(robot, route, route[-1], face, coverage)
        assert np.allclose(detour.aisle_anchor, (9., -1.25 * sign))
        split = face[np.abs(sign * face[:, 1] + .90) > .25]
        assert detour.observed_replacement(robot, route, route[-1], split, coverage) is None
        detour.face_span = (-1.1, 1.1)
        assert detour.observed_replacement(robot, route, route[-1], face, coverage) is None


def test_dock_diagonal_is_registered_only_inside_the_original_finite_observed_aisle():
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(len(angles), dtype=bool)
    robot = RobotState(0., 0., 0.)
    face = np.column_stack((np.full(80, 5.5), np.linspace(-2.15, 2.15, 80)))
    for end, expected in (([(10., 1.25), (11., 1.25)], True),
                          ([(10., 3.), (11., 3.)], False),
                          ([(10., .7), (9.4, .8), (11., 1.)], False)):
        path = [(0., 0.), (9., 0.), *end]
        detour = RouteGuidance().detour
        for stamp in (0., .8):
            detour.select(stamp, robot, path, path[-1], face, coverage, True, path_revision=1, scan_stamp=stamp)
        assert np.allclose(detour.fixed_anchor, [9., 0.])
        assert detour.terminal_in_aisle == expected


def test_approaching_same_cluster_keeps_its_physical_side_after_replan():
    beams = np.linspace(-math.pi, math.pi, 720)
    valid = np.ones(len(beams), dtype=bool)
    coverage = beams, valid, np.array([.25, 0.]), np.full(len(beams), 8.)
    robot = RobotState(0., 0., 0.)
    straight = [(0., 0.), (20., 0.)]
    changed = [(0., 0.), (3., .32), (8., 0.), (20., 0.)]

    def tick(guide, t, route, cloud, view=coverage, pose=robot):
        return guide.target(t, pose, route, path_state(route, pose, .65), route[-1], cloud, (.45, 0.), coverage=view)

    def approach(moving=True):
        guide = RouteGuidance()
        for t in np.arange(0., .61, .2):
            tick(guide, t, straight, surface(6.2 - (t if moving else 0.), -.2, .2))
        assert guide.offset == -.8
        return guide

    cloud = surface(5.5, -.2, .2)
    guide = approach()
    speed, yaw = tick(guide, .7, changed, cloud)
    assert speed > 0 and yaw < 0 and guide.offset == -.8 and guide.moving_pass.active
    stationary = approach(moving=False)
    tick(stationary, .7, changed, surface(6.2, -.2, .2))
    assert stationary.offset > 0 and not stationary.moving_pass.active
    # At the sign-change tick, a different object has no authority to send
    # the robot across the previously observed approaching object's line.
    guide = approach()
    assert tick(guide, .7, changed, surface(4., -.4, -.05)) == (0., 0.)
    assert not guide.moving_pass
    for next_cloud, next_view, route in (
        (cloud, None, changed), (cloud, (beams, ~valid, coverage[2], coverage[3]), changed),
        (np.vstack((cloud, surface(.7, -1.1, -.5), surface(.7, .5, 1.1))), coverage, changed),
        (surface(3., -.15, .15), coverage, changed),
        (cloud, coverage, [(0., 0.), (0., 8.), (20., 8.)]),
    ):
        guide = approach()
        tick(guide, .7, changed, cloud)
        assert tick(guide, .8, route, next_cloud, next_view) == (0., 0.)
        assert guide.mode == "YIELD" and guide.moving_pass is None


def test_measured_return_to_a_long_aisle_rejects_occlusion_blind_beams_and_backtracking():
    angles = np.linspace(-math.pi, math.pi, 720)
    observed = np.ones(len(angles), dtype=bool)
    depths = np.full(len(angles), 8.)
    coverage = angles, observed, np.array([.25, 0.]), depths
    for heading in (.45, 2.7):
        forward = np.array([math.cos(heading), math.sin(heading)])
        normal = np.array([-forward[1], forward[0]])
        start = np.array([2.5, -4.1])
        robot_xy = start + 4.3 * forward - 1.3 * normal
        robot = RobotState(*robot_xy, heading)
        detour = RouteGuidance().detour
        detour.origin, detour.axis, detour.normal = start, forward, normal
        detour.front, detour.return_from = 3.2, tuple(robot_xy - .6 * forward)
        # A* approaches on the open flank, then continues to a distant goal.
        route = [tuple(robot_xy - forward), tuple(robot_xy + 7. * forward), tuple(robot_xy + 23. * forward)]
        cloud = np.array([[.5, .67], [1.1, .8], [2., .95]])
        assert detour.visible_global_exit(robot, route, cloud, coverage)
        assert not detour.visible_global_exit(robot, route[::-1], cloud, coverage)
        assert not detour.visible_global_exit(robot, route, np.vstack((cloud, [4., .22])), coverage)
        assert not detour.visible_global_exit(robot, route, cloud, (angles, ~observed, coverage[2], depths))
        partial = depths.copy()
        partial[np.argmin(abs(angles))] = 1.6
        assert not detour.visible_global_exit(robot, route, cloud, (angles, observed, coverage[2], partial))
        detour.return_from = None
        assert not detour.visible_global_exit(robot, route, cloud, coverage)


def test_parallel_replan_through_the_tip_requires_the_registered_face_and_visible_flank():
    robot = RobotState(1., .1, 0.)
    angles = np.linspace(-math.pi, math.pi, 720)
    coverage = angles, np.ones(len(angles), dtype=bool), np.array([.25, 0.]), np.full(len(angles), 8.)
    for sign in (-1, 1):
        d = RouteGuidance().detour
        d.origin, d.axis, d.normal = np.zeros(2), np.array([1., 0.]), np.array([0., 1.])
        d.front, d.start_cross, d.offset = 3.6, 0., sign * -1.7
        d.fixed_anchor = np.array([8.5, 0.])
        d.face_span = tuple(sorted(sign * np.array([-.78, 2.15])))
        path = [(0., 0.), (3.6, -.52 * sign), (8.5, -.52 * sign), (24., 0.)]
        cloud = np.column_stack((np.full(100, 2.6), sign * np.linspace(-.78, 2.15, 100) - robot.y))
        d.flank_gate = (2.75, d.offset)
        assert d.observed_replacement(robot, path, path[-1], cloud, coverage)
        wheel_overlap = [(0., 0.), (3.6, -.91 * sign), (8.5, -.91 * sign), (24., 0.)]
        assert d.observed_replacement(robot, wheel_overlap, path[-1], cloud, coverage)
        outside_wheels = [(0., 0.), (3.6, -1.08 * sign), (8.5, -1.08 * sign), (24., 0.)]
        assert d.observed_replacement(robot, outside_wheels, path[-1], cloud, coverage) is None
        # The new aisle grazes the registered face but the escape lane itself closes.
        assert d.observed_replacement(robot, path, path[-1], np.vstack((cloud, [.9, sign * -.87])), coverage) is None
        assert d.observed_replacement(robot, path, path[-1], cloud, coverage[:2]) is None
