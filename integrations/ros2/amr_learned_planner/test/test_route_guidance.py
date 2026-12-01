import math

import numpy as np

from amr_learned_planner.core.route_guidance import RouteGuidance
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
    # A long diagonal cannot claim the docking exception just because its
    # last vertex happens to be within the terminal disk.
    assert acquire([(0., 0.), (9., 0.), route[-1]], face, coverage).origin is None
    both_blocked = np.vstack((face, surface(4., -2.5, -1.1)))
    assert acquire(route, both_blocked, coverage).origin is None
    assert acquire(route, face, (beams, np.zeros_like(beams, dtype=bool))).origin is None
