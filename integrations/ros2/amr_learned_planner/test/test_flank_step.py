import numpy as np
import pytest

from amr_learned_planner.core.route_guidance import RouteGuidance
from amr_learned_planner.core.scan_detour import observed_passage
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state


def fixture(sign):
    guide = RouteGuidance()
    detour = guide.detour
    detour.origin = np.zeros(2)
    detour.axis, detour.normal = np.array([1., 0.]), np.array([0., 1.])
    detour.front, detour.offset = 2., sign * 1.45
    detour.flank_gate = (1.2, sign * 1.45)
    detour.face_span = (-.48, .48)
    detour.aisle_revision = 6
    detour.last_anchor_scan = 1.
    detour.withdrawn = 1., 6, 1.
    detour.blocked = True
    robot = RobotState(0., 0., 0., .30, 0.)
    goal = (20., 0.)
    path = [(0., 0.), (3., sign*.65), (8., sign*.65), goal]
    face = np.column_stack((np.full(24, 2.), np.linspace(-.48, .48, 24)))
    outer = np.column_stack((np.linspace(1.65, 2.35, 14), np.full(14, sign*2.5)))
    scan = (np.linspace(-np.pi, np.pi, 720), np.ones(720, bool), np.array([.25, 0.]), np.full(720, 8.))
    return guide, robot, path, goal, face, outer, scan


@pytest.mark.parametrize("sign", (-1., 1.))
def test_occluded_exit_allows_only_one_measured_step_and_preserves_a_learned_stop(sign):
    guide, robot, path, goal, face, outer, scan = fixture(sign)
    points = np.vstack((face, outer))
    d = guide.detour
    step = d.select(2., robot, path, goal, points, scan, True, path_revision=6, scan_stamp=2.)
    assert d.partial and not d.blocked and len(step) == 2 and step[0] == (robot.x, robot.y)
    assert 1. <= np.linalg.norm(step[1]) <= 1.351 and step[1][1]*sign > 0. and step[-1] != goal
    args = 2., robot, step, path_state(step, robot, .65), goal, points
    assert guide.target(*args, (1., 0.), coverage=scan, scan_stamp=2.)[0] == pytest.approx(.30)
    assert guide.mode == "DETOUR_APPROACH"
    assert guide.target(*args, (0., 0.), coverage=scan, scan_stamp=2.)[0] == 0.
    # Remove the observed outside edge on the next scan. No part of the
    # previous short route remains eligible.
    assert d.select(2.1, robot, path, goal, face, scan, True, path_revision=6, scan_stamp=2.1) == path
    assert d.blocked and not d.partial
    assert guide.target(2.1, robot, path, path_state(path, robot, .65), goal, face, (1., 0.),
                        coverage=scan, scan_stamp=2.1) == (0., 0.)


def test_short_flank_needs_the_same_face_fresh_beams_and_forward_global_corridor():
    guide, robot, path, goal, face, outer, scan = fixture(1.)
    d, points = guide.detour, np.vstack((face, outer))
    def link(route=path, target=goal, cloud=points, coverage=scan):
        return d.flank_step(robot, route, target, cloud, coverage)
    assert link() is not None
    assert link(cloud=outer) is None
    assert link(cloud=face) is None
    assert link(cloud=np.vstack((points, [.7, .22]))) is None
    # A single return beyond a clear one-metre leg lies inside its required
    # brake extension. A shorter leg cannot borrow that stopping space.
    unit = np.asarray(link()[1])
    unit /= np.linalg.norm(unit)
    assert link(cloud=np.vstack((points, 1.62*unit))) is None
    assert link(coverage=(*scan[:3], np.full(720, 1.0))) is None
    assert link(route=[(0., 0.), (-3.5, 0.), goal]) is None
    assert link(route=[(0., 0.), (0., -3.5), goal]) is None
    assert link(target=(15., 0.)) is None
    assert d.select(2., robot, path, goal, points, scan, True, path_revision=6, scan_stamp=2.) != path
    for now, stamp, revision in ((2.1, 1.9, 6), (2.1, 2.1, 5), (2.7, 2.1, 6)):
        assert d.select(now, robot, path, goal, points, scan, True, path_revision=revision, scan_stamp=stamp) == path
        assert d.blocked and not d.partial

def test_turn_entirely_beside_lidar_needs_full_near_beams_and_the_remaining_swept_legs():
    _, _, _, _, _, _, scan = fixture(1.)
    empty = np.empty((0, 2))
    trace = tuple(np.array(p) for p in ((.45, .008), (1., .08), (1.42, .11)))
    def visible(coverage=scan, points=empty):
        return observed_passage(points, coverage, *trace, verify_near_turn=True)
    assert not observed_passage(empty, scan, *trace)
    assert visible()
    angles, valid, origin, depths = scan
    # A rear beam crosses only the near part of the departure rectangle.
    missing = valid.copy()
    missing[0] = False
    assert not visible((angles, missing, origin, depths))
    blocked = depths.copy()
    blocked[0] = .15
    assert not visible((angles, valid, origin, blocked))
    assert not visible((angles[30:-30], valid[30:-30], origin, depths[30:-30]))
    # A hit in the braking leg still vetoes the entire step.
    assert not visible(points=np.array([[1.50, .08]]))
