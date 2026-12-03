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


@pytest.mark.parametrize("sign", [-1., 1.])
def test_curved_astar_needs_a_visible_downstream_point_on_the_side_being_vacated(sign):
    from amr_learned_planner.core.crossing_pass import visible_downstream_crossing

    robot = RobotState(0., 0., 0., .35, 0.)
    route = [(0., 0.), (.8, 0.), (2., sign*.9), (3., sign*1.2), (8., sign*1.2), (20., 0.)]
    state = path_state(route, robot, .65)
    relative, velocity = np.array([3., 4.*sign]), np.array([0., -.6*sign])
    actor = cloud(*relative)
    args = robot, route, state
    got = visible_downstream_crossing(*args, actor, VIEW, relative, velocity)
    assert got is not None and got[1] == sign
    assert visible_downstream_crossing(*args, actor, VIEW, relative, -velocity) is None
    hidden = (ANGLES, VIEW[1], VIEW[2], np.full(720, 3.))
    assert visible_downstream_crossing(*args, actor, hidden, relative, velocity) is None
    wall = np.vstack((actor, cloud(4., sign*.9)))
    assert visible_downstream_crossing(*args, wall, VIEW, relative, velocity) is None


def test_stationary_alignment_requires_clear_rear_turning_and_braking_footprint():
    guide = acquire(1.)
    crossing = guide.crossing
    robot = RobotState(0., 0., -.7, .4, 0.)
    state = path_state(ROUTE, robot, .65)
    # The tracked actor remains distant. The visible exit lies to the left
    # of the current heading. One occluded rear beam prevents the pivot.
    stamp = guide.oncoming.stamp
    actor = cloud(3., 6.)
    assert crossing.target(guide.oncoming, stamp, stamp, robot, ROUTE, state, actor, VIEW)[0] == 'TURN'
    depths = VIEW[3].copy()
    depths[10] = .50
    assert crossing.target(guide.oncoming, stamp, stamp, robot, ROUTE, state, actor,
                           (*VIEW[:3], depths))[0] == 'WAIT'


@pytest.mark.parametrize("sign", [-1., 1.])
def test_prediction_sees_only_the_verified_crossing_leg_and_checks_a_second_track(sign):
    from amr_lite.planning.scan_shield import ScanTrack

    guide = acquire(sign)
    robot = RobotState(0., 0., 0., .4, 0.)
    stamp = guide.oncoming.stamp
    state = path_state(ROUTE, robot, .65)
    args = stamp, robot, ROUTE, state, ROUTE[-1], cloud(2.8, sign * 3.28)
    plan = guide.prepare(*args, coverage=VIEW, scan_stamp=stamp)
    assert guide.mode == "CROSS"
    start, aim = plan.policy_path
    assert start == (robot.x, robot.y) and aim[0] == 1.25 and aim[1] * sign > 0.
    assert path_state(plan.policy_path, robot, .65).local_goal[1] * sign > 0.
    assert guide.command(plan, (0., 0.))[0] == 0.

    # A second obstacle is crossing this specific leg after the original
    # two-second track check, before the vehicle could reach the local target.
    direction = np.asarray(aim) / np.linalg.norm(aim)
    intersection = .45 * 2.5 * direction
    guide.oncoming.history[100] = [(stamp, intersection + [0., 2.5])]
    guide.oncoming.tracker.tracks.append(ScanTrack(
        100, intersection[0], intersection[1] + 2.5, 0., -1., .2, 20, stamp))
    assert guide.prepare(*args, coverage=VIEW, scan_stamp=stamp) == (0., 0.)
    assert guide.mode == "YIELD"


@pytest.mark.parametrize("side", (-1., 1.))
def test_shallow_bend_registers_only_a_visible_onward_astar_behind_the_measured_crossing(side):
    from amr_learned_planner.core.crossing_pass import visible_downstream_crossing

    robot = RobotState(0., 0., 0., .4, 0.)
    path = [(0., 0.), (.6, side*.4), (1.6, -side*.2), (3., side*.25), (8., side*.25), (18., 0.)]
    args = robot, path, path_state(path, robot, .65)
    velocity = np.array([0., -side*.60])
    actor = np.array([3., side*2.4])
    points = cloud(*actor)
    connector = visible_downstream_crossing(*args, points, VIEW, actor, velocity, .30)
    assert connector is not None and connector[1] == side

    # Scaling the separation by the measured object radius matters even
    # when the global A* and the sensor sightline have not changed.
    assert visible_downstream_crossing(*args, points, VIEW, actor, velocity, .55) is None
    assert visible_downstream_crossing(*args, points, VIEW, np.array([3., side*3.]), velocity, .30) is None
    assert visible_downstream_crossing(*args, points, VIEW, actor, -velocity, .30) is None
    assert visible_downstream_crossing(*args, points, VIEW, actor, np.zeros(2), .30) is None
    # The initial chord is clear. A wall on the following A* leg blocks registration.
    blocked = np.vstack((points, cloud(6.42, side*.25)))
    assert visible_downstream_crossing(*args, blocked, VIEW, actor, velocity, .30) is None


@pytest.mark.parametrize("side", (-1., 1.))
def test_current_crossing_track_stays_observed_without_issuing_commands_during_a_corridor_hold(side):
    guide = acquire(side)
    robot = RobotState(0., 0., 0., .0, 0.)
    track_id = guide.crossing.track_id
    # An outside-corridor hold skips guidance.prepare and prediction. The raw
    # scan remains healthy for the full interval before the new A* arrives.
    for stamp in np.arange(1.3, 2.31, .10):
        points = cloud(2.8, side*(4. - .60*stamp))
        assert guide.select_corridor(stamp, robot, ROUTE, None, points, VIEW[:2], scan_stamp=stamp) == ROUTE
    original = next(t for t in guide.oncoming.tracker.tracks if t.track_id == track_id)
    assert original.last_seen == stamp and guide.oncoming.history[track_id][-1][0] == stamp
    v, _ = tick(guide, stamp+.05, points, robot=robot, stamp=stamp)
    assert guide.mode == "CROSS" and guide.crossing.track_id == track_id and v > 0.
    guide.select_corridor(stamp+1., robot, ROUTE, None, points, VIEW[:2], scan_stamp=stamp+.1)
    assert original.last_seen == stamp
    for t in np.arange(stamp+.1, stamp+.8, .1):
        guide.select_corridor(t, robot, ROUTE, None, np.empty((0, 2)), VIEW[:2], scan_stamp=t)
    assert tick(guide, t, np.empty((0, 2)), robot=robot, stamp=t) == (0., 0.)
