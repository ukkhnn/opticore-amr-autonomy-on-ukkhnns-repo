import math
from types import SimpleNamespace

import numpy as np
import pytest

from amr_learned_planner.core.oncoming_band import OncomingBand
from amr_lite.envs.dynamics import RobotState


def observe(band, stamp, *, side=1, wall=.66, actor_gap=.59, along=1.3, valid=True, view=math.pi,
            inward=False, speed=.4):
    theta = side * (-.22 if inward else .22)
    robot = RobotState(0., 0., theta, speed, 0.)
    angles = np.linspace(-view, view, 720)
    direction = np.column_stack((np.cos(angles + theta), np.sin(angles + theta)))
    mount = .25 * np.array([math.cos(theta), math.sin(theta)])
    depths = np.full(len(angles), 8.)
    # Finite outside wall and the two visible sides of a half-metre object.
    for dim, intercept, low, high in ((1, side*wall, .20, 2.5),
                                      (1, -side*actor_gap, along-.25, along+.25),
                                      (0, along-.25, min(-side*actor_gap, -side*(actor_gap+.5)),
                                       max(-side*actor_gap, -side*(actor_gap+.5)))):
        t = np.divide(intercept-mount[dim], direction[:, dim], out=np.full(len(angles), np.inf),
                      where=np.abs(direction[:, dim]) > 1.e-9)
        other = mount[1-dim] + t*direction[:, 1-dim]
        hit = (t > 0.) & (other >= low) & (other <= high)
        depths[hit] = np.minimum(depths[hit], t[hit])
    sensor = np.array([.25, 0.])
    hit = depths < 8.
    points = sensor + depths[hit, None]*np.column_stack((np.cos(angles[hit]), np.sin(angles[hit])))
    keep = np.ones(len(angles), dtype=bool)
    keep[-1] = valid
    scan = angles, keep, sensor, depths
    track = SimpleNamespace(track_id=7, x=along-.05, y=-side*(actor_gap+.14), radius=.39)
    aisle = SimpleNamespace(acquired=0., axis=np.array([1., 0.]), offset=side*.75)
    return band.hold(aisle, robot, track, stamp, points, scan, np.array([-.78, 0.]))


@pytest.mark.parametrize('side', (-1, 1))
def test_standby_requires_observed_braking_room_and_releases_at_the_rear(side):
    band = OncomingBand()
    decisions = [observe(band, t, side=side, along=1.65-.60*t) for t in np.arange(0., 1.1, .1)]
    assert not decisions[0] and any(decisions)
    assert observe(band, 1.2, side=side, along=.1)
    assert not observe(band, 2.5, side=side, along=-.8)


@pytest.mark.parametrize('changes', [
    {'actor_gap': .37}, {'wall': .51}, {'wall': 1.8}, {'valid': False}, {'view': 2.6}, {'inward': True},
])
def test_standby_rejects_a_conflicting_mover_wall_incomplete_scan_and_unneeded_stop(changes):
    band = OncomingBand()
    assert not any(observe(band, t, along=1.65-.60*t, **changes) for t in np.arange(0., 1.1, .1))


def test_robot_brakes_inside_the_measured_gap_and_starts_after_the_mover_passes():
    band = OncomingBand()
    x = y = 0.
    speed = .4
    stopped = resumed = abeam_x = None
    for t in np.arange(0., 8., .05):
        along = 2.05 - .78*t - x
        if along <= 0. and abeam_x is None:
            abeam_x = x
        hold = observe(band, t, wall=.68-y, actor_gap=.59+y, along=along, speed=speed)
        speed = max(0., speed-.60*.05) if hold else min(.4, speed+.60*.05)
        if hold and speed < .01 and stopped is None:
            stopped = t
        if stopped is not None and not hold and speed > .1:
            resumed = t
        # Keep the outward approach heading until the mover departs.
        angle = .22 if along > -.65 else 0.
        x += .05*speed*math.cos(angle)
        y += .05*speed*math.sin(angle)
        assert min(.68-y, .59+y) > .49
    assert stopped is not None and resumed is not None
    assert x - abeam_x > 1.
