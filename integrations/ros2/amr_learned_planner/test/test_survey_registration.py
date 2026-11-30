"""Development checks for laser pose estimates against fixed warehouse surfaces."""
import math

import numpy as np
import pytest

from amr_learned_planner.core.survey_registration import FACES, register_scan


def scan_at(pose, faces=FACES):
    angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    theta = pose[2]
    origin = np.array(pose[:2]) + .25 * np.array([math.cos(theta), math.sin(theta)])
    directions = np.array([np.cos(angles + theta), np.sin(angles + theta)])
    ranges = np.full(720, np.inf)
    for axis, coordinate, start, end, side in faces:
        if side * (origin[axis] - coordinate) <= 0:
            continue
        with np.errstate(divide="ignore", invalid="ignore"):
            distance = (coordinate - origin[axis]) / directions[axis]
            crossing = origin[1-axis] + distance * directions[1-axis]
        hits = (distance > .12) & (distance < 25.) & (start < crossing) & (crossing < end)
        ranges[hits] = np.minimum(ranges[hits], distance[hits])
    return ranges


@pytest.mark.parametrize("pose", [(2., 22., -3.12), (52., 22., .55), (4.5, 16.3, -1.)])
def test_fix_at_different_orientations_and_locations(pose):
    ranges = scan_at(pose)
    ranges += np.random.default_rng(731).normal(0., .025, len(ranges))
    ranges[318:350] = 1.3  # an occluding object has no surveyed location
    prior = (pose[0] - .26, pose[1] + .22, pose[2] - .045)
    actual = register_scan(ranges, -math.pi, math.tau / 720, .12, 25., prior)
    assert actual is not None
    assert math.dist(actual[:2], pose[:2]) < .035
    assert abs(math.remainder(actual[2] - pose[2], math.tau)) < .01


def test_unobservable_or_missing_geometry_rejects_fix():
    pose = (25., 22., 0.)
    only_north_wall = scan_at(pose, ((1, 24.9, -3., 57., -1),))
    for ranges in (only_north_wall, np.full(720, np.inf), np.full(720, 25.)):
        assert register_scan(ranges, -math.pi, math.tau / 720, .12, 25., pose) is None
