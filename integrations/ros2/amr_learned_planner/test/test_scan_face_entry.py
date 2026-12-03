import math

import numpy as np
import pytest

from amr_learned_planner.core.scan_detour import ScanDetour
from amr_lite.envs.dynamics import RobotState


@pytest.mark.parametrize("side", [-1, 1])
def test_depth_step_spanning_wheels_requires_a_persistent_visible_outside_lane(side):
    route = [(0., 0.), (8., 0.)]
    poses = RobotState(0., 0., 0.)
    angles = np.linspace(-math.pi, math.pi, 720)
    valid = np.ones(len(angles), dtype=bool)
    origin = np.array([.25, 0.])
    depths = np.full(len(angles), 8.)
    coverage = angles, valid, origin, depths

    def section(x, low, high, count=32):
        return np.column_stack((np.full(count, x), side * np.linspace(low, high, count)))

    near = section(3., -.78, .24)
    far = section(3.35, .30, 2.95, 84)

    def acquire(faces, scan=coverage):
        detour = ScanDetour()
        for stamp in np.arange(0., .71, .1):
            detour.select(stamp, poses, route, route[-1], np.vstack(faces), scan, True,
                          path_revision=1, scan_stamp=stamp)
            if stamp < .60:
                assert detour.origin is None
        return detour

    measured = acquire([near, far])
    assert measured.origin is not None and not measured.blocked
    assert measured.offset * side < -.78
    # Two smaller objects separated across the lane or in depth cannot
    # stand in for a physically continuous face. One-sided returns also fail.
    assert acquire([near, section(3.35, .78, 2.95)]).origin is None
    assert acquire([near, section(3.90, .30, 2.95)]).origin is None
    assert acquire([near]).origin is None
    assert acquire([section(3., .05, .24), far]).origin is None
    assert acquire([near, far], (angles, valid)).origin is None
    # The far side extends beyond the lateral excursion limit. Occluding the
    # observed near-side escape therefore precludes entry on either flank.
    occluded = depths.copy()
    occluded[angles * side < -.1] = .65
    assert acquire([near, far], (angles, valid, origin, occluded)).origin is None
