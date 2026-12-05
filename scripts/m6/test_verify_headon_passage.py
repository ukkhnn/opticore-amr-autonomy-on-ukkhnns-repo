import numpy as np
import pytest

from verify_headon_passage import IncompleteTrack, measure_passage


def encounter(*, direction=1, side=1, blocked=False, parked=False, contact=False, original_offset=0.):
    stamps = np.arange(0., 12.01, .05)
    x = np.minimum(stamps, 2.) if blocked else stamps
    y = np.minimum(stamps / 2., 1.) * side
    robot = np.column_stack((stamps, direction * x, y + original_offset))
    obstacle_x = np.full(len(stamps), 5.) if parked else 10. - stamps
    actor = np.column_stack((stamps, direction * obstacle_x, np.zeros_like(stamps)))
    return measure_passage(robot, actor, [0., original_offset], [direction * 15., original_offset],
                           [.5, .5, 1.3], 0., 12., contact)


@pytest.mark.parametrize("direction,side", [(1, 1), (-1, 1), (1, -1), (-1, -1)])
def test_pass_requires_robot_motion_away_from_an_approaching_actor(direction, side):
    result = encounter(direction=direction, side=side)
    assert result["moving_lateral_pass"]
    assert result["abeam_elapsed_s"] == 5.
    assert result["actor_approach_speed_mps"] == 1.
    assert result["robot_side_displacement_m"] == 1.
    assert abs(result["signed_lateral_separation_m"]) == 1.


def test_actor_passing_a_stopped_robot_or_parked_is_not_moving_passage():
    assert not encounter(blocked=True)["moving_lateral_pass"]
    assert not encounter(parked=True)["moving_lateral_pass"]
    assert not encounter(contact=True)["moving_lateral_pass"]
    assert not encounter(side=0, original_offset=1.)["moving_lateral_pass"]
    assert not encounter(side=1, original_offset=-.8)["moving_lateral_pass"]


def test_position_gap_at_encounter_cannot_be_interpolated_as_a_pass():
    t = np.arange(0., 12.01, .05)
    r = np.column_stack((t, t, np.minimum(1., t)))
    actor = np.column_stack((t, 10. - t, t * 0.))
    with pytest.raises(IncompleteTrack, match="gap in physical track"):
        measure_passage(r, actor[(t < 4.) | (t > 6.)], [0., 0.], [15., 0.], [.5, .5],
                        0., 12., False)
