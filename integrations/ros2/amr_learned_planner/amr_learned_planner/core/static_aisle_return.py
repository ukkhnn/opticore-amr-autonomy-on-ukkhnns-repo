"""Reobserve the back of a passed obstruction before returning to a shorter straight A* aisle."""
import math

import numpy as np

from amr_learned_planner.core.scan_detour import observed_passage
from amr_learned_planner.core.visible_rejoin import observed_approach, track_clearance
from amr_learned_planner.core.crossing_link import moving_clearance
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state, remaining_path_distance, sample_ahead


def passed_corner(points, relative, axis, normal, edge):
    """Resolve both the side and the inward-facing extent of the same measured rear corner."""
    along, across = points @ axis, points @ normal
    side = along[(np.abs(across - edge) <= .22) & (along >= -.45) & (along <= 3.5)]
    if len(side) < 8 or np.ptp(side) < .50:
        return False
    rear = side.max()
    if rear < .60 or relative @ axis < rear + .40:
        return False
    inward = (across - edge) * -np.sign(edge)
    back = inward[(np.abs(along - rear) < .18) & (inward > .15) & (inward < 1.2)]
    return len(back) >= 5 and np.ptp(back) >= .30


def static_aisle_return(rejoin, original, now, stamp, robot, current, state, points, coverage, tracks):
    if (rejoin.flank_edge is None or stamp is None or not 0. <= now - stamp <= .50
            or now - rejoin.observed > 25. or coverage is None or len(coverage) != 4
            or math.dist(original[-1], current[-1]) > .12):
        return None
    pos = np.array([robot.x, robot.y])
    axis = rejoin.axis
    normal = np.array([-axis[1], axis[0]])
    relative = pos - rejoin.origin
    if not .80 < relative @ axis < 6. or math.dist(pos, current[-1]) < 8.:
        return None
    c, s = math.cos(robot.theta), math.sin(robot.theta)
    body = np.array([[c, s], [-s, c]])
    if not passed_corner(points @ body + relative, relative, axis, normal, rejoin.flank_edge):
        return None
    earlier = path_state(original, robot, .65)
    shift = np.asarray(earlier.projection) - pos
    if not .50 < abs(shift @ normal) < 3. or (shift @ normal) * rejoin.flank_edge >= 0.:
        return None
    # Keep tracking when the current physical heading already recovers a
    # wheel's lateral offset within the usual 1.35 m pursuit distance.
    if 1.35 * (body[0] @ normal) * np.sign(shift @ normal) >= .24:
        return None
    live_remaining = remaining_path_distance(current, state) + math.dist(pos, state.projection)
    old_remaining = remaining_path_distance(original, earlier)
    for look in (5., 4., 3.):
        gate = np.asarray(sample_ahead(original, earlier.segment_index, earlier.projection, look))
        onward = np.asarray(sample_ahead(original, earlier.segment_index, earlier.projection, look + 1.))
        chord = gate - pos
        distance = float(np.linalg.norm(chord))
        if ((onward - gate) @ axis < .95 or live_remaining - (distance + old_remaining - look) < .36
                or not 1.8 < distance <= 6.):
            continue
        local = body @ chord
        if (abs(math.atan2(local[1], local[0])) > .75
                or not observed_approach(points, coverage, local, tracks, stamp, pos, chord / distance, distance)
                or not observed_passage(points, coverage, local, body @ (onward - pos))
                or not track_clearance(tracks, stamp, gate, (onward - gate) / np.linalg.norm(onward - gate), 1.)):
            continue
        # The new A* must also be reachable across the same observed aisle.
        # Check its forward connector and a full metre continuing on the actual route.
        live = np.asarray(sample_ahead(current, state.segment_index, state.projection, look + 1.5))
        end = np.asarray(sample_ahead(current, state.segment_index, state.projection, look + 2.5))
        # Leave an A* already returning towards the original centreline in control.
        live_offset = (gate - live) @ normal * np.sign(shift @ normal)
        connector = live - gate
        length = float(np.linalg.norm(connector))
        if (live_offset < max(.65, abs(shift @ normal) - .30)
                or connector @ axis < max(.65, .50 * length) or (end - live) @ axis < .95
                or not observed_passage(points, coverage, local, body @ (live - pos), body @ (end - pos))
                or not moving_clearance((pos, gate, live, end), tracks, stamp)
                or not moving_clearance((pos, gate, onward), tracks, stamp)):
            continue
        # Publish only the certified leg and the corresponding original A* tail.
        at_gate = path_state(original, RobotState(float(gate[0]), float(gate[1]), robot.theta), 1.)
        tail = at_gate.segment_index + 1
        if math.dist(gate, original[tail]) < .001:
            tail += 1
        return [tuple(pos), tuple(gate), *original[tail:]]
    return None
