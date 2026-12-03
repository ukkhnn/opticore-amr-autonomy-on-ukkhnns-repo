"""Connect the registered crossing aisle to a measured downstream leg of the live A*."""
import math

import numpy as np

from amr_learned_planner.core.scan_detour import observed_passage
from amr_learned_planner.core.visible_rejoin import observed_approach
from amr_lite.planning.path_utils import path_state


def register_crossing_route(path, state):
    route = np.asarray([state.projection, *path[state.segment_index + 1:]])
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
    stations = np.arange(.5, min(8., arc[-1]) + .001, .5)
    return np.column_stack([np.interp(stations, arc, dim) for dim in route.T])


def moving_clearance(legs, tracks, stamp):
    """Check all three legs against current centres and their timed linear predictions."""
    for track in tracks:
        age = stamp - track.last_seen
        if not 0. <= age <= .50:
            continue
        velocity = np.array([track.vx, track.vy])
        centre = np.array([track.x, track.y]) + age * velocity
        elapsed = 0.
        for start, end in zip(legs, legs[1:]):
            displacement = end - start
            duration = float(np.linalg.norm(displacement)) / .45
            for predicted in (np.zeros(2), velocity):
                relative = centre + elapsed * predicted - start
                dv = predicted - displacement / duration
                closest = np.clip(-relative @ dv / max(.001, dv @ dv), 0., duration)
                if np.linalg.norm(relative + closest * dv) < .49 + track.radius:
                    return False
            elapsed += duration
    return True


def crossing_gates(crossing, robot, earlier):
    yield from crossing.registered
    if earlier is None:
        return
    # The original surveyed A* is a second source of candidate points
    # in this aisle. Every point still needs a live, fully visible exit.
    old = path_state(earlier, robot, .65)
    direction = np.subtract(earlier[-1], earlier[0])
    if (abs(old.cross_track_error) <= 1.8
            and direction @ crossing.axis > math.cos(.35) * np.linalg.norm(direction)):
        yield from register_crossing_route(earlier, old)


def crossing_link(crossing, now, stamp, robot, path, state, points, coverage, tracks, *, earlier=None):
    """Only the first re-observed leg may use the old route. The exit must be on the current route."""
    if (crossing.registered is None or stamp is None or not 0. <= now - stamp <= .50
            or now - crossing.started > 12. or coverage is None or len(coverage) != 4):
        return None
    track = next((t for t in tracks if t.track_id == crossing.track_id and t.last_seen == stamp), None)
    if track is None:
        return None
    pos = np.array([robot.x, robot.y])
    centre = np.array([track.x, track.y])
    axis = crossing.axis
    trailing = crossing.side * np.array([-axis[1], axis[0]])
    margin = .49 + track.radius
    ahead = (centre - pos) @ axis
    if not .35 < ahead < 6. or np.array([track.vx, track.vy]) @ trailing > .25:
        return None
    c, s = math.cos(robot.theta), math.sin(robot.theta)
    body = np.array([[c, s], [-s, c]])
    route = np.asarray([state.projection, *path[state.segment_index + 1:]])
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
    stations = np.arange(4., min(11., arc[-1] - 1.) + .001, .5)
    anchors = np.column_stack([np.interp(stations, arc, dim) for dim in route.T])
    ends = np.column_stack([np.interp(stations + 1., arc, dim) for dim in route.T])
    onward = (ends - anchors) @ axis > .65
    for gate in crossing_gates(crossing, robot, earlier):
        chord = gate - pos
        distance = float(np.linalg.norm(chord))
        forward = chord @ axis
        beyond = gate - centre
        if (not 1.5 < distance < 6. or forward < .65 * distance
                or beyond @ axis < margin + max(0., np.array([track.vx, track.vy]) @ axis) * 4.
                or beyond @ trailing < margin):
            continue
        # Enter, traverse and leave the object's longitudinal footprint on the
        # vacated side. The onward leg may turn only after that full clearance.
        entry = pos + chord * (max(0., ahead - margin) / forward)
        if (entry - centre) @ trailing < margin:
            continue
        second = anchors - gate
        lengths = np.linalg.norm(second, axis=1)
        travel = distance + lengths
        usable = (onward & (lengths > 1.) & (second @ axis > .65 * lengths)
                  & (travel <= 7.6) & (stations - travel >= .36))
        local = body @ chord
        if (not usable.any() or abs(math.atan2(local[1], local[0])) > .95
                or not observed_approach(points, coverage, local, tracks, stamp, pos, chord / distance, distance)):
            continue
        for i in np.flatnonzero(usable):
            anchor, end = anchors[i], ends[i]
            # The onward metre is part of the actual polyline. A pair of
            # endpoints alone would miss an intervening turn across the actor.
            j, k = np.searchsorted(arc, (stations[i], stations[i] + 1.), side="right")
            onward_leg = np.vstack((anchor, route[j:k], end))
            tangent = (end - anchor) / np.linalg.norm(end - anchor)
            deviation = (onward_leg - anchor) @ np.array([-tangent[1], tangent[0]])
            if np.min(np.diff(onward_leg @ axis), initial=0.) < -.001 or np.max(np.abs(deviation)) > .001:
                continue
            if (observed_passage(points, coverage, local, body @ (anchor - pos), body @ (end - pos))
                    and moving_clearance((pos, gate, anchor, end), tracks, stamp)):
                next_vertex = state.segment_index + int(j)
                return [tuple(pos), tuple(gate), tuple(anchor), *path[next_vertex:]]
    return None
