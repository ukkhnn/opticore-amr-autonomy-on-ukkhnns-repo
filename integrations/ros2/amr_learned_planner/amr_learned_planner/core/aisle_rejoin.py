"""Find and revalidate a local return to the current finite A* route."""
import math

import numpy as np


def straight_prefix(path, state, goal):
    """Stop before the first bend leaves the straight aisle's existing band."""
    start = np.asarray(state.projection)
    tangent = np.asarray(state.local_goal) - start
    length = float(np.linalg.norm(tangent))
    if length < .35 or math.dist(path[-1], goal) > .12:
        return None
    axis = tangent / length
    tail = [tuple(start), *path[state.segment_index + 1:]]
    relative = np.asarray(tail) - start
    forward = relative @ axis
    side = relative @ np.array([-axis[1], axis[0]])
    bends = np.flatnonzero((np.abs(side) > .18) | np.r_[False, np.diff(forward) < -.02])
    if not len(bends) or bends[0] < 2:
        return None
    end = int(bends[0]) - 1
    if forward[end] < 4. or math.dist(tail[end], goal) < .65:
        return None
    return tail[:end + 1], tail[end:]


def approach_to_anchor(prefix):
    vertices = np.asarray(prefix)[::-1]
    legs = np.diff(vertices, axis=0)
    lengths = np.linalg.norm(legs, axis=1)
    arc = np.r_[0., np.cumsum(lengths)]
    index = int(np.searchsorted(arc, .65, side="right")) - 1
    return vertices[index] + legs[index] * ((.65 - arc[index]) / lengths[index])


def matching_suffix(path, anchor, approach):
    """Find the latest path through the anchor with the same incoming direction."""
    route = np.asarray(path)
    legs = np.diff(route, axis=0)
    lengths = np.linalg.norm(legs, axis=1)
    arc = np.r_[0., np.cumsum(lengths)]
    matches = []
    for point in (approach, anchor):
        fraction = np.clip(np.sum((point - route[:-1]) * legs, axis=1) / np.maximum(lengths**2, 1e-12), 0., 1.)
        projection = route[:-1] + fraction[:, None] * legs
        gaps = np.linalg.norm(projection - point, axis=1)
        index = int(np.argmin(gaps))
        if gaps[index] > .18:
            return None
        matches.append(arc[index] + fraction[index] * lengths[index])
    if not .30 < matches[1] - matches[0] < 1.25:
        return None
    suffix = [tuple(projection[index]), *path[index + 1:]]
    return suffix[1:] if len(suffix) > 1 and math.dist(suffix[0], suffix[1]) < .01 else suffix


def same_aisle_replacement(path, origin, axis, normal, face_station, fixed_anchor, *, measured_band=None):
    """Find the latest forward return at the original station without changing aisles."""
    route = np.asarray(path)
    stations = (route - origin) @ axis
    anchor_station = float((fixed_anchor - origin) @ axis)
    if anchor_station < face_station + 1.50:
        return None
    crossings = []
    for station in (face_station, anchor_station):
        indices = np.flatnonzero((stations[:-1] < station) & (station <= stations[1:]))
        if len(indices) != 1:
            return None
        i = int(indices[0])
        f = (station - stations[i]) / (stations[i + 1] - stations[i])
        crossings.append((i, route[i] + f * (route[i + 1] - route[i])))
    (first, face), (last, anchor) = crossings
    if first > last:
        return None
    legs = np.vstack((face, route[first + 1:last + 1], anchor))
    advance = np.diff(legs, axis=0)
    within_aisle = np.all(np.abs((legs - fixed_anchor) @ normal) <= 1.)
    if not within_aisle and measured_band is not None:
        # The same surface can span more than the nominal aisle band. Both
        # centreline crossings and the new downstream leg must remain inside
        # the currently measured, continuous face, away from its edges.
        cross = (legs - origin) @ normal
        low, high = measured_band
        within_aisle = np.all((cross >= low + .38) & (cross <= high - .38))
    if (not within_aisle
            or np.any(advance @ axis < -.02)
            or np.linalg.norm(advance, axis=1).sum() > 1.35 * (anchor_station - face_station)):
        return None
    prefix = [*path[:last + 1], tuple(anchor)]
    suffix = [tuple(anchor), *path[last + 1:]]
    return face, anchor, approach_to_anchor(prefix), suffix


def obstruction_ahead(path, state, robot, points):
    """Veto a handoff if a measured return lies on the next six metres of the new path."""
    if not len(points):
        return False
    vertices = np.asarray([state.projection, *path[state.segment_index + 1:]])
    legs = np.diff(vertices, axis=0)
    lengths = np.linalg.norm(legs, axis=1)
    starts = np.r_[0., np.cumsum(lengths[:-1])]
    keep = (starts < 6.) & (lengths > .001)
    if not np.any(keep):
        return False
    legs = legs[keep] * np.minimum(1., (6. - starts[keep]) / lengths[keep])[:, None]
    start = vertices[:-1][keep]
    c, s = math.cos(robot.theta), math.sin(robot.theta)
    hits = points @ np.array([[c, s], [-s, c]]) + [robot.x, robot.y]
    lower = np.minimum(start, start + legs).min(axis=0) - .41
    upper = np.maximum(start, start + legs).max(axis=0) + .41
    hits = hits[np.all((hits >= lower) & (hits <= upper), axis=1)]
    relative = hits[:, None, :] - start
    fraction = np.clip(np.sum(relative * legs, axis=2) / np.sum(legs**2, axis=1), 0., 1.)
    return bool(np.any(np.sum((relative - fraction[:, :, None] * legs)**2, axis=2) < .41**2))


def inside_forward_corridor(path, state, position, turn, stop):
    """Certify the short approach and braking extension inside the live 1m route corridor."""
    route = np.asarray([state.projection, *path[state.segment_index + 1:]])
    stations = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
    if stations[-1] < 2.:
        return False
    distances = np.linspace(0., min(3., stations[-1]), 31)
    ahead = np.column_stack([np.interp(distances, stations, values) for values in route.T])
    # Distance to a finite route is 1-Lipschitz. With samples at most .2m
    # apart, a .90m bound here certifies every intervening pose within 1m.
    for waypoints in ((position, stop), (position, turn, stop)):
        query = []
        for a, b in zip(waypoints, waypoints[1:]):
            query.extend(np.linspace(a, b, max(2, math.ceil(np.linalg.norm(b-a) / .20) + 1)))
        gaps = np.linalg.norm(np.asarray(query)[:, None] - ahead, axis=2)
        if gaps.min(axis=1).max() > .90 or distances[gaps[-1].argmin()] <= distances[gaps[0].argmin()] + .65:
            return False
    return True
