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
