"""Register a warehouse laser scan to fixed, surveyed building faces in the map frame."""
import math

import numpy as np


# The M2 warehouse has a 60 x 40 m perimeter, a 0.2 m wall thickness and
# a map origin 3 m east and 15 m north of its southwest exterior wall centre.
# Each row is (normal axis, face coordinate, tangent start/end, visible side).
# Loading-bay partitions and the four aisle partitions are fixed to the floor.
# No movable furniture, mission or station locations are used for localization.
FACES = (
    (0, -2.9, -15., 25., 1), (0, 56.9, -15., 25., -1),
    (1, -14.9, -3., 57., 1), (1, 24.9, -3., 57., -1),
    (0, -1., 13., 25., 1),
    (1, 18.875, -3., 7., -1), (1, 19.125, -3., 7., 1),
    (1, 18.875, 47., 57., -1), (1, 19.125, 47., 57., 1),
    *((0, x + side * .125, -5.5, 5.5, side)
      for x in (10.375, 12.625, 45.375, 47.625) for side in (-1, 1)),
)


def _constraints(points, pose, window):
    """Point-to-line ICP, with partial occlusions and short returns rejected."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    rotated = points @ np.array([[c, s], [-s, c]])
    world = rotated + pose[:2]
    rows, targets, axes = [], [], set()
    for axis, face, lower, upper, side in FACES:
        if (pose[axis] - face) * side <= 0:
            continue
        tangent = 1 - axis
        residual = face - world[:, axis]
        mask = ((np.abs(residual) < window) & (world[:, tangent] > lower + .12)
                & (world[:, tangent] < upper - .12))
        ids = np.flatnonzero(mask)
        if len(ids) < 10:
            continue
        # A short object or an incidental crossing of this geometric line
        # cannot establish its position. Require extent along the face.
        span = np.percentile(world[ids, tangent], [10, 90])
        if span[1] - span[0] < 1.25:
            continue
        # Make each face contribute at most 60 samples, even close up.
        if len(ids) > 60:
            ids = ids[np.linspace(0, len(ids) - 1, 60).astype(int)]
        jacobian = np.zeros((len(ids), 3))
        jacobian[:, axis] = 1.
        jacobian[:, 2] = -rotated[ids, 1] if axis == 0 else rotated[ids, 0]
        rows.append(jacobian)
        targets.append(residual[ids])
        axes.add(axis)
    if len(axes) != 2:
        return None
    return np.concatenate(rows), np.concatenate(targets)


def register_scan(ranges, angle_min, angle_increment, range_min, range_max, prior_pose, *, mount_x=.25):
    """Return a constrained map (x,y,yaw) fix, or None to retain the AMCL prior."""
    pose = np.array(prior_pose, dtype=float)
    if pose.shape != (3,) or not np.isfinite(pose).all():
        return None
    if (not all(map(math.isfinite, (angle_min, angle_increment, range_min, range_max, mount_x)))
            or angle_increment <= 0 or not 0 <= range_min < range_max):
        return None
    ranges = np.asarray(ranges)
    if ranges.ndim != 1:
        return None
    # Infinity and maximum-range returns do not locate a physical surface.
    ids = np.flatnonzero(np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max - .05))[::2]
    if len(ids) < 20:
        return None
    angles = angle_min + ids * angle_increment
    points = np.column_stack((mount_x + ranges[ids] * np.cos(angles), ranges[ids] * np.sin(angles)))
    initial = pose.copy()
    for window in (.65, .35, .18, .10):
        system = _constraints(points, pose, window)
        if system is None:
            return None
        jacobian, residual = system
        # Huber weights limit off-wall returns in the coarse acquisition.
        weights = np.sqrt(np.minimum(1., window / (3. * np.maximum(np.abs(residual), .0001))))
        step, _, rank, _ = np.linalg.lstsq(jacobian * weights[:, None], residual * weights, rcond=None)
        if rank < 3:
            return None
        pose += step
        if np.linalg.norm(pose[:2] - initial[:2]) > .80 or abs(pose[2] - initial[2]) > .18:
            return None
    final = _constraints(points, pose, .075)
    if final is None or np.median(np.abs(final[1])) > .04:
        return None
    return float(pose[0]), float(pose[1]), math.remainder(float(pose[2]), math.tau)
