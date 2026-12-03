"""Follow the vacated side of a transversely moving return across a measured aisle."""
import math
from dataclasses import dataclass

import numpy as np

from amr_learned_planner.core.crossing_link import register_crossing_route
from amr_learned_planner.core.scan_detour import observed_passage
from amr_lite.planning.path_utils import sample_ahead


def visible_downstream_crossing(robot, path, state, points, coverage, relative, velocity, track_radius=None):
    """Register a curved A* only through a measured passage to its actual onward segment."""
    anchor = np.asarray(sample_ahead(path, state.segment_index, state.projection, 6.))
    near = np.asarray(sample_ahead(path, state.segment_index, state.projection, 4.))
    outward = anchor - near
    span = float(np.linalg.norm(outward))
    if span <= 1.75:
        return None
    axis = outward / span
    normal = np.array([-axis[1], axis[0]])
    crossing, forward = velocity @ normal, velocity @ axis
    if not .28 < abs(crossing) < 1.6 or abs(forward) >= .35 * abs(crossing):
        return None
    lead = anchor - [robot.x, robot.y]
    length = float(np.linalg.norm(lead))
    side_change = lead @ normal
    ahead = relative @ axis
    if (not 1.8 < ahead < lead @ axis - .55 or length >= 7.8
            or abs(side_change) >= 1.8 or side_change * crossing >= 0.
            or (relative @ normal) * crossing >= 0.):
        return None
    delta_v = velocity - .45 * lead / length
    closest = float(np.clip(-relative @ delta_v / (delta_v @ delta_v), 0., 8.))
    c, sn = math.cos(robot.theta), math.sin(robot.theta)
    body = np.array([[c, sn], [-sn, c]])
    local = body @ lead
    separation = relative + delta_v * closest
    if local[0] <= abs(local[1]) or np.linalg.norm(separation) >= 1.15:
        return None
    if abs(side_change) <= .45:
        # A curved proximal route may point nearly along the measured distal
        # aisle. Use the actual crossing geometry to register that aisle.
        # The closest predicted approach must leave the measured footprint
        # behind the moving object, with a visible onward segment on the A*.
        beyond = np.asarray(sample_ahead(path, state.segment_index, state.projection, 7.))
        side = -math.copysign(1., crossing)
        closing = -(delta_v @ axis)
        abeam = ahead / closing if closing > 0. else math.inf
        if (track_radius is None or not 0. < closest <= abeam < 8.
                or np.linalg.norm(separation) < .49 + track_radius
                or -side * ((relative + delta_v * abeam) @ normal) < .49 + track_radius
                or (beyond - anchor) @ axis < .75
                or not observed_passage(points, coverage, local, body @ (beyond - [robot.x, robot.y]))):
            return None
    elif not observed_passage(points, coverage, local):
        return None
    return axis, -math.copysign(1., crossing), max(1.5, ahead - .55)


def visible_turn(coverage, speed):
    """Check the complete rotating footprint plus current braking travel from the actual sensor origin."""
    angles, valid, origin, depths = coverage
    if len(angles) < 2 or abs(angles[-1] - angles[0]) + abs(angles[1] - angles[0]) < math.tau - .01:
        return False
    radius = .49 + max(0., speed) ** 2 / 1.2
    if np.linalg.norm(origin) >= radius:
        return False
    dot = np.cos(angles) * origin[0] + np.sin(angles) * origin[1]
    extent = -dot + np.sqrt(dot ** 2 + radius ** 2 - origin @ origin)
    return np.all(valid & (depths >= extent + .05))


@dataclass
class CrossingPass:
    track_id: int
    origin: np.ndarray
    axis: np.ndarray
    side: float
    entry_length: float
    started: float
    goal: np.ndarray
    registered: np.ndarray | None = None

    @classmethod
    def acquire(cls, tracks, stamp, robot, path, state, heading, points, coverage):
        pos = np.array([robot.x, robot.y])
        axis = np.array([math.cos(heading), math.sin(heading)])
        normal = np.array([-axis[1], axis[0]])
        aligned = abs(math.remainder(robot.theta - heading, math.tau)) <= .35
        for track in tracks.tracker.tracks:
            samples = tracks.history[track.track_id]
            if track.last_seen != stamp or not .15 <= track.radius <= .55 or len(samples) < 8:
                continue
            times = np.array([t for t, _ in samples])
            if times[-1] - times[0] < .9:
                continue
            centers = np.array([p for _, p in samples])
            times -= times.mean()
            velocity = times @ centers / (times @ times)
            residual = centers - (centers.mean(axis=0) + times[:, None] * velocity)
            if (not .28 < np.linalg.norm(velocity) < 1.65
                    or np.max(np.linalg.norm(residual, axis=1)) > .16):
                continue
            relative = centers[-1] - pos
            across, along = velocity @ normal, velocity @ axis
            ahead, side = relative @ axis, relative @ normal
            encounter = ahead / max(.1, .45 - along)
            straight_encounter = (aligned and abs(along) <= .35 * abs(across) and .28 < abs(across) < 1.6
                                  and 1.8 < ahead < 6. and 0. < encounter < 8. and side * across < 0.
                                  and abs(side + across * encounter) <= 1.15)
            connector = visible_downstream_crossing(robot, path, state, points, coverage, relative, velocity, track.radius)
            if connector is not None:
                return cls(track.track_id, pos, *connector, stamp, np.asarray(path[-1]),
                           register_crossing_route(path, state))
            if not straight_encounter:
                continue
            # The entire registered four-metre A* prefix must stay in the
            # same aisle. Looking at two endpoints would miss a local bend.
            projection = np.asarray(state.projection)
            local = [projection]
            length = 0.
            for point in path[state.segment_index + 1:]:
                delta = np.asarray(point) - local[-1]
                step = float(np.linalg.norm(delta))
                if length + step >= 4.:
                    local.append(local[-1] + delta * ((4. - length) / step))
                    break
                local.append(np.asarray(point))
                length += step
            section = np.asarray(local) - projection
            forward = section @ axis
            if forward[-1] < 3.8 or np.any(np.diff(forward) < -.02) or np.any(np.abs(section @ normal) > .18):
                continue
            return cls(track.track_id, pos, axis, -math.copysign(1., across),
                       max(1.5, ahead - .55), stamp, np.asarray(path[-1]), register_crossing_route(path, state))
        return None

    def target(self, tracks, now, stamp, robot, path, state, points, coverage):
        position = np.array([robot.x, robot.y])
        track = next((t for t in tracks.tracker.tracks if t.track_id == self.track_id), None)
        if stamp is None or coverage is None or len(coverage) != 4 or not 0. <= now - stamp <= .50:
            return "WAIT", None
        if track is None or stamp - track.last_seen > .45:
            return "LOST", None
        if track.last_seen != stamp:
            return "WAIT", None
        normal = np.array([-self.axis[1], self.axis[0]])
        relative = np.array([track.x, track.y]) - position
        progress = (position - self.origin) @ self.axis
        if (np.linalg.norm(np.asarray(path[-1]) - self.goal) > .4 + .07 * math.dist(position, path[-1])
                or progress < -.25 or abs((position - self.origin) @ normal) > 1.5):
            return "LOST", None
        reversed_course = np.dot([track.vx, track.vy], normal) * self.side > .25
        if now - self.started > 12. or (stamp - self.started > .5 and reversed_course):
            return "LOST", None
        # Accept this bounded lateral displacement only with a forward live
        # route in the same aisle and a turn that can be checked from this pose.
        downstream = np.asarray(sample_ahead(path, state.segment_index, state.projection, 4.5))
        if ((downstream - position) @ self.axis < 2.0
                or abs((downstream - self.origin) @ normal) > 1.8):
            return "REPLAN", None
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        base = np.array([[c, s], [-s, c]])
        if relative @ self.axis < -.8:
            near = base @ (np.asarray(sample_ahead(path, state.segment_index, state.projection, 1.35)) - position)
            if near[0] > .35 and observed_passage(points, coverage, near):
                return "RELEASE", None
            return "WAIT", None
        lead = 1.25
        offset = self.side * min(1., max(0., (progress + lead) / self.entry_length))
        aim = self.origin + self.axis * (progress + lead) + normal * offset
        local = base @ (aim - position)
        if not observed_passage(points, coverage, local):
            return "WAIT", None
        # Check the approaching track over the control horizon as well as
        # every raw ray through the immediate, currently free drive chord.
        if local[0] < abs(local[1]):
            speed = np.array([track.vx, track.vy])
            t = float(np.clip(-relative @ speed / max(.001, speed @ speed), 0., 2.))
            if visible_turn(coverage, robot.v) and np.linalg.norm(relative + speed * t) > track.radius + .65:
                return "TURN", aim
            return "WAIT", None
        direction = (aim - position) / np.linalg.norm(aim - position)
        dv = np.array([track.vx, track.vy]) - .45 * direction
        t = float(np.clip(-relative @ dv / max(.001, dv @ dv), 0., 2.))
        if np.linalg.norm(relative + dv * t) < track.radius + .49:
            return "WAIT", None
        return "CROSS", aim
