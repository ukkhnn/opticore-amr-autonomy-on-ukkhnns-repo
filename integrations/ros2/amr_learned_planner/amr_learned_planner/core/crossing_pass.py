"""Follow the vacated side of a transversely moving return across a straight aisle."""
import math
from dataclasses import dataclass

import numpy as np

from amr_learned_planner.core.scan_detour import observed_passage
from amr_lite.planning.path_utils import sample_ahead


@dataclass
class CrossingPass:
    track_id: int
    origin: np.ndarray
    axis: np.ndarray
    side: float
    entry_length: float
    started: float
    goal: np.ndarray

    @classmethod
    def acquire(cls, tracks, stamp, robot, path, state, heading):
        pos = np.array([robot.x, robot.y])
        axis = np.array([math.cos(heading), math.sin(heading)])
        normal = np.array([-axis[1], axis[0]])
        if abs(math.remainder(robot.theta - heading, math.tau)) > .35:
            return None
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
            across, along = velocity @ normal, velocity @ axis
            if (not .28 < abs(across) < 1.6 or abs(along) > .35 * abs(across)
                    or np.max(np.linalg.norm(residual, axis=1)) > .16):
                continue
            relative = centers[-1] - pos
            ahead, side = relative @ axis, relative @ normal
            encounter = ahead / max(.1, .45 - along)
            if (not 1.8 < ahead < 6. or not 0. < encounter < 8. or side * across >= 0.
                    or abs(side + across * encounter) > 1.15):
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
                       max(1.5, ahead - .55), stamp, np.asarray(path[-1]))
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
            return "WAIT", None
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
        if local[0] < abs(local[1]) or not observed_passage(points, coverage, local):
            return "WAIT", None
        # Check the approaching track over the control horizon as well as
        # every raw ray through the immediate, currently free drive chord.
        direction = (aim - position) / np.linalg.norm(aim - position)
        dv = np.array([track.vx, track.vy]) - .45 * direction
        t = float(np.clip(-relative @ dv / max(.001, dv @ dv), 0., 2.))
        if np.linalg.norm(relative + dv * t) < track.radius + .49:
            return "WAIT", None
        return "CROSS", aim
