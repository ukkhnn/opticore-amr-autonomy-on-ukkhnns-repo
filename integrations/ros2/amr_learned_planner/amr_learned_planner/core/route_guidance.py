"""Constrain the learned velocity proposal using a finite route and measured scan clearance."""
import math

import numpy as np

from amr_lite.planning.path_utils import sample_ahead


class RouteGuidance:
    """Route-relative passing with hysteresis; consumes only estimated pose, A* path and LiDAR."""

    scan_range = 8.0

    def __init__(self):
        self.reset()

    def reset(self):
        self.offset = 0.0
        self.last_obstacle = -math.inf
        self.turn_sign = 0
        self.wait_until = -math.inf
        self.mode = "TRACK"

    def passing_offset(self, now, along, cross, distance):
        # A retained lane is invalid as soon as new returns occupy it. Late
        # reversals across the original obstacle are unsafe. Brake first, then
        # let a later scan establish a new feasible side.
        if self.offset:
            occupied = (along > -.1) & (along < 2.0) & (np.abs(cross - self.offset) < .42)
            if np.any(occupied):
                self.offset = 0.0
                self.last_obstacle = -math.inf
                self.wait_until = now + .5
        if now < self.wait_until:
            return 0.0

        # Hits retain angular order around the scanner. Split surfaces at depth
        # discontinuities before checking their width in route coordinates.
        gaps = np.flatnonzero(np.hypot(np.diff(along), np.diff(cross)) > .28) + 1
        nearest = None
        for group in np.split(np.arange(len(along)), gaps):
            if len(group) < 3:
                continue
            x, y = along[group], cross[group]
            low, high = float(y.min()), float(y.max())
            front = float(x.min())
            if (front < -1.0 or front > min(7.5, distance - .35)
                    or x.max() - front > 1.0 or high - low > .9
                    or low > .52 or high < -.52):
                continue
            if nearest is None or front < nearest[0]:
                nearest = front, low, high

        if nearest is not None:
            front, low, high = nearest
            # A 0.36 m radius plus clearance must fit inside the original 1 m
            # path corridor. Keep the chosen side while alongside the surface.
            zone = (along > -.3) & (along < max(1.5, front + 1.3))
            candidates = []
            for sign, edge in ((-1, low), (1, high)):
                offset = sign * max(.80, sign * edge + .53)
                if abs(offset) > .95:
                    continue
                clearance = np.min(np.abs(cross[zone] - offset), initial=3.0)
                if clearance >= .44:
                    continuity = sign * self.offset > 0 and now - self.last_obstacle <= 1.2
                    candidates.append((continuity, min(float(clearance), .8), -sign, offset))
            if candidates:
                self.offset = max(candidates)[-1]
                self.last_obstacle = now
        if now - self.last_obstacle > 1.2:
            self.offset = 0.0
        return self.offset

    def target(self, now, robot, path, state, goal, points, proposal):
        destination = math.dist((robot.x, robot.y), goal)
        lead = sample_ahead(path, state.segment_index, state.projection, 1.35)
        dx, dy = lead[0] - state.projection[0], lead[1] - state.projection[1]
        heading = math.atan2(dy, dx) if math.hypot(dx, dy) > .02 else robot.theta + state.heading_error
        c, s = math.cos(heading - robot.theta), math.sin(heading - robot.theta)
        # Express the observed surfaces in route coordinates, with longitudinal
        # distance relative to the robot and lateral distance relative to the path.
        left = math.cos(heading) * (robot.y - state.projection[1]) - math.sin(heading) * (robot.x - state.projection[0])
        along = c * points[:, 0] + s * points[:, 1]
        cross = left - s * points[:, 0] + c * points[:, 1]
        offset = self.passing_offset(now, along, cross, destination)
        if destination <= 1.0:
            aim = goal
            self.mode = "DOCK"
        elif offset:
            # Look ahead on the shifted route. During lane entry a nearer point
            # gains lateral clearance before a closing pedestrian reaches us.
            lead = sample_ahead(path, state.segment_index, state.projection, .65)
            aim = lead[0] - math.sin(heading) * offset, lead[1] + math.cos(heading) * offset
            self.mode = "PASS"
        else:
            aim = lead
            self.mode = "TRACK"

        error = math.remainder(math.atan2(aim[1] - robot.y, aim[0] - robot.x) - robot.theta, math.tau)
        if abs(error) > 2.6:
            if not self.turn_sign:
                self.turn_sign = 1 if error >= 0 else -1
            error = self.turn_sign * abs(error)
        else:
            self.turn_sign = 0
        yaw = max(-.6, min(.6, 1.9 * error))
        # Preserve the policy's proposed angular correction inside a bounded
        # tracking band. Shrink the band at the dock and during lateral transfer.
        margin = .035 if self.mode != "TRACK" else .08
        w = float(np.clip(proposal[1], max(-.6, yaw - margin), min(.6, yaw + margin)))
        max_speed = .45 * max(.24, math.cos(error))
        if self.mode == "DOCK":
            max_speed = min(max_speed, math.sqrt(1.2 * max(.002, destination - .07)))
            if abs(error) > 1.0:
                max_speed = min(max_speed, .06)
        # A full-width obstruction has no visible passing lane: approach it
        # under braking distance and wait for fresh scans to show an opening.
        if not offset and abs(error) < .7:
            corridor = (along > 0) & (np.abs(cross) < .43)
            if np.count_nonzero(corridor) >= 3:
                gap = float(along[corridor].min())
                if gap < min(destination - .15, 1.5):
                    max_speed = min(max_speed, math.sqrt(1.2 * max(0, gap - .70)))
                    self.mode = "YIELD"
        # Outside a measured side passage the learned actor can always slow
        # down or stop. The wider model envelope is needed only to exit an
        # oncoming obstacle's lane with a positively cleared escape path.
        v = min(max_speed, max(0.0, proposal[0]))
        if offset:
            v = min(max_speed, max(v, .435))
        if now < self.wait_until:
            self.mode = "YIELD"
            v = 0.0
        # Watch the immediate drive direction as well as the route centre.
        # This includes unclassified surfaces encountered during a lane change.
        if len(points):
            bearing = max(-.7, min(.7, error))
            a, b = math.cos(bearing), math.sin(bearing)
            forward = a * points[:, 0] + b * points[:, 1]
            lateral = -b * points[:, 0] + a * points[:, 1]
            near = (forward > 0) & (np.abs(lateral) < .40)
            gap = float(np.min(forward[near], initial=math.inf))
            if gap < min(1.15, destination + .15):
                v = min(v, math.sqrt(1.2 * max(0.0, gap - .62)))
                self.mode = "YIELD"
        return v, w
