"""Construct a bounded, scan-visible local path around an obstruction on a straight A* route."""
import math

import numpy as np

from amr_learned_planner.core.aisle_rejoin import (
    approach_to_anchor, matching_suffix, obstruction_ahead, same_aisle_replacement, straight_prefix,
)
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state, sample_ahead


def visible(coverage, bearing):
    angles, valid = coverage
    sector = np.cos(angles - bearing) >= math.cos(.35)
    return np.count_nonzero(sector) >= 12 and np.mean(valid[sector]) >= .90


def clearance(points, target):
    """Distance of the nearest measured return to the finite segment from the base."""
    length = float(np.linalg.norm(target))
    if not 0.0 < length <= 7.9:
        return 0.
    unit = np.asarray(target) / length
    t = np.clip(points @ unit, 0., length)
    return float(np.min(np.hypot(*(points - t[:, None] * unit).T), initial=8.))


def clear_return_from_pose(points, coverage, target):
    """Check the full finite return segment, both clearance edges and the turning footprint."""
    length = float(np.linalg.norm(target))
    if length < .35 or clearance(points, target) < .49:
        return False
    side = np.array([-target[1], target[0]]) * (.49 / length)
    return all(visible(coverage, math.atan2(end[1], end[0])) for end in (target, target - side, target + side))


def measured_return_target(robot, position, base, old_start, rejoin, goal, path, points, coverage):
    """Rebase a blocked return line after the shield has moved the robot clear of it."""
    leg = rejoin - old_start
    length = float(np.linalg.norm(leg))
    if length < .35:
        return None
    direction = leg / length
    projection = old_start + direction * np.clip((position - old_start) @ direction, 0., length)
    remaining = float(np.linalg.norm(rejoin - projection))
    # Outside the 0.40 m drive envelope, a hit on the old projected line
    # can be well clear of the robot's actual footprint and path to the dock.
    if np.linalg.norm(position - projection) <= .40 or remaining <= .35:
        return None
    reference = base @ (projection - position)
    old_lead = (base @ direction) * min(1.5, remaining)
    if clearance(points - reference, old_lead) >= .49:
        return None
    target = np.asarray(goal)
    if math.dist(rejoin, goal) > .12:
        at_join = RobotState(float(rejoin[0]), float(rejoin[1]), robot.theta)
        target = np.asarray(path_state(path, at_join, .65).projection)
        if math.dist(rejoin, target) > .18:
            return None
    return target if clear_return_from_pose(points, coverage, base @ (target - position)) else None


class ScanDetour:
    def __init__(self):
        self.reset()

    def reset(self):
        self.origin = None
        self.last_face = None
        self.clear_side_since = {}
        self.aisle_anchor = None
        self.aisle_approach = None
        self.fixed_anchor = None
        self.aisle_revision = None
        self.last_anchor_scan = None
        self.withdrawn = None
        self.return_from = None
        self.flank_from = None
        self.dock_offset = 0.0
        self.last_adjustment = -math.inf
        self.blocked = False

    def observed_replacement(self, robot, path, goal, points, coverage):
        """A new downstream anchor requires a currently observed obstruction on the new aisle."""
        if (self.fixed_anchor is None or self.return_from is not None or math.dist(path[-1], goal) > .12
                or (np.array([robot.x, robot.y]) - self.origin) @ self.axis > self.front - .35):
            return None
        replacement = same_aisle_replacement(path, self.origin, self.axis, self.normal, self.front, self.fixed_anchor)
        if replacement is None:
            return None
        face, anchor, approach, suffix = replacement
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        base = np.array([[c, s], [-s, c]])
        target = base @ (face - [robot.x, robot.y])
        if np.linalg.norm(target) > 7.5 or not visible(coverage, math.atan2(target[1], target[0])):
            return None
        relative = points - target
        depth = relative @ (base @ self.axis)
        side = relative @ (base @ self.normal)
        band = (np.abs(depth) <= .45) & (np.abs(side) < 1.0)
        if not all(np.count_nonzero(band & mask) >= 3 for mask in (
                np.abs(side) < .22, side > .38, side < -.38)):
            return None
        self.aisle_anchor, self.aisle_approach = anchor, approach
        return suffix

    def select(self, now, robot, path, goal, points, coverage, allow_entry, *, path_revision=None, scan_stamp=None):
        # Even an unchanged A* revision moves in odom when localization
        # updates map->odom. Revalidate its live geometry on a fresh scan.
        current_plan = (self.aisle_revision is not None and path_revision is not None
                        and path_revision >= self.aisle_revision and scan_stamp is not None
                        and (self.last_anchor_scan is None or scan_stamp > self.last_anchor_scan)
                        and 0 <= now - scan_stamp <= .50)
        if self.withdrawn is not None:
            stopped, old_revision, old_scan = self.withdrawn
            if (path_revision is not None and old_revision is not None and path_revision > old_revision
                    and scan_stamp is not None and old_scan is not None and old_scan < scan_stamp <= now
                    and now - scan_stamp <= .50 and now - stopped >= .20
                    and abs(robot.v) <= .06 and abs(robot.w) <= .12 and math.dist(path[-1], goal) <= .12):
                state = path_state(path, robot, 1.1)
                position = np.array([robot.x, robot.y])
                c, s = math.cos(robot.theta), math.sin(robot.theta)
                target = np.array([[c, s], [-s, c]]) @ (np.asarray(state.local_goal) - position)
                bearing = math.atan2(target[1], target[0])
                if self.observed_replacement(robot, path, goal, points, coverage) is not None:
                    self.withdrawn = None
                    self.aisle_revision, self.last_anchor_scan = path_revision, scan_stamp
                    # Hold this tick. follow() checks the new flank before moving.
                elif (math.dist(position, state.projection) <= .35 and np.linalg.norm(target) >= .35
                        and abs(bearing) < .55 and visible(coverage, bearing) and clearance(points, target) >= .46
                        and not obstruction_ahead(path, state, robot, points)):
                    self.reset()
            return path
        if self.aisle_anchor is not None:
            suffix = matching_suffix(path, self.aisle_anchor, self.aisle_approach)
            if not suffix and current_plan:
                suffix = self.observed_replacement(robot, path, goal, points, coverage)
                if suffix is not None:
                    self.last_anchor_scan = scan_stamp
            if not suffix or math.dist(suffix[-1], goal) > .12:
                self.withdrawn = now, path_revision, scan_stamp
                self.blocked = True
                return path
            self.aisle_revision = path_revision
            route = self.follow(now, robot, path, self.aisle_anchor, points, coverage)
        elif self.origin is None:
            if not allow_entry:
                return path
            state = path_state(path, robot, .8)
            split = straight_prefix(path, state, goal)
            if split is None:
                return self.follow(now, robot, path, goal, points, coverage, state)
            prefix, suffix = split
            route = self.follow(now, robot, prefix, prefix[-1], points, coverage)
            if self.origin is not None:
                if math.dist(self.origin, prefix[-1]) < self.front + 1.50:
                    self.reset()
                    return path
                self.aisle_anchor = np.asarray(prefix[-1])
                self.fixed_anchor = self.aisle_anchor.copy()
                self.aisle_revision = path_revision
                self.last_anchor_scan = scan_stamp
                self.aisle_approach = approach_to_anchor(prefix)
        else:
            return self.follow(now, robot, path, goal, points, coverage)
        if self.origin is None:
            return path
        join = 0 if math.dist(route[-1], suffix[0]) > .01 else 1
        return [*route, *suffix[join:]]

    def follow(self, now, robot, path, goal, points, coverage, state=None):
        """Select a flank, follow its visible edge, then verify a line back to the route."""
        if self.origin is None:
            state = state or path_state(path, robot, .8)
            start = np.asarray(state.projection)
            dx, dy = goal[0] - start[0], goal[1] - start[1]
            length = math.hypot(dx, dy)
            if length < 4.:
                return path
            axis = np.array([dx / length, dy / length])
            normal = np.array([-axis[1], axis[0]])
            remaining = np.asarray([state.projection, *path[state.segment_index + 1:]]) - start
            if math.dist(path[-1], goal) > .12:
                return path
            dock_offset = 0.
            if np.max(np.abs(remaining @ normal)) > .18:
                # A* can finish a straight aisle with a short diagonal into
                # the dock. Use the aisle tangent only if every departure
                # from its band starts and ends within half a metre of the
                # goal (less than the 0.60 m chassis length).
                tangent = np.asarray(state.local_goal) - start
                span = float(np.linalg.norm(tangent))
                if span < .35:
                    return path
                axis = tangent / span
                normal = np.array([-axis[1], axis[0]])
                near_dock = np.linalg.norm(remaining - (goal - start), axis=1) <= .50
                dock_legs = near_dock & np.r_[False, near_dock[:-1]]
                lateral = remaining @ normal
                dock_offset = float((goal - start) @ normal)
                if np.any((np.abs(lateral) > .18) & ~dock_legs) or abs(dock_offset) > .48:
                    return path
            if np.min(np.diff(remaining @ axis), initial=0.) < -.02:
                return path
            heading = math.atan2(axis[1], axis[0]) - robot.theta
            if math.cos(heading) < .84:
                return path
            transform = np.array([[math.cos(heading), -math.sin(heading)],
                                  [math.sin(heading), math.cos(heading)]])
            # Matrix columns describe the forward and left path axes in base.
            local = points @ transform
            along, side = local.T
            left = axis[0] * (robot.y - start[1]) - axis[1] * (robot.x - start[0])
            physical_goal = math.dist((robot.x, robot.y), goal)
            groups = np.split(np.arange(len(points)), np.flatnonzero(np.hypot(*np.diff(points, axis=0).T) > .28) + 1)
            alternatives = []
            for group in groups:
                if len(group) < 8:
                    continue
                x, y = along[group], side[group]
                front, lo, hi = float(x.min()), float(y.min()), float(y.max())
                if (not 1.6 < front < min(7.4, physical_goal - 1.) or x.max() - front > .65
                        or not lo + left < -.38 < .38 < hi + left or hi - lo < 1.0):
                    continue
                zone = (along >= front - 1.) & (along <= front + 1.)
                for margin in (.90, .75, .65, .55, 1.05, 1.20):
                    for sign, edge in ((-1, lo), (1, hi)):
                        offset = edge + sign * margin
                        if abs(offset + left) > 3.0:
                            continue
                        entry = transform @ [front - .85, offset]
                        flank = transform @ [front + .10, offset]
                        side_gap = float(np.min(np.abs(side[zone] - offset), initial=8.))
                        gap = min(clearance(points, entry), clearance(points, flank), side_gap)
                        required_gap = .46 if margin == .90 else .52
                        if gap >= required_gap and visible(coverage, math.atan2(flank[1], flank[0])):
                            alternatives.append((front, margin != .90, -min(gap, 1.), abs(offset), offset))
            if not alternatives:
                self.last_face = None
                self.clear_side_since.clear()
                return path
            front = min(alternatives)[0]
            position = np.array([robot.x, robot.y])
            # Returns span the aisle centre. Track that measured intersection
            # independently of which of the open flanks currently ranks first.
            face = position + axis * front - normal * left
            if self.last_face is None or np.linalg.norm(face - self.last_face[0]) > .22:
                self.last_face = face, now
                self.clear_side_since.clear()
            alternatives = [item for item in alternatives if abs(item[0] - front) <= .22]
            signs = {math.copysign(1., item[-1]) for item in alternatives}
            self.clear_side_since = {key: self.clear_side_since.get(key, now) for key in signs}
            eligible = [item for item in alternatives if now - self.clear_side_since[math.copysign(1., item[-1])] >= .60]
            if not eligible:
                return path
            front, _, _, _, offset = min(eligible)
            self.origin, self.axis, self.normal = position, axis, normal
            self.front, self.offset = front, offset
            self.start_cross = left
            self.dock_offset = dock_offset

        position = np.array([robot.x, robot.y])
        progress = float((position - self.origin) @ self.axis)
        goal_progress = float((np.asarray(goal) - self.origin) @ self.axis)
        # Rejoin the original line, accounting for the robot's lateral error
        # when the envelope was first acquired.
        rejoin_station = min(goal_progress, max(self.front + 3.5, progress + 2.8))
        rejoin = np.asarray(goal) - self.axis * (goal_progress - rejoin_station)
        if rejoin_station < goal_progress - .50:
            rejoin -= self.normal * self.dock_offset
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        base = np.array([[c, s], [-s, c]])
        toward = base @ (rejoin - position)
        if self.return_from is None and progress >= self.front + .45 and clearance(points, toward) >= .49:
            if visible(coverage, math.atan2(toward[1], toward[0])):
                self.return_from = tuple(position)
        if self.return_from is not None:
            # Once back on the original path, hand it back to route tracking.
            if abs(float((position - rejoin) @ self.normal)) < .24 and progress > self.front + 1.:
                self.reset()
                return path
            updated = measured_return_target(robot, position, base, self.return_from, rejoin, goal, path, points, coverage)
            if updated is not None:
                self.return_from, rejoin = tuple(position), updated
            route = [self.return_from, tuple(rejoin)]
        else:
            # Only the next section is driven. The forward edge is extended as
            # the flank comes into view; an occluded return route is never cut.
            advance = max(self.front + .9, progress + 2.0)
            shifted = self.origin + self.normal * self.offset
            if self.flank_from is not None:
                route = [self.flank_from, tuple(shifted + self.axis * advance)]
            else:
                route = [tuple(self.origin), tuple(shifted + self.axis * (self.front - .85)),
                         tuple(shifted + self.axis * advance)]
            if advance > goal_progress + 2.5:
                self.blocked = True
                return route
        if math.dist(route[-1], goal) > .01:
            route.append(tuple(goal))
        state = path_state(route, robot, 1.1)
        ahead = base @ (np.asarray(state.local_goal) - position)
        farther = base @ (np.asarray(sample_ahead(route, state.segment_index, state.projection, 2.1)) - position)
        gap = clearance(points, ahead)
        # A wide face can hide its far corner. Inspect the newly revealed
        # flank before entering the narrow part, while a side shift is still
        # reachable. A central obstruction still results in an immediate stop.
        forward_gap = min(gap, clearance(points, farther))
        if (forward_gap < .63 and self.return_from is None and progress >= self.front - 2.0
                and now - self.last_adjustment > .45 and np.linalg.norm(ahead) > .25):
            tangent = ahead / np.linalg.norm(ahead)
            along = points @ tangent
            side = points @ np.array([-tangent[1], tangent[0]])
            closed = (along > 0.) & (along <= 1.25) & (np.abs(side) <= .29)
            alternatives = []
            if not np.any(closed):
                for change in (.22, -.22, .40, -.40):
                    new_offset = np.clip(self.offset + change + self.start_cross, -3., 3.) - self.start_cross
                    if (new_offset * self.offset <= 0 or abs(new_offset) < .68
                            or abs(new_offset - self.offset) < .025):
                        continue
                    shifted = self.origin + self.normal * new_offset
                    targets = [shifted + self.axis * (progress + d) for d in (1.1, 2.1)]
                    near, far = [base @ (point - position) for point in targets]
                    free = min(clearance(points, near), clearance(points, far))
                    if free >= max(.49, forward_gap + .05) and visible(coverage, math.atan2(near[1], near[0])):
                        alternatives.append((min(.72, free), -abs(change), new_offset, targets))
            if alternatives:
                _, _, self.offset, targets = max(alternatives, key=lambda item: item[:2])
                self.last_adjustment = now
                self.flank_from = tuple(position)
                route = [self.flank_from, *(tuple(point) for point in targets), tuple(goal)]
                state = path_state(route, robot, 1.1)
                ahead = base @ (np.asarray(state.local_goal) - position)
                gap = clearance(points, ahead)
        self.blocked = gap < .41 or not visible(coverage, math.atan2(ahead[1], ahead[0]))
        return route
