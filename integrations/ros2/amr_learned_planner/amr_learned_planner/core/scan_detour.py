"""Construct a bounded, scan-visible local path around an obstruction on a straight A* route."""
import math
from itertools import chain

import numpy as np

from amr_learned_planner.core.aisle_rejoin import (
    approach_to_anchor, inside_forward_corridor, matching_suffix, obstruction_ahead, same_aisle_replacement, straight_prefix,
)
from amr_lite.envs.dynamics import RobotState
from amr_lite.planning.path_utils import path_state, sample_ahead


def visible(coverage, bearing):
    angles, valid = coverage[:2]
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


def stepped_faces(groups, along, side, left):
    """Adjacent dense returns can span the wheel track across a short depth step."""
    for first, second in zip(groups, groups[1:]):
        if min(len(first), len(second)) < 8:
            continue
        a, b = first[-1], second[0]
        # A transverse hole this small is narrower than a wheel-to-centre
        # clearance. The allowed depth step stays within one chassis length.
        if abs(side[b] - side[a]) > .12 or abs(along[b] - along[a]) > .45:
            continue
        halves = [side[group] + left for group in (first, second)]
        if any(lateral.min() < -.38 and lateral.max() > .38 for lateral in halves):
            continue
        yield np.concatenate((first, second))


def measured_lane(points, direction, side, front, previous):
    """Find a connected opening between the obstacle and the next observed surface."""
    along, cross = points @ direction, points @ side
    # Pool the side returns beside the leading face. Both boundaries need
    # repeated hits, and an object between them splits the opening.
    slab = np.abs(along - front) <= 1.25
    sides = np.sort(cross[slab])
    openings = np.flatnonzero(np.diff(sides) >= .98)
    for i in openings:
        low, high = sides[i:i + 2]
        if not low < previous < high:
            continue
        if np.count_nonzero(sides[:i + 1] >= low - .25) < 3 or np.count_nonzero(sides[i + 1:] <= high + .25) < 3:
            continue
        # Stay near the obstruction when the visible opening is very wide.
        return low + min(1.05, .5 * (high - low))
    return None


def observed_passage(points, coverage, *ends, verify_near_turn=False):
    """Measure each finite swept leg and sightlines to its footprint edges."""
    if len(coverage) != 4:
        return False
    angles, valid, origin, depths = coverage
    if len(angles) < 2:
        return False
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    mid = (angles[0] + angles[-1]) * .5
    half_fov = abs(angles[-1] - angles[0]) * .5 + abs(angles[1] - angles[0]) * .5
    start = np.zeros(2)
    for index, end in enumerate(ends):
        leg = end - start
        length = float(np.linalg.norm(leg))
        if length < .12:
            return False
        along = leg / length
        side = np.array([-along[1], along[0]])
        corners = (start - .41 * side, start + .41 * side, end - .41 * side, end + .41 * side)
        near_turn = (verify_near_turn and index == 0 and length < .65
                     and all(np.linalg.norm(corner - origin) <= .49 for corner in corners))
        if near_turn:
            # A front-mounted scanner can put the entire departure rectangle
            # inside .49m. Prove a superset out to the tracking lookahead,
            # including every intersecting near beam. The next actual leg
            # still starts at the original turn point.
            if half_fov < math.pi:
                return False
            length = .65
            leg = length * along
            measured_end = start + leg
            corners = (corners[0], corners[1], measured_end - .41 * side, measured_end + .41 * side)
        if clearance(points - start, leg) < .49:
            return False
        if not visible(coverage, math.atan2(end[1], end[0])):
            return False
        # An array with a partial field of view cannot certify an unseen edge.
        for corner in corners:
            if np.linalg.norm(corner - origin) <= .49:
                continue
            bearing = math.atan2(corner[1] - origin[1], corner[0] - origin[0])
            if abs(math.remainder(bearing - mid, math.tau)) > half_fov:
                return False
        # Intersect every raw ray with the swept rectangle. Its full length
        # through the rectangle must precede its first return. This rejects a
        # clear-looking chord hidden behind a wall or even one missing beam.
        near, far = np.zeros(len(angles)), np.full(len(angles), np.inf)
        for axis, low, high in ((along, 0., length), (side, -.41, .41)):
            component = (origin - start) @ axis
            speed = rays @ axis
            parallel = np.abs(speed) < 1.e-9
            denominator = np.where(parallel, 1., speed)
            a, b = (low - component) / denominator, (high - component) / denominator
            near = np.maximum(near, np.where(parallel, -np.inf, np.minimum(a, b)))
            far = np.minimum(far, np.where(parallel, np.inf, np.maximum(a, b)))
            far[parallel & ((component < low) | (component > high))] = -np.inf
        # The starting footprint itself was checked against full scan returns.
        crossed = (far >= near) & (far > (0. if near_turn else .49))
        if not np.any(crossed) or not np.all(valid[crossed] & (depths[crossed] >= far[crossed] + .05)):
            return False
        start = end
    return True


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
        self.face_span = None
        self.terminal_in_aisle = False
        self.clear_side_since = {}
        self.aisle_anchor = None
        self.aisle_approach = None
        self.fixed_anchor = None
        self.aisle_revision = None
        self.last_anchor_scan = None
        self.withdrawn = None
        self.return_from = None
        self.flank_from = None
        self.flank_gate = None
        self.live_passage = False
        self.partial = False
        self.partial_revision = self.partial_scan = None
        self.dock_offset = 0.0
        self.last_adjustment = -math.inf
        self.blocked = False

    def observed_replacement(self, robot, path, goal, points, coverage):
        """A new downstream anchor requires a currently observed obstruction on the new aisle."""
        if (self.fixed_anchor is None or self.return_from is not None or math.dist(path[-1], goal) > .12
                or (np.array([robot.x, robot.y]) - self.origin) @ self.axis > self.front - .35):
            return None
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        base = np.array([[c, s], [-s, c]])
        position = np.asarray([robot.x, robot.y]) - self.origin
        measured_band = None
        if self.face_span is not None:
            depth = points @ (base @ self.axis) + position @ self.axis
            cross = points @ (base @ self.normal) + position @ self.normal
            sides = np.sort(cross[np.abs(depth - self.front) <= .45])
            for group in np.split(sides, np.flatnonzero(np.diff(sides) > .28) + 1):
                if (len(group) >= 8 and group[0] < -self.start_cross - .38
                        and group[-1] > -self.start_cross + .38):
                    measured_band = max(group[0], self.face_span[0]), min(group[-1], self.face_span[1])
                    break
        replacement = same_aisle_replacement(path, self.origin, self.axis, self.normal, self.front,
                                             self.fixed_anchor, measured_band=measured_band)
        if replacement is None:
            return None
        face, anchor, approach, suffix = replacement
        target = base @ (face - [robot.x, robot.y])
        if np.linalg.norm(target) > 7.5 or not visible(coverage, math.atan2(target[1], target[0])):
            return None
        relative = points - target
        depth = relative @ (base @ self.axis)
        side = relative @ (base @ self.normal)
        band = (np.abs(depth) <= .45) & (np.abs(side) < 1.0)
        spanning = all(np.count_nonzero(band & mask) >= 3 for mask in (
            np.abs(side) < .22, side > .38, side < -.38))
        if not spanning:
            # A parallel replan can still run into the same measured face
            # near its tip. The outer wheels are 0.24 m from the centreline.
            # Require overlap with the same observed face in both scans,
            # multiple returns inside the wheel envelope, and a visible flank.
            across = (face - self.origin) @ self.normal
            if (measured_band is None or self.flank_gate is None or len(coverage) != 4
                    or not measured_band[0] - .24 < across < measured_band[1] + .24
                    or np.count_nonzero(band & (np.abs(side) < .24)) < 3):
                return None
            pos = np.array([robot.x, robot.y])
            progress = (pos - self.origin) @ self.axis
            flank = self.origin + self.normal * self.offset
            entry = flank + self.axis * max(self.front - .85, progress + .65)
            exit = flank + self.axis * max(self.front + .65, progress + 1.65)
            if not observed_passage(points, coverage, base @ (entry - pos), base @ (exit - pos)):
                return None
        self.aisle_anchor, self.aisle_approach = anchor, approach
        return suffix

    def visible_global_exit(self, robot, path, points, coverage):
        """Release a local detour once the new A* actually traverses the clear side."""
        pos = np.array([robot.x, robot.y])
        # Within scan range the existing terminal connector checks the actual
        # dock. This handoff serves a route that continues beyond the sensor.
        if (self.return_from is None or len(coverage) != 4 or math.dist(pos, path[-1]) <= 7.9
                or (pos - self.origin) @ self.axis < self.front + .45):
            return False
        state = path_state(path, robot, 1.35)
        if math.dist(pos, state.projection) > .35:
            return False
        far = np.asarray(sample_ahead(path, state.segment_index, state.projection, 3.0))
        if (far - pos) @ self.axis < 1.35 or (far - self.origin) @ self.axis < self.front + 1.5:
            return False
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        base = np.array([[c, s], [-s, c]])
        near = base @ (np.asarray(state.local_goal) - pos)
        # Check the pursuit target, the next stretch of the live path, and
        # its actual finite polyline for a curve back through the obstacle.
        return (observed_passage(points, coverage, near, base @ (far - pos))
                and not obstruction_ahead(path, state, robot, points))

    def join_visible_route(self, robot, path, goal, points, coverage):
        """Connect the measured flank to a forward point of the latest actual A*."""
        if self.flank_gate is None or len(coverage) != 4 or math.dist(path[-1], goal) > .12:
            return None
        position = np.array([robot.x, robot.y])
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        base = np.array([[c, s], [-s, c]])
        vertices = np.asarray(path)
        station = (vertices - self.origin) @ self.axis
        lateral = (vertices - self.origin) @ self.normal
        progress = float((position - self.origin) @ self.axis)
        # Only the same local terminal or a forward section *inside the
        # observed pass* can take over. A route across the wall, on the other
        # flank or in a parallel aisle cannot borrow this measured connector.
        candidates = []
        current_dock_in_band = (self.terminal_in_aisle and self.face_span[0] + .38 <= lateral[-1]
                                <= self.face_span[1] - .38)
        if current_dock_in_band or math.dist(self.fixed_anchor, goal) <= 1.0:
            candidates.append(len(path) - 1)
        for distance in (1.35, .70):
            section = max(progress + 1.5, self.front + distance)
            crossings = np.flatnonzero((station[:-1] < section) & (station[1:] >= section))
            if len(crossings) != 1:
                continue
            i = int(crossings[0] + 1)
            if (abs(lateral[i] - self.offset) < 1.0 and lateral[i] * self.offset > 0.
                    and i not in candidates):
                candidates.append(i)
        for i in candidates:
            target = base @ (vertices[i] - position)
            if np.linalg.norm(target) > 7.8 or station[i] < max(progress + .25, self.front + .60):
                continue
            # Look for the shortest visible turn around the observed surface.
            # Keep all gates on the bounded, measured opening. Its outward
            # extent never comes from the new A* or an arbitrary global strip.
            first = max(self.front - .85, progress + .35)
            last = min(self.front + 2.1, station[i] - .25)
            gates = []
            if first <= last:
                for x in np.linspace(first, last, max(2, math.ceil((last - first) / .60) + 1)):
                    gate = self.origin + x * self.axis + self.offset * self.normal
                    local = base @ (gate - position)
                    gates.append((np.linalg.norm(local) + np.linalg.norm(target - local), local, gate))
            # A straight path becomes eligible only after passing the acquired
            # face. Before that, preserve the verified turn on the selected side.
            if progress >= self.front + .45:
                gates.append((np.linalg.norm(target), None, None))
            for _, local, gate in sorted(gates, key=lambda item: item[0]):
                legs = (local, target) if local is not None else (target,)
                if not observed_passage(points, coverage, *legs):
                    continue
                route = [tuple(position)]
                if gate is not None:
                    route.append(tuple(gate))
                route.extend(path[i:])
                state = path_state(route, robot, 1.35)
                lead = base @ (np.asarray(state.local_goal) - position)
                if observed_passage(points, coverage, lead):
                    return route
        return None

    def flank_step(self, robot, path, goal, points, coverage):
        """Permit only the next measured step beside a registered face."""
        pos = np.array([robot.x, robot.y])
        if (self.flank_gate is None or self.face_span is None or self.return_from is not None
                or len(coverage) != 4 or math.dist(path[-1], goal) > .12 or math.dist(pos, goal) <= 7.9):
            return None
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        body = np.array([[c, s], [-s, c]])
        sign = math.copysign(1., self.offset)
        axis, lateral = body @ self.axis, body @ (sign * self.normal)
        progress, cross = (pos - self.origin) @ self.axis, (pos - self.origin) @ self.normal
        # Both boundaries of the original opening and the edge of the same
        # transverse face must be visible in this scan.
        ahead = self.front - progress
        depth = points @ axis
        side = points @ lateral
        edge = min(self.face_span) if sign < 0. else max(self.face_span)
        if np.count_nonzero((np.abs(depth - ahead) <= .65) & (np.abs(side + sign*(cross-edge)) <= .45)) < 3:
            return None
        old_lane = sign * (self.offset - cross)
        lane = measured_lane(points, axis, lateral, max(ahead, .85), old_lane)
        if lane is None:
            return None
        local = max(ahead + .10, 1.35) * axis + lane * lateral
        direction = local / np.linalg.norm(local)
        bearing = math.atan2(direction[1], direction[0])
        if abs(bearing) > .65:
            return None
        # At the drive cap reserve the .50s scan lease, one control tick
        # and braking distance at .60m/s² beyond the end of the leg.
        speed = max(.45, robot.v)
        brake = speed * .55 + speed**2 / 1.2
        state = path_state(path, robot, .65)
        arc_start = .45 * np.array([math.cos(.5*bearing), math.sin(.5*bearing)])
        for length in (1.35, 1.0):
            end = direction * length
            stop = direction * (length + brake)
            if progress + stop @ axis > self.front + 2.1:
                continue
            if (inside_forward_corridor(path, state, pos, pos + body.T @ arc_start, pos + body.T @ stop)
                    and observed_passage(points, coverage, stop)
                    and observed_passage(points, coverage, arc_start, end, stop, verify_near_turn=True)):
                return [tuple(pos), tuple(pos + body.T @ end)]
        return None

    def select(self, now, robot, path, goal, points, coverage, allow_entry, *, path_revision=None, scan_stamp=None):
        # A partial step is single-tick authority. The full route logic starts
        # from its blocked state again on every fresh control cycle.
        if self.partial:
            self.blocked = True
            self.partial = False
        if self.partial_scan is not None and (
                scan_stamp is None or scan_stamp < self.partial_scan or not 0. <= now - scan_stamp <= .50
                or path_revision is None or path_revision < self.partial_revision):
            self.blocked = True
            return path
        result = self.select_route(now, robot, path, goal, points, coverage, allow_entry,
                                   path_revision=path_revision, scan_stamp=scan_stamp)
        if (not self.blocked or self.withdrawn is None or self.aisle_revision is None
                or path_revision is None or path_revision < self.aisle_revision
                or scan_stamp is None or not 0. <= now - scan_stamp <= .50
                or self.last_anchor_scan is not None and scan_stamp < self.last_anchor_scan):
            return result
        step = self.flank_step(robot, path, goal, points, coverage)
        if step is None:
            return result
        self.partial, self.blocked = True, False
        self.partial_revision, self.partial_scan = path_revision, scan_stamp
        return step

    def select_route(self, now, robot, path, goal, points, coverage, allow_entry, *, path_revision=None, scan_stamp=None):
        # Even an unchanged A* revision moves in odom when localization
        # updates map->odom. Revalidate its live geometry on a fresh scan.
        current_plan = (self.aisle_revision is not None and path_revision is not None
                        and path_revision >= self.aisle_revision and scan_stamp is not None
                        and (self.last_anchor_scan is None or scan_stamp > self.last_anchor_scan)
                        and 0 <= now - scan_stamp <= .50)
        if (self.origin is not None and scan_stamp is not None and 0 <= now - scan_stamp <= .50
                and (self.last_anchor_scan is None or scan_stamp >= self.last_anchor_scan)
                and (self.aisle_revision is None or path_revision is not None and path_revision >= self.aisle_revision)
                and math.dist(path[-1], goal) <= .12 and self.visible_global_exit(robot, path, points, coverage)):
            self.reset()
            return path
        if self.live_passage:
            live = (path_revision is not None and path_revision >= self.aisle_revision
                    and scan_stamp is not None and scan_stamp >= self.last_anchor_scan and 0 <= now - scan_stamp <= .50)
            if live and math.dist((robot.x, robot.y), goal) <= 1.0 and math.dist(path[-1], goal) <= .12:
                target = np.asarray(goal) - [robot.x, robot.y]
                c, s = math.cos(robot.theta), math.sin(robot.theta)
                if observed_passage(points, coverage, np.array([[c, s], [-s, c]]) @ target):
                    self.reset()
                    return path
            route = self.join_visible_route(robot, path, goal, points, coverage) if live else None
            if route is not None:
                self.aisle_revision, self.last_anchor_scan = path_revision, scan_stamp
                self.withdrawn = None
                self.blocked = False
                return route
            self.blocked = True
            if self.withdrawn is None:
                self.withdrawn = now, self.aisle_revision, self.last_anchor_scan
            if not live:
                return path
            # A transient scan occlusion may clear at the next update. If it
            # persists, allow the existing stopped, fresh-plan handoff below.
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
                    self.live_passage = False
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
            if not suffix and current_plan:
                route = self.join_visible_route(robot, path, goal, points, coverage)
                if route is not None:
                    self.live_passage = True
                    self.aisle_revision, self.last_anchor_scan = path_revision, scan_stamp
                    self.blocked = False
                    return route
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
                # A straight aisle may end with a finite diagonal into its
                # dock. Register the actual original A* tail inside the
                # measured aisle before the robot loses sight of the face.
                tail = np.asarray(suffix) - self.origin
                low, high = self.face_span
                cross = tail @ self.normal
                self.terminal_in_aisle = bool(np.all(np.diff(tail @ self.axis) >= -.02)
                                              and np.all((cross >= low + .38) & (cross <= high - .38)))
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
            # Keep single-face matches first. A split face is corroborated by
            # both full raw-beam swept legs into the measured outside opening.
            joined = stepped_faces(groups, along, side, left) if len(coverage) == 4 else ()
            for i, group in enumerate(chain(groups, joined)):
                if i == len(groups) and alternatives:
                    break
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
                        if (gap >= required_gap and visible(coverage, math.atan2(flank[1], flank[0]))
                                and (i < len(groups) or observed_passage(points, coverage, entry, flank))):
                            alternatives.append((front, margin != .90, -min(gap, 1.), abs(offset), offset, lo, hi))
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
            signs = {math.copysign(1., item[4]) for item in alternatives}
            self.clear_side_since = {key: self.clear_side_since.get(key, now) for key in signs}
            eligible = [item for item in alternatives if now - self.clear_side_since[math.copysign(1., item[4])] >= .60]
            if not eligible:
                return path
            front, _, _, _, offset, lo, hi = min(eligible)
            self.face_span = lo, hi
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
                route = [self.flank_from]
                if self.flank_gate is not None:
                    route.append(self.flank_gate)
                route.append(tuple(shifted + self.axis * advance))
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
        # Follow the measured opening itself when both obstacle and outer
        # boundary resolve. The global aisle's centreline may move by several
        # grid cells between replans and cannot define the usable edge.
        if self.return_from is None and now - self.last_adjustment > .45:
            sign = math.copysign(1., self.offset)
            side = base @ (sign * self.normal)
            direction = base @ self.axis
            cross = float((position - self.origin) @ self.normal)
            previous = sign * (self.offset - cross)
            lane = (measured_lane(points, direction, side, max(self.front - progress, .85), previous)
                    if len(coverage) == 4 else None)
            forward_gap = min(gap, clearance(points, farther))
            tangent = ahead / max(.001, np.linalg.norm(ahead))
            longitudinal = points @ tangent
            closed = np.any((longitudinal > 0.) & (longitudinal <= 1.25)
                            & (np.abs(points @ [-tangent[1], tangent[0]]) <= .29))
            if lane is not None and abs(lane - previous) > .12 and not closed:
                # Connect the actual pose to the measured gate, then follow
                # its visible side. The downstream A* anchor stays live.
                entry_station = max(self.front - .85, progress + .85)
                exit_station = max(entry_station + 1.15, progress + 2.1)
                entry = direction * (entry_station - progress) + side * lane
                exit = direction * (exit_station - progress) + side * lane
                if observed_passage(points, coverage, entry, exit):
                    self.offset = cross + sign * lane
                    self.flank_from = tuple(position)
                    self.flank_gate = tuple(position + base.T @ entry)
                    self.last_adjustment = now
                    route = [self.flank_from, self.flank_gate, tuple(position + base.T @ exit), tuple(goal)]
            elif (forward_gap < .63 and progress >= self.front - 2.0
                  and abs(self.offset + self.start_cross) <= 3. and not closed):
                # With only one boundary, stay inside the initially surveyed
                # aisle and select the best measured finite chord in that band.
                alternatives = []
                lower = max(-3. - self.start_cross, self.offset - .40)
                upper = min(3. - self.start_cross, self.offset + .40)
                for offset in np.linspace(lower, upper, 7):
                    if offset * self.offset <= 0. or abs(offset) < .68 or abs(offset - self.offset) < .025:
                        continue
                    shifted = self.origin + self.normal * offset
                    targets = [shifted + self.axis * (progress + d) for d in (1.1, 2.1)]
                    near, far = [base @ (point - position) for point in targets]
                    free = min(clearance(points, near), clearance(points, far))
                    if free >= max(.49, forward_gap + .05) and visible(coverage, math.atan2(near[1], near[0])):
                        alternatives.append((min(.72, free), -abs(offset - self.offset), offset, targets))
                if alternatives:
                    _, _, self.offset, targets = max(alternatives, key=lambda item: item[:2])
                    self.last_adjustment = now
                    self.flank_from, self.flank_gate = tuple(position), None
                    route = [self.flank_from, *(tuple(point) for point in targets), tuple(goal)]
            if self.last_adjustment == now:
                state = path_state(route, robot, 1.1)
                ahead = base @ (np.asarray(state.local_goal) - position)
                gap = clearance(points, ahead)
        self.blocked = gap < .41 or not visible(coverage, math.atan2(ahead[1], ahead[0]))
        if self.flank_gate is not None and self.return_from is None and not self.blocked:
            # The tracker aims 1.35 m ahead. At each update confirm its actual
            # drive chord and both swept edges before advancing on this flank.
            lead = sample_ahead(route, state.segment_index, state.projection, 1.35)
            self.blocked = not observed_passage(points, coverage, base @ (np.asarray(lead) - position))
        return route
