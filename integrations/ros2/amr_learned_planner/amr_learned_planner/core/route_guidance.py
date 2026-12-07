"""Constrain the learned velocity proposal using a finite route and measured scan clearance."""
import math
from dataclasses import dataclass

import numpy as np

from amr_learned_planner.core.crossing_link import crossing_link
from amr_learned_planner.core.crossing_pass import CrossingPass
from amr_learned_planner.core.passed_aisle import PassedAisle
from amr_learned_planner.core.oncoming_band import OncomingBand
from amr_learned_planner.core.scan_detour import ScanDetour, observed_passage
from amr_learned_planner.core.static_aisle_return import static_aisle_return
from amr_learned_planner.core.visible_rejoin import VisibleRejoin, observed_approach
from amr_lite.planning.path_utils import nearest_segment, path_state, remaining_path_distance, sample_ahead
from amr_lite.planning.scan_shield import ScanObstacleTracker


def relative_geometry(robot, points, reference, tangent):
    c, s = math.cos(tangent - robot.theta), math.sin(tangent - robot.theta)
    cross_error = math.cos(tangent) * (robot.y - reference[1]) - math.sin(tangent) * (robot.x - reference[0])
    return c * points[:, 0] + s * points[:, 1], cross_error - s * points[:, 0] + c * points[:, 1]


def route_gap(points, vertices):
    legs = np.diff(vertices, axis=0)
    relative = points[:, None, :] - vertices[:-1]
    fraction = np.clip(np.sum(relative * legs, axis=2) / np.maximum(np.sum(legs**2, axis=1), 1e-12), 0., 1.)
    return np.min(np.linalg.norm(relative - fraction[:, :, None] * legs, axis=2))


def resampled_side_face(group, cloud, earlier, vertices):
    """Check whether sparse returns moved along an extended face clear of the actual route."""
    center = group.mean(axis=0)
    _, spread, axes = np.linalg.svd(group - center, full_matrices=False)
    if spread[0] < .12 or spread[1] > .25 * spread[0]:
        return False
    tangent, normal = axes
    if abs((earlier - center) @ normal) > .08:
        return False
    delta = cloud - center
    along = np.sort(delta[np.abs(delta @ normal) <= .08] @ tangent)
    left = np.searchsorted(along, -.80, side="right") - 1
    right = np.searchsorted(along, .80)
    if left < 0 or right == len(along) or np.max(np.diff(along[left:right + 1])) > .50:
        return False
    # The 5 cm interpolation bound and 8 cm face thickness leave at least
    # the original 52 cm clearance everywhere on this measured 1.6 m edge.
    edge = center + np.linspace(-.80, .80, 17)[:, None] * tangent
    return route_gap(edge, vertices) > .52 + .05 + .08


@dataclass
class MovingPass:
    origin: np.ndarray
    axis: np.ndarray
    offset: float
    first: np.ndarray
    center: np.ndarray
    stamp: float
    active: bool = False

    def aim(self, robot, distance):
        normal = np.array([-self.axis[1], self.axis[0]])
        progress = (np.asarray([robot.x, robot.y]) - self.origin) @ self.axis
        return self.origin + self.axis * (progress + distance) + normal * self.offset

    def visible_aim(self, robot, path, state, points, coverage):
        return visible_passing_aim(self.origin, self.axis, self.offset, .65, robot, path, state, points, coverage)


def visible_passing_aim(origin, axis, offset, lead, robot, path, state, points, coverage):
    pos = np.asarray([robot.x, robot.y])
    if coverage is None or math.dist(pos, state.projection) > 1.:
        return None
    # The live A* must still lead into this aisle beyond the escape chord.
    normal = np.array([-axis[1], axis[0]])
    for horizon in (3., 5., 7.):
        downstream = np.asarray(sample_ahead(path, state.segment_index, state.projection, horizon))
        if (downstream - pos) @ axis >= 2.1 and abs((downstream - origin) @ normal) <= 1.:
            break
    else:
        return None
    c, s = math.cos(robot.theta), math.sin(robot.theta)
    base = np.array([[c, s], [-s, c]])
    lane = pos + normal * (offset - (pos - origin) @ normal)
    aim = lane + lead * axis
    escape = lane + 2.1 * axis
    if observed_passage(points, coverage, base @ (aim - pos), base @ (escape - pos)):
        return aim
    return None


@dataclass
class PassingAisle:
    """The finite six metres of the accepted A* used to enter a straight passing lane."""
    origin: np.ndarray
    axis: np.ndarray
    offset: float
    acquired: float
    goal: np.ndarray
    intervened: bool = False
    cleared: float | None = None
    handoff_revision: int | None = None
    measured_entry: bool = False

    @classmethod
    def from_route(cls, path, state, axis, offset, stamp):
        normal = np.array([-axis[1], axis[0]])
        route = np.asarray([state.projection, *path[state.segment_index + 1:]])
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
        end = sample_ahead(path, state.segment_index, state.projection, 6.)
        local = np.vstack((route[arc < 6.], end)) - state.projection
        forward = local @ axis
        if forward[-1] < 5.8 or np.any(np.diff(forward) < -.02) or np.any(np.abs(local @ normal) > .15):
            return None
        return cls(np.asarray(state.projection), axis, math.copysign(.88, offset), stamp, np.asarray(path[-1]))

    def entry_legs(self, position, normal, offset):
        lateral_shift = normal * (offset - (position - self.origin) @ normal)
        return lateral_shift + 1.20 * self.axis, lateral_shift + 4.2 * self.axis

    def observes_entry(self, position, body, normal, offset, points, coverage):
        join, exit_point = self.entry_legs(position, normal, offset)
        entry = body @ join
        return (entry[0] >= abs(entry[1])
                and observed_passage(points, coverage, entry, body @ exit_point))

    def clears_incumbent(self, position, normal, offset, velocity, along, cross, closing, lateral, radius):
        """Check the initial chord and the signed lane gap until the moving body has passed."""
        margin = .49 + radius
        join, exit_point = self.entry_legs(position, normal, offset)
        length = np.linalg.norm(join)
        entry_speed = velocity @ join / length
        if entry_speed <= 0. or np.sign(offset) * (offset - cross) <= margin:
            return False
        station = join @ self.axis
        join_time = length / min(entry_speed, .45)
        if along - closing * join_time - station <= margin:
            return False
        # The diagonal chord gives less axial progress than the subsequent straight.
        # Use its slower rate until the entire clearance radius is behind the robot.
        until_rear = (along + margin) / (closing + station / join_time)
        final_cross = cross + lateral * until_rear
        return (max(np.linalg.norm(velocity), .45) * until_rear <= exit_point @ self.axis
                and np.sign(offset) * (offset - final_cross) > margin)

    @classmethod
    def for_approach(cls, robot, path, state, axis, track, closing, lateral, stamp, points, coverage):
        """Enter the only measured side lane before an approaching object occupies the aisle."""
        pos = np.array([robot.x, robot.y])
        normal = np.array([-axis[1], axis[0]])
        center = np.array([track.x, track.y])
        along = (center - pos) @ axis
        cross = (center - state.projection) @ normal
        if (abs(lateral) > .18 * closing or abs(cross) > .85
                or not 3.2 < along <= 7.8 or math.dist(pos, state.projection) > 1.):
            return None
        aisle = cls.from_route(path, state, axis, 1., stamp)
        if aisle is None:
            return None
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        body = np.array([[c, s], [-s, c]])
        encounter = along / (closing + .45)
        observed = []
        for side in (-1., 1.):
            offset = float(np.clip(cross + side * .90, -.95, .95))
            if not aisle.observes_entry(pos, body, normal, offset, points, coverage):
                continue
            observed.append((offset, side * (offset - cross - lateral * encounter)))
        if len(observed) != 1 or observed[0][1] < .49 + track.radius:
            return None
        aisle.offset = observed[0][0]
        aisle.intervened = aisle.measured_entry = True
        return aisle

    def target(self, stamp, robot, path, state, points, coverage, heading, along, revision=None):
        normal = np.array([-self.axis[1], self.axis[0]])
        position = np.array([robot.x, robot.y])
        local = position - self.origin
        alignment = self.axis @ np.array([math.cos(heading), math.sin(heading)])
        if abs((state.projection - self.origin) @ normal) > .25 or alignment < .85:
            self.intervened = True
        if along < -.65 and self.cleared is None:
            self.cleared = stamp
        # The global planner may briefly point forward and then turn back while
        # the moving return is still at our flank. A clear handoff puts one
        # entire observed 1.38 m leg behind the 0.65 m rear clearance point.
        handoff = along < -.65 - 1.38 and alignment > .85
        if (stamp - self.acquired > 12. or self.cleared is not None
                and (not self.intervened or stamp - self.cleared > 3.2)):
            return "RELEASE", None
        if self.handoff_revision is not None:
            if revision is None or revision < self.handoff_revision:
                return "RELEASE", None
            if revision == self.handoff_revision:
                return "WATCH", None
            # Only a newly published, backward-pointing plan can reopen the
            # measured passage. Normal tracking owns the initial forward plan.
            if alignment >= 0. or along >= -.65:
                return "RELEASE", None
        elif handoff:
            if revision is None:
                return "RELEASE", None
            self.handoff_revision = revision
            return "WATCH", None
        if not self.intervened:
            return None, None

        # A new map-frame goal resets guidance in the caller. Also reject a
        # materially diverging destination across localization updates in odom.
        distance_to_goal = np.linalg.norm(np.asarray(path[-1]) - position)
        if np.linalg.norm(np.asarray(path[-1]) - self.goal) > .4 + .07 * distance_to_goal:
            return "RELEASE_STOP", None
        along_route, cross = local @ self.axis, local @ normal
        if (along_route < (-.02 if self.measured_entry else 0.) or along_route >= 6.
                or abs(cross) > 1. or math.dist(position, state.projection) > 1.):
            return "YIELD", None
        # The revised A* may initially backtrack around the moving return.
        # The old A* supplies only this finite local reference. Each command
        # requires fresh, unobstructed raw beams through its complete footprint.
        lane = normal * (self.offset - cross)
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        base = np.array([[c, s], [-s, c]])
        aim = lane + (1.20 if self.measured_entry and abs(self.offset - cross) > .24 else .70) * self.axis
        # With the approaching object alongside, a near-stationary pivot sweeps
        # a different footprint. Wait for the track to clear before realigning.
        forward_aim = base @ aim
        if forward_aim[0] < abs(forward_aim[1]):
            return "YIELD", None
        if (along_route + 1.38 <= 6.
                and observed_passage(points, coverage, forward_aim, base @ (lane + 1.38 * self.axis))):
            return "PASS", position + aim
        # Alongside the object its flank can occlude the far corners. Only an
        # already aligned vehicle can follow the separately observed short leg.
        short = lane + self.axis
        if (self.handoff_revision is None and along_route + 1. <= 6. and abs(self.offset - cross) < .24
                and observed_passage(points, coverage, base @ short)):
            return "PASS", position + short
        return "YIELD", None


def lateral_steps(centers, normal, lateral):
    thirds = [np.median(group) for group in np.array_split(centers @ normal, 3)]
    return np.sign(lateral) * np.diff(thirds)


def crossing_at_track(path, state, center, axis, centers, lateral, radius):
    """Check lateral displacement on the actual forward A* section nearest the moving face."""
    route = np.asarray([state.projection, *path[state.segment_index + 1:]])
    if len(route) < 2:
        return None
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
    index, x, y, _ = nearest_segment(route, *center)
    end = np.array([x, y])
    station = arc[index] + np.linalg.norm(end - route[index])
    approach = np.vstack((route[:index + 1], end))
    if (not 2.1 <= station <= 8. or np.linalg.norm(center - end) > 1.8
            or np.any(np.diff(approach @ axis) < -.01)):
        return None
    start = np.array([np.interp(station - 2.1, arc, dim) for dim in route.T])
    direction = end - start
    length = np.linalg.norm(direction)
    if length < 2.1 - .12 or direction @ axis < .85 * length:
        return None
    direction /= length
    normal = np.array([-direction[1], direction[0]])
    vertices = route[(arc > station - 2.1) & (arc < station)]
    if np.max(np.abs((vertices - start) @ normal), initial=0.) > .12:
        return None
    steps = lateral_steps(centers, normal, lateral)
    return bool(np.min(steps) > 0. and np.sum(steps) > .5 * radius)


class OncomingPass:
    """Preserve an observed axial passing lane or choose the departing side of an oblique track."""

    def __init__(self):
        self.tracker = ScanObstacleTracker()
        self.band = OncomingBand()
        self.stamp = -math.inf
        self.history = {}
        self.track_id = None
        self.watch_id = None
        self.path_revision = None
        self.origin = self.axis = None
        self.aisle = None
        self.offset = 0.

    def observe(self, stamp, robot, points):
        # Acquisition stamps share a nanosecond clock. Two conversions of the
        # same stamp must not erase the track while a side passage is active.
        if abs(stamp - self.stamp) < 1.e-9:
            return
        if stamp < self.stamp or stamp - self.stamp > .5:
            self.tracker.reset()
            self.history.clear()
            self.track_id = self.watch_id = None
        self.stamp = stamp
        tracks = self.tracker.update(points, (robot.x, robot.y, robot.theta), stamp)
        history = {}
        for track in tracks:
            samples = [(t, p) for t, p in self.history.get(track.track_id, ()) if stamp - t <= 1.6]
            if track.last_seen == stamp:
                samples.append((stamp, (track.x, track.y)))
            history[track.track_id] = samples
        self.history = history

    def acquire(self, robot, path, state, heading, destination, incumbent, points=None, coverage=None,
                *, measured_track=None):
        axis = np.array([math.cos(heading), math.sin(heading)])
        normal = np.array([-axis[1], axis[0]])
        position = np.array([robot.x, robot.y])
        for track in self.tracker.tracks:
            if measured_track is not None and track.track_id != measured_track:
                continue
            samples = self.history[track.track_id]
            if (track.last_seen != self.stamp or not .12 <= track.radius <= .55 or len(samples) < 6
                    or self.stamp - samples[0][0] < .9):
                continue
            center = np.array([track.x, track.y])
            along = (center - position) @ axis
            cross = (center - state.projection) @ normal
            if not 3.2 < along <= min(7.8, destination - .35) or abs(cross) > 1.8:
                continue
            # Independent acquisitions span a substantial part of the approach.
            # A single change in the face seen by the scanner is a noisy lateral velocity.
            times = np.array([t for t, _ in samples])
            times -= times.mean()
            centers = np.asarray([p for _, p in samples])
            velocity = times @ centers / (times @ times)
            closing = -velocity @ axis
            lateral = velocity @ normal
            if not .25 < closing <= 1.65:
                continue
            if points is not None and coverage is not None:
                aisle = PassingAisle.for_approach(robot, path, state, axis, track, closing, lateral,
                                                 self.stamp, points, coverage)
                if aisle is not None and (measured_track is not None or incumbent * aisle.offset <= 0.):
                    self.aisle = aisle
                    self.origin, self.axis, self.offset = aisle.origin, aisle.axis, aisle.offset
                    self.track_id = track.track_id
                    return
            if measured_track is not None:
                continue
            if abs(lateral) < .065 and abs(cross) < .35 and incumbent:
                aisle = PassingAisle.from_route(path, state, axis, incumbent, self.stamp)
                if aisle is not None:
                    self.aisle = aisle
                    self.origin, self.axis, self.offset = aisle.origin, aisle.axis, aisle.offset
                    self.track_id = track.track_id
                    return
            if not .065 <= abs(lateral) <= .50 * closing:
                continue
            if abs(lateral) * min(8., along / (closing + .45)) < .32:
                continue
            encounter = along / (closing + max(.15, robot.v * math.cos(robot.theta - heading)))
            predicted = cross + lateral * encounter
            if encounter > 8. or abs(predicted) > 1.:
                continue
            # At a centre-line crossing, stay on the side the object is leaving.
            if abs(lateral) > .07 and abs(predicted) < .40:
                sign = -math.copysign(1., lateral)
            elif abs(predicted) > .20:
                sign = -math.copysign(1., predicted)
            else:
                sign = 1. if (position - state.projection) @ normal > .10 else -1.
            if incumbent * sign < 0. and points is not None and coverage is not None:
                aisle = PassingAisle.from_route(path, state, axis, incumbent, self.stamp)
                origin = np.asarray(state.projection)
                lead = max(.65, min(1.05, .23 * along))
                c, s = math.cos(robot.theta), math.sin(robot.theta)
                body = np.array([[c, s], [-s, c]])
                if aisle is None:
                    # A curved global path cannot certify a straight six-metre
                    # lane. Its actual downstream leg can support a short sweep.
                    prior_visible = visible_passing_aim(origin, axis, incumbent, lead, robot,
                                                        path, state, points, coverage) is not None
                else:
                    prior_visible = aisle.observes_entry(position, body, normal, incumbent, points, coverage)
                steps = lateral_steps(centers, normal, lateral)
                # A changing view of a compact face can shift its centroid.
                # Two consecutive displacements past its surface uncertainty
                # support an actual crossing of the established lane.
                sustained = np.min(steps) > 0. and np.sum(steps) > .5 * track.radius
                # A projected centre within the chassis sweep threatens
                # the incumbent even with a full track radius of uncertainty.
                threatens = np.min(steps) > 0. and abs(predicted - incumbent) < .49
                if (sign * (.92 * sign - predicted) < .49 + track.radius
                        or prior_visible and not (sustained or threatens)):
                    continue
                if (aisle is not None and prior_visible and aisle.clears_incumbent(
                        position, normal, incumbent, robot.v * body[0], along, cross, closing, lateral, track.radius)):
                    # Sustained lateral motion alone does not threaten the measured straight lane.
                    continue
                if (aisle is None and prior_visible and abs(cross - incumbent) > .49 + track.radius
                        and crossing_at_track(path, state, center, axis, centers, lateral, track.radius) is False):
                    # A bend can make an object following the downstream aisle
                    # appear to cross the short tangent at the robot. Require the
                    # same motion at the object before abandoning a measured exit.
                    continue
                if aisle is None or not aisle.observes_entry(position, body, normal, .92 * sign, points, coverage):
                    # Oblique traffic can require a larger heading change. The
                    # alternate chord and its 2.1 m exit must both be visible.
                    if not sustained or visible_passing_aim(
                            origin, axis, .92 * sign, lead, robot, path, state, points, coverage) is None:
                        continue
            self.origin, self.axis = np.asarray(state.projection), axis
            self.aisle = None
            self.offset = .92 * sign
            self.track_id = track.track_id
            return

    def target(self, now, stamp, robot, path, state, points, coverage, heading, destination, incumbent):
        if stamp is None or coverage is None or len(coverage) != 4 or not -1.e-9 <= now - stamp <= .5:
            return ("YIELD", None) if self.track_id is not None else (None, None)
        self.observe(stamp, robot, points)
        if self.track_id is None:
            self.acquire(robot, path, state, heading, destination, incumbent, points, coverage)
            if self.track_id is not None:
                self.watch_id = None
        retained_id = self.track_id if self.track_id is not None else self.watch_id
        if retained_id is None:
            return None, None
        track = next((t for t in self.tracker.tracks if t.track_id == retained_id), None)
        if track is None or now - track.last_seen > .45:
            mode = "YIELD" if self.track_id is not None else None
            self.track_id = self.watch_id = None
            return mode, None
        along = np.array([track.x - robot.x, track.y - robot.y]) @ self.axis
        if self.aisle is not None:
            mode, aim = self.aisle.target(stamp, robot, path, state, points, coverage, heading, along,
                                          self.path_revision)
            if mode in ("RELEASE", "RELEASE_STOP"):
                self.track_id = self.watch_id = None
                return ("YIELD", None) if mode == "RELEASE_STOP" else (None, None)
            if mode == "WATCH":
                # Keep observing this identity while other obstacle handlers
                # and the current A* continue to produce the normal commands.
                self.track_id, self.watch_id = None, retained_id
                return None, None
            self.track_id, self.watch_id = retained_id, None
            if self.aisle.measured_entry and mode == "PASS" and along < 3.2:
                samples = self.history.get(track.track_id, ())
                if abs(track.last_seen - stamp) >= 1.e-9 or len(samples) < 6 or stamp - samples[0][0] < .5:
                    if self.band.holding and self.band.key == (self.aisle.acquired, track.track_id):
                        return "YIELD", None
                else:
                    times = np.array([t for t, _ in samples])
                    times -= times.mean()
                    velocity = times @ np.asarray([p for _, p in samples]) / (times @ times)
                    if self.band.hold(self.aisle, robot, track, stamp, points, coverage, velocity):
                        return "YIELD", None
            return mode, aim
        if along < -.70:
            self.track_id = None
            return None, None
        lead = max(.65, min(1.05, .23 * along))
        aim = visible_passing_aim(self.origin, self.axis, self.offset, lead, robot, path, state, points, coverage)
        if aim is None and along > 3.2:
            # A marginal lateral estimate can select a side whose sweep is
            # obstructed. While the object is still distant, allow a later
            # acquisition of this same track to verify the available lane.
            self.acquire(robot, path, state, heading, destination, incumbent, points, coverage,
                         measured_track=self.track_id)
            if self.aisle is not None:
                return self.aisle.target(stamp, robot, path, state, points, coverage, heading, along,
                                         self.path_revision)
        return ("PASS", aim) if aim is not None else ("YIELD", None)


@dataclass(frozen=True)
class SteeringPlan:
    """Geometry for the current tick, before the learned actor proposes a velocity."""
    now: float
    error: float
    destination: float
    points: np.ndarray
    along: np.ndarray
    cross: np.ndarray
    offset: float
    passing: bool
    wide: bool
    motion: str | None
    policy_path: list | None


class RouteGuidance:
    """Route-relative passing with hysteresis; consumes only estimated pose, A* path and LiDAR."""

    scan_range = 8.0

    def __init__(self):
        self.reset()

    def reset(self):
        self.detour = ScanDetour()
        self.offset = 0.0
        self.moving_pass = None
        self.oncoming = OncomingPass()
        self.passed_aisle = PassedAisle()
        self.crossing = None
        self.crossing_corridor = None
        self.rejoin = None
        self.last_obstacle = -math.inf
        self.sparse_surface = None
        self.turn_sign = 0
        self.wait_until = -math.inf
        self.retained = False
        self.detour_started = None
        self.spanning_seen = -math.inf
        self.spanning_distance = None
        self.mode = "TRACK"
        self.turn_error = None

    @staticmethod
    def straight_corridor(path, goal):
        """Only remember a surveyed A* route whose complete polyline is nearly straight."""
        if len(path) < 2 or math.dist(path[-1], goal) > .12:
            return False
        route = np.asarray(path)
        delta = route[-1] - route[0]
        length = float(np.hypot(*delta))
        if length < 4.0:
            return False
        offset = route - route[0]
        across = (delta[0] * offset[:, 1] - delta[1] * offset[:, 0]) / length
        projected = (offset[:, 0] * delta[0] + offset[:, 1] * delta[1]) / length
        return bool(np.max(np.abs(across)) <= .12 and np.min(np.diff(projected)) >= -.01)

    def select_corridor(self, now, robot, current, previous, points, coverage, *, scan_stamp=None, path_revision=None,
                        swept_coverage=None, goal_key=None):
        """Wait out a sensed blockage on an earlier A* corridor when a replan backtracks.

        Both routes match the active goal. The current path still supplies the
        arbiter's replan acknowledgment. Only the local reference is retained.
        """
        # The node transforms the original same-goal route into the current
        # odometry frame on every scan. Never reuse last tick's transform.
        self.crossing_corridor = (scan_stamp, previous) if previous and scan_stamp is not None else None
        # Keep sensing the already identified approach across a command hold.
        # The finite A* corridor and normal command checks still run independently.
        self.oncoming.path_revision = path_revision
        following_oncoming = self.oncoming.aisle is not None and (
            self.oncoming.track_id is not None or self.oncoming.watch_id is not None)
        following_passage = following_oncoming or self.passed_aisle.track_id is not None
        if (self.crossing is not None or following_passage) and scan_stamp is not None and -1.e-9 <= now - scan_stamp <= .5:
            self.oncoming.observe(scan_stamp, robot, points)
        self.retained = False
        self.spanning_distance = None
        if following_passage and self.crossing is None and self.detour.origin is None:
            surveyed = previous if previous and current and self.straight_corridor(previous, current[-1]) else None
            route = self.passed_aisle.select(now, scan_stamp, path_revision, robot, current, surveyed, points,
                                            swept_coverage, self.oncoming, goal_key)
            if route is not None:
                self.retained = True
                return route
            if self.passed_aisle.blocked:
                return current
        if not previous:
            return current
        x0, y0 = previous[0]
        dx, dy = previous[-1][0] - x0, previous[-1][1] - y0
        length = math.hypot(dx, dy)
        c, s = dx / length, dy / length
        progress = c * (robot.x - x0) + s * (robot.y - y0)
        left = -s * (robot.x - x0) + c * (robot.y - y0)
        if not -.3 <= progress <= length or abs(left) > .65:
            return current
        relative = math.atan2(s, c) - robot.theta
        a, b = math.cos(relative), math.sin(relative)
        forward = a * points[:, 0] + b * points[:, 1]
        across = left - b * points[:, 0] + a * points[:, 1]
        # Identify a flat surface spanning both sides of the old route. This
        # requires multiple raw returns on each side at similar depth.
        centre = (forward > .35) & (forward < min(7.6, length - progress)) & (np.abs(across) < .22)
        for front in np.unique(np.floor(forward[centre] * 2.) / 2.):
            band = (forward >= front - .20) & (forward <= front + .55)
            if np.count_nonzero(band & (across < -.38) & (across > -.90)) >= 3 and (
                    np.count_nonzero(band & (across > .38) & (across < .90)) >= 3):
                self.spanning_distance = float(np.min(forward[centre & band]))
                self.spanning_seen = now
                break

        state = path_state(current, robot, 1.4)
        remaining = remaining_path_distance(current, state)
        detour = remaining > 1.45 * (length - progress) and remaining > length - progress + 3.0
        backs_up = c * (state.local_goal[0] - robot.x) + s * (state.local_goal[1] - robot.y) < .15
        if not detour:
            self.detour_started = None
            return current
        if self.detour_started is None and backs_up and now - self.spanning_seen <= .8:
            self.detour_started = now
        # The upstream dynamic occupancy memory is 35 s. A permanent change
        # needs a new global route; the local preference cannot outlive it.
        if self.detour_started is None or now - self.detour_started > 35.0:
            return current
        angles, valid = coverage
        visible = np.cos(angles - relative) >= math.cos(.38)
        if np.count_nonzero(visible) < 12 or np.mean(valid[visible]) < .90:
            return current
        self.retained = True
        return previous

    def sparse_surface_on_route(self, now, robot, path, state, points, front, cloud=None):
        """Check a poorly resolved distant surface against the actual remaining A* legs."""
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        to_world = np.array([[c, s], [-s, c]])
        position = np.array([robot.x, robot.y])
        world = points @ to_world + position
        center = world.mean(axis=0)
        previous = self.sparse_surface
        if previous is None or now - previous[1] > .5 or np.linalg.norm(center - previous[2]) > .5:
            first, initial = now, center
        else:
            first, _, _, initial = previous
        self.sparse_surface = first, now, center, initial
        vertices = np.asarray([state.projection, *path[state.segment_index + 1:]])
        # A sparse sample can slide along a long oblique shelf as the scanner
        # moves. Keep the moving-object response unless the live scan places
        # this entire extended face outside the current A* footprint.
        gap = route_gap(world, vertices)
        if np.linalg.norm(center - initial) > .24:
            return (front <= 3.4 or gap <= .52 or cloud is None or not resampled_side_face(
                world, cloud @ to_world + position, initial, vertices))
        if gap > .52:
            self.sparse_surface = now, now, center, initial
            return False
        # At the operational cap this observation window covers at most
        # 0.56 m. A nearer obstruction on the actual route gets an immediate
        # response, and all original raw returns still reach the safety shield.
        return front <= 3.4 or now - first >= 1.25

    def cancel_pass(self, now):
        self.offset = 0.
        self.moving_pass = None
        self.last_obstacle = -math.inf
        self.wait_until = now + .5

    def register_passing_side(self, now, choice, robot, state, surface, heading, coverage):
        tracked = self.moving_pass
        if tracked is None and (coverage is None or len(coverage) != 4):
            return choice
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        center = np.asarray([robot.x, robot.y]) + surface.mean(axis=0) @ np.array([[c, s], [-s, c]])
        matched = (tracked is not None and 0. <= now - tracked.stamp <= .5
                   and np.linalg.norm(center - tracked.center) < .30 + 1.5 * (now - tracked.stamp))
        if tracked is not None and not matched:
            approaching = (tracked.center - tracked.first) @ tracked.axis < -.30
            if tracked.active or (approaching and now - tracked.stamp <= .5 and choice * tracked.offset < 0):
                self.cancel_pass(now)
                return 0.
        if matched:
            displacement = center - tracked.first
            normal = np.array([-tracked.axis[1], tracked.axis[0]])
            closing = displacement @ tracked.axis < -.30 and abs(displacement @ normal) < .52
            if choice * tracked.offset < 0 and closing:
                # The new path tangent can rotate through the same approaching
                # object while its physical passing side is still clear.
                tracked.active = True
            tracked.center, tracked.stamp = center, now
        if not matched or (not tracked.active and choice * tracked.offset < 0):
            axis = np.array([math.cos(heading), math.sin(heading)])
            self.moving_pass = MovingPass(np.asarray(state.projection), axis, choice, center, center, now)
        return self.moving_pass.offset if self.moving_pass.active else choice

    def passing_offset(self, now, along, cross, distance, robot, path, state, points, heading, coverage):
        # A retained lane is invalid as soon as new returns occupy it. Late
        # reversals across the original obstacle are unsafe. Brake first, then
        # let a later scan establish a new feasible side.
        if self.offset:
            occupied = (along > -.1) & (along < 2.0) & (np.abs(cross - self.offset) < .42)
            if np.any(occupied):
                self.cancel_pass(now)
        if now < self.wait_until:
            return 0.0

        # Hits retain angular order around the scanner. Split surfaces at depth
        # discontinuities before checking their width in route coordinates.
        gaps = np.flatnonzero(np.hypot(np.diff(along), np.diff(cross)) > .28) + 1
        nearest = None
        sparse = None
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
            if len(group) <= 5 and high - low <= .18 and front > 2.5:
                if sparse is None or front < sparse[0]:
                    sparse = front, low, high, group
            elif nearest is None or front < nearest[0]:
                nearest = front, low, high, group

        if sparse is not None and (nearest is None or sparse[0] < nearest[0]):
            front, low, high, group = sparse
            if self.sparse_surface_on_route(now, robot, path, state, points[group], front, points):
                nearest = front, low, high, group

        if nearest is not None:
            front, low, high, group = nearest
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
                self.offset = self.register_passing_side(now, max(candidates)[-1], robot, state,
                                                         points[group], heading, coverage)
                self.last_obstacle = now
        if now - self.last_obstacle > 1.2:
            self.offset = 0.0
            self.moving_pass = None
        return self.offset

    @staticmethod
    def center_in_lane(along, cross):
        """Increase lateral clearance from a shelf lip without bypassing a barrier."""
        window = (along >= -.15) & (along <= 1.85)
        edges = cross[window]
        if len(edges) < 3 or np.any(np.abs(edges) < .28):
            return 0.0
        widths = []
        for side in (-1, 1):
            hits = side * edges[side * edges > 0]
            # A surface needs at least three returns to initiate steering.
            # Individual near hits are still checked by the command guard.
            widths.append(min(1.20, float(np.partition(hits, 2)[2])) if len(hits) >= 3 else 1.20)
        right, left = widths
        if min(widths) >= .56 or left + right < .72:
            return 0.0
        return max(-.26, min(.26, (left - right) * .5))

    def target(self, now, robot, path, state, goal, points, proposal, *, coverage=None, scan_stamp=None):
        plan = self.prepare(now, robot, path, state, goal, points, coverage=coverage, scan_stamp=scan_stamp)
        return self.command(plan, proposal)

    def prepare(self, now, robot, path, state, goal, points, *, coverage=None, scan_stamp=None):
        self.turn_error = None
        destination = math.dist((robot.x, robot.y), goal)
        if self.passed_aisle.chosen_at == now:
            if self.passed_aisle.blocked:
                self.mode = "YIELD"
                return 0., 0.
            dx, dy = self.passed_aisle.aim - [robot.x, robot.y]
            heading = math.atan2(dy, dx)
            error = math.atan2(math.sin(heading - robot.theta), math.cos(heading - robot.theta))
            along, cross = relative_geometry(robot, points, (robot.x, robot.y), heading)
            self.mode = "REJOIN"
            return SteeringPlan(now, error, destination, points, along, cross, 0., False, False, "REJOIN", path)
        lead = sample_ahead(path, state.segment_index, state.projection, 1.35)
        dx, dy = lead[0] - state.projection[0], lead[1] - state.projection[1]
        heading = math.atan2(dy, dx) if math.hypot(dx, dy) > .02 else robot.theta + state.heading_error
        wide = self.detour.origin is not None
        if wide:
            self.rejoin = VisibleRejoin(self.detour.origin + self.detour.axis * self.detour.front,
                                        self.detour.axis, now)
            if self.detour.face_span is not None:
                edge = self.detour.face_span[0 if self.detour.offset < 0. else 1]
                if edge * self.detour.offset > 0.:
                    self.rejoin.flank_edge = edge
        if wide and self.moving_pass is not None:
            self.moving_pass = None
            self.offset = 0.
        tracked = self.moving_pass
        was_active = tracked is not None and tracked.active
        if was_active and (coverage is None or len(coverage) != 4):
            self.cancel_pass(now)
            self.mode = "YIELD"
            return 0., 0.
        if was_active:
            heading = math.atan2(tracked.axis[1], tracked.axis[0])
            along, cross = relative_geometry(robot, points, tracked.origin, heading)
        else:
            along, cross = relative_geometry(robot, points, state.projection, heading)
        if wide and self.detour.blocked:
            self.mode = "DETOUR_BLOCKED"
            return 0.0, 0.0
        motion, aim = (None, None) if wide else self.oncoming.target(
            now, scan_stamp, robot, path, state, points, coverage, heading, destination, self.offset)
        if wide or self.oncoming.track_id is not None:
            self.crossing = None
        elif (self.crossing is None and scan_stamp is not None and self.oncoming.stamp == scan_stamp
              and 0. <= now - scan_stamp <= .50 and coverage is not None and len(coverage) == 4):
            self.crossing = CrossingPass.acquire(self.oncoming, scan_stamp, robot, path, state, heading, points, coverage)
        if self.crossing is not None:
            motion, aim = self.crossing.target(self.oncoming, now, scan_stamp, robot, path, state, points, coverage)
            if motion in ("RELEASE", "LOST"):
                self.crossing = None
                motion = "YIELD" if motion == "LOST" else None
        check_original = False
        if motion == "REPLAN":
            # Only an actually observed A* chord passing behind this same
            # crossing object can transfer command away from its holding state.
            if self.rejoin is None:
                self.rejoin = VisibleRejoin(self.crossing.origin, self.crossing.axis, self.crossing.started,
                                            minimum_progress=-.25)
            motion, aim = self.rejoin.target(now, scan_stamp, robot, path, state, points, coverage,
                                             self.oncoming.tracker.tracks, self.crossing)
            if motion != "REJOIN":
                earlier = None
                if self.crossing_corridor is not None and self.crossing_corridor[0] == scan_stamp:
                    original = self.crossing_corridor[1]
                    if self.straight_corridor(original, goal):
                        earlier = original
                link = crossing_link(self.crossing, now, scan_stamp, robot, path, state, points, coverage,
                                     self.oncoming.tracker.tracks, earlier=earlier)
                if link:
                    self.rejoin.active, self.rejoin.policy_path = True, link
                    motion, aim = "REJOIN", link[1]
                else:
                    motion = "WAIT"
        elif (self.rejoin is not None and not wide and not was_active and not self.retained
              and motion is None and self.oncoming.track_id is None and now >= self.wait_until):
            motion, aim = self.rejoin.target(now, scan_stamp, robot, path, state, points, coverage,
                                             self.oncoming.tracker.tracks)
            check_original = (motion is None and self.rejoin.flank_edge is not None and self.crossing_corridor is not None
                              and self.crossing_corridor[0] == scan_stamp)
        elif self.rejoin is not None:
            self.rejoin.active = False
        if motion == "TURN":
            self.mode = "ALIGN"
            angle = math.atan2(aim[1] - robot.y, aim[0] - robot.x)
            error = math.remainder(angle - robot.theta, math.tau)
            self.turn_error = abs(error)
            return 0., math.copysign(.6, error)
        if motion in ("YIELD", "WAIT"):
            self.mode = "YIELD"
            return 0., 0.
        policy_path = None
        if motion == "REJOIN":
            policy_path = self.rejoin.policy_path
            self.moving_pass = None
            self.offset = 0.
            offset = 0.
            heading = math.atan2(aim[1] - robot.y, aim[0] - robot.x)
            along, cross = relative_geometry(robot, points, (robot.x, robot.y), heading)
        elif motion == "CROSS":
            # This is a finite measured exit from the crossing. The next scan
            # must certify a new leg before the actor can continue past it.
            pos = np.array([robot.x, robot.y])
            delta = aim - pos
            length = np.linalg.norm(delta)
            c, s = math.cos(robot.theta), math.sin(robot.theta)
            local = np.array([[c, s], [-s, c]]) @ delta
            if length < .65 or not observed_approach(points, coverage, local, self.oncoming.tracker.tracks,
                                                     scan_stamp, pos, delta / length, length):
                self.mode = "YIELD"
                return 0., 0.
            policy_path = [tuple(pos), tuple(aim)]
            self.moving_pass = None
            self.offset = 0.
            offset = self.crossing.side
            heading = math.atan2(self.crossing.axis[1], self.crossing.axis[0])
            along, cross = relative_geometry(robot, points, self.crossing.origin, heading)
        elif motion == "PASS":
            self.moving_pass = None
            self.offset = 0.
            heading = math.atan2(self.oncoming.axis[1], self.oncoming.axis[0])
            along, cross = relative_geometry(robot, points, self.oncoming.origin, heading)
            offset = self.oncoming.offset
        else:
            offset = 0.0 if wide else self.passing_offset(
                now, along, cross, destination, robot, path, state, points, heading, coverage)
        if tracked is not None and self.moving_pass is None and now < self.wait_until:
            self.mode = "YIELD"
            return 0., 0.
        passing = bool(offset)
        if not wide and not passing and motion != "REJOIN" and now >= self.wait_until and self.spanning_distance is None:
            offset = self.center_in_lane(along, cross)
        tracked = self.moving_pass
        locked = passing and tracked is not None and tracked.active
        if locked:
            heading = math.atan2(tracked.axis[1], tracked.axis[0])
            along, cross = relative_geometry(robot, points, tracked.origin, heading)
            aim = tracked.visible_aim(robot, path, state, points, coverage)
            if aim is None:
                self.cancel_pass(now)
                self.mode = "YIELD"
                return 0., 0.
        if destination <= 1.0:
            aim = goal
            self.mode = "DOCK"
        elif motion in ("CROSS", "REJOIN"):
            self.mode = motion
        elif locked or motion == "PASS":
            self.mode = "PASS"
        elif offset:
            # Look ahead on the shifted route. During lane entry a nearer point
            # gains lateral clearance before a closing pedestrian reaches us.
            lead = sample_ahead(path, state.segment_index, state.projection, .65 if passing else .95)
            aim = lead[0] - math.sin(heading) * offset, lead[1] + math.cos(heading) * offset
            self.mode = "PASS" if passing else "CENTER"
        else:
            aim = lead
            self.mode = ("DETOUR_APPROACH" if self.detour.partial else "DETOUR") if wide else "TRACK"

        if check_original and self.mode == "TRACK" and self.spanning_distance is None:
            original = self.crossing_corridor[1]
            if self.straight_corridor(original, goal):
                link = static_aisle_return(self.rejoin, original, now, scan_stamp, robot, path, state,
                                           points, coverage, self.oncoming.tracker.tracks)
                if link:
                    self.rejoin.active, self.rejoin.policy_path = True, link
                    self.mode, aim, policy_path = "REJOIN", link[1], link
                    heading = math.atan2(aim[1] - robot.y, aim[0] - robot.x)
                    along, cross = relative_geometry(robot, points, (robot.x, robot.y), heading)

        error = math.remainder(math.atan2(aim[1] - robot.y, aim[0] - robot.x) - robot.theta, math.tau)
        if abs(error) > 2.6:
            if not self.turn_sign:
                self.turn_sign = 1 if error >= 0 else -1
            error = self.turn_sign * abs(error)
        else:
            self.turn_sign = 0
        # Complete a large route reversal as a deliberate stationary pivot.
        # The final shield still checks the turn against current scan geometry.
        if (self.mode == "TRACK" and abs(error) > 1.35 and not self.retained
                and self.spanning_distance is None and now >= self.wait_until):
            self.mode = "ALIGN"
            self.turn_error = abs(error)
            return 0.0, math.copysign(.6, error)
        return SteeringPlan(now, error, destination, points, along, cross, offset, passing, wide, motion, policy_path)

    def command(self, plan, proposal):
        # A protective stop or a bounded alignment already has a fixed command.
        if not isinstance(plan, SteeringPlan):
            return plan
        error, destination, points = plan.error, plan.destination, plan.points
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
        # At low yaw, use the projected rectangular base including the wheels
        # (0.30 m half-length, 0.24 m half-width) plus 7.5 cm clearance. Use
        # the wider turning envelope as the robot turns into a new direction.
        turn = abs(error) + .50 * abs(w)
        envelope = .43 if turn > .35 else .24 * math.cos(turn) + .30 * math.sin(turn) + .075
        if not plan.passing and abs(error) < .7:
            corridor = (plan.along > 0) & (np.abs(plan.cross - plan.offset) < envelope)
            if np.count_nonzero(corridor) >= 3:
                gap = float(plan.along[corridor].min())
                if gap < min(destination - .15, 1.5):
                    max_speed = min(max_speed, math.sqrt(1.2 * max(0, gap - .70)))
                    self.mode = "YIELD"
        # Outside a measured side passage the learned actor can always slow
        # down or stop. The wider model envelope is needed only to exit an
        # oncoming obstacle's lane with a positively cleared escape path.
        v = min(max_speed, max(0.0, proposal[0]))
        if plan.passing and plan.motion != "CROSS":
            v = min(max_speed, max(v, .435))
        if plan.wide and self.detour.partial:
            # The far exit is still occluded. Only use the learned proposal
            # on this short leg and keep the robot below its approach cap.
            v = min(v, .30)
        elif plan.wide:
            # The immediate swept segment was verified in select(). A slow
            # positive command is sufficient for an actor facing the old wall.
            v = min(max_speed, max(v, .20))
        if self.retained and self.spanning_distance is not None and abs(error) < .4:
            if self.spanning_distance <= .80:
                self.mode = "WAIT_CLEARANCE"
                return 0.0, 0.0
            # A broad measured surface beyond the braking corridor can make the
            # actor stop several metres early. Approach slowly while monitoring
            # both the measured gap and the original forward sector.
            v = min(max_speed, max(v, min(.20, .45 * (self.spanning_distance - .80))))
        if plan.now < self.wait_until:
            self.mode = "YIELD"
            v = 0.0
        # Watch the immediate drive direction as well as the route centre.
        # This includes unclassified surfaces encountered during a lane change.
        if len(points):
            bearing = max(-.7, min(.7, error))
            a, b = math.cos(bearing), math.sin(bearing)
            forward = a * points[:, 0] + b * points[:, 1]
            lateral = -b * points[:, 0] + a * points[:, 1]
            near = (forward > 0) & (np.abs(lateral) < min(.40, envelope))
            gap = float(np.min(forward[near], initial=math.inf))
            if gap < min(1.15, destination + .15):
                v = min(v, math.sqrt(1.2 * max(0.0, gap - .62)))
                self.mode = "YIELD"
        return v, w
