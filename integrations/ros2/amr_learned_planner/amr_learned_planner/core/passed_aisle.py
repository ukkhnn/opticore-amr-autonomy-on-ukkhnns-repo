"""Reobserve a previously surveyed straight aisle after an identified oncoming track passes."""
import math

import numpy as np

from amr_learned_planner.core.crossing_link import moving_clearance
from amr_learned_planner.core.scan_detour import observed_passage
from amr_learned_planner.core.visible_rejoin import observed_approach
from amr_lite.planning.path_utils import path_state, remaining_path_distance, sample_ahead


class PassedAisle:
    def __init__(self):
        self.reset()

    def reset(self, goal_key=None):
        self.goal_key = goal_key
        self.track_id = None
        self.front_seen = None
        self.rear_seen = None
        self.passed = None
        self.last_seen = None
        self.revision = None
        self.stamp = None
        self.chosen_at = None
        self.blocked = False
        self.aim = None

    def observe(self, oncoming, robot, axis, stamp):
        position = np.array([robot.x, robot.y])
        active = oncoming.track_id if oncoming.track_id is not None else oncoming.watch_id
        identity = self.track_id if self.track_id is not None else active
        track = next((t for t in oncoming.tracker.tracks
                      if t.track_id == identity and abs(t.last_seen - stamp) < 1.e-9), None)
        if track is None:
            if self.passed is None and self.last_seen is not None and stamp - self.last_seen > .50:
                self.reset(self.goal_key)
            return
        velocity = np.array([track.vx, track.vy])
        delta = np.array([track.x, track.y]) - position
        along = delta @ axis
        if self.track_id is None:
            # The ordinary upstream passing decision must already have identified
            # this same moving object on the surveyed axis.
            if (oncoming.aisle is None or oncoming.aisle.axis @ axis < math.cos(.35)
                    or along <= 1. or velocity @ axis >= -.25):
                return
            self.track_id, self.front_seen = track.track_id, stamp
        if self.last_seen is not None and stamp - self.last_seen > .50 and self.passed is None:
            self.reset(self.goal_key)
            return
        self.last_seen = stamp
        if self.passed is not None:
            # A renewed approach from the rear or a track back in front is a new encounter.
            if along >= -.65 or velocity @ axis > .25:
                self.reset(self.goal_key)
            return
        if stamp - self.front_seen > 12.:
            self.reset(self.goal_key)
            return
        if along >= -1. - track.radius or velocity @ axis > .15:
            self.rear_seen = None
            return
        if self.rear_seen is None:
            self.rear_seen = stamp
        # Require distinct rear observations before the object can disappear.
        if stamp - self.rear_seen >= .20:
            self.passed = stamp

    def select(self, now, stamp, revision, robot, current, earlier, points, coverage, oncoming, goal_key):
        if goal_key is None or self.goal_key != goal_key:
            self.reset(goal_key)
            if goal_key is None:
                return None
        active = self.aim is not None or self.blocked
        self.chosen_at, self.aim, self.blocked = None, None, False
        if (stamp is None or revision is None or not 0. <= now - stamp <= .50
                or self.stamp is not None and not 0. <= stamp - self.stamp <= .50
                or self.revision is not None and revision < self.revision
                or coverage is None or len(coverage) != 4):
            self.reset(self.goal_key)
            if active:
                self.blocked, self.chosen_at = True, now
            return None
        self.stamp, self.revision = stamp, revision
        if (earlier is None or len(earlier) < 2 or len(current) < 2
                or math.dist(earlier[-1], current[-1]) > .12):
            self.reset(self.goal_key)
            return None
        axis = np.subtract(earlier[-1], earlier[0], dtype=float)
        length = float(np.linalg.norm(axis))
        if length < 4.:
            return None
        axis /= length
        self.observe(oncoming, robot, axis, stamp)
        if self.passed is None:
            if active and self.track_id is None:
                self.blocked, self.chosen_at = True, now
            return None
        if now - self.passed > 35.:
            return None
        position = np.array([robot.x, robot.y])
        original = path_state(earlier, robot, 1.35)
        remaining = remaining_path_distance(earlier, original)
        live = path_state(current, robot, 1.35)
        live_remaining = remaining_path_distance(current, live)
        if (remaining < 4. or math.dist(position, original.projection) > 1.
                or live_remaining <= max(remaining + 3., 1.45 * remaining)):
            return None
        # A change of aisle or destination cannot inherit the passage. The caller
        # independently checks the complete straight source and resets on a new goal.
        heading = np.array([math.cos(robot.theta), math.sin(robot.theta)])
        if heading @ axis < math.cos(.75):
            if active:
                self.blocked, self.chosen_at = True, now
            return None
        body = np.array([heading, [-heading[1], heading[0]]])
        tracks = oncoming.tracker.tracks
        for distance in (2., 1.35):
            gate = np.asarray(sample_ahead(earlier, original.segment_index, original.projection, distance))
            end = np.asarray(sample_ahead(earlier, original.segment_index, original.projection, distance + 1.))
            chord = gate - position
            span = float(np.linalg.norm(chord))
            if span < .65 or (end - gate) @ axis < .95:
                continue
            local = body @ chord
            if abs(math.atan2(local[1], local[0])) > .75:
                continue
            # Include the .50 s scan lease, next control tick and physical stop
            # at the common drive cap and .60 m/s² braking rate.
            speed = max(.45, abs(robot.v))
            stop = (1. + (speed * .55 + speed**2 / 1.2) / span) * local
            if (observed_approach(points, coverage, stop, tracks, stamp, position, chord / span, np.linalg.norm(stop))
                    and observed_passage(points, coverage, local, body @ (end - position))
                    and moving_clearance((position, gate, end), tracks, stamp)
                    and moving_clearance((position, position + body.T @ stop), tracks, stamp)):
                tail = original.segment_index + 1
                while tail < len(earlier) and (np.asarray(earlier[tail]) - gate) @ axis <= .001:
                    tail += 1
                self.aim, self.chosen_at = gate, now
                return [tuple(position), tuple(gate), *earlier[tail:]]
        if active:
            self.chosen_at, self.blocked = now, True
        return None
