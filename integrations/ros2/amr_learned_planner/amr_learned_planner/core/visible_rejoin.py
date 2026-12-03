"""Shorten an observed bend of the live A* after a local obstacle passage."""
import math
from dataclasses import dataclass

import numpy as np

from amr_learned_planner.core.scan_detour import observed_passage
from amr_lite.planning.path_utils import sample_ahead


def track_clearance(tracks, stamp, pos, direction, distance):
    """Check the relative closest approach over the immediate driving horizon."""
    horizon = min(4., distance / .45)
    for track in tracks:
        age = stamp - track.last_seen
        if not 0. <= age <= .50:
            continue
        velocity = np.asarray([track.vx, track.vy])
        relative = np.asarray([track.x, track.y]) + age * velocity - pos
        dv = velocity - .45 * direction
        closest = float(np.clip(-relative @ dv / max(.001, dv @ dv), 0., horizon))
        if np.linalg.norm(relative + closest * dv) < .49 + track.radius:
            return False
    return True


def observed_approach(points, coverage, local, tracks, stamp, pos, direction, length):
    """Check the straight leg, curved departure and moving tracks through the driving horizon."""
    if not track_clearance(tracks, stamp, pos, direction, length):
        return False
    half_turn = .5 * math.atan2(local[1], local[0])
    initial = .8 * np.array([math.cos(half_turn), math.sin(half_turn)])
    return observed_passage(points, coverage, local) and observed_passage(points, coverage, initial, local)


@dataclass
class VisibleRejoin:
    origin: np.ndarray
    axis: np.ndarray
    observed: float
    minimum_progress: float = .4
    active: bool = False
    policy_path: list | None = None
    flank_edge: float | None = None

    def target(self, now, stamp, robot, path, state, points, coverage, tracks, crossing=None):
        self.policy_path = None
        pos = np.array([robot.x, robot.y])
        # Restrict this local handoff to one observed aisle section after
        # clearing the physical face. Docking remains under its normal control.
        progress = (pos - self.origin) @ self.axis
        if (not self.minimum_progress < progress < 8. or now - self.observed > 35.
                or math.dist(pos, path[-1]) < 7.9):
            self.active = False
            return None, None
        if stamp is None or not 0. <= now - stamp <= .50 or coverage is None or len(coverage) != 4:
            return ("WAIT", None) if self.active else (None, None)
        c, s = math.cos(robot.theta), math.sin(robot.theta)
        body = np.array([[c, s], [-s, c]])
        route = np.asarray([state.projection, *path[state.segment_index + 1:]])
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
        # A winding global path can reach a point five metres away only
        # after nine metres of route travel. The physical sensor horizon
        # always applies to the chord, including on this crossing handoff.
        distances = (11., 10., 9., 8., 7., 6., 5., 4., 3.) if crossing else (6., 5., 4., 3.)
        for distance in distances:
            if arc[-1] < distance + 1.:
                continue
            anchor = np.array([np.interp(distance, arc, dim) for dim in route.T])
            end = np.array([np.interp(distance + 1., arc, dim) for dim in route.T])
            chord = anchor - pos
            length = float(np.linalg.norm(chord))
            if not 1.8 < length <= min(6., distance + .65) or chord @ self.axis <= .65 * length:
                continue
            local = body @ chord
            if crossing is not None:
                track = next((t for t in tracks if t.track_id == crossing.track_id), None)
                if track is None or track.last_seen != stamp:
                    return "WAIT", None
                beyond = anchor - [track.x, track.y]
                trailing = crossing.side * np.array([-crossing.axis[1], crossing.axis[0]])
                if (beyond @ crossing.axis < .65 or beyond @ trailing < .49 + track.radius
                        or (end - [track.x, track.y]) @ trailing < .49 + track.radius
                        or (end - anchor) @ crossing.axis <= .35
                        or not observed_passage(points, coverage, local, body @ (end - pos))):
                    continue
            direction = chord / length
            normal = np.array([-direction[1], direction[0]])
            bend = np.max(np.abs((route[:np.searchsorted(arc, distance)] - pos) @ normal))
            # A turn larger than the circumscribed footprint must be present
            # on the actual polyline. The next live A* leg must still go forward.
            if bend < .36 or (crossing is None and (end - anchor) @ direction < .70):
                continue
            bearing = math.atan2(local[1], local[0])
            if abs(bearing) > .95:
                continue
            # Verify both the direct chord and the initial curved approach at
            # the vehicle heading, including the raw rays through their swept edges.
            if observed_approach(points, coverage, local, tracks, stamp, pos, direction, length):
                self.active = True
                # The model observes exactly the certified first leg and the
                # actual live A* tail beyond its interpolated end.
                next_vertex = state.segment_index + int(np.searchsorted(arc, distance, side="right"))
                self.policy_path = [tuple(pos), tuple(anchor), *path[next_vertex:]]
                return "REJOIN", anchor
        if self.active:
            lead = np.asarray(sample_ahead(path, state.segment_index, state.projection, 1.35)) - pos
            length = float(np.linalg.norm(lead))
            if (length < .35 or not observed_passage(points, coverage, body @ lead)
                    or not track_clearance(tracks, stamp, pos, lead / length, length)):
                return "WAIT", None
        self.active = False
        return None, None
