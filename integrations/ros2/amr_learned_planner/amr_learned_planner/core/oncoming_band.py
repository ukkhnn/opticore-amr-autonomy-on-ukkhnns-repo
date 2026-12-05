"""Brake inside an observed side opening before an approaching body and an outer wall meet."""
import math

import numpy as np



def facing_edges(cloud, center, radius):
    """Return wall and moving-surface distances on their finite, jointly observed span."""
    obj = cloud[np.linalg.norm(cloud - center, axis=1) <= radius + .03]
    outer = cloud[(cloud[:, 1] > .30) & (cloud[:, 1] < 1.25)]
    if len(obj) < 6 or len(outer) < 18:
        return None
    # Fit the observed outside face to express lateral motion in its normal
    # direction. Never extend that line to certify an unseen part of the aisle.
    bins = []
    for start in np.arange(.4, 1.65, .25):
        strip = outer[(outer[:, 0] >= start) & (outer[:, 0] < start + .25)]
        if len(strip) < 2:
            return None
        bins.append(np.median(strip, axis=0))
    along, across = np.asarray(bins).T
    x = along - along.mean()
    slope = x @ across / (x @ x)
    if abs(slope) > .25 or np.max(np.abs(across - across.mean() - slope*x)) > .09:
        return None
    normal = np.array([-slope, 1.]) / math.hypot(slope, 1.)
    forward = np.array([normal[1], -normal[0]])
    ou, ov = outer @ forward, outer @ normal
    mu, mv = obj @ forward, obj @ normal
    joint = []
    for station in np.arange(max(mu.min(), ou.min()), min(mu.max(), ou.max()), .04):
        inner = mv[np.abs(mu - station) <= .05]
        wall = ov[np.abs(ou - station) <= .05]
        if len(inner) >= 2 and len(wall) >= 2:
            joint.append((station, -np.max(inner), np.min(wall), np.median(wall) - np.median(inner)))
    if len(joint) < 5:
        return None
    spans = np.split(np.asarray(joint), np.flatnonzero(np.diff(np.asarray(joint)[:, 0]) > .06) + 1)
    span = max(spans, key=len)
    if len(span) < 5 or np.ptp(span[:, 1]) > .09:
        return None
    return normal, float(span[:, 1].min()), float(span[:, 2].min()), float(np.median(span[:, 3]))


class OncomingBand:
    """One bounded stop per measured encounter, released by the same observed moving body."""

    def __init__(self):
        self.key = None
        self.samples = []
        self.holding = False
        self.finished = False

    def hold(self, aisle, robot, track, stamp, points, coverage, velocity):
        key = (aisle.acquired, track.track_id)
        if self.key != key:
            self.samples.clear()
            self.holding = self.finished = False
            self.key = key
        if self.finished:
            return False
        pos = np.array([robot.x, robot.y])
        axis = aisle.axis
        side = np.sign(aisle.offset) * np.array([-axis[1], axis[0]])
        basis = np.array([axis, side])
        center = basis @ (np.array([track.x, track.y]) - pos)
        if center[0] < -.65:
            self.holding = False
            self.finished = True
            return False
        closing = -velocity @ axis
        if not (-.65 <= center[0] < 3.2 and .25 < closing <= 1.65):
            return self.holding
        heading = np.array([math.cos(robot.theta), math.sin(robot.theta)])
        world = np.array([heading, [-heading[1], heading[0]]])
        edges = facing_edges(points @ world @ basis.T, center, track.radius)
        if edges is None:
            return self.holding
        normal, gap_actor, gap_wall, width = edges
        if self.holding:
            # If the mover turns into the occupied side, let the ordinary
            # freshly swept escape and final shield respond immediately.
            if gap_actor < .49 and self.samples and width < self.samples[-1][1] - .08:
                self.holding = False
                self.finished = True
            return self.holding
        if center[0] <= 0.:
            return False
        # As the sensor first sees around a front corner, the dominant
        # surface can change. A discontinuous width starts a new observation.
        if not self.samples or stamp - self.samples[-1][0] > .5 or abs(width - self.samples[-1][1]) > .08:
            self.samples = []
        if not self.samples or stamp > self.samples[-1][0] + 1.e-9:
            self.samples = [s for s in self.samples if stamp - s[0] <= 1.2]
            self.samples.append((stamp, width))
        if len(self.samples) < 5 or stamp - self.samples[0][0] < .5:
            return False
        times, widths = np.asarray(self.samples).T
        times = times - times.mean()
        rate = times @ widths / (times @ times)
        residual = widths - widths.mean() - rate*times
        uncertainty = np.max(np.abs(residual))
        rate_error = 2 * math.sqrt((residual @ residual) / ((len(times)-2) * (times @ times)))
        to_rear = (center[0] + .65) / closing
        outward = float((basis @ heading) @ normal)
        v = max(0., robot.v)
        if outward <= 0. or gap_wall - v*outward*to_rear >= .49:
            return False

        # Bound the forward braking arc from measured twist. Use one scan of
        # reaction time, .60 m/s² deceleration and the profile's angular limit.
        end = .10 + v/.60
        ts = np.linspace(0., end, 9)
        distance = np.maximum(0., v - .60*np.maximum(0., ts[:-1]-.10)) * np.diff(ts)
        swing = distance @ (abs(robot.w)*ts[1:] + .75*ts[1:]**2)
        if (gap_wall - outward*distance.sum() - swing < .49
                or gap_actor - max(0., rate_error - rate)*to_rear - uncertainty - swing < .49):
            return False
        angles = coverage[0]
        if len(angles) < 2 or abs(angles[-1] - angles[0]) + 1.5*abs(angles[1] - angles[0]) < 2*math.pi:
            return False
        # Sight every ray to the far boundary of the braking capsule. The
        # two semicircles and the parallel sides cover the whole segment.
        _, valid, mount, depths = coverage
        travel = float(np.sum(distance))
        radius = .49 + swing
        if np.linalg.norm(mount) >= radius or not np.all(valid):
            return False
        rays = np.column_stack((np.cos(angles), np.sin(angles)))
        far = np.zeros(len(rays))
        for end in (0., travel):
            delta = mount - np.array([end, 0.])
            projection = rays @ delta
            discriminant = radius**2 - delta @ delta + projection**2
            hit = discriminant >= 0.
            far[hit] = np.maximum(far[hit], -projection[hit]+np.sqrt(discriminant[hit]))
        for y in (-radius, radius):
            t = np.divide(y - mount[1], rays[:, 1], out=np.zeros(len(rays)), where=np.abs(rays[:, 1]) > 1.e-9)
            x = mount[0] + t*rays[:, 0]
            hit = (x >= 0.) & (x <= travel)
            far[hit] = np.maximum(far[hit], t[hit])
        self.holding = bool(np.all(depths >= far + .01))
        return self.holding
