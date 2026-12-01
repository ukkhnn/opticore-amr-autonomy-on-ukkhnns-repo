"""Publish a survey-corrected map-to-odom transform for the warehouse navigation stack."""
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from amr_learned_planner.core.survey_registration import register_scan
from amr_learned_planner.ros_common import SENSOR_QOS, now_seconds, stamp_seconds, yaw_from_quaternion


def compose(parent, child):
    x, y, yaw = parent
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * child[0] - s * child[1], y + s * child[0] + c * child[1], yaw + child[2]


def inverse(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return -c * x - s * y, s * x - c * y, -yaw


def planar_pose(position, rotation):
    if not all(math.isfinite(v) for v in (position.x, position.y, position.z, rotation.x,
                                          rotation.y, rotation.z, rotation.w)):
        return None
    if abs(rotation.x**2 + rotation.y**2 + rotation.z**2 + rotation.w**2 - 1.0) > 0.01:
        return None
    return position.x, position.y, yaw_from_quaternion(rotation)


def odom_at(history, stamp):
    """Interpolate pose and accumulated distance between EKF samples in one epoch."""
    previous = None
    for t, pose in history:
        if t == stamp:
            return pose
        if t > stamp:
            if previous is None:
                return None
            t0, first = previous
            if t - t0 > 0.15:
                return None
            fraction = (stamp - t0) / (t - t0)
            dyaw = math.remainder(pose[2] - first[2], 2.0 * math.pi)
            interpolated = (first[0] + fraction * (pose[0] - first[0]),
                            first[1] + fraction * (pose[1] - first[1]), first[2] + fraction * dyaw)
            if len(first) == 4:
                return (*interpolated, first[3] + fraction * (pose[3] - first[3]))
            return interpolated
        previous = t, pose
    return None


@dataclass(frozen=True)
class SurveySeed:
    stamp: float
    travelled: float
    transform: tuple

    def usable(self, stamp, travelled):
        return 0 < stamp - self.stamp <= 30.0 and 0 <= travelled - self.travelled <= 10.0


def match_observation(scan, stamp, odom, travelled, prior, seed):
    args = scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max
    pose = register_scan(*args, compose(prior, odom))
    if pose is None and seed is not None and seed.usable(stamp, travelled):
        # Reuse the transform solely as an initial estimate for this new scan.
        pose = register_scan(*args, compose(seed.transform, odom))
    if pose is None or not all(map(math.isfinite, pose)):
        return None
    return SurveySeed(stamp, travelled, compose(pose, inverse(odom)))


class SurveyLocalizationNode(Node):
    def __init__(self):
        super().__init__("survey_localization")
        robot = self.get_namespace().strip("/")
        self.local_frame = f"{robot}/odom_filtered"
        self.base_frame = f"{robot}/base_footprint"
        self.scan_frames = (f"{robot}/lidar_link", f"{self.base_frame}/lidar_sensor")
        self.tolerance = float(self.declare_parameter("amcl_transform_tolerance", 1.0).value)
        if not math.isfinite(self.tolerance) or self.tolerance < 0.0:
            raise ValueError("AMCL transform tolerance must be finite and nonnegative")
        self.public_horizon = min(self.tolerance, 0.20)
        self.last_public_ns = -1
        self.pending_prior = None
        self.odom = deque(maxlen=80)
        self.scans = deque(maxlen=10)
        self.priors = deque(maxlen=16)
        self.last_clock = None
        self.fit = None
        self.seed = None
        self.last_fitted_stamp = -math.inf
        self.public = self.create_publisher(TFMessage, "/tf", 100)
        self.private = self.create_publisher(TFMessage, "amcl_prior_tf", 100)
        self.create_subscription(TFMessage, "/tf", self.forward_to_amcl, 100)
        self.create_subscription(TFMessage, "amcl_prior_tf", self.receive_prior, 100)
        self.create_subscription(Odometry, "odometry/filtered", self.receive_odom, 20)
        self.create_subscription(LaserScan, "lidar", self.receive_scan, SENSOR_QOS)

    def clock_time(self):
        now = now_seconds(self)
        if self.last_clock is not None and now < self.last_clock:
            self.odom.clear()
            self.scans.clear()
            self.priors.clear()
            self.fit = None
            self.seed = None
            self.last_fitted_stamp = -math.inf
            self.last_public_ns = -1
            self.pending_prior = None
        self.last_clock = now
        return now

    def own_map_edge(self, tr):
        return tr.header.frame_id == "map" and tr.child_frame_id == self.local_frame

    def forward_to_amcl(self, msg):
        # Public copies of our own corrected transforms never reach the AMCL listener.
        other = [tr for tr in msg.transforms if not self.own_map_edge(tr)]
        if other:
            self.private.publish(TFMessage(transforms=other))

    def receive_odom(self, msg):
        now = self.clock_time()
        stamp = stamp_seconds(msg.header.stamp)
        if (msg.header.frame_id != self.local_frame or msg.child_frame_id != self.base_frame
                or not now - 0.5 <= stamp <= now + 0.1):
            return
        pose = planar_pose(msg.pose.pose.position, msg.pose.pose.orientation)
        if pose is None:
            return
        travelled = 0.0
        if self.odom:
            last_stamp, last_pose = self.odom[-1]
            dt = stamp - last_stamp
            if dt <= 0:
                if dt < 0:
                    self.fit = self.seed = None
                return
            step = math.dist(pose[:2], last_pose[:2])
            turn = abs(math.remainder(pose[2] - last_pose[2], math.tau))
            # Match the EKF bracket limit and nominal 1.5 m/s and rad/s bounds,
            # allowing 3 cm / 0.03 rad of measured sample-to-sample jitter.
            if dt > .15 or max(step, turn) > 1.5 * dt + .03:
                self.odom.clear()
                self.fit = self.seed = None
            else:
                travelled = last_pose[3] + step
        self.odom.append((stamp, (*pose, travelled)))
        self.publish_pending(now)

    def receive_scan(self, msg):
        now = self.clock_time()
        stamp = stamp_seconds(msg.header.stamp)
        if (msg.header.frame_id not in self.scan_frames or not now - 0.5 <= stamp <= now + 0.1
                or self.scans and stamp <= self.scans[-1][0]):
            return
        self.scans.append((stamp, msg))
        self.publish_pending(now)

    def update_fit(self, now, capture):
        # AMCL future-dates map->odom by transform_tolerance. Match scans against
        # the original estimated transforms' acquisition times, before correction.
        for stamp, scan in reversed(self.scans):
            if stamp <= self.last_fitted_stamp or now - stamp > 0.35:
                break
            if stamp > min(now + 0.025, capture + 0.025):
                continue
            measurement = odom_at(self.odom, stamp)
            if measurement is None:
                continue
            prior_stamp, prior = min(self.priors, key=lambda item: abs(item[0] - stamp))
            if abs(prior_stamp - stamp) > 0.11:
                continue
            self.last_fitted_stamp = stamp
            fresh = match_observation(scan, stamp, measurement[:3], measurement[3], prior, self.seed)
            self.fit = None
            if fresh is not None:
                self.seed = fresh
                self.fit = (stamp, fresh.transform)
            break

    def receive_prior(self, msg):
        for tr in msg.transforms:
            if not self.own_map_edge(tr):
                continue
            now = self.clock_time()
            stamp = stamp_seconds(tr.header.stamp)
            capture = stamp - self.tolerance
            if (round((capture + self.public_horizon) * 1e9) < round(now * 1e9) or capture > now + 0.1
                    or self.priors and capture <= self.priors[-1][0]):
                continue
            prior = planar_pose(tr.transform.translation, tr.transform.rotation)
            if prior is None:
                continue
            self.priors.append((capture, prior))
            self.pending_prior = tr, capture
            self.publish_pending(now)

    def publish_pending(self, now):
        if self.pending_prior is None:
            return
        tr, capture = self.pending_prior
        horizon_ns = round(self.public_horizon * 1e9)
        capture_ns, now_ns = round(capture * 1e9), round(now * 1e9)
        end_ns = capture_ns + horizon_ns
        if end_ns < now_ns:
            self.pending_prior = None
            return
        self.update_fit(now, capture)
        # Wait for contemporaneous scan/odom delivery while the previously
        # published fix is valid. The same scan cannot renew its own expiry.
        fit_ns = round(self.fit[0] * 1e9) if self.fit is not None else None
        use_fit = fit_ns is not None and fit_ns <= capture_ns and now_ns <= fit_ns + horizon_ns
        if use_fit:
            end_ns = fit_ns + horizon_ns
        if end_ns <= self.last_public_ns:
            return
        tr = deepcopy(tr)
        if use_fit:
            x, y, yaw = self.fit[1]
            tr.transform.translation.x, tr.transform.translation.y = x, y
            q = tr.transform.rotation
            q.x = q.y = 0.0
            q.z, q.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        tr.header.stamp.sec, tr.header.stamp.nanosec = divmod(end_ns, 10**9)
        self.last_public_ns = end_ns
        self.pending_prior = None
        self.public.publish(TFMessage(transforms=[tr]))


def main(args=None):
    rclpy.init(args=args)
    node = SurveyLocalizationNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
