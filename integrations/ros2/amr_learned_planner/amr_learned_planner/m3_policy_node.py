"""Stamped M3 policy adapter for the single-robot warehouse."""
from __future__ import annotations

from collections import deque
from itertools import groupby
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.envs.dynamics import RobotState, limit_velocity
from amr_lite.learning.stamped_io import M3_IO_ID, StampedPolicyIO
from amr_lite.learning.stamped_replay import ReplayTrace
from amr_lite.planning.scan_shield import ScanObstacleTracker, ScanSafetyShield, transform_points
from amr_lite.sensors.lidar import scan_points
from amr_learned_planner.core.route_guidance import RouteGuidance
from amr_learned_planner.operational_arbiter_node import finite_number, numeric_pair
from amr_learned_planner.ros_common import (
    RELIABLE_QOS, SENSOR_QOS, declare_parameters, json_message, now_seconds,
    stamp_seconds, string_message, yaw_from_quaternion,
)


DEFAULTS = {
    "bundle_path": "",
    "replay_path": "",
    "operational": False,
    "hold": False,
    "goal_tolerance_m": 0.4,
    "speed_cap": 0.45,
    "yaw_rate_cap": 0.6,
}


def load_policy(path, *, operational=False):
    runtime = PolicyRuntime.load(path)
    manifest = runtime.manifest
    profile = manifest["robot_profile"]
    observation = manifest["observation_contract"]
    history_spec = (observation.get("history_mode"), manifest["policy"].get("input_transform"))
    allowed_history = {("stack", None)}
    if operational:
        allowed_history.add(("newest", "repeat_latest_scan"))
    nominal = {"policy_dt": 0.05, "v_max": 1.5, "w_max": 1.5, "accel_max": 1.0,
               "decel_max": 2.0, "angular_accel_max": 1.5, "robot_radius": 0.36}
    if (manifest["policy"]["kind"] != "sb3_ppo"
            or runtime.mode != "direct"
            or observation.get("acquisition_contract") != M3_IO_ID
            or history_spec not in allowed_history
            or runtime.action_limits != (1.5, 1.5)
            or profile.get("name") != "opticore_gazebo"
            or any(profile["values"].get(key) != value for key, value in nominal.items())
            or manifest["safety"]["shield_strategy"] != "scan"
            or manifest["safety"]["scan_shield"].get("reverse_enabled") is not False
            or manifest.get("normalization") != {"observations": "fixed_contract_scales", "rewards": "none"}):
        raise ValueError("M3 requires an SB3 PPO direct-action bundle with the stamped observation contract")
    return runtime


class M3PolicyNode(Node):
    def __init__(self):
        super().__init__("m3_policy")
        self.params = declare_parameters(self, DEFAULTS)
        if self.params["operational"]:
            self.params.update(declare_parameters(self, {
                "diagnostic_drop_scans": False, "diagnostic_inference_delay_ms": 0.0, "followup_navigation": False,
            }))
            if not 0 <= self.params["diagnostic_inference_delay_ms"] <= 100.0:
                raise ValueError("diagnostic_inference_delay_ms must be within 0..100 ms")
        self.runtime = load_policy(self.params["bundle_path"], operational=self.params["operational"])
        self.goal_tolerance_m = float(self.params["goal_tolerance_m"])
        if not math.isfinite(self.goal_tolerance_m) or self.goal_tolerance_m <= 0:
            raise ValueError("goal_tolerance_m must be positive and finite")
        self.speed_cap = float(self.params["speed_cap"])
        self.yaw_cap = float(self.params["yaw_rate_cap"])
        if not 0 < self.speed_cap <= 0.45 or not 0 < self.yaw_cap <= 0.6:
            raise ValueError("M3 caps must be positive and within 0.45 m/s and 0.6 rad/s")
        self.namespace = self.get_namespace().strip("/")
        self.local_frame = f"{self.namespace}/odom_filtered"
        self.base_frame = f"{self.namespace}/base_footprint"
        self.scan_frames = (f"{self.base_frame}/lidar_sensor", f"{self.namespace}/lidar_link")
        self.io = StampedPolicyIO()
        safety = self.runtime.manifest["safety"]
        self.shield = ScanSafetyShield({**self.runtime.robot_profile["values"], "scan_shield": safety["scan_shield"]})
        self.tracker = ScanObstacleTracker(safety["scan_tracker"])
        self.guidance = RouteGuidance() if self.params.get("followup_navigation") else None
        self.navigation_scan = None
        self.navigation_coverage = None
        self.guidance_coverage = None
        self.previous_corridor = None
        self.odom_history = deque(maxlen=40)
        self.pending_scans = deque(maxlen=16)
        self.shield_scan = None
        self.hold = bool(self.params["hold"])
        self.odom = None
        self.goal = None
        self.path = None
        self.path_revision = 0
        self.last_clock = None
        self.reset_slew(-math.inf)
        if self.params["operational"]:
            self.create_subscription(String, "cmd_arbiter/state", self.receive_applied, RELIABLE_QOS)
        self.reached = False
        self.trace_file = (Path(self.params["replay_path"]).open("x", buffering=1)
                           if self.params["replay_path"] else None)
        self.trace = ReplayTrace(self.trace_file) if self.trace_file else None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Odometry, "odometry/filtered", self.receive_odom, RELIABLE_QOS)
        self.create_subscription(LaserScan, "lidar", self.receive_scan, SENSOR_QOS)
        self.create_subscription(PoseStamped, "goal_pose", self.receive_goal, RELIABLE_QOS)
        self.create_subscription(NavPath, "global_path", self.receive_path, RELIABLE_QOS)
        self.cmd = self.create_publisher(Twist, "learned_planner/cmd_vel", 10)
        self.status = self.create_publisher(String, "learned_planner/status", 10)
        self.health = self.create_publisher(String, "learned_planner/health", 10)
        self.create_timer(0.05, self.control)
        self.add_on_set_parameters_callback(self.update_diagnostics)

    def reset_slew(self, stamp):
        self.applied = None
        self.slew_tick = None
        self.slew_epoch = stamp
        self.authority_stamp = stamp

    def receive_applied(self, msg):
        now = self.clock_time()
        try:
            state = json.loads(msg.data)
        except (TypeError, ValueError):
            state = None
        if not isinstance(state, dict):
            self.reset_slew(now)
            return
        stamp, report = state.get("stamp"), state.get("report_stamp")
        if not finite_number(stamp) or not now - .12 <= stamp <= now + .02 or stamp < self.authority_stamp:
            return
        self.authority_stamp = stamp
        cmd = state.get("command")
        if (self.goal is None or state.get("goal_id") != self.goal[2] or state.get("state") != "LEARNED"
                or state.get("active") != "learned" or state.get("shield_mode") != "PASS"
                or not finite_number(report) or report > stamp + .02
                or stamp - report > .12 or not numeric_pair(cmd)
                or not 0 <= cmd[0] <= self.speed_cap or abs(cmd[1]) > self.yaw_cap):
            self.reset_slew(stamp)
            return
        if report <= self.slew_epoch:
            # An acknowledgment can arrive one arbiter tick after the stop that
            # invalidated its report. Reject it without dating the stop anew.
            self.applied = self.slew_tick = None
            if self.guidance is None:
                self.slew_epoch = stamp
            return
        self.applied = stamp, tuple(cmd)

    def slew_command(self, now, command):
        # The actuator applied the previous arbiter output. A smoothed EKF twist
        # trails rapid yaw reversals and repeatedly re-anchors the ramp in the past.
        previous = self.slew_tick
        self.slew_tick = now
        if (self.applied is None or previous is None or not 0 < now - previous <= .10
                or not 0 <= now - self.applied[0] <= .12):
            return command.command
        dt = min(now - previous, .05)
        return limit_velocity(*self.applied[1], *command.target, dt, self.speed_cap, self.yaw_cap,
                              1.0, 2.0, 1.5)

    def reset_history(self):
        self.io.reset()
        self.pending_scans.clear()
        self.shield_scan = None
        self.tracker.reset()
        if self.guidance is not None:
            self.guidance.reset()
            self.navigation_scan = None
            self.navigation_coverage = None
            self.previous_corridor = None
        if self.trace:
            self.trace.reset()

    def update_diagnostics(self, parameters):
        for parameter in parameters:
            if parameter.name == "hold" and type(parameter.value) is bool:
                continue
            if self.params["operational"] and parameter.name == "diagnostic_drop_scans" and type(parameter.value) is bool:
                continue
            if (self.params["operational"] and parameter.name == "diagnostic_inference_delay_ms"
                    and type(parameter.value) is float and 0.0 <= parameter.value <= 100.0):
                continue
            return SetParametersResult(successful=False, reason=f"unsupported diagnostic setting: {parameter.name}")
        for parameter in parameters:
            self.params[parameter.name] = parameter.value
            if parameter.name == "hold" and self.hold != parameter.value:
                self.hold = parameter.value
                self.reset_history()
        return SetParametersResult(successful=True)

    def receive_odom(self, msg):
        if msg.header.frame_id != self.local_frame or msg.child_frame_id != self.base_frame:
            self.odom = None
            self.odom_history.clear()
            return
        stamp = stamp_seconds(msg.header.stamp)
        if not self.odom_history or stamp > self.odom_history[-1][0]:
            pose, twist = msg.pose.pose, msg.twist.twist
            self.odom_history.append((stamp, RobotState(pose.position.x, pose.position.y,
                        yaw_from_quaternion(pose.orientation), twist.linear.x, twist.angular.z)))

    def receive_scan(self, msg):
        if self.params.get("diagnostic_drop_scans", False):
            return
        frame = msg.header.frame_id
        if frame not in self.scan_frames:
            self.reset_history()
            return
        args = (self.namespace, frame, stamp_seconds(msg.header.stamp), np.asarray(msg.ranges, dtype=np.float32),
                msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        self.pending_scans.append(args)

    def consume_scans(self, now):
        while self.pending_scans:
            args = self.pending_scans[0]
            stamp = args[2]
            # DDS /clock can trail a sensor by a physics tick. Carry that acquisition
            # to the next executing clock tick, while sending larger jumps to validation.
            if now < stamp <= now + 0.02:
                return
            self.pending_scans.popleft()
            accepted = self.io.ingest_scan(*args)
            if self.trace:
                self.trace.scan(*args)
            if not accepted or not self.odom_history:
                continue
            odom_stamp, robot = min(self.odom_history, key=lambda sample: abs(sample[0] - stamp))
            if abs(odom_stamp - stamp) > 0.08:
                continue
            pose = robot.x, robot.y, robot.theta
            mount = self.io.raw_scan
            points = scan_points(*args[3:], mount_x=mount.mount_x, mount_y=mount.mount_y, mount_yaw=mount.mount_yaw,
                                 max_distance=float(self.shield.settings["max_point_range"]) + 0.4)
            self.tracker.update(points, pose, stamp)
            self.shield_scan = stamp, pose, points
            if self.guidance is not None:
                self.navigation_scan = stamp, pose, scan_points(
                    *args[3:], mount_x=mount.mount_x, mount_y=mount.mount_y, mount_yaw=mount.mount_yaw,
                    max_distance=self.guidance.scan_range)
                values, angle_min, increment, range_min, range_max = args[3:]
                rays = angle_min + np.arange(len(values)) * increment + mount.mount_yaw
                valid = np.isposinf(values) | ((range_min <= values) & (values <= range_max))
                self.navigation_coverage = rays, valid, np.minimum(values, min(range_max, self.guidance.scan_range))

    def receive_goal(self, msg):
        now = self.clock_time()
        stamp = stamp_seconds(msg.header.stamp)
        point = msg.pose.position.x, msg.pose.position.y
        if msg.header.frame_id != "map" or not all(map(math.isfinite, point)) or not 0 <= stamp <= now + 0.25:
            return
        if self.goal is None or stamp > self.goal[0]:
            goal_id = f"map:{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}"
            # The fleet manager refreshes the same destination while waiting for motion.
            # Keep current sensor samples, but require a path scoped to the new timestamp.
            same_destination = self.goal is not None and point == self.goal[1] and self.params["operational"]
            self.reset_slew(now)
            self.goal = stamp, point, goal_id
            self.reached = False
            if not same_destination:
                self.reset_history()

    def receive_path(self, msg):
        now = self.clock_time()
        stamp = stamp_seconds(msg.header.stamp)
        if not 0 <= stamp <= now + 0.25 or (self.path is not None and stamp < self.path[0]):
            return
        points = tuple((p.pose.position.x, p.pose.position.y) for p in msg.poses)
        if msg.header.frame_id != "map" or not all(math.isfinite(v) for pair in points for v in pair):
            points = ()
        elif self.params["operational"]:
            # Warehouse A* repeats grid vertices. A zero-length segment has no
            # tangent and can make a westbound route appear eastbound to the actor.
            points = tuple(point for point, _ in groupby(points))
        self.path = stamp, points
        self.path_revision += 1

    def outside_corridor(self, robot, state):
        if self.params["operational"]:
            # Include longitudinal distance past either endpoint of the finite path.
            return math.dist((robot.x, robot.y), state.projection) > 1.0
        return abs(state.cross_track_error) > 1.0

    def path_matches_goal(self, now):
        if self.goal is None or self.path is None:
            return False
        goal_stamp, goal, _ = self.goal
        path_stamp, points = self.path
        # Reject empty and unrelated replans. Path and goal use distinct DDS publishers.
        return goal_stamp <= path_stamp <= now and len(points) >= 2 and math.dist(points[-1], goal) <= 0.4

    def active_route(self, now):
        self.route_compute_ms = 0.0
        if not self.path_matches_goal(now):
            return None
        try:
            # Operational authority requires TF at the pose acquisition. A cached
            # latest transform from a stopped localization node must not permit fallback.
            query = Time(nanoseconds=round(self.odom[0] * 1e9)) if self.params["operational"] else Time()
            transform = self.buffer.lookup_transform(self.local_frame, "map", query).transform
        except TransformException:
            return None
        translation, yaw = transform.translation, yaw_from_quaternion(transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        def to_local(pair):
            x, y = pair
            return translation.x + c * x - s * y, translation.y + s * x + c * y
        current, goal = [to_local(p) for p in self.path[1]], to_local(self.goal[1])
        if self.guidance is not None:
            # The shared map lookup and sensor acquisition precede this budget.
            # Include the extra corridor, visibility and detour calculations.
            selection_started = time.perf_counter()
            if self.previous_corridor is None and self.guidance.straight_corridor(self.path[1], self.goal[1]):
                self.previous_corridor = self.path[1]
            if self.navigation_scan is not None:
                stamp, capture_pose, captures = self.navigation_scan
                robot = self.odom[1]
                if 0 <= now - stamp <= .50:
                    pose = (robot.x, robot.y, robot.theta)
                    points = transform_points(captures, capture_pose, pose)
                    # Sector coverage was sampled at the scan pose, not at the
                    # current odometry heading used for local path selection.
                    angles, valid, depths = self.navigation_coverage
                    coverage = angles + capture_pose[2] - robot.theta, valid
                    previous = [to_local(p) for p in self.previous_corridor] if self.previous_corridor else None
                    mount = self.io.raw_scan
                    origin = transform_points(np.array([[mount.mount_x, mount.mount_y]]), capture_pose, pose)[0]
                    coverage = (*coverage, origin, depths)
                    current = self.guidance.select_corridor(
                        now, robot, current, previous, points, coverage[:2], scan_stamp=stamp,
                        path_revision=self.path_revision, swept_coverage=coverage, goal_key=self.goal[1])
                    self.guidance_coverage = coverage
                    current = self.guidance.detour.select(now, robot, current, goal, points, coverage,
                        allow_entry=not self.guidance.retained, path_revision=self.path_revision, scan_stamp=stamp)
            self.route_compute_ms = 1000.0 * (time.perf_counter() - selection_started)
        return current, goal

    def publish(self, now, status, fault=None, observation=None, action=None, target=None,
                command=(0.0, 0.0), inference_ms=None, shield=None):
        if self.params["operational"] and (fault or shield is None or shield.mode != "PASS"):
            self.reset_slew(now)
        msg = Twist()
        msg.linear.x, msg.angular.z = command
        self.cmd.publish(msg)
        self.status.publish(string_message(status))
        self.health.publish(json_message({
            "stamp": now, "status": status, "healthy": fault is None,
            "faults": [fault] if fault else [], "contract": M3_IO_ID,
            "goal_id": self.goal[2] if self.goal else None, "path_revision": self.path_revision,
            "scan_stamps": list(observation.stamps) if observation is not None else [],
            "odom_stamp": self.odom[0] if self.odom else None,
            "odom_xy": [self.odom[1].x, self.odom[1].y] if self.odom else None,
            "path_stamp": self.path[0] if self.path else None,
            "path_waiting": not self.path_matches_goal(now),
            "shield_scan_stamp": self.shield_scan[0] if self.shield_scan else None,
            "support_ready": bool(observation is not None and observation.tensor is not None
                                  and observation.fault is None and self.shield_scan is not None
                                  and self.shield_scan[0] == observation.stamps[-1]),
            **({"navigation_mode": self.guidance.mode, "retained_corridor": self.guidance.retained,
                "navigation_turn_error_rad": self.guidance.turn_error,
                "odom_yaw_rad": self.odom[1].theta if self.odom else None}
               if self.guidance else {}),
            "action": action.tolist() if action is not None and np.isfinite(action).all() else None,
            "target": target, "command": command, "inference_ms": inference_ms,
            "shield_mode": shield.mode if shield else None, "risk": shield.risk_source if shield else None,
        }))

    def support_command(self, sample, command, robot, now):
        if command.fault is not None:
            return command.fault, (0.0, 0.0), None
        if self.shield_scan is None or self.shield_scan[0] != sample.stamps[-1]:
            return "SCAN_POSE_UNAVAILABLE", (0.0, 0.0), None
        _, capture_pose, capture_points = self.shield_scan
        pose = robot.x, robot.y, robot.theta
        points = transform_points(capture_points, capture_pose, pose)
        tracks = self.tracker.relative_tracks(pose, now, self.shield.settings["track_min_speed"])
        shield = self.shield.apply(robot, *command.target, points, tracks)
        if shield.mode != "PASS":
            v, w = shield.v, shield.w
        elif self.params["operational"]:
            v, w = self.slew_command(now, command)
        else:
            v, w = command.command
        limited = max(0.0, min(v, self.speed_cap)), max(-self.yaw_cap, min(w, self.yaw_cap))
        return None, limited, shield

    def clock_time(self):
        now = now_seconds(self)
        if self.last_clock is not None and now < self.last_clock:
            self.goal = self.path = self.odom = None
            self.reached = False
            self.odom_history.clear()
            self.reset_slew(now)
            self.reset_history()
        self.last_clock = now
        return now

    def control(self):
        now = self.clock_time()
        self.consume_scans(now)
        if self.hold:
            self.publish(now, "STOPPED", "DIAGNOSTIC_HOLD")
            return
        self.odom = next((sample for sample in reversed(self.odom_history) if sample[0] <= now + 1e-9), None)
        if self.odom is None:
            self.publish(now, "STOPPED", "ODOM_UNAVAILABLE")
            return
        self.guidance_coverage = None
        route = self.active_route(now)
        odom_stamp, robot = self.odom
        path, goal = route if route else ([], None)
        observation = self.io.observe(now, odom_stamp, robot, path)
        action = command = None
        actor_ms = 0.0
        if observation.tensor is not None and observation.fault is None:
            if self.reached or math.dist((robot.x, robot.y), goal) <= self.goal_tolerance_m:
                self.reached = True
                self.publish(now, "REACHED", observation=observation)
            elif observation.path is not None and self.outside_corridor(robot, observation.path):
                self.publish(now, "STOPPED", "OUTSIDE_DEVELOPMENT_CORRIDOR", observation)
            else:
                started = actor_started = time.perf_counter()
                plan = None
                if (self.guidance and self.navigation_scan is not None
                        and self.navigation_scan[0] == observation.stamps[-1]):
                    scan_stamp, captured, points = self.navigation_scan
                    current = transform_points(points, captured, (robot.x, robot.y, robot.theta))
                    plan = self.guidance.prepare(now, robot, path, observation.path, goal, current,
                                                 coverage=self.guidance_coverage, scan_stamp=scan_stamp)
                    policy_path = getattr(plan, "policy_path", None)
                    if policy_path is not None:
                        path = policy_path
                        observation = self.io.observe(now, odom_stamp, robot, path)
                    actor_started = time.perf_counter()
                if observation.tensor is None or observation.fault:
                    self.publish(now, "STOPPED", observation.fault or "OBSERVATION_UNAVAILABLE", observation)
                else:
                    action, command, actor_ms = self.predict_and_publish(
                        now, robot, observation, plan, started, actor_started)
        else:
            self.publish(now, "STOPPED", observation.fault or "OBSERVATION_UNAVAILABLE", observation)
        if self.trace:
            self.trace.tick(now, odom_stamp, robot, path, observation, action, command, inference_ms=actor_ms,
                            goal_id=self.goal[2] if self.goal else "", path_revision=self.path_revision)

    def predict_and_publish(self, now, robot, observation, plan, started, actor_started):
        try:
            if self.params.get("diagnostic_inference_delay_ms", 0.0) > 0:
                time.sleep(self.params["diagnostic_inference_delay_ms"] / 1000.0)
            action = self.runtime.predict(observation.tensor)
        except (ValueError, RuntimeError, FloatingPointError):
            action = np.full(2, np.nan, dtype=np.float32)
        actor_finished = time.perf_counter()
        actor_ms = 1000.0 * (actor_finished - actor_started)
        command = self.io.actuate(action, robot, inference_ms=actor_ms)
        inference_ms = (self.route_compute_ms + 1000.0 * (actor_finished - started)
                        if self.guidance else actor_ms)
        supported = self.io.actuate(action, robot, inference_ms=inference_ms) if self.guidance else command
        if plan is not None and not supported.fault:
            v, w = self.guidance.command(plan, command.target)
            inference_ms = self.route_compute_ms + 1000.0 * (time.perf_counter() - started)
            supported = self.io.actuate((v / .75 - 1.0, w / 1.5), robot, inference_ms=inference_ms)
        fault, limited, shield = self.support_command(observation, supported, robot, now)
        self.publish(now, "STOPPED" if fault else "NORMAL", fault, observation,
                     action, supported.target, limited, inference_ms, shield)
        return action, command, actor_ms

    def destroy_node(self):
        if self.trace_file:
            self.trace_file.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = M3PolicyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
