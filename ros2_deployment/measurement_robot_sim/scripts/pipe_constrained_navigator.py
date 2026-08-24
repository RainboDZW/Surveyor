#!/usr/bin/env python3
"""Nav2-compatible action server for deterministic narrow-pipe motion."""

import math
import time
from threading import Lock

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformException, TransformListener


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def pitch_from_quaternion(q) -> float:
    value = 2.0 * (q.w * q.y - q.z * q.x)
    return math.asin(max(-1.0, min(1.0, value)))


def quaternion_from_yaw(yaw: float):
    from geometry_msgs.msg import Quaternion

    q = Quaternion()
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)
    return q


class PipeConstrainedNavigator(Node):
    def __init__(self):
        super().__init__("pipe_constrained_navigator")
        self._callback_group = ReentrantCallbackGroup()

        defaults = {
            "map_frame": "map",
            "base_frame": "base_footprint",
            "cmd_vel_topic": "/cmd_vel_request",
            "scan_topic": "/scan",
            "distance_odom_topic": "/wheel/odom_raw",
            "distance_filtered_odom_topic": "/odometry/filtered",
            "distance_imu_topic": "/imu/data_raw",
            "relocalizing_topic": "/slope/relocalizing",
            "main_center_y": 0.0,
            "junction_x": 18.76,
            "branch_threshold_y": 0.15,
            "lower_safe_y": -0.36,
            "upper_safe_y": 0.96,
            "straight_speed": 0.25,
            "high_section_speed": 0.15,
            "high_section_start_x": 17.23,
            "straight_min_speed": 0.05,
            "straight_slowdown_gain": 3.0,
            "turn_speed": 0.15,
            "turn_min_speed": 0.05,
            "turn_slowdown_gain": 0.8,
            "turn_yaw_compensation": math.radians(4.0),
            "position_tolerance": 0.025,
            "yaw_tolerance": 0.035,
            "max_straight_yaw_error": 0.15,
            "max_cross_track_error": 0.055,
            "front_stop_distance": 0.11,
            "front_scan_half_angle": 0.18,
            "junction_detection_window": 0.50,
            "junction_front_stop_range": 0.19,
            "junction_front_emergency_range": 0.08,
            "junction_approach_min_speed": 0.03,
            "junction_approach_gain": 1.20,
            "scan_timeout": 0.50,
            "command_watchdog_timeout": 0.20,
            "distance_max_step": 0.50,
            "motion_timeout": 180.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
            setattr(self, name, self.get_parameter(name).value)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self._last_command_time = time.monotonic()
        self._command_lock = Lock()
        self._command_watchdog = self.create_timer(
            0.10, self._command_watchdog_callback
        )
        path_qos = QoSProfile(depth=1)
        path_qos.reliability = ReliabilityPolicy.RELIABLE
        path_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._path_pub = self.create_publisher(Path, "/plan", path_qos)

        # Cruise-distance telemetry.  The scalar topics are convenient for
        # plotting/recording, while the String topics are intended for a
        # human-readable `ros2 topic echo` demonstration.  Final results use
        # transient-local durability so a terminal opened after arrival can
        # still read the last completed measurement.
        self._distance_status_pub = self.create_publisher(
            String, "/navigation/cruise_distance", 10
        )
        self._segment_1_pub = self.create_publisher(
            Float64, "/navigation/cruise_distance/segment_1", 10
        )
        self._segment_2_pub = self.create_publisher(
            Float64, "/navigation/cruise_distance/segment_2", 10
        )
        self._total_distance_pub = self.create_publisher(
            Float64, "/navigation/cruise_distance/total", 10
        )
        self._ekf_total_pub = self.create_publisher(
            Float64, "/navigation/cruise_distance/ekf_total", 10
        )
        self._wheel_surface_total_pub = self.create_publisher(
            Float64, "/navigation/cruise_distance/wheel_surface_total", 10
        )
        self._projected_total_pub = self.create_publisher(
            Float64, "/navigation/cruise_distance/projected_total", 10
        )
        final_qos = QoSProfile(depth=1)
        final_qos.reliability = ReliabilityPolicy.RELIABLE
        final_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._distance_final_pub = self.create_publisher(
            String, "/navigation/cruise_distance/final", final_qos
        )
        self._distance_lock = Lock()
        self._distance_phase = "IDLE"
        self._distance_active = False
        self._distance_values = {
            "ekf": [0.0, 0.0],
            "wheel_surface": [0.0, 0.0],
            "projected": [0.0, 0.0],
        }
        self._latest_wheel_position = None
        self._last_wheel_position = None
        self._latest_filtered_position = None
        self._last_filtered_position = None
        self._latest_distance_pitch = 0.0
        self._distance_timer = self.create_timer(
            1.0, self._publish_distance_telemetry
        )
        self.create_subscription(
            Odometry,
            self.distance_odom_topic,
            self._distance_wheel_odom_callback,
            50,
            callback_group=self._callback_group,
        )
        self.create_subscription(
            Odometry,
            self.distance_filtered_odom_topic,
            self._distance_filtered_odom_callback,
            50,
            callback_group=self._callback_group,
        )
        self.create_subscription(
            Imu,
            self.distance_imu_topic,
            self._distance_imu_callback,
            qos_profile_sensor_data,
            callback_group=self._callback_group,
        )
        self._scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self._scan_callback,
            qos_profile_sensor_data,
            callback_group=self._callback_group,
        )
        self._front_range = math.inf
        self._last_scan_time = None
        self._scan_lock = Lock()
        self._detected_junction_x = float(self.junction_x)
        self._relocalizing = False
        self._relocalizing_lock = Lock()
        self.create_subscription(
            Bool,
            self.relocalizing_topic,
            self._relocalizing_callback,
            10,
            callback_group=self._callback_group,
        )

        self._action_server = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self._execute,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group,
        )
        self.get_logger().info(
            "Constrained NavigateToPose ready: straight-only stems and "
            "in-place turns at T junction"
        )

    def _distance_imu_callback(self, message: Imu) -> None:
        pitch = pitch_from_quaternion(message.orientation)
        if math.isfinite(pitch):
            with self._distance_lock:
                self._latest_distance_pitch = pitch

    def _distance_filtered_odom_callback(self, message: Odometry) -> None:
        position = (
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
        )
        with self._distance_lock:
            self._latest_filtered_position = position
            if not self._distance_active or self._distance_phase not in (
                "SEGMENT_1",
                "SEGMENT_2",
            ):
                self._last_filtered_position = position
                return
            if self._last_filtered_position is None:
                self._last_filtered_position = position
                return
            dx = position[0] - self._last_filtered_position[0]
            dy = position[1] - self._last_filtered_position[1]
            step = math.hypot(dx, dy)
            self._last_filtered_position = position
            if not math.isfinite(step) or step > self.distance_max_step:
                return
            segment_index = 0 if self._distance_phase == "SEGMENT_1" else 1
            self._distance_values["ekf"][segment_index] += step

    def _distance_wheel_odom_callback(self, message: Odometry) -> None:
        position = (
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
        )
        with self._distance_lock:
            self._latest_wheel_position = position
            if not self._distance_active or self._distance_phase not in (
                "SEGMENT_1",
                "SEGMENT_2",
            ):
                self._last_wheel_position = position
                return
            if self._last_wheel_position is None:
                self._last_wheel_position = position
                return
            dx = position[0] - self._last_wheel_position[0]
            dy = position[1] - self._last_wheel_position[1]
            surface_step = math.hypot(dx, dy)
            self._last_wheel_position = position
            # Ignore discontinuities caused by a restarted odometry source.
            if not math.isfinite(surface_step) or surface_step > self.distance_max_step:
                return
            # Encoder odometry measures travel along the ramp surface.  The
            # task's theoretical route length is defined in the 2-D map, so
            # project each increment onto the horizontal plane using IMU
            # pitch.  On both flat sections cos(pitch) is approximately one.
            projected_step = surface_step * abs(math.cos(self._latest_distance_pitch))
            segment_index = 0 if self._distance_phase == "SEGMENT_1" else 1
            self._distance_values["wheel_surface"][segment_index] += surface_step
            self._distance_values["projected"][segment_index] += projected_step

    def _distance_snapshot(self):
        with self._distance_lock:
            return self._distance_phase, {
                name: tuple(values) for name, values in self._distance_values.items()
            }

    @staticmethod
    def _format_distance_group(name: str, values) -> str:
        segment_1, segment_2 = values
        return (
            f"{name}[s1={segment_1:.3f},s2={segment_2:.3f},"
            f"total={segment_1 + segment_2:.3f}]"
        )

    def _publish_distance_telemetry(self) -> None:
        phase, values = self._distance_snapshot()
        ekf = values["ekf"]
        wheel_surface = values["wheel_surface"]
        projected = values["projected"]
        projected_total = sum(projected)
        # Preserve the original scalar interface as the recommended projected
        # 2-D distance, and expose all three totals for plotting.
        self._segment_1_pub.publish(Float64(data=projected[0]))
        self._segment_2_pub.publish(Float64(data=projected[1]))
        self._total_distance_pub.publish(Float64(data=projected_total))
        self._ekf_total_pub.publish(Float64(data=sum(ekf)))
        self._wheel_surface_total_pub.publish(Float64(data=sum(wheel_surface)))
        self._projected_total_pub.publish(Float64(data=projected_total))
        status = String()
        status.data = (
            f"stage={phase} | "
            f"{self._format_distance_group('ekf_2d', ekf)} | "
            f"{self._format_distance_group('wheel_surface', wheel_surface)} | "
            f"{self._format_distance_group('imu_projected', projected)}"
        )
        self._distance_status_pub.publish(status)

    def _reset_distance_measurement(self) -> None:
        with self._distance_lock:
            for values in self._distance_values.values():
                values[0] = 0.0
                values[1] = 0.0
            self._distance_phase = "SEGMENT_1"
            self._distance_active = True
            self._last_wheel_position = self._latest_wheel_position
            self._last_filtered_position = self._latest_filtered_position
        self.get_logger().info("Cruise-distance measurement started: segment 1")
        self._publish_distance_telemetry()

    def _set_distance_phase(self, phase: str) -> None:
        with self._distance_lock:
            self._distance_phase = phase
            # Do not connect motion either side of an in-place turn or pause
            # with a single artificial displacement increment.
            self._last_wheel_position = self._latest_wheel_position
            self._last_filtered_position = self._latest_filtered_position
        if phase == "TURNING":
            _, values = self._distance_snapshot()
            self.get_logger().info(
                "Segment 1 distances locked: "
                f"ekf={values['ekf'][0]:.3f} m, "
                f"wheel={values['wheel_surface'][0]:.3f} m, "
                f"projected={values['projected'][0]:.3f} m"
            )
        elif phase == "SEGMENT_2":
            self.get_logger().info("Cruise-distance measurement started: segment 2")
        self._publish_distance_telemetry()

    def _finish_distance_measurement(self, result: str) -> None:
        with self._distance_lock:
            if not self._distance_active:
                return
            self._distance_active = False
            self._distance_phase = result
            self._last_wheel_position = self._latest_wheel_position
            self._last_filtered_position = self._latest_filtered_position
            values = {
                name: tuple(distance) for name, distance in self._distance_values.items()
            }
        final = String()
        final.data = (
            f"result={result} | "
            f"{self._format_distance_group('ekf_2d', values['ekf'])} | "
            f"{self._format_distance_group('wheel_surface', values['wheel_surface'])} | "
            f"{self._format_distance_group('imu_projected', values['projected'])}"
        )
        self._distance_final_pub.publish(final)
        self._publish_distance_telemetry()
        self.get_logger().info(
            "Cruise-distance result: " + final.data
        )

    def _goal_callback(self, goal_request):
        frame = goal_request.pose.header.frame_id
        if frame not in ("", self.map_frame):
            self.get_logger().error(
                f"Rejecting goal in frame '{frame}', expected '{self.map_frame}'"
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _scan_callback(self, scan: LaserScan) -> None:
        best = math.inf
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance):
                continue
            angle = scan.angle_min + index * scan.angle_increment
            if abs(normalize_angle(angle)) <= self.front_scan_half_angle:
                if scan.range_min <= distance <= scan.range_max:
                    best = min(best, distance)
        with self._scan_lock:
            self._front_range = best
            self._last_scan_time = time.monotonic()

    def _relocalizing_callback(self, message: Bool) -> None:
        with self._relocalizing_lock:
            changed = self._relocalizing != bool(message.data)
            self._relocalizing = bool(message.data)
        if changed:
            state = "paused" if message.data else "resumed"
            self.get_logger().info(f"Navigation {state} for crest relocalization")

    def _wait_for_relocalization(self, goal_handle) -> bool:
        reported = False
        while rclpy.ok():
            if self._should_cancel(goal_handle):
                return False
            with self._relocalizing_lock:
                active = self._relocalizing
            if not active:
                return True
            self._publish_stop()
            if not reported:
                self.get_logger().info("Holding zero velocity at ramp crest")
                reported = True
            time.sleep(0.05)
        return False

    def _pose(self):
        try:
            transform = self._tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
        except TransformException as error:
            self.get_logger().warn(
                f"Waiting for {self.map_frame}->{self.base_frame}: {error}",
                throttle_duration_sec=2.0,
            )
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return translation.x, translation.y, yaw_from_quaternion(rotation)

    def _publish_stop(self) -> None:
        with self._command_lock:
            self._last_command_time = time.monotonic()
            self._cmd_pub.publish(Twist())

    def _publish_command(self, linear: float = 0.0, angular: float = 0.0):
        command = Twist()
        command.linear.x = float(linear)
        command.angular.z = float(angular)
        with self._command_lock:
            self._last_command_time = time.monotonic()
            self._cmd_pub.publish(command)

    def _command_watchdog_callback(self) -> None:
        """Continuously overwrite stale Simulink requests with a zero command."""
        with self._command_lock:
            command_age = time.monotonic() - self._last_command_time
            if command_age >= self.command_watchdog_timeout:
                self._cmd_pub.publish(Twist())

    def _pose_message(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation = quaternion_from_yaw(yaw)
        return pose

    def _publish_feedback(
        self, goal_handle, pose, start_time, distance_remaining: float
    ) -> None:
        feedback = NavigateToPose.Feedback()
        feedback.current_pose = self._pose_message(*pose)
        elapsed = self.get_clock().now() - start_time
        feedback.navigation_time = elapsed.to_msg()
        # A lidar-controlled junction approach may deliberately pass the
        # nominal map x while seeking the physical front-wall clearance.
        # Duration fields are unsigned, so never encode that map overshoot as
        # a negative nanosecond value.
        safe_remaining = max(0.0, float(distance_remaining))
        estimate_seconds = safe_remaining / max(self.straight_speed, 0.001)
        estimate_sec = int(math.floor(estimate_seconds))
        estimate_nanosec = int(
            round((estimate_seconds - estimate_sec) * 1.0e9)
        )
        if estimate_nanosec >= 1_000_000_000:
            estimate_sec += 1
            estimate_nanosec = 0
        feedback.estimated_time_remaining.sec = estimate_sec
        feedback.estimated_time_remaining.nanosec = estimate_nanosec
        feedback.number_of_recoveries = 0
        feedback.distance_remaining = safe_remaining
        goal_handle.publish_feedback(feedback)

    def _publish_route(self, start, target_x: float, target_y: float, branch: int):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        start_x, start_y, _ = start
        if branch == 0:
            path.poses = [
                self._pose_message(start_x, start_y, 0.0),
                self._pose_message(target_x, self.main_center_y, 0.0),
            ]
        else:
            branch_yaw = math.copysign(math.pi / 2.0, branch)
            path.poses = [
                self._pose_message(start_x, start_y, 0.0),
                self._pose_message(self.junction_x, self.main_center_y, 0.0),
                self._pose_message(
                    self.junction_x, self.main_center_y, branch_yaw
                ),
                self._pose_message(self.junction_x, target_y, branch_yaw),
            ]
        self._path_pub.publish(path)

    def _should_cancel(self, goal_handle) -> bool:
        if goal_handle.is_cancel_requested:
            self._publish_stop()
            goal_handle.canceled()
            return True
        return False

    def _drive_straight(
        self,
        goal_handle,
        axis: str,
        target: float,
        center: float,
        direction: float,
        desired_yaw: float,
        start_time,
        junction_approach: bool = False,
    ) -> bool:
        phase_start = time.monotonic()
        while rclpy.ok():
            if self._should_cancel(goal_handle):
                return False
            if not self._wait_for_relocalization(goal_handle):
                return False
            pose = self._pose()
            if pose is None:
                self._publish_stop()
                time.sleep(0.05)
                continue
            x, y, yaw = pose
            coordinate = x if axis == "x" else y
            cross_track = y - center if axis == "x" else x - center
            remaining = direction * (target - coordinate)
            self._publish_feedback(goal_handle, pose, start_time, remaining)

            with self._scan_lock:
                front_range = self._front_range
                last_scan_time = self._last_scan_time
            scan_is_fresh = (
                last_scan_time is not None
                and time.monotonic() - last_scan_time <= self.scan_timeout
            )
            if not scan_is_fresh:
                self.get_logger().error(
                    "STRAIGHT stopped: no fresh /scan data; lidar safety is "
                    "fail-closed"
                )
                self._publish_stop()
                return False
            if junction_approach:
                in_detection_window = (
                    coordinate >= target - self.junction_detection_window
                )
                if in_detection_window and math.isfinite(front_range):
                    if front_range < self.junction_front_emergency_range:
                        self.get_logger().error(
                            "JUNCTION emergency stop: front wall at "
                            f"{front_range:.3f} m"
                        )
                        self._publish_stop()
                        return False
                    if front_range <= self.junction_front_stop_range:
                        self._publish_stop()
                        # The lidar clearance is the physical authority for
                        # the turn point.  Preserve its localized x as the
                        # second-segment centre instead of jumping back to the
                        # nominal map value after the spin.
                        self._detected_junction_x = float(x)
                        self.get_logger().info(
                            "Junction center reached from lidar: front wall "
                            f"{front_range:.3f} m, map x={x:.3f}"
                        )
                        time.sleep(0.4)
                        return True
            elif remaining <= self.position_tolerance:
                self._publish_stop()
                time.sleep(0.3)
                return True

            yaw_error = normalize_angle(desired_yaw - yaw)
            if abs(yaw_error) > self.max_straight_yaw_error:
                self.get_logger().error(
                    f"STRAIGHT stopped: yaw error {yaw_error:.3f} rad exceeds "
                    f"{self.max_straight_yaw_error:.3f}"
                )
                self._publish_stop()
                return False
            if abs(cross_track) > self.max_cross_track_error:
                self.get_logger().error(
                    f"STRAIGHT stopped: cross-track error {cross_track:.3f} m"
                )
                self._publish_stop()
                return False
            if front_range < self.front_stop_distance:
                self.get_logger().error(
                    f"STRAIGHT stopped: obstacle at {front_range:.3f} m"
                )
                self._publish_stop()
                return False
            if time.monotonic() - phase_start > self.motion_timeout:
                self.get_logger().error("STRAIGHT phase timed out")
                self._publish_stop()
                return False

            section_speed = (
                self.high_section_speed
                if x >= self.high_section_start_x
                else self.straight_speed
            )
            speed = min(
                section_speed,
                max(
                    self.straight_min_speed,
                    self.straight_slowdown_gain * remaining,
                ),
            )
            if junction_approach and in_detection_window and math.isfinite(
                front_range
            ):
                # Brake using physical clearance instead of longitudinal map
                # pose, which is weakly observable in the featureless stem.
                clearance_error = (
                    front_range - self.junction_front_stop_range
                )
                speed = min(
                    speed,
                    max(
                        self.junction_approach_min_speed,
                        self.junction_approach_gain * clearance_error,
                    ),
                )
            # Deliberately no angular command in a narrow straight segment.
            self._publish_command(linear=speed)
            time.sleep(0.05)
        return False

    def _turn_in_place(self, goal_handle, desired_yaw: float, start_time) -> bool:
        phase_start = time.monotonic()
        while rclpy.ok():
            if self._should_cancel(goal_handle):
                return False
            if not self._wait_for_relocalization(goal_handle):
                return False
            pose = self._pose()
            if pose is None:
                self._publish_stop()
                time.sleep(0.05)
                continue
            yaw_error = normalize_angle(desired_yaw - pose[2])
            self._publish_feedback(
                goal_handle,
                pose,
                start_time,
                abs(yaw_error) * 0.5,
            )
            if abs(yaw_error) <= self.yaw_tolerance:
                self._publish_stop()
                time.sleep(0.4)
                return True
            if time.monotonic() - phase_start > self.motion_timeout:
                self.get_logger().error("TURN_IN_PLACE phase timed out")
                self._publish_stop()
                return False
            magnitude = min(
                self.turn_speed,
                max(self.turn_min_speed, self.turn_slowdown_gain * abs(yaw_error)),
            )
            self._publish_command(angular=math.copysign(magnitude, yaw_error))
            time.sleep(0.05)
        return False

    def _abort(self, goal_handle):
        self._publish_stop()
        self._finish_distance_measurement("ABORTED")
        if goal_handle.is_active:
            goal_handle.abort()
        return NavigateToPose.Result()

    def _execute(self, goal_handle):
        start_time = self.get_clock().now()
        pose = None
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and pose is None and time.monotonic() < deadline:
            pose = self._pose()
            time.sleep(0.05)
        if pose is None:
            self.get_logger().error("No localized map pose; rejecting navigation")
            return self._abort(goal_handle)

        goal = goal_handle.request.pose.pose.position
        branch = 0
        target_x = min(float(goal.x), self.junction_x)
        target_y = self.main_center_y
        if goal.y > self.branch_threshold_y:
            branch = 1
            target_x = self.junction_x
            target_y = min(float(goal.y), self.upper_safe_y)
        elif goal.y < -self.branch_threshold_y:
            branch = -1
            target_x = self.junction_x
            target_y = max(float(goal.y), self.lower_safe_y)

        if abs(pose[1] - self.main_center_y) > self.branch_threshold_y:
            self.get_logger().error(
                "First version only supports goals starting on the main stem"
            )
            return self._abort(goal_handle)
        if target_x < pose[0] - self.position_tolerance:
            self.get_logger().error("Reverse travel on the main stem is disabled")
            return self._abort(goal_handle)

        self._publish_route(pose, target_x, target_y, branch)
        self._reset_distance_measurement()
        self.get_logger().info(
            f"Route accepted: target=({goal.x:.3f}, {goal.y:.3f}), "
            f"snapped=({target_x:.3f}, {target_y:.3f}), branch={branch}"
        )

        main_target = self.junction_x if branch else target_x
        if not self._drive_straight(
            goal_handle,
            "x",
            main_target,
            self.main_center_y,
            1.0,
            0.0,
            start_time,
            junction_approach=bool(branch),
        ):
            return self._abort(goal_handle)

        if branch:
            self._set_distance_phase("TURNING")
            branch_center_x = self._detected_junction_x
            self.get_logger().info(
                "Using detected branch centre x="
                f"{branch_center_x:.3f} for second segment"
            )
            branch_yaw = math.copysign(math.pi / 2.0, branch)
            compensated_turn_yaw = branch_yaw + math.copysign(
                self.turn_yaw_compensation, branch
            )
            self.get_logger().info(
                "Applying in-place turn compensation: nominal="
                f"{math.degrees(branch_yaw):.1f} deg, commanded="
                f"{math.degrees(compensated_turn_yaw):.1f} deg"
            )
            if not self._turn_in_place(
                goal_handle, compensated_turn_yaw, start_time
            ):
                return self._abort(goal_handle)
            self._set_distance_phase("SEGMENT_2")
            if not self._drive_straight(
                goal_handle,
                "y",
                target_y,
                branch_center_x,
                float(branch),
                branch_yaw,
                start_time,
            ):
                return self._abort(goal_handle)

        self._publish_stop()
        self._finish_distance_measurement("SUCCEEDED")
        goal_handle.succeed()
        self.get_logger().info("Constrained navigation goal succeeded")
        return NavigateToPose.Result()

    def destroy_node(self):
        if rclpy.ok():
            self._publish_stop()
        self._action_server.destroy()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PipeConstrainedNavigator()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
