#!/usr/bin/env python3
"""Headless Gazebo regression for the 45-degree ramp, slip bumps, and 90-degree turn."""

import json
import math
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def pitch_from_quaternion(q):
    value = 2.0 * (q.w * q.y - q.z * q.x)
    return math.asin(max(-1.0, min(1.0, value)))


def angle_progress(current, initial):
    return math.atan2(math.sin(current - initial), math.cos(current - initial))


class CourseValidator(Node):
    def __init__(self):
        super().__init__("measurement_robot_course_validator")
        self.publisher = self.create_publisher(Twist, "/simulink/cmd_vel_actual", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.create_subscription(Imu, "/imu/data_raw", self.on_imu, 50)
        self.create_subscription(ModelStates, "/gazebo/model_states", self.on_models, 20)
        self.odom_pose = None
        self.world_pose = None
        self.max_abs_pitch = 0.0
        self.peak_pitch_x = None
        self.peak_pitch_y = None

    def on_odom(self, message):
        self.odom_pose = message.pose.pose

    def on_models(self, message):
        try:
            index = message.name.index("measurement_robot")
        except ValueError:
            return
        self.world_pose = message.pose[index]

    def on_imu(self, message):
        pitch = abs(pitch_from_quaternion(message.orientation))
        if pitch > self.max_abs_pitch:
            self.max_abs_pitch = pitch
            if self.world_pose is not None:
                self.peak_pitch_x = self.world_pose.position.x
                self.peak_pitch_y = self.world_pose.position.y

    def command_until(self, vx, wz, predicate, timeout):
        command = Twist()
        command.linear.x = vx
        command.angular.z = wz
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            self.publisher.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.world_pose is not None and predicate(self.world_pose):
                self.stop()
                return True
        self.stop()
        return False

    def turn_by(self, delta_yaw, required_progress, timeout):
        if self.world_pose is None:
            return False
        initial_yaw = yaw_from_quaternion(self.world_pose.orientation)
        deadline = time.monotonic() + timeout
        command = Twist()
        while rclpy.ok() and time.monotonic() < deadline:
            if self.world_pose is not None:
                progress = angle_progress(
                    yaw_from_quaternion(self.world_pose.orientation), initial_yaw
                )
                remaining = max(0.0, delta_yaw - progress)
                command.angular.z = max(0.04, min(0.25, 0.80 * remaining))
                if progress >= required_progress:
                    self.stop()
                    return True
            self.publisher.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.stop()
        return False

    def drive_until(self, vx, yaw_target, predicate, timeout, center_axis=None, center_value=None):
        command = Twist()
        command.linear.x = vx
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self.world_pose is not None:
                yaw_error = angle_progress(
                    yaw_from_quaternion(self.world_pose.orientation), yaw_target
                )
                center_error = 0.0
                if center_axis == "y":
                    center_error = self.world_pose.position.y - center_value
                elif center_axis == "x":
                    center_error = -(self.world_pose.position.x - center_value)
                command.angular.z = max(
                    -0.35, min(0.35, -0.50 * yaw_error - 1.00 * center_error)
                )
            self.publisher.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.world_pose is not None and predicate(self.world_pose):
                self.stop()
                return True
        self.stop()
        return False

    def stop(self):
        stop = Twist()
        for _ in range(20):
            self.publisher.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.02)


def main():
    rclpy.init()
    node = CourseValidator()
    wait_deadline = time.monotonic() + 10.0
    while (node.odom_pose is None or node.world_pose is None) and time.monotonic() < wait_deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.odom_pose is None or node.world_pose is None:
        raise RuntimeError("No synchronized /odom and /gazebo/model_states samples were received")

    settle_deadline = time.monotonic() + 3.0
    while time.monotonic() < settle_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.max_abs_pitch = 0.0
    node.peak_pitch_x = None
    node.peak_pitch_y = None

    start_x = node.world_pose.position.x
    start_y = node.world_pose.position.y
    start_yaw = yaw_from_quaternion(node.world_pose.orientation)

    reached_turn = node.drive_until(
        0.10,
        start_yaw,
        lambda pose: pose.position.x >= 4.43,
        timeout=90.0,
        center_axis="y",
        center_value=0.10,
    )
    ramp_passed = node.max_abs_pitch >= 0.55 and node.world_pose.position.x >= 2.90
    bumps_passed = node.world_pose is not None and node.world_pose.position.x >= 4.05

    turn_completed = False
    exit_reached = False
    if reached_turn:
        turn_completed = node.turn_by(
            delta_yaw=math.pi / 2.0,
            required_progress=1.45,
            timeout=35.0,
        )
        if turn_completed:
            turn_y = node.world_pose.position.y
            exit_yaw = yaw_from_quaternion(node.world_pose.orientation)
            exit_reached = node.drive_until(
                0.08,
                exit_yaw,
                lambda pose: pose.position.y >= turn_y + 0.30,
                timeout=15.0,
                center_axis="x",
                center_value=4.43,
            )
    pitch_stable = node.max_abs_pitch <= 1.05

    result = {
        "start": {"x": start_x, "y": start_y, "yaw": start_yaw},
        "final": {
            "x": node.world_pose.position.x,
            "y": node.world_pose.position.y,
            "z": node.world_pose.position.z,
            "yaw": yaw_from_quaternion(node.world_pose.orientation),
        },
        "max_abs_pitch_rad": node.max_abs_pitch,
        "peak_pitch_world": {"x": node.peak_pitch_x, "y": node.peak_pitch_y},
        "final_odom": {
            "x": node.odom_pose.position.x,
            "y": node.odom_pose.position.y,
            "yaw": yaw_from_quaternion(node.odom_pose.orientation),
        },
        "pitch_stable_below_60deg": pitch_stable,
        "reached_turn": reached_turn,
        "ramp_passed": ramp_passed,
        "slip_bumps_passed": bumps_passed,
        "turn_completed": turn_completed,
        "turn_exit_reached": exit_reached,
    }
    node.stop()
    node.destroy_node()
    rclpy.shutdown()
    print(json.dumps(result, ensure_ascii=False, indent=2))
    raise SystemExit(
        0
        if all((reached_turn, ramp_passed, bumps_passed, pitch_stable, turn_completed, exit_reached))
        else 1
    )


if __name__ == "__main__":
    main()
