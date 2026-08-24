#!/usr/bin/env python3
"""Gate 2D lidar scans while chassis pitch is transitioning onto/off a ramp."""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool


def roll_pitch_from_quaternion(quaternion):
    roll = math.atan2(
        2.0 * (quaternion.w * quaternion.x + quaternion.y * quaternion.z),
        1.0 - 2.0 * (quaternion.x * quaternion.x + quaternion.y * quaternion.y),
    )
    value = 2.0 * (
        quaternion.w * quaternion.y - quaternion.z * quaternion.x
    )
    pitch = math.asin(max(-1.0, min(1.0, value)))
    return roll, pitch


class SlopeScanFilter(Node):
    def __init__(self):
        super().__init__("slope_scan_filter")
        self.declare_parameter("input_scan_topic", "/scan")
        self.declare_parameter("output_scan_topic", "/mapping/scan")
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("level_pitch_tolerance", 0.14)
        self.declare_parameter("ramp_pitch", math.pi / 4.0)
        self.declare_parameter("ramp_pitch_tolerance", 0.14)
        self.declare_parameter("max_pitch_rate", 0.15)
        self.declare_parameter("max_roll", 0.25)
        self.declare_parameter("stable_duration", 0.35)
        self.declare_parameter("allow_stable_ramp_scans", False)

        self.level_pitch_tolerance = float(
            self.get_parameter("level_pitch_tolerance").value
        )
        self.ramp_pitch = float(self.get_parameter("ramp_pitch").value)
        self.ramp_pitch_tolerance = float(
            self.get_parameter("ramp_pitch_tolerance").value
        )
        self.max_pitch_rate = float(self.get_parameter("max_pitch_rate").value)
        self.max_roll = float(self.get_parameter("max_roll").value)
        self.stable_duration = float(self.get_parameter("stable_duration").value)
        self.allow_stable_ramp_scans = bool(
            self.get_parameter("allow_stable_ramp_scans").value
        )

        input_scan = str(self.get_parameter("input_scan_topic").value)
        output_scan = str(self.get_parameter("output_scan_topic").value)
        imu_topic = str(self.get_parameter("imu_topic").value)

        self.roll = 0.0
        self.pitch = 0.0
        self.pitch_rate = 0.0
        self.have_imu = False
        self.candidate = "waiting_for_imu"
        self.stable_since = None
        self.scan_allowed = False
        self.last_reported_state = None

        self.scan_pub = self.create_publisher(LaserScan, output_scan, 10)
        self.valid_pub = self.create_publisher(Bool, "/mapping/scan_valid", 10)
        self.create_subscription(Imu, imu_topic, self.on_imu, 50)
        self.create_subscription(LaserScan, input_scan, self.on_scan, 10)
        self.get_logger().info(
            "2D slope scan gate: level scans map normally; invalid scans are "
            "dropped; stable ramp scans allowed="
            f"{self.allow_stable_ramp_scans}"
        )

    def classify(self):
        if not self.have_imu:
            return "waiting_for_imu"
        if abs(self.roll) > self.max_roll:
            return "not_upright"
        absolute_pitch = abs(self.pitch)
        if abs(self.pitch_rate) > self.max_pitch_rate:
            return "transition"
        if absolute_pitch <= self.level_pitch_tolerance:
            return "level"
        if abs(absolute_pitch - self.ramp_pitch) <= self.ramp_pitch_tolerance:
            return "ramp"
        return "transition"

    def on_imu(self, message):
        self.roll, self.pitch = roll_pitch_from_quaternion(message.orientation)
        self.pitch_rate = float(message.angular_velocity.y)
        self.have_imu = True
        candidate = self.classify()
        now = self.get_clock().now()

        if candidate != self.candidate:
            self.candidate = candidate
            self.stable_since = now
            self.scan_allowed = False
        elif candidate in ("level", "ramp"):
            if self.stable_since is None:
                self.stable_since = now
            elapsed = (now - self.stable_since).nanoseconds * 1.0e-9
            self.scan_allowed = elapsed >= self.stable_duration
        else:
            self.scan_allowed = False
            self.stable_since = now

        reported_state = candidate if self.scan_allowed else "blocked"
        if reported_state != self.last_reported_state:
            self.get_logger().info(
                f"{reported_state} mode={candidate} roll={self.roll:.3f} rad "
                f"pitch={self.pitch:.3f} rad "
                f"pitch_rate={self.pitch_rate:.3f} rad/s"
            )
            self.last_reported_state = reported_state

    def on_scan(self, message):
        mapping_allowed = self.scan_allowed and (
            self.candidate == "level"
            or (self.candidate == "ramp" and self.allow_stable_ramp_scans)
        )
        valid = Bool()
        valid.data = mapping_allowed
        self.valid_pub.publish(valid)
        if mapping_allowed:
            self.scan_pub.publish(message)


def main():
    rclpy.init()
    node = SlopeScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
