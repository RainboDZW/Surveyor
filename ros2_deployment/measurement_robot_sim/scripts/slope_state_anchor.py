#!/usr/bin/env python3
"""IMU ramp-state machine and one-shot crest anchor for EKF mapping."""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, UInt8


LEVEL_BEFORE = 0
ENTERING_RAMP = 1
ON_RAMP = 2
LEAVING_RAMP = 3
LEVEL_AFTER = 4

STATE_NAMES = {
    LEVEL_BEFORE: "level_before",
    ENTERING_RAMP: "entering_ramp",
    ON_RAMP: "on_ramp",
    LEAVING_RAMP: "leaving_ramp",
    LEVEL_AFTER: "level_after",
}


def pitch_from_quaternion(q):
    value = 2.0 * (q.w * q.y - q.z * q.x)
    return math.asin(max(-1.0, min(1.0, value)))


class SlopeStateAnchor(Node):
    def __init__(self):
        super().__init__("slope_state_anchor")
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("anchor_topic", "/slope/anchor_pose")
        self.declare_parameter("anchor_frame", "odom")
        self.declare_parameter("anchor_x", 17.23)
        self.declare_parameter("anchor_y", 0.0)
        self.declare_parameter("anchor_yaw", 0.0)
        self.declare_parameter("anchor_xy_stddev", 0.04)
        self.declare_parameter("anchor_yaw_stddev", 0.035)
        self.declare_parameter("enable_anchor", True)
        self.declare_parameter("enter_pitch", 0.20)
        self.declare_parameter("ramp_pitch_min", 0.55)
        self.declare_parameter("leave_pitch", 0.42)
        self.declare_parameter("level_pitch", 0.12)
        self.declare_parameter("max_level_pitch_rate", 0.18)
        self.declare_parameter("stable_duration", 0.30)
        self.declare_parameter("rollback_duration", 0.30)

        self.anchor_frame = str(self.get_parameter("anchor_frame").value)
        self.anchor_x = float(self.get_parameter("anchor_x").value)
        self.anchor_y = float(self.get_parameter("anchor_y").value)
        self.anchor_yaw = float(self.get_parameter("anchor_yaw").value)
        self.anchor_xy_stddev = float(
            self.get_parameter("anchor_xy_stddev").value
        )
        self.anchor_yaw_stddev = float(
            self.get_parameter("anchor_yaw_stddev").value
        )
        self.enable_anchor = bool(self.get_parameter("enable_anchor").value)
        self.enter_pitch = float(self.get_parameter("enter_pitch").value)
        self.ramp_pitch_min = float(self.get_parameter("ramp_pitch_min").value)
        self.leave_pitch = float(self.get_parameter("leave_pitch").value)
        self.level_pitch = float(self.get_parameter("level_pitch").value)
        self.max_level_pitch_rate = float(
            self.get_parameter("max_level_pitch_rate").value
        )
        self.stable_duration = float(
            self.get_parameter("stable_duration").value
        )
        self.rollback_duration = float(
            self.get_parameter("rollback_duration").value
        )

        self.state = LEVEL_BEFORE
        self.candidate_since = None
        self.rollback_candidate_since = None
        self.anchor_sent = False
        self.state_pub = self.create_publisher(UInt8, "/slope/state", 10)
        self.exit_pub = self.create_publisher(Bool, "/slope/exit_event", 10)
        self.rollback_pub = self.create_publisher(Bool, "/slope/rollback_event", 10)
        anchor_topic = str(self.get_parameter("anchor_topic").value)
        self.anchor_pub = self.create_publisher(
            PoseWithCovarianceStamped, anchor_topic, 10
        )
        imu_topic = str(self.get_parameter("imu_topic").value)
        self.create_subscription(Imu, imu_topic, self.on_imu, 50)
        self.publish_state()
        self.get_logger().info(
            "Ramp states enabled; crest anchor "
            f"x={self.anchor_x:.3f}, y={self.anchor_y:.3f}, "
            f"yaw={self.anchor_yaw:.3f}, enabled={self.enable_anchor}"
        )

    def publish_state(self):
        message = UInt8()
        message.data = self.state
        self.state_pub.publish(message)

    def set_state(self, state):
        if state == self.state:
            return
        self.state = state
        self.candidate_since = None
        self.publish_state()
        self.get_logger().info(f"slope_state={STATE_NAMES[state]}")

    def stable_for(self, condition, now):
        if not condition:
            self.candidate_since = None
            return False
        if self.candidate_since is None:
            self.candidate_since = now
            return False
        elapsed = (now - self.candidate_since).nanoseconds * 1.0e-9
        return elapsed >= self.stable_duration

    def publish_anchor(self, stamp):
        event = Bool()
        event.data = True
        self.exit_pub.publish(event)
        if not self.enable_anchor or self.anchor_sent:
            return

        message = PoseWithCovarianceStamped()
        message.header.stamp = stamp
        message.header.frame_id = self.anchor_frame
        message.pose.pose.position.x = self.anchor_x
        message.pose.pose.position.y = self.anchor_y
        message.pose.pose.orientation.z = math.sin(0.5 * self.anchor_yaw)
        message.pose.pose.orientation.w = math.cos(0.5 * self.anchor_yaw)
        message.pose.covariance = [0.0] * 36
        for index in (0, 7, 14, 21, 28, 35):
            message.pose.covariance[index] = 1.0e6
        message.pose.covariance[0] = self.anchor_xy_stddev ** 2
        message.pose.covariance[7] = self.anchor_xy_stddev ** 2
        message.pose.covariance[35] = self.anchor_yaw_stddev ** 2
        self.anchor_pub.publish(message)
        self.anchor_sent = True
        self.get_logger().info("Published one-shot ramp-exit EKF anchor")

    def on_imu(self, message):
        pitch = abs(pitch_from_quaternion(message.orientation))
        pitch_rate = abs(float(message.angular_velocity.y))
        now = self.get_clock().now()

        if self.state == LEVEL_BEFORE:
            if self.stable_for(pitch >= self.enter_pitch, now):
                self.set_state(ENTERING_RAMP)
        elif self.state == ENTERING_RAMP:
            if self.stable_for(pitch >= self.ramp_pitch_min, now):
                self.set_state(ON_RAMP)
            elif pitch < 0.5 * self.enter_pitch:
                self.set_state(LEVEL_BEFORE)
        elif self.state == ON_RAMP:
            if self.stable_for(pitch <= self.leave_pitch, now):
                self.set_state(LEAVING_RAMP)
        elif self.state == LEAVING_RAMP:
            is_stable_level = (
                pitch <= self.level_pitch
                and pitch_rate <= self.max_level_pitch_rate
            )
            if self.stable_for(is_stable_level, now):
                self.set_state(LEVEL_AFTER)
                self.publish_anchor(message.header.stamp)
            elif pitch >= self.ramp_pitch_min:
                self.set_state(ON_RAMP)
        elif self.state == LEVEL_AFTER:
            # Re-entering a large pitch after the crest means that the robot
            # rolled back onto the ramp.  Keep the one-shot anchor one-shot,
            # but expose the unsafe state to the terrain/navigation layer.
            if pitch < self.enter_pitch:
                self.rollback_candidate_since = None
                return
            if self.rollback_candidate_since is None:
                self.rollback_candidate_since = now
                return
            rollback_elapsed = (
                now - self.rollback_candidate_since
            ).nanoseconds * 1.0e-9
            if rollback_elapsed >= self.rollback_duration:
                event = Bool()
                event.data = True
                self.rollback_pub.publish(event)
                self.rollback_candidate_since = None
                self.set_state(ON_RAMP)
                self.get_logger().warn("Ramp rollback detected after crest")


def main():
    rclpy.init()
    node = SlopeStateAnchor()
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
