#!/usr/bin/env python3
"""Relocalize AMCL at the known ramp crest without resetting local odometry."""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import Bool


class CrestAmclRelocalizer(Node):
    def __init__(self):
        super().__init__("crest_amcl_relocalizer")
        self.declare_parameter("exit_event_topic", "/slope/exit_event")
        self.declare_parameter("initialpose_topic", "/initialpose")
        self.declare_parameter("status_topic", "/slope/relocalizing")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("crest_x", 17.23)
        self.declare_parameter("crest_y", 0.0)
        self.declare_parameter("crest_yaw", 0.0)
        self.declare_parameter("xy_stddev", 0.08)
        self.declare_parameter("yaw_stddev", 0.06)
        self.declare_parameter("settle_before", 0.60)
        self.declare_parameter("settle_after", 1.20)
        self.declare_parameter("publish_count", 3)
        self.declare_parameter("publish_interval", 0.20)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.crest_x = float(self.get_parameter("crest_x").value)
        self.crest_y = float(self.get_parameter("crest_y").value)
        self.crest_yaw = float(self.get_parameter("crest_yaw").value)
        self.xy_stddev = float(self.get_parameter("xy_stddev").value)
        self.yaw_stddev = float(self.get_parameter("yaw_stddev").value)
        self.settle_before = float(self.get_parameter("settle_before").value)
        self.settle_after = float(self.get_parameter("settle_after").value)
        self.publish_count = int(self.get_parameter("publish_count").value)
        self.publish_interval = float(
            self.get_parameter("publish_interval").value
        )

        initialpose_topic = str(self.get_parameter("initialpose_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)
        event_topic = str(self.get_parameter("exit_event_topic").value)
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, initialpose_topic, 10
        )
        self.status_pub = self.create_publisher(Bool, status_topic, 10)
        self.create_subscription(Bool, event_topic, self.on_exit_event, 10)

        self.active = False
        self.completed = False
        self.phase = "idle"
        self.phase_started = self.get_clock().now()
        self.sent_count = 0
        self.timer = self.create_timer(0.05, self.on_timer)
        self.publish_status(False)
        self.get_logger().info(
            "Crest AMCL anchor ready at map pose "
            f"({self.crest_x:.3f}, {self.crest_y:.3f}, "
            f"{self.crest_yaw:.3f})"
        )

    def publish_status(self, active: bool):
        message = Bool()
        message.data = active
        self.status_pub.publish(message)

    def on_exit_event(self, message: Bool):
        if not message.data or self.active or self.completed:
            return
        self.active = True
        self.phase = "settle_before"
        self.phase_started = self.get_clock().now()
        self.sent_count = 0
        self.publish_status(True)
        self.get_logger().info(
            "Ramp exit confirmed: pausing motion before AMCL relocalization"
        )

    def publish_initial_pose(self):
        message = PoseWithCovarianceStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.pose.pose.position.x = self.crest_x
        message.pose.pose.position.y = self.crest_y
        message.pose.pose.orientation.z = math.sin(0.5 * self.crest_yaw)
        message.pose.pose.orientation.w = math.cos(0.5 * self.crest_yaw)
        message.pose.covariance = [0.0] * 36
        for index in (0, 7, 14, 21, 28, 35):
            message.pose.covariance[index] = 1.0e6
        message.pose.covariance[0] = self.xy_stddev ** 2
        message.pose.covariance[7] = self.xy_stddev ** 2
        message.pose.covariance[35] = self.yaw_stddev ** 2
        self.pose_pub.publish(message)
        self.sent_count += 1
        self.get_logger().info(
            f"Published crest /initialpose ({self.sent_count}/"
            f"{self.publish_count})"
        )

    def elapsed(self):
        return (self.get_clock().now() - self.phase_started).nanoseconds * 1.0e-9

    def on_timer(self):
        if not self.active:
            return
        if self.phase == "settle_before":
            if self.elapsed() >= self.settle_before:
                self.publish_initial_pose()
                self.phase = "publishing"
                self.phase_started = self.get_clock().now()
            return
        if self.phase == "publishing":
            if self.sent_count < self.publish_count:
                if self.elapsed() >= self.publish_interval:
                    self.publish_initial_pose()
                    self.phase_started = self.get_clock().now()
                return
            self.phase = "settle_after"
            self.phase_started = self.get_clock().now()
            return
        if self.phase == "settle_after" and self.elapsed() >= self.settle_after:
            self.active = False
            self.completed = True
            self.phase = "complete"
            self.publish_status(False)
            self.get_logger().info(
                "Crest AMCL relocalization complete; navigation released"
            )


def main(args=None):
    rclpy.init(args=args)
    node = CrestAmclRelocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
