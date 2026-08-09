#!/usr/bin/env python3
"""Log slip events, publish RViz markers, and inflate odometry covariance."""

import copy
import csv
import os

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray


class SlipEventLogger(Node):
    def __init__(self):
        super().__init__("slip_event_logger")
        self.state = 0
        self.previous_state = 0
        self.score = 0.0
        self.left_score = 0.0
        self.right_score = 0.0
        self.alpha = 1.0
        self.mag_valid = True
        self.event_count = 0
        self.markers = []
        self.latest_odom = None
        self.reference_vx = 0.0
        self.reference_wz = 0.0
        self.reference_valid = False
        self.request_vx = 0.0
        self.request_wz = 0.0
        self.safe_vx = 0.0
        self.safe_wz = 0.0
        self.actual_vx = 0.0
        self.actual_wz = 0.0
        self.log_path = os.path.expanduser("~/.ros/measurement_robot_slip_events.csv")
        self.trace_path = os.path.expanduser("~/.ros/measurement_robot_slip_trace.csv")
        self.adaptive_trace_path = os.path.expanduser(
            "~/.ros/measurement_robot_adaptive_compensation_trace.csv"
        )
        os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
        if not os.path.exists(self.log_path):
            with open(self.log_path, "w", newline="", encoding="utf-8") as stream:
                csv.writer(stream).writerow(
                    ("sec", "nanosec", "x", "y", "state", "score", "left_score", "right_score", "alpha", "mag_valid")
                )
        if not os.path.exists(self.trace_path):
            with open(self.trace_path, "w", newline="", encoding="utf-8") as stream:
                csv.writer(stream).writerow(
                    ("sec", "nanosec", "x", "y", "state", "score", "left_score", "right_score", "alpha", "mag_valid")
                )
        if not os.path.exists(self.adaptive_trace_path):
            with open(self.adaptive_trace_path, "w", newline="", encoding="utf-8") as stream:
                csv.writer(stream).writerow((
                    "sec", "nanosec", "x", "y", "state", "score", "alpha",
                    "reference_valid", "reference_vx", "reference_wz",
                    "request_vx", "request_wz", "safe_vx", "safe_wz",
                    "actual_vx", "actual_wz",
                ))

        self.create_subscription(Twist, "/slip/status", self.on_status, 20)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)
        self.create_subscription(
            TwistWithCovarianceStamped, "/slip/reference_velocity", self.on_reference, 20
        )
        self.create_subscription(
            Bool, "/slip/reference_velocity_valid", self.on_reference_valid, 20
        )
        self.create_subscription(Twist, "/cmd_vel_request", self.on_request, 20)
        self.create_subscription(Twist, "/cmd_vel_safe", self.on_safe, 20)
        self.create_subscription(Twist, "/simulink/cmd_vel_actual", self.on_actual, 20)
        self.marker_pub = self.create_publisher(MarkerArray, "/slip/markers", 10)
        self.event_pub = self.create_publisher(PoseStamped, "/slip/events", 10)
        self.adaptive_odom_pub = self.create_publisher(Odometry, "/wheel/odom_adaptive", 20)
        self.create_timer(0.10, self.record_trace)
        self.get_logger().info("Slip events are logged to " + self.log_path)

    def on_status(self, msg):
        self.previous_state = self.state
        self.state = int(round(msg.linear.x))
        self.score = float(msg.linear.y)
        self.alpha = float(msg.linear.z)
        self.left_score = float(msg.angular.x)
        self.right_score = float(msg.angular.y)
        self.mag_valid = msg.angular.z > 0.5
        if self.state >= 2 and self.previous_state < 2 and self.latest_odom is not None:
            self.record_event()

    def on_odom(self, msg):
        self.latest_odom = msg
        adaptive = copy.deepcopy(msg)
        covariance_scale = 1.0 if self.state == 0 else (10.0 if self.state == 1 else 100.0)
        for index in (0, 7, 35):
            base = adaptive.pose.covariance[index]
            adaptive.pose.covariance[index] = max(base, 1.0e-4) * covariance_scale
            base_twist = adaptive.twist.covariance[index]
            adaptive.twist.covariance[index] = max(base_twist, 1.0e-3) * covariance_scale
        self.adaptive_odom_pub.publish(adaptive)

    def on_reference(self, msg):
        self.reference_vx = float(msg.twist.twist.linear.x)
        self.reference_wz = float(msg.twist.twist.angular.z)

    def on_reference_valid(self, msg):
        self.reference_valid = bool(msg.data)

    def on_request(self, msg):
        self.request_vx = float(msg.linear.x)
        self.request_wz = float(msg.angular.z)

    def on_safe(self, msg):
        self.safe_vx = float(msg.linear.x)
        self.safe_wz = float(msg.angular.z)

    def on_actual(self, msg):
        self.actual_vx = float(msg.linear.x)
        self.actual_wz = float(msg.angular.z)

    def record_trace(self):
        if self.latest_odom is None:
            return
        stamp = self.get_clock().now().to_msg()
        position = self.latest_odom.pose.pose.position
        with open(self.trace_path, "a", newline="", encoding="utf-8") as stream:
            csv.writer(stream).writerow((
                stamp.sec, stamp.nanosec, position.x, position.y, self.state,
                self.score, self.left_score, self.right_score, self.alpha, int(self.mag_valid),
            ))
        with open(self.adaptive_trace_path, "a", newline="", encoding="utf-8") as stream:
            csv.writer(stream).writerow((
                stamp.sec, stamp.nanosec, position.x, position.y, self.state,
                self.score, self.alpha, int(self.reference_valid),
                self.reference_vx, self.reference_wz, self.request_vx, self.request_wz,
                self.safe_vx, self.safe_wz, self.actual_vx, self.actual_wz,
            ))

    def record_event(self):
        stamp = self.get_clock().now().to_msg()
        position = self.latest_odom.pose.pose.position
        with open(self.log_path, "a", newline="", encoding="utf-8") as stream:
            csv.writer(stream).writerow((
                stamp.sec, stamp.nanosec, position.x, position.y, self.state,
                self.score, self.left_score, self.right_score, self.alpha, int(self.mag_valid),
            ))

        event = PoseStamped()
        event.header = self.latest_odom.header
        event.pose = self.latest_odom.pose.pose
        self.event_pub.publish(event)

        marker = Marker()
        marker.header = self.latest_odom.header
        marker.ns = "slip_events"
        marker.id = self.event_count
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose = self.latest_odom.pose.pose
        marker.pose.position.z += 0.12
        marker.scale.x = marker.scale.y = marker.scale.z = 0.11
        marker.color.r = 1.0
        marker.color.g = 0.05
        marker.color.b = 0.02
        marker.color.a = 0.92
        self.event_count += 1
        self.markers.append(marker)
        self.marker_pub.publish(MarkerArray(markers=self.markers))
        self.get_logger().warn(
            f"Slip event {marker.id}: x={position.x:.3f}, y={position.y:.3f}, "
            f"score={self.score:.2f}, left={self.left_score:.2f}, right={self.right_score:.2f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = SlipEventLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
