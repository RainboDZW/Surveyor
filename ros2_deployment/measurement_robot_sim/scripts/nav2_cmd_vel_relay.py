#!/usr/bin/env python3
"""Relay Nav2's smoothed velocity to the Simulink request interface."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Nav2CmdVelRelay(Node):
    def __init__(self):
        super().__init__("nav2_cmd_vel_relay")
        self.declare_parameter("input_topic", "/cmd_vel")
        self.declare_parameter("output_topic", "/cmd_vel_request")
        self.declare_parameter("straight_only", False)
        self.declare_parameter("forward_only", True)
        self.declare_parameter("max_linear_speed", 0.08)
        self.declare_parameter("max_angular_speed", 0.35)
        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.straight_only = bool(self.get_parameter("straight_only").value)
        self.forward_only = bool(self.get_parameter("forward_only").value)
        self.max_linear_speed = float(
            self.get_parameter("max_linear_speed").value
        )
        self.max_angular_speed = float(
            self.get_parameter("max_angular_speed").value
        )
        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.subscription = self.create_subscription(
            Twist, input_topic, self._relay, 10
        )
        self.get_logger().info(
            f"Relaying {input_topic} -> {output_topic}; "
            f"straight_only={self.straight_only}, "
            f"max_linear={self.max_linear_speed:.3f} m/s, "
            f"max_angular={self.max_angular_speed:.3f} rad/s"
        )

    def _relay(self, message: Twist) -> None:
        output = Twist()
        lower_linear = 0.0 if self.forward_only else -self.max_linear_speed
        output.linear.x = max(
            lower_linear, min(message.linear.x, self.max_linear_speed)
        )
        if not self.straight_only:
            output.angular.z = max(
                -self.max_angular_speed,
                min(message.angular.z, self.max_angular_speed),
            )
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = Nav2CmdVelRelay()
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
