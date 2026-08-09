#!/usr/bin/env python3
"""Publish a bounded request; an optional fourth argument can bypass Simulink."""

import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


def main():
    vx = float(sys.argv[1]) if len(sys.argv) > 1 else 0.20
    wz = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    duration = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
    topic = sys.argv[4] if len(sys.argv) > 4 else "/cmd_vel_request"

    rclpy.init()
    node = Node("measurement_robot_test_motion")
    publisher = node.create_publisher(Twist, topic, 10)
    command = Twist()
    command.linear.x = vx
    command.angular.z = wz
    stop_at = time.monotonic() + duration
    while time.monotonic() < stop_at:
        publisher.publish(command)
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(0.05)

    command.linear.x = 0.0
    command.angular.z = 0.0
    for _ in range(10):
        publisher.publish(command)
        time.sleep(0.02)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
