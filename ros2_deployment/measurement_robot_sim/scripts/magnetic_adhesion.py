#!/usr/bin/env python3
"""Apply a derived chassis-normal adhesion force while the robot is on the ramp."""

import math

import rclpy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import ApplyLinkWrench
from rclpy.node import Node
from std_msgs.msg import Float64


ROBOT_MASS_KG = 0.753509
GRAVITY_MPS2 = 9.81
REFERENCE_SLOPE_RAD = math.pi / 4.0
ADHESION_FORCE_N = ROBOT_MASS_KG * GRAVITY_MPS2 * math.cos(REFERENCE_SLOPE_RAD)


def roll_pitch(q):
    roll = math.atan2(
        2.0 * (q.w * q.x + q.y * q.z),
        1.0 - 2.0 * (q.x * q.x + q.y * q.y),
    )
    pitch_term = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.asin(max(-1.0, min(1.0, pitch_term)))
    return roll, pitch


class MagneticAdhesion(Node):
    def __init__(self):
        super().__init__("measurement_robot_magnetic_adhesion")
        self.create_subscription(ModelStates, "/gazebo/model_states", self.on_models, 20)
        self.client = self.create_client(ApplyLinkWrench, "/apply_link_wrench")
        self.force_publisher = self.create_publisher(Float64, "/adhesion/force_n", 10)
        self.pose = None
        self.pending = None
        self.create_timer(0.10, self.on_timer)
        self.get_logger().info(
            f"Ramp adhesion force={ADHESION_FORCE_N:.6f} N "
            "(m*g*cos(45 deg), applied along base_link -Z)"
        )

    def on_models(self, message):
        try:
            index = message.name.index("measurement_robot")
        except ValueError:
            return
        self.pose = message.pose[index]

    def on_timer(self):
        force_message = Float64()
        if self.pose is None or not self.client.service_is_ready():
            self.force_publisher.publish(force_message)
            return
        if self.pending is not None and not self.pending.done():
            return

        roll, pitch = roll_pitch(self.pose.orientation)
        on_ramp = 1.50 <= self.pose.position.x <= 2.80
        upright = abs(roll) <= 0.60 and abs(pitch) <= 1.05
        if not (on_ramp and upright):
            self.force_publisher.publish(force_message)
            return

        request = ApplyLinkWrench.Request()
        request.link_name = "measurement_robot::base_link"
        request.reference_frame = "measurement_robot::base_link"
        request.wrench.force.z = -ADHESION_FORCE_N
        request.duration.nanosec = 150_000_000
        self.pending = self.client.call_async(request)
        force_message.data = ADHESION_FORCE_N
        self.force_publisher.publish(force_message)


def main():
    rclpy.init()
    node = MagneticAdhesion()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
