#!/usr/bin/env python3
"""Apply chassis-normal adhesion while the robot approaches or occupies the ramp."""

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
        self.declare_parameter("link_name", "measurement_robot::base_footprint")
        self.declare_parameter("ramp_x_min", 1.35)
        self.declare_parameter("ramp_x_max", 2.95)
        self.declare_parameter("activation_pitch", 0.10)
        self.declare_parameter("max_roll", 0.90)
        self.declare_parameter("max_pitch", 1.15)
        self.link_name = str(self.get_parameter("link_name").value)
        self.ramp_x_min = float(self.get_parameter("ramp_x_min").value)
        self.ramp_x_max = float(self.get_parameter("ramp_x_max").value)
        self.activation_pitch = float(
            self.get_parameter("activation_pitch").value
        )
        self.max_roll = float(self.get_parameter("max_roll").value)
        self.max_pitch = float(self.get_parameter("max_pitch").value)
        self.create_subscription(ModelStates, "/gazebo/model_states", self.on_models, 20)
        self.client = self.create_client(ApplyLinkWrench, "/apply_link_wrench")
        self.force_publisher = self.create_publisher(Float64, "/adhesion/force_n", 10)
        self.pose = None
        self.pending = None
        self.active = False
        self.create_timer(0.10, self.on_timer)
        self.get_logger().info(
            f"Ramp adhesion force={ADHESION_FORCE_N:.6f} N "
            f"(m*g*cos(45 deg), applied along {self.link_name} -Z)"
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
            self.set_active(False)
            self.force_publisher.publish(force_message)
            return
        if self.pending is not None:
            if not self.pending.done():
                return
            try:
                response = self.pending.result()
                if not response.success:
                    self.get_logger().error(
                        f"Gazebo rejected adhesion wrench: {response.status_message}"
                    )
            except Exception as error:  # service transport/runtime failure
                self.get_logger().error(f"Adhesion service failed: {error}")
            self.pending = None

        roll, pitch = roll_pitch(self.pose.orientation)
        position_gate = self.ramp_x_min <= self.pose.position.x <= self.ramp_x_max
        pitch_gate = abs(pitch) >= self.activation_pitch
        on_ramp = position_gate or pitch_gate
        upright = abs(roll) <= self.max_roll and abs(pitch) <= self.max_pitch
        if not (on_ramp and upright):
            self.set_active(False)
            self.force_publisher.publish(force_message)
            return

        request = ApplyLinkWrench.Request()
        request.link_name = self.link_name
        request.reference_frame = self.link_name
        request.wrench.force.z = -ADHESION_FORCE_N
        request.duration.nanosec = 150_000_000
        self.pending = self.client.call_async(request)
        self.set_active(True)
        force_message.data = ADHESION_FORCE_N
        self.force_publisher.publish(force_message)

    def set_active(self, active):
        if active == self.active:
            return
        self.active = active
        state = "ON" if active else "OFF"
        self.get_logger().info(f"Ramp adhesion {state}")


def main():
    rclpy.init()
    node = MagneticAdhesion()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
