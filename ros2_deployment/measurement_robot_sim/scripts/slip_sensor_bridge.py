#!/usr/bin/env python3
"""Publish a fixed-order encoder/IMU/magnetometer vector for Simulink."""

import math

import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, MagneticField
from std_msgs.msg import Bool, Float64MultiArray


WHEEL_NAMES = (
    "left_front_wheel_joint",
    "left_rear_wheel_joint",
    "right_front_wheel_joint",
    "right_rear_wheel_joint",
)


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class SlipSensorBridge(Node):
    def __init__(self):
        super().__init__("slip_sensor_bridge")
        self.wheels = {name: 0.0 for name in WHEEL_NAMES}
        self.imu = Imu()
        self.odom = Odometry()
        self.have_joint = False
        self.have_imu = False
        self.have_odom = False
        self.reference_vx = 0.0
        self.reference_wz = 0.0
        self.reference_valid = False
        self.declare_parameter("world_x_offset", -14.5)
        self.world_x_offset = float(self.get_parameter("world_x_offset").value)

        self.create_subscription(JointState, "/joint_states", self.on_joint, 20)
        self.create_subscription(Imu, "/imu/data_raw", self.on_imu, 50)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.create_subscription(
            TwistWithCovarianceStamped, "/slip/reference_velocity", self.on_reference, 20
        )
        self.create_subscription(Bool, "/slip/reference_velocity_valid", self.on_reference_valid, 20)
        self.vector_pub = self.create_publisher(Float64MultiArray, "/slip/sensor_vector", 20)
        self.mag_pub = self.create_publisher(MagneticField, "/imu/mag", 20)
        self.truth_pub = self.create_publisher(Bool, "/slip/ground_truth", 20)
        self.create_timer(0.01, self.publish_vector)
        self.get_logger().info("Slip sensor bridge publishes 23 fixed-order values at 100 Hz")

    def on_joint(self, msg):
        for index, name in enumerate(msg.name):
            if name in self.wheels and index < len(msg.velocity):
                self.wheels[name] = float(msg.velocity[index])
        self.have_joint = all(name in msg.name for name in WHEEL_NAMES)

    def on_imu(self, msg):
        self.imu = msg
        self.have_imu = True

    def on_odom(self, msg):
        self.odom = msg
        self.have_odom = True

    def on_reference(self, msg):
        self.reference_vx = float(msg.twist.twist.linear.x)
        self.reference_wz = float(msg.twist.twist.angular.z)

    def on_reference_valid(self, msg):
        self.reference_valid = bool(msg.data)

    def simulated_magnetic_field(self, yaw, x_position):
        # Nominal local field in ENU world coordinates [tesla].
        bx_world, by_world, bz_world = 22.0e-6, 4.0e-6, -42.0e-6
        c, s = math.cos(yaw), math.sin(yaw)
        bx = c * bx_world + s * by_world
        by = -s * bx_world + c * by_world
        bz = bz_world

        # Steel/high-current disturbance deliberately overlaps the elevated section.
        # The Simulink magnitude/innovation gate must reject this measurement.
        if x_position > 3.0:
            bx += 38.0e-6 * math.sin(2.7 * x_position)
            by -= 30.0e-6
            bz += 24.0e-6
        return bx, by, bz

    def simulated_encoder_slip(self, world_x_position):
        """Return four encoder gains; Gazebo body/IMU motion remains untouched."""
        gains = [1.0, 1.0, 1.0, 1.0]
        in_slip_zone = 3.20 <= world_x_position <= 4.28

        # Artificial encoder-slip injection is disabled. Keep the original
        # deterministic gains below for repeatable algorithm stress tests.
        # if in_slip_zone:
        #     gains = [1.35, 1.35, 1.35, 1.35]
        #     # Left and right staggered roadblocks create distinguishable side residuals.
        #     if 3.28 <= world_x_position <= 3.48:
        #         gains[0] = gains[1] = 1.80
        #     if 3.70 <= world_x_position <= 3.90:
        #         gains[2] = gains[3] = 1.80
        return gains, in_slip_zone

    def publish_vector(self):
        if not (self.have_joint and self.have_imu and self.have_odom):
            return

        q = self.imu.orientation
        yaw = yaw_from_quaternion(self.odom.pose.pose.orientation)
        x_position = float(self.odom.pose.pose.position.x)
        world_x_position = x_position + self.world_x_offset
        y_position = float(self.odom.pose.pose.position.y)
        mx, my, mz = self.simulated_magnetic_field(yaw, world_x_position)
        encoder_gains, in_slip_zone = self.simulated_encoder_slip(world_x_position)

        mag = MagneticField()
        mag.header = self.imu.header
        mag.header.frame_id = "imu_link"
        mag.magnetic_field.x = mx
        mag.magnetic_field.y = my
        mag.magnetic_field.z = mz
        mag.magnetic_field_covariance[0] = (1.5e-6) ** 2
        mag.magnetic_field_covariance[4] = (1.5e-6) ** 2
        mag.magnetic_field_covariance[8] = (2.0e-6) ** 2
        self.mag_pub.publish(mag)

        values = [self.wheels[name] * encoder_gains[index] for index, name in enumerate(WHEEL_NAMES)]
        values.extend((
            float(self.imu.linear_acceleration.x),
            float(self.imu.linear_acceleration.y),
            float(self.imu.linear_acceleration.z),
            float(self.imu.angular_velocity.x),
            float(self.imu.angular_velocity.y),
            float(self.imu.angular_velocity.z),
            float(q.x), float(q.y), float(q.z), float(q.w),
            mx, my, mz,
            x_position, y_position, yaw,
            self.reference_vx, self.reference_wz, float(self.reference_valid),
        ))
        message = Float64MultiArray()
        message.data = values
        self.vector_pub.publish(message)
        truth = Bool()
        truth.data = in_slip_zone
        self.truth_pub.publish(truth)


def main(args=None):
    rclpy.init(args=args)
    node = SlipSensorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
