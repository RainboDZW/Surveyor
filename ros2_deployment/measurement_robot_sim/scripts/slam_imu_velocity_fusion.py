#!/usr/bin/env python3
"""Fuse SLAM pose increments and IMU acceleration into an independent body velocity."""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


def stamp_seconds(stamp):
    return float(stamp.sec) + 1.0e-9 * float(stamp.nanosec)


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def pitch_from_quaternion(q):
    value = 2.0 * (q.w * q.y - q.z * q.x)
    return math.asin(max(-1.0, min(1.0, value)))


def positive_finite(value):
    return math.isfinite(value) and value > 0.0


class SlamImuVelocityFusion(Node):
    def __init__(self):
        super().__init__("slam_imu_velocity_fusion")
        self.declare_parameter("max_slam_age", 0.50)
        self.max_slam_age = float(self.get_parameter("max_slam_age").value)

        self.vx = 0.0
        self.vx_variance = math.inf
        self.wz = 0.0
        self.wz_variance = math.inf
        self.last_imu_time = None
        self.last_pose = None
        self.last_pose_time = None
        self.last_slam_update_time = None
        self.initialized = False

        self.create_subscription(Imu, "/imu/data_raw", self.on_imu, 100)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.on_pose, 20)
        self.velocity_pub = self.create_publisher(
            TwistWithCovarianceStamped, "/slip/reference_velocity", 20
        )
        self.valid_pub = self.create_publisher(Bool, "/slip/reference_velocity_valid", 20)
        self.create_timer(0.01, self.publish_estimate)
        self.get_logger().info(
            "Fusing /pose and /imu/data_raw; covariance-free SLAM samples are rejected"
        )

    def on_imu(self, msg):
        current_time = stamp_seconds(msg.header.stamp)
        gyro_variance = float(msg.angular_velocity_covariance[8])
        if positive_finite(gyro_variance):
            self.wz = float(msg.angular_velocity.z)
            self.wz_variance = gyro_variance

        if self.last_imu_time is None:
            self.last_imu_time = current_time
            return
        dt = current_time - self.last_imu_time
        self.last_imu_time = current_time
        if not (0.0 < dt <= 0.20) or not self.initialized:
            return

        accel_variance = float(msg.linear_acceleration_covariance[0])
        if not positive_finite(accel_variance):
            return
        pitch = pitch_from_quaternion(msg.orientation)
        longitudinal_acceleration = float(msg.linear_acceleration.x) + 9.81 * math.sin(pitch)
        self.vx += longitudinal_acceleration * dt
        self.vx_variance += accel_variance * dt * dt

    def on_pose(self, msg):
        current_time = stamp_seconds(msg.header.stamp)
        if self.last_pose is None:
            self.last_pose = msg
            self.last_pose_time = current_time
            return

        dt = current_time - self.last_pose_time
        if not (0.02 <= dt <= 2.0):
            self.last_pose = msg
            self.last_pose_time = current_time
            return

        previous = self.last_pose
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        previous_yaw = yaw_from_quaternion(previous.pose.pose.orientation)
        dx = float(msg.pose.pose.position.x - previous.pose.pose.position.x)
        dy = float(msg.pose.pose.position.y - previous.pose.pose.position.y)
        map_vx = dx / dt
        map_vy = dy / dt
        measured_vx = math.cos(yaw) * map_vx + math.sin(yaw) * map_vy
        measured_wz = math.atan2(math.sin(yaw - previous_yaw), math.cos(yaw - previous_yaw)) / dt

        c = math.cos(yaw)
        s = math.sin(yaw)
        covariance = msg.pose.covariance
        previous_covariance = previous.pose.covariance
        current_longitudinal_variance = (
            c * c * covariance[0] + 2.0 * c * s * covariance[1] + s * s * covariance[7]
        )
        previous_longitudinal_variance = (
            c * c * previous_covariance[0]
            + 2.0 * c * s * previous_covariance[1]
            + s * s * previous_covariance[7]
        )
        velocity_variance = (
            current_longitudinal_variance + previous_longitudinal_variance
        ) / (dt * dt)

        if positive_finite(velocity_variance):
            # SLAM is the drift-free correction. Between pose updates the IMU
            # predicts velocity; every valid pose increment resets accumulated
            # accelerometer drift without an invented tuning gain/process noise.
            self.vx = measured_vx
            self.vx_variance = velocity_variance
            self.initialized = True
            self.last_slam_update_time = current_time

        yaw_variance = (float(covariance[35]) + float(previous_covariance[35])) / (dt * dt)
        if positive_finite(yaw_variance):
            if positive_finite(self.wz_variance):
                gain = self.wz_variance / (self.wz_variance + yaw_variance)
                self.wz += gain * (measured_wz - self.wz)
                self.wz_variance = (1.0 - gain) * self.wz_variance
            else:
                self.wz = measured_wz
                self.wz_variance = yaw_variance

        self.last_pose = msg
        self.last_pose_time = current_time

    def publish_estimate(self):
        now = self.get_clock().now().nanoseconds * 1.0e-9
        valid = (
            self.initialized
            and self.last_slam_update_time is not None
            and 0.0 <= now - self.last_slam_update_time <= self.max_slam_age
            and positive_finite(self.vx_variance)
        )
        output = TwistWithCovarianceStamped()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = "base_footprint"
        output.twist.twist.linear.x = self.vx
        output.twist.twist.angular.z = self.wz
        if positive_finite(self.vx_variance):
            output.twist.covariance[0] = self.vx_variance
        if positive_finite(self.wz_variance):
            output.twist.covariance[35] = self.wz_variance
        self.velocity_pub.publish(output)
        valid_message = Bool()
        valid_message.data = bool(valid)
        self.valid_pub.publish(valid_message)


def main(args=None):
    rclpy.init(args=args)
    node = SlamImuVelocityFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
