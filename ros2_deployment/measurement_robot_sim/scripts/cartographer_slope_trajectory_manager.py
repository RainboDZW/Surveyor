#!/usr/bin/env python3
"""Split Cartographer mapping at a known ramp and re-anchor at its crest."""

import math

import rclpy
from cartographer_ros_msgs.srv import FinishTrajectory, StartTrajectory
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8


ENTERING_RAMP = 1
ON_RAMP = 2
LEVEL_AFTER = 4


class CartographerSlopeTrajectoryManager(Node):
    def __init__(self):
        super().__init__("cartographer_slope_trajectory_manager")
        self.declare_parameter("configuration_directory", "")
        self.declare_parameter("configuration_basename", "pipe_cartographer_2d.lua")
        self.declare_parameter("anchor_x", 17.23)
        self.declare_parameter("anchor_y", 0.0)
        self.declare_parameter("anchor_yaw", 0.0)
        self.declare_parameter("initial_trajectory_id", 0)

        self.configuration_directory = str(
            self.get_parameter("configuration_directory").value
        )
        self.configuration_basename = str(
            self.get_parameter("configuration_basename").value
        )
        self.anchor_x = float(self.get_parameter("anchor_x").value)
        self.anchor_y = float(self.get_parameter("anchor_y").value)
        self.anchor_yaw = float(self.get_parameter("anchor_yaw").value)
        self.base_trajectory_id = int(
            self.get_parameter("initial_trajectory_id").value
        )
        self.active_trajectory_id = self.base_trajectory_id
        self.trajectory_running = True
        self.ramp_active = False
        self.pending_start = False
        self.finish_future = None
        self.start_future = None

        self.finish_client = self.create_client(
            FinishTrajectory, "/finish_trajectory"
        )
        self.start_client = self.create_client(StartTrajectory, "/start_trajectory")
        self.paused_pub = self.create_publisher(Bool, "/mapping/trajectory_paused", 10)
        self.create_subscription(UInt8, "/slope/state", self.on_state, 10)
        self.create_timer(0.05, self.poll_services)
        self.publish_paused(False)
        self.get_logger().info(
            "Cartographer ramp segmentation enabled: finish below ramp, "
            f"restart at crest x={self.anchor_x:.3f}, y={self.anchor_y:.3f}"
        )

    def publish_paused(self, paused):
        message = Bool()
        message.data = paused
        self.paused_pub.publish(message)

    def on_state(self, message):
        state = int(message.data)
        if state in (ENTERING_RAMP, ON_RAMP) and not self.ramp_active:
            self.ramp_active = True
            self.pending_start = False
            self.finish_active_trajectory()
        elif state == LEVEL_AFTER and self.ramp_active:
            self.pending_start = True
            if self.finish_future is None:
                self.start_crest_trajectory()

    def finish_active_trajectory(self):
        if (
            not self.trajectory_running
            or self.finish_future is not None
            or self.start_future is not None
        ):
            return
        if not self.finish_client.service_is_ready():
            self.get_logger().warn("Waiting for /finish_trajectory service")
            return
        request = FinishTrajectory.Request()
        request.trajectory_id = self.active_trajectory_id
        self.finish_future = self.finish_client.call_async(request)
        self.publish_paused(True)
        self.get_logger().info(
            f"Finishing lower/level trajectory {self.active_trajectory_id}"
        )

    def start_crest_trajectory(self):
        if self.start_future is not None or self.finish_future is not None:
            return
        if not self.start_client.service_is_ready():
            self.get_logger().warn("Waiting for /start_trajectory service")
            return
        request = StartTrajectory.Request()
        request.configuration_directory = self.configuration_directory
        request.configuration_basename = self.configuration_basename
        request.use_initial_pose = True
        request.initial_pose.position.x = self.anchor_x
        request.initial_pose.position.y = self.anchor_y
        request.initial_pose.orientation.z = math.sin(0.5 * self.anchor_yaw)
        request.initial_pose.orientation.w = math.cos(0.5 * self.anchor_yaw)
        request.relative_to_trajectory_id = self.base_trajectory_id
        self.start_future = self.start_client.call_async(request)
        self.pending_start = False
        self.get_logger().info("Starting crest trajectory at known ramp anchor")

    def poll_services(self):
        if (
            self.ramp_active
            and self.trajectory_running
            and self.finish_future is None
            and not self.pending_start
        ):
            # Retry if the first ramp-state message arrived before Cartographer's
            # service became ready.
            self.finish_active_trajectory()

        if self.finish_future is not None and self.finish_future.done():
            try:
                response = self.finish_future.result()
                if response.status.code != 0:
                    self.get_logger().error(
                        f"Finish trajectory failed: {response.status.message}"
                    )
                else:
                    self.trajectory_running = False
                    self.get_logger().info("Ramp scan insertion paused")
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(f"Finish trajectory call failed: {error}")
            self.finish_future = None
            if self.pending_start:
                self.start_crest_trajectory()

        if self.pending_start and self.finish_future is None:
            self.start_crest_trajectory()

        if self.start_future is not None and self.start_future.done():
            try:
                response = self.start_future.result()
                if response.status.code != 0:
                    self.get_logger().error(
                        f"Start trajectory failed: {response.status.message}"
                    )
                else:
                    self.active_trajectory_id = int(response.trajectory_id)
                    self.trajectory_running = True
                    self.ramp_active = False
                    self.publish_paused(False)
                    self.get_logger().info(
                        f"Crest trajectory {self.active_trajectory_id} active"
                    )
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(f"Start trajectory call failed: {error}")
            self.start_future = None


def main():
    rclpy.init()
    node = CartographerSlopeTrajectoryManager()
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
