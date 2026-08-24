#!/usr/bin/env python3
"""Publish a monotonic occupancy map that never forgets confirmed walls."""

import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class PersistentOccupancyMap(Node):
    def __init__(self):
        super().__init__("persistent_occupancy_map")
        self.declare_parameter("input_topic", "/map")
        self.declare_parameter("output_topic", "/map_persistent")
        self.declare_parameter("occupied_threshold", 65)
        self.declare_parameter("force_ramp_corridor", True)
        self.declare_parameter("ramp_end_x", 17.23)
        self.declare_parameter("ramp_horizontal_length", 1.13)
        self.declare_parameter("ramp_center_y", 0.0)
        self.declare_parameter("ramp_half_width", 0.08)
        self.declare_parameter("ramp_connection_padding", 0.12)

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self.occupied_threshold = int(
            self.get_parameter("occupied_threshold").value
        )
        self.force_ramp_corridor = bool(
            self.get_parameter("force_ramp_corridor").value
        )
        self.ramp_end_x = float(self.get_parameter("ramp_end_x").value)
        self.ramp_horizontal_length = float(
            self.get_parameter("ramp_horizontal_length").value
        )
        self.ramp_center_y = float(self.get_parameter("ramp_center_y").value)
        self.ramp_half_width = float(
            self.get_parameter("ramp_half_width").value
        )
        self.ramp_connection_padding = float(
            self.get_parameter("ramp_connection_padding").value
        )

        self.frame_id = None
        self.resolution = None
        self.base_origin_x = None
        self.base_origin_y = None
        self.min_x = None
        self.max_x = None
        self.min_y = None
        self.max_y = None
        self.cells = {}
        self.warned_alignment = False

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(OccupancyGrid, output_topic, qos)
        self.create_subscription(OccupancyGrid, input_topic, self.on_map, qos)
        self.get_logger().info(
            f"Persistent occupancy: {input_topic} -> {output_topic}; "
            f"occupied threshold={self.occupied_threshold}; "
            f"ramp corridor={self.force_ramp_corridor}"
        )

    def reset(self, message):
        self.frame_id = message.header.frame_id
        self.resolution = float(message.info.resolution)
        self.base_origin_x = float(message.info.origin.position.x)
        self.base_origin_y = float(message.info.origin.position.y)
        self.min_x = None
        self.max_x = None
        self.min_y = None
        self.max_y = None
        self.cells.clear()
        self.warned_alignment = False

    def compatible(self, message):
        return (
            message.header.frame_id == self.frame_id
            and math.isclose(
                float(message.info.resolution), self.resolution, abs_tol=1.0e-9
            )
        )

    def merge_value(self, old, incoming):
        if old is None:
            return incoming
        if incoming < 0:
            return old
        if old < 0:
            return incoming
        if old >= self.occupied_threshold:
            return max(old, incoming)
        if incoming >= self.occupied_threshold:
            return incoming
        # Free-space confidence may increase, but known space never returns
        # to unknown and a lower occupancy value cannot erase a locked wall.
        return min(old, incoming)

    def corridor_bounds(self):
        start_x = (
            self.ramp_end_x
            - self.ramp_horizontal_length
            - self.ramp_connection_padding
        )
        end_x = self.ramp_end_x + self.ramp_connection_padding
        min_y = self.ramp_center_y - self.ramp_half_width
        max_y = self.ramp_center_y + self.ramp_half_width
        return start_x, end_x, min_y, max_y

    def cell_center(self, grid_x, grid_y):
        return (
            self.base_origin_x + (grid_x + 0.5) * self.resolution,
            self.base_origin_y + (grid_y + 0.5) * self.resolution,
        )

    def is_ramp_corridor(self, grid_x, grid_y):
        if not self.force_ramp_corridor:
            return False
        x, y = self.cell_center(grid_x, grid_y)
        start_x, end_x, min_y, max_y = self.corridor_bounds()
        return start_x <= x <= end_x and min_y <= y <= max_y

    def inject_ramp_corridor(self):
        if not self.force_ramp_corridor:
            return
        start_x, end_x, min_y, max_y = self.corridor_bounds()
        first_x = int(math.floor((start_x - self.base_origin_x) / self.resolution))
        last_x = int(math.ceil((end_x - self.base_origin_x) / self.resolution)) - 1
        first_y = int(math.floor((min_y - self.base_origin_y) / self.resolution))
        last_y = int(math.ceil((max_y - self.base_origin_y) / self.resolution)) - 1
        self.min_x = first_x if self.min_x is None else min(self.min_x, first_x)
        self.max_x = last_x if self.max_x is None else max(self.max_x, last_x)
        self.min_y = first_y if self.min_y is None else min(self.min_y, first_y)
        self.max_y = last_y if self.max_y is None else max(self.max_y, last_y)
        for grid_y in range(first_y, last_y + 1):
            for grid_x in range(first_x, last_x + 1):
                if self.is_ramp_corridor(grid_x, grid_y):
                    # The known ramp surface is traversable.  Override scan
                    # projection artifacts inside this narrow prior corridor.
                    self.cells[(grid_x, grid_y)] = 0

    def on_map(self, message):
        if message.info.width == 0 or message.info.height == 0:
            return
        if self.resolution is None:
            self.reset(message)
        elif not self.compatible(message):
            self.get_logger().warn(
                "Map frame or resolution changed; resetting persistent map"
            )
            self.reset(message)

        offset_x_float = (
            float(message.info.origin.position.x) - self.base_origin_x
        ) / self.resolution
        offset_y_float = (
            float(message.info.origin.position.y) - self.base_origin_y
        ) / self.resolution
        offset_x = int(round(offset_x_float))
        offset_y = int(round(offset_y_float))
        if (
            not self.warned_alignment
            and (
                abs(offset_x_float - offset_x) > 1.0e-3
                or abs(offset_y_float - offset_y) > 1.0e-3
            )
        ):
            self.get_logger().warn(
                "Incoming map origin is not grid-aligned; using nearest cell"
            )
            self.warned_alignment = True

        width = int(message.info.width)
        height = int(message.info.height)
        end_x = offset_x + width - 1
        end_y = offset_y + height - 1
        self.min_x = offset_x if self.min_x is None else min(self.min_x, offset_x)
        self.max_x = end_x if self.max_x is None else max(self.max_x, end_x)
        self.min_y = offset_y if self.min_y is None else min(self.min_y, offset_y)
        self.max_y = end_y if self.max_y is None else max(self.max_y, end_y)

        for local_y in range(height):
            row = local_y * width
            grid_y = offset_y + local_y
            for local_x in range(width):
                incoming = int(message.data[row + local_x])
                if incoming < 0:
                    continue
                key = (offset_x + local_x, grid_y)
                if self.is_ramp_corridor(*key):
                    self.cells[key] = 0
                else:
                    self.cells[key] = self.merge_value(
                        self.cells.get(key), incoming
                    )

        self.inject_ramp_corridor()
        self.publish(message)

    def publish(self, source):
        width = self.max_x - self.min_x + 1
        height = self.max_y - self.min_y + 1
        output = OccupancyGrid()
        output.header = source.header
        output.header.frame_id = self.frame_id
        output.info.map_load_time = source.info.map_load_time
        output.info.resolution = self.resolution
        output.info.width = width
        output.info.height = height
        output.info.origin.position.x = (
            self.base_origin_x + self.min_x * self.resolution
        )
        output.info.origin.position.y = (
            self.base_origin_y + self.min_y * self.resolution
        )
        output.info.origin.orientation.w = 1.0
        data = [-1] * (width * height)
        for (grid_x, grid_y), value in self.cells.items():
            x = grid_x - self.min_x
            y = grid_y - self.min_y
            data[y * width + x] = value
        output.data = data
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = PersistentOccupancyMap()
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
