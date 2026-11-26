"""Merge two occupancy grids using their known simulation spawn transforms.

This deliberately avoids uncertain image-feature registration. It is valid here
because Gazebo supplies exact initial poses and the assignment uses a fixed world.
"""

from math import atan2, ceil, cos, floor, sin

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def quaternion_yaw(q):
    return atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class KnownPoseMapMerger(Node):
    def __init__(self):
        super().__init__("known_pose_map_merger")
        self.offsets = {
            "robot1": (float(self.declare_parameter("robot1_x", -3.5).value),
                       float(self.declare_parameter("robot1_y", 3.5).value),
                       float(self.declare_parameter("robot1_yaw", 0.0).value)),
            "robot2": (float(self.declare_parameter("robot2_x", 6.3).value),
                       float(self.declare_parameter("robot2_y", 1.8).value),
                       float(self.declare_parameter("robot2_yaw", 0.0).value)),
        }
        self.maps = {}
        self.first_merge_logged = False
        self.missing_map_warning_logged = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, "/map", qos)
        # The mission response tree needs the complete, unpartitioned grid.
        # Publish the same grid under a mission-specific absolute name so the
        # SLAM launch remap from /map to /robotN/map cannot redirect it.
        self.mission_pub = self.create_publisher(
            OccupancyGrid, "/mission/merged_map", qos
        )
        for robot in self.offsets:
            self.create_subscription(OccupancyGrid, f"/{robot}/map",
                                     lambda msg, r=robot: self.map_cb(r, msg), qos)
        self.create_timer(10.0, self.check_inputs)
        self.get_logger().info("waiting for /robot1/map and /robot2/map")

    def map_cb(self, robot, msg):
        first_for_robot = robot not in self.maps
        self.maps[robot] = msg
        if first_for_robot:
            self.get_logger().info(
                f"received /{robot}/map: frame={msg.header.frame_id}, "
                f"size={msg.info.width}x{msg.info.height}"
            )
        if len(self.maps) == len(self.offsets):
            try:
                merged = self.merge()
            except (RuntimeError, IndexError) as error:
                self.get_logger().error(f"map merge failed: {error}")
                return
            self.pub.publish(merged)
            self.mission_pub.publish(merged)
            if not self.first_merge_logged:
                self.first_merge_logged = True
                self.get_logger().info(
                    f"publishing merged /map and /mission/merged_map: frame=map, "
                    f"size={merged.info.width}x{merged.info.height}"
                )

    def check_inputs(self):
        missing = [robot for robot in self.offsets if robot not in self.maps]
        if missing and not self.missing_map_warning_logged:
            self.missing_map_warning_logged = True
            topics = ", ".join(f"/{robot}/map" for robot in missing)
            self.get_logger().warning(f"still waiting for map input(s): {topics}")

    def transform(self, robot, msg, x, y):
        origin = msg.info.origin
        local_yaw = quaternion_yaw(origin.orientation)
        lx = origin.position.x + cos(local_yaw) * x - sin(local_yaw) * y
        ly = origin.position.y + sin(local_yaw) * x + cos(local_yaw) * y
        dx, dy, yaw = self.offsets[robot]
        return dx + cos(yaw) * lx - sin(yaw) * ly, dy + sin(yaw) * lx + cos(yaw) * ly

    def merge(self):
        resolutions = {round(msg.info.resolution, 9) for msg in self.maps.values()}
        if len(resolutions) != 1:
            raise RuntimeError("local maps must use the same resolution")
        resolution = next(iter(resolutions))
        corners = []
        for robot, msg in self.maps.items():
            width_m, height_m = msg.info.width * resolution, msg.info.height * resolution
            corners.extend(self.transform(robot, msg, x, y)
                           for x, y in ((0, 0), (width_m, 0), (0, height_m), (width_m, height_m)))
        min_x = floor(min(p[0] for p in corners) / resolution) * resolution
        min_y = floor(min(p[1] for p in corners) / resolution) * resolution
        max_x = ceil(max(p[0] for p in corners) / resolution) * resolution
        max_y = ceil(max(p[1] for p in corners) / resolution) * resolution
        width, height = int(round((max_x - min_x) / resolution)), int(round((max_y - min_y) / resolution))
        data = [-1] * (width * height)
        for robot, msg in self.maps.items():
            for row in range(msg.info.height):
                for col in range(msg.info.width):
                    value = msg.data[row * msg.info.width + col]
                    if value < 0:
                        continue
                    gx, gy = self.transform(robot, msg, (col + 0.5) * resolution, (row + 0.5) * resolution)
                    out_col, out_row = int((gx - min_x) / resolution), int((gy - min_y) / resolution)
                    index = out_row * width + out_col
                    data[index] = max(value, data[index])
        merged = OccupancyGrid()
        merged.header.frame_id = "map"
        merged.header.stamp = self.get_clock().now().to_msg()
        merged.info.resolution, merged.info.width, merged.info.height = resolution, width, height
        merged.info.origin.position.x, merged.info.origin.position.y = min_x, min_y
        merged.info.origin.orientation.w = 1.0
        merged.data = data
        return merged


def main(args=None):
    rclpy.init(args=args)
    node = KnownPoseMapMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

