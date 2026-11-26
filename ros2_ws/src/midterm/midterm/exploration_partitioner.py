"""Publish complementary exploration maps while leaving Nav2's /map unchanged."""

import copy

import rclpy
from frontier_exploration_ros2.srv import ControlExploration
from nav_msgs.msg import OccupancyGrid
from project_status.msg import VictimReport
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

from .bt.algorithms import exploration_partition_keep_left, partition_cells


class ExplorationPartitioner(Node):
    def __init__(self):
        super().__init__("exploration_partitioner")
        self.split_x = float(self.declare_parameter("split_x", -1.75).value)
        self.overlap = float(self.declare_parameter("overlap", 0.20).value)
        self.work_stealing_enabled = bool(
            self.declare_parameter("work_stealing_enabled", False).value
        )
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.left_pub = self.create_publisher(OccupancyGrid, "/robot1/exploration_map", qos)
        self.right_pub = self.create_publisher(OccupancyGrid, "/robot2/exploration_map", qos)
        self.create_subscription(OccupancyGrid, "/map", self.map_cb, qos)
        self.assisting = {"robot1": False, "robot2": False}
        self.completed = set()
        self.last_map = None
        self.rescue_started = False
        self.restart_futures = {"robot1": None, "robot2": None}
        self.restart_timers = {}
        self.control_clients = {
            robot: self.create_client(
                ControlExploration, f"/{robot}/control_exploration"
            )
            for robot in self.assisting
        }
        for robot in self.assisting:
            self.create_subscription(
                Empty,
                f"/{robot}/exploration_complete",
                lambda _msg, name=robot: self.completion_cb(name),
                qos,
            )
        self.create_subscription(
            VictimReport, "/mission/victim_report", self.victim_report_cb, qos
        )

    def map_cb(self, msg):
        self.last_map = msg
        self.publish_partitions(msg)

    def publish_partitions(self, msg):
        left, right = copy.deepcopy(msg), copy.deepcopy(msg)
        args = (msg.data, msg.info.width, msg.info.height,
                msg.info.origin.position.x, msg.info.resolution, self.split_x, self.overlap)
        left.data = partition_cells(
            *args,
            keep_left=exploration_partition_keep_left(
                "robot1", self.assisting["robot1"]
            ),
        )
        right.data = partition_cells(
            *args,
            keep_left=exploration_partition_keep_left(
                "robot2", self.assisting["robot2"]
            ),
        )
        self.left_pub.publish(left)
        self.right_pub.publish(right)

    def victim_report_cb(self, _msg):
        self.rescue_started = True
        for timer in self.restart_timers.values():
            timer.cancel()

    def completion_cb(self, robot):
        if robot in self.completed or self.rescue_started:
            return
        self.completed.add(robot)
        if not self.work_stealing_enabled:
            self.get_logger().info(
                f"{robot} exhausted its assigned sector and will remain idle; "
                "cross-sector work stealing is disabled to avoid corridor contention"
            )
            return
        if self.assisting[robot]:
            return
        self.assisting[robot] = True
        peer = "robot2" if robot == "robot1" else "robot1"
        self.get_logger().warning(
            f"{robot} exhausted its assigned sector; switching it to {peer}'s "
            "sector and restarting cooperative exploration"
        )
        if self.last_map is not None:
            self.publish_partitions(self.last_map)
        self.stop_for_restart(robot)

    def stop_for_restart(self, robot):
        client = self.control_clients[robot]
        if not client.service_is_ready():
            self.get_logger().warning(
                f"waiting for {robot} exploration control service before assistance"
            )
            self.ensure_restart_timer(robot)
            return
        request = ControlExploration.Request()
        request.action = request.ACTION_STOP
        future = client.call_async(request)
        self.restart_futures[robot] = future
        future.add_done_callback(lambda done, name=robot: self.stop_done(name, done))

    def stop_done(self, robot, future):
        self.restart_futures[robot] = None
        try:
            response = future.result()
            if not response.accepted:
                self.get_logger().warning(
                    f"{robot} cooperative stop was rejected: {response.message}"
                )
        except Exception as exc:
            self.get_logger().warning(f"{robot} cooperative stop failed: {exc}")
        self.ensure_restart_timer(robot)

    def ensure_restart_timer(self, robot):
        if robot not in self.restart_timers:
            self.restart_timers[robot] = self.create_timer(
                0.25, lambda name=robot: self.try_restart(name)
            )

    def try_restart(self, robot):
        if self.rescue_started:
            self.restart_timers[robot].cancel()
            return
        if self.restart_futures[robot] is not None:
            return
        client = self.control_clients[robot]
        if not client.service_is_ready():
            return
        request = ControlExploration.Request()
        request.action = request.ACTION_START
        future = client.call_async(request)
        self.restart_futures[robot] = future
        future.add_done_callback(lambda done, name=robot: self.restart_done(name, done))

    def restart_done(self, robot, future):
        self.restart_futures[robot] = None
        try:
            response = future.result()
            if (
                response.accepted
                and response.state == ControlExploration.Request.STATE_RUNNING
            ):
                self.restart_timers[robot].cancel()
                self.get_logger().info(
                    f"{robot} cooperative exploration restarted in the peer sector"
                )
                return
        except Exception as exc:
            self.get_logger().warning(f"{robot} cooperative restart failed: {exc}")
        # A stop with an active goal briefly enters STOPPING. The timer retries
        # until the explorer reaches cold idle and accepts ACTION_START.


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationPartitioner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

