"""Symmetric reactive Behavior Tree used by both search robots."""

import py_trees
import py_trees_ros
import rclpy
from nav_msgs.msg import OccupancyGrid
from project_status.msg import MissionResult, RobotArrival, VictimReport
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from .bt.algorithms import choose_canonical_report, report_from_msg
from .bt.conditions import (
    LocalVictimDetected,
    MissionComplete,
    ResponseRetryReady,
    VictimLocationKnown,
)
from .bt.coordination import PublishArrival, PublishVictimReport, WaitForPeerArrival
from .bt.exploration import MaintainExploration, StopExploration
from .bt.navigation import NavigateToApproachPose, SelectSafeApproachPose
from .bt.state import MissionState


def mission_qos():
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


class SearchRescueBT(Node):
    def __init__(self):
        super().__init__("search_rescue_bt")
        self.robot_id = self.declare_parameter("robot_id", "robot1").value
        mission_id = self.declare_parameter("mission_id", "house_search_001").value
        self.global_frame = self.declare_parameter("global_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", f"{self.robot_id}/base_footprint").value
        self.success_distance = float(self.declare_parameter("success_distance", 2.0).value)
        self.consistency_radius = float(self.declare_parameter("consistency_radius", 1.0).value)
        self.response_retry_sec = float(self.declare_parameter("response_retry_sec", 8.0).value)
        self.response_map_topic = self.declare_parameter(
            "response_map_topic", "/mission/merged_map"
        ).value
        tick_hz = float(self.declare_parameter("tick_hz", 5.0).value)
        self.state = MissionState(robot_id=self.robot_id, mission_id=mission_id)

        self.zero_time = Time()
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = mission_qos()
        self.mission_report_pub = self.create_publisher(VictimReport, "/mission/victim_report", qos)
        self.arrival_pub = self.create_publisher(RobotArrival, "/mission/arrival", qos)
        self.create_subscription(VictimReport, "victim_detection", self.local_detection_cb, qos)
        self.create_subscription(VictimReport, "/mission/victim_report", self.accept_report, qos)
        self.create_subscription(RobotArrival, "/mission/arrival", self.arrival_cb, qos)
        self.create_subscription(MissionResult, "/mission/result", self.result_cb, qos)
        # Approach safety must use the unmasked merged map. The mission-specific
        # name also prevents SLAM's /map remap from silently redirecting this
        # subscription to one robot's incomplete private map.
        self.create_subscription(
            OccupancyGrid, self.response_map_topic, self.map_cb, qos
        )

        root = self.create_tree()
        self.tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=False)
        self.tree.setup(node=self, timeout=15.0)
        self.create_timer(1.0 / tick_hz, self.tree.tick)
        self.get_logger().info(
            f"{self.robot_id} BT ready; response map={self.response_map_topic}\n"
            f"{py_trees.display.unicode_tree(root)}"
        )

    def create_tree(self):
        complete = py_trees.composites.Sequence(
            name="Mission already complete", memory=False,
            children=[MissionComplete(self.state)],
        )
        handle = py_trees.composites.Sequence(
            name="Handle known victim", memory=True,
            children=[
                VictimLocationKnown(self.state),
                ResponseRetryReady(self, self.state),
                StopExploration(self, self.state),
                SelectSafeApproachPose(self, self.state),
                NavigateToApproachPose(self, self.state),
                PublishArrival(self, self.state),
                WaitForPeerArrival(self.state),
            ],
        )
        announce = py_trees.composites.Sequence(
            name="Announce local detection", memory=False,
            children=[LocalVictimDetected(self.state), PublishVictimReport(self, self.state)],
        )
        return py_trees.composites.Selector(
            name="Search and rescue (reactive priority)", memory=False,
            children=[complete, handle, announce, MaintainExploration(self, self.state)],
        )

    def local_detection_cb(self, msg):
        if msg.mission_id == self.state.mission_id and self.state.canonical_report is None:
            self.state.local_detection = msg

    def accept_report(self, msg):
        if msg.mission_id != self.state.mission_id:
            return
        old = self.state.canonical_report
        selected = choose_canonical_report(old, report_from_msg(msg), self.consistency_radius)
        if old != selected:
            self.state.canonical_report = selected
            self.state.canonical_message = msg
            self.state.approach_pose = None
            self.state.failed_approaches.clear()
            self.state.arrival_published = False
            self.state.response_retry_after_ns = 0
            self.get_logger().info(
                f"canonical victim report: {selected.reporter_id} at ({selected.x:.2f}, {selected.y:.2f})"
            )

    def arrival_cb(self, msg):
        if msg.mission_id == self.state.mission_id and msg.distance_to_victim <= self.success_distance:
            self.state.arrivals[msg.robot_id] = msg

    def result_cb(self, msg):
        if msg.mission_id == self.state.mission_id and msg.confirmed:
            self.state.mission_complete = True

    def map_cb(self, msg):
        self.state.map_message = msg

    def schedule_response_retry(self, reason):
        delay_ns = int(self.response_retry_sec * 1_000_000_000)
        self.state.response_retry_after_ns = self.get_clock().now().nanoseconds + delay_ns
        self.state.approach_pose = None
        self.get_logger().warning(
            f"{reason}; resuming exploration for {self.response_retry_sec:.1f} s before retry"
        )

    def destroy_node(self):
        if hasattr(self, "tree"):
            # This ROS node owns its lifetime. Prevent BehaviourTree.shutdown()
            # from destroying it first, which caused a second-destroy exception
            # during launch/Ctrl-C shutdown.
            self.tree.shutdown(destroy_node=False)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SearchRescueBT()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

