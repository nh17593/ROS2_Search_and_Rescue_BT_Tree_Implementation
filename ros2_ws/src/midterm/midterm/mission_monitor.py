"""Independent evaluator for the two-metre and five-minute requirements."""

from math import hypot
import os
import threading

import rclpy
from project_status.msg import MissionResult, VictimReport
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException


class MissionMonitor(Node):
    def __init__(self):
        super().__init__("mission_monitor")
        self.mission_id = self.declare_parameter("mission_id", "house_search_001").value
        self.global_frame = self.declare_parameter("global_frame", "map").value
        self.robot_frames = list(self.declare_parameter(
            "robot_frames", ["robot1/base_footprint", "robot2/base_footprint"]
        ).value)
        self.threshold = float(self.declare_parameter("success_distance", 2.0).value)
        self.timeout = float(self.declare_parameter("timeout_sec", 300.0).value)
        self.start_time = self.get_clock().now()
        self.detection_time = None
        self.victim = None
        self.finished = False
        self.shutdown_timer = None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MissionResult, "/mission/result", qos)
        self.create_subscription(VictimReport, "/mission/victim_report", self.report_cb, qos)
        self.buffer = Buffer(cache_time=Duration(seconds=10.0))
        tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)
        static_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # Robot TF is namespaced to isolate the two Nav2 stacks. Feed both streams
        # into one assessment buffer so the independent monitor can compare them.
        for robot in ("robot1", "robot2"):
            self.create_subscription(TFMessage, f"/{robot}/tf", self.tf_cb, tf_qos)
            self.create_subscription(TFMessage, f"/{robot}/tf_static", self.tf_static_cb, static_qos)
        self.create_timer(0.2, self.evaluate)

    def tf_cb(self, msg):
        for transform in msg.transforms:
            self.buffer.set_transform(transform, "mission_monitor")

    def tf_static_cb(self, msg):
        for transform in msg.transforms:
            self.buffer.set_transform_static(transform, "mission_monitor")

    def report_cb(self, msg):
        if msg.mission_id == self.mission_id and self.victim is None:
            self.victim = (msg.position.x, msg.position.y)
            self.detection_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

    def evaluate(self):
        if self.finished:
            return
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        distances = [float("inf"), float("inf")]
        if self.victim is not None:
            for i, frame in enumerate(self.robot_frames):
                try:
                    tf = self.buffer.lookup_transform(self.global_frame, frame, Time())
                    p = tf.transform.translation
                    distances[i] = hypot(p.x - self.victim[0], p.y - self.victim[1])
                except TransformException:
                    pass
        nearby = [distance <= self.threshold for distance in distances]
        confirmed, timed_out = all(nearby), elapsed >= self.timeout
        if not confirmed and not timed_out:
            return
        msg = MissionResult()
        msg.header.frame_id = self.global_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mission_id = self.mission_id
        msg.victim_found = self.victim is not None
        msg.robot1_nearby, msg.robot2_nearby = nearby
        msg.confirmed, msg.timed_out = confirmed, timed_out
        msg.detection_time_sec = float(self.detection_time or 0.0)
        msg.confirmation_time_sec = float(elapsed)
        self.pub.publish(msg)
        self.finished = True
        level = self.get_logger().info if confirmed else self.get_logger().error
        level(f"mission {'CONFIRMED' if confirmed else 'TIMED OUT'} at {elapsed:.2f} s; distances={distances}")
        # A ROS timer uses simulation time. The previous version could therefore
        # remain alive after the 300 s terminal event if /clock paused or stopped.
        # A wall-clock thread guarantees this dedicated monitor exits, which
        # triggers the launch OnProcessExit handler.
        self.shutdown_timer = threading.Timer(1.0, self.finish_process)
        self.shutdown_timer.daemon = True
        self.shutdown_timer.start()

    def finish_process(self):
        os._exit(0)


def main(args=None):
    rclpy.init(args=args)
    node = MissionMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

