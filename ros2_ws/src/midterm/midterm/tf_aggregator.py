"""Relay both isolated robot TF streams to the global visualization streams.

Each Nav2 stack subscribes to its own namespaced TF topics, preventing one robot's
messages from contaminating the other stack. RViz and command-line tf2 tools use
the conventional global topics, so this node republishes both streams unchanged.
The frame IDs already contain robot1/robot2 prefixes and therefore cannot collide.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class TfAggregator(Node):
    def __init__(self):
        super().__init__("tf_aggregator")
        dynamic_input_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        # RViz Humble requests reliable /tf in this setup. A best-effort
        # publisher is QoS-incompatible with that subscription, so use a
        # reliable global output while accepting either kind of robot input.
        dynamic_output_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        static_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.dynamic_pub = self.create_publisher(TFMessage, "/tf", dynamic_output_qos)
        self.static_pub = self.create_publisher(TFMessage, "/tf_static", static_qos)
        for robot in ("robot1", "robot2"):
            self.create_subscription(
                TFMessage, f"/{robot}/tf", self.dynamic_pub.publish, dynamic_input_qos
            )
            self.create_subscription(
                TFMessage, f"/{robot}/tf_static", self.static_pub.publish, static_qos
            )
        self.get_logger().info(
            "relaying /robot1 and /robot2 TF streams to global /tf and /tf_static"
        )


def main(args=None):
    rclpy.init(args=args)
    node = TfAggregator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
