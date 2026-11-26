"""Leaves that exchange the canonical victim report and robot arrivals."""

from math import hypot

import py_trees
from project_status.msg import RobotArrival
from tf2_ros import TransformException


class PublishVictimReport(py_trees.behaviour.Behaviour):
    def __init__(self, node, state):
        super().__init__(name="Publish victim report")
        self.node, self.state = node, state

    def update(self):
        msg = self.state.local_detection
        if msg is None:
            return py_trees.common.Status.FAILURE
        self.node.mission_report_pub.publish(msg)
        self.node.accept_report(msg)
        self.state.local_detection = None
        return py_trees.common.Status.SUCCESS


class PublishArrival(py_trees.behaviour.Behaviour):
    def __init__(self, node, state):
        super().__init__(name="Publish arrival")
        self.node, self.state = node, state

    def update(self):
        if self.state.arrival_published:
            return py_trees.common.Status.SUCCESS
        report = self.state.canonical_report
        if report is None:
            return py_trees.common.Status.FAILURE
        try:
            tf = self.node.tf_buffer.lookup_transform(
                self.node.global_frame, self.node.base_frame, self.node.zero_time
            )
        except TransformException:
            return py_trees.common.Status.RUNNING
        msg = RobotArrival()
        msg.header.frame_id = self.node.global_frame
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.mission_id = self.state.mission_id
        msg.robot_id = self.state.robot_id
        msg.robot_position.x = tf.transform.translation.x
        msg.robot_position.y = tf.transform.translation.y
        msg.distance_to_victim = hypot(msg.robot_position.x - report.x, msg.robot_position.y - report.y)
        # Never claim arrival outside the actual assessment threshold.
        if msg.distance_to_victim > self.node.success_distance:
            if self.state.approach_pose is not None:
                self.state.failed_approaches.append(self.state.approach_pose)
            self.node.schedule_response_retry(
                f"Nav2 stopped {msg.distance_to_victim:.2f} m from the victim"
            )
            return py_trees.common.Status.FAILURE
        self.node.arrival_pub.publish(msg)
        self.state.arrivals[msg.robot_id] = msg
        self.state.arrival_published = True
        return py_trees.common.Status.SUCCESS


class WaitForPeerArrival(py_trees.behaviour.Behaviour):
    def __init__(self, state):
        super().__init__(name="Wait for peer arrival")
        self.state = state

    def update(self):
        return py_trees.common.Status.SUCCESS if len(self.state.arrivals) >= 2 else py_trees.common.Status.RUNNING

