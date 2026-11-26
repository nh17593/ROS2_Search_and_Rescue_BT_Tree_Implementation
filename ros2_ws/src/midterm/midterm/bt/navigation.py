"""Safe approach selection and a cancellable Nav2 action leaf."""

from math import cos, sin

import py_trees
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from .algorithms import choose_approach_pose, world_to_grid


def quaternion_from_yaw(yaw):
    return 0.0, 0.0, sin(yaw / 2.0), cos(yaw / 2.0)


class SelectSafeApproachPose(py_trees.behaviour.Behaviour):
    def __init__(self, node, state, occupied_threshold=50, clearance=0.3):
        super().__init__(name="Select safe approach pose")
        self.node, self.state = node, state
        self.occupied_threshold, self.clearance = occupied_threshold, clearance

    def update(self):
        if self.state.approach_pose is not None:
            return py_trees.common.Status.SUCCESS
        if self.state.canonical_report is None or self.state.map_message is None:
            return py_trees.common.Status.RUNNING
        grid = self.state.map_message

        def is_free(x, y, allow_unknown=False):
            if any((x - bx) ** 2 + (y - by) ** 2 < 0.25
                   for bx, by, _ in self.state.failed_approaches):
                return False
            col, row = world_to_grid(
                x, y, grid.info.origin.position.x, grid.info.origin.position.y,
                grid.info.resolution,
            )
            margin = max(1, int(self.clearance / grid.info.resolution))
            if col < margin or row < margin or col >= grid.info.width - margin or row >= grid.info.height - margin:
                return False
            for yy in range(row - margin, row + margin + 1):
                for xx in range(col - margin, col + margin + 1):
                    value = grid.data[yy * grid.info.width + xx]
                    if value >= self.occupied_threshold:
                        return False
                    if value < 0 and not allow_unknown:
                        return False
            return True

        report = self.state.canonical_report
        self.state.approach_pose = choose_approach_pose(
            (report.x, report.y), self.state.robot_id, is_free
        )
        if self.state.approach_pose is None:
            # A camera can see through a doorway before SLAM has mapped the
            # victim's floor. Navfn is configured with allow_unknown=true, so
            # use an unknown-tolerant fallback while still rejecting every
            # known occupied cell. Live lidar remains the collision guard.
            self.state.approach_pose = choose_approach_pose(
                (report.x, report.y), self.state.robot_id,
                lambda x, y: is_free(x, y, allow_unknown=True),
            )
            if self.state.approach_pose is None:
                self.node.schedule_response_retry("no viable victim approach sample")
                return py_trees.common.Status.FAILURE
            x, y, _ = self.state.approach_pose
            self.node.get_logger().warn(
                f"using unknown-tolerant victim approach ({x:.2f}, {y:.2f})"
            )
        else:
            x, y, _ = self.state.approach_pose
            self.node.get_logger().info(f"selected mapped victim approach ({x:.2f}, {y:.2f})")
        return py_trees.common.Status.SUCCESS


class NavigateToApproachPose(py_trees.behaviour.Behaviour):
    """Stateful Nav2 client whose goal is canceled when the tree preempts it."""

    def __init__(self, node, state, action_name="navigate_to_pose"):
        super().__init__(name="Navigate to approach pose")
        self.node, self.state = node, state
        self.client = ActionClient(node, NavigateToPose, action_name)
        self.send_future = self.goal_handle = self.result_future = None

    def initialise(self):
        if self.result_future is not None or self.send_future is not None:
            return
        if self.state.approach_pose is None or not self.client.server_is_ready():
            return
        x, y, yaw = self.state.approach_pose
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.node.global_frame
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        goal.pose.pose.orientation.x, goal.pose.pose.orientation.y = qx, qy
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = qz, qw
        self.send_future = self.client.send_goal_async(goal)

    def update(self):
        if self.send_future is None:
            return py_trees.common.Status.RUNNING
        if self.goal_handle is None:
            if not self.send_future.done():
                return py_trees.common.Status.RUNNING
            self.goal_handle = self.send_future.result()
            if not self.goal_handle.accepted:
                self.node.schedule_response_retry("victim approach goal was rejected")
                self._reset()
                return py_trees.common.Status.FAILURE
            self.result_future = self.goal_handle.get_result_async()
        if not self.result_future.done():
            return py_trees.common.Status.RUNNING
        status = self.result_future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED and self.state.approach_pose is not None:
            self.state.failed_approaches.append(self.state.approach_pose)
            self.node.schedule_response_retry(
                f"victim approach navigation failed with status {status}"
            )
        self._reset()
        return py_trees.common.Status.SUCCESS if status == GoalStatus.STATUS_SUCCEEDED else py_trees.common.Status.FAILURE

    def terminate(self, new_status):
        if self.goal_handle is not None and self.result_future is not None and not self.result_future.done():
            self.goal_handle.cancel_goal_async()
        if new_status == py_trees.common.Status.INVALID:
            self._reset()

    def _reset(self):
        self.send_future = self.goal_handle = self.result_future = None

