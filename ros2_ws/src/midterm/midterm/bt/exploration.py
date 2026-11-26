"""Non-blocking start/stop leaves for the frontier explorer."""

import py_trees
from frontier_exploration_ros2.srv import ControlExploration


class ExplorationCommand(py_trees.behaviour.Behaviour):
    def __init__(self, name, node, state, start: bool):
        super().__init__(name=name)
        self.node, self.state, self.start = node, state, start
        self.client = node.create_client(ControlExploration, "control_exploration")
        self.future = None

    def initialise(self):
        desired = self.start
        if self.state.exploration_requested == desired:
            return
        if not self.client.service_is_ready():
            return
        request = ControlExploration.Request()
        request.action = request.ACTION_START if desired else request.ACTION_STOP
        self.future = self.client.call_async(request)

    def update(self):
        if self.state.exploration_requested == self.start:
            return py_trees.common.Status.RUNNING if self.start else py_trees.common.Status.SUCCESS
        if self.future is None:
            return py_trees.common.Status.RUNNING
        if not self.future.done():
            return py_trees.common.Status.RUNNING
        try:
            response = self.future.result()
            if not response.accepted:
                self.node.get_logger().warn(response.message)
                self.future = None
                return py_trees.common.Status.RUNNING
        except Exception as exc:
            self.node.get_logger().warn(f"exploration service failed: {exc}")
            self.future = None
            return py_trees.common.Status.RUNNING
        self.state.exploration_requested = self.start
        return py_trees.common.Status.RUNNING if self.start else py_trees.common.Status.SUCCESS


class MaintainExploration(ExplorationCommand):
    def __init__(self, node, state):
        super().__init__("Maintain assigned exploration", node, state, True)


class StopExploration(ExplorationCommand):
    def __init__(self, node, state):
        super().__init__("Stop frontier exploration", node, state, False)

