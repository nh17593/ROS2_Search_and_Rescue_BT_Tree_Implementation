"""Small, side-effect-free Behavior Tree conditions."""

import py_trees

from .algorithms import response_retry_ready


class MissionComplete(py_trees.behaviour.Behaviour):
    def __init__(self, state):
        super().__init__(name="Both robots confirmed")
        self.state = state

    def update(self):
        return py_trees.common.Status.SUCCESS if self.state.mission_complete else py_trees.common.Status.FAILURE


class VictimLocationKnown(py_trees.behaviour.Behaviour):
    def __init__(self, state):
        super().__init__(name="Victim location known")
        self.state = state

    def update(self):
        return py_trees.common.Status.SUCCESS if self.state.canonical_report else py_trees.common.Status.FAILURE


class ResponseRetryReady(py_trees.behaviour.Behaviour):
    """Allow response attempts while a recovery exploration cooldown is idle."""

    def __init__(self, node, state):
        super().__init__(name="Response retry ready")
        self.node, self.state = node, state

    def update(self):
        now_ns = self.node.get_clock().now().nanoseconds
        ready = response_retry_ready(now_ns, self.state.response_retry_after_ns)
        return py_trees.common.Status.SUCCESS if ready else py_trees.common.Status.FAILURE


class LocalVictimDetected(py_trees.behaviour.Behaviour):
    def __init__(self, state):
        super().__init__(name="Local victim detected")
        self.state = state

    def update(self):
        ready = self.state.local_detection is not None and self.state.canonical_report is None
        return py_trees.common.Status.SUCCESS if ready else py_trees.common.Status.FAILURE

