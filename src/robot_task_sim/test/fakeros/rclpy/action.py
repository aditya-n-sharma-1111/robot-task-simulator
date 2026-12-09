"""Fake ActionClient. A test registers a server callback in rclpy.ACTIONS[name] = fn(goal) -> Result."""
import rclpy
from rclpy.node import _Future


class _GoalHandle:
    def __init__(self, accepted, result):
        self.accepted, self._result = accepted, result

    def get_result_async(self):
        f = _Future()
        f.set_result(type("R", (), {"result": self._result})())
        return f


class ActionClient:
    def __init__(self, node, action_type, name):
        self.t, self.name = action_type, name

    def wait_for_server(self, timeout_sec=None):
        return self.name in rclpy.ACTIONS

    def send_goal_async(self, goal):
        f = _Future()
        f.set_result(_GoalHandle(True, rclpy.ACTIONS[self.name](goal)))
        return f
