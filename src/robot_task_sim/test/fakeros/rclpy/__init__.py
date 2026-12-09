"""Minimal in-process stand-in for rclpy, ONLY for testing node wiring where ROS 2
is not installed. Real behaviour is verified by running under ROS 2."""
_ok = False
SERVICES = {}
PUBLISHED = {}
ACTIONS = {}
SUBSCRIPTIONS = {}


def init(args=None):
    global _ok
    _ok = True


def ok():
    return _ok


def shutdown():
    global _ok
    _ok = False


def spin(node):
    pass


def spin_once(node, timeout_sec=None):
    """Deliver the next queued message for each subscription (fake)."""
    for topic, (cb, queue) in list(SUBSCRIPTIONS.items()):
        if queue:
            cb(queue.pop(0))
