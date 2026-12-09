import threading
import time
import types

import rclpy


class _Param:
    def __init__(self, v):
        self.value = v


class _Pub:
    def __init__(self, topic):
        self.topic = topic

    def publish(self, msg):
        rclpy.PUBLISHED.setdefault(self.topic, []).append(msg)


class _Future:
    def __init__(self):
        self._r, self._cbs, self._done = None, [], False

    def set_result(self, r):
        self._r, self._done = r, True
        for cb in self._cbs:
            cb(self)

    def add_done_callback(self, cb):
        if self._done:
            cb(self)
        else:
            self._cbs.append(cb)

    def result(self):
        return self._r

    def done(self):
        return self._done


class _Client:
    def __init__(self, srv_type, name):
        self.t, self.name = srv_type, name

    def wait_for_service(self, timeout_sec=None):
        return self.name in rclpy.SERVICES

    def call_async(self, req):
        f = _Future()
        cb = rclpy.SERVICES[self.name]
        def work():
            try:
                f.set_result(cb(req, self.t.Response()))
            except Exception as e:  # surface errors instead of hanging
                f.set_result(self.t.Response(success=False, duration_s=0.0,
                                             result_json='{"error": "%s"}' % repr(e).replace('"', "'")))
        threading.Thread(target=work, daemon=True).start()
        return f


class _Logger:
    def info(self, m): print("[INFO]", m)
    def warn(self, m): print("[WARN]", m)
    def error(self, m): print("[ERROR]", m)


class _Clock:
    def now(self):
        t = time.time()
        return types.SimpleNamespace(to_msg=lambda: types.SimpleNamespace(sec=int(t), nanosec=0))


class Node:
    OVERRIDES = {}

    def __init__(self, name):
        self._name, self._params = name, {}

    def declare_parameter(self, k, v):
        self._params[k] = _Param(Node.OVERRIDES.get(k, v))

    def get_parameter(self, k):
        return self._params[k]

    def create_publisher(self, t, topic, qos):
        return _Pub(topic)

    def create_service(self, t, name, cb, callback_group=None):
        rclpy.SERVICES[name] = cb
        return name

    def create_client(self, t, name, callback_group=None):
        return _Client(t, name)

    def create_subscription(self, t, topic, cb, qos):
        rclpy.SUBSCRIPTIONS[topic] = (cb, rclpy.SUBSCRIPTIONS.get(topic, (None, []))[1])
        return topic

    def create_timer(self, p, cb):
        return None

    def get_logger(self):
        return _Logger()

    def get_clock(self):
        return _Clock()

    def destroy_node(self):
        pass
