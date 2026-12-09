"""study_manager: runs the full requirements study through sim_node's service.

For every stage: nominal run, Monte Carlo fixture-tolerance trials, limit-finding
sweeps. Then derives weak points + hardware requirements and writes the report.

Service   ~/run_study  (robot_task_sim_interfaces/RunStudy)
Publishes /weak_points (std_msgs/String, JSON, latched)
          /study_status (std_msgs/String)
Parameters: scenario, out_dir, trials (-1 = scenario value), sweeps (bool),
            auto_start (run once at startup), shutdown_when_done
"""
import json
import os
import threading

import rclpy
import yaml
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from robot_task_sim_interfaces.srv import RunStage, RunStudy
from robotsim import report, runner


class StudyManager(Node):
    def __init__(self):
        super().__init__("study_manager")
        for k, v in dict(scenario="", out_dir="robot_task_sim_out", trials=-1, sweeps=True,
                         auto_start=True, shutdown_when_done=False, service_timeout_s=900.0).items():
            self.declare_parameter(k, v)
        self.scn = runner.load_scenario(self.get_parameter("scenario").value)
        cg = ReentrantCallbackGroup()
        self.cli = self.create_client(RunStage, "run_stage", callback_group=cg)
        self.srv = self.create_service(RunStudy, "run_study", self.on_run_study, callback_group=cg)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_wp = self.create_publisher(String, "weak_points", latched)
        self.pub_status = self.create_publisher(String, "study_status", 10)
        self.lock = threading.Lock()
        self.done = threading.Event()
        if self.get_parameter("auto_start").value:
            threading.Thread(target=self._auto, daemon=True).start()

    def _log(self, msg):
        self.get_logger().info(msg)
        self.pub_status.publish(String(data=msg))

    def _execute(self, name, overrides, err, csv_path=""):
        """Executor used by runner.run_scenario: one stage run = one service call."""
        req = RunStage.Request()
        req.stage_name = name
        req.overrides_yaml = yaml.safe_dump(overrides) if overrides else ""
        req.fixture_dx_mm, req.fixture_dy_mm = err["fx"] * 1000, err["fy"] * 1000
        req.fixture_dyaw_deg = float(err["fyaw"]) * 57.29577951308232
        req.belief_dx_mm, req.belief_dy_mm = err["lx"] * 1000, err["ly"] * 1000
        req.csv_path = csv_path or ""
        ev = threading.Event()
        fut = self.cli.call_async(req)
        fut.add_done_callback(lambda _f: ev.set())
        if not ev.wait(self.get_parameter("service_timeout_s").value):
            raise TimeoutError(f"run_stage {name} timed out")
        resp = fut.result()
        r = json.loads(resp.result_json)
        if "error" in r:
            raise RuntimeError(r["error"])
        return r

    def run_study(self, trials, sweeps):
        with self.lock:
            if not self.cli.wait_for_service(timeout_sec=30.0):
                raise RuntimeError("run_stage service not available (is sim_node running?)")
            out = os.path.abspath(os.path.expanduser(self.get_parameter("out_dir").value))
            run = runner.run_scenario(self.scn, out, trials=trials, do_sweeps=sweeps,
                                      log=self._log, execute=self._execute)
            an = report.analyze(run)
            report.write(run, an, out)
            self.pub_wp.publish(String(data=json.dumps(an["weak_points"])))
            self._log(f"study complete: {len(an['weak_points'])} weak points, report at {out}/report.md")
            for w in an["weak_points"]:
                self.get_logger().warn(f"[{w['severity']}] {w['stage']}: {w['title']}")
            return out, an

    def _auto(self):
        try:
            self.run_study(self.get_parameter("trials").value, self.get_parameter("sweeps").value)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"study failed: {e}")
        finally:
            self.done.set()

    def on_run_study(self, req, resp):
        try:
            out, an = self.run_study(req.trials, req.sweeps)
            resp.success, resp.report_path = True, f"{out}/report.md"
            resp.weak_points_json = json.dumps(an["weak_points"])
        except Exception as e:  # noqa: BLE001
            resp.success, resp.report_path, resp.weak_points_json = False, "", json.dumps(dict(error=str(e)))
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = StudyManager()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        if node.get_parameter("shutdown_when_done").value and node.get_parameter("auto_start").value:
            while rclpy.ok() and not node.done.is_set():
                ex.spin_once(timeout_sec=0.2)
        else:
            ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
