"""sim_node: owns the MuJoCo work cell and runs task stages on request.

Service   ~/run_stage  (robot_task_sim_interfaces/RunStage)
Publishes /joint_states (sensor_msgs/JointState)   live arm motion, effort = commanded torque
          /tool_wrench  (geometry_msgs/WrenchStamped) contact force on the tool, world frame
          /task_phase   (std_msgs/String)            e.g. "bolt2:tighten"
          /collisions   (std_msgs/String, JSON)      unintended robot/part contacts
          /cell_markers (visualization_msgs/MarkerArray) parts as boxes/cylinders for RViz
Parameters: scenario (path), realtime_factor (0 = as fast as possible, 1 = real time),
            publish_every (publish every Nth 200 Hz log sample)
"""
import json
import time

import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from robot_task_sim_interfaces.srv import RunStage
from robotsim import runner
from robotsim.robot import JOINTS


def to_json(o) -> str:
    return json.dumps(o, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x))


def _mat_to_quat(xmat):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(xmat, float))
    return q  # w x y z


class SimNode(Node):
    def __init__(self):
        super().__init__("sim_node")
        self.declare_parameter("scenario", "")
        self.declare_parameter("realtime_factor", 0.0)
        self.declare_parameter("publish_every", 4)
        path = self.get_parameter("scenario").value
        if not path:
            raise RuntimeError("parameter 'scenario' (path to scenario YAML) is required")
        self.scn = runner.load_scenario(path)
        self.executor_ = runner.LocalExecutor(self.scn)
        self.executor_.on_sample = self._on_sample
        self.executor_.on_cell = self._on_cell
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_js = self.create_publisher(JointState, "joint_states", 10)
        self.pub_w = self.create_publisher(WrenchStamped, "tool_wrench", 10)
        self.pub_phase = self.create_publisher(String, "task_phase", 10)
        self.pub_col = self.create_publisher(String, "collisions", 10)
        self.pub_mk = self.create_publisher(MarkerArray, "cell_markers", latched)
        self.srv = self.create_service(RunStage, "run_stage", self.on_run_stage)
        self.q_last = list(map(float, self.executor_.rc.home))
        self.busy = False
        self.create_timer(0.1, self._idle)
        self.get_logger().info(f"sim_node ready: {len(self.scn['stages'])} stages from {path}")

    # ------------------------------------------------------------ publishing
    def _joint_state(self, q, qd=None, tau=None):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(JOINTS)
        js.position = [float(x) for x in q]
        js.velocity = [float(x) for x in (qd if qd is not None else [0.0] * 6)]
        js.effort = [float(x) for x in (tau if tau is not None else [0.0] * 6)]
        self.pub_js.publish(js)

    def _idle(self):
        if not self.busy:
            self._joint_state(self.q_last)

    def _on_cell(self, cell):
        """New cell built for a stage: publish its parts for RViz. Meshes are shown
        as their bounding boxes only, so customer geometry never leaves the sim."""
        self._n, self._phase, self._ncol = 0, None, 0
        self._t0_wall, self._t0_sim = time.monotonic(), cell.t
        m, d = cell.m, cell.d
        arr = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for g in sorted(cell.env_geoms):
            gt = m.geom_type[g]
            if gt == mujoco.mjtGeom.mjGEOM_PLANE:
                continue
            mk = Marker()
            mk.header.frame_id = "world"
            mk.ns, mk.id = "cell", int(g)
            size = m.geom_size[g]
            if gt == mujoco.mjtGeom.mjGEOM_CYLINDER:
                mk.type = Marker.CYLINDER
                mk.scale.x = mk.scale.y = float(2 * size[0]); mk.scale.z = float(2 * size[1])
            elif gt == mujoco.mjtGeom.mjGEOM_BOX:
                mk.type = Marker.CUBE
                mk.scale.x, mk.scale.y, mk.scale.z = (float(2 * s) for s in size)
            else:  # mesh or other: bounding box only (IP-safe)
                mk.type = Marker.CUBE
                aabb = m.geom_aabb[g]
                mk.scale.x, mk.scale.y, mk.scale.z = (float(2 * s) for s in aabb[3:])
            p, q = d.geom_xpos[g], _mat_to_quat(d.geom_xmat[g])
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = (float(v) for v in p)
            mk.pose.orientation.w, mk.pose.orientation.x, mk.pose.orientation.y, mk.pose.orientation.z = (float(v) for v in q)
            r, gg, b, a = m.geom_rgba[g]
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = float(r), float(gg), float(b), float(a)
            arr.markers.append(mk)
        self.pub_mk.publish(arr)

    def _on_sample(self, cell):
        self._n += 1
        if cell.phase != self._phase:
            self._phase = cell.phase
            self.pub_phase.publish(String(data=cell.phase))
        if len(cell.log.collisions) > self._ncol:
            new = cell.log.collisions[self._ncol:]
            self._ncol = len(cell.log.collisions)
            self.pub_col.publish(String(data=to_json(new)))
        if self._n % max(1, self.get_parameter("publish_every").value):
            return
        q = cell.d.qpos[:6]
        self.q_last = q.tolist()
        self._joint_state(q, cell.d.qvel[:6], cell.d.ctrl[:6])
        f = cell.tool_force()
        w = WrenchStamped()
        w.header.stamp = self.get_clock().now().to_msg()
        w.header.frame_id = "world"
        w.wrench.force.x, w.wrench.force.y, w.wrench.force.z = (float(v) for v in f)
        self.pub_w.publish(w)
        rtf = float(self.get_parameter("realtime_factor").value)
        if rtf > 0:
            ahead = (cell.t - self._t0_sim) / rtf - (time.monotonic() - self._t0_wall)
            if ahead > 0:
                time.sleep(ahead)

    # ------------------------------------------------------------- service
    def on_run_stage(self, req, resp):
        import yaml
        if req.stage_name not in self.executor_.stages:
            resp.success, resp.duration_s = False, 0.0
            resp.result_json = to_json(dict(error=f"unknown stage {req.stage_name}"))
            return resp
        err = dict(fx=req.fixture_dx_mm / 1000, fy=req.fixture_dy_mm / 1000,
                   fyaw=float(np.deg2rad(req.fixture_dyaw_deg)),
                   lx=req.belief_dx_mm / 1000, ly=req.belief_dy_mm / 1000)
        overrides = yaml.safe_load(req.overrides_yaml) if req.overrides_yaml else {}
        self.busy = True
        try:
            t = time.monotonic()
            r = self.executor_(req.stage_name, overrides, err, req.csv_path)
            self.get_logger().info(f"{req.stage_name}: {'ok' if r['success'] else 'FAIL'} "
                                   f"({r['duration_s']} s sim, {time.monotonic()-t:.1f} s wall)")
        finally:
            self.busy = False
        resp.success, resp.duration_s, resp.result_json = r["success"], float(r["duration_s"]), to_json(r)
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
