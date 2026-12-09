"""ur_bridge: run a simulated stage on URSim (or a real UR5e) through the UR ROS 2 driver.

What it does, step by step:
  1. Runs the stage in MuJoCo and turns the recorded arm motion into joint waypoints
     (robotsim/ur_program.py). It also saves the same motion as a UR program (.script).
  2. Waits for /joint_states from the UR driver, to know where the robot is now.
  3. Sends one FollowJointTrajectory goal to the driver's trajectory controller:
     first a slow move to the start pose, then the task motion.
  4. Records the robot's real joint angles while it moves, and writes planned-vs-actual
     tracking errors to <out_dir>/ursim_<stage>_compare.json.

Run it (driver + URSim already running, External Control program playing):
  ros2 run robot_task_sim ur_bridge --ros-args -p stage:=pre_insert_pins
Parameters:
  scenario      path to scenario YAML (default: the package's example_cell.yaml)
  stage         which stage to run (default: pre_insert_pins)
  time_scale    >1 runs slower (2.0 = half speed). Default 1.0
  lift_mm       move the whole path up by this much ("air run"). Default 0 (URSim)
  approach_time seconds for the move to the start pose (made longer automatically if needed)
  controller    trajectory controller name (default scaled_joint_trajectory_controller)
  out_dir       where to write the .script and the comparison (default ~/rts_ursim)
  script_only   true = only write the .script and plan, do not move the robot
"""
import json
import os
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robotsim import runner, ur_program
from robotsim.robot import JOINTS


def _dur(t: float) -> Duration:
    d = Duration()
    d.sec = int(t)
    d.nanosec = int(round((t - int(t)) * 1e9))
    return d


def _default_scenario() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("robot_task_sim"), "config", "example_cell.yaml")
    except Exception:
        return ""


class URBridge(Node):
    def __init__(self):
        super().__init__("ur_bridge")
        for k, v in dict(scenario=_default_scenario(), stage="pre_insert_pins", dt=0.1, time_scale=1.0,
                         lift_mm=0.0, approach_time=5.0, controller="scaled_joint_trajectory_controller",
                         out_dir=os.path.expanduser("~/rts_ursim"), script_only=False).items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in
                  ("scenario", "stage", "dt", "time_scale", "lift_mm", "approach_time", "controller",
                   "out_dir", "script_only")}
        self.q_now = None          # latest joint angles from the driver, in our JOINTS order
        self.rec_t, self.rec_q = [], []
        self.recording_t0 = None
        self.create_subscription(JointState, "joint_states", self._on_js, 50)
        self.client = ActionClient(self, FollowJointTrajectory,
                                   f"/{self.p['controller']}/follow_joint_trajectory")

    # ------------------------------------------------------------------ helpers
    def _on_js(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in JOINTS):
            return            # some other robot's joint states
        q = [pos[j] for j in JOINTS]   # the driver may publish joints in a different order
        self.q_now = q
        if self.recording_t0 is not None:
            self.rec_t.append(time.monotonic() - self.recording_t0)
            self.rec_q.append(q)

    def _spin_until(self, cond, timeout):
        t_end = time.monotonic() + timeout
        while rclpy.ok() and not cond() and time.monotonic() < t_end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return cond()

    # --------------------------------------------------------------------- main
    def run(self) -> bool:
        p, log = self.p, self.get_logger()
        os.makedirs(p["out_dir"], exist_ok=True)
        log.info(f"Simulating stage '{p['stage']}' in MuJoCo to get the motion ...")
        scn = runner.load_scenario(p["scenario"])
        plan = ur_program.plan_stage(scn, p["stage"], dt=float(p["dt"]), lift_mm=float(p["lift_mm"]))
        ts = float(p["time_scale"])
        warn = ur_program.check_limits(plan, time_scale=ts)
        script_path = os.path.join(p["out_dir"], f"rts_{p['stage']}.script")
        with open(script_path, "w") as fh:
            fh.write(ur_program.to_urscript(plan, time_scale=ts))
        with open(os.path.join(p["out_dir"], f"plan_{p['stage']}.json"), "w") as fh:
            json.dump(plan, fh)
        log.info(f"{len(plan['t'])} waypoints over {plan['t'][-1]*ts:.1f} s. UR program saved: {script_path}")
        for w in warn:
            log.error(w)
        if warn:
            return False
        if p["script_only"]:
            return True

        log.info("Waiting for /joint_states from the UR driver ...")
        if not self._spin_until(lambda: self.q_now is not None, 15.0):
            log.error("No /joint_states with UR joint names. Is ur_control.launch.py running?")
            return False
        log.info(f"Waiting for action server /{p['controller']}/follow_joint_trajectory ...")
        if not self.client.wait_for_server(timeout_sec=15.0):
            log.error("Trajectory controller not available. Check `ros2 control list_controllers`.")
            return False

        # slow, safe move to the start pose: at most 0.3 rad/s on any joint
        q0 = np.array(plan["q"][0])
        jump = float(np.abs(q0 - np.array(self.q_now)).max())
        t_app = max(float(p["approach_time"]), jump / 0.3)
        traj = JointTrajectory()
        traj.joint_names = list(JOINTS)
        vel = ur_program.velocities(plan) / ts
        for i, (t, q) in enumerate(zip(plan["t"], plan["q"])):
            pt = JointTrajectoryPoint()
            pt.positions = [float(a) for a in q]
            pt.velocities = [float(v) for v in vel[i]]
            pt.time_from_start = _dur(t_app + t * ts)
            traj.points.append(pt)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        log.info(f"Sending goal: {t_app:.1f} s to the start pose, then {plan['t'][-1]*ts:.1f} s of task motion.")
        self.recording_t0 = time.monotonic()
        fut = self.client.send_goal_async(goal)
        if not self._spin_until(fut.done, 10.0) or not fut.result().accepted:
            log.error("Goal rejected by the controller (is the External Control program running on the robot?)")
            return False
        res_fut = fut.result().get_result_async()
        total = t_app + plan["t"][-1] * ts
        self._spin_until(res_fut.done, total * 3 + 30)
        self._spin_until(lambda: False, 0.5)   # a few more samples after the end
        self.recording_t0 = None
        if not res_fut.done():
            log.error("No result from the controller (timed out).")
            return False
        result = res_fut.result().result
        ok = result.error_code == 0
        log.info(f"Controller result: error_code={result.error_code} {result.error_string}")

        cmp_ = ur_program.compare(plan, self.rec_t, self.rec_q, time_scale=ts, t_offset=t_app)
        out = dict(stage=p["stage"], controller_ok=ok, time_scale=ts, lift_mm=p["lift_mm"],
                   approach_time_s=t_app, tracking=cmp_, script=script_path)
        path = os.path.join(p["out_dir"], f"ursim_{p['stage']}_compare.json")
        with open(path, "w") as fh:
            json.dump(out, fh, indent=2)
        with open(os.path.join(p["out_dir"], f"ursim_{p['stage']}_actual.csv"), "w") as fh:
            fh.write("t," + ",".join(JOINTS) + "\n")
            for t, q in zip(self.rec_t, self.rec_q):
                fh.write(f"{t:.4f}," + ",".join(f"{a:.6f}" for a in q) + "\n")
        if "max_err_deg" in cmp_:
            worst = max(cmp_["max_err_deg"].items(), key=lambda kv: kv[1])
            log.info(f"Planned vs actual: worst joint {worst[0]} off by {worst[1]:.2f} deg. Details: {path}")
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = URBridge()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if ok else 1)
