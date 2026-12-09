"""Exercises sim_node + study_manager wiring end-to-end with an in-process fake of
rclpy (test/fakeros). Skipped automatically when real ROS 2 is installed, where
the launch files should be used instead."""
import importlib.util
import json
import os
import sys
import tempfile

import pytest

HERE = os.path.dirname(__file__)
if importlib.util.find_spec("rclpy") is not None and "fakeros" not in (importlib.util.find_spec("rclpy").origin or ""):
    pytest.skip("real rclpy installed; use launch tests", allow_module_level=True)
sys.path.insert(0, os.path.join(HERE, "fakeros"))
sys.path.insert(0, os.path.join(HERE, ".."))

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402


def test_study_over_fake_ros():
    scenario = os.path.join(HERE, "..", "config", "example_cell.yaml")
    out = tempfile.mkdtemp()
    Node.OVERRIDES = dict(scenario=scenario, out_dir=out, trials=0, sweeps=False, auto_start=False)
    rclpy.init()
    from robot_task_sim.sim_node import SimNode
    from robot_task_sim.study_manager import StudyManager
    sim = SimNode()  # noqa: F841  (registers run_stage)
    mgr = StudyManager()
    from robot_task_sim_interfaces.srv import RunStudy
    resp = mgr.on_run_study(RunStudy.Request(trials=0, sweeps=False), RunStudy.Response())
    assert resp.success, resp.weak_points_json
    assert os.path.exists(resp.report_path)
    wps = json.loads(resp.weak_points_json)
    assert any(w["stage"] == "post_bolt_near_wall" for w in wps)
    P = rclpy.PUBLISHED
    assert len(P["joint_states"]) > 100 and len(P["joint_states"][-1].position) == 6
    assert "tool_wrench" in P and "task_phase" in P and "cell_markers" in P
    assert max(len(a.markers) for a in P["cell_markers"]) > 5   # parts drawn for RViz
    assert os.path.exists(os.path.join(out, "logs", "pre_clean_panel_nominal.csv"))


def test_ur_bridge_over_fake_ros():
    """ur_bridge: plans a stage, writes a UR program, sends one trajectory goal with UR joint names."""
    import types
    from robotsim.robot import JOINTS
    out = tempfile.mkdtemp()
    Node.OVERRIDES = dict(scenario=os.path.join(HERE, "..", "config", "example_cell.yaml"), stage="pre_insert_pins",
                          out_dir=out, dt=0.1, time_scale=1.0, lift_mm=0.0, approach_time=5.0,
                          controller="scaled_joint_trajectory_controller", script_only=False)
    rclpy.init()
    sent = []

    def server(goal):
        sent.append(goal)
        return types.SimpleNamespace(error_code=0, error_string="")
    rclpy.ACTIONS["/scaled_joint_trajectory_controller/follow_joint_trajectory"] = server
    from sensor_msgs.msg import JointState
    names = list(reversed(JOINTS))   # the real driver may list joints in another order
    from robot_task_sim.ur_bridge import URBridge
    node = URBridge()
    rclpy.SUBSCRIPTIONS["joint_states"][1].append(
        JointState(name=names, position=[1.3, -1.571, -1.54, 1.56, -1.59, -0.27]))
    assert node.run()
    traj = sent[0].trajectory
    assert traj.joint_names == JOINTS
    assert len(traj.points) > 50
    t = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points]
    assert all(b > a for a, b in zip(t, t[1:])) and t[0] >= 5.0
    script = open(os.path.join(out, "rts_pre_insert_pins.script")).read()
    assert script.startswith("def rts_pre_insert_pins():") and "servoj(" in script
    assert os.path.exists(os.path.join(out, "ursim_pre_insert_pins_compare.json"))
