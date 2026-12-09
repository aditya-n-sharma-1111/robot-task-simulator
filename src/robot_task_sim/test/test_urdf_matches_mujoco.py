"""The URDF that ROS sees must have the same kinematics as the MuJoCo model."""
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robotsim.parts import load_part  # noqa: E402
from robotsim.robot import JOINTS, RobotConfig  # noqa: E402
from robotsim.sim import Cell  # noqa: E402
from robotsim.urdf import make_urdf  # noqa: E402


def _axis_rot(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def urdf_fk(urdf, q, tip="tcp"):
    root = ET.fromstring(urdf)
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    chain, link = [], tip
    while link in joints:
        chain.append(joints[link]); link = joints[link].find("parent").get("link")
    T = np.eye(4); qi = dict(zip(JOINTS, q))
    for j in reversed(chain):
        org = j.find("origin")
        o = np.eye(4); o[:3, 3] = [float(v) for v in org.get("xyz").split()]
        r_, p_, y_ = [float(v) for v in (org.get("rpy") or "0 0 0").split()]
        o[:3, :3] = _axis_rot([0, 0, 1], y_) @ _axis_rot([0, 1, 0], p_) @ _axis_rot([1, 0, 0], r_)  # URDF rpy
        T = T @ o
        if j.get("type") == "revolute":
            r = np.eye(4); r[:3, :3] = _axis_rot([float(v) for v in j.find("axis").get("xyz").split()], qi[j.get("name")])
            T = T @ r
    return T


def test_tcp_matches():
    rc = RobotConfig()
    p = load_part(dict(shape="panel", pos=[0.5, 0, 0]))
    for tool in ("nutrunner", "gripper_peg", "cleaning_pad"):
        cell = Cell(rc, tool, [(p, p.pose)])
        urdf = make_urdf(rc, tool, meshes=False)
        rng = np.random.default_rng(0)
        for _ in range(5):
            q = rc.home + rng.normal(0, 0.4, 6)
            cell.dk.qpos[:6] = q
            import mujoco
            mujoco.mj_kinematics(cell.m, cell.dk)
            T = urdf_fk(urdf, q)
            assert np.allclose(T[:3, 3], cell.dk.site_xpos[cell.tcp], atol=1e-6), tool
            assert np.allclose(T[:3, :3], cell.dk.site_xmat[cell.tcp].reshape(3, 3), atol=1e-6), tool


def test_ur5e_zero_pose_matches_ur_dh():
    """At all-zero joint angles a UR5e's flange (tool0) is at x=a2+a3, y=d4+d6, z=d1-d5 in base_link,
    using the UR5e DH numbers published by Universal Robots."""
    urdf = make_urdf(RobotConfig(), "nutrunner", meshes=False)
    T = urdf_fk(urdf, np.zeros(6), tip="tool0")
    assert np.allclose(T[:3, 3], [0.425 + 0.3922, 0.1333 + 0.0996, 0.1625 - 0.0997], atol=1e-6)
