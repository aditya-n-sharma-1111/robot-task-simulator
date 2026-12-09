"""URDF for the UR5e + tool, so ROS tools (robot_state_publisher, RViz, MoveIt 2)
see exactly the kinematics that MuJoCo simulates.

Link and joint names are the same as in UR's official ur_description package
(base_link, shoulder_link, ... wrist_3_link, flange, tool0). That means TF frames
from this simulation and from the real UR driver / URSim have the same names.

If ur_description is installed (`sudo apt install ros-humble-ur`), the real UR5e
meshes are used for the RViz picture. Otherwise simple cylinders are drawn.
The kinematics are identical either way (test/test_urdf_matches_mujoco.py checks it).
"""
from __future__ import annotations

import numpy as np

from .robot import JOINTS, LINKS, PI, TOOLS, UR5E, RobotConfig

TCP_Z = {"nutrunner": 0.20, "gripper_peg": 0.13, "cleaning_pad": 0.112}

# Visual mesh origins (xyz, rpy) per link, from ur_description urdf/ur_macro.xacro
# ("legacy" offsets, which are the ones the UR5e uses).
MESH_ORIGIN = {
    "base_link_inertia": ((0, 0, 0), (0, 0, PI)),
    "shoulder_link": ((0, 0, 0), (0, 0, PI)),
    "upper_arm_link": ((0, 0, 0.138), (PI / 2, 0, -PI / 2)),
    "forearm_link": ((0, 0, 0.007), (PI / 2, 0, -PI / 2)),
    "wrist_1_link": ((0, 0, -0.127), (PI / 2, 0, 0)),
    "wrist_2_link": ((0, 0, -0.0997), (0, 0, 0)),
    "wrist_3_link": ((0, -0.0005, -0.0989), (PI / 2, 0, 0)),
}
MESH_FILE = {"base_link_inertia": "base", "shoulder_link": "shoulder", "upper_arm_link": "upperarm",
             "forearm_link": "forearm", "wrist_1_link": "wrist1", "wrist_2_link": "wrist2", "wrist_3_link": "wrist3"}


def _v(x) -> str:
    return " ".join(f"{float(a):.10g}" for a in x)


def have_ur_description() -> bool:
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory("ur_description")
        return True
    except Exception:
        return False


def _visual(link: str, idx, meshes: bool) -> str:
    """Mesh visual if ur_description is available, else the collision capsules as cylinders."""
    if meshes and link in MESH_FILE:
        xyz, rpy = MESH_ORIGIN[link]
        return (f'\n    <visual><origin xyz="{_v(xyz)}" rpy="{_v(rpy)}"/><geometry>'
                f'<mesh filename="package://ur_description/meshes/ur5e/visual/{MESH_FILE[link]}.dae"/></geometry></visual>')
    if idx is None:   # base
        return ('\n    <visual><origin xyz="0 0 0.05"/><geometry><cylinder radius="0.075" length="0.1"/></geometry>'
                '<material name="ur_grey"><color rgba="0.5 0.5 0.55 1"/></material></visual>')
    out = []
    for r, a, b in UR5E["capsules"][idx]:
        a, b = np.array(a, float), np.array(b, float)
        mid, d = (a + b) / 2, b - a
        n = float(np.linalg.norm(d))
        # turn the cylinder's Z axis onto the capsule direction (capsules here lie along x, y or z)
        if n < 1e-9 or abs(d[2]) > 0.99 * n:
            rpy = (0, 0, 0)
        elif abs(d[0]) > abs(d[1]):
            rpy = (0, PI / 2, 0)
        else:
            rpy = (PI / 2, 0, 0)
        out.append(f'\n    <visual><origin xyz="{_v(mid)}" rpy="{_v(rpy)}"/><geometry>'
                   f'<cylinder radius="{r}" length="{n + 2 * r:.4f}"/></geometry>'
                   f'<material name="ur_light"><color rgba="0.85 0.85 0.88 1"/></material></visual>')
    return "".join(out)


def make_urdf(rc: RobotConfig, tool: str = "nutrunner", meshes: bool | None = None) -> str:
    if meshes is None:
        meshes = have_ur_description()
    d = UR5E
    bx, by, bz = rc.base_pos
    out = [f'<?xml version="1.0"?>\n<robot name="{rc.name}">', '\n  <link name="world"/>',
           f'\n  <joint name="world_to_base" type="fixed"><parent link="world"/><child link="base_link"/>'
           f'<origin xyz="{bx} {by} {bz}"/></joint>',
           '\n  <link name="base_link"/>',
           f'\n  <link name="base_link_inertia">{_visual("base_link_inertia", None, meshes)}'
           f'\n    <inertial><origin xyz="0 0 0.05"/><mass value="{d["base_mass"]}"/>'
           '<inertia ixx="0.0044" iyy="0.0044" izz="0.0072" ixy="0" ixz="0" iyz="0"/></inertial>\n  </link>',
           '\n  <joint name="base_link-base_link_inertia" type="fixed"><parent link="base_link"/>'
           f'<child link="base_link_inertia"/><origin xyz="0 0 0" rpy="0 0 {PI}"/></joint>']
    parent = "base_link_inertia"
    for i, (link, joint) in enumerate(zip(LINKS, JOINTS)):
        xyz, rpy = d["kinematics"][i]
        lim = d["joint_range"][i]
        I = d["inertia"][i]
        out.append(f'\n  <link name="{link}">{_visual(link, i, meshes)}'
                   f'\n    <inertial><origin xyz="{_v(d["cog"][i])}" rpy="{_v(d["inertia_rpy"][i])}"/>'
                   f'<mass value="{d["mass"][i]}"/><inertia ixx="{I[0]}" iyy="{I[1]}" izz="{I[2]}" '
                   f'ixy="{I[3]}" ixz="{I[4]}" iyz="{I[5]}"/></inertial>\n  </link>')
        out.append(f'\n  <joint name="{joint}" type="revolute"><parent link="{parent}"/><child link="{link}"/>'
                   f'<origin xyz="{_v(xyz)}" rpy="{_v(rpy)}"/><axis xyz="0 0 1"/>'
                   f'<limit lower="{-lim:.6f}" upper="{lim:.6f}" effort="{rc.torque_limit[i]}" '
                   f'velocity="{rc.joint_speed_limit[i]}"/></joint>')
        parent = link
    # Same helper frames as ur_description: flange (X out of the flange) and tool0 (Z out of the flange)
    out.append('\n  <link name="flange"/>\n  <joint name="wrist_3-flange" type="fixed"><parent link="wrist_3_link"/>'
               f'<child link="flange"/><origin xyz="0 0 0" rpy="0 {-PI/2} {-PI/2}"/></joint>')
    out.append('\n  <link name="tool0"/>\n  <joint name="flange-tool0" type="fixed"><parent link="flange"/>'
               f'<child link="tool0"/><origin xyz="0 0 0" rpy="{PI/2} 0 {PI/2}"/></joint>')
    # Our process tool, hung on tool0, and its tool centre point (TCP)
    tz, tm = TCP_Z[tool], TOOLS[tool]["mass"]
    out.append(f'\n  <link name="tool"><visual><origin xyz="0 0 {tz/2}"/><geometry><cylinder radius="0.03" length="{tz}"/>'
               '</geometry><material name="tool_mat"><color rgba="0.25 0.3 0.35 1"/></material></visual>'
               f'<inertial><origin xyz="0 0 {tz/2}"/><mass value="{tm}"/>'
               f'<inertia ixx="{tm*0.01}" iyy="{tm*0.01}" izz="{tm*0.005}" ixy="0" ixz="0" iyz="0"/></inertial></link>')
    out.append('\n  <joint name="tool0-tool" type="fixed"><parent link="tool0"/><child link="tool"/>'
               '<origin xyz="0 0 0"/></joint>')
    out.append(f'\n  <link name="tcp"/>\n  <joint name="tool_tcp" type="fixed"><parent link="tool"/><child link="tcp"/>'
               f'<origin xyz="0 0 {tz}"/></joint>')
    out.append("\n</robot>\n")
    return "".join(out)
