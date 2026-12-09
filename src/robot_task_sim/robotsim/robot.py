"""Universal Robots UR5e model for MuJoCo, plus the tool definitions.

Where the numbers come from (so you can check them yourself):
  * Kinematics (where each joint sits and how it is turned) are copied from the
    official ROS package ur_description, file config/ur5e/default_kinematics.yaml.
    These are exactly the numbers the UR ROS 2 driver and URSim use, so a joint
    angle computed here means the same arm pose on URSim and on a real UR5e.
  * Masses, centres of mass and inertias: ur_description config/ur5e/physical_parameters.yaml.
  * Joint limits (150/150/150/28/28/28 Nm, 180 deg/s): ur_description config/ur5e/joint_limits.yaml
    (taken from the UR5e user manual).
  * Collision shapes: capsules fitted around ur_description's ur5e collision meshes, so
    MuJoCo can compute distances and contacts fast.

Frames follow ur_description: world == ROS "base_link" of the robot, X forward.
Every joint turns about the local Z axis of its child link (that is the ROS-Industrial
convention, and why all the <joint> elements below have axis="0 0 1").
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List

import numpy as np

# Joint names are the official UR names. The UR ROS 2 driver publishes and accepts
# exactly these names, so our /joint_states and trajectories plug straight into it.
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
LINKS = ["shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"]
PI = float(np.pi)

# ---------------------------------------------------------------------------
# UR5e data (copied from ur_description, humble branch)
# ---------------------------------------------------------------------------
UR5E = dict(
    # (xyz, rpy) of each joint relative to its parent link: default_kinematics.yaml
    kinematics=[
        ((0, 0, 0.1625), (0, 0, 0)),                    # shoulder_pan  : base_link_inertia -> shoulder_link
        ((0, 0, 0), (PI / 2, 0, 0)),                     # shoulder_lift : shoulder_link -> upper_arm_link
        ((-0.425, 0, 0), (0, 0, 0)),                     # elbow         : upper_arm_link -> forearm_link
        ((-0.3922, 0, 0.1333), (0, 0, 0)),               # wrist_1       : forearm_link -> wrist_1_link
        ((0, -0.0997, 0), (PI / 2, 0, 0)),               # wrist_2       : wrist_1_link -> wrist_2_link
        ((0, 0.0996, 0), (PI / 2, PI, PI)),              # wrist_3       : wrist_2_link -> wrist_3_link
    ],
    mass=[3.761, 8.058, 2.846, 1.37, 1.3, 0.365],        # physical_parameters.yaml
    base_mass=4.0,
    cog=[(0.0, -0.00193, -0.02561), (-0.2125, 0.0, 0.11336), (-0.2422, 0.0, 0.0265),
         (0.0, -0.01634, -0.0018), (0.0, 0.01634, -0.0018), (0.0, 0.0, -0.001159)],
    inertia_rpy=[(PI / 2, 0, 0), (0, 0, 0), (0, 0, 0), (PI / 2, 0, 0), (-PI / 2, 0, 0), (0, 0, 0)],
    # ixx iyy izz ixy ixz iyz
    inertia=[(0.00700210, 0.00648091, 0.00657286, 0.00000073, -0.00001053, 0.00049994),
             (0.01505885, 0.33388086, 0.33247207, -0.00005400, 0.00000563, -0.00000181),
             (0.00399632, 0.07879254, 0.07848510, -0.00001365, 0.00137272, -0.00000660),
             (0.00165491, 0.00135962, 0.00126279, -0.00000282, -0.00000438, 0.00010157),
             (0.00135617, 0.00127827, 0.00096614, -0.00000274, 0.00000444, -0.00005048),
             (0.00018694, 0.00018908, 0.00025756, 0.00000006, -0.00000017, -0.00000092)],
    # position limits (rad): elbow is +-pi in ur_description, the rest +-2pi
    joint_range=[2 * PI, 2 * PI, PI, 2 * PI, 2 * PI, 2 * PI],
    # Collision capsules per link: (radius, from_xyz, to_xyz), fitted to the collision meshes
    capsules=[
        [(0.060, (0, 0, -0.004), (0, 0, 0.012))],
        [(0.060, (0, 0, 0.138), (-0.425, 0, 0.138)), (0.060, (0, 0, 0.12), (0, 0, 0.15)),
         (0.060, (-0.425, 0, 0.12), (-0.425, 0, 0.15))],
        [(0.058, (0, 0, 0.0), (0, 0, 0.002)), (0.040, (-0.05, 0, 0.007), (-0.392, 0, 0.007))],
        [(0.039, (0, 0, -0.035), (0, 0, 0.0)), (0.039, (0, -0.016, 0), (0, 0.017, 0))],
        [(0.039, (0, 0, -0.007), (0, 0, 0.0)), (0.039, (0, -0.018, 0), (0, 0.014, 0))],
        [(0.038, (0, 0, -0.038), (0, 0, -0.008))],
    ],
)


def rpy_to_quat(rpy) -> np.ndarray:
    """URDF roll-pitch-yaw (fixed X, then Y, then Z) -> quaternion w x y z (what MuJoCo wants)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r / 2), np.sin(r / 2), np.cos(p / 2), np.sin(p / 2), np.cos(y / 2), np.sin(y / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def _rpy_to_mat(rpy) -> np.ndarray:
    r, p, y = rpy
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _inertia_in_link(t, rpy):
    """ur_description gives each inertia tensor in a rotated frame; turn it into the link frame
    (I_link = R I R^T) and return MuJoCo's order: ixx iyy izz ixy ixz iyz."""
    ixx, iyy, izz, ixy, ixz, iyz = t
    I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
    R = _rpy_to_mat(rpy)
    J = R @ I @ R.T
    return [J[0, 0], J[1, 1], J[2, 2], J[0, 1], J[0, 2], J[1, 2]]


def _f(v) -> str:
    return " ".join(f"{float(x):.10g}" for x in v)


@dataclass
class RobotConfig:
    """Everything about the arm that the study needs. Defaults = a stock UR5e.

    You can still override any field from the scenario's `robot:` block, e.g. to model a
    derated arm (lower torque_limit) or a different mounting position (base_pos)."""
    name: str = "ur5e"
    model: str = "ur5e"                 # only ur5e kinematics are built in
    base_pos: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    torque_limit: List[float] = field(default_factory=lambda: [150, 150, 150, 28, 28, 28])
    joint_speed_limit: List[float] = field(default_factory=lambda: [PI] * 6)    # 180 deg/s
    rated_payload_kg: float = 5.0
    rated_reach_m: float = 0.85
    repeatability_mm: float = 0.03
    # Start posture: elbow up, tool pointing straight down, flange ~0.5 m above the floor
    # and 0.5 m in front of the base (found with a small IK solve, see docs/LEARNING_GUIDE.md).
    home: List[float] = field(default_factory=lambda: [-0.27, -1.59, 1.56, -1.54, -1.571, 1.30])
    # joint servo gains (PID), stiff like an industrial position controller
    kp: List[float] = field(default_factory=lambda: [4000, 4000, 3000, 800, 800, 500])
    kd: List[float] = field(default_factory=lambda: [200, 200, 150, 30, 30, 15])
    ki: List[float] = field(default_factory=lambda: [8000, 8000, 6000, 1600, 1600, 1000])

    @classmethod
    def from_dict(cls, d: Dict) -> "RobotConfig":
        c = cls()
        for k, v in (d or {}).items():
            if not hasattr(c, k):
                raise KeyError(f"unknown robot parameter: {k}")
            setattr(c, k, v)
        if c.model != "ur5e":
            raise ValueError(f"robot model '{c.model}' not supported (only 'ur5e')")
        return c


# --------------------------------------------------------------------------
# Tools. Each tool is a body hung under the flange; its geoms use class "tool"
# so contacts with the workpiece are classed as intended (not collisions).
# `tcp` is the tool centre point; tool z points away from the flange.
# --------------------------------------------------------------------------
TOOLS = {
    "nutrunner": dict(
        mass=2.5,
        desc="inline nutrunner with socket",
        xml="""
          <geom name="tool_body" class="tool" type="cylinder" size="{r} 0.08" pos="0 0 0.08" mass="{mass}" rgba="0.2 0.2 0.25 1"/>
          <geom name="tool_socket" class="tool" type="box" size="0.011 0.011 0.02" pos="0 0 0.18" mass="0.1" rgba="0.6 0.6 0.6 1"/>
          <site name="tcp" pos="0 0 0.20" size="0.004"/>""",
        params=dict(r=0.03),
    ),
    "gripper_peg": dict(
        mass=0.9,
        desc="parallel gripper holding a square pin",
        xml="""
          <geom name="tool_body" class="tool" type="box" size="0.045 0.03 0.03" pos="0 0 0.03" mass="{mass}" rgba="0.3 0.3 0.35 1"/>
          <geom name="tool_peg" class="tool" type="box" size="{peg_half} {peg_half} 0.035" pos="0 0 0.095" mass="{peg_mass}" rgba="0.85 0.6 0.2 1" friction="0.25 0.005 0.0001"/>
          <site name="tcp" pos="0 0 0.13" size="0.004"/>""",
        params=dict(peg_half=0.008, peg_mass=0.3),
    ),
    "cleaning_pad": dict(
        mass=1.5,
        desc="compliant cleaning / wiping spindle with pad",
        xml="""
          <geom name="tool_body" class="tool" type="cylinder" size="{body_r} 0.05" pos="0 0 0.05" mass="{mass}" rgba="0.25 0.35 0.3 1"/>
          <geom name="tool_pad" class="tool" type="cylinder" size="{pad_r} 0.006" pos="0 0 0.106" mass="0.1" rgba="0.3 0.6 0.9 1" friction="0.4 0.005 0.0001" solref="0.03 1"/>
          <site name="tcp" pos="0 0 0.112" size="0.004"/>""",
        params=dict(pad_r=0.03, body_r=0.035),
    ),
}


def tool_xml(tool: str, overrides: Dict | None = None) -> tuple[str, float]:
    t = TOOLS[tool]
    p = dict(mass=t["mass"], **t["params"])
    p.update(overrides or {})
    if tool == "cleaning_pad" and "pad_r" in (overrides or {}) and "body_r" not in overrides:
        p["body_r"] = max(0.015, p["pad_r"] + 0.005)   # spindle scales with pad
    total = float(p["mass"]) + float(p.get("peg_mass", 0.0)) + 0.1
    return t["xml"].format(**p), total


def robot_xml(rc: RobotConfig, tool: str, tool_overrides: Dict | None = None) -> tuple[str, str, float]:
    """Return (worldbody xml, actuator xml, tool mass) for a UR5e carrying `tool`.

    The body tree is built from the UR5E table above: one <body> per link, nested
    like the real arm (base -> shoulder -> upper arm -> forearm -> wrist 1/2/3 -> tool)."""
    d = UR5E
    bx, by, bz = rc.base_pos
    txml, tmass = tool_xml(tool, tool_overrides)
    # base_link -> base_link_inertia is a fixed 180 deg turn about Z in ur_description
    open_tags = [f'<body name="base_link" pos="{bx} {by} {bz}">',
                 f'<body name="base_link_inertia" quat="{_f(rpy_to_quat((0, 0, PI)))}">',
                 f'<inertial pos="0 0 0.05" mass="{d["base_mass"]}" diaginertia="0.0044 0.0044 0.0072"/>',
                 '<geom name="base_g" type="cylinder" size="0.075 0.05" pos="0 0 0.05" contype="0" conaffinity="0" rgba="0.5 0.5 0.55 1"/>']
    for i, (link, joint) in enumerate(zip(LINKS, JOINTS)):
        xyz, rpy = d["kinematics"][i]
        lim = d["joint_range"][i]
        I = _inertia_in_link(d["inertia"][i], d["inertia_rpy"][i])
        geoms = "".join(
            f'<geom name="{link}_c{k}" class="robot" type="capsule" size="{r}" fromto="{_f(a)} {_f(b)}"/>'
            for k, (r, a, b) in enumerate(d["capsules"][i]))
        open_tags.append(
            f'<body name="{link}" pos="{_f(xyz)}" quat="{_f(rpy_to_quat(rpy))}">'
            f'<joint name="{joint}" axis="0 0 1" range="{-lim:.6f} {lim:.6f}"/>'
            f'<inertial pos="{_f(d["cog"][i])}" mass="{d["mass"][i]}" fullinertia="{_f(I)}"/>{geoms}')
    # The tool hangs on the flange. In ur_description the flange frame "tool0" is the
    # wrist_3_link frame itself (Z out of the flange), so no extra offset is needed.
    body = "\n".join(open_tags) + f'\n<body name="tool" pos="0 0 0">{txml}\n</body>' + "</body>" * (len(LINKS) + 2)
    act = "\n".join(
        f'    <motor name="m_{j}" joint="{j}" ctrllimited="true" ctrlrange="-{lim*3} {lim*3}"/>'
        for j, lim in zip(JOINTS, rc.torque_limit)
    )
    # ctrlrange is 3x the rated limit so we can *measure demand beyond capability*;
    # the controller clips to the rated limit itself and logs saturation.
    return body, act, tmass


ROBOT_BODIES = LINKS + ["tool"]           # bodies that count as "the robot" for collisions
SHOULDER_BODY = "upper_arm_link"    # reach is measured from the shoulder-lift axis


def tool_down_rotation() -> np.ndarray:
    """Tool z pointing at world -z, tool x along world -x."""
    return np.array([[-1.0, 0, 0], [0, 1.0, 0], [0, 0, -1.0]])
