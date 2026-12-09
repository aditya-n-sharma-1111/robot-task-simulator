"""Work cell: MuJoCo model assembly, robot servo + differential IK, and logging."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

import mujoco
import numpy as np

from .parts import Part, Pose
from .robot import JOINTS, ROBOT_BODIES, SHOULDER_BODY, RobotConfig, robot_xml, tool_down_rotation

CONTACT_TOOL_GEOMS = {"tool_socket", "tool_peg", "tool_pad"}


def build_xml(rc: RobotConfig, tool: str, parts: List[tuple[Part, Pose]], tool_overrides=None, dt=0.001):
    body, act, tmass = robot_xml(rc, tool, tool_overrides)
    bodies, assets_xml, assets = [], [], {}
    for i, (part, pose) in enumerate(parts):
        b, a, ad = part.to_xml(pose, i)
        bodies.append(b)
        if a:
            assets_xml.append(a)
        assets.update(ad)
    xml = f"""
<mujoco model="robot_task_cell">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{dt}" integrator="implicitfast"/>
  <default>
    <joint damping="1.0" armature="0.2"/>
    <geom solref="0.004 1" solimp="0.95 0.99 0.001"/>
    <default class="robot"><geom contype="2" conaffinity="1" rgba="0.85 0.85 0.88 1"/></default>
    <default class="tool"><geom contype="2" conaffinity="1"/></default>
    <default class="env"><geom contype="1" conaffinity="3"/></default>
  </default>
  <asset>{''.join(assets_xml)}</asset>
  <worldbody>
    <light pos="0.5 0 2" dir="0 0 -1"/>
    <geom name="floor" class="env" type="plane" size="2 2 0.05" rgba="0.3 0.3 0.3 1"/>
    {body}
    {''.join(bodies)}
  </worldbody>
  <actuator>
{act}
  </actuator>
</mujoco>"""
    return xml, assets, tmass


def rot_err(R: np.ndarray, Rd: np.ndarray) -> np.ndarray:
    return 0.5 * sum(np.cross(R[:, i], Rd[:, i]) for i in range(3))


def min_jerk(s: float) -> tuple[float, float]:
    s = min(max(s, 0.0), 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5, 30 * s**2 - 60 * s**3 + 30 * s**4


@dataclass
class Log:
    t: List[float] = field(default_factory=list)
    phase: List[str] = field(default_factory=list)
    q: List[np.ndarray] = field(default_factory=list)
    qd: List[np.ndarray] = field(default_factory=list)
    tau_demand: List[np.ndarray] = field(default_factory=list)
    tau_applied: List[np.ndarray] = field(default_factory=list)
    tcp: List[np.ndarray] = field(default_factory=list)
    tcp_des: List[np.ndarray] = field(default_factory=list)
    rot_err: List[float] = field(default_factory=list)
    f_tool: List[np.ndarray] = field(default_factory=list)
    reach: List[float] = field(default_factory=list)
    ik_resid: List[float] = field(default_factory=list)
    collisions: List[dict] = field(default_factory=list)
    clearance: List[tuple] = field(default_factory=list)   # (t, phase, dist, robot_geom, env_geom)

    def arrays(self) -> Dict[str, np.ndarray]:
        return {k: np.array(v) for k, v in self.__dict__.items() if k not in ("collisions", "clearance", "phase")}


class Cell:
    def __init__(self, rc: RobotConfig, tool: str, parts: List[tuple[Part, Pose]],
                 tool_overrides: Optional[Dict] = None, dt: float = 0.001, log_every: int = 5):
        self.rc, self.tool = rc, tool
        xml, assets, self.tool_mass = build_xml(rc, tool, parts, tool_overrides, dt)
        self.m = mujoco.MjModel.from_xml_string(xml, assets)
        self.d = mujoco.MjData(self.m)
        self.dk = mujoco.MjData(self.m)  # kinematic copy for IK
        self.dt, self.log_every = dt, log_every
        self.n = 6
        self.tcp = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "tcp")
        self.tool_body = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "tool")
        self.shoulder_body = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, SHOULDER_BODY)
        def gname(g):
            n = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_GEOM, g)
            if n:
                return n
            b = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY, self.m.geom_bodyid[g]) or "world"
            return f"{b}/geom{g}"
        self.gname = gname
        robot_bodies = {mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, b)
                        for b in ROBOT_BODIES}
        self.robot_geoms = {g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] in robot_bodies}
        self.contact_geoms = {g for g in self.robot_geoms if gname(g) in CONTACT_TOOL_GEOMS}
        self.env_geoms = {g for g in range(self.m.ngeom) if self.m.geom_conaffinity[g] & 2}
        self.limits = np.array(rc.torque_limit, float)
        self.kp, self.kd, self.ki = (np.array(x, float) for x in (rc.kp, rc.kd, rc.ki))
        self.jrange = self.m.jnt_range[: self.n].copy()
        self.q0 = np.array(rc.home, float)
        self.d.qpos[: self.n] = self.q0
        mujoco.mj_forward(self.m, self.d)
        self.q_des = self.q0.copy()
        self.integ = np.zeros(self.n)
        self.R_down = tool_down_rotation()
        self.log = Log()
        self.phase = "init"
        self.k = 0
        self.ext_wrench = np.zeros(6)  # applied to tool body (world frame), e.g. tool reaction
        self.unreachable = False
        self.on_sample = None   # optional hook(cell) called at every log sample (ROS publishing)
        self._settle()

    # --------------------------------------------------------------- state
    @property
    def t(self) -> float:
        return self.d.time

    def tcp_pos(self, d=None) -> np.ndarray:
        return (d or self.d).site_xpos[self.tcp].copy()

    def tcp_rot(self, d=None) -> np.ndarray:
        return (d or self.d).site_xmat[self.tcp].reshape(3, 3).copy()

    def tool_force(self) -> np.ndarray:
        """Net contact force acting ON the tool's contact geoms (world frame)."""
        f = np.zeros(3)
        f6 = np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if g1 in self.contact_geoms or g2 in self.contact_geoms:
                if (g1 in self.robot_geoms) and (g2 in self.robot_geoms):
                    continue
                mujoco.mj_contactForce(self.m, self.d, i, f6)
                fw = c.frame.reshape(3, 3).T @ f6[:3]
                f += fw if g2 in self.contact_geoms else -fw
        return f

    def _collisions(self):
        out = []
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            g1, g2 = c.geom1, c.geom2
            rg = g1 if g1 in self.robot_geoms else (g2 if g2 in self.robot_geoms else None)
            if rg is None or rg in self.contact_geoms:
                continue
            other = g2 if rg == g1 else g1
            if other in self.robot_geoms:
                continue
            out.append(dict(t=round(self.t, 4), phase=self.phase, robot_geom=self.gname(rg),
                            env_geom=self.gname(other), depth=float(-c.dist)))
        return out

    def _clearance(self):
        best = (1.0, None, None)
        ft = np.zeros(6)
        for rg in self.robot_geoms - self.contact_geoms:
            for eg in self.env_geoms:
                dist = mujoco.mj_geomDistance(self.m, self.d, rg, eg, 0.15, ft)
                if dist < best[0]:
                    best = (dist, rg, eg)
        if best[1] is not None:
            self.log.clearance.append((self.t, self.phase, best[0], self.gname(best[1]), self.gname(best[2])))

    # ------------------------------------------------------------- control
    def _ik_step(self, p_cmd, R_cmd, v_ff):
        dk = self.dk
        dk.qpos[: self.n] = self.q_des
        mujoco.mj_kinematics(self.m, dk)
        mujoco.mj_comPos(self.m, dk)
        jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        mujoco.mj_jacSite(self.m, dk, jp, jr, self.tcp)
        J = np.vstack([jp[:, : self.n], jr[:, : self.n]])
        e = np.concatenate([p_cmd - dk.site_xpos[self.tcp], rot_err(dk.site_xmat[self.tcp].reshape(3, 3), R_cmd)])
        lam = 0.02
        Jp = J.T @ np.linalg.inv(J @ J.T + lam**2 * np.eye(6))
        dq = Jp @ (v_ff + 60.0 * e) + (np.eye(self.n) - Jp @ J) @ (2.0 * (self.q0 - self.q_des))
        dq = np.clip(dq, -np.array(self.rc.joint_speed_limit), np.array(self.rc.joint_speed_limit))
        q_new = np.clip(self.q_des + dq * self.dt, self.jrange[:, 0], self.jrange[:, 1])
        self.q_des = q_new
        return float(np.linalg.norm(e[:3])), dq

    def step(self, p_cmd, R_cmd=None, v_ff=None):
        R_cmd = self.R_down if R_cmd is None else R_cmd
        v_ff = np.zeros(6) if v_ff is None else v_ff
        resid, qd_des = self._ik_step(p_cmd, R_cmd, v_ff)
        q, qd = self.d.qpos[: self.n], self.d.qvel[: self.n]
        err = self.q_des - q
        self.integ = np.clip(self.integ + err * self.dt, -0.5 * self.limits / self.ki, 0.5 * self.limits / self.ki)
        tau = self.kp * err + self.kd * (qd_des - qd) + self.ki * self.integ + self.d.qfrc_bias[: self.n]
        applied = np.clip(tau, -self.limits, self.limits)
        self.d.ctrl[: self.n] = applied
        self.d.xfrc_applied[self.tool_body] = self.ext_wrench
        mujoco.mj_step(self.m, self.d)
        self.k += 1
        if self.k % self.log_every == 0:
            L = self.log
            L.t.append(self.t); L.phase.append(self.phase)
            L.q.append(q.copy()); L.qd.append(qd.copy())
            L.tau_demand.append(tau.copy()); L.tau_applied.append(applied.copy())
            L.tcp.append(self.tcp_pos()); L.tcp_des.append(np.array(p_cmd, float))
            L.rot_err.append(float(np.linalg.norm(rot_err(self.tcp_rot(), R_cmd))))
            L.f_tool.append(self.tool_force())
            L.reach.append(float(np.linalg.norm(self.tcp_pos() - self.d.xpos[self.shoulder_body])))
            L.ik_resid.append(resid)
            L.collisions.extend(self._collisions())
            if self.on_sample is not None:
                self.on_sample(self)
        if self.k % 50 == 0:
            self._clearance()
        return resid

    def _settle(self, T=0.3):
        p = self.tcp_pos()
        for _ in range(int(T / self.dt)):
            self.step(p)

    def move_to(self, p_goal, speed=0.25, R=None, min_T=0.3) -> bool:
        """Min-jerk Cartesian move. Returns False if the target is unreachable."""
        p0 = self.tcp_pos()
        p_goal = np.asarray(p_goal, float)
        dist = float(np.linalg.norm(p_goal - p0))
        T = max(min_T, 1.875 * dist / max(speed, 1e-3))
        n = int(T / self.dt)
        for i in range(n):
            s, ds = min_jerk((i + 1) / n)
            p = p0 + (p_goal - p0) * s
            v = np.concatenate([(p_goal - p0) * ds / T, np.zeros(3)])
            self.step(p, R, v)
        resid = 1.0
        for _ in range(int(0.15 / self.dt)):
            resid = self.step(p_goal, R)
        ok = resid < 1e-3
        if not ok:
            self.unreachable = True
        return ok

    def travel(self, p_goal, z_safe, speed=0.3) -> bool:
        """Lift to a safe plane, move across, descend (simple collision-aware transfer)."""
        p_goal = np.asarray(p_goal, float)
        p = self.tcp_pos()
        ok = True
        if p[2] < z_safe - 1e-3:
            ok &= self.move_to([p[0], p[1], z_safe], speed)
        ok &= self.move_to([p_goal[0], p_goal[1], max(z_safe, p_goal[2])], speed)
        if p_goal[2] < z_safe:
            ok &= self.move_to(p_goal, speed)
        return ok

    def hold(self, T, p=None, R=None):
        p = self.tcp_pos() if p is None else p
        for _ in range(int(T / self.dt)):
            self.step(p, R)
