"""Turn a simulated task stage into a motion a real UR5e (or URSim) can run.

Nothing in this file needs ROS, so you can read and test it on its own.

How it works, in plain words:
  1. plan_stage()  runs the stage in MuJoCo (the same physics study as always) and records
                   the arm's joint angles over time. Because our MuJoCo UR5e uses UR's own
                   kinematics, these angles mean the same pose on URSim and on a real UR5e.
  2. waypoints     we keep one sample every `dt` seconds (default 0.1 s), which is plenty
                   for a smooth trajectory and keeps messages small.
  3. lift_mm       optional safety offset: the whole path is moved up by this much (solved
                   with inverse kinematics), so a first run on a real robot cannot touch the part.
  4. Output:
       * to_urscript()   a plain UR program (.script) you can load on the teach pendant
       * the ur_bridge node sends the same waypoints to the UR ROS 2 driver as a
         FollowJointTrajectory goal and records what the robot actually did.
       * compare()      planned vs actual joint angles -> tracking error report.

URSim has no contact physics: during contact phases (wiping, insertion, tightening) the
robot just follows the path recorded in MuJoCo. Contact forces only come from MuJoCo.
"""
from __future__ import annotations

from typing import Dict, List, Optional

import mujoco
import numpy as np

from . import runner
from .robot import JOINTS, RobotConfig
from .sim import rot_err

CONTACT_WORDS = ("touch", "wipe", "insert", "search", "engage", "tighten", "seat")


def plan_stage(scn: Dict, stage_name: str, dt: float = 0.1, lift_mm: float = 0.0,
               overrides: Optional[Dict] = None) -> Dict:
    """Run one stage in MuJoCo (nominal part position) and return a joint-space plan."""
    stages = {s["name"]: s for s in scn["stages"]}
    if stage_name not in stages:
        raise KeyError(f"unknown stage '{stage_name}'. Stages: {', '.join(stages)}")
    stage = runner.deep_merge(stages[stage_name], overrides or {})
    rc = RobotConfig.from_dict(scn.get("robot", {}))
    zero = dict(fx=0.0, fy=0.0, fyaw=0.0, lx=0.0, ly=0.0)
    res, _m, cell = runner.run_stage(rc, stage, zero, keep_cell=True)
    t = np.array(cell.log.t)
    q = np.array(cell.log.q)
    phase = np.array(cell.log.phase, dtype=object)
    # resample: one waypoint every dt seconds, plus the very last sample
    idx = list(np.searchsorted(t, np.arange(t[0], t[-1], dt)))
    if idx[-1] != len(t) - 1:
        idx.append(len(t) - 1)
    idx = sorted(set(int(i) for i in idx))
    tw, qw, pw = t[idx] - t[idx[0]], q[idx].copy(), [str(p) for p in phase[idx]]
    if lift_mm:
        qw = lift_path(cell, qw, lift_mm / 1000.0)
    return dict(stage=stage_name, joint_names=list(JOINTS), t=tw.tolist(), q=qw.tolist(), phase=pw,
                dt=dt, lift_mm=lift_mm, sim_success=bool(res.success),
                contact=[any(w in p for w in CONTACT_WORDS) for p in pw])


def lift_path(cell, q: np.ndarray, dz: float, iters: int = 50) -> np.ndarray:
    """Move every waypoint up by dz metres (same tool orientation) using damped least-squares IK
    on the MuJoCo model. Used to 'air-run' a program above the part."""
    m, d = cell.m, cell.dk
    out = np.array(q, float)
    for i in range(len(out)):
        d.qpos[:6] = out[i]
        mujoco.mj_kinematics(m, d)
        p_goal = d.site_xpos[cell.tcp].copy() + [0, 0, dz]
        R_goal = d.site_xmat[cell.tcp].reshape(3, 3).copy()
        qi = out[i].copy()
        for _ in range(iters):
            d.qpos[:6] = qi
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
            mujoco.mj_jacSite(m, d, jp, jr, cell.tcp)
            J = np.vstack([jp[:, :6], jr[:, :6]])
            e = np.concatenate([p_goal - d.site_xpos[cell.tcp], rot_err(d.site_xmat[cell.tcp].reshape(3, 3), R_goal)])
            if np.linalg.norm(e) < 1e-7:
                break
            qi += J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), e)
        out[i] = qi
    return out


def velocities(plan: Dict) -> np.ndarray:
    """Joint velocities at each waypoint (finite differences, zero at both ends)."""
    t, q = np.array(plan["t"]), np.array(plan["q"])
    v = np.gradient(q, t, axis=0) if len(t) > 2 else np.zeros_like(q)
    v[0] = v[-1] = 0.0
    return v


def check_limits(plan: Dict, rc: Optional[RobotConfig] = None, time_scale: float = 1.0) -> List[str]:
    """Warn about anything a real UR5e would refuse (speed limits)."""
    rc = rc or RobotConfig()
    v = np.abs(velocities(plan)) / time_scale
    warn = []
    for j, (vmax, lim) in enumerate(zip(v.max(0), rc.joint_speed_limit)):
        if vmax > lim:
            warn.append(f"{JOINTS[j]} needs {vmax:.2f} rad/s > limit {lim:.2f}: increase time_scale")
    return warn


def to_urscript(plan: Dict, time_scale: float = 1.0, approach_speed: float = 0.5) -> str:
    """A self-contained URScript program that replays the plan.

    movej  -> go to the first waypoint at a gentle joint speed
    servoj -> follow the remaining waypoints, each reached in dt*time_scale seconds
    Load it on the pendant (Program > Advanced > Script > File) or send it with the driver."""
    dt = plan["dt"] * time_scale
    q = np.array(plan["q"])
    lines = [f"def rts_{plan['stage']}():",
             f"  # generated by robot_task_sim from MuJoCo stage '{plan['stage']}'",
             f"  # {len(q)} waypoints, {dt:.3f} s apart, lift {plan['lift_mm']} mm, time_scale {time_scale}",
             "  # URSim has no contact physics; on a real robot do a lifted 'air run' first.",
             f"  textmsg(\"rts: moving to start of {plan['stage']}\")",
             f"  movej([{', '.join(f'{a:.5f}' for a in q[0])}], a=1.0, v={approach_speed})"]
    last_phase = None
    for qi, ph in zip(q[1:], plan["phase"][1:]):
        if ph != last_phase:
            lines.append(f"  textmsg(\"rts: {ph}\")")
            last_phase = ph
        lines.append(f"  servoj([{', '.join(f'{a:.5f}' for a in qi)}], 0, 0, {dt:.3f}, 0.1, 300)")
    lines += ["  stopj(2.0)", "  textmsg(\"rts: done\")", "end", f"rts_{plan['stage']}()", ""]
    return "\n".join(lines)


def compare(plan: Dict, t_actual, q_actual, time_scale: float = 1.0, t_offset: float = 0.0) -> Dict:
    """Planned vs measured joint angles. t_actual is seconds since the plan started on the robot."""
    t_plan = np.array(plan["t"]) * time_scale + t_offset
    qp = np.array(plan["q"])
    ta, qa = np.asarray(t_actual, float), np.asarray(q_actual, float)
    keep = (ta >= t_plan[0]) & (ta <= t_plan[-1])
    if keep.sum() < 2:
        return dict(samples=int(keep.sum()), note="not enough overlapping samples")
    ta, qa = ta[keep], qa[keep]
    qi = np.stack([np.interp(ta, t_plan, qp[:, j]) for j in range(6)], 1)
    err = np.abs(qa - qi)
    return dict(samples=int(len(ta)),
                max_err_deg={j: round(float(np.degrees(e)), 3) for j, e in zip(JOINTS, err.max(0))},
                rms_err_deg={j: round(float(np.degrees(np.sqrt((e ** 2).mean()))), 3) for j, e in zip(JOINTS, err.T)})
