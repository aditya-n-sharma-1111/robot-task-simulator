"""Bolting: locate bolt, engage socket, hold axial force, resist nutrunner
reaction torque while tightening, retract.

The nutrunner's reaction torque is applied to the tool body, so the arm has to
hold it through its joints exactly like an arm carrying a handheld-style tool
with no reaction bar. That is usually the bolting weak point."""
from __future__ import annotations

import numpy as np

from ..sim import Cell
from .common import ForceZ, TaskResult, touch_down

DEFAULTS = dict(torque_nm=12.0, axial_force_n=40.0, rundown_s=0.8, hold_s=0.4,
                socket_capture_mm=1.5, approach_h=0.06, speed=0.3, drift_tol_mm=1.0,
                angle_tol_deg=1.0, camout_ratio=0.3)


def run(cell: Cell, bolts_true, bolts_belief, params) -> TaskResult:
    P = {**DEFAULTS, **(params or {})}
    t0 = cell.t
    items, events = [], []
    for i, (bt, bb) in enumerate(zip(bolts_true, bolts_belief)):
        it = dict(id=f"bolt{i}", ok=True, issues=[])
        cell.phase = f"bolt{i}:approach"
        if not cell.travel(bb + [0, 0, P["approach_h"]], P.get("z_safe", bb[2] + P["approach_h"]), P["speed"]):
            it["ok"] = False; it["issues"].append("unreachable")
            events.append(dict(kind="unreachable", where=it["id"], value=None))
            items.append(it); continue
        cell.phase = f"bolt{i}:engage"
        cell.move_to(bb + [0, 0, 0.008], P["speed"] / 3)
        touched, _ = touch_down(cell, bb[:2], bb[2] + 0.008, 5.0, speed=0.02)
        mis = float(np.linalg.norm(cell.tcp_pos()[:2] - bt[:2])) * 1000
        it["misalign_mm"] = round(mis, 3)
        if mis > P["socket_capture_mm"] or not touched:
            it["ok"] = False; it["issues"].append("socket_miss")
            events.append(dict(kind="socket_miss", where=it["id"], value=mis, limit=P["socket_capture_mm"]))
        # press + tighten under force control
        fl = ForceZ(cell, P["axial_force_n"])
        p_ref = cell.tcp_pos()
        n_run, n_hold = int(P["rundown_s"] / cell.dt), int(P["hold_s"] / cell.dt)
        drift, ang, fz_min, sat = 0.0, 0.0, 1e9, 0
        cell.phase = f"bolt{i}:tighten"
        for k in range(int(0.3 / cell.dt) + n_run + n_hold):
            ramp = 0.0 if k < 0.3 / cell.dt else min(1.0, (k - 0.3 / cell.dt) / n_run)
            cell.ext_wrench = np.array([0, 0, 0, 0, 0, P["torque_nm"] * ramp])
            z = fl.update()
            cell.step(np.array([p_ref[0], p_ref[1], z]))
            if ramp > 0:
                drift = max(drift, float(np.linalg.norm(cell.tcp_pos()[:2] - p_ref[:2])) * 1000)
                ang = max(ang, cell.log.rot_err[-1] if cell.log.rot_err else 0.0)
                fz_min = min(fz_min, fl.fz)
                sat += int(np.any(np.abs(cell.d.ctrl[:6]) >= cell.limits - 1e-6))
        cell.ext_wrench = np.zeros(6)
        it.update(drift_mm=round(drift, 3), angle_dev_deg=round(np.degrees(ang), 3),
                  min_axial_n=round(fz_min, 1), torque_sat_ms=sat)
        if sat:
            it["ok"] = False; it["issues"].append("joint_torque_saturation")
            events.append(dict(kind="torque_saturation", where=it["id"], value=sat))
        if drift > P["drift_tol_mm"] or np.degrees(ang) > P["angle_tol_deg"]:
            it["ok"] = False; it["issues"].append("tool_deflection")
            events.append(dict(kind="tool_deflection", where=it["id"], value=drift, angle=np.degrees(ang)))
        if fz_min < P["camout_ratio"] * P["axial_force_n"]:
            it["ok"] = False; it["issues"].append("cam_out_risk")
            events.append(dict(kind="cam_out", where=it["id"], value=fz_min))
        cell.phase = f"bolt{i}:retract"
        cell.move_to(cell.tcp_pos() + [0, 0, P["approach_h"]], P["speed"])
        items.append(it)
    ok = all(i["ok"] for i in items)
    return TaskResult("bolting", ok, cell.t - t0, items,
                      dict(torque_nm=P["torque_nm"], axial_force_n=P["axial_force_n"],
                           tool_mass_kg=cell.tool_mass), events)
