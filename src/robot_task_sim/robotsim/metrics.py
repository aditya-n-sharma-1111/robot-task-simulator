"""Turn a cell log into numbers that map onto hardware specs."""
from __future__ import annotations

import csv
from collections import Counter
from typing import Dict

import numpy as np

from .robot import JOINTS
from .sim import Cell


def summarize(cell: Cell) -> Dict:
    L = cell.log
    A = L.arrays()
    ph = np.array(L.phase)
    tau_all = np.abs(A["tau_demand"])
    # torque requirement excludes any motion phase that had an unintended collision (and the one after):
    # a real arm would protective-stop there; collisions are reported separately.
    t = A["t"]
    bad_phases = {c["phase"] for c in L.collisions}
    seq = [p for i, p in enumerate(L.phase) if i == 0 or p != L.phase[i - 1]]
    bad_phases |= {seq[i + 1] for i, p in enumerate(seq[:-1]) if p in bad_phases}  # recovery after contact
    clean = np.array([p not in bad_phases for p in L.phase], bool)
    for c in L.collisions:
        clean &= np.abs(t - c["t"]) > 0.15
    tau = tau_all[clean] if clean.any() else tau_all
    qd = np.abs(A["qd"])
    free = np.array([not any(k in p for k in ("tighten", "insert", "search", "touch", "wipe", "engage")) for p in ph])
    track = np.linalg.norm(A["tcp"] - A["tcp_des"], axis=1) * 1000
    fmag = np.linalg.norm(A["f_tool"], axis=1)
    pairs = Counter((c["robot_geom"], c["env_geom"], c["phase"].split(":")[-1]) for c in L.collisions)
    clr = min(L.clearance, key=lambda x: x[2]) if L.clearance else None
    lim = cell.limits
    return dict(
        duration_s=round(float(A["t"][-1] - A["t"][0]), 3),
        joint_peak_torque=dict(zip(JOINTS, np.round(tau.max(0), 2).tolist())),
        joint_rms_torque=dict(zip(JOINTS, np.round(np.sqrt((tau**2).mean(0)), 2).tolist())),
        joint_utilization=dict(zip(JOINTS, np.round(tau.max(0) / lim, 3).tolist())),
        joint_peak_speed=dict(zip(JOINTS, np.round(qd.max(0), 3).tolist())),
        saturation_samples=int((tau >= lim - 1e-6).any(1).sum()),
        joint_peak_torque_in_collision=dict(zip(JOINTS, np.round(tau_all.max(0), 2).tolist())),
        max_reach_m=round(float(A["reach"].max()), 4),
        max_track_err_free_mm=round(float(track[free].max()) if free.any() else 0.0, 3),
        max_track_err_contact_mm=round(float(track[~free].max()) if (~free).any() else 0.0, 3),
        peak_tool_force_n=round(float(fmag.max()), 2),
        peak_tool_force_axis_n=np.round(np.abs(A["f_tool"]).max(0), 2).tolist(),
        collisions=[dict(robot_geom=a, env_geom=b, phase=c, samples=n) for (a, b, c), n in pairs.items()],
        min_clearance_mm=round(clr[2] * 1000, 2) if clr else None,
        min_clearance_where=dict(phase=clr[1], robot_geom=clr[3], env_geom=clr[4]) if clr else None,
        tool_mass_kg=cell.tool_mass,
    )


def write_csv(cell: Cell, path: str):
    A = cell.log.arrays()
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "phase"] + [f"q_{j}" for j in JOINTS] + [f"tau_{j}" for j in JOINTS]
                   + ["tcp_x", "tcp_y", "tcp_z", "des_x", "des_y", "des_z", "fx", "fy", "fz", "reach"])
        for i in range(len(A["t"])):
            w.writerow([round(A["t"][i], 4), cell.log.phase[i]] + np.round(A["q"][i], 5).tolist()
                       + np.round(A["tau_demand"][i], 3).tolist() + np.round(A["tcp"][i], 5).tolist()
                       + np.round(A["tcp_des"][i], 5).tolist() + np.round(A["f_tool"][i], 3).tolist()
                       + [round(float(A["reach"][i]), 4)])
