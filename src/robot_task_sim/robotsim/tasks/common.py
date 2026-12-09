"""Shared building blocks: force-controlled motion (admittance on top of the
position-controlled arm, the way most cobot "force modes" work)."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List

import numpy as np

from ..sim import Cell


@dataclass
class TaskResult:
    task: str
    success: bool
    duration_s: float
    items: List[Dict] = field(default_factory=list)       # per bolt / hole / pass
    summary: Dict = field(default_factory=dict)
    events: List[Dict] = field(default_factory=list)      # raw weak-point evidence


class ForceZ:
    """Regulates contact force along world z by moving the z set-point."""

    def __init__(self, cell: Cell, f_des: float, gain=0.0015, alpha=0.08, vmax=0.03):
        self.c, self.f_des, self.gain, self.alpha, self.vmax = cell, f_des, gain, alpha, vmax
        self.fz = 0.0
        self.z_cmd = cell.tcp_pos()[2]

    def update(self) -> float:
        f = self.c.tool_force()
        self.fz = (1 - self.alpha) * self.fz + self.alpha * f[2]
        dz = -self.gain * (self.f_des - self.fz)
        self.z_cmd += float(np.clip(dz, -self.vmax, self.vmax)) * self.c.dt
        return self.z_cmd


def touch_down(cell: Cell, xy, z_start, f_touch, speed=0.01, z_floor=-0.05, timeout=4.0):
    """Descend until contact force exceeds f_touch. Returns (touched, z)."""
    z = z_start
    fz = 0.0
    for _ in range(int(timeout / cell.dt)):
        z = max(z - speed * cell.dt, z_floor)
        cell.step(np.array([xy[0], xy[1], z]))
        if z <= z_floor and abs(cell.tcp_pos()[2] - z_floor) < 2e-4:
            return False, cell.tcp_pos()[2]
        fz = 0.9 * fz + 0.1 * cell.tool_force()[2]
        if fz > f_touch:
            return True, cell.tcp_pos()[2]
    return False, cell.tcp_pos()[2]
