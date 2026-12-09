"""Cleaning / wiping: force-controlled raster over a surface region, routing
around obstacles (bosses, brackets) on assembled parts."""
from __future__ import annotations

import numpy as np

from ..parts import Pose, _rotz
from ..sim import Cell
from .common import ForceZ, TaskResult, touch_down

DEFAULTS = dict(normal_force_n=15.0, band=0.4, speed=0.08, spacing_ratio=1.5, approach_h=0.03,
                travel_speed=0.3, grid_mm=3.0, coverage_target=0.95,
                force_gain=0.0015, force_filter=0.08)   # admittance loop: z gain (m/s per N), force low-pass


def _segments(x0, x1, y, obstacles, margin):
    """Split a raster line at y into segments that avoid obstacle keep-outs."""
    cuts = []
    for (ox, oy, hx, hy, _h) in obstacles:
        if abs(y - oy) < hy + margin:
            cuts.append((ox - hx - margin, ox + hx + margin))
    segs, cur = [], x0
    for a, b in sorted(cuts):
        if a > cur:
            segs.append((cur, min(a, x1)))
        cur = max(cur, b)
    if cur < x1:
        segs.append((cur, x1))
    return [s for s in segs if s[1] - s[0] > 0.005]


def run(cell: Cell, part, pose_true: Pose, pose_belief: Pose, pad_r: float, params, envelope_r: float = 0.0) -> TaskResult:
    P = {**DEFAULTS, **(params or {})}
    xmin, xmax, ymin, ymax, ztop = part.features["clean_region"][0]
    obstacles = part.features.get("obstacles", [])
    margin = max(pad_r, envelope_r) + 0.004
    step = 2 * pad_r / P["spacing_ratio"]
    y0, y1 = ymin + pad_r * 0.8, ymax - pad_r * 0.8
    ys = np.linspace(y0, y1, max(2, int(np.ceil((y1 - y0) / step)) + 1))
    z_safe = ztop + pose_belief.pos[2] + max([o[4] for o in obstacles] + [0.0]) + P["approach_h"]
    t0 = cell.t
    contact_xy, forces = [], []
    items, events = [], []
    lo, hi = P["normal_force_n"] * (1 - P["band"]), P["normal_force_n"] * (1 + P["band"])
    to_w = lambda pl: pose_belief.apply(pl)
    for li, y in enumerate(ys):
        for si, (a, b) in enumerate(_segments(xmin + pad_r * 0.8, xmax - pad_r * 0.8, y, obstacles, margin)):
            tag = f"pass{li}.{si}"
            pa, pb = to_w([a, y, ztop]), to_w([b, y, ztop])
            cell.phase = f"{tag}:travel"
            if not cell.travel(pa + [0, 0, P["approach_h"]], z_safe, P["travel_speed"]):
                events.append(dict(kind="unreachable", where=tag)); continue
            cell.move_to(pa + [0, 0, 0.005], P["travel_speed"] / 3)
            cell.phase = f"{tag}:touch"
            touch_down(cell, pa[:2], pa[2] + 0.005, P["normal_force_n"] * 0.5, speed=0.02)
            # force loop; its filter/gain are tunable per robot (a heavier arm needs a calmer loop)
            fl = ForceZ(cell, P["normal_force_n"], gain=P["force_gain"], alpha=P["force_filter"])
            f_meas = fl.fz   # what we REPORT: always the same 0.08 filter, so robots compare fairly
            L = float(np.linalg.norm(pb - pa))
            n = int(L / P["speed"] / cell.dt)
            cell.phase = f"{tag}:wipe"
            for k in range(n):
                p = pa + (pb - pa) * (k + 1) / n
                z = fl.update()
                cell.step(np.array([p[0], p[1], z]))
                f_meas = 0.92 * f_meas + 0.08 * cell.tool_force()[2]
                if k % 10 == 0:
                    forces.append(f_meas)
                    if lo <= f_meas <= hi:
                        contact_xy.append(cell.tcp_pos()[:2].copy())
            cell.phase = f"{tag}:lift"
            cell.move_to(cell.tcp_pos() + [0, 0, P["approach_h"]], P["travel_speed"])
    cell.travel(cell.tcp_pos(), z_safe, P["travel_speed"])
    # coverage on the TRUE part surface
    g = P["grid_mm"] / 1000
    gx, gy = np.meshgrid(np.arange(xmin, xmax, g) + g / 2, np.arange(ymin, ymax, g) + g / 2)
    pts = np.stack([gx.ravel(), gy.ravel()], 1)
    keep = np.ones(len(pts), bool)
    for (ox, oy, hx, hy, _h) in obstacles:
        keep &= ~((np.abs(pts[:, 0] - ox) <= hx) & (np.abs(pts[:, 1] - oy) <= hy))
    pts = pts[keep]
    region_pts = pts
    Rt = _rotz(pose_true.yaw)[:2, :2]
    pts_w = pts @ Rt.T + pose_true.pos[:2]
    cleaned = np.zeros(len(pts), bool)
    if contact_xy:
        C = np.array(contact_xy)
        for chunk in range(0, len(pts_w), 2000):
            d2 = ((pts_w[chunk:chunk + 2000, None, :] - C[None]) ** 2).sum(-1)
            cleaned[chunk:chunk + 2000] = (d2 <= (pad_r * 0.95) ** 2).any(1)
    cov = float(cleaned.mean()) if len(pts) else 0.0
    # where are the misses? near obstacles or at edges?
    miss = pts[~cleaned]
    near_obs = 0
    for (ox, oy, hx, hy, _h) in obstacles:
        near_obs += int(((np.abs(miss[:, 0] - ox) <= hx + margin + g) & (np.abs(miss[:, 1] - oy) <= hy + margin + g)).sum())
    F = np.array(forces) if forces else np.zeros(1)
    in_band = float(((F >= lo) & (F <= hi)).mean())
    summary = dict(coverage=round(cov, 4), coverage_target=P["coverage_target"], area_cm2=round(len(pts) * g * g * 1e4, 1),
                   missed_near_obstacles_cm2=round(near_obs * g * g * 1e4, 2),
                   missed_cm2=round((~cleaned).sum() * g * g * 1e4, 2),
                   force_mean_n=round(float(F.mean()), 2), force_std_n=round(float(F.std()), 2),
                   force_peak_n=round(float(F.max()), 2), time_in_band=round(in_band, 3),
                   normal_force_n=P["normal_force_n"], pad_diameter_mm=round(pad_r * 2000, 1),
                   tool_mass_kg=cell.tool_mass)
    if cov < P["coverage_target"]:
        events.append(dict(kind="coverage_low", where=part.alias, value=cov, limit=P["coverage_target"],
                           near_obstacles_cm2=summary["missed_near_obstacles_cm2"]))
    if in_band < 0.9:
        events.append(dict(kind="force_regulation", where=part.alias, value=in_band))
    return TaskResult("cleaning", not events, cell.t - t0, items, summary, events)
