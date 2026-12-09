"""Assembly insertion: square pin into a close-clearance hole.

strategy:
  position_only     - blind position-controlled insert (no F/T sensing). The
                      robot's protective stop is the only safeguard.
  compliant_search  - F/T-based: touch down, lateral compliance, spiral
                      search, then force-limited insertion.
"""
from __future__ import annotations

import numpy as np

from ..sim import Cell
from .common import ForceZ, TaskResult, touch_down

DEFAULTS = dict(strategy="compliant_search", depth=0.022, approach_h=0.04, speed=0.3,
                v_insert=0.01, f_contact=8.0, f_max_part=60.0, f_protective=150.0,
                spiral_pitch_mm=0.35, spiral_speed=0.004, search_radius_mm=3.0,
                search_timeout_s=8.0, insert_timeout_s=4.0)


def _insert_one(cell: Cell, ht, hb, P, tag):
    it = dict(id=tag, ok=False, issues=[], offset_mm=round(float(np.linalg.norm(ht[:2] - hb[:2])) * 1000, 3))
    ev = []
    t_start = cell.t
    cell.phase = f"{tag}:approach"
    if not cell.move_to(hb + [0, 0, P["approach_h"]], P["speed"]):
        it["issues"].append("unreachable"); ev.append(dict(kind="unreachable", where=tag)); return it, ev
    cell.move_to(hb + [0, 0, 0.004], P["speed"] / 4)
    peak = 0.0
    z_goal = hb[2] - P["depth"]
    z_in = ht[2] - 0.003          # "peg has entered the hole"
    if P["strategy"] == "position_only":
        cell.phase = f"{tag}:insert"
        p0 = cell.tcp_pos()
        n = int(abs(p0[2] - z_goal) / P["v_insert"] / cell.dt)
        for k in range(n + int(0.3 / cell.dt)):
            z = p0[2] + (z_goal - p0[2]) * min(1.0, k / n)
            cell.step(np.array([hb[0], hb[1], z]))
            f = float(np.linalg.norm(cell.tool_force()))
            peak = max(peak, f)
            if f > P["f_protective"]:
                it["issues"].append("protective_stop"); break
    else:
        cell.phase = f"{tag}:touch"
        touched, _ = touch_down(cell, hb[:2], hb[2] + 0.004, P["f_contact"], speed=P["v_insert"], z_floor=z_goal)
        xy = hb[:2].copy()
        fl = ForceZ(cell, P["f_contact"])
        searching = cell.tcp_pos()[2] > z_in
        theta, t_s = 0.0, cell.t
        a = P["spiral_pitch_mm"] / 1000 / (2 * np.pi)
        cell.phase = f"{tag}:search"
        while searching and cell.t - t_s < P["search_timeout_s"]:
            r = a * theta
            if r * 1000 > P["search_radius_mm"]:
                break
            theta += P["spiral_speed"] / max(r, 0.0005) * cell.dt
            off = np.array([r * np.cos(theta), r * np.sin(theta)])
            z = fl.update()
            cell.step(np.array([xy[0] + off[0], xy[1] + off[1], z]))
            peak = max(peak, float(np.linalg.norm(cell.tool_force())))
            if cell.tcp_pos()[2] < z_in:
                xy = xy + off
                searching = False
        it["search_s"] = round(cell.t - t_s, 3)
        if searching:
            it["issues"].append("search_failed")
        elif cell.tcp_pos()[2] > z_goal + 0.001:
            cell.phase = f"{tag}:insert"
            fl2 = ForceZ(cell, P["f_contact"] * 1.5, vmax=P["v_insert"])
            fl2.z_cmd = cell.tcp_pos()[2]
            for _ in range(int(P["insert_timeout_s"] / cell.dt)):
                f = cell.tool_force()
                # lateral compliance: give way to side loads
                xy = xy + 2e-5 * f[:2] * cell.dt * 1000
                z = max(fl2.update(), z_goal) if f[2] > 1.0 else max(fl2.z_cmd - P["v_insert"] * cell.dt, z_goal)
                fl2.z_cmd = z
                cell.step(np.array([xy[0], xy[1], z]))
                peak = max(peak, float(np.linalg.norm(f)))
                if cell.tcp_pos()[2] <= z_goal + 0.001:
                    break
    depth_reached = cell.tcp_pos()[2] <= z_goal + 0.002
    it["peak_force_n"] = round(peak, 1)
    it["time_s"] = round(cell.t - t_start, 3)
    if peak > P["f_max_part"]:
        it["issues"].append("part_overload")
        ev.append(dict(kind="part_overload", where=tag, value=peak, limit=P["f_max_part"]))
    if not depth_reached:
        it["issues"].append("not_seated")
        ev.append(dict(kind="insertion_fail", where=tag, value=it["offset_mm"]))
    it["ok"] = depth_reached and peak <= P["f_max_part"]
    cell.phase = f"{tag}:retract"
    # pin stays in the gripper in this prototype; withdraw it
    cell.move_to(cell.tcp_pos() + [0, 0, P["approach_h"] + P["depth"]], P["speed"] / 2)
    return it, ev


def run(cell: Cell, holes_true, holes_belief, params) -> TaskResult:
    P = {**DEFAULTS, **(params or {})}
    t0 = cell.t
    items, events = [], []
    for i, (ht, hb) in enumerate(zip(holes_true, holes_belief)):
        it, ev = _insert_one(cell, ht, hb, P, f"hole{i}")
        items.append(it); events.extend(ev)
    return TaskResult("insertion", all(i["ok"] for i in items), cell.t - t0, items,
                      dict(strategy=P["strategy"], payload_kg=cell.tool_mass), events)
