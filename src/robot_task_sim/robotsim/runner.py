"""Scenario runner: nominal run, Monte Carlo fixture-tolerance runs, and
parameter sweeps for every stage in a scenario file."""
from __future__ import annotations

import copy
import os
from typing import Dict, List

import numpy as np
import yaml

from . import metrics
from .parts import Part, Pose, load_part
from .robot import TOOLS, RobotConfig
from .sim import Cell
from .tasks import bolting, cleaning, insertion

TASK_TOOL = {"bolting": "nutrunner", "insertion": "gripper_peg", "cleaning": "cleaning_pad"}


def load_scenario(path: str) -> Dict:
    with open(path) as fh:
        return yaml.safe_load(fh)


def _sample_error(rng, cellcfg, nominal: bool):
    if nominal:
        return dict(fx=0.0, fy=0.0, fyaw=0.0, lx=0.0, ly=0.0)
    s, sy = cellcfg.get("fixture_sigma_mm", 0.3) / 1000, np.deg2rad(cellcfg.get("fixture_sigma_yaw_deg", 0.1))
    e = dict(fx=rng.normal(0, s), fy=rng.normal(0, s), fyaw=rng.normal(0, sy), lx=0.0, ly=0.0)
    loc = cellcfg.get("localization", {"type": "none"})
    if loc.get("type") == "vision":
        # robot measures the part: residual error is the vision error, not the fixture error
        vs = loc.get("sigma_mm", 0.1) / 1000
        e.update(lx=e["fx"] + rng.normal(0, vs), ly=e["fy"] + rng.normal(0, vs))
    return e


def run_stage(rc: RobotConfig, stage: Dict, err: Dict, keep_cell=False, on_sample=None):
    part: Part = load_part(stage["part"])
    task = stage["task"]
    tool = stage.get("tool", TASK_TOOL[task])
    params = stage.get("params", {})
    tov = dict(stage.get("tool_overrides", {}))
    true_pose = part.pose.offset(err["fx"], err["fy"], err["fyaw"])
    belief = part.pose.offset(err["lx"], err["ly"], err["fyaw"] if err["lx"] else 0.0)
    if task == "insertion":
        peg_half = part.params.get("peg_half", 0.008)
        tov.setdefault("peg_half", peg_half)
    cell = Cell(rc, tool, [(part, true_pose)], tov)
    cell.on_sample = on_sample
    if task == "bolting":
        obst_h = max([o[4] for o in part.features.get("obstacles", [])] + [0.0])
        params = {**params, "z_safe": part.pose.pos[2] + part.params.get("size", [0, 0, 0.02])[2] + obst_h + 0.06}
        res = bolting.run(cell, part.feature_points("bolts", true_pose), part.feature_points("bolts", belief), params)
    elif task == "insertion":
        res = insertion.run(cell, part.feature_points("holes", true_pose), part.feature_points("holes", belief), params)
    elif task == "cleaning":
        pad_r = tov.get("pad_r", TOOLS["cleaning_pad"]["params"]["pad_r"])
        body_r = tov.get("body_r", max(0.015, pad_r + 0.005))
        res = cleaning.run(cell, part, true_pose, belief, pad_r, params, envelope_r=body_r)
    else:
        raise ValueError(task)
    m = metrics.summarize(cell)
    return (res, m, cell) if keep_cell else (res, m, None)


def deep_merge(base: Dict, over: Dict) -> Dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        out[k] = deep_merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else copy.deepcopy(v)
    return out


def result_dict(res, m) -> Dict:
    """Uniform, JSON-friendly stage result (same shape locally and over ROS)."""
    return dict(success=bool(res.success), duration_s=round(float(res.duration_s), 2), items=res.items,
                summary=res.summary, events=res.events, metrics=m)


class LocalExecutor:  # noqa: D101
    """Runs stages in-process. The ROS study manager swaps this for a service client."""

    def __init__(self, scn: Dict):
        self.rc = RobotConfig.from_dict(scn.get("robot", {}))
        self.stages = {s["name"]: s for s in scn["stages"]}
        self.on_sample = None      # hook for live publishing (ROS sim_node)
        self.on_cell = None        # hook called with each new Cell before it runs

    def _hook(self, cell):
        if self.on_cell is not None and getattr(cell, "_announced", False) is False:
            cell._announced = True
            self.on_cell(cell)
        if self.on_sample is not None:
            self.on_sample(cell)

    def __call__(self, name: str, overrides: Dict, err: Dict, csv_path: str = "") -> Dict:
        stage = deep_merge(self.stages[name], overrides)
        res, m, cell = run_stage(self.rc, stage, err, keep_cell=bool(csv_path), on_sample=self._hook)
        if csv_path:
            metrics.write_csv(cell, csv_path)
        return result_dict(res, m)


def _sweeps(execute, stage, sweeps):
    out = {}
    task, name = stage["task"], stage["name"]
    zero = _sample_error(None, {}, True)
    feats = stage["part"].get("features", {})
    if task == "insertion" and sweeps.get("insertion_offset_mm"):
        for strat in ("position_only", "compliant_search"):
            rows = []
            for off in sweeps["insertion_offset_mm"]:
                ov = {"params": {"strategy": strat}, "part": {"features": {"holes": feats["holes"][:1]}}}
                e = dict(zero, fx=off / 1000 * 0.7071, fy=off / 1000 * 0.7071)
                r = execute(name, ov, e)
                rows.append(dict(offset_mm=off, ok=r["success"], peak_force_n=r["items"][0].get("peak_force_n"),
                                 time_s=r["items"][0].get("time_s")))
            out[f"insertion_offset::{strat}"] = rows
    if task == "bolting" and sweeps.get("bolting_torque_nm"):
        rows = []
        for tq in sweeps["bolting_torque_nm"]:
            ov = {"params": {"torque_nm": tq}, "part": {"features": {"bolts": feats["bolts"][:1]}}}
            r = execute(name, ov, zero)
            it = r["items"][0]
            rows.append(dict(torque_nm=tq, ok=r["success"], drift_mm=it.get("drift_mm"),
                             angle_dev_deg=float(it.get("angle_dev_deg", 0)),
                             wrist_util=r["metrics"]["joint_utilization"]["wrist_3_joint"], issues=it["issues"]))
        out["bolting_torque"] = rows
    if task == "cleaning" and sweeps.get("cleaning_pad_mm"):
        rows = []
        for dmm in sweeps["cleaning_pad_mm"]:
            r = execute(name, {"tool_overrides": {"pad_r": dmm / 2000}}, zero)
            rows.append(dict(pad_mm=dmm, coverage=r["summary"]["coverage"], time_s=r["duration_s"],
                             collisions=len(r["metrics"]["collisions"])))
        out["cleaning_pad"] = rows
    return out


def run_scenario(scn: Dict, outdir: str, trials: int | None = None, do_sweeps=True, log=print,
                 execute=None) -> Dict:
    os.makedirs(os.path.join(outdir, "logs"), exist_ok=True)
    execute = execute or LocalExecutor(scn)
    rc = RobotConfig.from_dict(scn.get("robot", {}))
    cellcfg = scn.get("cell", {})
    mc = scn.get("monte_carlo", {})
    n = mc.get("trials", 10) if trials is None or trials < 0 else trials
    rng = np.random.default_rng(mc.get("seed", 1))
    results = []
    for stage in scn["stages"]:
        name = stage["name"]
        log(f"[{name}] nominal run")
        nom = execute(name, {}, _sample_error(rng, cellcfg, True),
                      os.path.abspath(os.path.join(outdir, "logs", f"{name}_nominal.csv")))
        trials_out = []
        for k in range(n):
            e = _sample_error(rng, cellcfg, False)
            r = execute(name, {}, e)
            trials_out.append(dict(err_mm=round(float(np.hypot(e["fx"], e["fy"]) * 1000), 3),
                                   residual_mm=round(float(np.hypot(e["fx"] - e["lx"], e["fy"] - e["ly"]) * 1000), 3),
                                   **{k2: r[k2] for k2 in ("success", "metrics", "items", "summary", "events")}))
        log(f"[{name}] {n} Monte Carlo trials: {sum(t['success'] for t in trials_out)}/{n} succeeded")
        sw = _sweeps(execute, stage, scn.get("sweeps", {})) if do_sweeps else {}
        if sw:
            log(f"[{name}] sweeps: {', '.join(sw)}")
        part = load_part(stage["part"])
        results.append(dict(stage=stage, part_fingerprint=part.fingerprint, nominal=nom, trials=trials_out, sweeps=sw))
    return dict(robot=rc.__dict__, cell=cellcfg, scenario=scn.get("name", "scenario"), results=results)
