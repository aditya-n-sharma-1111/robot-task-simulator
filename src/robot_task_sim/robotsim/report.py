"""Weak-point detection and hardware requirements derivation."""
from __future__ import annotations

import datetime as _dt
import json
from typing import Dict, List

import numpy as np

from .robot import JOINTS

SF_TORQUE = 1.5      # safety factor on joint torque demand
SF_PAYLOAD = 1.25
SF_REACH = 1.10
SF_FORCE = 1.5
SEV_ORDER = {"critical": 0, "high": 1, "medium": 2, "low": 3}


def _all_metrics(r):
    return [r["nominal"]["metrics"]] + [t["metrics"] for t in r["trials"]]


def _fail_rate(r):
    t = r["trials"]
    return (sum(not x["success"] for x in t) / len(t)) if t else 0.0


def analyze(run: Dict) -> Dict:
    rob = run["robot"]
    lim = np.array(rob["torque_limit"], float)
    weak: List[Dict] = []
    req: Dict = {}

    def wp(sev, stage, title, evidence, rec):
        weak.append(dict(severity=sev, stage=stage, title=title, evidence=evidence, recommendation=rec))

    # ---------------------------------------------------------- manipulator
    peak_tau = np.zeros(6); peak_qd = np.zeros(6); reach = 0.0; payload = 0.0
    for r in run["results"]:
        for m in _all_metrics(r):
            peak_tau = np.maximum(peak_tau, [m["joint_peak_torque"][j] for j in JOINTS])
            peak_qd = np.maximum(peak_qd, [m["joint_peak_speed"][j] for j in JOINTS])
            reach = max(reach, m["max_reach_m"]); payload = max(payload, m["tool_mass_kg"])
    req_tau = peak_tau * SF_TORQUE
    req["manipulator"] = dict(
        reach_m=dict(required=round(reach * SF_REACH, 3), simulated_peak=round(reach, 3), current=rob["rated_reach_m"]),
        payload_kg=dict(required=round(payload * SF_PAYLOAD, 2), simulated_tool_mass=round(payload, 2), current=rob["rated_payload_kg"]),
        joint_torque_nm={j: dict(peak=round(float(p), 1), required=round(float(q), 1), current=float(l),
                                 ok=bool(q <= l)) for j, p, q, l in zip(JOINTS, peak_tau, req_tau, lim)},
        joint_speed_rad_s={j: round(float(v), 2) for j, v in zip(JOINTS, peak_qd)},
    )
    for j, p, q, l in zip(JOINTS, peak_tau, req_tau, lim):
        if p > l:
            wp("critical", "all", f"Joint {j} torque demand exceeds rating",
               f"peak demand {p:.1f} Nm vs rated {l:.0f} Nm", f"Arm with ≥{q:.0f} Nm on {j}, or reduce tool load / reaction torque.")
        elif q > l:
            wp("medium", "all", f"Joint {j} torque margin below {SF_TORQUE}x",
               f"peak {p:.1f} Nm = {p/l:.0%} of rated {l:.0f} Nm", f"Specify ≥{q:.0f} Nm on {j} or accept reduced margin.")
    if reach * SF_REACH > rob["rated_reach_m"]:
        wp("high", "all", "Reach margin insufficient", f"peak TCP reach {reach:.3f} m vs rated {rob['rated_reach_m']} m",
           "Larger arm, move robot base closer, or use a riser/7th axis.")
    if payload * SF_PAYLOAD > rob["rated_payload_kg"]:
        wp("high", "all", "Payload margin insufficient", f"tool mass {payload:.2f} kg", f"Arm rated ≥{payload*SF_PAYLOAD:.1f} kg.")

    # -------------------------------------------------------- per stage
    stages = {}
    cycle = 0.0
    for r in run["results"]:
        st = r["stage"]; name = st["name"]; task = st["task"]; nom = r["nominal"]; fr = _fail_rate(r)
        cycle += nom["duration_s"]
        s = dict(task=task, phase=st.get("phase", ""), nominal_ok=nom["success"], mc_fail_rate=round(fr, 3),
                 duration_s=nom["duration_s"], part=f'{st["part"].get("alias", "part")} [{r["part_fingerprint"]}]')
        mets = _all_metrics(r)
        cols = {}
        for m in mets:
            for c in m["collisions"]:
                k = (c["robot_geom"], c["env_geom"], c["phase"])
                cols[k] = cols.get(k, 0) + 1
        if cols:
            ev = "; ".join(f"{a}↔{b} during {c} ({n}/{len(mets)} runs)" for (a, b, c), n in cols.items())
            sev = "high" if any(n == len(mets) for n in cols.values()) else "medium"
            wp(sev, name, "Unintended contact / collision", ev,
               "Slimmer tool or offset/right-angle attachment, revised approach path, or more clearance in fixture design.")
        mins = [m["min_clearance_mm"] for m in mets if m["min_clearance_mm"] is not None]
        s["min_clearance_mm"] = round(min(mins), 2) if mins else None

        if task == "bolting":
            P = st.get("params", {})
            tq = P.get("torque_nm", 12.0)
            drift = max(i.get("drift_mm", 0) for m in [nom] + r["trials"] for i in m["items"])
            ang = max(float(i.get("angle_dev_deg", 0)) for m in [nom] + r["trials"] for i in m["items"])
            miss = max(i.get("misalign_mm", 0) for m in [nom] + r["trials"] for i in m["items"])
            sw = r["sweeps"].get("bolting_torque", [])
            access = lambda iss: any(k in iss for k in ("socket_miss", "unreachable"))
            sw_valid = [x for x in sw if not access(x["issues"])]
            ok_t = [x["torque_nm"] for x in sw_valid if x["ok"]]
            max_ok = max(ok_t) if ok_t else None
            load_fail = any(("joint_torque_saturation" in i["issues"] or "tool_deflection" in i["issues"])
                            and not access(i["issues"]) for i in nom["items"])
            if sw_valid:
                reaction_needed = max_ok is None or max_ok < 1.25 * tq
            else:
                reaction_needed = load_fail
            s.update(tightening_torque_nm=tq, max_drift_mm=drift, max_angle_dev_deg=round(ang, 3),
                     max_socket_misalign_mm=miss, max_reactable_torque_nm=max_ok)
            has_access = any(access(i["issues"]) for i in nom["items"])
            req.setdefault("end_effectors", {})[f"nutrunner [{name}]"] = dict(
                torque_range_nm=[round(tq * 0.5, 1), round(tq * 1.25, 1)], axial_force_n=P.get("axial_force_n", 40),
                reaction_support="REQUIRED (reaction arm / torque-reaction bar or offset nutrunner)" if reaction_needed
                else (f"not required up to ~{max_ok} Nm (arm reacts torque)" if max_ok else "inconclusive (tool could not seat)"),
                max_tool_diameter_mm=_tool_dia_hint(st) or "no constraint in model",
                socket_float_mm="n/a (fix access first)" if has_access else round(max(miss * 1.5, 1.0), 2),
                mass_kg=nom["summary"].get("tool_mass_kg"))
            if reaction_needed:
                wp("high", name, "Arm cannot react nutrunner torque with margin",
                   f"spec {tq} Nm; highest torque passing without saturation/deflection: {max_ok} Nm",
                   "Use a reaction-arm nutrunner, pistol tool with reaction bar, or bigger wrist joints.")
            if not nom["success"] and any(access(i["issues"]) for i in nom["items"]):
                wp("critical", name, "Nutrunner cannot reach / seat on bolt",
                   f"socket misalignment up to {miss:.1f} mm (capture {P.get('socket_capture_mm', 1.5)} mm); tool is pushed off by surrounding geometry",
                   f"Tool envelope ≤ {_tool_dia_hint(st)} mm diameter near the bolt, offset/crowfoot nutrunner, or bolt before the obstructing component is assembled.")
            if fr > 0 and nom["success"]:
                kinds = sorted({e["kind"] for t in r["trials"] for e in t["events"]})
                wp("high" if fr > 0.05 else "medium", name, "Bolting fails under fixture tolerance",
                   f"{fr:.0%} of Monte Carlo trials failed ({', '.join(kinds)}); worst socket misalignment {miss:.2f} mm",
                   "Socket float / spring-loaded socket, part localization, or tighter fixture.")

        if task == "insertion":
            P = st.get("params", {})
            clr = st["part"].get("params", {}).get("clearance", 0.0006) * 1000
            peak = max(i.get("peak_force_n", 0) for m in [nom] + r["trials"] for i in m["items"])
            tol = {}
            for strat in ("position_only", "compliant_search"):
                rows = r["sweeps"].get(f"insertion_offset::{strat}", [])
                good = [x["offset_mm"] for x in sorted(rows, key=lambda x: x["offset_mm"]) if x["ok"]]
                # largest offset such that all smaller offsets also pass
                mx = 0.0
                for x in sorted(rows, key=lambda x: x["offset_mm"]):
                    if not x["ok"]:
                        break
                    mx = x["offset_mm"]
                tol[strat] = mx if rows else None
            s.update(strategy=P.get("strategy", "compliant_search"), clearance_mm=clr, peak_force_n=peak,
                     tolerable_offset_mm=tol)
            sigma = run["cell"].get("fixture_sigma_mm", 0.3)
            loc = run["cell"].get("localization", {"type": "none"})
            resid3 = 3 * (loc.get("sigma_mm", 0.1) if loc.get("type") == "vision" else sigma)
            po, cs = tol.get("position_only"), tol.get("compliant_search")
            need_ft = po is not None and resid3 > po
            req.setdefault("sensing", {})["force_torque_sensor"] = dict(
                required=bool(need_ft or P.get("strategy") == "compliant_search"),
                range_n=round(max(peak, 20) * SF_FORCE / 10) * 10, resolution_n=0.2,
                reason=f"blind insertion tolerates ≤{po} mm, expected 3σ position error {resid3:.2f} mm")
            req.setdefault("positioning", {})["insertion"] = dict(
                position_only_tolerance_mm=po, compliant_search_tolerance_mm=cs,
                required_total_error_3sigma_mm=cs if need_ft else po,
                robot_repeatability_required_mm=round(min(clr / 4, (po or clr) / 3), 3))
            req.setdefault("end_effectors", {})["gripper"] = dict(
                payload_kg=nom["summary"].get("payload_kg"), min_grip_force_n=round(peak / (2 * 0.3) * 2, 0),
                note="2 jaws, μ=0.3, safety factor 2 against peak insertion force")
            if po is not None and resid3 > po:
                wp("high", name, "Blind position-controlled insertion is not robust",
                   f"position-only tolerates ≤{po} mm offset; cell 3σ error ≈{resid3:.2f} mm (clearance {clr:.2f} mm)",
                   "F/T sensor + compliant spiral search, chamfered holes/pins, or vision localization.")
            if cs is not None and resid3 > cs:
                wp("critical", name, "Even compliant search cannot absorb position error",
                   f"search tolerates ≤{cs} mm vs 3σ error {resid3:.2f} mm", "Add vision localization or tighten fixture.")
            if peak > P.get("f_max_part", 60):
                wp("high", name, "Insertion force can overload part",
                   f"peak {peak:.0f} N > {P.get('f_max_part', 60)} N limit", "Force-limited insertion; chamfer; remote-centre compliance.")
            if fr > 0 and nom["success"]:
                wp("high" if fr > 0.05 else "medium", name, "Insertion failures in Monte Carlo",
                   f"{fr:.0%} of trials failed", "See tolerance sweep; add compliance or localization.")

        if task == "cleaning":
            sm = nom["summary"]
            covs = [t["summary"]["coverage"] for t in r["trials"]] or [sm["coverage"]]
            sw = r["sweeps"].get("cleaning_pad", [])
            target = sm["coverage_target"]
            okp = [x for x in sw if x["coverage"] >= target]
            best = max(okp, key=lambda x: x["pad_mm"]) if okp else (max(sw, key=lambda x: x["coverage"]) if sw else None)
            s.update(coverage=sm["coverage"], coverage_mc_min=min(covs), force_mean_n=sm["force_mean_n"],
                     force_std_n=sm["force_std_n"], missed_near_obstacles_cm2=sm["missed_near_obstacles_cm2"])
            req.setdefault("end_effectors", {})["cleaning_tool"] = dict(
                normal_force_n=[round(sm["normal_force_n"] * 0.6, 1), round(sm["normal_force_n"] * 1.4, 1)],
                axial_compliance="active force control or ≥10 mm passive compliant stroke",
                recommended_pad_mm=best["pad_mm"] if best else sm["pad_diameter_mm"],
                pad_sweep=sw, mass_kg=sm["tool_mass_kg"])
            req.setdefault("sensing", {}).setdefault("force_torque_sensor", dict(required=True, range_n=60, resolution_n=0.2,
                                                                                 reason="cleaning force regulation"))
            if sm["coverage"] < target:
                extra = f"; {sm['missed_near_obstacles_cm2']} cm² missed around obstacles" if sm["missed_near_obstacles_cm2"] else ""
                rec = (f"Use ≤{best['pad_mm']} mm pad (meets {target:.0%})" if okp else
                       "No pad size tested meets target: add contour pass around obstacles or a second smaller tool")
                wp("high", name, "Cleaning coverage below target",
                   f"{sm['coverage']:.1%} vs {target:.0%} with {sm['pad_diameter_mm']:.0f} mm pad{extra}", rec)
            if sm["force_std_n"] > 0.25 * sm["normal_force_n"]:
                wp("medium", name, "Contact force poorly regulated",
                   f"σ={sm['force_std_n']} N on {sm['normal_force_n']} N target", "Compliant pad / higher-bandwidth force control.")
        stages[name] = s

    tgt = run["cell"].get("cycle_time_target_s")
    req["cell"] = dict(cycle_time_s=round(cycle, 1), cycle_time_target_s=tgt,
                       fixture_tolerance_mm_1sigma=run["cell"].get("fixture_sigma_mm", 0.3),
                       localization=run["cell"].get("localization", {"type": "none"}))
    if tgt and cycle > tgt:
        wp("medium", "all", "Cycle time over target", f"{cycle:.1f} s vs {tgt} s target",
           "Faster travel moves, larger pad, parallel tooling, or second robot.")
    weak.sort(key=lambda w: SEV_ORDER[w["severity"]])
    return dict(requirements=req, stages=stages, weak_points=weak)


def _tool_dia_hint(stage, _unused=None):
    """Largest tool diameter that fits around every bolt (2 mm clearance per side),
    from bolt-to-obstacle distances in the part's feature list."""
    feats = stage["part"].get("features", {})
    obs = feats.get("obstacles", [])
    if not obs:
        return None
    best = 1e9
    for (bx, by, _bz) in feats.get("bolts", []):
        for (ox, oy, hx, hy, _h) in obs:
            dx = max(abs(bx - ox) - hx, 0.0); dy = max(abs(by - oy) - hy, 0.0)
            best = min(best, float(np.hypot(dx, dy)))
    return round(max(0.0, best - 0.002) * 2000, 1)


# ----------------------------------------------------------------- render
def to_markdown(run: Dict, an: Dict) -> str:
    R, S, W = an["requirements"], an["stages"], an["weak_points"]
    rob = run["robot"]
    L = []
    a = L.append
    a(f"# Hardware requirements report: {run['scenario']}")
    a(f"_Generated {_dt.datetime.now().strftime('%Y-%m-%d %H:%M')} by robot-task-sim. Parts are referenced by alias and fingerprint only._\n")
    n_crit = sum(w["severity"] == "critical" for w in W); n_high = sum(w["severity"] == "high" for w in W)
    a("## 1. Summary")
    a(f"Robot model under test: **{rob['name']}** (rated {rob['rated_payload_kg']} kg, {rob['rated_reach_m']} m reach). "
      f"{len(S)} stages simulated, {n_crit} critical and {n_high} high-severity weak points.\n")
    a("| Stage | Phase | Task | Nominal | MC failure rate | Time (s) |")
    a("|---|---|---|---|---|---|")
    for k, s in S.items():
        a(f"| {k} | {s['phase']} | {s['task']} | {'pass' if s['nominal_ok'] else '**FAIL**'} | {s['mc_fail_rate']:.0%} | {s['duration_s']} |")
    a("\n## 2. Weak points")
    if not W:
        a("None detected.")
    else:
        a("| # | Severity | Stage | Weak point | Evidence | Recommendation |")
        a("|---|---|---|---|---|---|")
        for i, w in enumerate(W, 1):
            a(f"| {i} | {w['severity']} | {w['stage']} | {w['title']} | {w['evidence']} | {w['recommendation']} |")
    M = R["manipulator"]
    a("\n## 3. Manipulator requirements")
    a(f"- **Reach:** ≥ {M['reach_m']['required']} m (simulated peak {M['reach_m']['simulated_peak']} m, +{int((SF_REACH-1)*100)}% margin). Current: {M['reach_m']['current']} m.")
    a(f"- **Payload:** ≥ {M['payload_kg']['required']} kg (heaviest tool {M['payload_kg']['simulated_tool_mass']} kg, ×{SF_PAYLOAD}). Current: {M['payload_kg']['current']} kg.")
    a(f"- **Joint torque** (peak demand × {SF_TORQUE}):\n")
    a("| Joint | Peak demand (Nm) | Required (Nm) | Current rating (Nm) | OK | Peak speed (rad/s) |")
    a("|---|---|---|---|---|---|")
    for j, v in M["joint_torque_nm"].items():
        a(f"| {j} | {v['peak']} | {v['required']} | {v['current']:.0f} | {'yes' if v['ok'] else '**no**'} | {M['joint_speed_rad_s'][j]} |")
    if "positioning" in R:
        p = R["positioning"]["insertion"]
        a("\n## 4. Accuracy and sensing")
        a(f"- Blind (position-only) insertion tolerates ≤ **{p['position_only_tolerance_mm']} mm** of part/robot position error.")
        a(f"- With F/T compliant search: ≤ **{p['compliant_search_tolerance_mm']} mm**.")
        a(f"- Required total position error (robot + fixture + localization, 3σ): ≤ **{p['required_total_error_3sigma_mm']} mm**.")
        a(f"- Robot repeatability: ≤ **{p['robot_repeatability_required_mm']} mm** (current spec {rob['repeatability_mm']} mm).")
    if "sensing" in R:
        f = R["sensing"]["force_torque_sensor"]
        a(f"- **6-axis F/T sensor:** {'required' if f['required'] else 'optional'}; range ≥ {f['range_n']} N, resolution ≤ {f['resolution_n']} N. ({f['reason']})")
    a("\n## 5. End-effector requirements")
    for k, v in R.get("end_effectors", {}).items():
        a(f"**{k}**")
        for kk, vv in v.items():
            if kk == "pad_sweep":
                if vv:
                    a("  - pad sweep: " + ", ".join(f"{x['pad_mm']} mm → {x['coverage']:.0%} in {x['time_s']} s" for x in vv))
                continue
            a(f"  - {kk.replace('_', ' ')}: {vv}")
    C = R["cell"]
    a("\n## 6. Cell requirements")
    a(f"- Cycle time (all stages, one part): {C['cycle_time_s']} s" + (f" vs target {C['cycle_time_target_s']} s" if C['cycle_time_target_s'] else ""))
    a(f"- Fixture tolerance assumed: σ = {C['fixture_tolerance_mm_1sigma']} mm; localization: {C['localization'].get('type')}")
    a("\n## 7. Stage details")
    for k, s in S.items():
        a(f"- **{k}**: " + ", ".join(f"{kk}={vv}" for kk, vv in s.items() if kk not in ("task", "phase")))
    for r in run["results"]:
        for sk, rows in r["sweeps"].items():
            a(f"\n_Sweep `{sk}` ({r['stage']['name']})_\n")
            keys = list(rows[0].keys())
            a("| " + " | ".join(keys) + " |"); a("|" + "---|" * len(keys))
            for x in rows:
                a("| " + " | ".join(str(x[k2]) for k2 in keys) + " |")
    a("\n## 8. Real-world validation plan")
    a("| Requirement | Physical test | Pass criterion |")
    a("|---|---|---|")
    a(f"| Wrist torque / bolting reaction | Tighten instrumented joint (torque transducer) at spec torque, 30 cycles | No protective stop, TCP drift ≤ 1 mm (laser tracker / dial gauge) |")
    a("| Insertion tolerance | Offset fixture with shims in 0.1 mm steps, 20 inserts per step | Success ≥ 99% up to the required error; peak force below part limit |")
    a("| F/T sensing | Compare sensor readings to load cell during insertion and wiping | Error ≤ 5% of reading |")
    a("| Cleaning coverage | Fluorescent/UV contamination marker on part, wipe, photograph under UV | Coverage ≥ target; no misses at obstacles |")
    a("| Reach / payload | Run full path with real tool mass at max speed | No joint limit or speed faults |")
    a("| Cycle time | Timed run of full sequence, 10 parts | Mean ≤ target |")
    a("\n## 9. Assumptions and sim-to-real gap")
    a("- Rigid arm with ideal joint encoders; real gearbox compliance and backlash will add deflection under bolting torque. Treat torque/deflection numbers as lower bounds.")
    a("- Contact uses MuJoCo soft contacts; insertion forces near jamming are indicative, not exact. Validate force limits physically.")
    a("- Mesh parts collide as convex hulls unless convex-decomposed (e.g. CoACD); keep features (holes, bolts) as primitives.")
    a("- Nutrunner torque is modelled as a pure reaction wrench, no thread friction/clamp-load model.")
    a("- Cleaning effectiveness is modelled as coverage at controlled force, not actual contaminant removal.")
    a("- Placeholder geometry was used where no customer CAD was supplied; rerun with real or proxy parts before quoting.")
    return "\n".join(L)


def write(run, an, outdir):
    with open(f"{outdir}/report.md", "w") as fh:
        fh.write(to_markdown(run, an))
    with open(f"{outdir}/report.json", "w") as fh:
        json.dump(dict(analysis=an, run=run), fh, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
