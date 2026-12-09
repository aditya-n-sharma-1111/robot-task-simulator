# What changed in the study when the generic arm became a UR5e

Same scenario (`config/example_cell.yaml`), same tasks, same force-control settings, same random seed.
Only the robot changed. Both runs: 1 nominal + 8 Monte Carlo trials per stage, plus sweeps.

## Stage results

| Stage | Generic cobot | UR5e | Why |
|---|---|---|---|
| pre_clean_panel | pass, 95% of time in force band, σ 3.2 N | **fail**: coverage still 98%, but only 78% of time in force band, σ 6.0 N | see "force control" below |
| pre_insert_pins | pass, 8/8 trials | pass, 8/8 trials | |
| assy_bolt_flange | fail (torque reaction) | fail (same reason) | wrist_3 still limited to 28 Nm |
| post_bolt_near_wall | fail (tool can't reach bolt) | fail (same) | geometry problem of the part, not the arm |
| post_clean_around_bosses | fail (coverage 37%) | fail (coverage 37%) | geometry problem, pad too big |
| Cycle time, all stages | 77.3 s | 72.0 s | not a real gain: post_bolt_near_wall (a failing stage) ends 8.7 s sooner, most likely because the tool hits the wall earlier and the touch-down search stops sooner. pre_clean (+1.6 s) and pins (+1.4 s) are slightly slower |

## Weak points

The 6 weak points from before are all still there with nearly the same numbers
(e.g. wrist_3 peak 21.1 Nm vs 20.9 Nm, max nutrunner torque without slipping 15 Nm in both).
Two are new:

* **Contact force poorly regulated** in both cleaning stages (σ ≈ 6 N on a 15 N target).
* **F/T compliant insertion tolerance** dropped from 2.0 mm to **1.0 mm**: at 1.5 mm and 2.0 mm
  offsets the search pushed with 60–84 N, above the 60 N the part may take.

## Why: force control

Both new findings come from the same physical difference. In the low, folded-elbow pose the
UR5e uses to reach parts 0.5 m away on the table, the arm feels about **15.5 kg** heavy at the
tool in the vertical direction, against **8.6 kg** for the generic arm (I measured it from the
MuJoCo mass matrix: Λ = (J M⁻¹ Jᵀ)⁻¹). The UR5e has the real upper-arm mass and inertia
(8 kg, 0.33 kg·m²), the generic one was lighter. A heavier arm with the same force loop
overshoots more when it touches down, so the force swings more.

How much to trust this: the arm's mass is real UR data, but the force loop is *our* simple
admittance controller, not UR's built-in `force_mode`. So read it as "with this force loop the
UR5e needs gentler gains, or a compliant pad", and check it on URSim/real hardware with
`force_mode`. You can experiment: the cleaning stages now take `force_gain` and
`force_filter` params (defaults 0.0015 and 0.08, as before).

## Also changed in how things are measured

* The cleaning force statistic is now always computed with the same 0.08 low-pass filter,
  even if you retune the control loop, so different settings and robots compare fairly.
  For the default settings this is exactly what was measured before.
* Joint names in the report are UR names (`shoulder_pan_joint` … `wrist_3_joint`), not j1…j6.
