# Hardware requirements report: example_cell_pre_and_post_assembly
_Generated 2026-12-05 19:57 by robot-task-sim. Parts are referenced by alias and fingerprint only._

## 1. Summary
Robot model under test: **ur5e** (rated 5.0 kg, 0.85 m reach). 5 stages simulated, 1 critical and 4 high-severity weak points.

| Stage | Phase | Task | Nominal | MC failure rate | Time (s) |
|---|---|---|---|---|---|
| pre_clean_panel | pre_assembly | cleaning | **FAIL** | 100% | 19.27 |
| pre_insert_pins | pre_assembly | insertion | pass | 0% | 12.0 |
| assy_bolt_flange | assembly | bolting | **FAIL** | 100% | 19.63 |
| post_bolt_near_wall | post_assembly | bolting | **FAIL** | 100% | 10.65 |
| post_clean_around_bosses | post_assembly | cleaning | **FAIL** | 100% | 10.47 |

## 2. Weak points
| # | Severity | Stage | Weak point | Evidence | Recommendation |
|---|---|---|---|---|---|
| 1 | critical | post_bolt_near_wall | Nutrunner cannot reach / seat on bolt | socket misalignment up to 9.2 mm (capture 1.5 mm); tool is pushed off by surrounding geometry | Tool envelope ≤ 36.0 mm diameter near the bolt, offset/crowfoot nutrunner, or bolt before the obstructing component is assembled. |
| 2 | high | pre_insert_pins | Blind position-controlled insertion is not robust | position-only tolerates ≤0.4 mm offset; cell 3σ error ≈0.90 mm (clearance 0.60 mm) | F/T sensor + compliant spiral search, chamfered holes/pins, or vision localization. |
| 3 | high | assy_bolt_flange | Arm cannot react nutrunner torque with margin | spec 20 Nm; highest torque passing without saturation/deflection: 15 Nm | Use a reaction-arm nutrunner, pistol tool with reaction bar, or bigger wrist joints. |
| 4 | high | post_bolt_near_wall | Unintended contact / collision | tool_body↔part_0_housing_assembled/geom20 during engage (9/9 runs); tool_body↔part_0_housing_assembled/geom20 during tighten (9/9 runs); tool_body↔part_0_housing_assembled/geom20 during retract (9/9 runs) | Slimmer tool or offset/right-angle attachment, revised approach path, or more clearance in fixture design. |
| 5 | high | post_clean_around_bosses | Cleaning coverage below target | 36.7% vs 95% with 60 mm pad; 191.79 cm² missed around obstacles | No pad size tested meets target: add contour pass around obstacles or a second smaller tool |
| 6 | medium | all | Joint wrist_3_joint torque margin below 1.5x | peak 21.1 Nm = 75% of rated 28 Nm | Specify ≥32 Nm on wrist_3_joint or accept reduced margin. |
| 7 | medium | pre_clean_panel | Contact force poorly regulated | σ=6.0 N on 15 N target | Compliant pad / higher-bandwidth force control. |
| 8 | medium | post_clean_around_bosses | Contact force poorly regulated | σ=5.96 N on 15 N target | Compliant pad / higher-bandwidth force control. |

## 3. Manipulator requirements
- **Reach:** ≥ 0.683 m (simulated peak 0.621 m, +10% margin). Current: 0.85 m.
- **Payload:** ≥ 3.25 kg (heaviest tool 2.6 kg, ×1.25). Current: 5.0 kg.
- **Joint torque** (peak demand × 1.5):

| Joint | Peak demand (Nm) | Required (Nm) | Current rating (Nm) | OK | Peak speed (rad/s) |
|---|---|---|---|---|---|
| shoulder_pan_joint | 18.6 | 27.9 | 150 | yes | 0.76 |
| shoulder_lift_joint | 67.0 | 100.6 | 150 | yes | 0.82 |
| elbow_joint | 40.7 | 61.1 | 150 | yes | 1.57 |
| wrist_1_joint | 10.2 | 15.2 | 28 | yes | 2.5 |
| wrist_2_joint | 3.6 | 5.4 | 28 | yes | 0.15 |
| wrist_3_joint | 21.1 | 31.6 | 28 | **no** | 0.88 |

## 4. Accuracy and sensing
- Blind (position-only) insertion tolerates ≤ **0.4 mm** of part/robot position error.
- With F/T compliant search: ≤ **1.0 mm**.
- Required total position error (robot + fixture + localization, 3σ): ≤ **1.0 mm**.
- Robot repeatability: ≤ **0.133 mm** (current spec 0.03 mm).
- **6-axis F/T sensor:** required; range ≥ 50 N, resolution ≤ 0.2 N. (blind insertion tolerates ≤0.4 mm, expected 3σ position error 0.90 mm)

## 5. End-effector requirements
**cleaning_tool**
  - normal force n: [9.0, 21.0]
  - axial compliance: active force control or ≥10 mm passive compliant stroke
  - recommended pad mm: 30
  - pad sweep: 30 mm → 86% in 59.37 s, 40 mm → 72% in 37.12 s, 60 mm → 37% in 10.47 s
  - mass kg: 1.6
**gripper**
  - payload kg: 1.3
  - min grip force n: 105.0
  - note: 2 jaws, μ=0.3, safety factor 2 against peak insertion force
**nutrunner [assy_bolt_flange]**
  - torque range nm: [10.0, 25.0]
  - axial force n: 40
  - reaction support: REQUIRED (reaction arm / torque-reaction bar or offset nutrunner)
  - max tool diameter mm: no constraint in model
  - socket float mm: 1.2
  - mass kg: 2.6
**nutrunner [post_bolt_near_wall]**
  - torque range nm: [6.0, 15.0]
  - axial force n: 40
  - reaction support: inconclusive (tool could not seat)
  - max tool diameter mm: 36.0
  - socket float mm: n/a (fix access first)
  - mass kg: 2.6

## 6. Cell requirements
- Cycle time (all stages, one part): 72.0 s vs target 90 s
- Fixture tolerance assumed: σ = 0.3 mm; localization: none

## 7. Stage details
- **pre_clean_panel**: nominal_ok=False, mc_fail_rate=1.0, duration_s=19.27, part=cover_panel [placeholder], min_clearance_mm=11.93, coverage=0.9837, coverage_mc_min=0.982, force_mean_n=14.76, force_std_n=6.0, missed_near_obstacles_cm2=0.0
- **pre_insert_pins**: nominal_ok=True, mc_fail_rate=0.0, duration_s=12.0, part=base_block [placeholder], min_clearance_mm=48.09, strategy=compliant_search, clearance_mm=0.6, peak_force_n=31.6, tolerable_offset_mm={'position_only': 0.4, 'compliant_search': 1.0}
- **assy_bolt_flange**: nominal_ok=False, mc_fail_rate=1.0, duration_s=19.63, part=flange [placeholder], min_clearance_mm=39.99, tightening_torque_nm=20, max_drift_mm=0.948, max_angle_dev_deg=1.295, max_socket_misalign_mm=0.799, max_reactable_torque_nm=15
- **post_bolt_near_wall**: nominal_ok=False, mc_fail_rate=1.0, duration_s=10.65, part=housing_assembled [placeholder], min_clearance_mm=-0.23, tightening_torque_nm=12, max_drift_mm=1.032, max_angle_dev_deg=2.756, max_socket_misalign_mm=9.167, max_reactable_torque_nm=None
- **post_clean_around_bosses**: nominal_ok=False, mc_fail_rate=1.0, duration_s=10.47, part=housing_top [placeholder], min_clearance_mm=5.83, coverage=0.3666, coverage_mc_min=0.3664, force_mean_n=14.07, force_std_n=5.96, missed_near_obstacles_cm2=191.79

_Sweep `cleaning_pad` (pre_clean_panel)_

| pad_mm | coverage | time_s | collisions |
|---|---|---|---|
| 30 | 0.9805 | 39.33 | 0 |
| 40 | 0.9812 | 29.27 | 0 |
| 60 | 0.9837 | 19.27 | 0 |

_Sweep `insertion_offset::position_only` (pre_insert_pins)_

| offset_mm | ok | peak_force_n | time_s |
|---|---|---|---|
| 0.0 | True | 0.0 | 5.902 |
| 0.2 | True | 0.0 | 5.902 |
| 0.4 | True | 0.0 | 5.902 |
| 0.6 | False | 151.3 | 3.878 |
| 1.0 | False | 150.6 | 3.876 |
| 1.5 | False | 150.8 | 3.876 |
| 2.0 | False | 152.2 | 3.879 |
| 3.0 | False | 151.8 | 3.877 |

_Sweep `insertion_offset::compliant_search` (pre_insert_pins)_

| offset_mm | ok | peak_force_n | time_s |
|---|---|---|---|
| 0.0 | True | 0.0 | 5.594 |
| 0.2 | True | 0.0 | 5.594 |
| 0.4 | True | 0.0 | 5.594 |
| 0.6 | True | 27.1 | 6.564 |
| 1.0 | True | 28.4 | 7.624 |
| 1.5 | False | 60.2 | 10.028 |
| 2.0 | False | 83.5 | 11.417 |
| 3.0 | False | 21.4 | 11.417 |

_Sweep `bolting_torque` (assy_bolt_flange)_

| torque_nm | ok | drift_mm | angle_dev_deg | wrist_util | issues |
|---|---|---|---|---|---|
| 5 | True | 0.823 | 0.342 | 0.186 | [] |
| 10 | True | 0.851 | 0.649 | 0.367 | [] |
| 15 | True | 0.878 | 0.962 | 0.549 | [] |
| 20 | False | 0.942 | 1.277 | 0.73 | ['tool_deflection'] |
| 25 | False | 1.063 | 1.592 | 0.912 | ['tool_deflection'] |
| 30 | False | 3.717 | 29.545 | 10.985 | ['joint_torque_saturation', 'tool_deflection'] |

_Sweep `bolting_torque` (post_bolt_near_wall)_

| torque_nm | ok | drift_mm | angle_dev_deg | wrist_util | issues |
|---|---|---|---|---|---|
| 5 | False | 0.27 | 2.662 | 0.014 | ['socket_miss', 'joint_torque_saturation', 'tool_deflection', 'cam_out_risk'] |
| 10 | False | 0.266 | 2.678 | 0.014 | ['socket_miss', 'joint_torque_saturation', 'tool_deflection', 'cam_out_risk'] |
| 15 | False | 0.266 | 2.724 | 0.014 | ['socket_miss', 'joint_torque_saturation', 'tool_deflection', 'cam_out_risk'] |
| 20 | False | 0.266 | 2.781 | 0.014 | ['socket_miss', 'joint_torque_saturation', 'tool_deflection', 'cam_out_risk'] |
| 25 | False | 0.266 | 2.849 | 0.014 | ['socket_miss', 'joint_torque_saturation', 'tool_deflection', 'cam_out_risk'] |
| 30 | False | 0.266 | 3.014 | 0.014 | ['socket_miss', 'joint_torque_saturation', 'tool_deflection', 'cam_out_risk'] |

_Sweep `cleaning_pad` (post_clean_around_bosses)_

| pad_mm | coverage | time_s | collisions |
|---|---|---|---|
| 30 | 0.8633 | 59.37 | 0 |
| 40 | 0.718 | 37.12 | 0 |
| 60 | 0.369 | 10.47 | 0 |

## 8. Real-world validation plan
| Requirement | Physical test | Pass criterion |
|---|---|---|
| Wrist torque / bolting reaction | Tighten instrumented joint (torque transducer) at spec torque, 30 cycles | No protective stop, TCP drift ≤ 1 mm (laser tracker / dial gauge) |
| Insertion tolerance | Offset fixture with shims in 0.1 mm steps, 20 inserts per step | Success ≥ 99% up to the required error; peak force below part limit |
| F/T sensing | Compare sensor readings to load cell during insertion and wiping | Error ≤ 5% of reading |
| Cleaning coverage | Fluorescent/UV contamination marker on part, wipe, photograph under UV | Coverage ≥ target; no misses at obstacles |
| Reach / payload | Run full path with real tool mass at max speed | No joint limit or speed faults |
| Cycle time | Timed run of full sequence, 10 parts | Mean ≤ target |

## 9. Assumptions and sim-to-real gap
- Rigid arm with ideal joint encoders; real gearbox compliance and backlash will add deflection under bolting torque. Treat torque/deflection numbers as lower bounds.
- Contact uses MuJoCo soft contacts; insertion forces near jamming are indicative, not exact. Validate force limits physically.
- Mesh parts collide as convex hulls unless convex-decomposed (e.g. CoACD); keep features (holes, bolts) as primitives.
- Nutrunner torque is modelled as a pure reaction wrench, no thread friction/clamp-load model.
- Cleaning effectiveness is modelled as coverage at controlled force, not actual contaminant removal.
- Placeholder geometry was used where no customer CAD was supplied; rerun with real or proxy parts before quoting.