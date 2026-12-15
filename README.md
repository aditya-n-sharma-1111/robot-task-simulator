# robot-task-simulator: UR5e task simulation with MuJoCo + URSim

![UR5e running a simulated cleaning task on URSim](docs/demo_ursim.gif)

Simulates a Universal Robots UR5e doing cleaning, pin insertion and bolting on parts
before and after assembly. MuJoCo computes contact forces; the study finds weak points
(torque limits, reach, force control, tool access) and writes a hardware requirements report.
The same motions then run on URSim, UR's controller simulator, through the official
Universal_Robots_ROS2_Driver. Built with ROS 2 Humble, Python, MuJoCo and Docker.

## Why

Before a robot cell is bought, someone has to decide which arm, tools, sensors and fixtures a
task needs. Today that is often found out on real hardware, late and at high cost. This project
answers it in simulation first: run the customer's tasks, stress them with realistic fixture
error, and turn the failures into hardware requirements. Customer part geometry stays local
and can be encrypted (see [Customer IP](#customer-ip)).

## Results at a glance

Example cell (`config/example_cell.yaml`), UR5e, 1 nominal run + 8 Monte Carlo trials per stage, plus parameter sweeps.
Full report: [docs/example_report_ur5e.md](docs/example_report_ur5e.md).

| Stage | Task | Result | Main finding |
|---|---|---|---|
| pre_clean_panel | cleaning | fail | Coverage 98%, but contact force poorly regulated (σ 6.0 N on a 15 N target) |
| pre_insert_pins | insertion | pass | Blind insertion tolerates only 0.4 mm offset; F/T compliant search needed (tolerates 1.0 mm) |
| assy_bolt_flange | bolting | fail | Arm reacts only 15 Nm of the 20 Nm spec; reaction-arm nutrunner required |
| post_bolt_near_wall | bolting | fail | Tool cannot reach the bolt; tool envelope must be ≤ 36 mm |
| post_clean_around_bosses | cleaning | fail | Coverage 37% vs 95% target with a 60 mm pad; smaller tool or contour pass needed |

The study flags 8 weak points on the UR5e: the 6 found with a generic cobot model, plus 2 new
force-regulation findings caused by the UR5e's heavier effective mass at the tool
(15.5 kg vs 8.6 kg). What changed and why: [docs/UR5E_RESULTS.md](docs/UR5E_RESULTS.md).

The UR5e model uses UR's official kinematics, masses and limits (from `ur_description`), so the
same joint angles drive **URSim** (in Docker) and later a real UR5e through the official
**Universal_Robots_ROS2_Driver**. MuJoCo stays for contact forces, because URSim has no contact physics.
Runs on ROS 2 Humble on Ubuntu 22.04 / WSL (which I use); Jazzy works too.

**Start here:**
* [docs/RUN_ON_WSL_HUMBLE.md](docs/RUN_ON_WSL_HUMBLE.md): step-by-step: build, study, UR driver, Docker + URSim
* [docs/UR5E_RESULTS.md](docs/UR5E_RESULTS.md): how the study results changed from the generic arm to the UR5e

## How this was built

I prototyped this project with AI assistance (Claude Code). The idea, the task scenarios and
the questions the study answers come from my work on industrial cobot platforms; Claude Code
helped me write and refactor the code.

## How it works

![ROS graph of a study run](docs/diagrams/1_study_ros_graph.svg)

![URSim execution chain](docs/diagrams/2_ursim_chain.svg)

More diagrams (frame tree, inner simulation loop) and notes: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Packages

| Package | What it is |
|---|---|
| `robot_task_sim_interfaces` | `RunStage.srv`, `RunStudy.srv` |
| `robot_task_sim` | `sim_node`, `study_manager`, launch files, URDF generator, RViz config, the simulation core (`robotsim/`) |

## ROS graph

```
 study_manager ──(srv run_stage)──▶ sim_node ──▶ /joint_states ──▶ robot_state_publisher ──▶ /tf ──▶ RViz
      │                               ├──▶ /tool_wrench   (geometry_msgs/WrenchStamped)
      ├──▶ /weak_points (JSON)        ├──▶ /task_phase    (std_msgs/String)
      └──▶ /study_status              ├──▶ /collisions    (std_msgs/String, JSON)
                                      └──▶ /cell_markers  (MarkerArray; meshes shown as bounding boxes only)
```

* `sim_node` owns the MuJoCo cell. Each `run_stage` call builds the cell for one stage
  (with a given fixture error) and runs the task controller. While it runs, it streams joint
  states, tool force and phase.
* `study_manager` runs the whole study through that service: nominal run, Monte Carlo
  fixture-tolerance trials, then sweeps (insertion offset, nutrunner torque, pad size).
  It then calls the analysis and writes `report.md`, `report.json` and CSV logs.
* The URDF is generated from the same UR5e data as the MuJoCo model, with ur_description's
  link and joint names (`base_link` … `tool0`, `shoulder_pan_joint` … `wrist_3_joint`). A test checks
  that both give the same tool pose, and that the zero pose matches UR's published DH numbers.

## URSim / real UR5e path

```
 MuJoCo stage ──▶ ur_program (waypoints every 0.1 s) ──▶ ur_bridge ──(FollowJointTrajectory)──▶ UR driver ──▶ URSim / UR5e
                                   │                              ◀──── /joint_states ─────────┘
                                   └──▶ rts_<stage>.script (plain UR program for the teach pendant)
```

```bash
ros2 run ur_client_library start_ursim.sh -m ur5e          # URSim at 192.168.56.101 (Docker)
ros2 launch robot_task_sim ur_driver.launch.py              # UR driver; then press Play in PolyScope
ros2 run robot_task_sim ur_bridge --ros-args -p stage:=pre_insert_pins
```

Contact phases are replayed as position only in this version. On a real robot, first do an "air run"
(`-p lift_mm:=30.0 -p time_scale:=2.0`) and see docs/RUN_ON_WSL_HUMBLE.md, "Before a real UR5e".
Don't run `sim.launch.py` and the UR driver at the same time: both publish the same TF frame names.

## Install (native ROS 2 Humble; for Jazzy replace humble with jazzy)

```bash
sudo apt install ros-humble-ros-base ros-humble-robot-state-publisher ros-humble-rviz2 python3-colcon-common-extensions
sudo apt install ros-humble-ur ros-humble-ros2controlcli   # UR driver, UR5e meshes, URSim script
pip install mujoco trimesh cryptography          # add --break-system-packages on Ubuntu 24.04
git clone https://github.com/aditya-n-sharma-1111/robot-task-simulator.git ~/rts_ws && cd ~/rts_ws
source /opt/ros/humble/setup.bash
colcon build && source install/setup.bash
```

## Run

```bash
# full study (about 3-4 min), report in ~/rts_out/report.md
ros2 launch robot_task_sim study.launch.py out_dir:=$HOME/rts_out

# watch it in RViz at real-time speed, quick version
ros2 launch robot_task_sim study.launch.py rviz:=true realtime_factor:=1.0 trials:=0 sweeps:=false

# or drive it by hand
ros2 launch robot_task_sim sim.launch.py rviz:=true realtime_factor:=1.0
ros2 service call /run_stage robot_task_sim_interfaces/srv/RunStage "{stage_name: pre_insert_pins, fixture_dx_mm: 0.8}"
ros2 topic echo /tool_wrench

# your own scenario / parts
ros2 launch robot_task_sim study.launch.py scenario:=/secure/my_cell.yaml out_dir:=/secure/out

# without the ROS graph (same results)
ros2 run robot_task_sim offline run /path/scenario.yaml --out out
ros2 run robot_task_sim offline encrypt part.stl part.stl.enc     # prints ROBOTSIM_PART_KEY
ros2 run robot_task_sim offline urdf /path/scenario.yaml > ur5e_tool.urdf
ros2 run robot_task_sim offline urscript /path/scenario.yaml pre_insert_pins --out pins.script
```

With Docker (no ROS install): `docker build -t robot_task_sim . && docker run --rm -v $PWD/out:/out robot_task_sim`

## Customer IP

Parts stay local. Encrypted meshes are decrypted in memory only. `proxy: bbox|hull` swaps in
safe geometry. RViz markers show meshes as bounding boxes only, and reports name parts by
alias plus a SHA-256 fingerprint. See `config/example_cell.yaml` for the part and feature format.

## Tests

`colcon test --packages-select robot_task_sim`, or `python3 -m pytest src/robot_task_sim/test`:
* the core study runs and catches the designed-in weak points
* encrypted mesh round-trip
* URDF forward kinematics equal MuJoCo's for all three tools; UR5e zero pose matches UR's DH data
* node wiring (`sim_node` + `study_manager`, and `ur_bridge` against a fake trajectory action server)
  over an in-process ROS stand-in. These are skipped where real ROS 2 is installed; there, use the launch files.

## Why MuJoCo and not Gazebo

The results depend on contact forces: pin jamming, socket seating, wiping force. MuJoCo
models those more stably and quickly than Gazebo, and it runs headless for Monte Carlo
batches. ROS 2 gives the standard robot description, topics, RViz, and a path to MoveIt 2
and real-hardware drivers. Next steps on the ROS side:
* Contact phases on the real UR5e with URScript `force_mode` (now: position replay only).
* Swap the built-in IK for MoveIt 2 planning (`ur_moveit_config` is already in `ros-humble-ur`).
* Use the real robot's extracted calibration in both the driver and the MuJoCo model.

## Limits

Rigid arm, soft contacts, convex-hull meshes, no thread/clamp model, coverage-based cleaning.
See section 9 of the generated report.

## License

Apache 2.0, see [LICENSE](LICENSE). UR5e kinematic and inertia parameters come from Universal Robots' ur_description (BSD-3-Clause).
