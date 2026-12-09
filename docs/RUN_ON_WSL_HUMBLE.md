# Run the UR5e version on WSL (Ubuntu 22.04, ROS 2 Humble)

Three parts. Do them in order; each one checks the one before.

* **Part A**: rebuild the workspace and run the MuJoCo study with the UR5e (no URSim needed).
* **Part B**: install the UR ROS 2 driver and test it with a *fake* arm (still no URSim).
* **Part C**: install Docker, start URSim, and run a task on the simulated UR controller.

Lines starting with `#` are comments; you don't type them.

---

## Part A: rebuild and run the study (about 10 minutes)

```bash
# 1. Keep your old version, just in case. Move it OUT of the workspace:
#    colcon builds every package it finds under ~/rts_ws, and two copies would clash.
cd ~/rts_ws
mv src ~/rts_src_generic_backup

# 2. Unzip the new version (copy the zip from the project files into ~/rts_ws first;
#    from Windows you can drag it into \\wsl$\Ubuntu-22.04\home\<you>\rts_ws)
unzip robot_task_sim_ros2_ur5e.zip        # gives src/ and docs/
rm -rf build install log                  # clean build, because files were renamed

# 3. Build
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

# 4. Tests (about 30 s). Expect "4 passed, 1 skipped" (the fake-ROS tests skip when real ROS is installed)
python3 -m pytest src/robot_task_sim/test -q

# 5. Full study, about 3 minutes. Report in ~/rts_out_ur5e/report.md
ros2 launch robot_task_sim study.launch.py out_dir:=$HOME/rts_out_ur5e

# 6. Watch the UR5e do one stage in RViz
ros2 launch robot_task_sim study.launch.py rviz:=true realtime_factor:=1.0 trials:=0 sweeps:=false
```

What you should see: the report header says **ur5e**, and the joints are called
`shoulder_pan_joint ... wrist_3_joint`. In RViz the arm is drawn with grey cylinders
until you install the UR packages in Part B; after that it uses the real UR5e meshes.

---

## Part B: the UR driver with a fake arm (about 10 minutes)

```bash
# 1. Install Universal Robots' ROS 2 packages (driver, description, meshes, URSim script)
sudo apt update
sudo apt install ros-humble-ur ros-humble-ros2controlcli

# 2. Rebuild so RViz picks up the UR5e meshes (open a new terminal first)
cd ~/rts_ws && source /opt/ros/humble/setup.bash && colcon build && source install/setup.bash
```

**Terminal 1**: start the driver with a fake arm (it pretends to be a UR5e and follows any command exactly)

```bash
source ~/rts_ws/install/setup.bash
ros2 launch robot_task_sim ur_driver.launch.py use_fake_hardware:=true
```

**Terminal 2**: send the pin-insertion motion to it

```bash
source ~/rts_ws/install/setup.bash
ros2 run robot_task_sim ur_bridge --ros-args -p stage:=pre_insert_pins -p controller:=joint_trajectory_controller
```

The arm in the driver's RViz window moves to the start pose (about 5 s), then does the
insertion motion. Terminal 2 ends with `Planned vs actual: worst joint ... off by ... deg`.
Files land in `~/rts_ursim/`: the UR program `rts_pre_insert_pins.script`, the plan, and the comparison.

---

## Part C: URSim in Docker (about 30 minutes the first time)

URSim is Universal Robots' own controller software (PolyScope) in a Docker container.
It behaves like a real UR5e on the network, but has **no contact physics**: it just moves.
That's why we keep MuJoCo for forces.

### C1. Install Docker inside Ubuntu (WSL)

Use Docker Engine *inside* WSL, not Docker Desktop: URSim needs its own little network
(192.168.56.x) that your Ubuntu can reach directly, and that only works when Docker runs in the same Ubuntu.
If you already have Docker Desktop, open it → Settings → Resources → WSL integration and switch
**off** Ubuntu-22.04 (or uninstall it).

```bash
sudo apt install -y docker.io
sudo usermod -aG docker $USER      # lets you run docker without sudo
# close the Ubuntu terminal and open a new one, so the group change applies
sudo service docker start          # needed after each Windows restart (unless systemd is on in WSL)
docker run --rm hello-world        # should print "Hello from Docker!"
```

### C2. Start URSim (UR5e)

**Terminal 1**:

```bash
source /opt/ros/humble/setup.bash
ros2 run ur_client_library start_ursim.sh -m ur5e
```

The first run downloads the URSim image (about 1–2 GB) and the External Control URCap.
It runs URSim at IP **192.168.56.101**. Open PolyScope in your Windows browser at
**http://localhost:6080/vnc.html** (or http://192.168.56.101:6080/vnc.html), then click *Connect*.

### C3. One-time setup in PolyScope

1. **Power on**: click the red button bottom-left → **ON** → **START** → **Exit**. The dot turns green.
2. **Tell the URCap where ROS is**: top bar *Installation* → *URCaps* → *External Control*.
   Set **Host IP = 192.168.56.1** (your Ubuntu, as seen from the container) and **port 50002**.
3. **Make the program**: *Program* tab → *URCaps* → *External Control* (adds the node).
   Save it (☰ menu → *Save Program As*) as `external_control`.

URSim remembers this in `~/.ursim/`, so next time you only do step 1 and load the program.

### C4. Connect ROS and run a task

**Terminal 2**: the driver, pointing at URSim

```bash
source ~/rts_ws/install/setup.bash
ros2 launch robot_task_sim ur_driver.launch.py
```

Then in PolyScope press **Play ▶** (bottom bar) on the `external_control` program.
Terminal 2 should print `Robot connected to reverse interface. Ready to receive control commands.`
Also check the speed slider at the bottom of PolyScope is at **100%**.

**Terminal 3**: run a stage on the simulated controller

```bash
source ~/rts_ws/install/setup.bash
ros2 run robot_task_sim ur_bridge --ros-args -p stage:=pre_insert_pins
# other stages: pre_clean_panel, assy_bolt_flange, post_bolt_near_wall, post_clean_around_bosses
# slower:       -p time_scale:=2.0
```

You'll see the arm move in PolyScope and in RViz. Results go to `~/rts_ursim/ursim_<stage>_compare.json`
(how far the controller's real joint angles were from the MuJoCo plan).

### C5. Run it as a plain UR program (no ROS)

The bridge also wrote `~/rts_ursim/rts_<stage>.script`. Or make one directly:

```bash
ros2 run robot_task_sim offline urscript $(ros2 pkg prefix robot_task_sim)/share/robot_task_sim/config/example_cell.yaml pre_insert_pins --out ~/.ursim/programs/rts_pins.script
```

`~/.ursim/programs` is the folder URSim sees, so in PolyScope: *Program* → new program →
*Advanced* → *Script* → choose *File* → `rts_pins.script` → Play.

### Stopping

Ctrl+C in each terminal. `docker stop ursim` if the container keeps running.

---

## Problems you might hit

| Symptom | Fix |
|---|---|
| `start_ursim.sh: docker: permission denied` | You skipped "close and reopen the terminal" after `usermod`. Or run `newgrp docker`. |
| `Cannot connect to the Docker daemon` | `sudo service docker start` |
| Browser can't open localhost:6080 | Wait 30 s after starting URSim; try http://192.168.56.101:6080/vnc.html |
| Driver never prints "connected to reverse interface" | In PolyScope check Host IP = 192.168.56.1 and that you pressed Play. Restart the driver, then Play again. |
| `Goal rejected` / `Trajectory controller not available` | Program not playing, or robot not powered on (green dot). `ros2 control list_controllers` should show `scaled_joint_trajectory_controller ... active`. |
| Arm moves very slowly | Speed slider in PolyScope is below 100%. The scaled controller follows it. |
| `pip` error about `--break-system-packages` | That flag is only for Ubuntu 24.04. On 22.04 just `pip install mujoco trimesh cryptography`. |

## Before a real UR5e (later)

* Do a first "air run" above the part, slowly: `-p lift_mm:=30.0 -p time_scale:=2.0`, speed slider at 25%, cell clear, hand on the E-stop.
* Contact phases (wiping, insertion, tightening) are replayed as pure position in this first version.
  On a real arm they must use UR `force_mode` (next step), or the arm will push as hard as its position error allows.
* Real robots have their own calibration (mm-level differences). Extract it with
  `ros2 launch ur_calibration calibration_correction.launch.py robot_ip:=<ip> target_filename:=$HOME/my_ur5e_calib.yaml`
  and pass `kinematics_params_file:=...` to the driver.
* The sim's `world` is the robot's `base_link`: place the real part where the scenario says (0.5 m in front of the base).
