# Learning ROS 2, Python (and later C++) from this project

You don't need to understand every line before you start. Nobody reads a codebase top to
bottom. The approach that works best is a loop:

> **run it → watch what happens → read the code that did it → change one small thing →
> guess what will happen → run again and check your guess.**

Each time round you understand one more piece. The rest of this guide gives you the words
you'll meet, a map, a reading order, tools to "see inside", Git and Docker basics, and
exercises in order of difficulty.

**Start with the pictures.** Open [ARCHITECTURE.md](ARCHITECTURE.md) first: four diagrams of
what runs, who talks to whom, the robot's frame tree and one simulation step. Keep it open
while you read code; every file below is a box or an arrow in one of those pictures.

---

## 0. Words you'll meet (plain-language glossary)

**Robotics**
* **Joint / link**: a link is a rigid piece of the arm; a joint is the motor between two links. The UR5e has 6 joints, so 6 numbers (angles, in radians) describe its pose.
* **TCP (tool centre point)**: the tip of the tool, the point we want to put somewhere.
* **Forward kinematics (FK)**: joint angles → where the TCP is. Easy, just geometry.
* **Inverse kinematics (IK)**: where I want the TCP → which joint angles get it there. Harder; we solve it a little bit every millisecond.
* **Frame / TF**: a coordinate system (an origin plus x, y, z axes). Every link has one. TF is ROS's way of keeping track of where each frame is.
* **URDF**: an XML file describing the robot's links and joints, so ROS tools (RViz) can draw it.
* **PID controller**: turns "how far off am I" into "how hard to push". P reacts to the error now, I to error that persists, D to how fast it's changing.
* **Torque**: twisting force at a joint, in newton-metres (Nm). Each UR5e joint has a maximum (150 Nm big joints, 28 Nm wrist joints).
* **Admittance / force control**: instead of "go to this position", "move until you feel 15 N". Used for wiping and pin insertion.
* **Monte Carlo trials**: run the same task many times with small random part-position errors to see how often it still works.

**ROS 2**
* **Node**: one running program in the ROS system (e.g. `sim_node`).
* **Topic**: a named stream of messages; anyone can publish, anyone can listen (e.g. `/joint_states`). Like a radio station.
* **Service**: a request with one reply (e.g. `run_stage`). Like a phone call.
* **Action**: a long job with progress and a final result (e.g. "follow this trajectory"). Like ordering food delivery with tracking.
* **Parameter**: a setting of a node you can change at start-up (`-p stage:=pre_insert_pins`).
* **Launch file**: a Python script that starts several nodes at once with their settings.
* **Package / workspace / colcon**: a package is a folder of related code; a workspace (`~/rts_ws`) holds packages; `colcon build` builds them and `source install/setup.bash` tells your terminal where they are.

**Tools**
* **MuJoCo**: the physics engine that computes motion and contact forces.
* **URSim**: Universal Robots' own controller software, run in Docker, that behaves like a real UR5e (without touching anything).
* **Docker image / container**: an image is a packaged program with everything it needs; a container is a running copy of it.
* **Git commit / push / pull**: a commit is a saved snapshot of your files; push sends commits to GitHub; pull brings GitHub's commits to your computer.
* **Pull request (PR)**: a proposed set of changes on GitHub that you review and then merge.

## 1. Map: what each file does

```
rts_ws/
├─ README.md                      the front page on GitHub
├─ LICENSE, .gitignore            licence; which files Git should never upload
├─ Dockerfile                     recipe to run the whole study inside Docker
├─ docs/                          ← you are here
│  ├─ ARCHITECTURE.md + diagrams/ pictures of how it all fits together. Read first.
│  ├─ RUN_ON_WSL_HUMBLE.md        step-by-step install and run
│  ├─ UR5E_RESULTS.md             what changed when the arm became a UR5e
│  └─ example_report_ur5e.md      a full study report, to see what the output looks like
└─ src/
   ├─ robot_task_sim_interfaces/  ROS "message definitions" package (CMake, generates code)
   │  └─ srv/RunStage.srv, RunStudy.srv   request/response formats of our two services
   └─ robot_task_sim/             the main package (Python)
      ├─ package.xml, setup.py, setup.cfg   how ROS/colcon builds and installs it
      ├─ config/example_cell.yaml  THE SCENARIO: robot, parts, tasks, tolerances. Start here.
      ├─ launch/                   "start these programs together with these settings"
      │  ├─ sim.launch.py          robot_state_publisher + sim_node (+ RViz)
      │  ├─ study.launch.py        sim.launch + study_manager
      │  └─ ur_driver.launch.py    UR's official driver for URSim / real UR5e
      ├─ robot_task_sim/           ROS nodes (the parts that talk on the ROS network)
      │  ├─ sim_node.py            owns the MuJoCo cell; service run_stage; publishes joint_states, tool_wrench…
      │  ├─ study_manager.py       calls run_stage many times (Monte Carlo, sweeps), writes the report
      │  ├─ ur_bridge.py           sends a stage's motion to URSim/real UR5e (action client)
      │  └─ offline.py             command-line tools without ROS (run, urdf, urscript, encrypt)
      ├─ robotsim/                 the simulation itself: plain Python + MuJoCo, NO ROS
      │  ├─ robot.py               the UR5e model (joints, masses, limits, collision shapes) + tools
      │  ├─ urdf.py                same UR5e as URDF for ROS/RViz
      │  ├─ sim.py                 the Cell: builds MuJoCo model, IK, joint servo, logging
      │  ├─ parts.py               workpieces: placeholder shapes, STL/STEP meshes, encryption
      │  ├─ tasks/common.py        force-control helpers used by all tasks
      │  ├─ tasks/cleaning.py      wiping passes, coverage; force loop now tunable
      │  ├─ tasks/insertion.py     pin insertion (blind vs spiral search)
      │  ├─ tasks/bolting.py       nutrunner: seat socket, tighten, torque reaction
      │  ├─ runner.py              runs one stage / the whole scenario
      │  ├─ metrics.py             numbers from a run (peak torque, clearance…), CSV logs
      │  ├─ report.py              turns all results into weak points + requirements (report.md)
      │  └─ ur_program.py          MuJoCo motion → UR waypoints, URScript program, planned-vs-actual
      ├─ rviz/cell.rviz            what RViz shows
      └─ test/                     automatic checks (pytest); test/fakeros = tiny fake ROS for tests
```

**The single most useful idea:** `robotsim/` knows nothing about ROS. `robot_task_sim/` is a
thin ROS layer around it. So you can learn Python with `robotsim/` and ROS with the nodes,
separately.

## 2. Reading order (one evening each)

0. `docs/ARCHITECTURE.md`: the four diagrams. Find each file below on them.
1. `config/example_cell.yaml`: plain settings. Change a number, rerun, see the report change.
2. `robotsim/runner.py` → `run_stage()`: the "story" of one stage, top to bottom.
3. `robotsim/tasks/insertion.py`: a short task. Look for `cell.move_to`, `cell.step`.
4. `robotsim/sim.py` → `Cell.step()`: one physics step: IK → joint servo → MuJoCo step → log.
5. `robotsim/robot.py`: how the UR5e is described (each link = a `<body>`, each joint turns about Z).
6. `robot_task_sim/sim_node.py`: a ROS node: publishers, a service, parameters.
7. `robot_task_sim/study_manager.py`: a ROS service *client*.
8. `robot_task_sim/ur_bridge.py`: a ROS *action client* + subscriber, talking to UR's driver.
9. `launch/*.launch.py`: how several nodes start together.

Tip: in VS Code, hold Ctrl and click any function name to jump to where it's defined; Alt+← jumps back.

## 3. Tools for seeing inside

**Python debugger (best for "what does this line do")**: In VS Code, open
`robotsim/tasks/insertion.py`, click left of a line number to set a red breakpoint, and run
`src/robot_task_sim/test/test_core_smoke.py` with the Testing panel's "Debug Test". Execution stops there;
hover over variables to see their values, press F10 to go line by line.

**Quick experiments**: `python3` in a terminal, then e.g.
```python
import sys; sys.path.insert(0, "src/robot_task_sim")
from robotsim.robot import RobotConfig, JOINTS
rc = RobotConfig(); print(rc.home, JOINTS)
```

**ROS command line (while `sim.launch.py` or the driver runs)**:
```bash
ros2 node list                    # which programs are running
ros2 topic list                   # which data streams exist
ros2 topic echo /joint_states     # watch one (Ctrl+C to stop)
ros2 topic hz /joint_states       # how often it's published
ros2 service list                 # callable functions
ros2 action list                  # long-running goals (the UR driver has some)
ros2 param list /sim_node         # settings of a node
rqt_graph                         # picture of who talks to whom
ros2 run tf2_tools view_frames    # PDF of all coordinate frames (base_link → … → tcp)
```

## 3b. Git and Docker: the few commands you need

**Git** (run inside `~/rts_ws`)
```bash
git status                  # what changed since the last commit? (run this a lot)
git pull                    # get the latest from GitHub (do this before you start working)
git checkout -b my-change   # start a branch for a new piece of work
git add path/to/file        # choose what goes into the next snapshot
git commit -m "what and why"   # save the snapshot
git push -u origin my-change   # send it to GitHub, then open a pull request there
git log --oneline           # history of snapshots
```
Never `git add` customer CAD, keys or big output files; `.gitignore` already blocks the usual ones.

**Docker** (only needed for URSim)
```bash
sudo service docker start   # start Docker after a Windows restart
docker ps                   # what containers are running
docker logs ursim           # what URSim printed
docker stop ursim           # stop URSim
```

## 4. Exercises (in order)

1. **YAML**: set `normal_force_n: 25` for `pre_clean_panel`, rerun the study with `trials:=0 sweeps:=false`. What happens to the weak points?
2. **YAML**: give the UR5e a weaker wrist: `torque_limit: [150,150,150,28,28,20]`. Which bolting results change?
3. **Python**: print the TCP position every 1000 steps inside `Cell.step()` (`if self.k % 1000 == 0: print(...)`).
4. **Python**: in `robotsim/robot.py` change `home`, run the tests. One fails? Read why.
5. **ROS CLI**: run `sim.launch.py rviz:=true realtime_factor:=1.0`, then call the service by hand
   (`ros2 service call /run_stage ...`, see README) and watch `/tool_wrench` with `ros2 topic echo`.
6. **ROS Python**: write a tiny node `force_watch.py` that subscribes to `/tool_wrench` and logs a warning when |F| > 50 N. Add it to `setup.py` `console_scripts`, rebuild, run.
7. **ROS**: add a parameter `max_force` to that node instead of the fixed 50.
8. **Launch**: add your node to `sim.launch.py`.
9. **URSim**: run `ur_bridge` with `time_scale:=2.0`, compare the two `*_compare.json` files.
10. **Git**: do exercise 1 on a branch, commit it, push it and open a pull request on GitHub. Merge it yourself.
11. **Bigger**: make the cleaning stages pass on the UR5e by tuning `force_gain` / `force_filter` in the YAML. Explain in one sentence why it works.

## 5. Learning resources (free)

**Python** (2–3 weeks part-time, enough for this code)
* The official tutorial, chapters 3–9: https://docs.python.org/3/tutorial/
* NumPy "absolute beginners": https://numpy.org/doc/stable/user/absolute_beginners.html
  (this code uses NumPy arrays everywhere: `np.array`, slicing like `q[:6]`, `@` for matrix multiply)
* Things you'll meet here: `@dataclass` (robot.py), f-strings `f"{x:.2f}"`, dictionaries, list comprehensions.

**ROS 2 Humble** (do them in this order)
* Beginner: CLI tools (nodes, topics, services, parameters, actions, launch): https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools.html
* Beginner: Client libraries: "Writing a simple publisher and subscriber (Python)" and "service and client (Python)": https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries.html
* Intermediate: "Writing an action server and client (Python)" (that's what `ur_bridge.py` is), launch files, tf2.
* UR driver docs: https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/

**Robotics maths** (when you're curious why IK works): Kevin Lynch, *Modern Robotics*,
free book and videos: https://modernrobotics.northwestern.edu (chapters 2–6).

**C++**
This project has no C++ on purpose: Python is quicker to change for studies. Learn C++
after you're comfortable with Python and ROS 2 basics:
* https://www.learncpp.com (chapters 0–13 first)
* ROS 2 Humble tutorials, the C++ (rclcpp) versions of the same publisher/subscriber/service/action exercises
* A good real project: rewrite `ur_bridge.py` in C++ with `rclcpp_action`. You'll know exactly what it should do, so you only have to learn the language.
* Reading real C++: UR's driver (`ur_robot_driver/src/hardware_interface.cpp`) is what talks to URSim.

## 6. Using Claude to learn

Ask for one file at a time, for example: *"Explain robotsim/tasks/insertion.py line by line,
assume I know basic Python"*, or *"Why does Cell.step() add qfrc_bias to the torque?"*.
Then try to change something yourself before asking for the answer.
