# Intelligent Robotics Project — Autonomous Multi-Room Mobile Manipulator

A **ROS 2 Jazzy** and **Gazebo Harmonic** simulation of a **TurtleBot3 Manipulation** robot (a differential-drive **TurtleBot3 Waffle Pi** base with a 4-DOF **OpenManipulator-X** arm, parallel-jaw gripper, 2D GPU LiDAR, IMU, front RGB-D camera, and an under-chassis vacuum pad) that autonomously explores an unknown multi-room house, avoids walking pedestrians in real time, cleans **Room Alpha**, and performs object pick-and-place in **Room Beta**.

> For original project objectives and background, see [docs/Project Proposal.md](docs/Project%20Proposal.md).

> **Quick links:** [Results](#10-results) · [Demo video](#11-demo-video) · [Team](#12-team--contributions)

---

## 1. System Requirements

Developed and tested on **Ubuntu 24.04 LTS (Noble Numbat)** (native Linux or Windows WSL2):

- **ROS 2 Distribution:** ROS 2 Jazzy Jalisco
- **Simulator:** Gazebo Harmonic (`gz-sim8`)
- **Python:** Python 3.10+ (Ubuntu 24.04 ships Python 3.12)
- **External Source Package (cloned into `src/`, gitignored):** `ROBOTIS-GIT/turtlebot3_manipulation` (`jazzy` branch — provides `turtlebot3_manipulation_description` meshes and Xacro macros, which are not distributed via `apt` on Jazzy)

---

## 2. First-Time Setup & Run

Run these steps once to set up a new machine and launch the full autonomous mission.

### Step 1: Install ROS 2 Jazzy & Gazebo Harmonic (skip if `/opt/ros/jazzy` already exists)

```bash
lsb_release -a          # must be Ubuntu 24.04 (noble)
sudo apt update && sudo apt install -y software-properties-common curl unzip git
sudo add-apt-repository -y universe

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz python3-colcon-common-extensions
```

### Step 2: Install Project ROS 2 Dependencies

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-dynamixel-sdk \
  ros-jazzy-turtlebot3-msgs \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-teleop-twist-keyboard
```

### Step 3: Clone This Repository & `turtlebot3_manipulation`

```bash
git clone https://github.com/ChrisDev18/intelligent-robotics-project.git
cd intelligent-robotics-project

# Official ROBOTIS meshes and URDF macros (not available via apt on Jazzy)
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_manipulation.git src/turtlebot3_manipulation
```

### Step 4: Build & Source the Workspace

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select turtlebot3_manipulation_description robot_bringup
source install/setup.bash
```

> Using `--symlink-install` links Python modules, launch files, configs, URDFs, and worlds into `install/`, so edits to existing files take effect immediately without rebuilding.

### Step 5: Launch the Full Autonomous Mission

```bash
# Full mission with walking humans + real-time LiDAR pedestrian avoidance:
ros2 launch robot_bringup mission.launch.py humans:=true
```

Or without walking humans:

```bash
ros2 launch robot_bringup mission.launch.py
```

**What to expect during startup:**
- `0–12 s`: Gazebo server starts, robot spawns, `arm_controller` / `gripper_controller` activate, and the Gazebo GUI window opens at ~12 s.
- `10–30 s`: `slam_toolbox`, Nav2 servers, RViz2, and `lifecycle_manager` start and activate.
- `~38 s`: `frontier_explorer` starts and the robot begins exploring.

In a **second terminal**, you can watch mission progress live:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /mission_status
```

---

## 3. Running on Subsequent Runs

Every time you open a new terminal to run the project:

1. **(Recommended) Clear any leftover simulation processes** — two simulations running at once cause `/clock` to jump backwards and stall Nav2:
   ```bash
   pkill -9 -f "gz sim"; pkill -9 -f "parameter_bridge"; ros2 daemon stop
   ```
2. **Source ROS 2 and the workspace:**
   ```bash
   cd /path/to/intelligent-robotics-project
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ```
3. **Run the full mission:**
   ```bash
   ros2 launch robot_bringup mission.launch.py humans:=true
   ```

> **When to rebuild:** Only re-run `colcon build --symlink-install --packages-select robot_bringup` if you added new files (launch files, worlds, Python scripts) or changed `setup.py` / `package.xml`.

### `mission.launch.py` Arguments

| Argument | Default | Description |
| :--- | :--- | :--- |
| `humans` | `false` | `true` uses `home.sdf` (3 walking humans) and enables real-time LiDAR `pedestrian_guard`; `false` uses `home_no_humans.sdf`. |
| `gui` | `true` | Start the Gazebo GUI window (`gui:=false` runs Gazebo headless for faster evaluation). |
| `rviz` | `true` | Start RViz2 showing the live SLAM map, costmaps, and Nav2 plan. |
| `discover_targets` | `true` | Visually locate the Alpha cleaning zone, Beta cube, and Beta drop spot with RGB-D (`false` uses fallback coordinates). |
| `interleaved_tasks` | `true` | Pause exploration and run each room task as soon as that room is entered (`false` finishes mapping first, then visits rooms). |
| `max_attempts` | `2` | Maximum tries per room task (including the first attempt). |

Example headless run with humans:
```bash
ros2 launch robot_bringup mission.launch.py humans:=true gui:=false rviz:=false
```

---

## 4. Repository Structure

```text
intelligent-robotics-project/
├── README.md                          # Main project guide
├── docs/
│   └── Project Proposal.md            # Original project proposal
├── tools/
│   ├── check-crossing.sh              # Fast headless Gazebo test for hallway pedestrian crossing
│   └── check_crossing.py              # Crossing test driver & laser-clearance verifier
├── results/
│   ├── no_humans/                     # 3 benchmark runs without people (CSV logs per run)
│   ├── with_humans/                   # 3 runs with walking people (CSV + chart)
│   └── demo/robot_mission_8x.mp4      # Full mission demo, 8x speed
└── src/
    ├── turtlebot3_manipulation/       # Cloned ROBOTIS Jazzy repo (gitignored)
    └── robot_bringup/                 # Unified ROS 2 ament_python package
        ├── config/
        │   ├── bridge_params.yaml     # Gazebo <-> ROS 2 topic & service bridge mappings
        │   ├── ros2_controllers.yaml  # arm_controller, gripper_controller & joint_state_broadcaster
        │   └── slam_toolbox.yaml      # Online async SLAM Toolbox parameters
        ├── launch/
        │   ├── mission.launch.py      # MAIN ENTRY POINT: full autonomous mission (SLAM + Nav2 + tasks)
        │   ├── explore.launch.py      # Live SLAM + Nav2 + frontier explorer (+ pedestrian_guard if humans:=true)
        │   ├── nav.launch.py          # Nav2 + AMCL navigation on a saved map
        │   ├── robot_in_home.launch.py# Spawn robot in home.sdf / home_no_humans.sdf / home_tasks.sdf
        │   ├── simulation.launch.py   # Core Gazebo Harmonic, URDF/Xacro, ros2_control, bridge & initial detach
        │   ├── slam.launch.py         # Manual teleop SLAM mapping + RViz
        │   └── world.launch.py        # Standalone home world + /clock bridge
        ├── maps/                      # Saved SLAM maps (home_map.*, explored_map.*)
        ├── robot_bringup/             # Python package & registered ROS 2 executables
        │   ├── mission_supervisor.py  # Orchestrates room tasks, retries, /mission_status & mission_results.csv
        │   ├── doorway_navigator.py   # RGB floor-colour room detection, passive target discovery & room handoff
        │   ├── frontier_explorer.py   # Autonomous SLAM frontier exploration (/exploration_pause, /exploration_done)
        │   ├── alpha_cleaning.py      # Room Alpha visual zone discovery, dirt spawning & vacuum sweeping
        │   ├── beta_pick_place.py     # Room Beta visual cube/drop discovery, arm grasping & placement
        │   ├── perception.py          # Pure-Python RGB-D segmentation, 3D back-projection & viewpoint sampling
        │   ├── pedestrian_node.py     # Real-time LiDAR velocity gatekeeper (/cmd_vel -> /pedestrian_guard/base_cmd)
        │   ├── pedestrian_guard.py    # 2D scan background subtraction, moving-cluster prediction & lane memory
        │   ├── crossing_prediction.py # Laser scan cluster segmentation & nearest-neighbour velocity tracking
        │   ├── save_map.py            # Saves live /map to .pgm + .yaml
        │   ├── test_robot.py          # Hardware/sensor self-test (6 sensors, base, arm, gripper)
        │   └── vacuum_demo.py         # Standalone dirt-spawning & vacuum pad demo
        ├── rviz/
        │   └── slam.rviz              # RViz2 layout for manual SLAM
        ├── test/
        │   ├── test_perception.py     # Unit tests for RGB-D perception & approach-pose selection
        │   ├── test_pedestrian_guard.py # Unit tests for real-time LiDAR pedestrian avoidance
        │   └── test_{copyright,flake8,pep257}.py
        ├── tools/                     # Offline non-ROS CLI scripts
        │   ├── generate_world.py      # Generates worlds/home.sdf & worlds/home_no_humans.sdf
        │   ├── make_task_world.py     # Generates worlds/home_tasks.sdf from home_no_humans.sdf
        │   ├── summarize_alpha_eval.py# Summarises Alpha cleaning evaluation CSV logs
        │   └── summarize_beta_eval.py # Summarises Beta pick-and-place evaluation CSV logs
        ├── urdf/
        │   ├── turtlebot3_manipulation.urdf.xacro         # Master robot Xacro (base + arm + RGB-D + vacuum pad)
        │   ├── open_manipulator_x.urdf.xacro              # Local OpenManipulator-X Xacro with collision/arm fixes
        │   ├── turtlebot3_manipulation_gz.xacro           # Gazebo Harmonic sensors, friction, DiffDrive & DetachableJoint
        │   └── turtlebot3_manipulation.ros2_control.xacro # gz_ros2_control interfaces (Jazzy mimic-joint fix)
        ├── worlds/
        │   ├── home.sdf               # Full house: Hall + Alpha + Beta, furniture & 3 walking humans
        │   ├── home_no_humans.sdf     # Same house without walking humans
        │   └── home_tasks.sdf         # Stripped-down practice world (walls, floors & Beta cube only)
        ├── package.xml                # Audited ROS 2 package manifest
        ├── setup.cfg
        └── setup.py                   # Installs assets & registers all 9 console_scripts
```

Runtime directories (`build/`, `install/`, `log/`) are generated by `colcon` / ROS 2 and gitignored.

---

## 5. System Architecture & How It Works

```mermaid
flowchart TB
    subgraph Sim["Gazebo Harmonic Simulation"]
        World["home.sdf / home_no_humans.sdf\n(Hall + Room Alpha + Room Beta + 3 Actors)"]
        Robot["TurtleBot3 Waffle Pi + OpenManipulator-X\n• 2D GPU LiDAR (/scan)\n• IMU (/imu) & Wheel Odom (/odom, /tf)\n• Front RGB-D (/rgbd_camera/*)\n• Under-chassis vacuum_link\n• DetachableJoint (/beta_pick_item/attach|detach)"]
        World --- Robot
    end

    Bridge["ros_gz_bridge + gz_ros2_control"]
    Guard["pedestrian_guard (when humans:=true)\nReal-time /scan + /odom velocity gatekeeper\n/cmd_vel -> /pedestrian_guard/base_cmd"]

    subgraph Nav["Mapping & Navigation"]
        SLAM["slam_toolbox\n(/map, map -> odom)"]
        Nav2["Nav2 Stack\n(controller, planner, collision_monitor, bt_navigator)"]
        Explorer["frontier_explorer"]
    end

    subgraph Mission["Mission Control & Tasks"]
        Doorway["doorway_navigator\n(RGB floor detection + passive perception)"]
        Supervisor["mission_supervisor\n(/mission_status, retries, mission_results.csv)"]
        Alpha["alpha_cleaning\n(RGB-D zone discovery + vacuum sweep)"]
        Beta["beta_pick_place\n(RGB-D cube/drop discovery + arm pick/place)"]
    end

    Robot <--> Bridge
    Bridge <--> SLAM
    Bridge <--> Nav2
    Bridge <--> Doorway
    Nav2 -->|"/cmd_vel"| Guard
    Alpha -->|"/cmd_vel"| Guard
    Beta -->|"/cmd_vel"| Guard
    Guard -->|"/pedestrian_guard/base_cmd"| Bridge
    SLAM --> Nav2
    Nav2 <--> Explorer
    Doorway <--> Explorer
    Doorway -->|"/room_alpha/ready, /room_beta/ready"| Supervisor
    Supervisor --> Alpha
    Supervisor --> Beta
```

### Full Mission Flow (`mission.launch.py`)
1. **Live Exploration & Room Detection:** `frontier_explorer` explores the unknown house using SLAM and Nav2 while `doorway_navigator` monitors the front RGB-D camera for room floor colours (**yellow** = Room Alpha, **mint/green** = Room Beta) and passively maps visible task targets.
2. **Interleaved Task Execution:** As soon as the robot enters either Room Alpha or Room Beta, `doorway_navigator` pauses exploration (`/exploration_pause`) and latches `/room_alpha/ready` or `/room_beta/ready`. `mission_supervisor` spawns the corresponding task node (`alpha_cleaning` or `beta_pick_place`) with `use_sim_time:=true` and `discover_targets:=true`, retrying once on failure.
3. **Completion & Return Home:** Once a room task publishes `/room_<name>/done`, exploration resumes until the second room is completed and the house is fully mapped (`/exploration_done`). `doorway_navigator` then drives back to the home corner `(0.5, 0.5)` in map frame, and `mission_supervisor` publishes `done` (or `done_with_failures`) on `/mission_status` and appends a summary row to `log/mission_results.csv`.

### Real-Time LiDAR Pedestrian Avoidance (`pedestrian_guard`)
When `humans:=true`, `robot_in_home.launch.py` launches `pedestrian_guard` (`pedestrian_node.py`) and remaps `ros_gz_bridge` from `/cmd_vel` to `/pedestrian_guard/base_cmd`. Because all motion commands (both Nav2 and direct closed-loop task controllers) funnel through this single chokepoint:
- It operates **purely from live `/scan` and `/odom`** (no prior knowledge of world files or scripted paths).
- Filters robot-body and lifted-arm self-hits (`< 0.26 m`, matching Nav2's `obstacle_min_range`).
- Clusters 2D scan returns and performs static-cell background subtraction so walkers next to walls or furniture are not merged into static clusters.
- Tracks moving clusters (`0.14–1.8 m/s`), predicts a `2.8 s` constant-velocity horizon against the robot's commanded arc (`0.76 m` clearance), and keeps a `2.0 s` walking-lane memory to handle brief occlusions.
- When a collision risk is detected, zeroes `linear.x` (while preserving `angular.z` for in-place turns) and holds for `0.65 s` — unless continuing forward actively *increases* clearance (allowing the robot to exit a crossing cleanly).

### Robot Hardware & Gazebo Configuration Highlights
- **Composite URDF (`turtlebot3_manipulation.urdf.xacro`):** Combines ROBOTIS Waffle Pi + local `open_manipulator_x.urdf.xacro`, front `rgbd_camera_link` (`xyz="0.073 0.0 0.084"`), and visual-only under-chassis `vacuum_link` (`0.16 × 0.16 × 0.006 m` cyan pad at `xyz="-0.040 0.0 -0.005"`, no collision geometry so it never drags).
- **ROS 2 Jazzy Mimic Joint Fix (`turtlebot3_manipulation.ros2_control.xacro`):** `gripper_right_joint` mirrors `gripper_left_joint` with `<state_interface>` only (no `<command_interface>`), preventing Jazzy `ros2_control` startup aborts.
- **Controller Spawner Timeouts (`simulation.launch.py`):** Uses `--switch-timeout 30.0` so integrated GPUs / WSL2 have time to compile Ogre2 shaders without controller activation timeouts.
- **Arm/Cube LiDAR Clearance:** Nav2 (`explore.launch.py`) sets `raytrace_min_range: 0.26` and `obstacle_min_range: 0.26`, and `beta_pick_place` lifts the cube in `CARRY_POSE` (`z ≈ 0.23 m`) well above the `z = 0.132 m` LiDAR plane so the carried cube never creates phantom obstacles.

### Room Tasks & Autonomous Perception
- **Room Alpha Vacuum Cleaning (`alpha_cleaning.py` + `perception.py`):** Visually detects the slate-blue cleaning zone via RGB-D depth back-projection, clamps nominal bounds (`2.29 × 1.57 m`) to free `/map` space, spawns a grid of visual dirt discs via `/world/empty/create`, executes a lawnmower sweep, and deletes each dirt disc via `/world/empty/remove` as `vacuum_link` passes over it. Logs coverage & dirt-removal metrics to `log/alpha_cleaning_eval.csv`.
- **Room Beta Pick-and-Place (`beta_pick_place.py` + `perception.py`):** Visually detects the orange cube and magenta drop spot via RGB-D, computes collision-free approach poses from `/map`, refines alignment with camera visual servoing, grasps and attaches the cube via Gazebo's `DetachableJoint` (`/beta_pick_item/attach`), carries it in high `CARRY_POSE`, compensates for the exact held gripper offset so the cube lands centred on the drop spot, settles the arm to zero velocity, and detaches (`/beta_pick_item/detach`). Logs separate pickup and placement distance errors (against read-only Gazebo ground truth `/eval/gz_dynamic_poses`) to `log/beta_pick_place_eval.csv`.

---

## 6. World Layout, Coordinates & Regenerating Worlds

World origin `(0, 0)` is the bottom-left outer corner (`x` east, `y` north, in metres). The robot spawns at `(19.21, 0.79)` facing east, so:

$$\text{map / odom}(x, y) = \text{world}(x, y) - (19.21,\ 0.79)$$

| Feature | World `(x, y)` m | Map / Odom `(x, y)` m | Notes |
| :--- | :--- | :--- | :--- |
| **Robot spawn** | `(19.21, 0.79)` | `(0.00, 0.00)` | Bottom-right of Hall, faces east |
| **Door Alpha** | `(4.60, 7.00)` | `(-14.61, 6.21)` | Gap `x ∈ [4.0, 5.2]` into Room Alpha (yellow floor, `x 0–10, y 7–12`) |
| **Door Beta** | `(15.40, 7.00)` | `(-3.81, 6.21)` | Gap `x ∈ [14.8, 16.0]` into Room Beta (mint floor, `x 10–20, y 7–12`) |
| **Alpha clean zone** | centre `(6.79, 9.14)` | centre `(-12.42, 8.35)` | `2.29 × 1.57 m` slate-blue patch (`x 5.65–7.94, y 8.36–9.93`) |
| **Beta pick item** | `(12.86, 8.21)` | `(-6.35, 7.42)` | `0.15 m` orange cube (`0.2 kg`, model `beta_pick_item`) |
| **Beta drop spot** | `(18.98, 9.30)` | `(-0.23, 8.51)` | `0.54 × 0.54 m` magenta square |
| **`human_alpha`** | `(4.70, 8.35) ↔ (4.70, 10.85)` | — | 4 s/leg; crosses approach between Door Alpha and clean zone |
| **`human_beta`** | `(15.20, 10.90) ↔ (15.20, 8.30)` | — | 4 s/leg; crosses central corridor between cube and drop spot |
| **`human_hall`** | `(7.21, 6.29) ↔ (7.21, 3.00)` | — | 4 s/leg; crosses main east–west Hall corridor |

### Editing & Regenerating Worlds
Always edit [src/robot_bringup/tools/generate_world.py](src/robot_bringup/tools/generate_world.py) (never hand-edit the `.sdf` files), then regenerate all three worlds:

```bash
python3 src/robot_bringup/tools/generate_world.py   # writes worlds/home.sdf & worlds/home_no_humans.sdf
python3 src/robot_bringup/tools/make_task_world.py  # writes worlds/home_tasks.sdf from home_no_humans.sdf
```

---

## 7. Running Individual Components, Evaluation & Tests

### Other Launch Files

| Command | Purpose |
| :--- | :--- |
| `ros2 launch robot_bringup explore.launch.py humans:=true` | Live SLAM + Nav2 + autonomous frontier exploration (with `pedestrian_guard` when `humans:=true`). |
| `ros2 launch robot_bringup nav.launch.py humans:=true` | Nav2 + AMCL on the saved `maps/home_map.yaml`. |
| `ros2 launch robot_bringup robot_in_home.launch.py world:=home_tasks.sdf` | Stripped-down practice world (walls, floors & Beta cube only; no furniture/humans). Add `start_rviz:=true` for RViz. |
| `ros2 launch robot_bringup slam.launch.py` | Manual teleop SLAM mapping + RViz (`rviz/slam.rviz`). |
| `ros2 launch robot_bringup simulation.launch.py` | Empty Gazebo world + robot + controllers (for `test_robot` / `vacuum_demo`). |
| `ros2 launch robot_bringup world.launch.py` | Standalone home world + `/clock` bridge (no robot). |

### Standalone Nodes & Utilities

```bash
# Keyboard teleop (click inside terminal: i/k/,/j/l)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.3

# Hardware & sensor self-test (launch simulation.launch.py first)
ros2 run robot_bringup test_robot

# Standalone dirt-hoovering demo (launch simulation.launch.py first)
ros2 run robot_bringup vacuum_demo

# Save live SLAM /map to maps/explored_map.{pgm,yaml}
ros2 run robot_bringup save_map src/robot_bringup/maps/explored_map

# Run Alpha or Beta task standalone (e.g. alongside nav.launch.py or world:=home_tasks.sdf)
ros2 run robot_bringup alpha_cleaning --ros-args -p use_sim_time:=true -p scenario:=standalone
ros2 run robot_bringup beta_pick_place --ros-args -p use_sim_time:=true -p scenario:=standalone
```

> Both `alpha_cleaning` and `beta_pick_place` support `-p discover_targets:=true|false`, `-p wait_for_ready:=true|false`, and `-p scenario:=<tag>`.

### Tests & Evaluation Summaries

```bash
# Unit tests (perception + real-time LiDAR pedestrian guard)
PYTHONPATH=src/robot_bringup pytest -v \
  src/robot_bringup/test/test_pedestrian_guard.py \
  src/robot_bringup/test/test_perception.py

# Fast headless Gazebo regression test for crossing human_hall twice
bash tools/check-crossing.sh

# Offline evaluation CSV summaries (written to log/ during runs)
python3 src/robot_bringup/tools/summarize_alpha_eval.py log/alpha_cleaning_eval.csv --by-scenario
python3 src/robot_bringup/tools/summarize_beta_eval.py  log/beta_pick_place_eval.csv --by-scenario
```

Mission-level summaries (task order, exploration time, Alpha/Beta success, attempts, and total duration) are appended to `log/mission_results.csv`.

---

## 8. Key ROS 2 Topics, Actions & Services

| Interface | Type | Role |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Base velocity commands (gated via `/pedestrian_guard/base_cmd` when `humans:=true`) |
| `/odom`, `/tf`, `/clock` | `Odometry`, `TFMessage`, `Clock` | Wheel odometry, transforms, and simulation clock |
| `/scan`, `/imu` | `LaserScan`, `Imu` | 2D GPU LiDAR (720 pts, 10 m) and 100 Hz IMU |
| `/rgbd_camera/{image,depth_image,camera_info,points}` | `Image`, `CameraInfo`, `PointCloud2` | Front RGB-D camera for room floors and target discovery |
| `/arm_controller/follow_joint_trajectory` | `FollowJointTrajectory` action | 4-DOF OpenManipulator-X arm (`joint1`–`joint4`) |
| `/gripper_controller/gripper_cmd` | `GripperCommand` action | Parallel-jaw gripper (`+0.018` open, `-0.005` close) |
| `/world/empty/create`, `/world/empty/remove` | `SpawnEntity`, `DeleteEntity` services | Spawn and hoover Alpha dirt discs in Gazebo |
| `/beta_pick_item/attach`, `/beta_pick_item/detach` | `std_msgs/msg/Empty` | Gazebo `DetachableJoint` grasp/release for the Beta cube |
| `/exploration_pause`, `/exploration_done` | `std_msgs/msg/Bool` | Pause/resume frontier exploration and signal map completion |
| `/room_alpha/{ready,done}`, `/room_beta/{ready,done}` | `std_msgs/msg/Bool` (`TRANSIENT_LOCAL`) | Room task handoff flags between `doorway_navigator` and `mission_supervisor` |
| `/mission_status` | `std_msgs/msg/String` (`TRANSIENT_LOCAL`) | Live stage (`exploring`, `cleaning_alpha`, `beta_pick_place`, `finishing_map`, `returning_home`, `done`) |
| `/eval/gz_dynamic_poses` | `tf2_msgs/msg/TFMessage` | Read-only Gazebo ground-truth poses used strictly for offline/post-trial accuracy metrics |

---

## 9. Troubleshooting & Performance Tips

- **`Detected jump back in time`, `[NO DATA YET]`, or Nav2 never becomes active:**
  An old Gazebo or bridge process is still running in the background and publishing a second `/clock`. Stop everything and verify `/clock` has 0 publishers before relaunching:
  ```bash
  pkill -9 -f "gz sim"; pkill -9 -f "parameter_bridge"; pkill -9 -f "/opt/ros/jazzy"
  ros2 daemon stop
  ros2 topic info /clock --no-daemon   # should show 1 publisher once launched
  ```
- **Simulation feels slow on laptops / WSL2 (RTF ~25–40%):**
  GPU LiDAR + RGB-D Ogre2 rendering typically runs below real time on integrated graphics. This is normal — controllers and timeouts use simulation time. If Gazebo is black or extremely slow (`< 5%` RTF), run `glxinfo -B | grep renderer`; if it says `llvmpipe`, update your Windows GPU driver and run `wsl --update` / `wsl --shutdown`. You can also launch with `gui:=false` or `rviz:=false` to save GPU load.
- **Simulation fails to render on a macOS UTM Virtual Machine (Ogre2 unsupported):**
  In [src/robot_bringup/urdf/turtlebot3_manipulation_gz.xacro](src/robot_bringup/urdf/turtlebot3_manipulation_gz.xacro), change `<render_engine>ogre2</render_engine>` to `<render_engine>ogre</render_engine>`.
- **`file not found` after adding a new launch file or world:**
  Re-run `colcon build --symlink-install --packages-select robot_bringup` and `source install/setup.bash`.
- **Quick health checks while running:**
  ```bash
  ros2 topic info /clock --no-daemon     # Publisher count must be 1
  ros2 topic hz /scan                    # ~10-15 Hz LiDAR
  ros2 control list_controllers          # joint_state_broadcaster, arm_controller, gripper_controller active
  ros2 topic echo /mission_status        # current mission phase
  ```

---

## 10. Results

All runs: full autonomous mission from one launch command (explore, find both rooms, clean Alpha, pick and place in Beta, return home), Gazebo simulation on a laptop.

### Without people (3 runs)

| Measure | Run 1 | Run 2 | Run 3 | Average | ± SD |
| --- | --- | --- | --- | --- | --- |
| Mission completed | Yes | Yes | Yes | 3 of 3 | – |
| Exploration time (s) | 197.4 | 302.3 | 289.7 | 263.1 | ± 57.3 |
| Alpha task time (s) | 177.6 | 160.6 | 151.2 | 163.1 | ± 13.4 |
| Dirt collected | 7/9 | 7/9 | 6/9 | 20/27 (74.1%) | ± 6.4% |
| Beta task time (s) | 179.1 | 147.5 | 131.5 | 152.7 | ± 24.2 |
| Pick error (mm) | 21.0 | 19.9 | 19.1 | 20.0 | ± 1.0 |
| Placement error (mm) | 13.3 | 16.2 | 14.0 | 14.5 | ± 1.5 |
| End-to-end time (s) | 700 | 816 | 746 | 754 | ± 58.4 |

± SD = sample standard deviation across the 3 runs. Logs: [results/no_humans/](results/no_humans/).

### With three walking people (3 runs)

| Measure | Run 1 | Run 2 | Run 3 | Average | Without people |
| --- | --- | --- | --- | --- | --- |
| Mission completed | Yes | Yes | Yes | 3 of 3 | 3 of 3 |
| Exploration time (s) | 365.8 | 667.4 | 1,094.2 | 709.1 | 263.1 |
| Alpha task time (s) | 154.6 | 161.0 | 146.3 | 154.0 | 163.1 |
| Beta task time (s) | 128.6 | 125.0 | 118.8 | 124.1 | 152.7 |
| Whole mission (s) | 836 | 1,130 | 1,542 | 1,169.3 | 754.0 |

With people the whole mission took 55% longer on average. People and the pedestrian guard were switched on together, and exploration time includes the room tasks, so the waiting time for people cannot be separated out. Data: [results/with_humans/](results/with_humans/).

Pick and placement errors come from the robot's own pose estimate. In a separate check against Gazebo's ground truth, the cube landed 1.1 cm from the centre of the drop spot.

---

## 11. Demo Video

[results/demo/robot_mission_8x.mp4](results/demo/robot_mission_8x.mp4): one full mission with Gazebo and RViz side by side, at 8x speed.

---

## 12. Team & Contributions

| Member | Contribution |
| --- | --- |
| Shubham Worlikar | Integration lead: home world, SLAM mapping, Nav2 and frontier exploration; mission supervisor; end-to-end fixes and full-system tests |
| Ethan Katz | Robot and sensors in Gazebo; Beta pick and place; RGB-D object discovery; vacuum demo; merged the human-avoidance code; README |
| Tanush Karandikar | RGB room detection, doorway navigation and room hand-off; SLAM tuning; world sensors |
| Chris Wilson | ROS 2 package structure; Alpha cleaning (coverage lanes and dirt pickup); README and troubleshooting guide |
| Ruiheng Guo | Evaluation: 3 full test runs without people, with mission, cleaning and pick-and-place results |
| Baitong Hou | Human avoidance (pedestrian guard, crossing prediction, pedestrian map); 3 runs with people; demo video and results chart |
