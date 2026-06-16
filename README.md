# 🤖 2wd_sim — 2-Wheel Differential Drive Robot Simulation

### A Complete ROS 2 Humble Study Guide

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Gazebo Classic](https://img.shields.io/badge/Gazebo-Classic_11-F58113?style=for-the-badge)](http://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-3.10+-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-Apache_2.0-green?style=for-the-badge)](LICENSE)

> **Learning Goal:** By the end of this guide you will understand how to describe
> a robot in URDF/Xacro, simulate it in Gazebo Classic, control it over ROS 2
> topics, and read back odometry — all from a single `ros2 launch` command.

---

## 📚 Table of Contents

| # | Section |
|---|---|
| 1 | [Project Overview](#1-project-overview) |
| 2 | [How Everything Fits Together](#2-how-everything-fits-together) |
| 3 | [Repository Structure Explained](#3-repository-structure-explained) |
| 4 | [Prerequisites](#4-prerequisites) |
| 5 | [Workspace Setup](#5-workspace-setup) |
| 6 | [Building the Package](#6-building-the-package) |
| 7 | [Launching the Simulation](#7-launching-the-simulation) |
| 8 | [Controlling the Robot](#8-controlling-the-robot) |
| 9 | [Topics, Services & TF Tree](#9-topics-services--tf-tree) |
| 10 | [Understanding the URDF / Xacro](#10-understanding-the-urdf--xacro) |
| 11 | [Understanding the Launch File](#11-understanding-the-launch-file) |
| 12 | [Parametric Configuration](#12-parametric-configuration) |
| 13 | [Debugging & Troubleshooting](#13-debugging--troubleshooting) |
| 14 | [Next Steps & Extensions](#14-next-steps--extensions) |
| 15 | [Concept Reference Glossary](#15-concept-reference-glossary) |

---

## 1. Project Overview

### What is this repository?

`2wd_sim` is a **complete, beginner-friendly ROS 2 simulation package** for a
2-wheel differential drive (2WD) mobile robot. It is designed to be used as a
learning resource — every file is annotated, every design decision is explained,
and this README walks you through the entire stack from zero to a moving robot
in Gazebo.

### What is a 2-Wheel Differential Drive Robot?

A differential drive robot is one of the simplest and most common mobile robot
configurations. It has:

- **Two driven wheels** — one on the left, one on the right, mounted on a
  shared axle.
- **One passive caster wheel** — a freely rotating ball or wheel at the front
  or rear to keep the robot level.

Motion is controlled by varying the **speed difference** (differential) between
the two driven wheels:

```
Both wheels same speed forward  → drives straight
Left wheel faster               → turns right
Right wheel faster              → turns left
Wheels same speed, opposite dir → spins in place
```

This is mathematically described by the **differential drive kinematic model**:

```
v  = (v_right + v_left) / 2          # linear velocity
ω  = (v_right - v_left) / wheel_sep  # angular velocity
```

Where `wheel_sep` is the distance between the two wheels.

### Why simulate before building hardware?

Simulation lets you:
- Test control algorithms without risking hardware damage.
- Run experiments faster than real-time.
- Reproduce exact conditions for debugging.
- Develop software on a laptop without a physical robot.

---

## 2. How Everything Fits Together

Understanding how ROS 2, URDF/Xacro, and Gazebo cooperate is the key insight
of this package. Here is the complete data flow:

```
┌─────────────────────────────────────────────────────────────────┐
│                        Your Terminal                            │
│   ros2 launch 2wd_sim gazebo.launch.py                         │
└────────────────────┬────────────────────────────────────────────┘
                     │ starts
          ┌──────────┴──────────────────────────┐
          │                                      │
          ▼                                      ▼
 ┌─────────────────┐                  ┌──────────────────────┐
 │  Gazebo Classic  │                  │ robot_state_publisher│
 │  (gzserver +    │◄── /robot_desc ──│                      │
 │   gzclient)     │    topic         │  reads: robot.urdf   │
 │                  │                  │  publishes: /tf      │
 │  Physics engine  │                  │             /robot_  │
 │  renders world   │                  │             description│
 └────────┬─────────┘                  └──────────────────────┘
          │                                      ▲
          │ gazebo_ros_diff_drive plugin          │ xacro processes
          │                                      │ robot.urdf.xacro
          ├── subscribes to ──► /cmd_vel         │
          ├── publishes ──────► /odom            │
          ├── publishes ──────► /tf              │
          └── publishes ──────► /joint_states    │
                                                  │
 ┌─────────────────────────────────────────────┐  │
 │  You (operator or Nav2 / teleop node)       │  │
 │  ros2 topic pub /cmd_vel Twist {...}        │  │
 └─────────────────────────────────────────────┘  │
                                                  │
 ┌─────────────────────────────────────────────┐  │
 │  urdf/robot.urdf.xacro ────────────────────►┘  │
 │  (processed at launch time by xacro)           │
 └─────────────────────────────────────────────┘
```

### The four key tools and their roles

| Tool | Role in this project |
|---|---|
| **URDF** (Unified Robot Description Format) | XML format that describes the robot's links (physical bodies) and joints (connections). The "blueprint" of the robot. |
| **Xacro** (XML Macros) | A preprocessor for URDF. Allows variables, macros, conditionals. Makes URDF modular and reusable. |
| **Gazebo Classic** | Physics simulator. Reads the URDF/SDF, simulates gravity, friction, wheel contact, and renders a 3D scene. |
| **ROS 2** | Middleware. Manages communication between nodes via topics, services, and actions. Ties everything together. |

---

## 3. Repository Structure Explained

```
2wd_sim/
│
├── CMakeLists.txt        ← Tells colcon HOW to build the package
├── package.xml           ← Declares the package name, version, dependencies
├── README.md             ← This file
├── LICENSE               ← Apache 2.0 open-source license
├── .gitignore            ← Prevents build artifacts from being committed
│
├── launch/
│   └── gazebo.launch.py  ← Python launch file: starts everything with one command
│
├── urdf/
│   └── robot.urdf.xacro  ← Robot description (geometry, physics, plugins)
│
├── worlds/
│   └── empty.world       ← Gazebo SDF world: ground, lighting, physics settings
│
├── config/
│   └── controllers.yaml  ← ros2_control config (ready for Nav2 migration)
│
├── rviz/
│   └── robot.rviz        ← RViz2 display configuration
│
└── meshes/               ← Empty: for future 3D mesh files (.dae, .stl)
```

### Why this directory layout?

ROS 2 convention (REP-149) recommends separating robot description (`urdf/`),
launch files (`launch/`), and configuration (`config/`) into distinct folders.
This makes the package:
- Easy to navigate for new contributors.
- Compatible with tools like `robot_state_publisher` and `xacro` that expect
  standard paths.
- Installable via `ament_cmake` install rules in `CMakeLists.txt`.

---

## 4. Prerequisites

### System Requirements

| Software | Version | Purpose |
|---|---|---|
| Ubuntu | 22.04 LTS (Jammy Jellyfish) | Only officially supported OS for ROS 2 Humble |
| ROS 2 | Humble Hawksbill | Robot middleware and tooling |
| Gazebo | Classic 11 | Physics simulation |
| Python | 3.10+ | Launch files and tooling |
| Git | Any recent | Cloning this repository |

> ⚠️ **Important:** ROS 2 Humble **only** officially supports Ubuntu 22.04.
> Do **not** use Ubuntu 20.04 or 24.04 for this tutorial.

### Step 1 — Install ROS 2 Humble

If you have not installed ROS 2 Humble yet, follow the official Debian
installation guide:

```bash
# Set locale
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Add the ROS 2 apt repository
sudo apt install -y software-properties-common curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS 2 Humble Desktop (includes RViz2, demos, tutorials)
sudo apt update
sudo apt install -y ros-humble-desktop

# Install colcon build tool
sudo apt install -y python3-colcon-common-extensions

# Install rosdep (dependency manager)
sudo apt install -y python3-rosdep
sudo rosdep init
rosdep update
```

### Step 2 — Install Gazebo Classic and ROS 2 Gazebo Bridge

```bash
sudo apt update
sudo apt install -y \
  gazebo \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros \
  ros-humble-gazebo-plugins \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-tf2-tools \
  ros-humble-rqt-graph \
  ros-humble-rqt-tf-tree
```

### Step 3 — Verify your installation

```bash
# Verify ROS 2
source /opt/ros/humble/setup.bash
ros2 --version
# Expected: ros2cli 0.18.x

# Verify Gazebo
gazebo --version
# Expected: Gazebo multi-robot simulator, version 11.x.x

# Verify xacro
xacro --help
# Expected: usage: xacro ...
```

---

## 5. Workspace Setup

A **colcon workspace** is a directory tree that colcon uses to build, install,
and source ROS 2 packages. It always has this structure:

```
ros2_ws/          ← workspace root (you name this)
├── src/          ← your source packages live here
├── build/        ← generated by colcon build (do NOT edit)
├── install/      ← installed files (do NOT edit)
└── log/          ← build logs
```

### Clone the repository

```bash
# Step 1: Source ROS 2 (do this in every new terminal)
source /opt/ros/humble/setup.bash

# Step 2: Create the workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Step 3: Clone this repository
git clone https://github.com/JosiahSK/2wd_sim.git

# Step 4: Go back to the workspace root
cd ~/ros2_ws
```

### What does `git clone` do?

`git clone` downloads an exact copy of the repository (all files + full
version history) into a new local folder. After cloning, your workspace
`src/` directory looks like:

```
~/ros2_ws/src/
└── 2wd_sim/
    ├── CMakeLists.txt
    ├── package.xml
    └── ...
```

---

## 6. Building the Package

### Step 1 — Resolve dependencies with rosdep

`rosdep` reads your `package.xml` and automatically installs any missing
system-level or ROS dependencies:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

**Flag breakdown:**

| Flag | Meaning |
|---|---|
| `--from-paths src` | Search for `package.xml` files inside `src/` |
| `--ignore-src` | Skip packages that are already in your `src/` folder |
| `-r` | Continue even if some packages are not found (rosdep skips them) |
| `-y` | Answer "yes" to all prompts automatically |

### Step 2 — Build with colcon

```bash
colcon build --packages-select 2wd_sim --symlink-install
```

**Flag breakdown:**

| Flag | Meaning |
|---|---|
| `--packages-select 2wd_sim` | Only build this package (not the whole workspace) |
| `--symlink-install` | Install files as symlinks → Python/launch file edits take effect immediately without rebuilding |

You should see output like:

```
Starting >>> 2wd_sim
Finished <<< 2wd_sim [3.2s]

Summary: 1 package finished [3.5s]
```

> 💡 **Build failed?** Jump to [Section 13 – Troubleshooting](#13-debugging--troubleshooting).

### Step 3 — Source the workspace overlay

```bash
source install/setup.bash
```

**What does sourcing do?**

ROS 2 uses environment variables (like `AMENT_PREFIX_PATH`, `PYTHONPATH`) to
find packages. `source install/setup.bash` adds your newly built package to
those variables so `ros2 launch`, `ros2 run`, and `ros2 topic` can all find it.

> ⚠️ **You must re-source in every new terminal.** Alternatively, add it to
> your `~/.bashrc`:
>
> ```bash
> echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
> ```

### Verify the build

```bash
# Check the package is known to ROS 2
ros2 pkg list | grep 2wd_sim
# Expected: 2wd_sim

# List the installed launch files
ros2 launch 2wd_sim --show-args gazebo.launch.py
```

---

## 7. Launching the Simulation

### Basic launch

```bash
ros2 launch 2wd_sim gazebo.launch.py
```

This single command performs the following sequence automatically:

```
1. Starts gzserver (Gazebo physics engine) with empty.world
2. Starts gzclient (Gazebo GUI)
3. Starts robot_state_publisher (reads Xacro → publishes /robot_description + /tf)
4. Waits 3 seconds for Gazebo to fully initialize
5. Runs spawn_entity.py (reads /robot_description → spawns robot in Gazebo)
```

After ~5–10 seconds you should see:
- Gazebo window opens with a grey ground plane.
- A blue rectangular robot (chassis + two wheels + caster) spawns at the origin.

### Launch with RViz2

```bash
ros2 launch 2wd_sim gazebo.launch.py use_rviz:=true
```

RViz2 opens alongside Gazebo. It shows:
- The robot model (from `/robot_description`).
- All TF frames as coloured axes.
- The odometry path as the robot moves.

### Launch with custom parameters

```bash
# Change wheel size and robot colour
ros2 launch 2wd_sim gazebo.launch.py \
  wheel_radius:=0.07 \
  wheel_separation:=0.35 \
  robot_color:=Red \
  robot_color_rgba:="1.0 0.2 0.2 1.0"

# Spawn the robot at a different position
ros2 launch 2wd_sim gazebo.launch.py x_spawn:=2.0 y_spawn:=1.0
```

---

## 8. Controlling the Robot

Open a **second terminal** (keep Gazebo running in the first) and source your
workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

### Understanding `geometry_msgs/msg/Twist`

The `/cmd_vel` topic accepts `Twist` messages. A `Twist` has two 3D vectors:

```
Twist:
  linear:
    x: forward/backward speed (m/s)  ← THIS is what we use
    y: side speed (m/s)              ← always 0 for diff drive
    z: vertical speed (m/s)         ← always 0 for ground robot
  angular:
    x: roll rate (rad/s)             ← always 0
    y: pitch rate (rad/s)            ← always 0
    z: yaw rate (rad/s)              ← THIS is what we use for turning
```

For a differential drive robot, only `linear.x` and `angular.z` matter.

### Motion commands

**Drive straight forward at 0.5 m/s:**

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

**Drive straight backward:**

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: -0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

**Spin left (counter-clockwise) in place:**

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.8}}"
```

**Spin right (clockwise) in place:**

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: -0.8}}"
```

**Drive in a circle (arc):**

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"
```

**Emergency stop (send once and stop publishing):**

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

> 💡 **Tip:** `ros2 topic pub` without `--once` publishes at 1 Hz continuously.
> Press `Ctrl+C` to stop publishing — the robot will then coast to a stop as
> the plugin keeps the last command for a short time.

### Using keyboard teleop (recommended for interactive control)

Install and run the teleop keyboard node:

```bash
# Install
sudo apt install -y ros-humble-teleop-twist-keyboard

# Run (in a sourced terminal while Gazebo is running)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Use `i` to go forward, `j`/`l` to turn, `,` to reverse. Press `q`/`z` to
increase/decrease speed.

### Reading odometry

In another terminal, watch the robot's estimated position and velocity:

```bash
ros2 topic echo /odom
```

You will see messages like:

```yaml
header:
  frame_id: odom
pose:
  pose:
    position:
      x: 0.234   # metres East of start
      y: 0.012   # metres North of start
      z: 0.050
    orientation:  # quaternion representing heading
      z: 0.087
      w: 0.996
twist:
  twist:
    linear:
      x: 0.500   # current forward speed in m/s
    angular:
      z: 0.000   # current turn rate in rad/s
```

---

## 9. Topics, Services & TF Tree

### Active ROS 2 Topics

List all active topics while simulation is running:

```bash
ros2 topic list
```

| Topic | Message Type | Who Publishes | Who Subscribes |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | You / Nav2 / teleop | `gazebo_ros_diff_drive` plugin |
| `/odom` | `nav_msgs/msg/Odometry` | `gazebo_ros_diff_drive` plugin | Nav2, your code |
| `/joint_states` | `sensor_msgs/msg/JointState` | `gazebo_ros_joint_state_publisher` | `robot_state_publisher` |
| `/tf` | `tf2_msgs/msg/TFMessage` | `robot_state_publisher`, diff-drive plugin | RViz2, Nav2, tf2 tools |
| `/robot_description` | `std_msgs/msg/String` | `robot_state_publisher` | Gazebo spawner, RViz2 |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo | Any node using `use_sim_time:=true` |

### Inspecting topics

```bash
# See what type a topic carries
ros2 topic info /odom

# See message field definitions
ros2 interface show nav_msgs/msg/Odometry

# Measure publish rate
ros2 topic hz /odom

# Show topic bandwidth
ros2 topic bw /odom
```

### TF (Transform) Tree

TF is ROS 2's coordinate frame system. Every physical part of the robot has
a frame. TF tracks how each frame moves relative to others over time.

```
world (Gazebo fixed frame)
  └── odom                         ← origin of odometry (where robot started)
        └── base_footprint         ← robot's footprint on the ground
              └── base_link        ← geometric centre of the chassis
                    ├── left_wheel ← left drive wheel
                    ├── right_wheel← right drive wheel
                    └── caster_link← passive caster ball
```

**View the live TF tree:**

```bash
# Text summary
ros2 run tf2_ros tf2_echo odom base_link

# Save a PDF diagram of the full tree
ros2 run tf2_tools view_frames
# Opens frames.pdf in current directory

# Interactive tree in rqt
ros2 run rqt_tf_tree rqt_tf_tree
```

### Visualising the node graph

```bash
ros2 run rqt_graph rqt_graph
```

This opens a graphical view showing all running nodes as circles and topics
as arrows connecting them.

---

## 10. Understanding the URDF / Xacro

Open [`urdf/robot.urdf.xacro`](urdf/robot.urdf.xacro) alongside this section.

### What is a URDF?

URDF (Unified Robot Description Format) is an XML file that describes:
- **Links** — rigid bodies (chassis, wheels, sensors).
- **Joints** — connections between links, with type (fixed, revolute, continuous, prismatic).
- **Visual** — how the robot looks in RViz2.
- **Collision** — simplified shape used for physics collisions in Gazebo.
- **Inertial** — mass and moment-of-inertia tensor used by the physics engine.

### What does Xacro add?

Xacro extends URDF with:

| Feature | Syntax | Why useful |
|---|---|---|
| Variables (properties) | `<xacro:property name="r" value="0.05"/>` | Define once, use everywhere |
| Arguments | `<xacro:arg name="x" default="1"/>` | Override at launch time |
| Macros | `<xacro:macro name="wheel" params="side">` | Reuse blocks of XML |
| Math | `${2 * r}` | Compute derived values |
| File includes | `<xacro:include filename="..."/>` | Split large files |

### URDF structure of this robot

```
base_footprint (root link, virtual floor contact point)
    │
    ├─[fixed joint: base_footprint_joint, offset z=wheel_radius]
    │
    └── base_link (chassis box, 0.30×0.30×0.10 m, mass=2 kg)
            │
            ├─[continuous joint: left_wheel_joint, axis=Y]
            │   └── left_wheel (cylinder r=0.05 m, w=0.04 m, mass=0.5 kg)
            │
            ├─[continuous joint: right_wheel_joint, axis=Y]
            │   └── right_wheel (same as left)
            │
            └─[fixed joint: caster_joint]
                └── caster_link (sphere r=0.025 m, mass=0.2 kg, μ=0)
```

### Inertia tensors — why they matter

If inertia values are wrong, Gazebo's physics engine will behave incorrectly
(robot spins, tumbles, or jitters). The macros in the Xacro compute correct
values from geometry:

```xml
<!-- Solid box: ixx = m(y²+z²)/12, iyy = m(x²+z²)/12, izz = m(x²+y²)/12 -->
<xacro:macro name="box_inertia" params="mass x y z">
  <inertia
    ixx="${(mass/12.0) * (y*y + z*z)}"
    iyy="${(mass/12.0) * (x*x + z*z)}"
    izz="${(mass/12.0) * (x*x + y*y)}"
    ixy="0" ixz="0" iyz="0"/>
</xacro:macro>
```

### Gazebo plugins inside the URDF

The `<gazebo>` blocks inside the Xacro inject Gazebo-specific behaviour
that has no URDF equivalent:

```xml
<gazebo>
  <plugin name="gazebo_ros_diff_drive"
          filename="libgazebo_ros_diff_drive.so">
    <left_joint>left_wheel_joint</left_joint>
    <right_joint>right_wheel_joint</right_joint>
    <wheel_separation>0.30</wheel_separation>
    <wheel_diameter>0.10</wheel_diameter>
    <publish_odom>true</publish_odom>
    <publish_odom_tf>true</publish_odom_tf>
    ...
  </plugin>
</gazebo>
```

The `libgazebo_ros_diff_drive.so` plugin:
1. Reads `/cmd_vel` Twist messages.
2. Converts them to individual wheel velocities using differential drive kinematics.
3. Applies torque to the simulated wheel joints.
4. Integrates wheel encoder counts to estimate position (odometry).
5. Publishes `/odom` and the `odom → base_footprint` TF transform.

### Manually process and validate the Xacro

```bash
# Process Xacro → plain URDF (useful for debugging)
xacro ~/ros2_ws/src/2wd_sim/urdf/robot.urdf.xacro > /tmp/robot.urdf

# Validate URDF structure (checks for broken joints, missing links, etc.)
check_urdf /tmp/robot.urdf

# Expected output:
# robot name is: 2wd_robot
# ---------- Successfully Parsed XML ---------------
# root Link: base_footprint has 1 child(ren)
# ...
```

---

## 11. Understanding the Launch File

Open [`launch/gazebo.launch.py`](launch/gazebo.launch.py) alongside this section.

### What is a ROS 2 launch file?

A launch file is a Python script (in ROS 2 Humble) that describes which nodes
to start, with what arguments, in what order, and under what conditions.

### Key components of this launch file

#### 1. `DeclareLaunchArgument`

Declares a parameter that can be overridden from the command line:

```python
declare_wheel_radius = DeclareLaunchArgument(
    "wheel_radius",
    default_value="0.05",
    description="Wheel radius in metres",
)
```

This is what allows `ros2 launch 2wd_sim gazebo.launch.py wheel_radius:=0.07`.

#### 2. `Command` substitution for Xacro

Runs `xacro` as a subprocess at launch time and captures its output as a string:

```python
robot_description_content = Command([
    FindExecutable(name="xacro"), " ",
    urdf_file,
    " wheel_radius:=", wheel_radius,
    ...
])
```

This is equivalent to running:
```bash
xacro robot.urdf.xacro wheel_radius:=0.05
```
...and storing the resulting XML string in `robot_description_content`.

#### 3. `IncludeLaunchDescription`

Reuses Gazebo's own launch file instead of reinventing it:

```python
gazebo = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(gazebo_ros_pkg, "launch", "gazebo.launch.py")
    ),
    launch_arguments={"world": world_file}.items(),
)
```

#### 4. `robot_state_publisher` Node

```python
robot_state_publisher = Node(
    package="robot_state_publisher",
    executable="robot_state_publisher",
    parameters=[robot_description, {"use_sim_time": use_sim_time}],
)
```

This node:
- Receives `robot_description` (the URDF XML string) as a parameter.
- Subscribes to `/joint_states` (published by Gazebo's plugin).
- Computes and broadcasts all TF transforms every time joint states update.

#### 5. `TimerAction` for spawn delay

```python
TimerAction(
    period=3.0,       # wait 3 seconds
    actions=[spawn_entity],
)
```

Gazebo needs a few seconds to fully start before it can accept spawn requests.
The `TimerAction` adds a delay so `spawn_entity.py` does not fail with a
"service not available" error.

#### 6. `spawn_entity.py`

```python
spawn_entity = Node(
    package="gazebo_ros",
    executable="spawn_entity.py",
    arguments=[
        "-topic", "robot_description",   # read from this ROS topic
        "-entity", "2wd_robot",          # name in Gazebo
        "-x", x_spawn, "-y", y_spawn, "-z", z_spawn,
    ],
)
```

This script asks the Gazebo ROS factory service to spawn a new entity using
the URDF it receives from the `/robot_description` topic.

---

## 12. Parametric Configuration

All robot dimensions are Xacro arguments. You can override them at launch
without modifying any source files.

### Available arguments

| Argument | Default | Unit | Description |
|---|---|---|---|
| `wheel_radius` | `0.05` | m | Radius of the drive wheels |
| `wheel_separation` | `0.30` | m | Centre-to-centre distance between wheels |
| `robot_color` | `Blue` | — | Xacro material name (for RViz2 display) |
| `robot_color_rgba` | `0.0 0.5 1.0 1.0` | RGBA | Body colour in simulation |
| `use_rviz` | `false` | bool | Launch RViz2 alongside Gazebo |
| `use_sim_time` | `true` | bool | Sync all nodes to Gazebo clock |
| `x_spawn` | `0.0` | m | Initial X position of robot |
| `y_spawn` | `0.0` | m | Initial Y position of robot |
| `z_spawn` | `0.10` | m | Initial Z position (keep >0 to avoid floor clipping) |

### Examples

```bash
# Big robot with large wheels
ros2 launch 2wd_sim gazebo.launch.py \
  wheel_radius:=0.10 wheel_separation:=0.50

# Red robot at a custom starting position
ros2 launch 2wd_sim gazebo.launch.py \
  robot_color:=Red robot_color_rgba:="1.0 0.2 0.2 1.0" \
  x_spawn:=3.0 y_spawn:=-1.0

# Launch with RViz2 open
ros2 launch 2wd_sim gazebo.launch.py use_rviz:=true
```

---

## 13. Debugging & Troubleshooting

### 🔴 Gazebo does not open or crashes at startup

```bash
# Kill any orphaned Gazebo processes from a previous run
killall -9 gzserver gzclient 2>/dev/null; sleep 2

# Check Gazebo is installed and the version
gazebo --version

# Run Gazebo standalone to check for GPU/OpenGL issues
gazebo --verbose

# Launch with verbose ROS logging
ros2 launch 2wd_sim gazebo.launch.py \
  2>&1 | tee /tmp/launch_log.txt
```

**Common cause:** Missing `GAZEBO_MODEL_PATH` or GPU driver issue.
Try: `export LIBGL_ALWAYS_SOFTWARE=1` before launching (uses CPU rendering).

---

### 🔴 "Package '2wd_sim' not found"

```bash
# Did you source the workspace?
source ~/ros2_ws/install/setup.bash

# Did you source ROS 2 first?
source /opt/ros/humble/setup.bash

# Was the build successful?
colcon build --packages-select 2wd_sim
```

---

### 🔴 Robot is not visible in Gazebo after spawn

```bash
# 1. Check if robot_description is being published
ros2 topic echo /robot_description --once | head -5

# 2. Check if spawn completed without error (look in launch terminal)
#    You should see: "Spawn status: SpawnEntity: Successfully spawned entity [2wd_robot]"

# 3. Check what models Gazebo knows about
ros2 service call /get_world_properties \
  gazebo_msgs/srv/GetWorldProperties {}
```

---

### 🔴 `/cmd_vel` has no effect — robot does not move

```bash
# 1. Confirm the topic exists (plugin loaded)
ros2 topic list | grep cmd_vel

# 2. Confirm someone is subscribed to /cmd_vel
ros2 topic info /cmd_vel
# You should see: Subscription count: 1

# 3. Verify messages are being received
ros2 topic echo /cmd_vel

# 4. Check Gazebo plugin errors
#    In the terminal where you launched, look for lines like:
#    "[gazebo_ros_diff_drive]: ..."
```

---

### 🔴 Xacro parse error during launch

```bash
# Manually run xacro to see the exact error
xacro ~/ros2_ws/src/2wd_sim/urdf/robot.urdf.xacro

# Common errors:
# "undefined property" → check <xacro:property> spellings
# "macro not found"    → check <xacro:macro name="...">
# XML syntax error     → missing closing tag or invalid character
```

---

### 🔴 TF tree is broken / RViz shows "No transform from..."

```bash
# Check what frames exist
ros2 run tf2_ros tf2_echo odom base_footprint

# If frames are missing, check robot_state_publisher
ros2 node list | grep robot_state_publisher

# Check if joint_states is being published (RSP needs it)
ros2 topic echo /joint_states

# Generate and view the full TF tree as a PDF
ros2 run tf2_tools view_frames && evince frames.pdf
```

---

### 🔴 Colcon build fails with missing dependency

```bash
# Automatically install all missing dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# If a specific package is missing (e.g., gazebo_ros)
sudo apt install -y ros-humble-gazebo-ros

# Confirm your ROS distro
printenv ROS_DISTRO
# Must print: humble
```

---

### 🟡 Robot jitters, flips, or behaves unstably in Gazebo

This is usually a physics issue caused by incorrect inertia values or
geometry overlaps:

```bash
# Increase physics solver iterations in empty.world:
# Change <iters>50</iters> to <iters>150</iters>

# Make sure the robot spawns above the ground (z_spawn > 0)
ros2 launch 2wd_sim gazebo.launch.py z_spawn:=0.15

# Check for link geometry overlaps in the URDF
xacro urdf/robot.urdf.xacro > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
```

---

## 14. Next Steps & Extensions

Once you are comfortable with the basics, here are natural learning
progressions from this package:

### Level 1 — Add a LiDAR sensor

Add this macro to `robot.urdf.xacro`:

```xml
<link name="laser_link">
  <visual>
    <geometry><cylinder radius="0.05" length="0.04"/></geometry>
  </visual>
  <collision>
    <geometry><cylinder radius="0.05" length="0.04"/></geometry>
  </collision>
  <inertial>
    <mass value="0.1"/>
    <inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/>
  </inertial>
</link>

<joint name="laser_joint" type="fixed">
  <parent link="base_link"/>
  <child link="laser_link"/>
  <origin xyz="0.10 0 0.07" rpy="0 0 0"/>
</joint>

<gazebo reference="laser_link">
  <sensor name="lidar" type="ray">
    <pose>0 0 0 0 0 0</pose>
    <visualize>true</visualize>
    <update_rate>10</update_rate>
    <ray>
      <scan><horizontal>
        <samples>360</samples>
        <min_angle>-3.14159</min_angle>
        <max_angle>3.14159</max_angle>
      </horizontal></scan>
      <range><min>0.12</min><max>10.0</max></range>
    </ray>
    <plugin name="gazebo_ros_laser" filename="libgazebo_ros_ray_sensor.so">
      <ros><remapping>~/out:=scan</remapping></ros>
      <output_type>sensor_msgs/LaserScan</output_type>
      <frame_name>laser_link</frame_name>
    </plugin>
  </sensor>
</gazebo>
```

Then add `laser_link` to your RViz2 config as a `LaserScan` display.

---

### Level 2 — Integrate ros2_control

Replace the Gazebo diff-drive plugin with `ros2_control` for more realistic
hardware abstraction:

1. Add `<ros2_control>` hardware interface tags in the URDF.
2. Use `libgazebo_ros2_control.so` plugin instead.
3. Add `controller_manager` and spawner nodes in the launch file.
4. The `config/controllers.yaml` in this repo is already pre-configured.

Resources:
- [ros2_control documentation](https://control.ros.org/humble/index.html)
- [gz_ros2_control](https://github.com/ros-controls/gz_ros2_control)

---

### Level 3 — Autonomous Navigation with Nav2

With a working LiDAR and ros2_control, add Nav2:

```bash
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup

ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=nav2_params.yaml
```

Then use the RViz2 "2D Nav Goal" button to send the robot to a target position.

Resources:
- [Nav2 Getting Started](https://navigation.ros.org/getting_started/index.html)

---

### Level 4 — SLAM (Simultaneous Localisation and Mapping)

```bash
sudo apt install -y ros-humble-slam-toolbox

ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

Drive the robot around and watch it build a map in real time.

---

## 15. Concept Reference Glossary

| Term | Definition |
|---|---|
| **ROS 2** | Robot Operating System 2 — middleware for robot software development using publish-subscribe communication |
| **Node** | A single executable process in ROS 2. Each node has a specific function (e.g., reading a sensor, controlling a motor) |
| **Topic** | A named communication channel. Nodes publish to or subscribe from topics to exchange messages |
| **Message** | A strongly-typed data structure exchanged over topics (e.g., `Twist`, `Odometry`) |
| **Package** | The basic unit of ROS 2 software distribution — a directory with `package.xml` and `CMakeLists.txt` |
| **Launch file** | A Python script that starts multiple nodes with configured arguments |
| **URDF** | XML format describing a robot's physical structure (links + joints) |
| **Xacro** | XML macro preprocessor for URDF — adds variables, macros, and math |
| **Link** | A rigid body in a robot (chassis, wheel, sensor housing) |
| **Joint** | A connection between two links, defining how they can move relative to each other |
| **Inertia tensor** | A 3×3 matrix describing how mass is distributed in a body — required for physics simulation |
| **Gazebo** | Physics-based 3D robot simulator |
| **SDF** | Simulation Description Format — Gazebo's native world description format |
| **Plugin** | Shared library (`.so`) loaded by Gazebo to add ROS 2 integration (diff drive, sensors, etc.) |
| **TF** | Transform library — tracks the 3D position and orientation of every robot frame over time |
| **Odometry** | Estimated robot position calculated by integrating wheel encoder data |
| **Colcon** | The build tool for ROS 2 workspaces (replaces catkin from ROS 1) |
| **Rosdep** | Dependency resolution tool — reads `package.xml` and installs missing packages |
| **`/cmd_vel`** | Standard ROS topic for sending velocity commands to a mobile robot |
| **`/odom`** | Standard ROS topic for receiving estimated robot pose from wheel odometry |
| **Differential drive** | Robot locomotion using two independently driven wheels — speed difference controls turning |
| **robot_state_publisher** | ROS 2 node that reads URDF and joint states then broadcasts all TF transforms |

---

## Contributing

Found a bug or want to improve the tutorial? Contributions are welcome!

1. Fork this repository.
2. Create a feature branch: `git checkout -b feature/your-improvement`.
3. Commit your changes: `git commit -m "Add: your description"`.
4. Push and open a Pull Request.

---

## License

Apache License 2.0 — see [LICENSE](LICENSE) for details.

Free to use, modify, and distribute for educational and research purposes.
