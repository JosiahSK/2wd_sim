# 2wd_sim — 2-Wheel Differential Drive Robot Simulation for ROS 2 Humble

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue)](https://docs.ros.org/en/humble/)
[![Gazebo Classic](https://img.shields.io/badge/Gazebo-Classic_11-orange)](http://gazebosim.org/)
[![License](https://img.shields.io/badge/License-Apache_2.0-green)](LICENSE)

A production-ready ROS 2 Humble simulation package for a compact 2-wheel differential drive (2WD) indoor mobile robot. Uses **URDF/Xacro** for robot description and **Gazebo Classic** for physics simulation with the `gazebo_ros_diff_drive` plugin.

---

## Table of Contents

- [Prerequisites](#prerequisites)
- [Repository Structure](#repository-structure)
- [Building the Package](#building-the-package)
- [Launching the Simulation](#launching-the-simulation)
- [Testing Robot Motion](#testing-robot-motion)
- [Topics and TF Tree](#topics-and-tf-tree)
- [Parametric Configuration](#parametric-configuration)
- [Future Extensions](#future-extensions)
- [Troubleshooting](#troubleshooting)

---

## Prerequisites

| Requirement | Version |
|---|---|
| Ubuntu | 22.04 LTS (Jammy) |
| ROS 2 | Humble Hawksbill |
| Gazebo | Classic 11 |
| Python | 3.10+ |

### Install ROS 2 Humble

Follow the [official guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html).

### Install Gazebo Classic and ROS 2 Gazebo packages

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
  ros-humble-rviz2
```

---

## Repository Structure

```
2wd_sim/
├── CMakeLists.txt            # CMake build configuration
├── package.xml               # Package manifest and dependencies
├── README.md                 # This file
├── launch/
│   └── gazebo.launch.py      # Main launch file (Gazebo + RSP + spawn)
├── urdf/
│   └── robot.urdf.xacro      # Parametric Xacro robot description
├── meshes/                   # Placeholder for future 3-D mesh assets
├── worlds/
│   └── empty.world           # Tuned Gazebo Classic SDF world
├── config/
│   └── controllers.yaml      # ros2_control config (ready for Nav2)
└── rviz/
    └── robot.rviz            # RViz2 configuration
```

### Key files

| File | Purpose |
|---|---|
| `urdf/robot.urdf.xacro` | Robot description with parametric macros, inertia, Gazebo plugins |
| `launch/gazebo.launch.py` | Orchestrates Gazebo, robot_state_publisher, entity spawning |
| `worlds/empty.world` | SDF world with tuned ODE physics for stable wheel contact |
| `config/controllers.yaml` | Pre-configured for ros2_control / Nav2 migration |
| `rviz/robot.rviz` | Shows robot model, TF frames and odometry path |

---

## Building the Package

```bash
# 1. Source ROS 2 Humble
source /opt/ros/humble/setup.bash

# 2. Create (or navigate to) your colcon workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# 3. Copy or clone 2wd_sim into src/
#    (if cloning from git)
git clone <repo_url> 2wd_sim

# 4. Install any missing dependencies automatically
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# 5. Build
colcon build --packages-select 2wd_sim --symlink-install

# 6. Source the workspace overlay
source install/setup.bash
```

> **Tip**: `--symlink-install` means changes to Python and launch files take
> effect immediately without rebuilding.

---

## Launching the Simulation

```bash
# Source the workspace (every new terminal)
source ~/ros2_ws/install/setup.bash

# Launch Gazebo + robot (default parameters)
ros2 launch 2wd_sim gazebo.launch.py
```

Gazebo Classic will open with the robot spawned at the origin.

### Launch with RViz2

```bash
ros2 launch 2wd_sim gazebo.launch.py use_rviz:=true
```

### Custom spawn position

```bash
ros2 launch 2wd_sim gazebo.launch.py x_spawn:=1.0 y_spawn:=0.5
```

---

## Testing Robot Motion

Open a new terminal, source the workspace, then publish velocity commands:

### Drive forward

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

### Turn in place

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"
```

### Drive in a circle

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"
```

### Stop the robot

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

### Monitor odometry

```bash
ros2 topic echo /odom
```

### Check TF tree

```bash
ros2 run tf2_tools view_frames
```

---

## Topics and TF Tree

### Active topics

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | **subscribed** (robot input) |
| `/odom` | `nav_msgs/msg/Odometry` | published |
| `/joint_states` | `sensor_msgs/msg/JointState` | published |
| `/tf` | `tf2_msgs/msg/TFMessage` | published |
| `/robot_description` | `std_msgs/msg/String` | published (latched) |

### TF tree

```
odom
 └── base_footprint
       └── base_link
             ├── left_wheel
             ├── right_wheel
             └── caster_link
```

---

## Parametric Configuration

All robot dimensions are Xacro arguments with sensible defaults. Override at launch:

```bash
ros2 launch 2wd_sim gazebo.launch.py \
  wheel_radius:=0.06 \
  wheel_separation:=0.35 \
  robot_color:=Red \
  robot_color_rgba:="1.0 0.2 0.2 1.0"
```

| Argument | Default | Description |
|---|---|---|
| `wheel_radius` | `0.05` | Drive wheel radius (m) |
| `wheel_separation` | `0.30` | Centre-to-centre wheel distance (m) |
| `robot_color` | `Blue` | Xacro/RViz body material name |
| `robot_color_rgba` | `0.0 0.5 1.0 1.0` | RGBA body colour |
| `use_rviz` | `false` | Start RViz2 alongside Gazebo |
| `use_sim_time` | `true` | Use Gazebo simulation clock |
| `x_spawn` | `0.0` | X spawn position (m) |
| `y_spawn` | `0.0` | Y spawn position (m) |
| `z_spawn` | `0.10` | Z spawn position (m) |

---

## Future Extensions

### ros2_control integration

The `config/controllers.yaml` is already structured for `diff_drive_controller`.
To migrate:

1. Add `<ros2_control>` hardware interface tags in `robot.urdf.xacro`.
2. Add `controller_manager` and spawner nodes in `gazebo.launch.py`.
3. Replace the Gazebo `libgazebo_ros_diff_drive.so` plugin with `libgazebo_ros2_control.so`.

### Nav2 integration

With ros2_control active, Nav2 can be layered on top:

```bash
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=<your_nav2_params>.yaml
```

### Adding sensors

Extend `robot.urdf.xacro` with sensor macros:

- **LiDAR**: `libgazebo_ros_ray_sensor.so`
- **Camera**: `libgazebo_ros_camera.so`
- **IMU**: `libgazebo_ros_imu_sensor.so`

---

## Troubleshooting

### Gazebo does not open / crashes immediately

```bash
# Kill any lingering Gazebo processes
killall -9 gzserver gzclient

# Verify Gazebo is installed
gazebo --version

# Re-run with verbose logging
ros2 launch 2wd_sim gazebo.launch.py 2>&1 | tee /tmp/gazebo_launch.log
```

### Robot is not visible after spawn

```bash
# Check if spawn succeeded
ros2 topic echo /robot_description --once

# Verify entity was created in Gazebo
ros2 service call /get_world_properties gazebo_msgs/srv/GetWorldProperties {}
```

### `/cmd_vel` has no effect

```bash
# Confirm diff_drive plugin loaded
ros2 topic list | grep cmd_vel

# Check for errors in gazebo logs
cat ~/.gazebo/server-11345/default.log | grep -i error
```

### `xacro` parse errors during launch

```bash
# Test Xacro processing manually
xacro ~/ros2_ws/src/2wd_sim/urdf/robot.urdf.xacro > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
```

### TF not publishing

```bash
# Verify robot_state_publisher is running
ros2 node list | grep robot_state_publisher

# Check active TF frames
ros2 run tf2_ros tf2_echo odom base_footprint
```

### Colcon build fails

```bash
# Install missing ROS dependencies
rosdep install --from-paths src --ignore-src -r -y

# Verify ROS 2 Humble is sourced
printenv ROS_DISTRO   # should print: humble
```

---

## License

Apache License 2.0 — see [LICENSE](LICENSE) for details.
