#!/usr/bin/env python3
# =============================================================================
# gazebo.launch.py  –  Launch file for 2wd_sim
# =============================================================================
# Starts:
#   1. Gazebo Classic (gzserver + gzclient) with an empty world
#   2. robot_state_publisher  (broadcasts /robot_description + TF)
#   3. Spawns the robot into Gazebo via spawn_entity
#
# Usage:
#   ros2 launch 2wd_sim gazebo.launch.py
#   ros2 launch 2wd_sim gazebo.launch.py wheel_radius:=0.06
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ─────────────────────────────────────────────────────────────────────────
    # Package and file paths
    # ─────────────────────────────────────────────────────────────────────────
    pkg_share = get_package_share_directory("2wd_sim")
    urdf_file  = os.path.join(pkg_share, "urdf",   "robot.urdf.xacro")
    world_file = os.path.join(pkg_share, "worlds",  "empty.world")
    rviz_file  = os.path.join(pkg_share, "rviz",    "robot.rviz")

    gazebo_ros_pkg = get_package_share_directory("gazebo_ros")

    # ─────────────────────────────────────────────────────────────────────────
    # Declare launch arguments (all have sensible defaults)
    # ─────────────────────────────────────────────────────────────────────────
    declare_wheel_radius = DeclareLaunchArgument(
        "wheel_radius",
        default_value="0.05",
        description="Wheel radius in metres",
    )
    declare_wheel_separation = DeclareLaunchArgument(
        "wheel_separation",
        default_value="0.30",
        description="Distance between the two drive wheels in metres",
    )
    declare_robot_color = DeclareLaunchArgument(
        "robot_color",
        default_value="Blue",
        description="Xacro robot body colour name (e.g. Blue, Red, Green)",
    )
    declare_robot_color_rgba = DeclareLaunchArgument(
        "robot_color_rgba",
        default_value="0.0 0.5 1.0 1.0",
        description="RGBA colour for the robot body",
    )
    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz2 alongside Gazebo (true/false)",
    )
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation (Gazebo) clock if true",
    )
    declare_x_spawn = DeclareLaunchArgument(
        "x_spawn", default_value="0.0", description="X spawn position"
    )
    declare_y_spawn = DeclareLaunchArgument(
        "y_spawn", default_value="0.0", description="Y spawn position"
    )
    declare_z_spawn = DeclareLaunchArgument(
        "z_spawn", default_value="0.10", description="Z spawn position"
    )

    # Retrieve launch config values
    wheel_radius     = LaunchConfiguration("wheel_radius")
    wheel_separation = LaunchConfiguration("wheel_separation")
    robot_color      = LaunchConfiguration("robot_color")
    robot_color_rgba = LaunchConfiguration("robot_color_rgba")
    use_rviz         = LaunchConfiguration("use_rviz")
    use_sim_time     = LaunchConfiguration("use_sim_time")
    x_spawn          = LaunchConfiguration("x_spawn")
    y_spawn          = LaunchConfiguration("y_spawn")
    z_spawn          = LaunchConfiguration("z_spawn")

    # ─────────────────────────────────────────────────────────────────────────
    # Process the Xacro file → robot_description string
    # ─────────────────────────────────────────────────────────────────────────
    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            urdf_file,
            " wheel_radius:=",      wheel_radius,
            " wheel_separation:=",  wheel_separation,
            " robot_color:=",       robot_color,
            " robot_color_rgba:=",  robot_color_rgba,
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # ─────────────────────────────────────────────────────────────────────────
    # 1. Gazebo Classic  (gzserver + gzclient)
    # ─────────────────────────────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": world_file,
            "verbose": "false",
            "pause":   "false",
        }.items(),
    )

    # ─────────────────────────────────────────────────────────────────────────
    # 2. Robot State Publisher
    #    Reads robot_description, publishes static/dynamic TF transforms.
    # ─────────────────────────────────────────────────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": use_sim_time},
        ],
    )

    # ─────────────────────────────────────────────────────────────────────────
    # 3. Spawn entity into Gazebo
    #    Uses the /robot_description topic published above.
    # ─────────────────────────────────────────────────────────────────────────
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_robot",
        output="screen",
        arguments=[
            "-topic",  "robot_description",
            "-entity", "2wd_robot",
            "-x",      x_spawn,
            "-y",      y_spawn,
            "-z",      z_spawn,
        ],
    )

    # ─────────────────────────────────────────────────────────────────────────
    # 4. (Optional) RViz2
    # ─────────────────────────────────────────────────────────────────────────
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    # ─────────────────────────────────────────────────────────────────────────
    # Assemble the LaunchDescription
    # ─────────────────────────────────────────────────────────────────────────
    return LaunchDescription(
        [
            # ── Argument declarations ──────────────────────────────────────
            declare_wheel_radius,
            declare_wheel_separation,
            declare_robot_color,
            declare_robot_color_rgba,
            declare_use_rviz,
            declare_use_sim_time,
            declare_x_spawn,
            declare_y_spawn,
            declare_z_spawn,

            # ── Nodes / actions ───────────────────────────────────────────
            gazebo,
            robot_state_publisher,

            # Spawn after robot_state_publisher starts so /robot_description
            # is available; a small timer is more reliable than event handlers
            # when Gazebo needs a moment to initialise.
            TimerAction(
                period=3.0,
                actions=[spawn_entity],
            ),

            rviz2,
        ]
    )
