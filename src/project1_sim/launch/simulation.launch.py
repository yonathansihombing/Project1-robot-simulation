"""Satu perintah menjalankan seluruh simulasi Project 1:
    ros2 launch project1_sim simulation.launch.py
Argumen: field_scale (0.30), headless (false), rviz (true), use_localizer (true), pose_source (localizer),
         start_delay (2.0), field_file ("").
"""
import math
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from project1_sim.field import load_field
from project1_sim.world_builder import WORLD_NAME, build_world_sdf


def _setup(context, *args, **kwargs):
    pkg = get_package_share_directory("project1_sim")
    desc = get_package_share_directory("project1_description")
    gz_sim = get_package_share_directory("ros_gz_sim")
    scale = float(LaunchConfiguration("field_scale").perform(context))
    field_file = LaunchConfiguration("field_file").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    use_rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    pose_source = LaunchConfiguration("pose_source").perform(context)
    start_delay = float(LaunchConfiguration("start_delay").perform(context))

    params_file = os.path.join(pkg, "config", "params.yaml")
    with open(params_file, "r", encoding="utf-8") as f:
        params = yaml.safe_load(f)
    enc = params["encoder_odometry"]["ros__parameters"]

    field = load_field(field_file or None, scale=scale)
    world_path = os.path.join(tempfile.gettempdir(), f"project1_world_scale_{scale:.3f}.sdf")
    with open(world_path, "w", encoding="utf-8") as f:
        f.write(build_world_sdf(field))

    robot_description = xacro.process_file(
        os.path.join(desc, "urdf", "p1_robot.urdf.xacro"),
        mappings={"robot_scale": str(enc.get("robot_scale", 5.0)),
                  "wheel_radius": str(enc["wheel_radius"]),
                  "wheel_separation": str(enc["wheel_separation"]),
                  "encoder_ticks_per_rev": str(enc["ticks_per_rev"])}).toxml()

    common = [params_file, {"field_scale": scale, "field_file": field_file, "use_sim_time": True}]
    # Keep the overhead camera's pinhole projection consistent with world_builder:
    # the camera must cover the full arena plus a 0.4 m margin at every scale.
    camera_fov = 1.05
    camera_height = (field.size + 0.4) / (2.0 * math.tan(camera_fov / 2.0))
    gz_args = f"-r {world_path}" + (" -s --headless-rendering" if headless else "")
    sx, sy, syaw = field.start
    spawn_z = float(enc["wheel_radius"]) + 0.02

    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(pkg, "models")),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gz_sim, "launch", "gz_sim.launch.py")),
                                 launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(pkg, "config", "bridge.yaml"), "use_sim_time": True}]),
        TimerAction(period=4.0, actions=[Node(
            package="ros_gz_sim", executable="create", output="screen",
            arguments=["-world", WORLD_NAME, "-name", "p1_robot", "-topic", "robot_description",
                       "-x", f"{sx:.4f}", "-y", f"{sy:.4f}", "-z", f"{spawn_z:.4f}", "-Y", f"{syaw:.5f}"])]),
        Node(package="project1_sim", executable="ground_truth_tf", output="screen", parameters=[{"use_sim_time": True}]),
        Node(package="project1_sim", executable="camera_detector", output="screen",
             parameters=common + [{"camera_height": camera_height, "camera_hfov": camera_fov}]),
        Node(package="project1_sim", executable="led_controller", output="screen", parameters=common),
        # Camera-driven nearest-gate + A* navigation. The old potential-field
        # follower is intentionally not launched so it cannot compete for /cmd_vel.
        Node(package="project1_sim", executable="camera_gate_navigator", output="screen",
             parameters=common + [
                 {"camera_height": camera_height},
                 {"resume_at_finish": False},
             ]),
        Node(package="project1_sim", executable="mission_manager", output="screen",
             parameters=common + [{"start_delay": start_delay}]),
        Node(package="project1_sim", executable="rviz_markers", output="screen", parameters=common),
    ]
    if use_rviz:
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(pkg, "rviz", "project1.rviz")],
                            parameters=[{"use_sim_time": True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("field_scale", default_value="0.46", description="meter per satuan gambar; default 13.8x13.8 m"),
        DeclareLaunchArgument("field_file", default_value="", description="path field.yaml kustom (opsional)"),
        DeclareLaunchArgument("headless", default_value="false", description="true = Gazebo tanpa GUI"),
        DeclareLaunchArgument("rviz", default_value="true"),
        
        DeclareLaunchArgument("pose_source", default_value="ground_truth", description="gunakan posisi ground-truth Gazebo, tanpa lidar"),
        DeclareLaunchArgument("start_delay", default_value="2.0"),
        OpaqueFunction(function=_setup),
    ])
