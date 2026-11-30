#!/usr/bin/env python3
"""
ROS 2 Launch file for Single-UAV Assisted Post-Disaster Emergency Communication Network
(Gazebo Sim 8 + ROS 2 Humble + C++ NS-3 + SB3 ASPOR/SPOR/PPO/DDPG)
"""

import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node


def _detect_project_dir() -> str:
    env_dir = os.environ.get("PBL3_PROJECT_DIR")
    if env_dir and os.path.isdir(env_dir):
        return env_dir
    for parent in Path(__file__).resolve().parents:
        if (parent / "models").is_dir() and (parent / "ns3_sim").is_dir():
            return str(parent)
    return "/home/minh/Documents/PBL3_LTM3/PBL3"


PROJECT_DIR = _detect_project_dir()
MODELS_DIR = os.path.join(PROJECT_DIR, "models")
NS3_BIN = os.path.join(PROJECT_DIR, "ns3_sim", "uav_iot_ns3_server")


def generate_launch_description():
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo in headless server mode (-s) if true",
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=MODELS_DIR + ":" + os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
    )

    ns3_server_proc = ExecuteProcess(
        cmd=[NS3_BIN, "--port=9999"],
        output="screen",
    )

    gz_bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_uav_bridge",
        arguments=[
            "/uav_1/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/uav_1/enable@std_msgs/msg/Bool]gz.msgs.Boolean",
            "/model/uav_1/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        ],
        remappings=[
            ("/uav_1/gazebo/command/twist", "/uav_1/cmd_vel"),
            ("/model/uav_1/odometry", "/uav_1/odom"),
        ],
        output="screen",
    )

    iot_node = Node(
        package="uav_iot_relay",
        executable="iot_network_node",
        name="iot_network_node",
        output="screen",
    )

    uav_controller_node = Node(
        package="uav_iot_relay",
        executable="uav_fleet_controller",
        name="uav_fleet_controller",
        output="screen",
    )

    ns3_bridge_node = Node(
        package="uav_iot_relay",
        executable="ns3_co_sim_bridge",
        name="ns3_co_sim_bridge",
        output="screen",
    )

    ppo_node = Node(
        package="uav_iot_relay",
        executable="ppo_policy_node",
        name="ppo_policy_node",
        output="screen",
    )

    dashboard_node = Node(
        package="uav_iot_relay",
        executable="live_dashboard_node",
        name="live_dashboard_node",
        output="screen",
    )

    return LaunchDescription(
        [
            headless_arg,
            set_gz_resource_path,
            ns3_server_proc,
            gz_bridge_node,
            iot_node,
            uav_controller_node,
            ns3_bridge_node,
            ppo_node,
            dashboard_node,
        ]
    )
