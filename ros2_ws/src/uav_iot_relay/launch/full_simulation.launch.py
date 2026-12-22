#!/usr/bin/env python3
"""
ROS 2 Launch file for Single-UAV Assisted Post-Disaster Emergency Communication Network
(Gazebo Sim 8 + ROS 2 Humble + 5G-LENA Split-UE Full-Stack NR + SB3 SPOR)
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node


PROJECT_DIR = os.environ.get("WIC_PROJECT_DIR", "/home/doantuyen/WIC-2026")
MODELS_DIR = os.path.join(PROJECT_DIR, "models")
LENA_BIN = os.path.join(PROJECT_DIR, "ns3_sim", "uav_iot_5glena_server")


def generate_launch_description():
    lena_host = os.environ.get("LENA_HOST", "127.0.0.1").strip() or "127.0.0.1"
    lena_port = int(os.environ.get("LENA_PORT", "9998"))
    lena_window_ms = int(os.environ.get("LENA_WINDOW_MS", "20"))
    lena_numerology = int(os.environ.get("LENA_NUMEROLOGY", "0"))
    lena_fg_users = int(os.environ.get("LENA_FG_USERS", "8"))
    lena_mimo = int(os.environ.get("LENA_MIMO", "1"))
    lena_beamforming = os.environ.get("LENA_BEAMFORMING", "DirectPathBeamforming").strip() or "DirectPathBeamforming"
    lena_gnb_rows = int(os.environ.get("LENA_GNB_ROWS", "2"))
    lena_gnb_cols = int(os.environ.get("LENA_GNB_COLS", "4"))
    lena_shadow_enabled = int(os.environ.get("LENA_SHADOW_ENABLED", "1"))
    lena_shadow_port = int(os.environ.get("LENA_SHADOW_PORT", str(lena_port + 1)))
    is_local_lena = lena_host in ("127.0.0.1", "localhost")
    active_shadow_port = lena_shadow_port if (is_local_lena and lena_shadow_enabled == 1) else 0

    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo in headless server mode (-s) if true",
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=MODELS_DIR + ":" + os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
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
        parameters=[
            {
                "lena_host": lena_host,
                "lena_port": lena_port,
                "lena_shadow_port": active_shadow_port,
            }
        ],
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

    actions = [
        headless_arg,
        set_gz_resource_path,
    ]
    if is_local_lena:
        actions.append(
            ExecuteProcess(
                cmd=[
                    LENA_BIN,
                    f"--port={lena_port}",
                    f"--window-ms={lena_window_ms}",
                    f"--numerology={lena_numerology}",
                    f"--fg-users={lena_fg_users}",
                    "--max-users=80",
                    f"--mimo={lena_mimo}",
                    f"--beamforming={lena_beamforming}",
                    f"--gnb-rows={lena_gnb_rows}",
                    f"--gnb-cols={lena_gnb_cols}",
                ],
                output="screen",
            )
        )
        if lena_shadow_enabled == 1:
            actions.append(
                ExecuteProcess(
                    cmd=[
                        LENA_BIN,
                        f"--port={lena_shadow_port}",
                        f"--window-ms={lena_window_ms}",
                        f"--numerology={lena_numerology}",
                        f"--fg-users={lena_fg_users}",
                        "--max-users=80",
                        f"--mimo={lena_mimo}",
                        f"--beamforming={lena_beamforming}",
                        f"--gnb-rows={lena_gnb_rows}",
                        f"--gnb-cols={lena_gnb_cols}",
                    ],
                    output="screen",
                )
            )
    actions.extend(
        [
            gz_bridge_node,
            iot_node,
            uav_controller_node,
            ns3_bridge_node,
            ppo_node,
            dashboard_node,
        ]
    )
    return LaunchDescription(actions)
