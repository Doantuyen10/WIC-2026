#!/usr/bin/env bash
echo "Stopping UAV Relay & 5G-LENA Co-Simulation..."
pkill -f "uav_iot_5glena_server" 2>/dev/null || true
pkill -f "uav_iot_relay_world.sdf" 2>/dev/null || true
pkill -f "uav_fleet_controller" 2>/dev/null || true
pkill -f "iot_network_node" 2>/dev/null || true
pkill -f "ns3_co_sim_bridge" 2>/dev/null || true
pkill -f "ppo_policy_node" 2>/dev/null || true
pkill -f "live_dashboard_node" 2>/dev/null || true
pkill -f "ros_gz_uav_bridge" 2>/dev/null || true
echo "Stopped."
