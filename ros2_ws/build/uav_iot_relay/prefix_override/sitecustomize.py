import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/doantuyen/uav_relay_ros2_ns3/ros2_ws/install/uav_iot_relay'
