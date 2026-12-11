import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/doantuyen/WIC-2026/ros2_ws/install/uav_iot_relay'
