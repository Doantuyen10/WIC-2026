import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/mnt/data/minh/Documents/PBL3_LTM3/PBL3/ros2_ws/install/uav_iot_relay'
