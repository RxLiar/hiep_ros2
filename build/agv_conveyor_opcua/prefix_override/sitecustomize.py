import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/hiep0247/hiep_ros2/install/agv_conveyor_opcua'
