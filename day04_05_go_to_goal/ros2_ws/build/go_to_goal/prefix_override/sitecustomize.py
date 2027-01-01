import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/aditya/robotics_practice/python_exercises/day04_05_go_to_goal/ros2_ws/install/go_to_goal'
