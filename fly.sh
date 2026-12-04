#!/bin/bash
# Build my package inside the running container, then run the mission node.
set -e
docker exec ardu-sim bash -c '
  set -e
  source /opt/ros/humble/setup.bash             # ROS 2 itself
  source /root/ardu_ws/install/setup.bash       # ArduPilot packages (ardupilot_msgs, ...)
  cd /root/proj_ws
  colcon build --packages-select fw_path_planner
  source install/setup.bash                     # my package
  ros2 run fw_path_planner mission
'
