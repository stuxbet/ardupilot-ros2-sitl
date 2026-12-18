#!/bin/bash
# The container's main process: one launch file starts three programs.
#   1. arduplane       - the autopilot plus a simulated plane
#                        (ArduPilot calls this SITL: software in the loop)
#   2. micro_ros_agent - bridges ArduPilot's DDS client to ROS 2 (UDP port 2019)
#   3. mavproxy        - a headless ground station; arduplane waits for it on TCP 5760
# Mission Planner connects separately on TCP 5762.
set -e
source /opt/ros/humble/setup.bash
source /root/ardu_ws/install/setup.bash

CONFIGURATION_FOLDER="$(ros2 pkg prefix ardupilot_sitl)/share/ardupilot_sitl/config"

# arduplane keeps its parameter storage (eeprom.bin) in the current directory and
# writes its flight logs (.BIN files) to logs/ inside it. run.sh mounts a folder
# from the host on that logs/ directory, so the flight logs outlive the container.
mkdir -p /simulator_working_directory
cd /simulator_working_directory

exec ros2 launch ardupilot_sitl sitl_dds_udp.launch.py \
  transport:=udp4 \
  synthetic_clock:=True \
  wipe:=True \
  command:=arduplane \
  model:=plane \
  speedup:=1 \
  slave:=0 \
  instance:=0 \
  defaults:="$CONFIGURATION_FOLDER/models/plane.parm,$CONFIGURATION_FOLDER/default_params/dds_udp.parm" \
  sim_address:=127.0.0.1 \
  master:=tcp:127.0.0.1:5760 \
  sitl:=127.0.0.1:5501
