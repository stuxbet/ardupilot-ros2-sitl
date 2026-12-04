#!/bin/bash
# The container's main process: one launch file starts three programs.
#   1. arduplane       - the autopilot plus a simulated plane (SITL)
#   2. micro_ros_agent - bridges ArduPilot's DDS client to ROS 2 (UDP port 2019)
#   3. mavproxy        - a headless ground station; SITL waits for it on TCP 5760
# Mission Planner connects separately on TCP 5762.
set -e
source /opt/ros/humble/setup.bash
source /root/ardu_ws/install/setup.bash

CFG="$(ros2 pkg prefix ardupilot_sitl)/share/ardupilot_sitl/config"

# SITL keeps its parameter storage (eeprom.bin) and logs in the current directory.
mkdir -p /tmp/sitl
cd /tmp/sitl

exec ros2 launch ardupilot_sitl sitl_dds_udp.launch.py \
  transport:=udp4 \
  synthetic_clock:=True \
  wipe:=True \
  command:=arduplane \
  model:=plane \
  speedup:=1 \
  slave:=0 \
  instance:=0 \
  defaults:="$CFG/models/plane.parm,$CFG/default_params/dds_udp.parm" \
  sim_address:=127.0.0.1 \
  master:=tcp:127.0.0.1:5760 \
  sitl:=127.0.0.1:5501
