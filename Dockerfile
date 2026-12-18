# ArduPilot's own ROS 2 development image:
# Ubuntu 22.04 + ROS 2 Humble + compilers + the DDS code generator ArduPilot needs.
FROM ardupilot/ardupilot-dev-ros:latest

# Stop early if the base image ever moves to a different ROS 2 release.
RUN test "$ROS_DISTRO" = "humble"

# MAVProxy is not in the base image. The simulator waits for it on TCP 5760 before it starts.
RUN python3 -m pip install --no-cache-dir -U MAVProxy && mavproxy.py --version

# Get the source: ArduPilot (with submodules) and the micro-ROS agent.
# ros2.repos is ArduPilot's own list of what a ROS 2 workspace needs.
# (The workspace keeps its short name, ardu_ws: renaming it would rebuild
# everything below, which takes about 20 minutes.)
WORKDIR /root/ardu_ws/src
RUN wget -q https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/ros2/ros2.repos \
 && vcs import --recursive < ros2.repos

# Install the system packages each package.xml asks for.
WORKDIR /root/ardu_ws
RUN apt-get update && rosdep update \
 && rosdep install --rosdistro humble --from-paths src --ignore-src -y --skip-keys microxrcedds_agent \
 && rm -rf /var/lib/apt/lists/*

# Compile the workspace. colcon reads every package.xml, orders the packages by
# dependency and builds each one: ardupilot_msgs (message code generation),
# micro_ros_agent (C++), ardupilot_sitl (the ArduPlane simulator, via waf) and
# ardupilot_dds_tests (Python, just installed).
RUN . /opt/ros/humble/setup.sh \
 && colcon build --packages-up-to ardupilot_sitl ardupilot_dds_tests --cmake-args -DBUILD_TESTING=OFF

COPY --chmod=755 start_simulator.sh /start_simulator.sh
CMD ["/start_simulator.sh"]
