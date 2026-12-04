#!/usr/bin/env python3
"""Fly an ArduPlane SITL aircraft along an A*-planned path around no-fly zones.

This file is one ROS 2 node. ArduPilot shows up in ROS 2 as the node /ap,
and this node talks to it through:

    subscription    /ap/geopose/filtered   where the aircraft is
    publisher       /ap/cmd_gps_pose       where the aircraft should go (GUIDED mode)
    service client  /ap/arm_motors         arm the motor
    service client  /ap/mode_switch        change flight mode

Structure adapted from ArduPilot's example
Tools/ros2/ardupilot_dds_tests/ardupilot_dds_tests/plane_waypoint_follower.py
(GPL-3.0-or-later).
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from ardupilot_msgs.msg import GlobalPosition
from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from geographic_msgs.msg import GeoPoseStamped

from fw_path_planner.planner import plan

# ---- The mission. All positions are metres north and east of home. ----------
GOAL_NE = (2400.0, 600.0)
NO_FLY_ZONES = [(1200.0, 300.0, 300.0)]  # (north, east, radius); keep 800 m clear of home

CRUISE_HEIGHT_M = 100.0        # height above home for every waypoint
TAKEOFF_DONE_HEIGHT_M = 40.0   # leave TAKEOFF mode above this (ArduPilot's TKOFF_ALT is 50)
ACCEPT_RADIUS_M = 120.0        # a waypoint counts as reached inside this (WP_LOITER_RAD is 80)

SERVICE_TIMEOUT_S = 120.0
ARM_TIMEOUT_S = 120.0
TAKEOFF_TIMEOUT_S = 120.0
LEG_TIMEOUT_S = 240.0

# ArduPlane flight mode numbers (ArduPlane/mode.h).
MODE_RTL = 11
MODE_TAKEOFF = 13
MODE_GUIDED = 15

EARTH_RADIUS_M = 6378137.0


def ne_to_latlon(home, north, east):
    """Metres north/east of home -> latitude/longitude. Fine over a few kilometres."""
    lat = home[0] + math.degrees(north / EARTH_RADIUS_M)
    lon = home[1] + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(home[0]))))
    return lat, lon


def latlon_to_ne(home, lat, lon):
    """Latitude/longitude -> metres north/east of home."""
    north = math.radians(lat - home[0]) * EARTH_RADIUS_M
    east = math.radians(lon - home[1]) * EARTH_RADIUS_M * math.cos(math.radians(home[0]))
    return north, east


class MissionNode(Node):
    """Arms the aircraft, takes off, plans a path and flies it."""

    def __init__(self):
        super().__init__('fw_mission')

        # Service clients: a request goes to ArduPilot and one response comes back.
        self.arm_client = self.create_client(ArmMotors, '/ap/arm_motors')
        self.mode_client = self.create_client(ModeSwitch, '/ap/mode_switch')

        # Publisher: position goals. ArduPilot acts on them only in GUIDED mode.
        self.goal_pub = self.create_publisher(GlobalPosition, '/ap/cmd_gps_pose', 1)

        # Subscription: ArduPilot publishes its position about 30 times a second.
        # It publishes "best effort", so the subscription has to ask for the same.
        # A default (reliable) subscription would never receive anything.
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE, depth=1)
        self.create_subscription(GeoPoseStamped, '/ap/geopose/filtered', self.on_geopose, qos)

        self.position = None  # latest (latitude, longitude, altitude above sea level)
        self.home = None      # the position at the moment the aircraft was armed
        self.closest = [math.inf] * len(NO_FLY_ZONES)  # closest approach to each zone centre

    def on_geopose(self, msg):
        """Callback: runs for each position message that arrives while the node spins."""
        p = msg.pose.position
        if p.latitude == 0.0 and p.longitude == 0.0:
            return  # ArduPilot sends zeros until its position estimate is ready
        self.position = (p.latitude, p.longitude, p.altitude)
        if self.home is not None:
            north, east = self.position_ne()
            for i, (zone_north, zone_east, _) in enumerate(NO_FLY_ZONES):
                distance = math.hypot(north - zone_north, east - zone_east)
                self.closest[i] = min(self.closest[i], distance)

    def position_ne(self):
        """Where the aircraft is now, in metres north/east of home."""
        return latlon_to_ne(self.home, self.position[0], self.position[1])

    def height(self):
        """Height above home in metres."""
        return self.position[2] - self.home[2]

    def spin_for(self, seconds):
        """Handle incoming messages for a while. Callbacks only run while spinning."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def call(self, client, request):
        """Send a service request and spin until the response arrives (None if it never does)."""
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        return future.result()

    def arm(self):
        """Keep asking ArduPilot to arm. It refuses until its position estimate is ready."""
        deadline = time.monotonic() + ARM_TIMEOUT_S
        while time.monotonic() < deadline:
            response = self.call(self.arm_client, ArmMotors.Request(arm=True))
            if response is not None and response.result:
                return True
            self.get_logger().info('not ready to arm yet, trying again')
            self.spin_for(2.0)
        return False

    def set_mode(self, mode):
        """Ask ArduPilot to change flight mode."""
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            response = self.call(self.mode_client, ModeSwitch.Request(mode=mode))
            if response is not None and (response.status or response.curr_mode == mode):
                return True
            self.spin_for(1.0)
        return False

    def fly_to(self, north, east):
        """Send one goal until the aircraft is within ACCEPT_RADIUS_M of it."""
        lat, lon = ne_to_latlon(self.home, north, east)
        goal = GlobalPosition()
        goal.header.frame_id = 'map'  # ArduPilot ignores goals in any other frame
        goal.coordinate_frame = GlobalPosition.FRAME_GLOBAL_INT  # altitude is above sea level
        goal.latitude = lat
        goal.longitude = lon
        goal.altitude = self.home[2] + CRUISE_HEIGHT_M

        deadline = time.monotonic() + LEG_TIMEOUT_S
        seconds = 0
        while time.monotonic() < deadline:
            # ArduPilot listens "best effort", so a single message could be lost.
            # Sending the same goal once a second costs nothing and makes sure it arrives.
            goal.header.stamp = self.get_clock().now().to_msg()
            self.goal_pub.publish(goal)
            self.spin_for(1.0)

            here_north, here_east = self.position_ne()
            distance = math.hypot(north - here_north, east - here_east)
            if distance < ACCEPT_RADIUS_M:
                return True
            if seconds % 5 == 0:
                self.get_logger().info(f'  {distance:.0f} m to go, height {self.height():.0f} m')
            seconds += 1
        return False


def run(node):
    """The mission, top to bottom. Returns True if everything worked."""
    log = node.get_logger()

    log.info('waiting for ArduPilot (/ap) services')
    deadline = time.monotonic() + SERVICE_TIMEOUT_S
    while not (node.arm_client.wait_for_service(timeout_sec=1.0)
               and node.mode_client.wait_for_service(timeout_sec=1.0)):
        if time.monotonic() > deadline:
            log.error('ArduPilot services not found. Is the simulator running? (./run.sh)')
            return False

    log.info('arming (can take a minute while the position estimate settles)')
    if not node.arm():
        log.error('could not arm')
        return False
    while node.position is None:
        node.spin_for(0.2)
    node.home = node.position
    log.info(f'armed. home: lat {node.home[0]:.6f}, lon {node.home[1]:.6f}, '
             f'{node.home[2]:.0f} m above sea level')

    log.info('taking off')
    if not node.set_mode(MODE_TAKEOFF):
        log.error('could not switch to TAKEOFF')
        return False
    deadline = time.monotonic() + TAKEOFF_TIMEOUT_S
    while node.height() < TAKEOFF_DONE_HEIGHT_M:
        if time.monotonic() > deadline:
            log.error('takeoff did not reach the expected height')
            return False
        node.spin_for(1.0)

    if not node.set_mode(MODE_GUIDED):
        log.error('could not switch to GUIDED')
        return False

    start = node.position_ne()
    log.info(f'airborne at {start[0]:.0f} m north, {start[1]:.0f} m east. planning')
    try:
        path = plan(start, GOAL_NE, NO_FLY_ZONES)
    except ValueError as problem:
        log.error(f'planning failed: {problem}')
        node.set_mode(MODE_RTL)
        return False
    log.info(f'A* path, {len(path)} waypoints: {[(round(n), round(e)) for n, e in path]}')

    for number, (north, east) in enumerate(path, start=1):
        log.info(f'waypoint {number}/{len(path)}: {north:.0f} m north, {east:.0f} m east')
        if not node.fly_to(north, east):
            log.error(f'did not reach waypoint {number} in time')
            return False
        log.info(f'reached waypoint {number}')

    node.set_mode(MODE_RTL)  # fly back and circle over home

    clear = True
    for (_, _, radius), closest in zip(NO_FLY_ZONES, node.closest):
        log.info(f'closest approach to zone centre: {closest:.0f} m (zone radius {radius:.0f} m)')
        clear = clear and closest > radius
    if not clear:
        log.error('the aircraft entered a no-fly zone')
        return False
    log.info('mission complete')
    return True


def main():
    """Entry point: `ros2 run fw_path_planner mission` calls this."""
    rclpy.init()
    node = MissionNode()
    try:
        ok = run(node)
    except KeyboardInterrupt:
        ok = False
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
