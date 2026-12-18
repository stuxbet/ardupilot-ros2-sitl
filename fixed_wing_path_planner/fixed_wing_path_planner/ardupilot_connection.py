"""Everything that talks to ArduPilot over ROS 2 lives in this file.

ArduPilot shows up in ROS 2 as the node /ap. ArduPilotConnection is a second
node that talks to it through:

    subscription    /ap/geopose/filtered   where the aircraft is
    publisher       /ap/cmd_gps_pose       where the aircraft should go (GUIDED mode)
    service client  /ap/arm_motors         arm the motor
    service client  /ap/mode_switch        change flight mode

The rest of the program never touches a topic or a service. It calls methods
such as take_off() and fly_to(). When one of them cannot do its job in time
it raises MissionError.

Structure adapted from ArduPilot's example
Tools/ros2/ardupilot_dds_tests/ardupilot_dds_tests/plane_waypoint_follower.py
(GPL-3.0-or-later).
"""
import enum
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from ardupilot_msgs.msg import GlobalPosition
from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from geographic_msgs.msg import GeoPoseStamped

from fixed_wing_path_planner.coordinate_conversion import (
    GeographicPosition,
    latitude_longitude_to_north_east,
    north_east_to_latitude_longitude,
)
from fixed_wing_path_planner.geometry import distance_between

WAIT_FOR_ARDUPILOT_TIMEOUT_SECONDS = 120.0
ARMING_TIMEOUT_SECONDS = 120.0
FIRST_POSITION_TIMEOUT_SECONDS = 60.0
FLIGHT_MODE_CHANGE_TIMEOUT_SECONDS = 20.0
TAKEOFF_TIMEOUT_SECONDS = 120.0
FLY_TO_WAYPOINT_TIMEOUT_SECONDS = 240.0
SERVICE_RESPONSE_TIMEOUT_SECONDS = 5.0

SECONDS_BETWEEN_PROGRESS_REPORTS = 5


class FlightMode(enum.IntEnum):
    """ArduPlane flight mode numbers (from ArduPlane/mode.h)."""

    RETURN_TO_LAUNCH = 11
    TAKEOFF = 13
    GUIDED = 15


class MissionError(Exception):
    """A step of the mission failed. The message says which step and why."""


class ArduPilotConnection(Node):
    """Arms the aircraft, changes its flight mode, sends it goals and tracks where it is."""

    def __init__(self, node_name):
        super().__init__(node_name)

        # Service clients: a request goes to ArduPilot and one response comes back.
        self.arm_motors_client = self.create_client(ArmMotors, '/ap/arm_motors')
        self.flight_mode_client = self.create_client(ModeSwitch, '/ap/mode_switch')

        # Publisher: position goals. ArduPilot acts on them only in GUIDED mode.
        self.goal_publisher = self.create_publisher(GlobalPosition, '/ap/cmd_gps_pose', 1)

        # Subscription: ArduPilot publishes its position about 30 times a second.
        # It publishes "best effort", so the subscription has to ask for the same.
        # A default (reliable) subscription would never receive anything.
        best_effort_quality_of_service = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1)
        self.create_subscription(
            GeoPoseStamped, '/ap/geopose/filtered',
            self.on_position_message, best_effort_quality_of_service)

        self.current_position = None  # latest GeographicPosition, None until one arrives
        self.home_position = None     # the GeographicPosition at the moment of arming
        self.flown_track = []         # every NorthEastPoint the aircraft has been at since arming

    # ---- Where the aircraft is ----------------------------------------------

    def on_position_message(self, message):
        """Callback: runs for each position message that arrives while the node spins."""
        position = message.pose.position
        if position.latitude == 0.0 and position.longitude == 0.0:
            return  # ArduPilot sends zeros until its position estimate is ready
        self.current_position = GeographicPosition(
            position.latitude, position.longitude, position.altitude)
        if self.home_position is not None:
            self.flown_track.append(self.position_north_east())

    def position_north_east(self):
        """Where the aircraft is now, as a NorthEastPoint in metres from home."""
        return latitude_longitude_to_north_east(
            self.home_position,
            self.current_position.latitude_degrees,
            self.current_position.longitude_degrees)

    def height_above_home_metres(self):
        return (self.current_position.altitude_above_sea_level_metres
                - self.home_position.altitude_above_sea_level_metres)

    # ---- Waiting ------------------------------------------------------------

    def spin_for(self, seconds):
        """Handle incoming messages for a while.

        Callbacks only run while the node spins, so this is used for every wait.
        time.sleep() would stop the position updates.
        """
        end_time = time.monotonic() + seconds
        while time.monotonic() < end_time:
            rclpy.spin_once(self, timeout_sec=0.1)

    def keep_trying_until_it_succeeds(self, attempt, timeout_seconds,
                                      seconds_between_attempts, error_message_on_timeout):
        """Call attempt() again and again until it returns True.

        Spins the node between attempts, so position updates keep arriving.
        Raises MissionError(error_message_on_timeout) when the time runs out.
        """
        deadline = time.monotonic() + timeout_seconds
        while not attempt():
            if time.monotonic() > deadline:
                raise MissionError(error_message_on_timeout)
            self.spin_for(seconds_between_attempts)

    def call_service(self, client, request):
        """Send a service request and spin until the response arrives (None if it never does)."""
        future_response = client.call_async(request)
        rclpy.spin_until_future_complete(
            self, future_response, timeout_sec=SERVICE_RESPONSE_TIMEOUT_SECONDS)
        return future_response.result()

    # ---- Things the aircraft can be told to do ------------------------------

    def wait_for_ardupilot(self):
        """Wait until ArduPilot's services exist, which means /ap is up and reachable."""
        def ardupilot_services_are_available():
            return (self.arm_motors_client.wait_for_service(timeout_sec=1.0)
                    and self.flight_mode_client.wait_for_service(timeout_sec=1.0))

        self.keep_trying_until_it_succeeds(
            ardupilot_services_are_available,
            timeout_seconds=WAIT_FOR_ARDUPILOT_TIMEOUT_SECONDS,
            seconds_between_attempts=0.0,
            error_message_on_timeout=(
                'ArduPilot services not found. Is the simulator running? (./run.sh)'))

    def arm_and_remember_home(self):
        """Arm the motor, then record where the aircraft is as home. Returns home.

        ArduPilot refuses to arm until its position estimate is ready, so this
        keeps asking.
        """
        def arming_request_is_accepted():
            response = self.call_service(self.arm_motors_client, ArmMotors.Request(arm=True))
            if response is not None and response.result:
                return True
            self.get_logger().info('not ready to arm yet, trying again')
            return False

        self.keep_trying_until_it_succeeds(
            arming_request_is_accepted,
            timeout_seconds=ARMING_TIMEOUT_SECONDS,
            seconds_between_attempts=2.0,
            error_message_on_timeout='could not arm')

        self.keep_trying_until_it_succeeds(
            lambda: self.current_position is not None,
            timeout_seconds=FIRST_POSITION_TIMEOUT_SECONDS,
            seconds_between_attempts=0.2,
            error_message_on_timeout='ArduPilot never reported a position')
        self.home_position = self.current_position
        return self.home_position

    def change_flight_mode(self, flight_mode):
        """Ask ArduPilot to change flight mode, until it confirms."""
        def flight_mode_change_is_confirmed():
            response = self.call_service(
                self.flight_mode_client, ModeSwitch.Request(mode=flight_mode.value))
            return response is not None and (
                response.status or response.curr_mode == flight_mode.value)

        self.keep_trying_until_it_succeeds(
            flight_mode_change_is_confirmed,
            timeout_seconds=FLIGHT_MODE_CHANGE_TIMEOUT_SECONDS,
            seconds_between_attempts=1.0,
            error_message_on_timeout=f'could not switch to {flight_mode.name}')

    def take_off(self, height_to_reach_metres):
        """Switch to TAKEOFF mode and wait until the aircraft has climbed high enough."""
        self.change_flight_mode(FlightMode.TAKEOFF)
        self.keep_trying_until_it_succeeds(
            lambda: self.height_above_home_metres() >= height_to_reach_metres,
            timeout_seconds=TAKEOFF_TIMEOUT_SECONDS,
            seconds_between_attempts=1.0,
            error_message_on_timeout='takeoff did not reach the expected height')

    def fly_to(self, waypoint, height_above_home_metres, acceptance_radius_metres):
        """Send one goal until the aircraft is within acceptance_radius_metres of it.

        Only works in GUIDED mode. waypoint is a NorthEastPoint.
        """
        latitude_degrees, longitude_degrees = north_east_to_latitude_longitude(
            self.home_position, waypoint)
        goal = GlobalPosition()
        goal.header.frame_id = 'map'  # ArduPilot ignores goals in any other frame
        goal.coordinate_frame = GlobalPosition.FRAME_GLOBAL_INT  # altitude is above sea level
        goal.latitude = latitude_degrees
        goal.longitude = longitude_degrees
        goal.altitude = (self.home_position.altitude_above_sea_level_metres
                         + height_above_home_metres)

        seconds_flown = 0

        def send_goal_and_check_arrival():
            # ArduPilot listens "best effort", so a single message could be lost.
            # Sending the same goal once a second costs nothing and makes sure it arrives.
            nonlocal seconds_flown
            goal.header.stamp = self.get_clock().now().to_msg()
            self.goal_publisher.publish(goal)

            distance_to_go = distance_between(self.position_north_east(), waypoint)
            if distance_to_go < acceptance_radius_metres:
                return True
            if seconds_flown % SECONDS_BETWEEN_PROGRESS_REPORTS == 0:
                self.get_logger().info(
                    f'  {distance_to_go:.0f} m to go, '
                    f'height {self.height_above_home_metres():.0f} m')
            seconds_flown += 1
            return False

        self.keep_trying_until_it_succeeds(
            send_goal_and_check_arrival,
            timeout_seconds=FLY_TO_WAYPOINT_TIMEOUT_SECONDS,
            seconds_between_attempts=1.0,
            error_message_on_timeout=(
                f'did not reach the waypoint {waypoint.north:.0f} m north, '
                f'{waypoint.east:.0f} m east in time'))
