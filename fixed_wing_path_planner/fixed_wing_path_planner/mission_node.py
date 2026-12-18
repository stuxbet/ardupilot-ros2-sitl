#!/usr/bin/env python3
"""Fly an ArduPlane simulated aircraft along an A*-planned path around no-fly zones.

This file is the mission itself: what to fly (MISSION) and the order to do
things in (run_mission). The details are in the files next to it:

    ardupilot_connection.py   talking to ArduPilot over ROS 2
    path_planner.py           the A* path planner
    coordinate_conversion.py  latitude/longitude <-> metres north/east of home
    geometry.py               points, no-fly zones and distances
"""
import math
import sys
from dataclasses import dataclass
from typing import List

import rclpy

from fixed_wing_path_planner.ardupilot_connection import (
    ArduPilotConnection,
    FlightMode,
    MissionError,
)
from fixed_wing_path_planner.geometry import NoFlyZone, NorthEastPoint, distance_between
from fixed_wing_path_planner.path_planner import PathPlanningError, plan_path


@dataclass
class Mission:
    """What to fly. All positions are metres north and east of home."""

    goal: NorthEastPoint
    no_fly_zones: List[NoFlyZone]
    cruise_height_metres: float            # height above home for every waypoint
    takeoff_complete_height_metres: float  # leave TAKEOFF mode above this height
    waypoint_acceptance_radius_metres: float  # a waypoint counts as reached inside this


# ---- The mission. Change these to fly something else. ------------------------
MISSION = Mission(
    goal=NorthEastPoint(north=2400.0, east=600.0),
    no_fly_zones=[
        # Keep every zone at least 800 m clear of home.
        NoFlyZone(centre=NorthEastPoint(north=1200.0, east=300.0), radius=300.0),
    ],
    cruise_height_metres=100.0,
    takeoff_complete_height_metres=40.0,       # ArduPilot's TKOFF_ALT is 50
    waypoint_acceptance_radius_metres=120.0,   # ArduPilot's WP_LOITER_RAD is 80
)


def run_mission(ardupilot, mission):
    """The mission, top to bottom. Any step that fails raises MissionError."""
    log = ardupilot.get_logger()

    log.info('waiting for ArduPilot (/ap) services')
    ardupilot.wait_for_ardupilot()

    log.info('arming (can take a minute while the position estimate settles)')
    home = ardupilot.arm_and_remember_home()
    log.info(f'armed. home: latitude {home.latitude_degrees:.6f}, '
             f'longitude {home.longitude_degrees:.6f}, '
             f'{home.altitude_above_sea_level_metres:.0f} m above sea level')

    log.info('taking off')
    ardupilot.take_off(height_to_reach_metres=mission.takeoff_complete_height_metres)
    ardupilot.change_flight_mode(FlightMode.GUIDED)

    start = ardupilot.position_north_east()
    log.info(f'airborne at {start.north:.0f} m north, {start.east:.0f} m east. planning')
    waypoints = plan_path_or_return_home(ardupilot, start, mission)
    log.info(f'A* path, {len(waypoints)} waypoints: '
             f'{[(round(waypoint.north), round(waypoint.east)) for waypoint in waypoints]}')

    for waypoint_number, waypoint in enumerate(waypoints, start=1):
        log.info(f'waypoint {waypoint_number}/{len(waypoints)}: '
                 f'{waypoint.north:.0f} m north, {waypoint.east:.0f} m east')
        ardupilot.fly_to(waypoint,
                         height_above_home_metres=mission.cruise_height_metres,
                         acceptance_radius_metres=mission.waypoint_acceptance_radius_metres)
        log.info(f'reached waypoint {waypoint_number}')

    ardupilot.change_flight_mode(FlightMode.RETURN_TO_LAUNCH)  # fly back and circle over home

    check_no_fly_zones_were_avoided(ardupilot.flown_track, mission.no_fly_zones, log)
    log.info('mission complete')


def plan_path_or_return_home(ardupilot, start, mission):
    """Plan the path. If there is none, send the aircraft home and fail the mission."""
    try:
        return plan_path(start, mission.goal, mission.no_fly_zones)
    except PathPlanningError as problem:
        ardupilot.change_flight_mode(FlightMode.RETURN_TO_LAUNCH)
        raise MissionError(f'planning failed: {problem}')


def check_no_fly_zones_were_avoided(flown_track, no_fly_zones, log):
    """Report how close the aircraft came to each zone. Raise MissionError if it went in."""
    entered_a_zone = False
    for zone in no_fly_zones:
        closest_approach_metres = min(
            (distance_between(position, zone.centre) for position in flown_track),
            default=math.inf)
        log.info(f'closest approach to zone centre: {closest_approach_metres:.0f} m '
                 f'(zone radius {zone.radius:.0f} m)')
        if closest_approach_metres <= zone.radius:
            entered_a_zone = True
    if entered_a_zone:
        raise MissionError('the aircraft entered a no-fly zone')


def main():
    """Entry point: `ros2 run fixed_wing_path_planner mission` calls this."""
    rclpy.init()
    ardupilot = ArduPilotConnection(node_name='fixed_wing_mission')
    try:
        run_mission(ardupilot, MISSION)
        mission_succeeded = True
    except MissionError as problem:
        ardupilot.get_logger().error(str(problem))
        mission_succeeded = False
    except KeyboardInterrupt:
        mission_succeeded = False
    ardupilot.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if mission_succeeded else 1)


if __name__ == '__main__':
    main()
