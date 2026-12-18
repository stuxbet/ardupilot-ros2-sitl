"""Convert between latitude/longitude and metres north/east of home.

ArduPilot reports and accepts positions as latitude and longitude. The path
planner works in metres. These two functions translate between them. They
treat the ground as flat, which is fine over a few kilometres.
Nothing in this file knows about ROS.
"""
import math
from typing import NamedTuple

from fixed_wing_path_planner.geometry import NorthEastPoint

EARTH_RADIUS_METRES = 6378137.0


class GeographicPosition(NamedTuple):
    """A position the way ArduPilot reports it."""

    latitude_degrees: float
    longitude_degrees: float
    altitude_above_sea_level_metres: float


def north_east_to_latitude_longitude(home, point):
    """Metres north/east of home -> (latitude, longitude) in degrees.

    home  -- the GeographicPosition that north and east are measured from
    point -- a NorthEastPoint
    """
    metres_per_radian_of_longitude = (
        EARTH_RADIUS_METRES * math.cos(math.radians(home.latitude_degrees)))
    latitude_degrees = home.latitude_degrees + math.degrees(point.north / EARTH_RADIUS_METRES)
    longitude_degrees = home.longitude_degrees + math.degrees(
        point.east / metres_per_radian_of_longitude)
    return latitude_degrees, longitude_degrees


def latitude_longitude_to_north_east(home, latitude_degrees, longitude_degrees):
    """Latitude and longitude in degrees -> NorthEastPoint in metres from home."""
    metres_per_radian_of_longitude = (
        EARTH_RADIUS_METRES * math.cos(math.radians(home.latitude_degrees)))
    north = math.radians(latitude_degrees - home.latitude_degrees) * EARTH_RADIUS_METRES
    east = (math.radians(longitude_degrees - home.longitude_degrees)
            * metres_per_radian_of_longitude)
    return NorthEastPoint(north, east)
