"""Run from the package directory with: python3 -m pytest"""
import pytest

from fixed_wing_path_planner.coordinate_conversion import (
    GeographicPosition,
    latitude_longitude_to_north_east,
    north_east_to_latitude_longitude,
)
from fixed_wing_path_planner.geometry import NorthEastPoint

HOME = GeographicPosition(latitude_degrees=-35.363262, longitude_degrees=149.165237,
                          altitude_above_sea_level_metres=584.0)


def test_home_is_zero_metres_north_and_east():
    assert latitude_longitude_to_north_east(
        HOME, HOME.latitude_degrees, HOME.longitude_degrees) == NorthEastPoint(0.0, 0.0)


def test_converting_there_and_back_gives_the_same_point():
    point = NorthEastPoint(north=2400.0, east=600.0)
    latitude_degrees, longitude_degrees = north_east_to_latitude_longitude(HOME, point)
    point_again = latitude_longitude_to_north_east(HOME, latitude_degrees, longitude_degrees)
    assert point_again.north == pytest.approx(point.north)
    assert point_again.east == pytest.approx(point.east)


def test_going_north_increases_latitude_and_going_east_increases_longitude():
    latitude_degrees, longitude_degrees = north_east_to_latitude_longitude(
        HOME, NorthEastPoint(north=1000.0, east=1000.0))
    assert latitude_degrees > HOME.latitude_degrees
    assert longitude_degrees > HOME.longitude_degrees
