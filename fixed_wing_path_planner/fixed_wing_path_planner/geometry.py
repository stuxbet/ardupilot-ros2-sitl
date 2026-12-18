"""Points, no-fly zones and distances on the flat map the mission is planned on.

Every position in the mission is measured in metres north and east of home,
the place the aircraft took off from. Nothing in this file knows about ROS.
"""
import math
from typing import NamedTuple


class NorthEastPoint(NamedTuple):
    """A position, in metres north and east of home."""

    north: float
    east: float


class NoFlyZone(NamedTuple):
    """A circle the aircraft must stay out of."""

    centre: NorthEastPoint
    radius: float


def distance_between(first_point, second_point):
    """Straight-line distance in metres between two points."""
    return math.hypot(first_point.north - second_point.north,
                      first_point.east - second_point.east)


def distance_from_point_to_line_segment(point, segment_start, segment_end):
    """Shortest distance in metres from a point to the line segment between two points."""
    segment_north = segment_end.north - segment_start.north
    segment_east = segment_end.east - segment_start.east
    segment_length_squared = segment_north ** 2 + segment_east ** 2
    if segment_length_squared == 0:
        return distance_between(point, segment_start)

    # How far along the segment the nearest point is: 0 at its start, 1 at its end.
    fraction_along_segment = ((point.north - segment_start.north) * segment_north
                              + (point.east - segment_start.east) * segment_east
                              ) / segment_length_squared
    fraction_along_segment = max(0.0, min(1.0, fraction_along_segment))
    nearest_point_on_segment = NorthEastPoint(
        segment_start.north + fraction_along_segment * segment_north,
        segment_start.east + fraction_along_segment * segment_east)
    return distance_between(point, nearest_point_on_segment)
