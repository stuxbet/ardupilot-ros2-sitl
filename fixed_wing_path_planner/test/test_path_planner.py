"""What the path planner promises. Run from the package directory with: python3 -m pytest"""
import pytest

from fixed_wing_path_planner.geometry import (
    NoFlyZone,
    NorthEastPoint,
    distance_from_point_to_line_segment,
)
from fixed_wing_path_planner.path_planner import (
    GridCell,
    PathPlanningError,
    keep_only_the_corners,
    plan_path,
)

ZONE_IN_THE_WAY = NoFlyZone(centre=NorthEastPoint(north=1200.0, east=300.0), radius=300.0)


def closest_distance_from_route_to_point(route, point):
    return min(distance_from_point_to_line_segment(point, leg_start, leg_end)
               for leg_start, leg_end in zip(route, route[1:]))


def test_with_nothing_in_the_way_the_only_waypoint_is_the_goal():
    waypoints = plan_path(NorthEastPoint(0.0, 0.0), NorthEastPoint(1500.0, 0.0), no_fly_zones=[])
    assert waypoints == [NorthEastPoint(1500.0, 0.0)]


def test_the_path_of_the_real_mission_goes_around_the_east_side_of_the_zone():
    start_after_takeoff = NorthEastPoint(north=141.0, east=-48.0)
    goal = NorthEastPoint(north=2400.0, east=600.0)
    waypoints = plan_path(start_after_takeoff, goal, [ZONE_IN_THE_WAY])
    assert waypoints == [
        NorthEastPoint(900.0, 900.0),
        NorthEastPoint(1500.0, 900.0),
        NorthEastPoint(1800.0, 600.0),
        NorthEastPoint(2400.0, 600.0),
    ]


def test_the_path_stays_outside_the_zone():
    start = NorthEastPoint(north=300.0, east=0.0)
    goal = NorthEastPoint(north=2400.0, east=600.0)
    route = [start] + plan_path(start, goal, [ZONE_IN_THE_WAY])
    assert closest_distance_from_route_to_point(route, ZONE_IN_THE_WAY.centre) > ZONE_IN_THE_WAY.radius


def test_the_last_waypoint_is_the_goal_moved_to_the_nearest_grid_point():
    waypoints = plan_path(NorthEastPoint(0.0, 0.0), NorthEastPoint(1010.0, 320.0), no_fly_zones=[])
    assert waypoints[-1] == NorthEastPoint(900.0, 300.0)


def test_a_goal_inside_a_no_fly_zone_is_refused():
    with pytest.raises(PathPlanningError, match='the goal is inside a no-fly zone'):
        plan_path(NorthEastPoint(0.0, 0.0), ZONE_IN_THE_WAY.centre, [ZONE_IN_THE_WAY])


def test_a_start_inside_a_no_fly_zone_is_refused():
    with pytest.raises(PathPlanningError, match='the start is inside a no-fly zone'):
        plan_path(ZONE_IN_THE_WAY.centre, NorthEastPoint(3000.0, 0.0), [ZONE_IN_THE_WAY])


def test_a_goal_walled_in_by_zones_has_no_path():
    goal = NorthEastPoint(north=3000.0, east=0.0)
    ring_of_zones_around_the_goal = [
        NoFlyZone(centre=NorthEastPoint(goal.north + north_offset, goal.east + east_offset),
                  radius=100.0)
        for north_offset in (-600.0, 0.0, 600.0)
        for east_offset in (-600.0, 0.0, 600.0)
        if (north_offset, east_offset) != (0.0, 0.0)
    ]
    with pytest.raises(PathPlanningError, match='there is no path to the goal'):
        plan_path(NorthEastPoint(0.0, 0.0), goal, ring_of_zones_around_the_goal,
                  safety_margin_metres=250.0)


def test_only_the_corners_and_the_goal_are_kept():
    straight_north_then_north_east = [
        GridCell(0, 0), GridCell(1, 0), GridCell(2, 0), GridCell(3, 1), GridCell(4, 2)]
    assert keep_only_the_corners(straight_north_then_north_east) == [
        GridCell(2, 0), GridCell(4, 2)]
