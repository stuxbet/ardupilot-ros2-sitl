"""Plan a path around one no-fly zone and draw it as text. No ROS needed.

Run it from the package directory (the one with package.xml in it):

    cd fixed_wing_path_planner
    python3 -m fixed_wing_path_planner.path_planner_demonstration
"""
from fixed_wing_path_planner.geometry import (
    NoFlyZone,
    NorthEastPoint,
    distance_between,
    distance_from_point_to_line_segment,
)
from fixed_wing_path_planner.path_planner import plan_path

START = NorthEastPoint(north=300.0, east=0.0)
GOAL = NorthEastPoint(north=2400.0, east=600.0)
NO_FLY_ZONES = [NoFlyZone(centre=NorthEastPoint(north=1200.0, east=300.0), radius=300.0)]

METRES_PER_CHARACTER = 150.0


def closest_distance_from_route_to_point(route, point):
    """How close a route (a list of points flown in order) gets to a point."""
    return min(
        distance_from_point_to_line_segment(point, leg_start, leg_end)
        for leg_start, leg_end in zip(route, route[1:]))


def character_for(position, route, waypoints):
    """The character that shows what is at this position on the map."""
    if any(distance_between(position, waypoint) < 1 for waypoint in waypoints):
        return 'o'
    if position == START:
        return 'S'
    if any(distance_between(position, zone.centre) < zone.radius for zone in NO_FLY_ZONES):
        return '#'
    if closest_distance_from_route_to_point(route, position) < METRES_PER_CHARACTER / 2:
        return '.'
    return ' '


def main():
    waypoints = plan_path(START, GOAL, NO_FLY_ZONES)
    route = [START] + waypoints
    print('waypoints (north, east):', [tuple(waypoint) for waypoint in waypoints])
    for zone in NO_FLY_ZONES:
        closest = closest_distance_from_route_to_point(route, zone.centre)
        print(f'closest the path gets to the zone centre: {closest:.0f} m '
              f'(radius {zone.radius:.0f} m)')

    # North is up, east is right.
    # S = start, o = waypoint, . = the path, # = the no-fly zone
    for row in range(18, -3, -1):
        line = ''
        for column in range(-6, 9):
            position = NorthEastPoint(row * METRES_PER_CHARACTER, column * METRES_PER_CHARACTER)
            line += character_for(position, route, waypoints)
        print(line)


if __name__ == '__main__':
    main()
