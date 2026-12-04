"""A* path planning on a coarse grid.

Plain Python on purpose: nothing in this file knows about ROS, so it can be
run on its own to see what the planner does:

    python3 planner.py

Coordinates are metres north and east of home.
"""
import heapq
import math

GRID_M = 300.0     # size of one grid cell, so also the shortest leg the plane is asked to fly
INFLATE_M = 250.0  # every no-fly zone is treated as this much bigger than it really is


def plan(start, goal, zones, grid=GRID_M, inflate=INFLATE_M):
    """Return a list of (north, east) waypoints leading from start to goal.

    start, goal -- (north, east) in metres; both are snapped to the nearest grid point
    zones       -- list of (north, east, radius) circles the path must stay out of

    The start itself is not returned. The first waypoint is where to head
    first; the last waypoint is the (snapped) goal.
    """
    def to_cell(point):
        return (round(point[0] / grid), round(point[1] / grid))

    def to_metres(cell):
        return (cell[0] * grid, cell[1] * grid)

    def blocked(cell):
        north, east = to_metres(cell)
        return any(math.hypot(north - zn, east - ze) < radius + inflate
                   for zn, ze, radius in zones)

    start_cell, goal_cell = to_cell(start), to_cell(goal)
    if blocked(start_cell):
        raise ValueError('the start is inside a no-fly zone')
    if blocked(goal_cell):
        raise ValueError('the goal is inside a no-fly zone')

    # Search only inside a box around everything that matters, plus a border,
    # so the search also ends when the goal cannot be reached.
    corners = [start_cell, goal_cell] + [to_cell((zn, ze)) for zn, ze, _ in zones]
    border = 2 + max((math.ceil((radius + inflate) / grid) for _, _, radius in zones), default=0)
    north_min = min(c[0] for c in corners) - border
    north_max = max(c[0] for c in corners) + border
    east_min = min(c[1] for c in corners) - border
    east_max = max(c[1] for c in corners) + border

    def heuristic(cell):
        """Straight-line distance to the goal, in cells. Never an overestimate."""
        return math.hypot(goal_cell[0] - cell[0], goal_cell[1] - cell[1])

    # A*: always expand the cell with the lowest (cost so far + estimated cost to go).
    steps = [(dn, de) for dn in (-1, 0, 1) for de in (-1, 0, 1) if (dn, de) != (0, 0)]
    cost_so_far = {start_cell: 0.0}
    came_from = {start_cell: None}
    frontier = [(heuristic(start_cell), start_cell)]  # priority queue
    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal_cell:
            break
        for dn, de in steps:
            neighbour = (current[0] + dn, current[1] + de)
            if not (north_min <= neighbour[0] <= north_max and east_min <= neighbour[1] <= east_max):
                continue
            if blocked(neighbour):
                continue
            new_cost = cost_so_far[current] + math.hypot(dn, de)
            if new_cost < cost_so_far.get(neighbour, math.inf):
                cost_so_far[neighbour] = new_cost
                came_from[neighbour] = current
                heapq.heappush(frontier, (new_cost + heuristic(neighbour), neighbour))
    else:
        raise ValueError('there is no path to the goal')

    # Walk back from the goal to the start to recover the path.
    cells = []
    cell = goal_cell
    while cell is not None:
        cells.append(cell)
        cell = came_from[cell]
    cells.reverse()

    # Keep only the corners: a cell where the path carries straight on is not a waypoint.
    waypoints = []
    for i in range(1, len(cells)):
        if i < len(cells) - 1:
            step_in = (cells[i][0] - cells[i - 1][0], cells[i][1] - cells[i - 1][1])
            step_out = (cells[i + 1][0] - cells[i][0], cells[i + 1][1] - cells[i][1])
            if step_in == step_out:
                continue
        waypoints.append(to_metres(cells[i]))
    return waypoints or [to_metres(goal_cell)]


def _distance_to_segment(point, a, b):
    """Shortest distance from point to the line segment a-b."""
    (pn, pe), (an, ae), (bn, be) = point, a, b
    length_sq = (bn - an) ** 2 + (be - ae) ** 2
    t = 0.0 if length_sq == 0 else ((pn - an) * (bn - an) + (pe - ae) * (be - ae)) / length_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(pn - (an + t * (bn - an)), pe - (ae + t * (be - ae)))


if __name__ == '__main__':
    # A small demonstration: plan around one zone and draw the result as text.
    demo_start, demo_goal = (300.0, 0.0), (2400.0, 600.0)
    demo_zones = [(1200.0, 300.0, 300.0)]
    path = plan(demo_start, demo_goal, demo_zones)
    print('waypoints (north, east):', path)

    points = [demo_start] + path
    for zn, ze, radius in demo_zones:
        closest = min(_distance_to_segment((zn, ze), points[i], points[i + 1])
                      for i in range(len(points) - 1))
        print(f'closest the path gets to the zone centre: {closest:.0f} m (radius {radius:.0f} m)')

    # North is up, east is right. One character per 150 m.
    scale = 150.0
    for row in range(18, -3, -1):
        line = ''
        for col in range(-6, 9):
            here = (row * scale, col * scale)
            if any(math.hypot(here[0] - p[0], here[1] - p[1]) < 1 for p in path):
                line += 'o'
            elif here == demo_start:
                line += 'S'
            elif any(math.hypot(here[0] - zn, here[1] - ze) < radius for zn, ze, radius in demo_zones):
                line += '#'
            elif any(_distance_to_segment(here, points[i], points[i + 1]) < scale / 2
                     for i in range(len(points) - 1)):
                line += '.'
            else:
                line += ' '
        print(line)
