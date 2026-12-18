"""A* path planning on a coarse grid.

Plain Python on purpose: nothing in this file knows about ROS. To see what
the planner does, run path_planner_demonstration.py or read the tests in
test/test_path_planner.py.

plan_path() does three things, each in its own function:

    1. PlanningGrid                   lays a grid over the map and marks cells as blocked
    2. find_shortest_path_of_cells()  the A* search, from the start cell to the goal cell
    3. keep_only_the_corners()        drops every cell where the path carries straight on
"""
import heapq
import math
from typing import NamedTuple

from fixed_wing_path_planner.geometry import NorthEastPoint, distance_between

# The size of one grid cell, so also the shortest leg the plane is asked to fly.
GRID_CELL_SIZE_METRES = 300.0
# Every no-fly zone is treated as this much bigger than it really is.
SAFETY_MARGIN_METRES = 250.0

# From one cell the path can step to any of the 8 cells around it.
STEPS_TO_NEIGHBOURING_CELLS = [
    (north_step, east_step)
    for north_step in (-1, 0, 1)
    for east_step in (-1, 0, 1)
    if (north_step, east_step) != (0, 0)
]


class PathPlanningError(ValueError):
    """The planner could not produce a path. The message says why."""


class GridCell(NamedTuple):
    """One square of the planning grid, counted in whole cells north and east of home."""

    cells_north: int
    cells_east: int


class SearchArea(NamedTuple):
    """The rectangle of grid cells the search is allowed to look at."""

    lowest_cells_north: int
    highest_cells_north: int
    lowest_cells_east: int
    highest_cells_east: int

    def contains(self, cell):
        return (self.lowest_cells_north <= cell.cells_north <= self.highest_cells_north
                and self.lowest_cells_east <= cell.cells_east <= self.highest_cells_east)


class PlanningGrid:
    """A grid laid over the map. Knows which of its cells are too close to a no-fly zone."""

    def __init__(self, no_fly_zones, cell_size_metres, safety_margin_metres):
        self.no_fly_zones = no_fly_zones
        self.cell_size_metres = cell_size_metres
        self.safety_margin_metres = safety_margin_metres

    def cell_nearest_to(self, point):
        return GridCell(round(point.north / self.cell_size_metres),
                        round(point.east / self.cell_size_metres))

    def centre_of(self, cell):
        return NorthEastPoint(cell.cells_north * self.cell_size_metres,
                              cell.cells_east * self.cell_size_metres)

    def is_blocked(self, cell):
        """True when the cell is inside a no-fly zone or inside its safety margin."""
        cell_centre = self.centre_of(cell)
        return any(
            distance_between(cell_centre, zone.centre) < zone.radius + self.safety_margin_metres
            for zone in self.no_fly_zones)

    def search_area_around(self, start_cell, goal_cell):
        """A box around the start, the goal and every zone, plus a border.

        The border leaves room to go around a zone. Searching only inside a box
        also means the search ends when the goal cannot be reached.
        """
        cells_to_include = [start_cell, goal_cell] + [
            self.cell_nearest_to(zone.centre) for zone in self.no_fly_zones]
        widest_blocked_radius_in_cells = max(
            (math.ceil((zone.radius + self.safety_margin_metres) / self.cell_size_metres)
             for zone in self.no_fly_zones),
            default=0)
        border_in_cells = 2 + widest_blocked_radius_in_cells
        return SearchArea(
            lowest_cells_north=min(cell.cells_north for cell in cells_to_include) - border_in_cells,
            highest_cells_north=max(cell.cells_north for cell in cells_to_include) + border_in_cells,
            lowest_cells_east=min(cell.cells_east for cell in cells_to_include) - border_in_cells,
            highest_cells_east=max(cell.cells_east for cell in cells_to_include) + border_in_cells)


def plan_path(start, goal, no_fly_zones,
              grid_cell_size_metres=GRID_CELL_SIZE_METRES,
              safety_margin_metres=SAFETY_MARGIN_METRES):
    """Return a list of NorthEastPoint waypoints leading from start to goal.

    start, goal  -- NorthEastPoint; both are moved to the nearest grid point
    no_fly_zones -- list of NoFlyZone circles the path must stay out of

    The start itself is not returned. The first waypoint is where to head
    first; the last waypoint is the goal (moved to the nearest grid point).
    Raises PathPlanningError when there is no path.
    """
    grid = PlanningGrid(no_fly_zones, grid_cell_size_metres, safety_margin_metres)
    start_cell = grid.cell_nearest_to(start)
    goal_cell = grid.cell_nearest_to(goal)
    if grid.is_blocked(start_cell):
        raise PathPlanningError('the start is inside a no-fly zone')
    if grid.is_blocked(goal_cell):
        raise PathPlanningError('the goal is inside a no-fly zone')

    path_of_cells = find_shortest_path_of_cells(grid, start_cell, goal_cell)
    corner_cells = keep_only_the_corners(path_of_cells)
    return [grid.centre_of(cell) for cell in corner_cells]


def find_shortest_path_of_cells(grid, start_cell, goal_cell):
    """A* search. Returns every cell on the shortest path, start and goal included."""
    search_area = grid.search_area_around(start_cell, goal_cell)

    def estimated_cost_to_goal(cell):
        """Straight-line distance to the goal, in cells. Never an overestimate."""
        return math.hypot(goal_cell.cells_north - cell.cells_north,
                          goal_cell.cells_east - cell.cells_east)

    cost_to_reach = {start_cell: 0.0}
    cell_before = {start_cell: None}
    # A priority queue of (cost to reach the cell + estimated cost to the goal, cell).
    cells_to_explore = [(estimated_cost_to_goal(start_cell), start_cell)]

    # A*: always explore the cell with the lowest total estimated cost next.
    while cells_to_explore:
        _, current_cell = heapq.heappop(cells_to_explore)
        if current_cell == goal_cell:
            return path_back_to_start(cell_before, goal_cell)

        for north_step, east_step in STEPS_TO_NEIGHBOURING_CELLS:
            neighbour = GridCell(current_cell.cells_north + north_step,
                                 current_cell.cells_east + east_step)
            if not search_area.contains(neighbour) or grid.is_blocked(neighbour):
                continue
            cost_through_current_cell = (
                cost_to_reach[current_cell] + math.hypot(north_step, east_step))
            if cost_through_current_cell < cost_to_reach.get(neighbour, math.inf):
                cost_to_reach[neighbour] = cost_through_current_cell
                cell_before[neighbour] = current_cell
                total_estimated_cost = (
                    cost_through_current_cell + estimated_cost_to_goal(neighbour))
                heapq.heappush(cells_to_explore, (total_estimated_cost, neighbour))

    raise PathPlanningError('there is no path to the goal')


def path_back_to_start(cell_before, goal_cell):
    """Follow each cell to the one before it, from the goal back to the start."""
    path_of_cells = []
    cell = goal_cell
    while cell is not None:
        path_of_cells.append(cell)
        cell = cell_before[cell]
    path_of_cells.reverse()
    return path_of_cells


def keep_only_the_corners(path_of_cells):
    """Drop the start cell and every cell where the path carries straight on.

    The aircraft only needs to be told where to turn, and where to stop.
    """
    def step_between(from_cell, to_cell):
        return (to_cell.cells_north - from_cell.cells_north,
                to_cell.cells_east - from_cell.cells_east)

    goal_cell = path_of_cells[-1]
    corner_cells = []
    for index in range(1, len(path_of_cells) - 1):
        step_into_cell = step_between(path_of_cells[index - 1], path_of_cells[index])
        step_out_of_cell = step_between(path_of_cells[index], path_of_cells[index + 1])
        if step_into_cell != step_out_of_cell:
            corner_cells.append(path_of_cells[index])
    corner_cells.append(goal_cell)
    return corner_cells
