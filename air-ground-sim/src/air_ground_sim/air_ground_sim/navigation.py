"""Known course geometry and grid-based route planning."""

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import pairwise
import math
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory


@dataclass(frozen=True)
class Obstacle:
    name: str
    x: float
    y: float
    width: float
    height: float

    def distance(self, x, y):
        return math.hypot(max(0.0, abs(x - self.x) - self.width / 2),
                          max(0.0, abs(y - self.y) - self.height / 2))


class Course:
    resolution = 0.15
    grid_min = (-8, -18)
    grid_max = (33, 18)

    def __init__(self, clearance=0.69):
        self.clearance = clearance
        share = Path(get_package_share_directory('air_ground_sim'))
        world = ElementTree.parse(share / 'worlds' / 'coordination.sdf').getroot().find('world')
        self.goal = self.model_position(world.find("model[@name='goal_marker']"))
        self.obstacles = []
        for model in world.findall('model'):
            name = model.attrib['name']
            if not name.startswith('obstacle_'):
                continue
            x, y = self.model_position(model)
            width, height, _ = map(float, model.findtext(
                'link/collision/geometry/box/size').split())
            self.obstacles.append(Obstacle(name, x, y, width, height))

    @staticmethod
    def model_position(model):
        x, y, _, roll, pitch, yaw = map(float, model.findtext('pose').split())
        if (roll, pitch, yaw) != (0.0, 0.0, 0.0):
            raise ValueError('Course obstacles and goal must be axis aligned')
        return (x, y)

    def is_clear(self, point):
        return all(obstacle.distance(*point) >= self.clearance for obstacle in self.obstacles)

    def valid_cell(self, cell):
        x, y = cell
        min_x, min_y = self.grid_min
        max_x, max_y = self.grid_max
        return min_x <= x <= max_x and min_y <= y <= max_y and self.is_clear(self.point(cell))

    def cell(self, point):
        return tuple(round(value / self.resolution) for value in point)

    def point(self, cell):
        return tuple(value * self.resolution for value in cell)

    def visible(self, start, end):
        steps = max(1, math.ceil(math.dist(start, end) / 0.025))
        dx, dy = end[0] - start[0], end[1] - start[1]
        return all(self.is_clear((start[0] + dx * n / steps, start[1] + dy * n / steps))
                   for n in range(steps + 1))

    def plan(self, start, end):
        start_cell, goal_cell = self.cell(start), self.cell(end)
        if not (self.valid_cell(start_cell) and self.valid_cell(goal_cell)):
            return []
        if not (self.visible(start, self.point(start_cell))
                and self.visible(self.point(goal_cell), end)):
            return []

        queued = [(math.dist(start_cell, goal_cell), 0.0, start_cell)]
        parent = {start_cell: None}
        costs = {start_cell: 0.0}
        neighbors = ((1, 0), (0, -1), (0, 1), (-1, 0),
                     (1, -1), (1, 1), (-1, -1), (-1, 1))
        while queued:
            _, cost, current = heappop(queued)
            if current == goal_cell:
                return self.route(parent, current, start, end)
            if cost > costs[current]:
                continue
            for dx, dy in neighbors:
                neighbor = (current[0] + dx, current[1] + dy)
                new_cost = cost + math.hypot(dx, dy)
                if new_cost >= costs.get(neighbor, math.inf) or not self.valid_cell(neighbor):
                    continue
                if not self.visible(self.point(current), self.point(neighbor)):
                    continue
                costs[neighbor] = new_cost
                parent[neighbor] = current
                heappush(queued, (new_cost + math.dist(neighbor, goal_cell), new_cost, neighbor))
        return []

    def route(self, parent, current, start, end):
        reverse = []
        while current is not None:
            reverse.append(self.point(current))
            current = parent[current]
        points = [start, *reversed(reverse), end]
        route = [start]
        for point, following in pairwise(points[1:]):
            if not self.visible(route[-1], following):
                route.append(point)
        return [*route, end]
