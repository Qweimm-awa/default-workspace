"""Gazebo scenes and planner maps for the simulation."""

from copy import deepcopy
import math
from pathlib import Path
from xml.etree import ElementTree as ET

from nav_msgs.msg import OccupancyGrid
from PIL import Image
import yaml


WAREHOUSE_START = (0.90, 0.0)
WAREHOUSE_GOAL = (10.0, -2.30)
WAREHOUSE_2_START = (-4.0, -1.0)
WAREHOUSE_2_GOAL = (3.6, -1.0)
WAREHOUSE_GOALS = {'warehouse': WAREHOUSE_GOAL, 'warehouse_2': WAREHOUSE_2_GOAL}


def write_warehouse_scene(compact_path, warehouse_path, output):
    tree = ET.parse(compact_path)
    world = tree.getroot().find('world')
    warehouse = ET.parse(warehouse_path).getroot().find('world')
    second_warehouse = warehouse_path.parent.name == 'warehouse_2'
    start = WAREHOUSE_2_START if second_warehouse else WAREHOUSE_START
    goal = WAREHOUSE_2_GOAL if second_warehouse else WAREHOUSE_GOAL
    drone = (start[0] - 0.25, -0.85)
    if second_warehouse:
        for mesh in warehouse.findall('.//mesh/uri'):
            resource = warehouse_path.parent / 'assets' / mesh.text
            if not resource.is_file():
                raise FileNotFoundError(f'Missing warehouse model asset: {resource}')
            mesh.text = resource.resolve().as_uri()
    for element in list(world):
        if element.tag == 'light' or (
                element.tag == 'model' and element.get('name') not in ('rover', 'drone', 'goal_marker')):
            world.remove(element)
    for element in warehouse:
        if element.tag in ('model', 'light'):
            world.append(deepcopy(element))

    for model, point, height in (
            ('rover', start, 0.153),
            ('drone', drone, 1.55),
            ('goal_marker', goal, 0.01)):
        x, y = point
        world.find(f"model[@name='{model}']/pose").text = f'{x} {y} {height} 0 0 0'
    tree.write(output, encoding='UTF-8', xml_declaration=True)


def occupancy_grid(resolution, width, height, origin, cells):
    grid = OccupancyGrid()
    grid.header.frame_id = 'world'
    grid.info.resolution = resolution
    grid.info.width = width
    grid.info.height = height
    x, y, yaw = origin
    grid.info.origin.position.x = x
    grid.info.origin.position.y = y
    grid.info.origin.orientation.z = math.sin(yaw / 2)
    grid.info.origin.orientation.w = math.cos(yaw / 2)
    grid.data = cells
    return grid


def load_warehouse_grid(map_yaml):
    metadata = yaml.safe_load(Path(map_yaml).read_text(encoding='utf-8'))
    resolution = float(metadata['resolution'])
    origin = tuple(map(float, metadata['origin']))
    free = float(metadata['free_thresh'])
    occupied = float(metadata['occupied_thresh'])
    if not (math.isfinite(resolution) and resolution > 0 and len(origin) == 3
            and all(map(math.isfinite, origin)) and 0 <= free < occupied <= 1):
        raise ValueError('Invalid warehouse map geometry or occupancy thresholds')
    if metadata.get('mode', 'trinary') != 'trinary':
        raise ValueError('The warehouse map must use trinary occupancy thresholds')
    negate = bool(int(metadata['negate']))
    with Image.open(Path(map_yaml).parent / metadata['image']) as image:
        grayscale = image.convert('L').transpose(Image.FLIP_TOP_BOTTOM)
        lookup = []
        for pixel in range(256):
            occupancy = (pixel if negate else 255 - pixel) / 255
            lookup.append(100 if occupancy > occupied else 0 if occupancy < free else -1)
        cells = [lookup[pixel] for pixel in grayscale.getdata()]
        return occupancy_grid(resolution, grayscale.width, grayscale.height, origin, cells)


def compact_hybrid_grid(course):
    # The Hybrid A* core checks its rectangular footprint itself. The remaining
    # expansion leaves room for the forward ToF stop threshold and tracking error.
    resolution = 0.05
    min_x, min_y = -1.2, -2.7
    width, height = 123, 108
    cells = []
    for iy in range(height):
        y = min_y + (iy + 0.5) * resolution
        for ix in range(width):
            x = min_x + (ix + 0.5) * resolution
            cells.append(100 if any(o.distance(x, y) < 0.40 for o in course.obstacles) else 0)
    return occupancy_grid(resolution, width, height, (min_x, min_y, 0.0), cells)
