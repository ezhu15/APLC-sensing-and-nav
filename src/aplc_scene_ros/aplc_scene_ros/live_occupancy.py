"""Generate live floor grids and show the aligned headset on the matching floor."""

from array import array
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from itertools import groupby
import math
import time

from geometry_msgs.msg import Point as MarkerPoint, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from shapely import Point
from shapely.geometry import shape
from visualization_msgs.msg import Marker, MarkerArray

from aplc_scene.floorplan import build
from aplc_scene.occupancy import FREE, OCCUPIED, rasterize


MAX_GRID_CELLS = 8_000_000
HEIGHT_TOLERANCE_M = 0.90
FLOOR_SURFACE_TOLERANCE_M = 0.10
MAX_HEIGHT_ABOVE_FLOOR_M = 2.50
FLOOR_HYSTERESIS_M = 0.25
# Map grayscale PGM values to the byte representation of ROS values 0, 100, -1.
ROS_OCCUPANCY = bytes(0 if i == FREE else 100 if i == OCCUPIED else 255 for i in range(256))


@dataclass
class FloorGrid:
    id: str
    surfaces: list
    grid: OccupancyGrid
    elevation_m: float


def build_grids(scene, resolution):
    remaining = MAX_GRID_CELLS
    floors = []
    result = build(scene)
    for layer in result['floors']:
        raster = rasterize(layer, resolution, max_cells=remaining)
        remaining -= raster.width * raster.height
        grid = OccupancyGrid()
        grid.header.frame_id = scene['frame_id']
        grid.info.width, grid.info.height = raster.width, raster.height
        grid.info.resolution = resolution
        grid.info.origin.position.x, grid.info.origin.position.y, _ = raster.origin
        grid.info.origin.orientation.w = 1.0
        pixels = array('b')
        for row in raster.rows:
            pixels.frombytes(row.tobytes().translate(ROS_OCCUPANCY))
        grid.data = pixels
        surfaces = [(room['elevation_m'], shape(room['geometry'])) for room in layer['rooms']]
        if layer['inferred_free_space']:
            surfaces.append((layer['elevation_m'], shape(layer['inferred_free_space'])))
        floors.append(FloorGrid(layer['id'], surfaces, grid, layer['elevation_m']))
    return floors, result['warnings']


def select_floor(floors, position, headset_height, current):
    point = Point(position.x, position.y)
    floor_z = position.z - headset_height
    min_offset, max_offset = -HEIGHT_TOLERANCE_M, HEIGHT_TOLERANCE_M
    if headset_height == 0:
        # Allow small pose errors when the headset is at the mapped surface.
        min_offset, max_offset = -FLOOR_SURFACE_TOLERANCE_M, MAX_HEIGHT_ABOVE_FLOOR_M
    candidates = []
    for floor in floors:
        distance = min((abs(floor_z - z) for z, surface in floor.surfaces
                        if min_offset <= floor_z - z <= max_offset and surface.covers(point)),
                       default=math.inf)
        if math.isfinite(distance):
            candidates.append((distance, floor))
    if not candidates:
        return None
    candidates.sort(key=lambda candidate: candidate[0])
    best_distance, best = candidates[0]
    for distance, floor in candidates:
        if floor is current and distance <= best_distance + FLOOR_HYSTERESIS_M:
            return floor
    if len(candidates) > 1 and candidates[1][0] - best_distance < FLOOR_HYSTERESIS_M:
        return None
    return best


class LiveOccupancy:
    def __init__(self, node, qos, frame, tf, resolution, headset_height, pose_timeout, path_limit):
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError('Occupancy resolution must be finite and positive')
        if not math.isfinite(headset_height) or headset_height < 0:
            raise ValueError('Headset height must be finite and nonnegative')
        self.logger = node.get_logger()
        self.map_pub = node.create_publisher(OccupancyGrid, 'quest/occupancy/map', qos)
        self.marker_pub = node.create_publisher(MarkerArray, 'quest/occupancy/markers', qos)
        self.trail_pub = node.create_publisher(MarkerArray, 'quest/occupancy/trail', qos)
        self.frame = frame
        self.tf = tf
        self.resolution = resolution
        self.headset_height = headset_height
        self.lifetime = Duration(seconds=pose_timeout).to_msg()
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='occupancy')
        self.job = None
        self.pending = None
        self.map_id = None
        self.pose = None
        self.floors = []
        self.selected = None
        self.trail = deque(maxlen=path_limit)
        self.trail_segment = 0
        self.trail_break = True
        self.trail_dirty = False
        self.last_trail_publish = -math.inf
        self.status = 'waiting_scene'

    def close(self):
        self.worker.shutdown(wait=True, cancel_futures=True)

    def replace(self, scene, stamp):
        self.map_id = scene['map_id']
        self.pending = scene
        self.pose = None
        self.floors = []
        self.selected = None
        self.status = 'building'
        empty = OccupancyGrid()
        empty.header.frame_id, empty.header.stamp = self.frame, stamp
        empty.info.resolution = self.resolution
        empty.info.width = empty.info.height = 1
        empty.info.origin.orientation.w = 1.0
        empty.data = [-1]
        self.map_pub.publish(empty)
        self.clear_marker()
        self.reset_trail()

    def reset_trail(self):
        self.trail.clear()
        self.trail_segment = 0
        self.trail_break = True
        self.publish_trail()

    def publish_trail(self):
        self.trail_dirty = False
        self.last_trail_publish = time.monotonic()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = self.frame
        markers = [clear]
        if self.selected is not None:
            points = (sample for sample in self.trail if sample[0] == self.selected.id)
            for segment, samples in groupby(points, key=lambda sample: sample[1]):
                line = Marker(ns='quest_floor_trail', id=segment, type=Marker.LINE_STRIP, action=Marker.ADD)
                line.header.frame_id = self.frame
                line.pose.orientation.w = 1.0
                line.scale.x = 0.05
                line.color.r, line.color.g, line.color.b, line.color.a = 0.1, 1.0, 0.3, 1.0
                line.points = [point for _, _, point in samples]
                if len(line.points) >= 2:
                    markers.append(line)
        self.trail_pub.publish(MarkerArray(markers=markers))

    def tick(self, tracking):
        if self.trail_dirty and time.monotonic() - self.last_trail_publish >= 0.2:
            self.publish_trail()
        if not tracking and self.pose is not None:
            self.pose = None
            self.clear_marker()
            if self.floors:
                self.status = 'waiting_pose'
        if self.job is not None and self.job[1].done():
            map_id, future = self.job
            self.job = None
            if map_id == self.map_id:
                try:
                    self.floors, warnings = future.result()
                except Exception as error:
                    self.status = 'generation_failed'
                    self.logger.warning(f'Occupancy for {map_id}: {error}')
                else:
                    self.logger.info(f'Built {len(self.floors)} occupancy floor(s) for {map_id}')
                    for warning in warnings:
                        self.logger.warning(warning)
                    self.status = 'waiting_pose'
                    if self.pose is not None:
                        self.render()
        if self.job is None and self.pending is not None:
            scene = self.pending
            self.pending = None
            self.job = (scene['map_id'], self.worker.submit(build_grids, scene, self.resolution))

    def update_pose(self, pose):
        self.pose = pose
        if self.floors:
            self.render()

    def clear_marker(self):
        self.trail_break = True
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = self.frame
        self.marker_pub.publish(MarkerArray(markers=[clear]))

    def render(self):
        pose = self.pose
        position = pose.pose.position
        floor = select_floor(self.floors, position, self.headset_height, self.selected)
        if floor is None:
            if self.status != 'no_matching_floor':
                self.clear_marker()
            self.status = 'no_matching_floor'
            return
        floor_changed = floor is not self.selected
        if floor_changed:
            floor.grid.header.stamp = floor.grid.info.map_load_time = pose.header.stamp
            self.map_pub.publish(floor.grid)
            self.selected = floor
        self.status = 'live'
        if floor_changed or self.trail_break:
            self.trail_segment += 1
            self.trail_break = False
        self.trail.append((floor.id, self.trail_segment, MarkerPoint(x=position.x, y=position.y, z=0.04)))
        self.trail_dirty = True
        if floor_changed:
            self.publish_trail()

        heading = pose.pose.orientation
        yaw = math.atan2(2 * (heading.w * heading.z + heading.x * heading.y),
                         1 - 2 * (heading.y**2 + heading.z**2))
        arrow = Marker(header=pose.header, ns='quest_on_floor', type=Marker.ARROW,
                       action=Marker.ADD, lifetime=self.lifetime)
        arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = position.x, position.y, 0.07
        arrow.pose.orientation.z, arrow.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.55, 0.18, 0.14
        arrow.color.g, arrow.color.b, arrow.color.a = 0.63, 1.0, 1.0

        label = Marker(header=pose.header, ns=arrow.ns, id=1, type=Marker.TEXT_VIEW_FACING,
                       action=Marker.ADD, lifetime=self.lifetime, text=floor.id)
        label.pose.position.x, label.pose.position.y = position.x + 0.8, position.y + 0.5
        label.pose.position.z = 0.12
        label.pose.orientation.w = 1.0
        label.scale.z = 0.45
        label.color.b, label.color.a = 0.68, 1.0
        self.marker_pub.publish(MarkerArray(markers=[arrow, label]))

        cursor = TransformStamped(header=pose.header, child_frame_id='quest_floor_cursor')
        cursor.transform.translation.x, cursor.transform.translation.y = position.x, position.y
        cursor.transform.rotation.w = 1.0
        self.tf.sendTransform(cursor)
