"""Gazebo world from a Nav2 occupancy map: walls extruded from the grid.

The mesh export (`aplc-scene gazebo`) reproduces the captured surfaces, but the Quest
does not cut doorways into its wall planes, so a robot cannot leave the room it starts
in. This export uses the floor's occupancy map instead, where the floorplan step has
already opened the passages:

* occupied cells become walls;
* unknown cells that touch a free cell (8-neighbourhood) become walls too, so the
  robot cannot drive off the edge of the scanned area;
* everything else (free, and unknown away from free space) stays open.

Wall cells are merged into as few axis-aligned rectangles as possible (row runs,
grown downward while the run below is identical) and written as static boxes on a
ground plane at the floor's elevation. Map coordinates are kept, so the Gazebo world
frame equals the map frame.
"""

import math
from pathlib import Path

import numpy as np


def read_map_yaml(path):
    """Read the keys of a map_server YAML (flat `key: value` lines) without PyYAML."""
    path = Path(path)
    data = {}
    for line in path.read_text().splitlines():
        line = line.split('#', 1)[0].strip()
        if not line or ':' not in line:
            continue
        key, value = (part.strip() for part in line.split(':', 1))
        data[key] = value
    for key in ('image', 'resolution', 'origin'):
        if key not in data:
            raise ValueError(f'{path}: missing {key}')
    origin = [float(v) for v in data['origin'].strip('[]').split(',')]
    return {
        'image': path.parent / data['image'],
        'resolution': float(data['resolution']),
        'origin': origin,
        'negate': int(data.get('negate', '0')),
        'occupied_thresh': float(data.get('occupied_thresh', '0.65')),
        'free_thresh': float(data.get('free_thresh', '0.196')),
    }


def read_pgm(path):
    """Binary (P5) 8-bit PGM -> array with row 0 at the top of the image."""
    raw = Path(path).read_bytes()
    fields, pos = [], 0
    while len(fields) < 4:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            pos = raw.index(b'\n', pos) + 1
            continue
        end = pos
        while not raw[end:end + 1].isspace():
            end += 1
        fields.append(raw[pos:end])
        pos = end
    if fields[0] != b'P5' or int(fields[3]) != 255:
        raise ValueError(f'{path}: only binary 8-bit PGM (P5, max 255) is supported')
    width, height = int(fields[1]), int(fields[2])
    data = np.frombuffer(raw[pos + 1:pos + 1 + width * height], dtype=np.uint8)
    if data.size != width * height:
        raise ValueError(f'{path}: truncated image')
    return data.reshape(height, width)


def classify(pixels, meta):
    """Trinary classes as map_server reads them; returned with row 0 at the map's origin (bottom)."""
    p = pixels.astype(float) / 255.0
    occ = p if meta['negate'] else 1.0 - p
    occupied = occ > meta['occupied_thresh']
    free = occ < meta['free_thresh']
    return occupied[::-1], free[::-1]


def wall_cells(occupied, free):
    """Occupied cells, plus unknown cells with a free 8-neighbour."""
    padded = np.pad(free, 1)
    h, w = free.shape
    near_free = np.zeros_like(free)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dy or dx:
                near_free |= padded[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
    unknown = ~occupied & ~free
    return occupied | (unknown & near_free)


def merge_rectangles(mask):
    """Cover the True cells exactly with rectangles (col, row, width, height).

    Each row is split into runs; a run is grown into the following rows while the
    same run (same start and length) is present there, and those cells are consumed.
    """
    mask = mask.copy()
    h, w = mask.shape
    rects = []
    for row in range(h):
        col = 0
        while col < w:
            if not mask[row, col]:
                col += 1
                continue
            end = col
            while end < w and mask[row, end]:
                end += 1
            height = 1
            while (row + height < h and mask[row + height, col:end].all()
                   and (col == 0 or not mask[row + height, col - 1])
                   and (end == w or not mask[row + height, end])):
                height += 1
            mask[row:row + height, col:end] = False
            rects.append((col, row, end - col, height))
            col = end
    return rects


HEADER = """<?xml version="1.0" ?>
<!-- {comment} -->
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.70 0.80 0.95 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.82 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.85</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>{size:.1f} {size:.1f}</size></plane></geometry>
          <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
        </collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>{size:.1f} {size:.1f}</size></plane></geometry><material><ambient>0.62 0.58 0.52 1</ambient><diffuse>0.62 0.58 0.52 1</diffuse></material></visual>
      </link>
    </model>
"""


def world_sdf(map_yaml, *, name='house_ramp', elevation=0.0, wall_height=2.5, comment=''):
    """SDF text for the map at `map_yaml`; returns (sdf, stats)."""
    meta = read_map_yaml(map_yaml)
    occupied, free = classify(read_pgm(meta['image']), meta)
    if not free.any():
        raise ValueError(f'{map_yaml}: the map has no free cells')
    walls = wall_cells(occupied, free)
    rects = merge_rectangles(walls)
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = walls.shape
    cx, cy = ox + w * res / 2, oy + h * res / 2
    size = math.ceil(max(w, h) * res + 10.0)

    head = HEADER.format(comment=comment, name=name, z=elevation, size=size, cx=cx, cy=cy)
    out = [head, '    <model name="walls">\n      <static>true</static>\n      <link name="link">\n']
    zc = elevation + wall_height / 2
    for i, (col, row, rw, rh) in enumerate(rects):
        x = ox + (col + rw / 2) * res
        y = oy + (row + rh / 2) * res
        geom = f'<geometry><box><size>{rw * res:.4f} {rh * res:.4f} {wall_height:.4f}</size></box></geometry>'
        pose = f'<pose>{x:.4f} {y:.4f} {zc:.4f} 0 0 0</pose>'
        out.append(f'        <collision name="c{i}">{pose}{geom}</collision>\n')
        out.append(f'        <visual name="v{i}">{pose}{geom}<material><ambient>0.86 0.85 0.81 1</ambient>'
                   f'<diffuse>0.86 0.85 0.81 1</diffuse></material></visual>\n')
    out.append('      </link>\n    </model>\n  </world>\n</sdf>\n')
    stats = {'boxes': len(rects), 'wall_cells': int(walls.sum()), 'free_cells': int(free.sum()),
             'width': w, 'height': h, 'resolution': res, 'origin': [ox, oy]}
    return ''.join(out), stats


def export(map_yaml, output, **kwargs):
    output = Path(output)
    if output.exists():
        raise ValueError(f'{output} exists; remove it first')
    sdf, stats = world_sdf(map_yaml, **kwargs)
    output.write_text(sdf, encoding='utf-8')
    return stats
