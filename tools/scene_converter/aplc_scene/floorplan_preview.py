"""Render the vector object map as a standalone, to-scale drawing."""

from math import ceil, floor, log10
from xml.etree import ElementTree as ET

from shapely.geometry import shape

from .gazebo import element


def geometry_path(geometry, project):
    kind, coords = geometry['type'], geometry['coordinates']

    def chain(points, closed=False):
        location = ' L '.join(f'{x:.2f},{y:.2f}' for x, y in map(project, points))
        return f'M {location}' + (' Z' if closed else '')

    if kind == 'LineString':
        return chain(coords)
    polygons = [coords] if kind == 'Polygon' else coords
    return ' '.join(chain(ring, closed=True) for polygon in polygons for ring in polygon)


def draw_path(parent, geometry, project, **style):
    return element(parent, 'path', d=geometry_path(geometry, project),
                   **{'fill-rule': 'evenodd', **style})


def label(parent, message, x, y, size, **style):
    return element(parent, 'text', message, x=f'{x:.2f}', y=f'{y:.2f}',
                   **{'font-size': str(size), **style})


def draw_floor(svg, level, index, bounds, scale, card_x, card_y, width, height):
    xmin, ymin, xmax, ymax = bounds
    plot_left = card_x + (width - (xmax - xmin)*scale) / 2
    plot_top = card_y + 68 + (height - 110 - (ymax - ymin)*scale) / 2

    def project(point):
        x, y = point
        return plot_left + (x - xmin)*scale, plot_top + (ymax - y)*scale

    layer = element(svg, 'g', id=f'floor-{index}')
    element(layer, 'rect', x=str(card_x), y=str(card_y), width=str(width), height=str(height),
            rx='12', fill='#ffffff', stroke='#c3ccd4')
    label(layer, str(level['id']), card_x + 22, card_y + 32, 20, **{'font-weight': '700'})
    room_count = len(level['rooms'])
    edge_count = len(level['connections'])
    details = (f"Z {level['elevation_m']:+.2f} m  ·  "
               f"{room_count} {'room' if room_count == 1 else 'rooms'}  ·  "
               f"{edge_count} {'passage' if edge_count == 1 else 'passages'}")
    label(layer, details, card_x + 22, card_y + 52, 13, fill='#526374')

    room_style = {'stroke': '#9aabb8', 'stroke-width': '1.2'}
    for room in level['rooms']:
        draw_path(layer, room['geometry'], project, fill='#e7edf1', **room_style)
    if level['free_space']:
        draw_path(layer, level['free_space'], project, fill='#d6eee8')
    if level['inferred_free_space']:
        draw_path(layer, level['inferred_free_space'], project, fill='#91caba')
    for room in level['rooms']:
        draw_path(layer, room['geometry'], project, fill='none', **room_style)

    styles = {
        'virtual_boundary': {'stroke': '#8497a8', 'stroke-width': '1.3', 'stroke-dasharray': '4 3'},
        'wall': {'fill': '#314859', 'stroke': '#314859', 'stroke-width': '2.1'},
        'obstacle': {'fill': '#a07142', 'stroke': '#774b2c', 'stroke-width': '1.2'},
        'opening': {'stroke': '#00806b', 'stroke-width': '2.8'},
    }
    for role, style in styles.items():
        for obj in level['objects']:
            if obj['role'] == role:
                item = draw_path(layer, obj['geometry'], project, **{'fill': 'none', **style})
                element(item, 'title', f"{', '.join(obj['labels'])} · {obj['anchor_uuid']}")

    room_names = {}
    for room in level['rooms']:
        name = room['name'] or room['uuid'][:8]
        room_names[room['uuid']] = name
        point = shape(room['geometry']).representative_point()
        x, y = project(point.coords[0])
        label(layer, name, x, y + 4, 11, **{
            'text-anchor': 'middle', 'font-weight': '700', 'paint-order': 'stroke',
            'stroke': '#f7fffc', 'stroke-width': '3', 'stroke-linejoin': 'round',
        })
    for connection in level['connections']:
        x, y = project(connection['point_m'])
        inferred = connection['evidence'] == 'captured_opening'
        dot = element(layer, 'circle', cx=f'{x:.2f}', cy=f'{y:.2f}', r='5',
                      fill='#ffffff' if inferred else '#007663', stroke='#007663',
                      **{'stroke-width': '2'})
        names = ' ↔ '.join(room_names[uid] for uid in connection['room_uuids'])
        element(dot, 'title', f"{names} · {'Opening across scan gap' if inferred else 'Shared free space'}")

    # Select a round scale-bar length that fits within about a quarter of the card.
    available = width / (4*scale)
    order = 10**floor(log10(available))
    distance = max(n*order for n in (1, 2, 5) if n*order <= available)
    x, y = card_x + 22, card_y + height - 20
    element(layer, 'path', d=f'M {x},{y - 3} v 6 m 0,-3 h {distance*scale:.2f} m 0,-3 v 6',
            fill='none', stroke='#314859', **{'stroke-width': '1.5'})
    label(layer, f'{distance:g} m', x + distance*scale + 9, y + 4, 11, fill='#526374')
    label(layer, '+X →   +Y ↑', card_x + width - 22, y + 4, 11,
          fill='#526374', **{'text-anchor': 'end'})


def preview(data):
    floors = data['floors']
    boxes = [shape(room['geometry']).bounds for level in floors for room in level['rooms']]
    xmins, ymins, xmaxs, ymaxs = zip(*boxes)
    bounds = min(xmins), min(ymins), max(xmaxs), max(ymaxs)
    card_width, card_height, gap = 470, 640, 18
    scale = min((card_width - 48) / (bounds[2] - bounds[0]),
                (card_height - 114) / (bounds[3] - bounds[1]))
    columns = min(3, len(floors))
    width = 2 * 24 + columns*card_width + (columns - 1)*gap
    height = 96 + ceil(len(floors) / columns) * (card_height + gap) + 46
    svg = ET.Element('svg', {
        'xmlns': 'http://www.w3.org/2000/svg', 'viewBox': f'0 0 {width} {height}',
        'width': str(width), 'height': str(height), 'font-family': 'system-ui, sans-serif',
        'fill': '#203849', 'role': 'img', 'aria-labelledby': 'title',
    })
    element(svg, 'title', '2D object map', id='title')
    element(svg, 'rect', width=str(width), height=str(height), fill='#f2f6f8')
    label(svg, '2D object map', 24, 42, 26, **{'font-weight': '700'})
    label(svg, f"Frame {data['frame_id']}  ·  All floors use the same XY scale",
          24, 67, 14, fill='#526374')
    for index, level in enumerate(floors):
        draw_floor(svg, level, index + 1, bounds, scale,
                   24 + (index % columns)*(card_width + gap),
                   96 + (index // columns)*(card_height + gap), card_width, card_height)

    y = height - 32
    for x, mark, text, color in (
        (24, '■', 'Free space', '#73ae9f'),
        (132, '━', 'Wall', '#314859'),
        (209, '■', 'Object', '#a07142'),
        (295, '━', 'Opening', '#00806b'),
        (24, '●', 'Shared free space', '#007663'),
        (209, '○', 'Inferred passage', '#007663'),
    ):
        baseline = y + 19 if mark in {'●', '○'} else y
        label(svg, mark, x, baseline, 13, fill=color)
        label(svg, text, x + 19, baseline, 12, fill='#526374')
    ET.indent(svg)
    return ET.tostring(svg, encoding='unicode') + '\n'
