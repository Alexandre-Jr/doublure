"""
Generate a Gazebo world from a track file.

A track file gives either the centre line of the track (segments, or corners)
and its width, or the walls themselves (walls). Either way, the walls end up
as a list of pieces: (colour, x, y, yaw, length, paint), where paint is the
side of the piece that is painted: +1 on its left, -1 on its right.
"""

import argparse
from math import atan2, ceil, cos, degrees, hypot, pi, radians, sin, tan
import os
import struct
import zlib

import numpy as np
import yaml

ARC_STEP = radians(5)  # largest angle of one wall piece in a turn

FLOOR_MARGIN = 1.0  # m, of floor around the walls
# The floor of the race: grey linoleum, "concrete effect leone anthracite"
# (CoVAPSy rules): dark grey with blotches of every size (race photos).
FLOOR_COLOUR = (0.30, 0.31, 0.34)  # mean colour, before the lights
FLOOR_BLOTCHES = [(0.6, 0.05), (0.15, 0.04), (0.04, 0.03), (0.01, 0.03)]  # size in m, strength
FLOOR_RESOLUTION = 0.01  # m per pixel of the floor picture
# Around the race floor: the floor of the hall, yellow-orange (race photos).
HALL_COLOUR = '0.95 0.62 0.12 1'
HALL_MARGIN = 10.0       # m, of hall floor around the race floor
# Lines painted on the race floor (markings field), white
MARKING_COLOUR = '0.95 0.95 0.95 1'
MARKING_THICKNESS = 0.001  # m, just above the floor

# CoVAPSy rules
MIN_WIDTH = 0.7         # m, between the walls, everywhere
MIN_INNER_RADIUS = 0.4  # m, of the inner wall of a turn
# How far the end of the centre line may be from its start: a closed track
CLOSE_DISTANCE = 0.001  # m
CLOSE_ANGLE = radians(0.1)
# The start must leave room for the car: half its width (0.09 m), and a margin
START_CLEARANCE = 0.15  # m, from the start point to the nearest wall
# No obstacle this near the start: a 1/10 car is about 0.45 m long
START_ZONE = 0.5        # m, from the start point to the nearest obstacle
OUTLINE_STEP = 0.02     # m, between the points that check an obstacle outline


def forward(yaw):
    """Return the unit vector ahead of the turtle."""
    return cos(yaw), sin(yaw)


def left(yaw):
    """Return the unit vector on the left of the turtle."""
    return -sin(yaw), cos(yaw)


def round_polygon(corners, name):
    """
    Turn a closed polygon with rounded corners into segments.

    corners: [x, y, radius] at each corner. Each corner becomes an arc of that
    radius, tangent to the straights on both sides. Return where the path
    starts (just after the first corner: x, y, heading in radians), its
    segments and the problems; name says what the corners belong to.
    """
    n = len(corners)
    if n < 3:
        return None, [], [f'{name}: give at least 3 corners']
    turns, tangents, problems = [], [], []
    for i, (x, y, radius) in enumerate(corners):
        px, py = corners[i - 1][:2]
        nx, ny = corners[(i + 1) % n][:2]
        into, out = atan2(y - py, x - px), atan2(ny - y, nx - x)
        turn = (out - into + pi) % (2 * pi) - pi  # in (-180, 180] degrees, positive = left
        if abs(turn) > radians(170):
            problems.append(f'{name} corner {i + 1}: turns {degrees(turn):.0f} deg, '
                            'split such a hairpin into two corners')
        if radius <= 0:
            problems.append(f'{name} corner {i + 1}: the radius must be positive')
        turns.append(turn)
        tangents.append(radius * tan(abs(turn) / 2))  # from the corner to where its arc starts
    if problems:
        return None, [], problems

    segments = []
    for i in range(n):  # from the exit of corner i to the exit of corner i + 1
        j = (i + 1) % n
        (x, y, _), (nx, ny, radius) = corners[i], corners[j]
        straight = hypot(nx - x, ny - y) - tangents[i] - tangents[j]
        if straight < -1e-9:
            problems.append(f'{name} corners {i + 1} and {j + 1}: their turns do not fit '
                            f'between them ({-straight:.3f} m short): smaller radii, '
                            'or corners further apart')
        if straight > 1e-9:
            segments.append({'straight': straight})
        if turns[j] != 0:
            segments.append({'arc': degrees(turns[j]), 'radius': radius,
                             'corner': f'{name} corner {j + 1}'})
    x, y, _ = corners[0]
    nx, ny = corners[1][:2]
    heading = atan2(ny - y, nx - x)
    origin = (x + tangents[0] * cos(heading), y + tangents[0] * sin(heading), heading)
    return origin, segments, problems


def from_corners(track):
    """
    Turn the corners of a centre line into segments; return the problems.

    corners: the centre line as a closed polygon, [x, y, radius] at each
    corner. The centre line then starts just after the first corner, and
    track['origin'] says where: x, y and the heading in radians.
    """
    origin, segments, problems = round_polygon(track['corners'], 'centre line')
    track['origin'], track['segments'] = origin, segments
    return problems


def walls(track):
    """Walk the centre line; return the wall pieces and the end pose."""
    # Wall centres: width / 2 from the centre line, plus half a wall, so that
    # width is the free space between the walls, as in the rules. Each wall is
    # painted on its face towards the centre line: red on the left of the
    # track, green on the right (CoVAPSy rules).
    half = track['width'] / 2 + track['wall']['thickness'] / 2
    lines = [('red', half, -1), ('green', -half, 1)]  # colour, offset b to the left, paint
    return walk(track.get('origin', (0.0, 0.0, 0.0)), track['segments'], lines)


def walk(origin, segments, lines):
    """
    Walk a path of segments; return the wall pieces along it and the end pose.

    lines: the walls to build along the path, each one as its colour, its
    offset b to the left of the path, and its painted side.
    """
    x, y, yaw = origin
    pieces = []  # each one: (colour, x, y, yaw, length, paint)

    for segment in segments:
        fx, fy = forward(yaw)
        ex, ey = left(yaw)
        if 'straight' in segment:
            length = segment['straight']
            for colour, b, paint in lines:
                px = x + fx * length / 2 + b * ex
                py = y + fy * length / 2 + b * ey
                pieces.append((colour, px, py, yaw, length, paint))
            x, y = x + fx * length, y + fy * length
        else:
            angle = radians(segment['arc'])
            radius = segment['radius']
            s = 1 if angle > 0 else -1
            cx, cy = x + s * radius * ex, y + s * radius * ey
            n = ceil(abs(angle) / ARC_STEP)
            step = angle / n
            for colour, b, paint in lines:
                r = radius - s * b
                for i in range(n):
                    phi = yaw + (i + 0.5) * step
                    px, py = left(phi)
                    px, py = cx - s * r * px, cy - s * r * py
                    pieces.append((colour, px, py, phi, 2 * r * tan(abs(step) / 2), paint))
            ex, ey = left(yaw + angle)
            x, y = cx - s * radius * ex, cy - s * radius * ey
            yaw += angle

    return pieces, (x, y, yaw)


def wall_pieces(track):
    """
    Build the walls of a walls track; return the pieces and the problems.

    walls: each wall is a closed polygon (corners: [x, y, radius]), painted on
    its inside (it surrounds the track) or its outside (an island), red or
    green. Also keeps, in track['outlines'], each wall as a polygon of its
    piece centres with its painted side, to tell where the track is.
    """
    pieces, problems, outlines = [], [], []
    for number, wall in enumerate(track['walls'], start=1):
        name = f'wall {number}'
        if wall.get('paint') not in ('inside', 'outside') or \
                wall.get('colour') not in ('red', 'green') or 'corners' not in wall:
            problems.append(f'{name}: give corners, paint: inside or outside, '
                            'colour: red or green')
            continue
        origin, segments, wrong = round_polygon(wall['corners'], name)
        problems += wrong
        for corner, (_, _, radius) in enumerate(wall['corners'], start=1):
            if radius < MIN_INNER_RADIUS:
                problems.append(f'{name} corner {corner}: radius {radius} m, the rules ask '
                                f'for at least {MIN_INNER_RADIUS} m')
        if wrong:
            continue
        # The inside of a polygon is on the left when its corners go
        # counter-clockwise, that is when its signed area is positive.
        xs, ys = [c[0] for c in wall['corners']], [c[1] for c in wall['corners']]
        area = sum(xs[i - 1] * ys[i] - xs[i] * ys[i - 1] for i in range(len(xs))) / 2
        inside_on_left = 1 if area > 0 else -1
        paint = inside_on_left if wall['paint'] == 'inside' else -inside_on_left
        wall_pieces_, _ = walk(origin, segments, [(wall['colour'], 0.0, paint)])
        pieces += wall_pieces_
        outlines.append(([(p[1], p[2]) for p in wall_pieces_], wall['paint']))
    track['outlines'] = outlines
    return pieces, problems


def in_polygon(x, y, points):
    """Tell whether a point is inside a polygon: count the edges a ray to +x crosses."""
    crossings = 0
    for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            crossings += 1
    return crossings % 2 == 1


def check_widths(track, pieces):
    """
    Return the problems of the width of a walls track: narrower than the rules.

    From the middle of every painted face, a ray goes across the track to the
    first wall it meets: its length is the width of the track there.
    """
    thickness = track['wall']['thickness']
    _, px, py, yaw, length, paint = (np.array(column) for column in zip(*pieces))
    fx, fy, ex, ey = np.cos(yaw), np.sin(yaw), -np.sin(yaw), np.cos(yaw)
    narrowest, where = None, None
    for i in range(len(pieces)):
        # the ray: from the painted face of piece i, straight across
        dx, dy = paint[i] * ex[i], paint[i] * ey[i]
        ox = px[i] + dx * (thickness / 2 + 1e-4)
        oy = py[i] + dy * (thickness / 2 + 1e-4)
        # in the frame of every piece: along (a) and across (b) it
        a0 = (ox - px) * fx + (oy - py) * fy
        b0 = (ox - px) * ex + (oy - py) * ey
        da = dx * fx + dy * fy
        db = dx * ex + dy * ey
        with np.errstate(divide='ignore', invalid='ignore'):
            ta = np.sort(np.stack([(-length / 2 - a0) / da, (length / 2 - a0) / da]), axis=0)
            tb = np.sort(np.stack([(-thickness / 2 - b0) / db, (thickness / 2 - b0) / db]),
                         axis=0)
        # a ray parallel to a side never crosses it: inside its band, or never
        ta = np.where(da == 0, np.where(np.abs(a0) <= length / 2, [[-np.inf], [np.inf]],
                                        [[np.inf], [-np.inf]]), ta)
        tb = np.where(db == 0, np.where(np.abs(b0) <= thickness / 2, [[-np.inf], [np.inf]],
                                        [[np.inf], [-np.inf]]), tb)
        enter, leave = np.maximum(ta[0], tb[0]), np.minimum(ta[1], tb[1])
        hit = (enter <= leave) & (enter > 0)
        hit[i] = False
        if hit.any():
            width = enter[hit].min()
            if narrowest is None or width < narrowest:
                narrowest, where = width, (ox, oy)
    if narrowest is not None and narrowest < MIN_WIDTH:
        return [f'the track is {narrowest:.3f} m wide near ({where[0]:.2f}, {where[1]:.2f}): '
                f'the rules ask for more than {MIN_WIDTH} m']
    return []


def start_pose(track):
    """
    Return where the car is created: x, y in metres, yaw in radians.

    The start field of the track file, in degrees; without it, the start of
    the centre line. sim.launch.py reads the same field.
    """
    start = track.get('start', {})
    return start.get('x', 0.0), start.get('y', 0.0), radians(start.get('yaw', 0.0))


def distance_to_wall(x, y, piece, thickness):
    """Return the distance from a point to the surface of a wall piece."""
    _, px, py, yaw, length, _ = piece
    fx, fy = forward(yaw)
    ex, ey = left(yaw)
    a = (x - px) * fx + (y - py) * fy  # along the piece
    b = (x - px) * ex + (y - py) * ey  # across it
    return hypot(max(abs(a) - length / 2, 0), max(abs(b) - thickness / 2, 0))


def nearest_walls(x, y, track, pieces):
    """Return the distance from a point to the nearest red and green walls."""
    thickness = track['wall']['thickness']
    nearest = {}
    for piece in pieces:
        colour = piece[0]
        d = distance_to_wall(x, y, piece, thickness)
        nearest[colour] = min(nearest.get(colour, d), d)
    return nearest


def inside(x, y, track, pieces):
    """Tell whether a point is on the track, between its walls."""
    if 'walls' in track:
        # inside every wall painted inside, outside every island, and in no wall
        for points, paint in track['outlines']:
            if in_polygon(x, y, points) != (paint == 'inside'):
                return False
        return min(nearest_walls(x, y, track, pieces).values()) > 0
    nearest = nearest_walls(x, y, track, pieces)
    # Between the walls, the two nearest ones are a track width apart.
    return nearest['red'] + nearest['green'] <= track['width'] + 0.01


def check_start(track, pieces):
    """Return the problems of the start: outside the track, or too near a wall."""
    x, y, _ = start_pose(track)
    if 'walls' in track and 'start' not in track:
        return ['start: a track of walls has no centre line, give its start']
    if not inside(x, y, track, pieces):
        return [f'start ({x}, {y}): outside the track']
    nearest = min(nearest_walls(x, y, track, pieces).values())
    if nearest < START_CLEARANCE:
        return [f'start ({x}, {y}): {nearest:.3f} m from a wall, '
                f'the car needs at least {START_CLEARANCE} m']
    return []


def obstacle_shape(obstacle):
    """Return the kind of an obstacle (box or cylinder) and its fields."""
    kinds = [kind for kind in ('box', 'cylinder') if kind in obstacle]
    if len(kinds) != 1:
        raise ValueError('give exactly one of box: or cylinder:')
    kind = kinds[0]
    fields = obstacle[kind]
    needed = ['x', 'y', 'size'] if kind == 'box' else ['x', 'y', 'radius', 'height']
    missing = [name for name in needed if name not in fields]
    if missing:
        raise ValueError(f'{kind} without {", ".join(missing)}')
    sizes = fields['size'] if kind == 'box' else [fields['radius'], fields['height']]
    if kind == 'box' and len(sizes) != 3:
        raise ValueError('box size: give [length, width, height]')
    if min(sizes) <= 0:
        raise ValueError(f'{kind} sizes must be positive')
    return kind, fields


def obstacle_outline(obstacle):
    """Return points all along the outline of an obstacle seen from above, in metres."""
    kind, fields = obstacle_shape(obstacle)
    x, y = fields['x'], fields['y']
    if kind == 'cylinder':
        n = max(16, ceil(2 * pi * fields['radius'] / OUTLINE_STEP))
        return [(x + fields['radius'] * cos(2 * pi * i / n),
                 y + fields['radius'] * sin(2 * pi * i / n)) for i in range(n)]
    length, width, _ = fields['size']
    yaw = radians(fields.get('yaw', 0))
    fx, fy = forward(yaw)
    ex, ey = left(yaw)
    corners = [(a, b) for a, b in [(-length / 2, -width / 2), (length / 2, -width / 2),
                                   (length / 2, width / 2), (-length / 2, width / 2)]]
    points = []
    for (a0, b0), (a1, b1) in zip(corners, corners[1:] + corners[:1]):
        n = max(1, ceil(hypot(a1 - a0, b1 - b0) / OUTLINE_STEP))
        for i in range(n):  # the corner, then points along the edge to the next one
            a, b = a0 + (a1 - a0) * i / n, b0 + (b1 - b0) * i / n
            points.append((x + a * fx + b * ex, y + a * fy + b * ey))
    return points


def check_obstacles(track, pieces):
    """Return the problems of the obstacles: malformed, off the track, or on the start."""
    problems = []
    sx, sy, _ = start_pose(track)
    for number, obstacle in enumerate(track.get('obstacles', []), start=1):
        try:
            outline = obstacle_outline(obstacle)
        except ValueError as error:
            problems.append(f'obstacle {number}: {error}')
            continue
        if not all(inside(x, y, track, pieces) for x, y in outline):
            problems.append(f'obstacle {number}: not entirely on the track '
                            '(through a wall, or outside)')
        near = min(hypot(x - sx, y - sy) for x, y in outline)
        if near < START_ZONE:
            problems.append(f'obstacle {number}: {near:.3f} m from the start, '
                            f'keep at least {START_ZONE} m free for the car')
    return problems


def check_markings(track):
    """Return the problems of the markings: malformed lines."""
    problems = []
    for number, marking in enumerate(track.get('markings', []), start=1):
        line = marking.get('line') if isinstance(marking, dict) else None
        if not line or not all(key in line for key in ('from', 'to', 'width')):
            problems.append(f'marking {number}: give line: {{from: [x, y], to: [x, y], width}}')
        elif hypot(line['to'][0] - line['from'][0], line['to'][1] - line['from'][1]) == 0:
            problems.append(f'marking {number}: from and to are the same point')
        elif line['width'] <= 0:
            problems.append(f'marking {number}: width must be positive')
    return problems


def marking_boxes(track):
    """Return each marking as its centre, yaw, length and width, in metres and radians."""
    boxes = []
    for marking in track.get('markings', []):
        (x0, y0), (x1, y1) = marking['line']['from'], marking['line']['to']
        yaw = atan2(y1 - y0, x1 - x0)
        boxes.append(((x0 + x1) / 2, (y0 + y1) / 2, yaw, hypot(x1 - x0, y1 - y0),
                      marking['line']['width']))
    return boxes


def check(track, end):
    """Return the problems of a track: broken CoVAPSy rules, or not closed."""
    problems = []
    width = track['width']
    if width <= MIN_WIDTH:
        problems.append(f'width {width} m: the rules ask for more than {MIN_WIDTH} m')
    for number, segment in enumerate(track['segments'], start=1):
        if 'arc' in segment:
            inner = segment['radius'] - width / 2
            where = segment.get('corner', f'segment {number}')
            if inner < MIN_INNER_RADIUS:
                problems.append(f'{where}: inner wall radius {inner:.3f} m, '
                                f'the rules ask for at least {MIN_INNER_RADIUS} m')
    x0, y0, yaw0 = track.get('origin', (0.0, 0.0, 0.0))
    x, y, yaw = end
    gap = hypot(x - x0, y - y0)
    if gap > CLOSE_DISTANCE:
        problems.append(f'not closed: the centre line ends {gap:.3f} m from its start, '
                        f'at ({x:.3f}, {y:.3f})')
    turn = (yaw - yaw0) % (2 * pi)
    off = min(turn, 2 * pi - turn)  # how far from facing its first heading again
    if off > CLOSE_ANGLE:
        problems.append(f'not closed: the centre line ends facing {degrees(yaw):.1f} deg, '
                        'not a whole number of turns')
    return problems


# Indoor light: much of it comes from everywhere (ambient), so the walls are not
# much darker than the floor. Colours chosen to look, once lit, like photos of
# the 2025 CoVAPSy race: grey linoleum floor, green and red walls.
# The walls are wooden boards; only the face towards the track is painted:
# red on the left of the track, green on the right (CoVAPSy rules, race photos).
WOOD_COLOUR = '0.85 0.75 0.58 1'
PAINT_COLOURS = {'red': '0.75 0.06 0.02 1', 'green': '0.02 0.62 0.25 1'}
PAINT_THICKNESS = 0.002  # m, a visual layer on the face, no collision
# Paint pieces are a little longer than their wall pieces: on the outside of a
# turn, the faces of two pieces leave a gap of a few millimetres between them.
PAINT_OVERLAP = 0.004    # m
# Not red or green, which the robot looks for on the walls, nor white (wall tops)
OBSTACLE_COLOUR = [0.1, 0.2, 0.6]  # dark blue
WORLD = """<?xml version="1.0"?>
<sdf version="1.11">
  <!-- Generated by generate_track.py from tracks/{name}.yaml: edit that file, not this one. -->
  <world name="{name}">

    <!-- Listing one plugin turns off the default ones, so all are listed. -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.9 0.9 0.9 1</ambient>
      <background>0.8 0.8 0.8 1</background>
    </scene>

    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <direction>0.3 0.2 -1</direction>
      <diffuse>0.4 0.4 0.4 1</diffuse>
      <cast_shadows>true</cast_shadows>
    </light>

    <!-- The hall around the race floor: only seen, a little lower to stay under it. -->
    <model name="hall">
      <static>true</static>
      <pose>{floor_x:.3f} {floor_y:.3f} -0.002 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{hall_size}</size></plane></geometry>
          <material><ambient>{hall_colour}</ambient><diffuse>{hall_colour}</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- A rectangle under the track, FLOOR_MARGIN wider than the walls on every side. -->
    <model name="ground">
      <static>true</static>
      <pose>{floor_x:.3f} {floor_y:.3f} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{floor_size}</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{floor_size}</size></plane></geometry>
          <material>
            <diffuse>1 1 1 1</diffuse>
            <pbr><metal>
              <albedo_map>{floor_picture}</albedo_map>
              <roughness>0.9</roughness>
              <metalness>0</metalness>
            </metal></pbr>
          </material>
        </visual>
      </link>
    </model>

    <!-- The walls: one static model, one box per wall piece. -->
    <model name="walls">
      <static>true</static>
      <link name="link">
{walls}
      </link>
    </model>
{obstacles}
{markings}

  </world>
</sdf>
"""
WALL = """        <collision name="wall_{index}_collision">
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
          <geometry><box><size>{size}</size></box></geometry>
        </collision>
        <visual name="wall_{index}_visual">
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>{wood}</ambient><diffuse>{wood}</diffuse></material>
        </visual>
        <visual name="wall_{index}_paint">
          <pose>{paint_x:.4f} {paint_y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
          <geometry><box><size>{paint_size}</size></box></geometry>
          <material><ambient>{paint}</ambient><diffuse>{paint}</diffuse></material>
        </visual>"""


OBSTACLES = """
    <!-- The obstacles of the track file: fixed. -->
    <model name="obstacles">
      <static>true</static>
      <link name="link">
{shapes}
      </link>
    </model>
"""
OBSTACLE = """        <collision name="obstacle_{index}_collision">
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
          <geometry>{geometry}</geometry>
        </collision>
        <visual name="obstacle_{index}_visual">
          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose>
          <geometry>{geometry}</geometry>
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
        </visual>"""


MARKINGS = """
    <!-- The lines painted on the floor (markings field): only seen. -->
    <model name="markings">
      <static>true</static>
      <link name="link">
{lines}
      </link>
    </model>
"""
MARKING = """        <visual name="marking_{index}">
          <pose>{x:.4f} {y:.4f} {z} 0 0 {yaw:.5f}</pose>
          <geometry><box><size>{length:.4f} {width} {thickness}</size></box></geometry>
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
        </visual>"""


def markings_sdf(track):
    """Return the SDF model of the markings, or nothing if the track has none."""
    lines = [MARKING.format(index=index, x=x, y=y, z=MARKING_THICKNESS / 2, yaw=yaw,
                            length=length, width=width, thickness=MARKING_THICKNESS,
                            colour=MARKING_COLOUR)
             for index, (x, y, yaw, length, width) in enumerate(marking_boxes(track), start=1)]
    return MARKINGS.format(lines='\n'.join(lines)) if lines else ''


def obstacles_sdf(track):
    """Return the SDF model of the obstacles, or nothing if the track has none."""
    shapes = []
    for index, obstacle in enumerate(track.get('obstacles', []), start=1):
        kind, fields = obstacle_shape(obstacle)
        if kind == 'box':
            height = fields['size'][2]
            geometry = '<box><size>{} {} {}</size></box>'.format(*fields['size'])
        else:
            height = fields['height']
            geometry = (f'<cylinder><radius>{fields["radius"]}</radius>'
                        f'<length>{height}</length></cylinder>')
        colour = ' '.join(str(c) for c in fields.get('colour', OBSTACLE_COLOUR)) + ' 1'
        shapes.append(OBSTACLE.format(index=index, x=fields['x'], y=fields['y'], z=height / 2,
                                      yaw=radians(fields.get('yaw', 0)), geometry=geometry,
                                      colour=colour))
    return OBSTACLES.format(shapes='\n'.join(shapes)) if shapes else ''


def floor_box(track, pieces):
    """Return the centre and the size of the floor: around every wall, plus a margin."""
    corners = [corner for _, box in wall_boxes(pieces, track) for corner in box]
    xs = [x for x, _ in corners]
    ys = [y for _, y in corners]
    centre = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    size = (max(xs) - min(xs) + 2 * FLOOR_MARGIN, max(ys) - min(ys) + 2 * FLOOR_MARGIN)
    return centre, size


def blotches(random, rows, columns, cell):
    """Return smooth random values in [0, 1]: one random value every cell pixels, blended."""
    grid = random.random((rows // cell + 2, columns // cell + 2))
    r = np.arange(rows) / cell
    c = np.arange(columns) / cell
    r0, c0 = r.astype(int), c.astype(int)
    fr, fc = (r - r0)[:, None], (c - c0)[None, :]
    return ((1 - fr) * (1 - fc) * grid[np.ix_(r0, c0)] + (1 - fr) * fc * grid[np.ix_(r0, c0 + 1)]
            + fr * (1 - fc) * grid[np.ix_(r0 + 1, c0)] + fr * fc * grid[np.ix_(r0 + 1, c0 + 1)])


def floor_picture(size, path):
    """Write the floor picture, a PNG: the mean colour with blotches of every size."""
    columns, rows = (round(length / FLOOR_RESOLUTION) for length in size)
    random = np.random.default_rng(2026)  # always the same floor
    shade = np.zeros((rows, columns))
    for blotch_size, strength in FLOOR_BLOTCHES:
        cell = max(1, round(blotch_size / FLOOR_RESOLUTION))
        shade += strength * 2 * (blotches(random, rows, columns, cell) - 0.5)
    pixels = np.clip((np.array(FLOOR_COLOUR) + shade[:, :, None]) * 255, 0, 255).astype(np.uint8)
    # A PNG by hand: a header, the rows (each after a 0: no filter), compressed, an end.
    data = b''.join(b'\x00' + row.tobytes() for row in pixels)

    def chunk(kind, content):
        return (struct.pack('>I', len(content)) + kind + content
                + struct.pack('>I', zlib.crc32(kind + content) & 0xffffffff))
    with open(path, 'wb') as file:
        file.write(b'\x89PNG\r\n\x1a\n'
                   + chunk(b'IHDR', struct.pack('>IIBBBBB', columns, rows, 8, 2, 0, 0, 0))
                   + chunk(b'IDAT', zlib.compress(data, 9)) + chunk(b'IEND', b''))


def world(name, track, pieces, floor_picture_name):
    """Return the SDF of a world with the walls of the track."""
    height = track['wall']['height']
    thickness = track['wall']['thickness']
    boxes = []
    for index, (colour, x, y, yaw, length, paint) in enumerate(pieces):
        ex, ey = left(yaw)
        offset = paint * (thickness + PAINT_THICKNESS) / 2  # on the painted face
        boxes.append(WALL.format(
            index=index, x=x, y=y, z=height / 2, yaw=yaw,
            size=f'{length:.4f} {thickness} {height}', wood=WOOD_COLOUR,
            paint_x=x + offset * ex, paint_y=y + offset * ey,
            paint_size=f'{length + PAINT_OVERLAP:.4f} {PAINT_THICKNESS} {height}',
            paint=PAINT_COLOURS[colour]))
    (floor_x, floor_y), (size_x, size_y) = floor_box(track, pieces)
    return WORLD.format(
        name=name, walls='\n'.join(boxes), obstacles=obstacles_sdf(track),
        markings=markings_sdf(track),
        floor_x=floor_x, floor_y=floor_y, floor_size=f'{size_x:.3f} {size_y:.3f}',
        floor_picture=floor_picture_name, hall_colour=HALL_COLOUR,
        hall_size=f'{size_x + 2 * HALL_MARGIN:.3f} {size_y + 2 * HALL_MARGIN:.3f}')


def wall_boxes(pieces, track):
    """Return each wall piece as its colour and its 4 corners in metres, seen from above."""
    thickness = track['wall']['thickness']
    boxes = []
    for colour, px, py, yaw, length, _ in pieces:
        fx, fy = forward(yaw)
        ex, ey = left(yaw)
        corners = []
        for a, b in [(-length / 2, -thickness / 2), (length / 2, -thickness / 2),
                     (length / 2, thickness / 2), (-length / 2, thickness / 2)]:
            corners.append((px + a * fx + b * ex, py + a * fy + b * ey))
        boxes.append((colour, corners))
    return boxes


def picture(pieces, track, title):
    """Return a matplotlib figure of the track seen from above, in metres."""
    import matplotlib.pyplot as plt  # only for the pictures: the build does not need it

    figure, axes = plt.subplots()
    axes.set_facecolor((0.43, 0.43, 0.46))  # floor
    for x, y, yaw, length, width in marking_boxes(track):
        fx, fy = forward(yaw)
        ex, ey = left(yaw)
        axes.add_patch(plt.Polygon([(x + a * fx + b * ex, y + a * fy + b * ey) for a, b in
                                    [(-length / 2, -width / 2), (length / 2, -width / 2),
                                     (length / 2, width / 2), (-length / 2, width / 2)]],
                                   color='white'))
    colours = {'red': (0.78, 0.16, 0.16), 'green': (0.24, 0.67, 0.24)}  # the paint
    for colour, corners in wall_boxes(pieces, track):
        axes.add_patch(plt.Polygon(corners, color=colours[colour]))
    for obstacle in track.get('obstacles', []):
        colour = obstacle_shape(obstacle)[1].get('colour', OBSTACLE_COLOUR)
        axes.add_patch(plt.Polygon(obstacle_outline(obstacle), color=colour))
    x, y, yaw = start_pose(track)
    fx, fy = forward(yaw)
    yellow = (0.98, 0.86, 0.16)
    axes.annotate('', xy=(x + 0.3 * fx, y + 0.3 * fy), xytext=(x, y),
                  arrowprops={'arrowstyle': '->', 'color': yellow, 'lw': 2})
    axes.plot(x, y, 'o', color=yellow)
    axes.text(x, y - 0.12, 'start', color=yellow, ha='center', va='top')
    axes.set_aspect('equal')  # a metre is as long on both axes
    axes.autoscale_view()
    axes.margins(0.05)
    axes.grid(alpha=0.3)
    axes.set_xlabel('x (m)')
    axes.set_ylabel('y (m)')
    axes.set_title(f'{title}: walls by their paint, yellow = start')
    return figure


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('track', help='track file (tracks/<name>.yaml)')
    parser.add_argument('--world', help='write the Gazebo world to this .sdf file '
                        '(and its floor picture next to it, <name>_floor.png)')
    parser.add_argument('--picture', help='save the track seen from above to this .png file')
    parser.add_argument('--show', action='store_true',
                        help='open a window with the track seen from above')
    arguments = parser.parse_args()

    with open(arguments.track) as file:
        track = yaml.safe_load(file)
    if 'walls' in track:
        pieces, problems = wall_pieces(track)
        if not problems:
            problems = check_widths(track, pieces)
    else:
        if 'corners' in track:
            problems = from_corners(track)
            if problems:
                parser.exit(1, f'{arguments.track}:\n' + ''.join(f'  {p}\n' for p in problems))
        pieces, end = walls(track)
        problems = check(track, end)
    if not pieces:
        parser.exit(1, f'{arguments.track}:\n' + ''.join(f'  {p}\n' for p in problems))
    problems += (check_start(track, pieces) + check_obstacles(track, pieces)
                 + check_markings(track))
    if problems:
        parser.exit(1, f'{arguments.track}:\n' + ''.join(f'  {p}\n' for p in problems))
    print(f'{arguments.track}: {len(pieces)} wall pieces')
    if arguments.world:
        # The floor picture goes next to the world, which names it without a path.
        name = os.path.splitext(os.path.basename(arguments.track))[0]
        picture_path = os.path.splitext(arguments.world)[0] + '_floor.png'
        floor_picture(floor_box(track, pieces)[1], picture_path)
        with open(arguments.world, 'w') as file:
            file.write(world(name, track, pieces, os.path.basename(picture_path)))
    if arguments.picture or arguments.show:
        import matplotlib
        if not arguments.show:
            matplotlib.use('Agg')  # no window: works without a screen
        import matplotlib.pyplot as plt
        title = os.path.basename(arguments.track)
        figure = picture(pieces, track, title)
        if arguments.picture:
            figure.savefig(arguments.picture, dpi=150)
        if arguments.show:  # zoom, pan, mouse coordinates
            figure.canvas.manager.set_window_title(title)
            plt.show()


if __name__ == '__main__':
    main()
