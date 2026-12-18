"""Generate a Gazebo world from a track file: walls along a centre line."""

import argparse
from math import ceil, cos, degrees, hypot, pi, radians, sin, tan
import os

import yaml

ARC_STEP = radians(5)  # largest angle of one wall piece in a turn

FLOOR_MARGIN = 1.0  # m, of floor around the walls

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


def walls(track):
    """Walk the centre line; return the wall pieces and the end pose."""
    # Wall centres: width / 2 from the centre line, plus half a wall, so that
    # width is the free space between the walls, as in the rules.
    half = track['width'] / 2 + track['wall']['thickness'] / 2
    sides = [('left', half), ('right', -half)]  # side name, offset b to the left
    x, y, yaw = 0.0, 0.0, 0.0
    pieces = []  # each one: (side, x, y, yaw, length)

    for segment in track['segments']:
        fx, fy = forward(yaw)
        ex, ey = left(yaw)
        if 'straight' in segment:
            length = segment['straight']
            for side, b in sides:
                px = x + fx * length / 2 + b * ex
                py = y + fy * length / 2 + b * ey
                pieces.append((side, px, py, yaw, length))
            x, y = x + fx * length, y + fy * length
        else:
            angle = radians(segment['arc'])
            radius = segment['radius']
            s = 1 if angle > 0 else -1
            cx, cy = x + s * radius * ex, y + s * radius * ey
            n = ceil(abs(angle) / ARC_STEP)
            step = angle / n
            for side, b in sides:
                r = radius - s * b
                for i in range(n):
                    phi = yaw + (i + 0.5) * step
                    px, py = left(phi)
                    px, py = cx - s * r * px, cy - s * r * py
                    pieces.append((side, px, py, phi, 2 * r * tan(abs(step) / 2)))
            ex, ey = left(yaw + angle)
            x, y = cx - s * radius * ex, cy - s * radius * ey
            yaw += angle

    return pieces, (x, y, yaw)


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
    _, px, py, yaw, length = piece
    fx, fy = forward(yaw)
    ex, ey = left(yaw)
    a = (x - px) * fx + (y - py) * fy  # along the piece
    b = (x - px) * ex + (y - py) * ey  # across it
    return hypot(max(abs(a) - length / 2, 0), max(abs(b) - thickness / 2, 0))


def nearest_walls(x, y, track, pieces):
    """Return the distance from a point to the nearest left and right walls."""
    thickness = track['wall']['thickness']
    nearest = {}
    for piece in pieces:
        side = piece[0]
        d = distance_to_wall(x, y, piece, thickness)
        nearest[side] = min(nearest.get(side, d), d)
    return nearest


def inside(x, y, track, pieces):
    """Tell whether a point is on the track, between its walls."""
    nearest = nearest_walls(x, y, track, pieces)
    # Between the walls, the two nearest ones are a track width apart.
    return nearest['left'] + nearest['right'] <= track['width'] + 0.01


def check_start(track, pieces):
    """Return the problems of the start: outside the track, or too near a wall."""
    x, y, _ = start_pose(track)
    nearest = nearest_walls(x, y, track, pieces)
    if not inside(x, y, track, pieces):
        return [f'start ({x}, {y}): outside the track']
    if min(nearest.values()) < START_CLEARANCE:
        return [f'start ({x}, {y}): {min(nearest.values()):.3f} m from a wall, '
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


def check(track, end):
    """Return the problems of a track: broken CoVAPSy rules, or not closed."""
    problems = []
    width = track['width']
    if width <= MIN_WIDTH:
        problems.append(f'width {width} m: the rules ask for more than {MIN_WIDTH} m')
    for number, segment in enumerate(track['segments'], start=1):
        if 'arc' in segment:
            inner = segment['radius'] - width / 2
            if inner < MIN_INNER_RADIUS:
                problems.append(f'segment {number}: inner wall radius {inner:.3f} m, '
                                f'the rules ask for at least {MIN_INNER_RADIUS} m')
    x, y, yaw = end
    gap = hypot(x, y)
    if gap > CLOSE_DISTANCE:
        problems.append(f'not closed: the centre line ends {gap:.3f} m from its start, '
                        f'at ({x:.3f}, {y:.3f})')
    turn = yaw % (2 * pi)
    off = min(turn, 2 * pi - turn)  # how far from facing +x again
    if off > CLOSE_ANGLE:
        problems.append(f'not closed: the centre line ends facing {degrees(yaw):.1f} deg, '
                        'not a whole number of turns')
    return problems


# Indoor light: much of it comes from everywhere (ambient), so the walls are not
# much darker than the floor. Colours chosen to look, once lit, like photos of
# the 2025 CoVAPSy race: grey linoleum floor, green and red walls.
WALL_COLOURS = {'left': '0.75 0.06 0.02 1', 'right': '0.02 0.62 0.25 1'}  # red, green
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
            <ambient>0.43 0.43 0.46 1</ambient>
            <diffuse>0.43 0.43 0.46 1</diffuse>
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
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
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


def world(name, track, pieces):
    """Return the SDF of a world with the walls of the track."""
    height = track['wall']['height']
    thickness = track['wall']['thickness']
    boxes = []
    for index, (side, x, y, yaw, length) in enumerate(pieces):
        boxes.append(WALL.format(index=index, x=x, y=y, z=height / 2, yaw=yaw,
                                 size=f'{length:.4f} {thickness} {height}',
                                 colour=WALL_COLOURS[side]))
    # The floor: the box around every wall corner, plus a margin, centred on the track.
    corners = [corner for _, box in wall_boxes(pieces, track) for corner in box]
    xs = [x for x, _ in corners]
    ys = [y for _, y in corners]
    return WORLD.format(
        name=name, walls='\n'.join(boxes), obstacles=obstacles_sdf(track),
        floor_x=(min(xs) + max(xs)) / 2, floor_y=(min(ys) + max(ys)) / 2,
        floor_size=f'{max(xs) - min(xs) + 2 * FLOOR_MARGIN:.3f} '
                   f'{max(ys) - min(ys) + 2 * FLOOR_MARGIN:.3f}')


def wall_boxes(pieces, track):
    """Return each wall piece as its side and its 4 corners in metres, seen from above."""
    thickness = track['wall']['thickness']
    boxes = []
    for side, px, py, yaw, length in pieces:
        fx, fy = forward(yaw)
        ex, ey = left(yaw)
        corners = []
        for a, b in [(-length / 2, -thickness / 2), (length / 2, -thickness / 2),
                     (length / 2, thickness / 2), (-length / 2, thickness / 2)]:
            corners.append((px + a * fx + b * ex, py + a * fy + b * ey))
        boxes.append((side, corners))
    return boxes


def show(pieces, track, title):
    """Open a window with the track seen from above: zoom, pan, mouse coordinates."""
    import matplotlib.pyplot as plt  # only for the window: the build does not need it

    figure, axes = plt.subplots()
    figure.canvas.manager.set_window_title(title)
    axes.set_facecolor((0.43, 0.43, 0.46))  # floor
    colours = {'left': (0.78, 0.16, 0.16), 'right': (0.24, 0.67, 0.24)}
    for side, corners in wall_boxes(pieces, track):
        axes.add_patch(plt.Polygon(corners, color=colours[side]))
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
    axes.set_title(f'{title}: red = left wall, green = right wall, yellow = start')
    plt.show()


def draw(pieces, track, path, pixels_per_metre=100):
    """Draw the walls seen from above, to check a track without Gazebo."""
    from PIL import Image, ImageDraw  # only for the drawing: the build does not need it

    boxes = wall_boxes(pieces, track)

    # The image covers every corner, with a margin.
    xs = [x for _, corners in boxes for x, _ in corners]
    ys = [y for _, corners in boxes for _, y in corners]
    margin = 0.2
    x_min, x_max = min(xs) - margin, max(xs) + margin
    y_min, y_max = min(ys) - margin, max(ys) + margin

    def pixel(x, y):
        """Pixel of a point: columns to the right, rows down from the top."""
        return ((x - x_min) * pixels_per_metre, (y_max - y) * pixels_per_metre)

    size = pixel(x_max, y_min)
    image = Image.new('RGB', (round(size[0]), round(size[1])), (110, 110, 118))  # floor
    canvas = ImageDraw.Draw(image)
    colours = {'left': (200, 40, 40), 'right': (60, 170, 60)}
    for side, corners in boxes:
        canvas.polygon([pixel(x, y) for x, y in corners], fill=colours[side])
    for obstacle in track.get('obstacles', []):
        colour = obstacle_shape(obstacle)[1].get('colour', OBSTACLE_COLOUR)
        canvas.polygon([pixel(x, y) for x, y in obstacle_outline(obstacle)],
                       fill=tuple(round(255 * c) for c in colour))
    # The start: where the car is created, and where it faces.
    x, y, yaw = start_pose(track)
    fx, fy = forward(yaw)
    canvas.line([pixel(x, y), pixel(x + 0.3 * fx, y + 0.3 * fy)], fill=(250, 220, 40), width=3)
    canvas.ellipse([pixel(x - 0.05, y + 0.05), pixel(x + 0.05, y - 0.05)], fill=(250, 220, 40))
    image.save(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('track', help='track file (tracks/<name>.yaml)')
    parser.add_argument('--world', help='write the Gazebo world to this .sdf file')
    parser.add_argument('--picture', help='draw the track seen from above to this .png file')
    parser.add_argument('--show', action='store_true',
                        help='open a window with the track seen from above')
    arguments = parser.parse_args()

    with open(arguments.track) as file:
        track = yaml.safe_load(file)
    pieces, end = walls(track)
    problems = check(track, end) + check_start(track, pieces) + check_obstacles(track, pieces)
    if problems:
        parser.exit(1, f'{arguments.track}:\n' + ''.join(f'  {p}\n' for p in problems))
    print(f'{arguments.track}: {len(pieces)} wall pieces')
    if arguments.world:
        name = os.path.splitext(os.path.basename(arguments.track))[0]
        with open(arguments.world, 'w') as file:
            file.write(world(name, track, pieces))
    if arguments.picture:
        draw(pieces, track, arguments.picture)
    if arguments.show:
        show(pieces, track, os.path.basename(arguments.track))


if __name__ == '__main__':
    main()
