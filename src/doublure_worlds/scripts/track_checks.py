"""The checks of a track: the CoVAPSy rules, and what would not work in Gazebo."""

from math import degrees, hypot, pi, radians

import numpy as np
from track_geometry import (car_corners, CAR_FRONT, CAR_HALF_WIDTH, CAR_REAR, forward, left,
                            obstacle_outline, start_poses)

# CoVAPSy rules
MIN_WIDTH = 0.7         # m, between the walls, everywhere
MIN_INNER_RADIUS = 0.4  # m, of the inner wall of a turn
# How far the end of the centre line may be from its start: a closed track
CLOSE_DISTANCE = 0.001  # m
CLOSE_ANGLE = radians(0.1)
# A start position must leave room for the car: half its width (0.09 m), and a margin
START_CLEARANCE = 0.15  # m, from the start point to the nearest wall
# No obstacle this near a start position: a 1/10 car is about 0.45 m long
START_ZONE = 0.5        # m, from the start point to the nearest obstacle
# Two start positions: cars of the largest size the rules allow must not touch
START_GAP = 0.05        # m, kept between them, along and across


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


def in_polygon(x, y, points):
    """Tell whether a point is inside a polygon: count the edges a ray to +x crosses."""
    crossings = 0
    for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            crossings += 1
    return crossings % 2 == 1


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


def check_radii(track):
    """Return the problems of the corners of a walls track: tighter than the rules."""
    return [f'wall {number} corner {corner}: radius {radius} m, the rules ask '
            f'for at least {MIN_INNER_RADIUS} m'
            for number, wall in enumerate(track['walls'], start=1)
            for corner, (_, _, radius) in enumerate(wall.get('corners', []), start=1)
            if radius < MIN_INNER_RADIUS]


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


def check_start(track, pieces):
    """Return the problems of the start positions: off the track, near a wall, too close."""
    if 'start' in track:
        return ['start: now start_positions, a list from the front of the grid']
    if 'walls' in track and not track.get('start_positions'):
        return ['start_positions: a track of walls has no centre line, give them']
    problems = []
    poses = start_poses(track)
    for number, (x, y, yaw) in enumerate(poses):
        name = f'start position {number} ({x}, {y})'
        if not inside(x, y, track, pieces):
            problems.append(f'{name}: outside the track')
            continue
        nearest = min(nearest_walls(x, y, track, pieces).values())
        if nearest < START_CLEARANCE:
            problems.append(f'{name}: {nearest:.3f} m from a wall, '
                            f'the car needs at least {START_CLEARANCE} m')
        elif not all(inside(cx, cy, track, pieces) for cx, cy in car_corners(x, y, yaw)):
            problems.append(f'{name}: a car there would touch a wall')
        fx, fy = forward(yaw)
        ex, ey = left(yaw)
        for other, (ox, oy, _) in enumerate(poses[:number]):
            along = abs((ox - x) * fx + (oy - y) * fy)  # the grid faces one way
            across = abs((ox - x) * ex + (oy - y) * ey)
            if (along < CAR_FRONT + CAR_REAR + START_GAP
                    and across < 2 * CAR_HALF_WIDTH + START_GAP):
                problems.append(f'{name}: its car would touch that of position {other}')
    return problems


def check_obstacles(track, pieces):
    """Return the problems of the obstacles: malformed, off the track, or on a start position."""
    problems = []
    starts = [(x, y) for x, y, _ in start_poses(track)]
    for number, obstacle in enumerate(track.get('obstacles', []), start=1):
        try:
            outline = obstacle_outline(obstacle)
        except ValueError as error:
            problems.append(f'obstacle {number}: {error}')
            continue
        if not all(inside(x, y, track, pieces) for x, y in outline):
            problems.append(f'obstacle {number}: not entirely on the track '
                            '(through a wall, or outside)')
        near = min(hypot(x - sx, y - sy) for x, y in outline for sx, sy in starts)
        if near < START_ZONE:
            problems.append(f'obstacle {number}: {near:.3f} m from a start position, '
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
