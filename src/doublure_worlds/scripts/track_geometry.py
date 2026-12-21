"""
The geometry of a track: from its track file to pieces of wall.

A track file gives either the centre line of the track (segments, or corners)
and its width, or the walls themselves (walls). Either way, the walls end up
as a list of pieces: (colour, x, y, yaw, length, paint), where paint is the
side of the piece that is painted: +1 on its left, -1 on its right.
"""

from math import atan2, ceil, cos, degrees, hypot, pi, radians, sin, tan

# Largest angle of one wall piece in a turn. The physics pays for every piece;
# at 10 degrees, a wall of 0.5 m radius is still within 2 mm of a true arc.
ARC_STEP = radians(10)
FACE_MARGIN = 0.05     # m, left out at the ends of a piece, see wall_faces
OUTLINE_STEP = 0.02    # m, between the points of an obstacle outline
# The largest car the CoVAPSy rules allow (0.48 x 0.19 m), from its rear axle
CAR_FRONT, CAR_REAR, CAR_HALF_WIDTH = 0.36, 0.12, 0.095  # m
# The mark of a start position: a short white line across, just ahead of the car
SLOT_AHEAD, SLOT_LENGTH, SLOT_WIDTH = 0.40, 0.25, 0.02  # m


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
    return walk(track.get('origin', (0.0, 0.0, 0.0)), track['segments'], lines,
                track['wall']['thickness'])


def walk(origin, segments, lines, thickness):
    """
    Walk a path of segments; return the wall pieces along it and the end pose.

    lines: the walls to build along the path, each one as its colour, its
    offset b to the left of the path, and its painted side.
    thickness: of the walls. In a turn, the painted faces of the pieces meet on
    the true arc, so the first one continues the straight: a step of 2 mm there
    is enough to stop a car that scrapes the wall. The pieces are long enough to
    meet on the outer face of the turn too: no gaps, they overlap in the wall.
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
                to_paint = -s * paint * thickness / 2  # from the middle of the wall, outwards
                r = (r + to_paint) * cos(step / 2) - to_paint
                length = 2 * (r + thickness / 2) * tan(abs(step) / 2)
                for i in range(n):
                    phi = yaw + (i + 0.5) * step
                    px, py = left(phi)
                    px, py = cx - s * r * px, cy - s * r * py
                    pieces.append((colour, px, py, phi, length, paint))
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
        if wrong:
            continue
        # The inside of a polygon is on the left when its corners go
        # counter-clockwise, that is when its signed area is positive.
        xs, ys = [c[0] for c in wall['corners']], [c[1] for c in wall['corners']]
        area = sum(xs[i - 1] * ys[i] - xs[i] * ys[i - 1] for i in range(len(xs))) / 2
        inside_on_left = 1 if area > 0 else -1
        paint = inside_on_left if wall['paint'] == 'inside' else -inside_on_left
        wall_pieces_, _ = walk(origin, segments, [(wall['colour'], 0.0, paint)],
                               track['wall']['thickness'])
        pieces += wall_pieces_
        outlines.append(([(p[1], p[2]) for p in wall_pieces_], wall['paint']))
    track['outlines'] = outlines
    return pieces, problems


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


def wall_faces(pieces, thickness):
    """
    Return the painted faces of the red wall and of the green one, for the referee.

    Each one as a closed polygon, its points in the order of the path. A little
    before the ends of each piece: in a turn, the pieces overlap there.
    """
    faces = {'red': [], 'green': []}
    for colour, px, py, yaw, length, paint in pieces:
        fx, fy = forward(yaw)
        ex, ey = left(yaw)
        b = paint * thickness / 2
        reach = length / 2 - FACE_MARGIN
        for a in (-reach, reach) if reach > 0.001 else (0,):  # a short piece: its middle
            faces[colour].append([round(px + a * fx + b * ex, 4), round(py + a * fy + b * ey, 4)])
    return [faces['red'], faces['green']]


def start_poses(track):
    """
    Return the start positions, from the front of the grid: x, y in metres, yaw in radians.

    The start_positions field of the track file, yaw in degrees; without it, one
    position at the start of the centre line. sim.launch.py reads the same field.
    """
    positions = track.get('start_positions') or [{}]
    return [(start.get('x', 0.0), start.get('y', 0.0), radians(start.get('yaw', 0.0)))
            for start in positions]


def car_corners(x, y, yaw):
    """Return the corners of the largest car the rules allow, its rear axle at (x, y)."""
    fx, fy = forward(yaw)
    ex, ey = left(yaw)
    return [(x + a * fx + b * ex, y + a * fy + b * ey)
            for a in (-CAR_REAR, CAR_FRONT) for b in (-CAR_HALF_WIDTH, CAR_HALF_WIDTH)]


def slot_boxes(track):
    """
    Return the mark of each start position as its centre, yaw, length and width.

    A short line across the track, just ahead of the car, as on a starting grid.
    """
    boxes = []
    for x, y, yaw in start_poses(track) if track.get('start_positions') else []:
        fx, fy = forward(yaw)
        boxes.append((x + SLOT_AHEAD * fx, y + SLOT_AHEAD * fy, yaw + pi / 2, SLOT_LENGTH,
                      SLOT_WIDTH))
    return boxes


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


def marking_boxes(track):
    """Return each marking as its centre, yaw, length and width, in metres and radians."""
    boxes = []
    for marking in track.get('markings', []):
        (x0, y0), (x1, y1) = marking['line']['from'], marking['line']['to']
        yaw = atan2(y1 - y0, x1 - x0)
        boxes.append(((x0 + x1) / 2, (y0 + y1) / 2, yaw, hypot(x1 - x0, y1 - y0),
                      marking['line']['width']))
    return boxes
