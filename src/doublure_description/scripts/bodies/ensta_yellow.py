"""The yellow car of ENSTA: a square coupe of the 1980s, after photos, by eye."""

from math import cos, pi, sin

from mesh import Mesh, part_of, SKIN
from parts import lower_body, rim  # noqa: F401 (rim is part of this look)

# Red, green, blue; chosen to look right once lit in Gazebo.
COLOURS = {
    'paint': (1.0, 0.70, 0.0),
    'trim': (0.05, 0.05, 0.06),
    'glass': (0.12, 0.16, 0.20),
    'lamp': (0.85, 0.85, 0.80),
    'tail': (0.6, 0.03, 0.03),
    'green': (0.0, 0.35, 0.15),
    'blue': (0.0, 0.10, 0.40),
    'rim': (0.75, 0.75, 0.78),
    'rim_dark': (0.15, 0.15, 0.16),
}


def body(car):
    """Return the meshes of the body, by colour."""
    size, camera = car['body'], car['camera']
    roof, screen, wide = size['height'], size['cabin_front'], size['width'] / 2
    mesh = {name: Mesh() for name in ('paint', 'trim', 'glass', 'lamp', 'tail', 'green', 'blue')}
    paint, trim, glass = mesh['paint'], mesh['trim'], mesh['glass']
    at = lower_body(car, paint, trim, nose_drop=0.013)
    rear, nose, front, side = at.rear, at.nose, at.front, at.side
    low, sill, hood, nose_top = at.low, at.sill, at.hood, at.nose_top

    # The cabin: narrower and shorter at the roof.
    base = [(rear + 0.014, hood), (screen, hood)]
    top = [(rear + 0.068, roof), (screen - 0.058, roof)]
    b, t = side(hood) - 0.003, side(hood) - 0.019
    low_ring = [(base[0][0], -b, hood - 0.002), (base[1][0], -b, hood - 0.002),
                (base[1][0], b, hood - 0.002), (base[0][0], b, hood - 0.002)]
    top_ring = [(top[0][0], -t, roof), (top[1][0], -t, roof),
                (top[1][0], t, roof), (top[0][0], t, roof)]
    paint.solid(low_ring, top_ring)
    faces = {'right': ((0, 1), (0, -1, 0)), 'front': ((1, 2), (1, 0, 0)),
             'left': ((2, 3), (0, 1, 0)), 'back': ((3, 0), (-1, 0, 0))}
    for name, ((i, j), out) in faces.items():
        face = [low_ring[i], low_ring[j], top_ring[j], top_ring[i]]
        if name in ('front', 'back'):
            glass.plate(part_of(face, (0.05, 0.95), (0.10, 0.92)), out)
        else:  # two side windows, the pillar between them
            for u in ((0.10, 0.44), (0.48, 0.90)):
                glass.plate(part_of(face, u, (0.16, 0.88)), out)

    # The roof: the flag of Brazil, and the support of the camera.
    middle = (top[0][0] + top[1][0]) / 2 - 0.012
    for colour, shape, up in (
            ('green', [(-0.024, -0.034), (0.024, -0.034), (0.024, 0.034), (-0.024, 0.034)], 0),
            ('paint', [(-0.019, 0), (0, -0.028), (0.019, 0), (0, 0.028)], 1),
            ('blue', [(0.010 * cos(2 * pi * i / 24), 0.010 * sin(2 * pi * i / 24))
                      for i in range(24)], 2)):
        mesh[colour].plate([(middle + x, y, roof + up * SKIN) for x, y in shape], (0, 0, 1))
    # Support: an arm from the front of the roof, or a post if the camera is above it.
    start = top[1][0] - 0.012
    if camera['x'] - 0.009 < start:
        start = camera['x'] - 0.009
    trim.box((start, camera['x'] - 0.001), (camera['y'] - 0.008, camera['y'] + 0.008),
             sorted((roof - 0.002, camera['z'] - 0.011)))

    # The hood: two stripes.
    for y in (-0.024, 0.024):
        trim.plate([(x, y + w, z) for x, z, w in (
            (screen, hood, -0.006), (nose - 0.006, nose_top, -0.006),
            (nose - 0.006, nose_top, 0.006), (screen, hood, 0.006))], (0, 0, 1))

    # The front: grille, head lamps, black bumper with its openings.
    w = side(nose_top) - 0.002
    grille = (nose_top - 0.022, nose_top - 0.005)
    trim.box((nose - 0.002, nose + 0.0012), (-w, w), grille)
    for s in (-1, 1):
        edges = sorted((s * (w - 0.022), s * (w - 0.002)))
        mesh['lamp'].box((nose, nose + 0.002), edges, (grille[0] + 0.002, grille[1] - 0.002))
    trim.box((nose - 0.025, front), (-w - 0.003, w + 0.003), (low, grille[0] - 0.005))
    for i in range(-3, 4):
        mesh['lamp'].box((front - 0.001, front + 0.0004), (i * 0.021 - 0.008, i * 0.021 + 0.008),
                         (grille[0] - 0.014, grille[0] - 0.011))

    # The back: lamps, bumper, and a wing on two feet.
    w = side(hood) - 0.002
    for s in (-1, 1):
        edges = sorted((s * 0.030, s * w))
        mesh['tail'].box((rear - 0.0006, rear + 0.002), edges, (hood - 0.022, hood - 0.010))
    trim.box((rear - 0.002, rear + 0.02), (-w - 0.004, w + 0.004), (sill + 0.004, sill + 0.024))
    wing = roof - 0.018
    paint.solid([(rear, -w, wing), (rear + 0.034, -w, wing - 0.004),
                 (rear + 0.034, w, wing - 0.004), (rear, w, wing)],
                [(rear, -w, wing + 0.006), (rear + 0.034, -w, wing),
                 (rear + 0.034, w, wing), (rear, w, wing + 0.006)])
    for s in (-1, 1):
        edges = sorted((s * (w - 0.005), s * w))
        paint.box((rear + 0.004, rear + 0.030), edges, (hood - 0.004, wing))

    # The mirrors.
    for s in (-1, 1):
        edges = sorted((s * (side(hood) - 0.004), s * wide))
        paint.box((screen - 0.034, screen - 0.026), edges, (hood + 0.004, hood + 0.014))
    return mesh
