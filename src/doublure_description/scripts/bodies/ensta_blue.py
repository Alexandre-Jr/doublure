"""
The blue car of ENSTA: a light blue hatchback with two dark stripes, after photos, by eye.

Its windscreen and hood are cut open around the LiDAR, and black tape holds its
front corners. The back is not on the photos: it is invented.
"""

from math import cos, pi, sin

from mesh import Mesh, SKIN
from parts import lower_body, rim  # noqa: F401 (rim is part of this look)

# Red, green, blue; chosen to look right once lit in Gazebo.
COLOURS = {
    'paint': (0.22, 0.62, 0.85),
    'stripe': (0.02, 0.17, 0.52),
    'trim': (0.03, 0.03, 0.035),
    'glass': (0.20, 0.22, 0.22),
    'tail': (0.6, 0.03, 0.03),
    'rim': (0.35, 0.35, 0.37),
    'rim_dark': (0.08, 0.08, 0.09),
}

STRIPES = ((-0.036, -0.009), (0.009, 0.036))  # m, from side to side of the car
OPENING = 0.046  # m, radius of the hole around the LiDAR


def between(a, b, t):
    """Return the point at a fraction t of the way from a to b."""
    return tuple(p + t * (q - p) for p, q in zip(a, b))


def body(car):
    """Return the meshes of the body, by colour."""
    size, lidar = car['body'], car['lidar']
    roof, screen, wide = size['height'], size['cabin_front'], size['width'] / 2
    mesh = {name: Mesh() for name in ('paint', 'stripe', 'trim', 'glass', 'tail')}
    paint, stripe, trim, glass = mesh['paint'], mesh['stripe'], mesh['trim'], mesh['glass']
    at = lower_body(car, paint, trim, nose_drop=0.010)
    rear, nose, front, side = at.rear, at.nose, at.front, at.side
    low, sill, hood, nose_top = at.low, at.sill, at.hood, at.nose_top

    # The cabin: a long roof, then a hatch down to the back.
    half_low, half_top = side(hood) - 0.003, side(hood) - 0.020
    back, back_top, front_top = rear + 0.016, rear + 0.085, screen - 0.075

    low_ring = [(back, -half_low, hood - 0.002), (screen, -half_low, hood - 0.002),
                (screen, half_low, hood - 0.002), (back, half_low, hood - 0.002)]
    top_ring = [(back_top, -half_top, roof), (front_top, -half_top, roof),
                (front_top, half_top, roof), (back_top, half_top, roof)]
    paint.solid(low_ring, top_ring)

    def windscreen(y, t, lift=0):
        """Return a point of the windscreen: y, and the fraction t of the way up."""
        x, _, z = between((screen, 0, hood), (front_top, 0, roof), t)
        return x + lift * SKIN, y, z + lift * SKIN

    def hatch(y, t):
        x, _, z = between((back, 0, hood), (back_top, 0, roof), t)
        return x, y, z

    def flank(s, x, t):
        """Return a point of the side s (-1 right, 1 left) of the cabin."""
        return x, s * (half_low + t * (half_top - half_low)), hood + t * (roof - hood)

    def post(x0, x1, t):
        """Return the x at a height t of a line that leans from x0 (low) to x1 (top)."""
        return x0 + t * (x1 - x0)

    # The windows: a door, a rear door and a triangle on each side.
    a, b = 0.12, 0.86  # their bottom and their top
    edge = half_low - 0.008
    glass.plate([windscreen(-edge, 0.06), windscreen(edge, 0.06),
                 windscreen(edge - 0.013, 0.92), windscreen(0.013 - edge, 0.92)], (1, 0, 1))
    glass.plate([hatch(-edge, 0.25), hatch(edge, 0.25),
                 hatch(edge - 0.012, 0.92), hatch(0.012 - edge, 0.92)], (-1, 0, 1))
    middle = (back_top + front_top) / 2 + 0.010
    for s in (-1, 1):
        out = (0, s, 0)
        glass.plate([flank(s, middle + 0.004, a), flank(s, post(screen, front_top, a) - 0.016, a),
                     flank(s, post(screen, front_top, b) - 0.010, b),
                     flank(s, middle + 0.004, b)], out)
        glass.plate([flank(s, back_top - 0.002, a), flank(s, middle - 0.004, a),
                     flank(s, middle - 0.004, b), flank(s, back_top + 0.010, b)], out)
        glass.plate([flank(s, back + 0.040, a), flank(s, back_top - 0.010, a),
                     flank(s, back_top + 0.002, b - 0.04)], out)

    # The hole around the LiDAR: an arch in the windscreen, half a disc in the hood.
    arch = [(OPENING * cos(pi * i / 16), sin(pi * i / 16)) for i in range(17)]
    trim.plate([windscreen(y, 0.02 + 0.62 * h, 2) for y, h in arch], (1, 0, 1))
    ahead = lidar['x'] + OPENING - screen  # how far it goes into the hood
    slope = (hood - nose_top) / (nose - 0.006 - screen)
    trim.plate([(screen + ahead * h, y, hood - slope * ahead * h + 2 * SKIN)
                for y, h in arch], (0, 0, 1))

    # The stripes: hood, nose, roof, hatch.
    start = screen + ahead * 0.6
    for y0, y1 in STRIPES:
        stripe.plate([(start, y0, hood - slope * (start - screen)), (nose - 0.006, y0, nose_top),
                      (nose - 0.006, y1, nose_top), (start, y1, hood - slope * (start - screen))],
                     (0, 0, 1))
        stripe.box((nose - 0.002, nose + 0.0012), (y0, y1), (low + 0.016, nose_top - 0.004))
        stripe.plate([(back_top, y0, roof), (front_top, y0, roof),
                      (front_top, y1, roof), (back_top, y1, roof)], (0, 0, 1))
        stripe.plate([hatch(y0, 0.02), hatch(y0, 0.25), hatch(y1, 0.25), hatch(y1, 0.02)],
                     (-1, 0, 1))

    # The front: slots of the grille, black lip, and tape around the corners.
    w = side(nose_top) - 0.002
    for z in (0.030, 0.036, 0.042):
        trim.box((nose - 0.002, nose + 0.0016), (-w + 0.022, w - 0.022), (z, z + 0.0015))
    trim.box((nose - 0.020, front), (-w - 0.004, w + 0.004), (low, low + 0.013))
    for s in (-1, 1):
        edges = sorted((s * (w - 0.020), s * (side(sill) + 0.002)))
        trim.box((nose - 0.026, nose + 0.003), edges, (low, nose_top - 0.012))
    trim.box((nose - 0.002, nose + 0.0022), (0.028, w - 0.010),  # on the left only
             (nose_top - 0.026, nose_top - 0.020))

    # The sides: a black skirt between the wheels, a dark blue strip above it.
    skirt = car['wheels']['radius'] + 0.022, car['wheelbase'] - car['wheels']['radius'] - 0.022
    for s in (-1, 1):
        for colour, z0, z1 in ((trim, sill - 0.004, sill + 0.010),
                               (stripe, sill + 0.010, sill + 0.021)):
            edges = sorted((s * (side(z0) - 0.004), s * (side(z0) + 0.0012)))
            colour.box(skirt, edges, (z0, z1))

    # The back [invented]: lamps and bumper.
    for s in (-1, 1):
        edges = sorted((s * 0.042, s * (side(hood) - 0.004)))
        mesh['tail'].box((rear - 0.0006, rear + 0.002), edges, (hood - 0.024, hood - 0.011))
    trim.box((rear - 0.002, rear + 0.02), (-w - 0.004, w + 0.004), (sill, sill + 0.020))

    # The two posts of the chassis that come out of the roof, and the mirrors.
    for s in (-1, 1):
        x, y = back_top + 0.012, s * 0.027
        trim.box((x - 0.0025, x + 0.0025), (y - 0.0025, y + 0.0025), (roof - 0.002, roof + 0.018))
        edges = sorted((s * (side(hood) - 0.006), s * wide))
        paint.box((screen - 0.034, screen - 0.022), edges, (hood + 0.003, hood + 0.016))
    return mesh
