"""
A plain car of no team, for the other cars of a race.

Every length follows the sizes of the car file, so it fits any car. It is simple on
purpose, few triangles and few colours, to have many of them on a track.
"""

from mesh import Mesh, part_of
from parts import lower_body, rim  # noqa: F401 (rim is part of this look)

# Red, green, blue; chosen to look right once lit in Gazebo. Neither the red nor the
# green of the walls, which the robot looks for in its images.
COLOURS = {
    'paint': (0.75, 0.76, 0.78),
    'trim': (0.04, 0.04, 0.045),
    'glass': (0.10, 0.13, 0.16),
    'rim': (0.55, 0.55, 0.58),
    'rim_dark': (0.10, 0.10, 0.11),
}


def body(car):
    """Return the meshes of the body, by colour."""
    size, camera = car['body'], car['camera']
    roof, screen, wide = size['height'], size['cabin_front'], size['width'] / 2
    mesh = {name: Mesh() for name in ('paint', 'trim', 'glass')}
    paint, trim, glass = mesh['paint'], mesh['trim'], mesh['glass']
    at = lower_body(car, paint, trim, nose_drop=0.15 * size['hood_height'])
    rear, nose, front, side = at.rear, at.nose, at.front, at.side
    low, sill, hood, nose_top = at.low, at.sill, at.hood, at.nose_top

    # The cabin: it leans at both ends, as much as its length allows.
    back = rear + 0.012
    length, tall = screen - back, roof - hood
    b = side(hood) - 0.003
    t = b - 0.25 * tall
    low_ring = [(back, -b, hood - 0.002), (screen, -b, hood - 0.002),
                (screen, b, hood - 0.002), (back, b, hood - 0.002)]
    back_top, front_top = back + 0.28 * length, screen - 0.24 * length
    top_ring = [(back_top, -t, roof), (front_top, -t, roof),
                (front_top, t, roof), (back_top, t, roof)]
    paint.solid(low_ring, top_ring)

    # Its windows: one on each face.
    for i, out in enumerate(((0, -1, 0), (1, 0, 0), (0, 1, 0), (-1, 0, 0))):
        j = (i + 1) % 4
        face = [low_ring[i], low_ring[j], top_ring[j], top_ring[i]]
        glass.plate(part_of(face, (0.07, 0.93), (0.14, 0.88)), out)

    # The support of the camera, from the roof.
    start = min(front_top - 0.012, camera['x'] - 0.009)
    trim.box((start, camera['x'] - 0.001), (camera['y'] - 0.008, camera['y'] + 0.008),
             sorted((roof - 0.002, camera['z'] - 0.011)))

    # The bumpers, a grille and a dark strip at the back, to tell the front from the back.
    w = side(nose_top) - 0.002
    middle = (low + nose_top) / 2
    trim.box((nose - 0.020, front), (-w - 0.003, w + 0.003), (low, middle - 0.006))
    trim.box((nose - 0.002, nose + 0.0012), (-0.6 * w, 0.6 * w),
             (middle + 0.004, nose_top - 0.008))
    trim.box((rear - 0.002, rear + 0.020), (-w - 0.003, w + 0.003), (sill, middle - 0.006))
    trim.box((rear - 0.001, rear + 0.002), (-w + 0.004, w - 0.004), (hood - 0.024, hood - 0.012))

    # The mirrors, as wide as the car.
    for s in (-1, 1):
        edges = sorted((s * (side(hood) - 0.004), s * wide))
        trim.box((screen - 0.034, screen - 0.024), edges, (hood + 0.003, hood + 0.013))
    return mesh
