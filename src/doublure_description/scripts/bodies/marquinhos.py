"""
Relampago Marquinhos: a red race car with eyes and a smile. A parody, not a real car.

Number 21, for the PIE 21 team. The LiDAR is sunk in the hood, below its eyes.
"""

from math import cos, pi, sin

from mesh import Mesh, SKIN, triangulate
import parts

# Red, green, blue; chosen to look right once lit in Gazebo.
COLOURS = {
    'paint': (0.80, 0.02, 0.02),
    'trim': (0.04, 0.04, 0.045),
    'glass': (0.10, 0.12, 0.15),
    'white': (0.92, 0.92, 0.90),
    'iris': (0.05, 0.35, 0.75),
    'yellow': (1.0, 0.75, 0.02),
    'orange': (0.95, 0.30, 0.0),
    'tail': (0.9, 0.35, 0.05),
    'rim': (0.95, 0.72, 0.10),
    'rim_dark': (0.25, 0.18, 0.04),
}

# Drawings: closed outlines, counter-clockwise, in a frame u (to the right), v (up).
TWO = [(0, 0), (.62, 0), (.62, .2), (.28, .2), (.62, .55), (.62, .85), (.47, 1), (.13, 1),
       (0, .86), (0, .66), (.2, .66), (.2, .8), (.42, .8), (.42, .63), (0, .2)]
ONE = [(.15, 0), (.37, 0), (.37, 1), (.2, 1), (0, .82), (0, .6), (.15, .7)]
BOLT = [(0, .16), (.60, .40), (.56, .10), (1, .86), (.42, .66), (.48, .96)]
FLAME = [(0, -.5), (.55, -.62), (.30, -.36), (1, -.30), (.42, -.12), (.80, .06), (.36, .14),
         (.95, .36), (.30, .38), (.50, .62), (0, .5)]


def ellipse(u, v, a, b, steps=24):
    """Return the outline of an ellipse."""
    return [(u + a * cos(2 * pi * i / steps), v + b * sin(2 * pi * i / steps))
            for i in range(steps)]


def sticker(mesh, outline, place, out, layer=0):
    """Glue a flat drawing on a surface; place(u, v) gives its points, out points away."""
    for triangle in triangulate(outline):
        mesh.plate([tuple(p + layer * SKIN * o for p, o in zip(place(*outline[k]), out))
                    for k in triangle], out)


def number(mesh, place, out):
    """Glue the number 21, 1 high and 1.1 wide, leaning, with a dark shadow."""
    for layer, colour, shift in ((2, 'trim', 0.06), (3, 'yellow', 0.0)):
        for digit, start in ((TWO, 0.0), (ONE, 0.72)):
            sticker(mesh[colour], [(u + start + 0.15 * v + shift, v - shift) for u, v in digit],
                    place, out, layer)


def body(car):
    """Return the meshes of the body, by colour."""
    size = car['body']
    roof, screen, wide = size['height'], size['cabin_front'], size['width'] / 2
    mesh = {name: Mesh() for name in ('paint', 'trim', 'glass', 'white', 'iris', 'yellow',
                                      'orange', 'tail')}
    paint, trim, white = mesh['paint'], mesh['trim'], mesh['white']
    at = parts.lower_body(car, paint, trim, nose_drop=0.020)
    rear, nose, front, side = at.rear, at.nose, at.front, at.side
    low, sill, hood, nose_top = at.low, at.sill, at.hood, at.nose_top

    # The cabin: round shoulders, and a back that falls slowly to the tail.
    shoulder = hood + 0.80 * (roof - hood)
    lean = 0.055  # how far back the top of the windscreen is
    levels = []
    for z, back, ahead, half in (
            (hood - 0.002, rear + 0.030, screen, side(hood) - 0.004),
            (shoulder, rear + 0.105, screen - 0.80 * lean, side(hood) - 0.017),
            (roof, rear + 0.145, screen - lean - 0.006, side(hood) - 0.032)):
        levels.append([(back, -half, z), (ahead, -half, z), (ahead, half, z), (back, half, z)])
    for lower, upper in zip(levels, levels[1:]):
        paint.solid(lower, upper)
    bottom, top = levels[0], levels[1]

    # The windscreen is its eyes; u goes from -1 to 1 across it, v from 0 to 1 up.
    def eyes(u, v):
        half = bottom[2][1] + v * (top[2][1] - bottom[2][1])
        x = bottom[1][0] + v * (top[1][0] - bottom[1][0])
        return x, u * half, bottom[1][2] + v * (top[1][2] - bottom[1][2])

    out = (0.75, 0, 0.66)
    sticker(white, [(-.90, .10), (.90, .10), (.92, .60), (.80, .90), (.45, .97), (.10, .78),
                    (-.10, .78), (-.45, .97), (-.80, .90), (-.92, .60)], eyes, out)
    for s in (-1, 1):
        sticker(mesh['iris'], ellipse(s * 0.42, 0.56, 0.19, 0.31), eyes, out, 1)
        sticker(trim, ellipse(s * 0.41, 0.56, 0.10, 0.17), eyes, out, 2)
        sticker(white, ellipse(s * 0.41 + 0.07, 0.68, 0.035, 0.06, 12), eyes, out, 3)

    # The side windows and the back one.
    for s in (-1, 1):
        i, j = (0, 1) if s < 0 else (3, 2)  # back and front corners

        def window(u, v, i=i, j=j):
            a = [p + u * (q - p) for p, q in zip(bottom[i], bottom[j])]
            b = [p + u * (q - p) for p, q in zip(top[i], top[j])]
            return tuple(p + v * (q - p) for p, q in zip(a, b))

        for pane in ([(.60, .14), (.93, .14), (.92, .88), (.60, .88)],
                     [(.28, .14), (.56, .14), (.56, .88), (.16, .88)]):
            sticker(mesh['glass'], pane, window, (0, s, 0))

    def hatch(u, v):
        half = bottom[2][1] + v * (top[2][1] - bottom[2][1])
        return (bottom[0][0] + v * (top[0][0] - bottom[0][0]), u * half,
                bottom[0][2] + v * (top[0][2] - bottom[0][2]))

    for u in (-.66, -.22, .22, .66):  # white stripes
        sticker(white, [(u - .14, .06), (u + .14, .06), (u + .14, .96), (u - .14, .96)],
                hatch, (-0.55, 0, 0.83))

    # The roof: the number, read from behind.
    middle, tall = (levels[2][0][0] + levels[2][1][0]) / 2 - 0.010, 0.048
    number(mesh, lambda u, v: (middle + tall * (v - .5), tall * (.58 - u), roof), (0, 0, 1))

    # The sides: a bolt, and the number on top of it.
    start, end = 0.048, car['wheelbase'] - 0.048  # between the arches
    for s in (-1, 1):
        def door(u, v, s=s):  # u from the left to the right of who looks at it
            x = (start + end) / 2 - s * (u - .5) * (end - start)
            z = sill + 0.006 + v * (hood - sill - 0.010)
            return x, s * side(z), z

        out = (0, s, 0)
        # The bolt starts at the front wheel: on the left side, that is on the left.
        for layer, colour, grow in ((0, 'orange', 1.16), (1, 'yellow', 1.0)):
            bolt = [(.5 + grow * (u - .5), .5 + grow * (v - .53)) for u, v in BOLT]
            if s < 0:
                bolt = [(1 - u, v) for u, v in reversed(bolt)]
            sticker(mesh[colour], bolt, door, out, layer)
        ratio = (hood - sill - 0.010) / (end - start)
        number(mesh, lambda u, v, d=door: d(.5 + (u - .62) * .74 * ratio, .12 + v * .74), out)

    # The hood: flames, from the nose back to the LiDAR.
    slope = (hood - nose_top) / (nose - 0.006 - screen)

    def bonnet(u, v):
        x = nose - 0.008 - u * 0.095
        return x, v * 2 * (side(hood) - 0.006), nose_top + slope * (nose - 0.006 - x)

    for layer, colour, length, width in ((0, 'orange', 1.0, .78), (1, 'yellow', .72, .62)):
        # seen from above, u goes backwards: mirror the outline to keep it counter-clockwise
        sticker(mesh[colour], [(length * u, width * v) for u, v in FLAME], bonnet, (0, 0, 1),
                layer)

    # The face: head lamps and a smile.
    def face(u, v):
        return nose, u, v

    w = side(nose_top) - 0.002
    for s in (-1, 1):
        sticker(white, ellipse(s * (w - 0.016), nose_top - 0.013, 0.013, 0.006), face, (1, 0, 0))
    smile = [(u / 10 * 0.058, 0.018 + 0.014 * (u / 10) ** 2) for u in range(-10, 11)]
    lips = [(u / 10 * 0.058, 0.034 + 0.004 * (u / 10) ** 2) for u in range(10, -11, -1)]
    sticker(trim, smile + lips, face, (1, 0, 0))
    teeth = [(u / 10 * 0.049, 0.0255 + 0.0075 * (u / 10) ** 2) for u in range(-10, 11)]
    gums = [(u / 10 * 0.049, 0.0325 + 0.003 * (u / 10) ** 2) for u in range(10, -11, -1)]
    sticker(white, teeth + gums, face, (1, 0, 0), 1)
    trim.box((nose - 0.025, front), (-w - 0.004, w + 0.004), (low, low + 0.006))

    # The sides of the floor, with two exhausts behind the front wheels.
    for s in (-1, 1):
        edges = sorted((s * (side(sill) - 0.004), s * (side(sill) + 0.0015)))
        trim.box((start, end), edges, (low, sill + 0.004))
        for x in (0.075, 0.095):
            ring = ellipse(x, sill + 0.004, 0.007, 0.005, 12)
            trim.solid([(a, s * (side(sill) - 0.004), b) for a, b in ring],
                       [(a - 0.004, s * (side(sill) + 0.006), b) for a, b in ring])

    # The back: round lamps, bumper, and a high wing.
    def tail(u, v):
        return rear, u, v

    w = side(hood) - 0.002
    for s in (-1, 1):
        sticker(trim, ellipse(s * (w - 0.022), hood - 0.018, 0.020, 0.009), tail, (-1, 0, 0))
        for shift in (-0.008, 0.008):
            sticker(mesh['tail'], ellipse(s * (w - 0.022) + shift, hood - 0.018, 0.007, 0.007),
                    tail, (-1, 0, 0), 1)
    trim.box((rear - 0.002, rear + 0.020), (-w - 0.004, w + 0.004), (low, sill + 0.016))
    wing = roof - 0.016
    paint.solid([(rear - 0.001, -wide, wing + 0.006), (rear + 0.040, -wide, wing - 0.002),
                 (rear + 0.040, wide, wing - 0.002), (rear - 0.001, wide, wing + 0.006)],
                [(rear - 0.001, -wide, wing + 0.011), (rear + 0.040, -wide, wing + 0.003),
                 (rear + 0.040, wide, wing + 0.003), (rear - 0.001, wide, wing + 0.011)])
    for s in (-1, 1):
        edges = sorted((s * (wide - 0.003), s * wide))
        paint.box((rear - 0.001, rear + 0.042), edges, (wing - 0.008, wing + 0.020))
        edges = sorted((s * 0.040, s * 0.045))
        trim.box((rear + 0.010, rear + 0.028), edges, (hood - 0.004, wing + 0.002))
    return mesh


def rim(car):
    """Return the meshes of a rim: gold, with a white ring on the tyre."""
    mesh = parts.rim(car)
    mesh['white'] = Mesh()
    radius, half = car['wheels']['radius'], car['wheels']['width'] / 2 + 0.0005
    angles = [2 * pi * i / 32 for i in range(33)]
    for s in (-1, 1):
        for a, b in zip(angles, angles[1:]):
            mesh['white'].plate([(r * radius * cos(t), s * half, r * radius * sin(t))
                                 for r, t in ((.78, a), (.88, a), (.88, b), (.78, b))], (0, s, 0))
    return mesh
