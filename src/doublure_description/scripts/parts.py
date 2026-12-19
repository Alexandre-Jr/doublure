"""Parts that the bodies of several cars share: what surrounds the wheels, and the rims."""

from math import cos, pi, sin
from types import SimpleNamespace

from mesh import arc, Mesh

ARCH_GAP = 0.007    # m, between a wheel and its arch
FLARE = 0.010       # m, width of the rim around an arch
SIDE = 0.010        # m, from the widest point (flares, mirrors) to the doors
LEAN = 0.10         # how much the sides lean inwards going up


def lower_body(car, paint, trim, nose_drop):
    """
    Draw the body up to the hood, with its wheel arches, from the sizes of the car file.

    paint, trim: the meshes of the body and of its dark inside. nose_drop: how much
    lower the hood is at the nose (m). Return the places where a body puts its details:
    rear, nose and front (x), low, sill, hood and nose_top (z), and side(z), half the
    width of the doors at a height.
    """
    size, wheels = car['body'], car['wheels']
    rear = -size['rear_overhang']
    front = rear + size['length']
    rear += 0.002  # the ultrasonic sensor is the rearmost part
    low = size['ground_clearance']
    hood = size['hood_height']
    screen = size['cabin_front']  # where the windscreen meets the hood
    wide = size['width'] / 2
    axles = (0.0, car['wheelbase'])
    hub = wheels['radius']
    arch = hub + ARCH_GAP
    sill = low + 0.006

    def side(z):
        """Half width of the doors at a height: they lean inwards."""
        return wide - SIDE - LEAN * (z - sill)

    # The lower body: a side view with its two wheel arches, as wide as the doors.
    nose = front - 0.004
    nose_top = hood - nose_drop

    def hood_at(x):
        """Height of the hood: level to the windscreen, then down to the nose."""
        end = nose - 0.006
        return hood - (hood - nose_top) * max(0.0, (x - screen) / (end - screen))

    # Big wheels, or wheels near an end, cut a smaller arch: it stays in the body.
    profile = [(rear + 0.004, sill + 0.006), (rear + 0.012, sill)]
    for x in axles:
        profile += [(a, min(b, hood_at(a) - 0.005)) for a, b in arc(x, hub, arch, 210, -30)
                    if b > sill and profile[-1][0] < a < nose - 0.001]
    if profile[-1][0] < nose - 0.012:
        profile.append((nose - 0.012, sill))
    profile += [(nose, sill + 0.008), (nose, nose_top - 0.004),
                (nose - 0.006, nose_top), (screen, hood), (rear + 0.008, hood),
                (rear, hood - 0.008), (rear, sill + 0.02)]
    paint.extrude(profile, lambda z: -side(z), side)
    # Dark inside, so that nobody sees through the arches.
    trim.box((rear + 0.012, nose - 0.012), (-0.050, 0.050),
             (low, min(hood - 0.015, nose_top - 0.002)))

    # The flares around the arches, as wide as the car is allowed to be.
    for x, track in zip(axles, (wheels['track_rear'], wheels['track_front'])):
        ring = arc(x, hub, arch + FLARE, -22, 202) + arc(x, hub, arch, 202, -22)
        inner = wide - SIDE - 0.012
        if hub + arch > hood_at(x):  # wheels higher than the hood: cover them whole
            inner = min(inner, track / 2 - wheels['width'] / 2 - 0.004)
        for s in (-1, 1):
            edges = sorted((s * inner, s * wide))
            paint.extrude(ring, lambda z, e=edges: e[0], lambda z, e=edges: e[1])
    return SimpleNamespace(rear=rear, nose=nose, front=front, low=low, sill=sill, hood=hood,
                           nose_top=nose_top, side=side)


def rim(car):
    """Return the meshes of a rim, by colour; y is the axle of the wheel."""
    radius, half = car['wheels']['radius'], car['wheels']['width'] / 2
    mesh = {'rim': Mesh(), 'rim_dark': Mesh()}

    def disc(colour, r, y):
        circle = [(r * cos(2 * pi * i / 32), r * sin(2 * pi * i / 32)) for i in range(32)]
        mesh[colour].solid([(x, -y, z) for x, z in circle], [(x, y, z) for x, z in circle])

    disc('rim_dark', 0.70 * radius, half + 0.0004)
    disc('rim', 0.18 * radius, half + 0.0016)
    for i in range(5):  # spokes, wider at the hub
        a = 2 * pi * i / 5
        shape = [(0.1, -0.16), (0.69, -0.10), (0.69, 0.10), (0.1, 0.16)]
        spoke = [(radius * (p * cos(a) - q * sin(a)), radius * (p * sin(a) + q * cos(a)))
                 for p, q in shape]
        mesh['rim'].solid([(x, -half - 0.0012, z) for x, z in spoke],
                          [(x, half + 0.0012, z) for x, z in spoke])
    return mesh
