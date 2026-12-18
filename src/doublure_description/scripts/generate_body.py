"""
Generate the look of a car from its car file: its body and its rims, as meshes.

Only what is seen (by people, the camera and the LiDAR): masses and collisions
stay in the URDF. A square coupe of the 1980s, after photos of the yellow car
of ENSTA. The sizes come from the car file; the rest is style, chosen by eye.
Frame: that of the car, x forward, z up, origin under the rear axle.
"""

import argparse
from math import cos, pi, radians, sin
import os

import yaml

ARCH_GAP = 0.007    # m, between a wheel and its arch
FLARE = 0.010       # m, width of the rim around an arch
SIDE = 0.010        # m, from the widest point (flares, mirrors) to the doors
LEAN = 0.10         # how much the sides lean inwards going up
SKIN = 0.0006       # m, thickness of what is painted or glued on the body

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

COLLADA = """<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><unit meter="1" name="meter"/><up_axis>Z_UP</up_axis></asset>
<library_effects>
{effects}
</library_effects>
<library_materials>
{materials}
</library_materials>
<library_geometries>
{geometries}
</library_geometries>
<library_visual_scenes><visual_scene id="scene">
{nodes}
</visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""
EFFECT = """<effect id="{name}-effect"><profile_COMMON><technique sid="common"><lambert>
<ambient><color>{colour}</color></ambient><diffuse><color>{colour}</color></diffuse>
</lambert></technique></profile_COMMON></effect>"""
GEOMETRY = """<geometry id="{name}-mesh"><mesh>
<source id="{name}-points">
<float_array id="{name}-p" count="{points_count}">
{points}</float_array>
<technique_common><accessor source="#{name}-p" count="{corners}" stride="3">
<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
</accessor></technique_common></source>
<source id="{name}-normals">
<float_array id="{name}-n" count="{normals_count}">
{normals}</float_array>
<technique_common><accessor source="#{name}-n" count="{count}" stride="3">
<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
</accessor></technique_common></source>
<vertices id="{name}-v"><input semantic="POSITION" source="#{name}-points"/></vertices>
<triangles material="{name}" count="{count}">
<input semantic="VERTEX" source="#{name}-v" offset="0"/>
<input semantic="NORMAL" source="#{name}-normals" offset="1"/>
<p>{indices}</p></triangles>
</mesh></geometry>"""
NODE = """<node id="{name}-node"><instance_geometry url="#{name}-mesh">
<bind_material><technique_common>
<instance_material symbol="{name}" target="#{name}"/>
</technique_common></bind_material></instance_geometry></node>"""


def subtract(a, b):
    """Return a - b."""
    return tuple(p - q for p, q in zip(a, b))


def cross(a, b):
    """Return the cross product of two vectors."""
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def unit(a):
    """Return the vector with a length of 1."""
    length = sum(p * p for p in a) ** 0.5
    return tuple(p / length for p in a) if length else (0.0, 0.0, 0.0)


def triangulate(polygon):
    """Cut a counter-clockwise polygon of 2D points into triangles, ear by ear."""
    def turn(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    left = list(range(len(polygon)))
    triangles = []
    while len(left) > 3:
        for i in range(len(left)):
            ear = left[i - 1], left[i], left[(i + 1) % len(left)]
            a, b, c = (polygon[k] for k in ear)
            if turn(a, b, c) <= 1e-12:
                continue  # not a convex corner
            if any(turn(a, b, polygon[k]) >= 0 and turn(b, c, polygon[k]) >= 0
                   and turn(c, a, polygon[k]) >= 0 for k in left if k not in ear):
                continue  # another corner is in the way
            triangles.append(ear)
            del left[i]
            break
        else:
            raise ValueError('the outline crosses itself')
    return triangles + [tuple(left)]


class Mesh:
    """The triangles of one colour, seen from outside."""

    def __init__(self):
        self.triangles = []

    def solid(self, bottom, top):
        """Add the volume between two outlines with as many points (4 of them: a box)."""
        n = len(bottom)
        centre = [sum(p[k] for p in bottom + top) / (2 * n) for k in range(3)]
        faces = [(bottom[0], bottom[i], bottom[i + 1]) for i in range(1, n - 1)]
        faces += [(top[0], top[i], top[i + 1]) for i in range(1, n - 1)]
        for i in range(n):
            j = (i + 1) % n
            faces += [(bottom[i], bottom[j], top[j]), (bottom[i], top[j], top[i])]
        for a, b, c in faces:
            out = cross(subtract(b, a), subtract(c, a))
            if sum(p * q for p, q in zip(out, subtract(a, centre))) < 0:
                b, c = c, b
            self.triangles.append((a, b, c))

    def box(self, x, y, z):
        """Add a box, from its limits along each axis."""
        ring = [(x[0], y[0]), (x[1], y[0]), (x[1], y[1]), (x[0], y[1])]
        self.solid([(*p, z[0]) for p in ring], [(*p, z[1]) for p in ring])

    def plate(self, outline, out):
        """Add a thin plate on a surface; out: any vector pointing away from it."""
        normal = unit(cross(subtract(outline[1], outline[0]), subtract(outline[2], outline[0])))
        if sum(p * q for p, q in zip(normal, out)) < 0:
            normal = tuple(-p for p in normal)
        self.solid(outline, [tuple(p + SKIN * n for p, n in zip(point, normal))
                             for point in outline])

    def extrude(self, profile, right, left):
        """Add a side view (x, z), counter-clockwise, between y = right(z) and left(z)."""
        for i, j, k in triangulate(profile):
            a, b, c = ((profile[m][0], right(profile[m][1]), profile[m][1]) for m in (i, j, k))
            self.triangles.append((a, b, c))
            a, b, c = ((profile[m][0], left(profile[m][1]), profile[m][1]) for m in (i, j, k))
            self.triangles.append((a, c, b))
        for (x0, z0), (x1, z1) in zip(profile, profile[1:] + profile[:1]):
            a, b = (x0, right(z0), z0), (x1, right(z1), z1)
            c, d = (x1, left(z1), z1), (x0, left(z0), z0)
            self.triangles += [(a, c, b), (a, d, c)]


def write(meshes, path):
    """Write meshes, by colour, as one COLLADA file: RViz and Gazebo show its colours."""
    effects, materials, geometries, nodes = [], [], [], []
    for name, mesh in meshes.items():
        points, normals = [], []
        for a, b, c in mesh.triangles:
            points += [*a, *b, *c]
            normals += unit(cross(subtract(b, a), subtract(c, a)))
        colour = ' '.join(str(c) for c in COLOURS[name]) + ' 1'
        effects.append(EFFECT.format(name=name, colour=colour))
        materials.append(f'<material id="{name}">'
                         f'<instance_effect url="#{name}-effect"/></material>')
        geometries.append(GEOMETRY.format(
            name=name, count=len(mesh.triangles), corners=3 * len(mesh.triangles),
            points=' '.join(f'{p:.5f}' for p in points), points_count=len(points),
            normals=' '.join(f'{p:.4f}' for p in normals), normals_count=len(normals),
            indices=' '.join(f'{k} {k // 3}' for k in range(3 * len(mesh.triangles)))))
        nodes.append(NODE.format(name=name))
    with open(path, 'w') as file:
        file.write(COLLADA.format(effects='\n'.join(effects), materials='\n'.join(materials),
                                  geometries='\n'.join(geometries), nodes='\n'.join(nodes)))


def part_of(face, u, v):
    """Return the part of a 4-corner face between two fractions along and across it."""
    def at(s, t):
        a, b, c, d = face
        return tuple((1 - t) * ((1 - s) * a[k] + s * b[k]) + t * ((1 - s) * d[k] + s * c[k])
                     for k in range(3))
    return [at(u[0], v[0]), at(u[1], v[0]), at(u[1], v[1]), at(u[0], v[1])]


def arc(x, z, radius, start, end, steps=20):
    """Return points on a circle, from an angle to another, in degrees."""
    return [(x + radius * cos(radians(start + (end - start) * i / steps)),
             z + radius * sin(radians(start + (end - start) * i / steps)))
            for i in range(steps + 1)]


def body(car):
    """Return the meshes of the body, by colour."""
    size, wheels, camera = car['body'], car['wheels'], car['camera']
    rear = -size['rear_overhang']
    front = rear + size['length']
    rear += 0.002  # the ultrasonic sensor is the rearmost part
    low = size['ground_clearance']
    hood, roof = size['hood_height'], size['height']
    screen = size['cabin_front']  # where the windscreen meets the hood
    wide = size['width'] / 2
    axles = (0.0, car['wheelbase'])
    hub = wheels['radius']
    arch = hub + ARCH_GAP
    sill = low + 0.006
    mesh = {name: Mesh() for name in ('paint', 'trim', 'glass', 'lamp', 'tail', 'green', 'blue')}
    paint, trim, glass = mesh['paint'], mesh['trim'], mesh['glass']

    def side(z):
        """Half width of the doors at a height: they lean inwards."""
        return wide - SIDE - LEAN * (z - sill)

    # The lower body: a side view with its two wheel arches, as wide as the doors.
    nose = front - 0.004
    nose_top = hood - 0.013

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
    trim.box((rear + 0.012, nose - 0.012), (-0.050, 0.050), (low, hood - 0.015))

    # The flares around the arches, as wide as the car is allowed to be.
    for x, track in zip(axles, (wheels['track_rear'], wheels['track_front'])):
        ring = arc(x, hub, arch + FLARE, -22, 202) + arc(x, hub, arch, 202, -22)
        inner = wide - SIDE - 0.012
        if hub + arch > hood_at(x):  # wheels higher than the hood: cover them whole
            inner = min(inner, track / 2 - wheels['width'] / 2 - 0.004)
        for s in (-1, 1):
            edges = sorted((s * inner, s * wide))
            paint.extrude(ring, lambda z, e=edges: e[0], lambda z, e=edges: e[1])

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


def main():
    parser = argparse.ArgumentParser(description='Generate the meshes of a car.')
    parser.add_argument('car', help='car file (config/<name>.yaml)')
    parser.add_argument('folder', help='where to write body.dae and rim.dae')
    arguments = parser.parse_args()

    with open(arguments.car) as file:
        car = yaml.safe_load(file)
    os.makedirs(arguments.folder, exist_ok=True)
    write(body(car), os.path.join(arguments.folder, 'body.dae'))
    write(rim(car), os.path.join(arguments.folder, 'rim.dae'))


if __name__ == '__main__':
    main()
