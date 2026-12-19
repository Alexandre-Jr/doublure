"""Draw with triangles, and write them as a COLLADA file. Knows nothing about cars."""

from math import cos, radians, sin

SKIN = 0.0006       # m, thickness of what is painted or glued on the body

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


def write(meshes, colours, path):
    """Write meshes, by colour, as one COLLADA file: RViz and Gazebo show its colours."""
    effects, materials, geometries, nodes = [], [], [], []
    for name, mesh in meshes.items():
        points, normals = [], []
        for a, b, c in mesh.triangles:
            points += [*a, *b, *c]
            normals += unit(cross(subtract(b, a), subtract(c, a)))
        colour = ' '.join(str(c) for c in colours[name]) + ' 1'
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
