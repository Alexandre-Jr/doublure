"""Shapes with smooth edges, which a canvas of tkinter does not draw."""

import tkinter

import numpy

BACKGROUND, SURFACE, SHADOW = '#26282e', '#4a4e59', '#33363e'
TEXT, FAINT = '#ffffff', '#9da2ae'
YELLOW, OCHRE = '#fbdc2a', '#b89d10'  # like the car, and its shadow
GREEN, RED = '#6abe30', '#e0605a'
BLUE = '#50a0ff'  # the bars of the meters, like the ultrasonic cone in RViz

# A shape is a function: the distance from each point to its edge, negative inside.


def circle(x, y, radius):
    """Return a disc."""
    return lambda px, py: numpy.hypot(px - x, py - y) - radius


def ring(x, y, radius, width):
    """Return a circle drawn with a line of this width."""
    disc = circle(x, y, radius)
    return lambda px, py: abs(disc(px, py)) - width / 2


def polygon(*points):
    """Return a convex polygon, its corners clockwise on the screen."""
    edges = []
    for (ax, ay), (bx, by) in zip(points, points[1:] + points[:1]):
        length = numpy.hypot(bx - ax, by - ay)
        edges.append((ax, ay, (by - ay) / length, (ax - bx) / length))
    return lambda px, py: numpy.max(
        [(px - x) * nx + (py - y) * ny for x, y, nx, ny in edges], axis=0)


def box(left, top, right, bottom, radius=0):
    """Return a rectangle, with round corners if there is a radius."""
    def distance(px, py):
        x = abs(px - (left + right) / 2) - (right - left) / 2 + radius
        y = abs(py - (top + bottom) / 2) - (bottom - top) / 2 + radius
        corner = numpy.hypot(numpy.maximum(x, 0), numpy.maximum(y, 0))
        return corner + numpy.minimum(numpy.maximum(x, y), 0) - radius
    return distance


def picture(width, height, scale, *layers):
    """
    Return an image of these layers, (colour, shape), the last one on top.

    A pixel on an edge gets a mix of both colours: this makes the edge smooth.
    """
    def rgb(colour):
        return numpy.array([int(colour[i:i + 2], 16) for i in (1, 3, 5)], float)

    columns, rows = max(1, round(width * scale)), max(1, round(height * scale))
    x, y = numpy.meshgrid((numpy.arange(columns) + 0.5) / scale,
                          (numpy.arange(rows) + 0.5) / scale)
    pixels = numpy.tile(rgb(BACKGROUND), (rows, columns, 1))
    for colour, shape in layers:
        cover = numpy.clip(0.5 - shape(x, y) * scale, 0, 1)[..., None]
        pixels += (rgb(colour) - pixels) * cover
    data = b'P6 %d %d 255 ' % (columns, rows) + pixels.round().astype(numpy.uint8).tobytes()
    return tkinter.PhotoImage(data=data, format='PPM')
