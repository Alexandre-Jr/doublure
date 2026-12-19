"""The finish line: did the car cross it, and which way? Only geometry, no ROS."""

from math import cos, hypot, sin


def make_line(start, end, yaw):
    """
    Return the line from start to end: (start, t, n, L).

    t is the unit vector along the line, n the one across it, in the direction
    of the race, and L the length in m. yaw is where the car faces at the start
    of the track, in radians: it only tells which way the race goes.
    """
    start_x, start_y = start
    end_x, end_y = end

    line_vector_x = end_x - start_x
    line_vector_y = end_y - start_y

    L = hypot(line_vector_x, line_vector_y)

    t_x = line_vector_x / L
    t_y = line_vector_y / L

    n_x = -t_y
    n_y = t_x

    side = n_x * cos(yaw) + n_y * sin(yaw)
    if side < 0:
        n_x *= -1
        n_y *= -1

    return start, (t_x, t_y), (n_x, n_y), L


def crossing(line, before, now):
    """Return 1 if crossed the right way, -1 the wrong way, 0 if not crossed."""
    start, t, n, L = line
    start_x, start_y = start
    t_x, t_y = t
    n_x, n_y = n
    before_x, before_y = before
    now_x, now_y = now

    # Distance to the line along n: negative before it, positive after it.
    d_before = (before_x - start_x) * n_x + (before_y - start_y) * n_y
    d_now = (now_x - start_x) * n_x + (now_y - start_y) * n_y
    if (d_before >= 0) == (d_now >= 0):
        return 0  # still on the same side

    # Distance from start along the line: outside [0, L], the car went past its end.
    along = (now_x - start_x) * t_x + (now_y - start_y) * t_y
    if not 0 <= along <= L:
        return 0

    return 1 if d_now >= 0 else -1
