"""Page geometry for drawn character pages: views, projection, contour tracing
and smooth curves (used by tools/character/mh/pages.py). Pure Python.
"""
from math import atan2, cos, hypot, pi, radians, sin, sqrt


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    length = sqrt(dot(a, a)) or 1.0
    return mul(a, 1.0 / length)


def lerp(a, b, t):
    return tuple(x + (y - x) * t for x, y in zip(a, b))


def basis(yaw, pitch=0.0):
    """Screen right, screen up and the direction towards the camera, for a view
    of a character facing +z; yaw 90 looks from +x (the engine's convention)."""
    a, p = radians(yaw), radians(pitch)
    right = (cos(a), 0.0, -sin(a))
    up = (-sin(a) * sin(p), cos(p), -cos(a) * sin(p))
    toward = (sin(a) * cos(p), sin(p), cos(a) * cos(p))
    return right, up, toward


def project(p, view):
    right, up, _ = view
    return (dot(p, right), dot(p, up))


def depth(p, view):
    return dot(p, view[2])


def trace(inside, start):
    """Moore-neighbour tracing of the outer boundary, clockwise in image space."""
    dirs = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
    contour = [start]
    current, back = start, 4          # we entered from the left
    for _ in range(200000):
        found = False
        for i in range(8):
            d = (back + 1 + i) % 8
            nx, ny = current[0] + dirs[d][0], current[1] + dirs[d][1]
            if inside(nx, ny):
                back = (d + 4) % 8
                current = (nx, ny)
                found = True
                break
        if not found or current == start:
            break
        contour.append(current)
    return contour


def simplify(points, eps):
    """Douglas-Peucker on a closed polygon."""
    if len(points) < 4:
        return points
    far = max(range(len(points)), key=lambda i: hypot(points[i][0] - points[0][0], points[i][1] - points[0][1]))
    def dp(seq):
        if len(seq) < 3:
            return seq
        a, b = seq[0], seq[-1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = hypot(dx, dy) or 1e-12
        worst, index = 0.0, 0
        for i in range(1, len(seq) - 1):
            d = abs((seq[i][0] - a[0]) * dy - (seq[i][1] - a[1]) * dx) / length
            if d > worst:
                worst, index = d, i
        if worst <= eps:
            return [a, b]
        return dp(seq[: index + 1])[:-1] + dp(seq[index:])
    first = dp(points[: far + 1])
    second = dp(points[far:] + [points[0]])
    return first[:-1] + second[:-1]


def ccw(points):
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1]))
    return points if area > 0 else points[::-1]


def curves(points, corner=40.0):
    """Closed smooth path commands through points: Catmull-Rom, with sharp
    turns kept as corners."""
    n = len(points)
    def turn(i):
        a, b, c = points[i - 1], points[i], points[(i + 1) % n]
        t1 = atan2(b[1] - a[1], b[0] - a[0])
        t2 = atan2(c[1] - b[1], c[0] - b[0])
        return abs((t2 - t1 + pi) % (2 * pi) - pi) * 180 / pi
    sharp = [turn(i) > corner for i in range(n)]
    cmds = [("M", [points[0]])]
    for i in range(n):
        a, b, c, d = points[i - 1], points[i], points[(i + 1) % n], points[(i + 2) % n]
        t0 = (0.0, 0.0) if sharp[i] else ((c[0] - a[0]) / 6, (c[1] - a[1]) / 6)
        t1 = (0.0, 0.0) if sharp[(i + 1) % n] else ((d[0] - b[0]) / 6, (d[1] - b[1]) / 6)
        cmds.append(("C", [(b[0] + t0[0], b[1] + t0[1]), (c[0] - t1[0], c[1] - t1[1]), c]))
    cmds.append(("Z", []))
    return cmds


def extremes(points):
    """Marks at the outline's top, left, bottom and right extremes."""
    top = max(points, key=lambda p: (p[1], -p[0]))
    bottom = min(points, key=lambda p: (p[1], p[0]))
    left = min(points, key=lambda p: (p[0], p[1]))
    right = max(points, key=lambda p: (p[0], -p[1]))
    return {"top": top, "left": left, "bottom": bottom, "right": right}


def ends(points, a, b):
    """Marks at the outline points farthest along the axis a -> b, both ways."""
    d = (b[0] - a[0], b[1] - a[1])
    key = lambda p: (p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]
    return {"start": min(points, key=key), "end": max(points, key=key)}
