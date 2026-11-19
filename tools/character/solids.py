"""Rough solids projected into drawn character pages.

A character design is built from simple volumes (lofts along sections,
ellipsoids, cones). Each page is one orthographic view: every part's volume is
rasterised, its outer contour traced and fitted with smooth curves. The pages
are ordinary editable drawings afterwards; the solids only give a consistent
starting point for all views. Pure Python plus Pillow.
"""
from math import atan2, cos, hypot, pi, radians, sin, sqrt
from PIL import Image, ImageDraw

# --- vectors ------------------------------------------------------------------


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

# --- solids: each is a list of triangles (3D) ----------------------------------


def frame_for(direction, hint=(0.0, 0.0, 1.0)):
    """Two unit vectors across a direction: side, then front."""
    d = norm(direction)
    if abs(dot(d, hint)) > 0.95:
        hint = (1.0, 0.0, 0.0)
    side = norm(cross(hint, d))
    front = norm(cross(d, side))
    return side, front


def loft(sections, around=28, start=0.0, end=2 * pi, caps=True, hint=(0.0, 0.0, 1.0)):
    """Triangles of a tube through sections (centre, side radius, front radius,
    optional (dx, dz) offset of the ring in its own frame). `start..end` limits
    the angle around (0 = side, pi/2 = front), for open garments."""
    rings = []
    for i, s in enumerate(sections):
        c, a, b = s[0], s[1], s[2]
        prev = sections[max(i - 1, 0)][0]
        nxt = sections[min(i + 1, len(sections) - 1)][0]
        side, front = frame_for(sub(nxt, prev), hint)
        full = abs(end - start - 2 * pi) < 1e-9
        count = around if full else around + 1
        ring = []
        for k in range(count):
            t = start + (end - start) * k / around
            ring.append(add(c, add(mul(side, a * cos(t)), mul(front, b * sin(t)))))
        rings.append(ring)
    tris = []
    full = abs(end - start - 2 * pi) < 1e-9
    for r0, r1 in zip(rings, rings[1:]):
        n = len(r0)
        for k in range(n if full else n - 1):
            k1 = (k + 1) % n
            tris.append((r0[k], r0[k1], r1[k1]))
            tris.append((r0[k], r1[k1], r1[k]))
    if caps and full:
        for ring, centre in ((rings[0], sections[0][0]), (rings[-1], sections[-1][0])):
            for k in range(len(ring)):
                tris.append((centre, ring[k], ring[(k + 1) % len(ring)]))
    return tris


def ellipsoid(centre, radii, lat=(-pi / 2, pi / 2), lon=(0.0, 2 * pi), steps=(16, 28), turn=None):
    """Triangles of an ellipsoid patch; latitude from -pi/2 (bottom) to pi/2,
    longitude from +x around through +z. `turn` = (x axis, y axis, z axis)."""
    axes = turn or ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    def point(u, v):
        local = (radii[0] * cos(u) * cos(v), radii[1] * sin(u), radii[2] * cos(u) * sin(v))
        return add(centre, add(add(mul(axes[0], local[0]), mul(axes[1], local[1])), mul(axes[2], local[2])))
    nu, nv = steps
    tris = []
    for i in range(nu):
        u0 = lat[0] + (lat[1] - lat[0]) * i / nu
        u1 = lat[0] + (lat[1] - lat[0]) * (i + 1) / nu
        for j in range(nv):
            v0 = lon[0] + (lon[1] - lon[0]) * j / nv
            v1 = lon[0] + (lon[1] - lon[0]) * (j + 1) / nv
            a, b, c, d = point(u0, v0), point(u0, v1), point(u1, v1), point(u1, v0)
            tris.append((a, b, c))
            tris.append((a, c, d))
    return tris


def cone(base, tip, radius, around=12, bend=(0.0, 0.0, 0.0), steps=6):
    """A tapering spike from a round base to a tip, optionally bent sideways."""
    sections = []
    for i in range(steps + 1):
        t = i / steps
        c = add(lerp(base, tip, t), mul(bend, sin(pi * t) * 0.5))
        sections.append((c, max(radius * (1 - t) ** 0.9, 0.0008), max(radius * (1 - t) ** 0.9, 0.0008)))
    return loft(sections, around)


def box(centre, size, axes=None):
    ax = axes or ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    hx, hy, hz = size[0] / 2, size[1] / 2, size[2] / 2
    corner = lambda i: add(centre, add(add(mul(ax[0], hx if i & 1 else -hx), mul(ax[1], hy if i & 2 else -hy)), mul(ax[2], hz if i & 4 else -hz)))
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = []
    for a, b, c, d in faces:
        tris += [(corner(a), corner(b), corner(c)), (corner(a), corner(c), corner(d))]
    return tris

# --- silhouettes ----------------------------------------------------------------

PX = 1500.0   # raster pixels per metre


def outline(tris, view):
    """The outer contour of a solid seen in a view, as page points (metres)."""
    flat = [tuple(project(p, view) for p in t) for t in tris]
    xs = [p[0] for t in flat for p in t]
    ys = [p[1] for t in flat for p in t]
    x0, y1 = min(xs) - 0.01, max(ys) + 0.01
    w = int((max(xs) + 0.01 - x0) * PX) + 3
    h = int((y1 - min(ys) + 0.01) * PX) + 3
    image = Image.new("L", (w, h), 0)
    draw = ImageDraw.Draw(image)
    for t in flat:
        draw.polygon([((p[0] - x0) * PX, (y1 - p[1]) * PX) for p in t], fill=255, outline=255)
    pixels = image.load()
    inside = lambda x, y: 0 <= x < w and 0 <= y < h and pixels[x, y] > 127
    # largest blob only: start from the column through the bounding box centre
    start = None
    for y in range(h):
        for x in range(w):
            if inside(x, y):
                start = (x, y)
                break
        if start:
            break
    if start is None:
        return []
    contour = trace(inside, start)
    return [(x0 + x / PX, y1 - y / PX) for x, y in contour]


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


def silhouette(tris, view, eps=0.0009):
    raw = outline(tris, view)
    if len(raw) < 3:
        return None
    return ccw(simplify(raw, eps))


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
