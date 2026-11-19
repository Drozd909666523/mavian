"""A drawn mug: body, opening, rim and a handle, seen around and from above.

The views are projected from a simple solid (a cylinder and a bent handle) once,
here, and then behave like any drawn part: the engine blends between them. The
handle has a front and a back drawing; each is absent on the side where the
body hides it.
"""
from math import cos, pi, radians, sin
from mavian import Box, Contour, Drawing, Joint, Model, Path, Prop

R = 0.042          # body radius, metres
H = 0.095          # body height
HANDLE = (R - 0.003, 0.052)   # where the handle loop leaves the body (x, y), on the +x side
LOOP = (0.027, 0.027)         # loop radii (out, up)
BAND = 0.0065                 # half thickness of the handle band
YAWS = (-180, -135, -90, -45, 0, 45, 90, 135)
PITCHES = (0, 35, 70)
BODY = "#f2ece0"
INSIDE = "#6b4a36"


def basis(yaw, pitch):
    a, p = radians(yaw), radians(pitch)
    right = (cos(a), 0.0, -sin(a))
    up = (-sin(a) * sin(p), cos(p), -cos(a) * sin(p))
    toward = (sin(a) * cos(p), sin(p), cos(a) * cos(p))
    return right, up, toward


def project(point, yaw, pitch):
    right, up, _ = basis(yaw, pitch)
    return (sum(a * b for a, b in zip(point, right)), sum(a * b for a, b in zip(point, up)))


def smooth(points, closed=True):
    """Catmull-Rom through the points, as cubic segments."""
    n = len(points)
    path = Path().move_to(*points[0])
    for i in range(n if closed else n - 1):
        a, b, c, d = (points[(i - 1) % n] if closed or i > 0 else points[0], points[i],
                      points[(i + 1) % n], points[(i + 2) % n] if closed or i + 2 < n else points[-1])
        path = path.cubic_to(b[0] + (c[0] - a[0]) / 6, b[1] + (c[1] - a[1]) / 6,
                             c[0] - (d[0] - b[0]) / 6, c[1] - (d[1] - b[1]) / 6, *c)
    return path.close() if closed else path


def ellipse_points(cy, rx, ry, start, end, steps):
    return [(rx * cos(start + (end - start) * k / steps), cy + ry * sin(start + (end - start) * k / steps)) for k in range(steps + 1)]


def body(pitch):
    """Silhouette of the upright cylinder, the same from every yaw."""
    s, c = sin(radians(pitch)), cos(radians(pitch))
    top, bottom = H * c, 0.0
    ry = R * s
    lower = ellipse_points(bottom, R, ry, pi, 2 * pi, 32) if ry > 1e-4 else [(-R, 0.0), (R, 0.0)]
    upper = ellipse_points(top, R, ry, 0, pi, 32) if ry > 1e-4 else [(R, top), (-R, top)]
    path = Path.polygon(lower + upper)   # sharp where the sides meet the arcs
    return (path.mark("bottom_l", (-R, bottom)).mark("bottom_r", (R, bottom))
            .mark("top_r", (R, top)).mark("top_l", (-R, top)))


def opening(pitch, shrink=0.0):
    s, c = sin(radians(pitch)), cos(radians(pitch))
    r = R - shrink
    return smooth(ellipse_points(H * c, r, r * s, 0, 2 * pi, 24)[:-1]).mark("left", (-r, H * c)).mark("right", (r, H * c))


def handle(yaw, pitch):
    """The handle band, drawn flat in its loop plane and seen at an angle: the
    same outline squashed sideways, never thinner than a quarter, so every view
    corresponds point for point. Marks sit on the outer edge."""
    a, p = radians(yaw), radians(pitch)
    k = cos(a) if abs(cos(a)) >= 0.25 else 0.25
    centre = [(LOOP[0] * cos(t), LOOP[1] * sin(t)) for t in [-pi / 2 + pi * i / 16 for i in range(17)]]
    outer, inner = [], []
    for i, c in enumerate(centre):
        d = (centre[min(i + 1, 16)][0] - centre[max(i - 1, 0)][0], centre[min(i + 1, 16)][1] - centre[max(i - 1, 0)][1])
        length = (d[0] ** 2 + d[1] ** 2) ** .5
        n = (d[1] / length, -d[0] / length)        # away from the loop's centre
        outer.append((c[0] + n[0] * BAND, c[1] + n[1] * BAND))
        inner.append((c[0] - n[0] * BAND, c[1] - n[1] * BAND))

    def place(q):
        x, y = HANDLE[0] + q[0], HANDLE[1] + q[1]
        return (HANDLE[0] * cos(a) + q[0] * k, -x * sin(a) * sin(p) + y * cos(p))

    points = [place(q) for q in outer + inner[::-1]]
    return smooth(points).mark("low", place(outer[0])).mark("high", place(outer[-1]))


def handle_views():
    return {(yaw, pitch): handle(yaw, pitch) for pitch in PITCHES[:2] for yaw in YAWS}


def handle_order():
    """In front of the body where the handle faces the camera, behind it elsewhere."""
    return {(yaw, pitch): (5 if basis(yaw, pitch)[2][0] > 0.01 else -1) for pitch in PITCHES[:2] for yaw in YAWS}


def cup_model(name="mug"):
    parts = [
        Contour("body", "cup", fill=BODY, line=.6, keys={(0, p): body(p) for p in PITCHES}),
        Contour("inside", "cup", fill=INSIDE, line=.35, keys={(0, 0): None, **{(0, p): opening(p, .004) for p in PITCHES[1:]}}),
        Contour("handle", "cup", fill=BODY, line=.55, keys=handle_views(), order=handle_order()),
    ]
    return Model(name, [Joint("cup")], drawing=Drawing(parts))


MUG = cup_model()


def mug(at, turn=0.0, name="cup"):
    """The mug as a prop; the hand goes to the handle."""
    return Prop(Box(2 * R, H, 2 * R), at=at, turn=turn, name=name, fill=BODY, visual=MUG,
                handle=(HANDLE[0] + LOOP[0] + 0.012, HANDLE[1], 0.0))
