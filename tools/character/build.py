"""Kai: an original test character, built as rough solids and written as drawn
pages, assets/kai_<view>.svg.

    python3 tools/character/build.py            # the four main pages
    python3 tools/character/build.py --quarter  # plus four three-quarter pages

The pages are the source the engine reads; this script only produced their
first version. Character's left is +x, front is +z, y up, metres.
"""
import json
import sys
from math import cos, pi, radians, sin, sqrt
from pathlib import Path
from xml.etree import ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parent))
from solids import (add, basis, box, cone, curves, depth, dot, ellipsoid, ends, extremes, lerp, loft, mul, norm,
                    project, silhouette, sub)

ROOT = Path(__file__).resolve().parents[2]
VIEWS = {0: "front", 90: "right", -180: "back", -90: "left"}
QUARTERS = {45: "right_front", -45: "left_front", 135: "right_back", -135: "left_back"}

SKIN, SKIN_SHADE = "#f2cfae", "#d9a888"
HAIR = "#2a2f45"
SCLERA, IRIS, PUPIL = "#fbfaf4", "#3f7392", "#1d2433"
JACKET, JACKET_DARK = "#c4553a", "#9c3f2b"
TEE = "#f1ede2"
SCARF = "#e0b13d"
PANTS, PANTS_DARK = "#3f4b60", "#323c4d"
BELT, BUCKLE = "#6a4a30", "#d2bb72"
BOOT, SOLE = "#5b3c2a", "#2c221c"
INK = "#2b2a33"

# How far each layer sits behind its neighbours where they meet, metres: the
# neck behind the head, a leg behind the jacket's hem, a hand behind its cuff, a
# boot behind the trousers. Replaces pairwise "over" rules.
INSETS = {"head": 0.0, "neck": 0.035, "torso": 0.012, "pelvis": 0.012, "arm": 0.02, "hand": 0.035, "leg": 0.04, "foot": 0.06}

# --- skeleton (rest pose) ---------------------------------------------------------
J = {
    "pelvis": (0.0, 0.98, 0.0), "spine": (0.0, 1.10, 0.0), "chest": (0.0, 1.30, 0.0),
    "neck": (0.0, 1.455, -0.01), "head": (0.0, 1.53, 0.0),
}
for s, x in (("l", 1.0), ("r", -1.0)):
    shoulder = (0.185 * x, 1.425, -0.012)
    elbow = (0.305 * x, 1.165, -0.03)
    wrist = (0.385 * x, 0.935, 0.0)
    J.update({
        f"arm_{s}": shoulder, f"elbow_{s}": elbow,
        f"hand_{s}": add(wrist, mul(norm(sub(wrist, elbow)), 0.055)),   # the palm's centre
        f"leg_{s}": (0.092 * x, 0.955, 0.0), f"knee_{s}": (0.104 * x, 0.52, 0.025),
        f"foot_{s}": (0.11 * x, 0.085, -0.02), f"toe_{s}": (0.112 * x, 0.0, 0.15),
    })
PARENTS = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
for s in ("l", "r"):
    PARENTS.update({f"arm_{s}": "chest", f"elbow_{s}": f"arm_{s}", f"hand_{s}": f"elbow_{s}",
                    f"leg_{s}": "pelvis", f"knee_{s}": f"leg_{s}", f"foot_{s}": f"knee_{s}", f"toe_{s}": f"foot_{s}"})

HEAD_C = (0.0, 1.64, 0.0)
SKULL = (0.084, 0.1, 0.094)


def wrist_of(s):
    x = 1.0 if s == "l" else -1.0
    return (0.385 * x, 0.935, 0.0)


# --- parts --------------------------------------------------------------------------
class Part:
    """A drawn part: solid triangles, or a function of the view for small features."""

    def __init__(self, name, bind, fill, tris=None, *, feature=None, layer=None, line=0.6, marks="tb",
                 clip=None, root=None, around=None, facing=None, order=0.0, grip=False, inset=None):
        self.name, self.bind, self.fill, self.tris = name, bind, fill, tris
        self.feature, self.layer, self.line, self.marks = feature, layer, line, marks
        self.clip, self.root, self.around, self.facing, self.order, self.grip = clip, root, around, facing, order, grip
        self.inset = INSETS.get(layer or bind[0].rstrip("_lr").rstrip("_")) if inset is None else inset

    def shape(self, view):
        if self.facing is not None and dot(self.facing, view[2]) < 0.12:
            return None
        if self.feature:
            return self.feature(view)
        points = silhouette(self.tris, view)
        if not points:
            return None
        if self.marks == "ends":
            a, b = project(J[self.bind[0]], view), project(J[self.bind[-1]], view)
            if abs(a[0] - b[0]) + abs(a[1] - b[1]) < 1e-6:
                b = (a[0], a[1] - 1.0)
            marks = ends(points, a, b)
        elif self.marks == "four":
            marks = extremes(points)
            assert len({m for m in marks.values()}) == 4, self.name
        elif self.marks == "none":
            marks = {}
        else:
            marks = extremes(points)
            marks = {k: marks[k] for k in ("top", "bottom")}
        return points, marks, True

    def rank(self, view):
        """Draw order on this page: parts that wrap around a centre (ears,
        strands, a scarf's tail) sort by depth against it."""
        if self.around is None:
            return self.order
        centre, pivot = self.around
        mine = sum(depth(p, view) for t in self.tris[:: max(len(self.tris) // 40, 1)] for p in t) / (3 * len(self.tris[:: max(len(self.tris) // 40, 1)]))
        return pivot + (0.5 if mine > depth(centre, view) else -0.5)


def surface_point(x, y):
    """A point on the face's front at (x, y)."""
    dx, dy = x / SKULL[0], (y - HEAD_C[1]) / SKULL[1]
    z = HEAD_C[2] + SKULL[2] * sqrt(max(1 - dx * dx - dy * dy, 0.02))
    return (x, y, z)


def face_feature(points3, normal, squash=True, closed=True):
    """A small feature drawn on the face: projected outline points, foreshortened
    across its facing; absent where it turns away."""
    def draw(view):
        f = dot(normal, view[2])
        if f < 0.12:
            return None
        flat = [project(p, view) for p in points3]
        if not closed:
            return flat, {"a": flat[0], "b": flat[-1]}, False
        cx = sum(p[0] for p in flat) / len(flat)
        cy = sum(p[1] for p in flat) / len(flat)
        flat = [(cx + (p[0] - cx), cy + (p[1] - cy)) for p in flat]
        area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(flat, flat[1:] + flat[:1]))
        if area < 0:
            flat = flat[::-1]
        e = extremes(flat)
        return flat, {k: e[k] for k in ("top", "bottom")}, True
    return draw


def on_face(cx, cy, shape2d, lift=0.002):
    """Lay a flat 2D shape (offsets in metres) onto the face around (cx, cy)."""
    pts = []
    for dx, dy in shape2d:
        p = surface_point(cx + dx, cy + dy)
        pts.append((p[0], p[1], p[2] + lift))
    c = surface_point(cx, cy)
    normal = norm((c[0] / SKULL[0] ** 2, (c[1] - HEAD_C[1]) / SKULL[1] ** 2, (c[2] - HEAD_C[2]) / SKULL[2] ** 2))
    return pts, normal


def almond(w, h, tilt=0.0, steps=20):
    pts = []
    for k in range(steps):
        t = 2 * pi * k / steps
        x = w / 2 * cos(t)
        y = (h / 2 * sin(t)) * (1.15 if sin(t) > 0 else 0.75)
        pts.append((x, y + tilt * x))
    return pts


def hair_cap(c, r, rows=16, cols=48):
    """The hair's skull cap, down to a hairline that is high over the forehead,
    at the temples over the ears and low at the nape."""
    def low(v):
        return radians(8 + 30 * max(0.0, sin(v)) - 52 * max(0.0, -sin(v)) ** 1.3)
    def point(u, v):
        return (c[0] + r[0] * cos(u) * cos(v), c[1] + r[1] * sin(u), c[2] + r[2] * cos(u) * sin(v))
    tris = []
    for j in range(cols):
        v0, v1 = 2 * pi * j / cols, 2 * pi * (j + 1) / cols
        for i in range(rows):
            a0 = low(v0) + (pi / 2 - low(v0)) * i / rows
            a1 = low(v0) + (pi / 2 - low(v0)) * (i + 1) / rows
            b0 = low(v1) + (pi / 2 - low(v1)) * i / rows
            b1 = low(v1) + (pi / 2 - low(v1)) * (i + 1) / rows
            p, q, s_, t = point(a0, v0), point(b0, v1), point(b1, v1), point(a1, v0)
            tris += [(p, q, s_), (p, s_, t)]
    return tris


def design():
    parts = []
    # head layer -----------------------------------------------------------------
    skull = ellipsoid(HEAD_C, SKULL)
    jaw = loft([((0, 1.63, 0.0), 0.083, 0.088), ((0, 1.59, 0.012), 0.077, 0.08), ((0, 1.555, 0.028), 0.062, 0.062),
                ((0, 1.528, 0.045), 0.036, 0.04), ((0, 1.513, 0.055), 0.012, 0.014)], 28, hint=(0, 0, 1))
    nose = cone((0, 1.6, 0.085), (0, 1.585, 0.112), 0.014, around=10)
    head_tris = skull + jaw + nose
    for s, x in (("l", 1), ("r", -1)):
        ear = ellipsoid((0.086 * x, 1.618, -0.008), (0.014, 0.03, 0.02))
        parts.append(Part(f"ear_{s}", ["head"], SKIN, ear, around=(HEAD_C, 1.0)))
    parts.append(Part("head", ["head"], SKIN, head_tris, order=1.0, marks="four"))
    # hair: a cap down to the hairline, strands around it
    cap = hair_cap((0, 1.668, -0.012), (0.094, 0.098, 0.104))
    parts.append(Part("hair", ["head"], HAIR, cap, line=0.5, order=3.0))
    strands = [  # (latitude, longitude, length, radius, lift back)
        (65, 90, 0.07, 0.03, 0.4), (55, 50, 0.075, 0.03, 0.2), (55, 130, 0.075, 0.03, 0.2), (40, 20, 0.07, 0.028, 0.1),
        (40, 160, 0.07, 0.028, 0.1), (45, -30, 0.08, 0.032, 0.2), (45, -150, 0.08, 0.032, 0.2), (30, -90, 0.085, 0.034, 0.1),
        (20, -50, 0.07, 0.03, 0.0), (20, -130, 0.07, 0.03, 0.0), (75, -90, 0.065, 0.03, 0.3), (15, 0, 0.055, 0.024, 0.0),
        (15, 180, 0.055, 0.024, 0.0),
    ]
    centre = (0, 1.668, -0.012)
    for i, (lat, lon, length, r, back) in enumerate(strands):
        u, v = radians(lat), radians(lon)
        n = norm((cos(u) * cos(v) / 0.094, sin(u) / 0.098, cos(u) * sin(v) / 0.104))
        base = add(centre, (0.094 * cos(u) * cos(v) * 0.92, 0.098 * sin(u) * 0.92, 0.104 * cos(u) * sin(v) * 0.92))
        direction = norm(add(n, (0, 0.55, -0.35 - back)))
        tip = add(base, mul(direction, length + 0.02))
        parts.append(Part(f"strand_{i}", ["head"], HAIR, cone(base, tip, r, bend=(0, 0.01, -0.01)), line=0.5,
                          around=(centre, 3.0), marks="tb"))
    for i, x in enumerate((-0.046, -0.012, 0.022, 0.05)):
        base = (x, 1.725, 0.07)
        tip = (x * 1.25 + 0.012, 1.672, 0.1)
        parts.append(Part(f"bang_{i}", ["head"], HAIR, cone(base, tip, 0.02, bend=(0, 0, 0.015)), line=0.5, order=5.0 + i,
                          facing=norm((x, 0.1, 1.0)), marks="tb"))
    # face
    for s, x in (("l", 1), ("r", -1)):
        pts, n = on_face(0.034 * x, 1.627, almond(0.034, 0.022, tilt=0.12 * x))
        parts.append(Part(f"eye_{s}", ["head"], SCLERA, feature=face_feature(pts, n), line=0.45, order=4.0, facing=n, clip="head"))
        pts, n2 = on_face(0.032 * x, 1.626, almond(0.016, 0.024, steps=16), lift=0.003)
        parts.append(Part(f"iris_{s}", ["head"], IRIS, feature=face_feature(pts, n2), line=0.0, order=4.1, clip=f"eye_{s}", facing=n))
        pts, n3 = on_face(0.034 * x, 1.6385, [(-0.019 * x, -0.004), (-0.005 * x, 0.0035), (0.012 * x, 0.002), (0.02 * x, -0.004),
                                                (0.012 * x, -0.0005), (-0.005 * x, 0.0005)], lift=0.003)
        parts.append(Part(f"lid_{s}", ["head"], INK, feature=face_feature(pts, n3), line=0.0, order=4.2, facing=n, clip="head"))
        pts, n4 = on_face(0.036 * x, 1.66, [(-0.022 * x, -0.002), (0.0, 0.006), (0.02 * x, 0.004), (0.02 * x, 0.0), (0.0, 0.0015), (-0.022 * x, -0.0045)], lift=0.003)
        parts.append(Part(f"brow_{s}", ["head"], HAIR, feature=face_feature(pts, n4), line=0.0, order=4.3, facing=n, clip="head"))
    pts, n = on_face(0.0, 1.55, [(-0.013, 0.001), (-0.004, -0.002), (0.004, -0.002), (0.013, 0.001)], lift=0.004)
    parts.append(Part("mouth", ["head"], None, feature=face_feature(pts, n, closed=False), line=0.5, order=4.4, facing=n))
    # torso layer --------------------------------------------------------------------
    spine = ["pelvis", "spine", "chest", "neck"]
    tee = loft([((0, 0.93, 0.0), 0.132, 0.088), ((0, 1.05, 0.0), 0.128, 0.086), ((0, 1.2, 0.006), 0.148, 0.096),
                ((0, 1.33, 0.004), 0.162, 0.096), ((0, 1.41, -0.006), 0.15, 0.08), ((0, 1.455, -0.01), 0.07, 0.05)], 32)
    jacket = loft([((0, 0.875, 0.0), 0.152, 0.104), ((0, 0.95, 0.0), 0.146, 0.1), ((0, 1.1, 0.0), 0.144, 0.1),
                   ((0, 1.25, 0.006), 0.166, 0.108), ((0, 1.36, 0.0), 0.18, 0.102), ((0, 1.425, -0.012), 0.168, 0.09),
                   ((0, 1.455, -0.014), 0.085, 0.06)], 32)
    strip = loft([((0, 0.9, 0.004), 0.133, 0.09), ((0, 1.2, 0.01), 0.149, 0.098), ((0, 1.33, 0.008), 0.163, 0.098),
                  ((0, 1.43, 0.0), 0.12, 0.072)], 24, start=pi / 2 - 0.17, end=pi / 2 + 0.17, caps=False)
    neck = loft([((0, 1.4, -0.012), 0.044, 0.042), ((0, 1.5, -0.004), 0.038, 0.037), ((0, 1.565, 0.0), 0.036, 0.036)], 20)
    parts.append(Part("neck", ["neck", "head"], SKIN, neck, layer="neck", marks="ends"))
    parts.append(Part("tee", spine, TEE, tee, layer="torso", marks="ends", order=0.0))
    parts.append(Part("jacket", spine, JACKET, jacket, layer="torso", marks="ends", order=2.0))
    parts.append(Part("tee_front", spine, TEE, strip, layer="torso", marks="ends", order=3.0, facing=(0, 0, 1)))
    collar = loft([((0, 1.4, -0.01), 0.112, 0.085), ((0, 1.45, -0.016), 0.088, 0.066), ((0, 1.49, -0.024), 0.08, 0.06)], 28,
                  start=pi / 2 + 0.45, end=pi / 2 - 0.45 + 2 * pi, caps=False)
    parts.append(Part("collar", spine, JACKET_DARK, collar, layer="torso", order=4.0))
    ring = []
    for k in range(25):
        t = 2 * pi * k / 24
        ring.append(((0.072 * cos(t), 1.45 + 0.012 * sin(t), -0.008 + 0.064 * sin(t)), 0.028, 0.026))
    scarf = loft(ring, 16, caps=False)
    parts.append(Part("scarf", spine, SCARF, scarf, layer="torso", order=5.0))
    tail = loft([((0.03, 1.44, -0.075), 0.035, 0.012), ((0.05, 1.33, -0.115), 0.032, 0.01), ((0.065, 1.22, -0.12), 0.03, 0.009)], 16)
    parts.append(Part("scarf_tail", spine, SCARF, tail, layer="torso", marks="ends", around=((0, 1.3, 0), 2.0)))
    belt = loft([((0, 0.935, 0.0), 0.142, 0.096), ((0, 0.97, 0.0), 0.138, 0.094)], 32)
    parts.append(Part("belt", ["pelvis"], BELT, belt, layer="torso", order=1.0))
    front_belt = loft([((0, 0.935, 0.0), 0.143, 0.097), ((0, 0.97, 0.0), 0.139, 0.095)], 24, start=pi / 2 - 0.17, end=pi / 2 + 0.17, caps=False)
    parts.append(Part("belt_front", ["pelvis"], BELT, front_belt, layer="torso", order=3.1, facing=(0, 0, 1)))
    buckle = box((0, 0.952, 0.098), (0.036, 0.03, 0.006))
    parts.append(Part("buckle", ["pelvis"], BUCKLE, buckle, layer="torso", order=3.2, facing=(0, 0, 1), line=0.45))
    hips = loft([((0, 0.98, 0.0), 0.136, 0.092), ((0, 0.92, 0.0), 0.146, 0.098), ((0, 0.86, 0.002), 0.15, 0.096)], 32)
    parts.append(Part("hips", ["pelvis"], PANTS, hips, layer="torso", order=0.5))
    # limbs ------------------------------------------------------------------------------
    for s, x in (("l", 1), ("r", -1)):
        sh, el, wr = J[f"arm_{s}"], J[f"elbow_{s}"], wrist_of(s)
        sleeve = loft([(add(sh, (0, 0.035, 0)), 0.03, 0.03), (add(sh, (0.0, 0.0, 0)), 0.062, 0.06),
                       (lerp(sh, el, 0.45), 0.054, 0.056), (el, 0.048, 0.05), (lerp(el, wr, 0.5), 0.046, 0.046),
                       (lerp(el, wr, 0.92), 0.043, 0.043)], 24)
        parts.append(Part(f"sleeve_{s}", [f"arm_{s}", f"elbow_{s}", f"hand_{s}"], JACKET, sleeve, marks="ends"))
        cuff = loft([(lerp(el, wr, 0.8), 0.049, 0.049), (lerp(el, wr, 0.98), 0.047, 0.047)], 24)
        parts.append(Part(f"cuff_{s}", [f"elbow_{s}", f"hand_{s}"], JACKET_DARK, cuff, layer=f"arm_{s}", order=1.0))
        parts += hand_parts(s, x)
        hip, knee, ankle = J[f"leg_{s}"], J[f"knee_{s}"], J[f"foot_{s}"]
        leg = loft([(add(hip, (0, 0.03, 0)), 0.088, 0.09), (lerp(hip, knee, 0.5), 0.078, 0.084), (knee, 0.062, 0.066),
                    (lerp(knee, ankle, 0.5), 0.06, 0.062), (add(ankle, (0, 0.1, 0.004)), 0.058, 0.058)], 24)
        parts.append(Part(f"leg_{s}", [f"leg_{s}", f"knee_{s}", f"foot_{s}"], PANTS, leg, marks="ends"))
        roll = loft([(add(ankle, (0, 0.16, 0.004)), 0.064, 0.064), (add(ankle, (0, 0.105, 0.004)), 0.066, 0.066)], 24)
        parts.append(Part(f"turnup_{s}", [f"knee_{s}", f"foot_{s}"], PANTS_DARK, roll, layer=f"leg_{s}", order=1.0))
        shaft = loft([(add(ankle, (0, 0.11, 0)), 0.054, 0.056), (add(ankle, (0, 0.0, 0.004)), 0.058, 0.062),
                      (add(ankle, (0, -0.05, 0.01)), 0.058, 0.068)], 24)
        foot = ellipsoid((0.11 * x, 0.042, 0.055), (0.052, 0.044, 0.112), lat=(-pi / 2, pi / 2))
        # bound along shin and foot: the shaft follows the shin, the foot follows
        # the ankle-to-toe line, so a camera above moving the toe on screen moves the boot
        parts.append(Part(f"boot_{s}", [f"knee_{s}", f"foot_{s}", f"toe_{s}"], BOOT, shaft + foot, layer=f"foot_{s}", marks="ends"))
        sole = box((0.11 * x, 0.009, 0.048), (0.108, 0.018, 0.235))
        parts.append(Part(f"sole_{s}", [f"knee_{s}", f"foot_{s}", f"toe_{s}"], SOLE, sole, layer=f"foot_{s}", order=1.0, line=0.4))
    return parts


def finger(base, direction, curl, lengths, radius, side):
    """A finger as tapered segments, each bending by `curl` radians towards `side`."""
    tris, p, d = [], base, norm(direction)
    for k, length in enumerate(lengths):
        axis = norm(add(mul(d, cos(curl)), mul(side, sin(curl))))
        q = add(p, mul(axis, length))
        r0, r1 = radius * (1 - 0.1 * k), radius * (1 - 0.1 * (k + 1))
        tris += loft([(p, r0, r0), (q, r1, r1)], 10) + ellipsoid(q, (r1, r1, r1), steps=(6, 10))
        p, d = q, axis
    return tris


def hand(c, down, thumb, palm, curl, spread):
    """Palm and fingers around the palm centre `c`: fingers point `down`, the
    thumb is on the `thumb` side, the palm faces `palm`."""
    tris = ellipsoid(c, (0.04, 0.046, 0.016), turn=(thumb, down, palm), steps=(10, 18))
    lengths = [(0.026, 0.019, 0.015), (0.029, 0.021, 0.016), (0.028, 0.02, 0.015), (0.022, 0.016, 0.013)]
    for i, across in enumerate((0.025, 0.0085, -0.0085, -0.024)):
        base = add(add(c, mul(down, 0.038)), mul(thumb, across))
        tris += finger(base, add(down, mul(thumb, across * spread)), curl, lengths[i], 0.0082, palm)
    thumb_base = add(add(c, mul(thumb, 0.03)), mul(palm, 0.008))
    tris += finger(thumb_base, add(add(mul(down, 0.55), mul(thumb, 0.65)), mul(palm, 0.35)), curl * 0.5, (0.028, 0.022), 0.0092, palm)
    return tris


def hand_frame(s, x):
    """Rest hand: hanging along the forearm, palm towards the thigh, thumb forward."""
    c = J[f"hand_{s}"]
    down = norm(sub(c, J[f"elbow_{s}"]))
    palm = norm(sub((-x, 0.0, 0.0), mul(down, dot((-x, 0.0, 0.0), down))))
    thumb = norm((down[1] * palm[2] - down[2] * palm[1], down[2] * palm[0] - down[0] * palm[2], down[0] * palm[1] - down[1] * palm[0]))
    if thumb[2] < 0:
        thumb = mul(thumb, -1)
    return c, down, thumb, palm


# the mug's numbers (assets/cup.py): handle loop on +x, the hand joint at the grab point
MUG_R, MUG_H = 0.042, 0.095
GRAB = (0.042 - 0.003 + 0.027 + 0.012, 0.052, 0.0)
HANDLE_OUT = 0.042 - 0.003 + 0.027


def hold_solids():
    """A fist around the mug's handle, in the mug's frame: palm outside the
    handle, fingers wrapping the band, thumb over its top."""
    palm = ellipsoid(add(GRAB, (0.006, 0.0, 0.0)), (0.017, 0.044, 0.038), steps=(10, 18))
    fingers = []
    for i, y in enumerate((0.019, 0.006, -0.007, -0.019)):
        r = 0.0082 - 0.0006 * i
        path = [(GRAB[0] + 0.006, GRAB[1] + y, -0.03), (HANDLE_OUT - 0.004, GRAB[1] + y, -0.022),
                (HANDLE_OUT - 0.013, GRAB[1] + y * 0.8, -0.004), (HANDLE_OUT - 0.008, GRAB[1] + y * 0.8, 0.012),
                (GRAB[0] - 0.006, GRAB[1] + y * 0.9, 0.018)]
        fingers += loft([(p, r, r) for p in path], 10)
    thumb = loft([((GRAB[0] + 0.004, GRAB[1] + 0.035, -0.012), 0.0095, 0.0095), ((HANDLE_OUT - 0.002, GRAB[1] + 0.038, -0.002), 0.009, 0.009),
                  ((HANDLE_OUT - 0.014, GRAB[1] + 0.032, 0.004), 0.0085, 0.0085)], 10)
    return palm + thumb, fingers


def hold_part(s, front):
    """The holding hand seen with the mug at the page's yaw, in the hand's held
    frame: origin at the hand joint, +y towards the mug's centre on screen.
    `front`: the parts nearer the camera than the handle (drawn over the mug);
    otherwise the ones behind it (drawn under the mug)."""
    back_solid, finger_solid = hold_solids()
    handle_centre = (HANDLE_OUT, 0.052, 0.0)

    def draw(view):
        chosen = []
        for solid in (back_solid, finger_solid):
            mid = sum(depth(p, view) for t in solid for p in t) / (3 * len(solid))
            near = mid > depth(handle_centre, view)
            if near == front:
                chosen += solid
        if not chosen:
            return None
        points = silhouette(chosen, view)
        if not points:
            return None
        g, m = project(GRAB, view), project((0.0, MUG_H / 2, 0.0), view)
        up = norm((m[0] - g[0], m[1] - g[1], 0.0))
        right = (up[1], -up[0])
        hand_mark = project(J[f"hand_{s}"], view)
        local = [((q[0] - g[0]) * right[0] + (q[1] - g[1]) * right[1], (q[0] - g[0]) * up[0] + (q[1] - g[1]) * up[1]) for q in points]
        page_points = [(hand_mark[0] + p[0], hand_mark[1] + p[1]) for p in local]
        area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(page_points, page_points[1:] + page_points[:1]))
        if area < 0:
            page_points = page_points[::-1]
        e = extremes(page_points)
        return page_points, {k: e[k] for k in ("top", "bottom")}, True
    return draw


def hand_parts(s, x):
    c, down, thumb, palm = hand_frame(s, x)
    rest = Part(f"hand_{s}", [f"hand_{s}"], SKIN, hand(c, down, thumb, palm, 0.32, 0.15))
    reach = Part(f"hand_{s}@reach", [f"hand_{s}"], SKIN, hand(c, down, thumb, norm(add(palm, (0, 0, 0.6))), 0.06, 0.9))
    hold = Part(f"hand_{s}@hold", [f"hand_{s}"], SKIN, feature=hold_part(s, False))
    fingers = Part(f"fingers_{s}", [f"hand_{s}"], SKIN, feature=hold_part(s, True), grip=True, layer=f"hand_{s}", order=1.0)
    return [rest, reach, hold, fingers]


# --- pages ---------------------------------------------------------------------------


def over_rules(yaw):
    """Cover rules across layers; layer insets handle the body's joints."""
    return []


def page(yaw, parts, filename):
    view = basis(yaw)
    root = ET.Element("svg", {"xmlns": "http://www.w3.org/2000/svg", "width": "900", "height": "1300",
                              "viewBox": "-0.6 -1.9 1.2 1.95", "data-mavian-scale": "1", "data-mavian-origin": "0 0",
                              "data-mavian-line-width": "0.008"})
    ET.SubElement(root, "title").text = f"Kai, {filename} view"
    drawn = []
    for p in parts:
        result = p.shape(view)
        if result is None:
            continue
        drawn.append((p.rank(view), len(drawn), p, result))
    drawn.sort(key=lambda d: (layer_rank(d[2]), d[0], d[1]))
    present = {d[2].name for d in drawn}
    rules = [r for r in over_rules(yaw) if r[0] in present and r[1] in present]
    root.set("data-over", json.dumps(rules, separators=(",", ":")))
    marks = []
    for _, _, p, (points, pmarks, closed) in drawn:
        if closed:
            cmds = curves(points)
            d = " ".join(c + " ".join(f"{q[0]:.5f} {-q[1]:.5f}" for q in pts) for c, pts in cmds)
        else:
            d = "M" + " L".join(f"{q[0]:.5f} {-q[1]:.5f}" for q in points)
        attrs = {"id": p.name, "data-bind": " ".join(p.bind), "d": d,
                 "fill": p.fill or "none", "stroke": INK if p.line else "none",
                 "stroke-width": f"{0.008 * p.line:.5f}", "stroke-linejoin": "round", "stroke-linecap": "round"}
        if p.layer:
            attrs["data-layer"] = p.layer
        if p.clip:
            attrs["data-clip"] = p.clip
        if p.root:
            attrs["data-root"] = p.root
        if p.grip:
            attrs["data-grip"] = "true"
        if p.inset:
            attrs["data-depth"] = f"{-p.inset:.4f}"
        ET.SubElement(root, "path", attrs)
        for k, q in pmarks.items():
            marks.append((p.name, k, q))
    g = ET.SubElement(root, "g", {"id": "outline-marks", "display": "none"})
    for of, k, q in marks:
        ET.SubElement(g, "circle", {"data-mark": k, "data-of": of, "cx": f"{q[0]:.5f}", "cy": f"{-q[1]:.5f}", "r": "0.004"})
    g = ET.SubElement(root, "g", {"id": "joint-marks", "display": "none"})
    for name, p in J.items():
        q = project(p, view)
        ET.SubElement(g, "circle", {"data-joint": name, "cx": f"{q[0]:.5f}", "cy": f"{-q[1]:.5f}", "r": "0.006"})
    ET.indent(root)
    ET.ElementTree(root).write(filename, encoding="utf-8", xml_declaration=True)


LAYERS = ["neck", "torso", "head"]


def layer_rank(p):
    return 0


def main():
    parts = design()
    views = dict(VIEWS)
    if "--quarter" in sys.argv:
        views.update(QUARTERS)
    for yaw, name in views.items():
        page(yaw, parts, ROOT / "assets" / f"kai_{name}.svg")
        print("wrote", f"assets/kai_{name}.svg")


if __name__ == "__main__":
    main()
