"""Code-drawn vector characters: views, chains, layers, shape channels, swaps.

The main scene dresses the stock mannequin rig in a drawing written in code.
Every part is drawn in a few views (front, sides, back); between them the
engine blends the outlines. Coordinates are metres in the view, with the first
bound joint at the origin, y up. Within one layer (by default: the first bound
joint) later parts cover earlier ones. The flat variant builds a rig from XY
offsets alone. No meshes, 3D vertices or skin weights appear in this file.
"""
from math import cos, radians, sin, tau
from mavian import (
    MANNEQUIN, Actor, Box, Contour, Drawing, Ground, Joint, Model, Path,
    Prop, Ribbon, Shot, Style, Watch, grab, key, keys, release,
)

SKIN = "#e4b18b"
SHIRT = "#769e94"
PANTS = "#566c85"
INK = "#30363c"
TORSO = 0.48      # mannequin rest distance pelvis -> chest, metres
SHIN = 0.40       # knee -> foot
YAWS = (-180, -135, -90, -45, 0, 45, 90, 135)


def smooth_outline(points):
    path = Path().move_to(*points[0])
    n = len(points)
    for i in range(n):
        a, b, c, d = points[(i-1) % n], points[i], points[(i+1) % n], points[(i+2) % n]
        path = path.cubic_to(b[0]+(c[0]-a[0])/6, b[1]+(c[1]-a[1])/6, c[0]-(d[0]-b[0])/6, c[1]-(d[1]-b[1])/6, *c)
    return path.close()


def mirror(points, pivot):
    """The same outline seen from the other side, keeping its start point."""
    n = len(points)
    return [(-points[(pivot-i) % n][0], points[(pivot-i) % n][1]) for i in range(n)]


def sides(front, right, back=None, left=None):
    """Views of a part: front, right side (yaw 90), back and left side (yaw -90)."""
    return {"front": front, "right": right, "back": back if back is not None else front, "left": left if left is not None else right}


def head_shape(side=0):
    points = [(.185*cos(tau*i/12), .205*sin(tau*i/12)) for i in range(12)]
    if side:
        points = [(.145, .005), (.13, .08), (.07, .17), (-.015, .21), (-.105, .19), (-.15, .11),
                  (-.16, .01), (-.14, -.10), (-.075, -.175), (.02, -.20), (.10, -.14), (.14, -.065)]
        if side > 0:
            points = mirror(points, 6)
    return smooth_outline(points)


def hair_shape(side=0):
    points = [(.18, .06), (.19, .16), (.07, .23), (-.01, .22), (-.13, .23), (-.195, .14), (-.18, .06), (0, .11)]
    if abs(side) == 1:
        points = [(.10, .11), (.11, .19), (.025, .23), (-.035, .22), (-.13, .21), (-.16, .14), (-.14, .065), (-.035, .12)]
        if side > 0:
            points = mirror(points, 6)
    elif side == 2:
        points = [(.17, -.06), (.185, .12), (.08, .23), (-.015, .22), (-.13, .23), (-.18, .12), (-.16, -.08), (0, -.12)]
    return smooth_outline(points)


def waist(width=1.0):
    return Path.polygon([(-.16*width, .035), (.16*width, .035), (.15*width, -.10), (-.15*width, -.10)])


def shirt(width=1.0):
    t = TORSO
    return (Path().move_to(-.145*width, -.03*t).mark("hem_l").line_to(.145*width, -.03*t).mark("hem_r")
            .cubic_to(.16*width, .35*t, .19*width, .82*t, .18*width, 1.0*t).mark("shoulder_r")
            .cubic_to(.10*width, 1.08*t, -.10*width, 1.08*t, -.18*width, 1.0*t).mark("shoulder_l")
            .cubic_to(-.19*width, .82*t, -.16*width, .35*t, -.145*width, -.03*t).close())


def feature(shape, x, y, forward, *, squeeze=0.35, hide=0.02):
    """Views of a small face feature at (x, y) on the head, `forward` in front
    of the head's centre: placed where the turn carries it, absent where it
    faces away. Generated in code; a page-drawn character draws each view."""
    views = {}
    for yaw in YAWS:
        a = radians(yaw)
        facing = x*sin(a) + forward*cos(a)
        if facing < hide:
            views[yaw] = None
            continue
        u = x*cos(a) - forward*sin(a)
        views[yaw] = shape(max(squeeze, facing/(x*x+forward*forward)**.5), u, y)
    return views


def eye(k, u, y):
    return Path.ellipse(.014*k, .025, center=(u, y))


def mouth(width):
    def draw(k, u, y):
        w = width*k
        return Path().move_to(u-w, y).mark("corner_l").cubic_to(u-w/2, y-.03, u+w/2, y-.03, u+w, y).mark("corner_r")
    return draw


def nose(k, u, y):
    return Path.ellipse(.009+.025*(1-k), .018, center=(u, y))


def shoe_shape(side=0, sole=False):
    """Eye-level views: front/back (side 0) or a profile (side -1 left, 1 right).
    Marks name the toe and heel ends so every view corresponds."""
    points = [(.058, .015), (.054, .050), (.034, .073), (0, .080), (-.034, .073), (-.054, .050),
              (-.058, .015), (-.054, -.035), (-.035, -.065), (0, -.075), (.035, -.065), (.054, -.035)]
    toe, heel = 9, 3
    if side:
        points = [(.195, .007), (.180, .038), (.115, .052), (.015, .075), (-.035, .068), (-.047, .044),
                  (-.050, .008), (-.048, -.026), (-.015, -.032), (.070, -.034), (.155, -.032), (.189, -.020)]
        toe, heel = 0, 6
        if side > 0:
            points = mirror(points, 6)
            toe, heel = heel, toe  # mirroring reverses the point order
    if sole:
        lean = -side*.065
        points = [(lean+(x-lean)*.82, (y+.035)*.16-.023) for x, y in points]
    return smooth_outline(points).mark("toe", points[toe]).mark("heel", points[heel])


def shoe_above(yaw, pitch):
    """A view from above, projected from a rough shoe solid: toe box plus ankle."""
    a, p = radians(yaw), radians(pitch)
    right = (cos(a), 0, -sin(a))
    up = (-sin(a)*sin(p), cos(p), -cos(a)*sin(p))
    cloud = []
    for i in range(16):
        for k in range(1, 8):
            t, v = tau*i/16, tau*k/16
            for (cx, cy, cz), (rx, ry, rz) in (((0, -.005, .07), (.058, .038, .125)), ((0, .015, -.01), (.056, .065, .045))):
                cloud.append((cx+rx*cos(t)*sin(v), cy+ry*cos(v), cz+rz*sin(t)*sin(v)))
    flat = [(sum(q*r for q, r in zip(c, right)), sum(q*u for q, u in zip(c, up))) for c in cloud]
    hull = convex_hull(flat)
    tip = (sum(q*r for q, r in zip((0, -.01, .195), right)), sum(q*u for q, u in zip((0, -.01, .195), up)))
    back = (sum(q*r for q, r in zip((0, .02, -.055), right)), sum(q*u for q, u in zip((0, .02, -.055), up)))
    return Path.polygon(hull).mark("toe", tip).mark("heel", back)


def convex_hull(points):
    points = sorted(set(points))
    def half(seq):
        out = []
        for q in seq:
            while len(out) >= 2 and (out[-1][0]-out[-2][0])*(q[1]-out[-2][1]) - (out[-1][1]-out[-2][1])*(q[0]-out[-2][0]) <= 0:
                out.pop()
            out.append(q)
        return out
    lower, upper = half(points), half(reversed(points))
    return lower[:-1] + upper[:-1]


def shoe_views(sole=False):
    views = sides(shoe_shape(sole=sole), shoe_shape(1, sole), shoe_shape(sole=sole), shoe_shape(-1, sole))
    if sole:
        # a sole on the ground hides once the camera looks down on it
        views.update({(yaw, 25): None for yaw in (0, 90, -180, -90)})
    else:
        # seen from above the toe drops below the ankle
        views.update({(yaw, 40): shoe_above(yaw, 40) for yaw in (0, 90, -180, -90)})
    return views


def trouser_panel(edge=.032, width=.015):
    """A shading strip from the knee (y 0) down to the foot."""
    return Path.polygon([(edge*1.22-width, -.015*SHIN), (edge*1.22, -.015*SHIN), (edge, -.985*SHIN), (edge-width, -.985*SHIN)])


def appearance():
    grip = (Path().move_to(-.042, -.025).cubic_to(-.057, .005, -.048, .04, -.038, .052)
            .line_to(-.033, .083).cubic_to(-.030, .100, -.012, .100, -.010, .084)
            .line_to(.009, .086).cubic_to(.028, .101, .042, .087, .038, .070)
            .line_to(.044, .025).cubic_to(.048, -.008, .027, -.032, 0, -.033)
            .cubic_to(-.018, -.034, -.032, -.031, -.042, -.025).close())
    parts = []
    for side in ("l", "r"):
        x = 1 if side == "l" else -1
        parts += [
            Ribbon(f"leg_{side}", [f"leg_{side}", f"knee_{side}", f"foot_{side}"], [0.058, 0.052, 0.04], fill=PANTS, root="waist"),
            Contour(f"shade_{side}", [f"knee_{side}", f"foot_{side}"], fill="#485e76", line=0, layer=f"leg_{side}",
                    clip=f"leg_{side}", view=f"foot_{side}",
                    keys=sides(trouser_panel(.032*x), trouser_panel(-.037, .020), trouser_panel(-.018*x), trouser_panel(.018, .017))),
            Contour(f"shoe_{side}", f"foot_{side}", fill="#3c454e", keys=shoe_views()),
            Contour(f"sole_{side}", f"foot_{side}", fill="#252c32", line=.35, clip=f"shoe_{side}", keys=shoe_views(True)),
            Ribbon(f"arm_{side}", [f"arm_{side}", f"elbow_{side}", f"hand_{side}"], [0.045, 0.038, 0.025], fill=SHIRT, root="body", foreshorten=1.0),
        ]
    parts += [
        Contour("waist", "pelvis", fill=PANTS, keys=sides(waist(), waist(.55))),
        Ribbon("neck", ["chest", "head"], [0.04, 0.032], fill=SKIN),
        Contour("body", ["pelvis", "chest"], fill=SHIRT, view="chest", morphs={"puff": shirt(1.08)},
                keys=sides(shirt(), shirt(.55), shirt(.95))),
        Contour("head", "head", fill=SKIN, keys=sides(head_shape(), head_shape(1), head_shape(), head_shape(-1))),
        Contour("hair", "head", fill=INK, line=0, clip="head", keys=sides(hair_shape(), hair_shape(1), hair_shape(2), hair_shape(-1))),
        Contour("eye_l", "head", fill=INK, line=0, keys=feature(eye, .065, .03, .125)),
        Contour("eye_r", "head", fill=INK, line=0, keys=feature(eye, -.065, .03, .125)),
        Contour("mouth", "head", fill=None, keys=feature(mouth(.05), 0, -.085, .113, hide=-.05),
                morphs={"smile": mouth(.06)(1, 0, -.085)}),
        Contour("nose", "head", fill=SKIN, line=.6, root="head", keys=feature(nose, 0, -.018, .165, hide=-.05)),
    ]
    for side in ("l", "r"):
        parts += [
            Contour(f"hand_{side}", f"hand_{side}", Path.ellipse(0.054, 0.057), fill=SKIN),
            Contour(f"grip_{side}", f"hand_{side}", grip, fill=SKIN, grip=True, root=f"hand_{side}"),
            Contour(f"fingers_{side}", f"hand_{side}", Path().move_to(-.013, .083).line_to(-.010, .055), fill=None, line=.35, grip=True),
        ]
    # rules across layers: what covers what wherever they overlap
    return Drawing(parts, over=[("head", "neck"), ("body", "neck"), ("hand_l", "arm_l"), ("hand_r", "arm_r"),
                                ("body", "leg_l"), ("body", "leg_r"), ("shoe_l", "leg_l"), ("shoe_r", "leg_r"),
                                ("shoe_l", "shade_l"), ("shoe_r", "shade_r"), ("body", "shade_l"), ("body", "shade_r")])


MODEL = MANNEQUIN.with_drawing(appearance()).with_poses({
    "carry": MANNEQUIN.pose("stand", arm_r=(65, 6), elbow_r=100),
})


def make(profile=False):
    hero = Actor(MODEL, squash=0, poses=keys({
        0.0: key("stand", plant="l"), 1.0: key("stand", plant="l"),
        1.45: key("carry", plant="l"), 1.8: key("carry", plant="l"), 2.75: key("stand", plant="l"),
    }), forms={"smile": keys({0.0: 0.0, 1.4: 1.0, 2.8: 0.0}), "puff": keys({0.0: 0.0, 1.5: 0.25, 2.8: 0.0})})
    support = Prop(Box(0.4, 1.0, 0.4), at=(-0.30, 0, 0.35), name="pedestal", fill="#a6af9b")
    cup = Prop(Box(0.13, 0.17, 0.13), at=(-0.30, 1.0, 0.35), name="cup", fill="#e8c77e")
    camera = Watch(pos=(3.6, 1.8, 0.65) if profile else (0.3, 1.8, 4.2), target=(-0.12, 0.95, 0.1), fov=36)
    return Shot(actors=[hero], props=[support, cup], camera=camera,
                actions=[grab(hero, "hand_r", cup, at=1.0), release(hero, "hand_r", cup, at=2.4, onto=support)],
                fps=24, length=3.0, size=(960, 720), draw_on=1,
                ground=Ground(grid=False), style=Style(line=0.016, boil=0, pressure=0, ink=INK))


def poses():
    hero = Actor(MODEL, poses=keys({0.0: "stand", 0.8: "wave_a", 1.2: "wave_b", 1.6: "wave_a", 2.0: "wave_b", 2.5: "crouch", 3.2: "stand"}),
                 forms={"smile": keys({0.0: 0.0, 0.8: 1.0, 2.2: 1.0, 3.2: 0.0}), "puff": keys({0.0: 0.0, 2.5: 0.25, 3.2: 0.0})})
    return Shot(actors=[hero], camera=Watch(pos=(0.2, 1.6, 4.1), target=(0, 1.0, 0), fov=36),
                fps=24, length=3.5, size=(960, 720), draw_on=2,
                ground=Ground(grid=False), style=Style(line=0.016, boil=0, pressure=0, ink=INK))


def flat():
    # A separate rig authored entirely with XY offsets.
    drawing = Drawing([
        # one layer: the petal, listed later, covers the stem where they meet
        Ribbon("stem", ["root", "tip"], [0.075, 0.035], fill=SHIRT, layer="flower"),
        Contour("petal", "tip", Path.ellipse(0.18, 0.12), fill="#e8c77e", layer="flower", morphs={"bloom": Path.ellipse(0.29, 0.22)}),
    ])
    model = Model("flat_flower", [Joint("root", offset=(0, 0.1)), Joint("tip", "root", offset=(0, 1.0))], drawing=drawing)
    model = model.with_poses({"left": model.pose("rest", root=(0, -20)), "right": model.pose("rest", root=(0, 20))})
    hero = Actor(model, poses=keys({0.0: "left", 1.5: "right", 3.0: "left"}),
                 forms={"bloom": keys({0.0: 0.0, 1.5: 1.0, 3.0: 0.0})})
    return Shot(actors=[hero], camera=Watch(pos=(0, 0.7, 3), target=(0, 0.7, 0), fov=40),
                fps=24, length=3, size=(800, 600), draw_on=1, style=Style(line=0.014, boil=0, pressure=0, ink=INK))


def turn():
    hero = Actor(MODEL, facing=keys({0: 0, 2: 90, 4: 180, 6: 270, 8: 360}, ease="linear"))
    return Shot(actors=[hero], camera=Watch(pos=(0, 1.45, 4.1), target=(0, 1.0, 0), fov=36),
                fps=24, length=8, size=(960, 720), draw_on=1, ground=Ground(grid=False),
                style=Style(line=.016, boil=0, pressure=0, ink=INK))


shot = make()
variants = {"profile": make(True), "poses": poses(), "flat": flat(), "turn": turn()}
