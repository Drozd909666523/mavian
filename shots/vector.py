"""Projection-authored vector characters, continuous forms and discrete drawings.

The main scene uses a stock motion/contact rig with an independent vector
appearance. The flat variant defines a character using only XY joint offsets
and paths. No authored meshes, 3D vertices or skin weights appear in this file.
"""
from mavian import (
    MANNEQUIN, Actor, Box, Contour, Drawing, Ground, Joint, Model, Path,
    Prop, Ribbon, Shot, Style, Watch, grab, key, keys, release,
)

SKIN = "#e4b18b"
SHIRT = "#769e94"
PANTS = "#566c85"
INK = "#30363c"


def smooth_outline(points):
    path = Path().move_to(*points[0])
    n = len(points)
    for i in range(n):
        a,b,c,d=points[(i-1)%n],points[i],points[(i+1)%n],points[(i+2)%n]
        path=path.cubic_to(b[0]+(c[0]-a[0])/6,b[1]+(c[1]-a[1])/6,c[0]-(d[0]-b[0])/6,c[1]-(d[1]-b[1])/6,*c)
    return path.close()


def head_shape(side=0):
    from math import cos, sin, tau
    points=[(.185*cos(tau*i/12),.205*sin(tau*i/12)) for i in range(12)]
    if side:
        points=[(.145,.005),(.13,.08),(.07,.17),(-.015,.21),(-.105,.19),(-.15,.11),
                (-.16,.01),(-.14,-.10),(-.075,-.175),(.02,-.20),(.10,-.14),(.14,-.065)]
        if side<0:
            points=[(-points[(6-i)%12][0],points[(6-i)%12][1]) for i in range(12)]
    return smooth_outline(points)


def hair_shape(side=0):
    points=[(.18,.06),(.19,.16),(.07,.23),(-.01,.22),(-.13,.23),(-.195,.14),(-.18,.06),(0,.11)]
    if abs(side)==1:
        points=[(.10,.11),(.11,.19),(.025,.23),(-.035,.22),(-.13,.21),(-.16,.14),(-.14,.065),(-.035,.12)]
        if side<0:
            points=[(-points[(6-i)%8][0],points[(6-i)%8][1]) for i in range(8)]
    elif side==2:
        points=[(.17,-.06),(.185,.12),(.08,.23),(-.015,.22),(-.13,.23),(-.18,.12),(-.16,-.08),(0,-.12)]
    return smooth_outline(points)


def waist(width=1.0):
    return Path.polygon([(-.16*width,.035),(.16*width,.035),(.15*width,-.10),(-.15*width,-.10)])


def shirt(width=1.0):
    return (Path().move_to(-.145 * width, -.03).line_to(.145 * width, -.03)
            .cubic_to(.16 * width, .35, .19 * width, .82, .18 * width, 1.0)
            .cubic_to(.10 * width, 1.08, -.10 * width, 1.08, -.18 * width, 1.0)
            .cubic_to(-.19 * width, .82, -.16 * width, .35, -.145 * width, -.03).close())


def mouth_side(sign):
    return Path().move_to(-.011,0).cubic_to(-.004,-.004,.004,-.004,.011,0)


def nose_shape(side=0):
    from math import cos, sin, tau
    points=[(.009*cos(tau*i/8),.018*sin(tau*i/8)-.005) for i in range(8)]
    if side:
        points=[(.014,-.005),(.005,.006),(-.031,.026),(-.043,.019),(-.042,-.01),(-.031,-.025),(0,-.022),(.013,-.015)]
        if side<0:
            points=[(-points[(4-i)%8][0],points[(4-i)%8][1]) for i in range(8)]
    return smooth_outline(points)


def shoe_shape(side=0, sole=False):
    points=[(.058,.015),(.054,.050),(.034,.073),(0,.080),(-.034,.073),(-.054,.050),
            (-.058,.015),(-.054,-.035),(-.035,-.065),(0,-.075),(.035,-.065),(.054,-.035)]
    if side:
        points=[(.195,.007),(.180,.038),(.115,.052),(.015,.075),(-.035,.068),(-.047,.044),
                (-.050,.008),(-.048,-.026),(-.015,-.032),(.070,-.034),(.155,-.032),(.189,-.020)]
        if side<0:
            points=[(-points[(6-i)%12][0],points[(6-i)%12][1]) for i in range(12)]
    if sole:
        points=[(side*.065+(x-side*.065)*.82,(y+.035)*.16-.023) for x,y in points]
    return smooth_outline(points)


def trouser_panel(edge=.032, width=.015):
    return Path.polygon([(edge-width,.015),(edge,.015),(edge*1.22,.985),(edge*1.22-width,.985)])


def appearance():
    body = shirt()
    puff = shirt(1.08)
    smile = Path().move_to(-.05,0).cubic_to(-.025,-.03,.025,-.03,.05,0)
    grin = Path().move_to(-.06,0).cubic_to(-.03,-.03,.03,-.03,.06,0)
    hair = hair_shape()
    grip = (Path().move_to(-.042,-.025).cubic_to(-.057,.005,-.048,.04,-.038,.052)
            .line_to(-.033,.083).cubic_to(-.030,.100,-.012,.100,-.010,.084)
            .line_to(.009,.086).cubic_to(.028,.101,.042,.087,.038,.070)
            .line_to(.044,.025).cubic_to(.048,-.008,.027,-.032,0,-.033)
            .cubic_to(-.018,-.034,-.032,-.031,-.042,-.025).close())
    parts = []
    for side in ("l", "r"):
        parts += [
            Ribbon(f"leg_{side}", [f"leg_{side}", f"knee_{side}", f"foot_{side}"], [0.058, 0.052, 0.04], fill=PANTS, root="waist", covered_by=["body", f"shoe_{side}"]),
            Contour(f"calf_shade_{side}", f"foot_{side}", trouser_panel(), end=f"knee_{side}", fill="#485e76", line=0, depth=.001,
                    clip=f"leg_{side}", covered_by=["body", f"shoe_{side}"], view_joint=f"foot_{side}",
                    views={-90:trouser_panel(-.018,.017),90:trouser_panel(.037,.020),-180:trouser_panel(-.018,.015)}),
            Contour(f"thigh_shade_{side}", f"knee_{side}", trouser_panel(.040,.017), end=f"leg_{side}", fill="#485e76", line=0, depth=.001,
                    clip=f"leg_{side}", covered_by=["body", f"shoe_{side}"], view_joint=f"leg_{side}",
                    views={-90:trouser_panel(-.02,.020),90:trouser_panel(.045,.025),-180:trouser_panel(-.02,.018)}),
            Contour(f"shoe_{side}", f"foot_{side}", shoe_shape(), fill="#3c454e", depth=.003,
                    views={-90:shoe_shape(1),90:shoe_shape(-1),-180:shoe_shape()}),
            Contour(f"sole_{side}", f"foot_{side}", shoe_shape(sole=True), fill="#252c32", line=.35, depth=.005, frame=f"shoe_{side}",
                    views={-90:shoe_shape(1,True),90:shoe_shape(-1,True),-180:shoe_shape(sole=True)}),
            Ribbon(f"arm_{side}", [f"arm_{side}", f"elbow_{side}", f"hand_{side}"], [0.045, 0.038, 0.025], fill=SHIRT, root="body", foreshorten=1.0, covered_by=[f"hand_{side}",f"grip_{side}"]),
        ]
    parts += [
        Contour("waist", "pelvis", waist(), fill=PANTS, views={-90:waist(.55),90:waist(.55),-180:waist()}, view_joint="pelvis", covered_by=["body"]),
        Ribbon("neck", ["chest", "head"], [0.04, 0.032], fill=SKIN, covered_by=["body"]),
        Contour("body", "pelvis", body, end="chest", fill=SHIRT, depth=0.003, morphs={"puff": puff}, views={-90: shirt(.55), 90: shirt(.55), -180: shirt(.95)}, view_joint="chest"),
        Contour("head", "head", head_shape(), orient=("chest", "head"), fill=SKIN, depth=0.007, views={-90: head_shape(1), 90: head_shape(-1), -180: head_shape()}),
        Contour("hair", "head", hair, orient=("chest", "head"), fill=INK, line=0, depth=0.011, frame="head", views={-90: hair_shape(1), 90: hair_shape(-1), -180: hair_shape(2)}),
        Contour("eye_l", "head", Path.ellipse(.014,.025), fill=INK, line=0, depth=.014, frame="head", at=(-.065,.03), forward=.125,
                views={90:Path.ellipse(.009,.024),-90:Path.ellipse(.009,.024)}, visible=(-110,75)),
        Contour("eye_r", "head", Path.ellipse(.014,.025), fill=INK, line=0, depth=.014, frame="head", at=(.065,.03), forward=.125,
                views={90:Path.ellipse(.009,.024),-90:Path.ellipse(.009,.024)}, visible=(-75,110)),
        Contour("mouth", "head", smile, fill=None, depth=.015, frame="head", at=(0,-.085), forward=.113,
                morphs={"smile":grin}, views={-90:mouth_side(1),90:mouth_side(-1)}, visible=(-110,110)),
        Contour("nose", "head", nose_shape(), fill=SKIN, line=.6, depth=.009, frame="head", clip_to_frame=False,
                at=(0,-.018), forward=.165, root="head", views={-90:nose_shape(1),90:nose_shape(-1)}, visible=(-105,105)),
        Contour("nose_mark", "head", Path().move_to(0,.01).cubic_to(0,0,-.008,-.01,0,-.011),
                fill=None, line=.45, depth=.013, frame="head", clip_to_frame=False, at=(0,-.018), forward=.165, visible=(-70,70)),
    ]
    for side in ("l", "r"):
        parts += [
            Contour(f"hand_{side}", f"hand_{side}", Path.ellipse(0.054, 0.057), fill=SKIN, depth=0.002),
            Contour(f"grip_{side}", f"hand_{side}", grip, fill=SKIN, depth=.004, grip=True, root=f"hand_{side}"),
            Contour(f"fingers_{side}", f"hand_{side}", Path().move_to(-.013,.083).line_to(-.010,.055),
                    fill=None, line=.35, depth=.006, grip=True),
        ]
    return Drawing(parts, over=[("head", "neck"), ("body", "neck"), ("hair", "head"), ("eye_l", "head"), ("eye_r", "head"),
                                ("mouth", "head"), ("nose", "head"), ("nose_mark", "head"), ("hand_l", "arm_l"), ("hand_r", "arm_r"),
                                ("body", "leg_l"), ("body", "leg_r"), ("shoe_l", "leg_l"), ("shoe_r", "leg_r"),
                                ("sole_l", "shoe_l"), ("sole_r", "shoe_r"),
                                ("calf_shade_l", "leg_l"), ("calf_shade_r", "leg_r"),
                                ("thigh_shade_l", "leg_l"), ("thigh_shade_r", "leg_r"),
                                ("fingers_l", "grip_l"), ("fingers_r", "grip_r")])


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
        Ribbon("stem", ["root", "tip"], [0.075, 0.035], fill=SHIRT),
        Contour("petal", "tip", Path.ellipse(0.18, 0.12), fill="#e8c77e", depth=0.002,
                morphs={"bloom": Path.ellipse(0.29, 0.22)}),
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
