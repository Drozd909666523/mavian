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


def appearance():
    body = (Path().move_to(-0.145, -0.03).line_to(0.145, -0.03)
            .cubic_to(0.18, 0.35, 0.185, 0.82, 0.175, 1.0)
            .cubic_to(0.10, 1.10, -0.10, 1.10, -0.175, 1.0)
            .cubic_to(-0.185, 0.82, -0.18, 0.35, -0.145, -0.03).close())
    puff = (Path().move_to(-0.145, -0.03).line_to(0.145, -0.03)
            .cubic_to(0.245, 0.35, 0.215, 0.82, 0.175, 1.0)
            .cubic_to(0.10, 1.10, -0.10, 1.10, -0.175, 1.0)
            .cubic_to(-0.215, 0.82, -0.245, 0.35, -0.145, -0.03).close())
    smile = Path().move_to(-0.05, -0.065).cubic_to(-0.025, -0.095, 0.025, -0.095, 0.05, -0.065)
    grin = Path().move_to(-0.055, -0.055).cubic_to(-0.025, -0.125, 0.025, -0.125, 0.055, -0.055)
    hair = (Path().move_to(-0.18, 0.035).cubic_to(-0.24, 0.15, -0.12, 0.25, -0.035, 0.21)
            .line_to(0.05, 0.265).line_to(0.055, 0.21)
            .cubic_to(0.19, 0.23, 0.215, 0.12, 0.175, 0.06)
            .cubic_to(0.09, 0.13, -0.09, 0.11, -0.18, 0.035).close())
    grip = Path.polygon([(-0.062, -0.04), (0.03, -0.052), (0.062, -0.015), (0.058, 0.045), (-0.03, 0.058), (-0.064, 0.015)])
    parts = []
    for side in ("l", "r"):
        parts += [
            Ribbon(f"leg_{side}", [f"leg_{side}", f"knee_{side}", f"foot_{side}"], [0.072, 0.058, 0.043], fill=PANTS),
            Ribbon(f"shoe_{side}", [f"foot_{side}", f"toe_{side}"], [0.047, 0.035], fill=INK),
            Ribbon(f"arm_{side}", [f"arm_{side}", f"elbow_{side}", f"hand_{side}"], [0.052, 0.044, 0.034], fill=SKIN),
        ]
    parts += [
        Ribbon("neck", ["chest", "head"], [0.045, 0.035], fill=SKIN),
        Contour("body", "pelvis", body, end="chest", fill=SHIRT, depth=0.003, morphs={"puff": puff}),
        Contour("head", "head", Path.ellipse(0.185, 0.205), orient=("chest", "head"), fill=SKIN, depth=0.007),
        Contour("hair", "head", hair, orient=("chest", "head"), fill=INK, depth=0.011),
        Contour("eye_l", "head", Path.ellipse(0.014, 0.025, center=(-0.065, 0.018)), orient=("chest", "head"), fill=INK, line=0, depth=0.014),
        Contour("eye_r", "head", Path.ellipse(0.014, 0.025, center=(0.065, 0.018)), orient=("chest", "head"), fill=INK, line=0, depth=0.014),
        Contour("mouth", "head", smile, orient=("chest", "head"), fill=None, depth=0.015, morphs={"smile": grin}),
    ]
    for side in ("l", "r"):
        parts.append(Contour(f"hand_{side}", f"hand_{side}", Path.ellipse(0.044, 0.05), fill=SKIN, depth=0.002, variants={"grip": grip}))
    return Drawing(parts, over=[("head", "neck"), ("hair", "head"), ("eye_l", "head"), ("eye_r", "head"),
                                ("mouth", "head"), ("hand_l", "arm_l"), ("hand_r", "arm_r"),
                                ("body", "leg_l"), ("body", "leg_r"), ("shoe_l", "leg_l"), ("shoe_r", "leg_r")])


MODEL = MANNEQUIN.with_drawing(appearance()).with_poses({
    "carry": MANNEQUIN.pose("stand", arm_r=(65, 6), elbow_r=100),
})


def make(profile=False):
    hero = Actor(MODEL, squash=0, poses=keys({
        0.0: key("stand", plant="l"), 1.0: key("stand", plant="l"),
        1.45: key("carry", plant="l"), 1.8: key("carry", plant="l"), 2.75: key("stand", plant="l"),
    }), forms={"smile": keys({0.0: 0.0, 1.4: 1.0, 2.8: 0.0}), "puff": keys({0.0: 0.0, 1.5: 0.7, 2.8: 0.0})},
        drawings={"hand_r": keys({0.98: "grip", 2.45: "default"})})
    support = Prop(Box(0.4, 1.0, 0.4), at=(-0.30, 0, 0.35), name="pedestal", fill="#a6af9b")
    cup = Prop(Box(0.13, 0.17, 0.13), at=(-0.30, 1.0, 0.35), name="cup", fill="#e8c77e")
    camera = Watch(pos=(3.6, 1.8, 0.65) if profile else (0.3, 1.8, 4.2), target=(-0.12, 0.95, 0.1), fov=36)
    return Shot(actors=[hero], props=[support, cup], camera=camera,
                actions=[grab(hero, "hand_r", cup, at=1.0), release(hero, "hand_r", cup, at=2.4, onto=support)],
                fps=24, length=3.0, size=(960, 720), draw_on=1,
                ground=Ground(grid=False), style=Style(line=0.016, boil=0, pressure=0, ink=INK))


def poses():
    hero = Actor(MODEL, poses=keys({0.0: "stand", 0.8: "wave_a", 1.2: "wave_b", 1.6: "wave_a", 2.0: "wave_b", 2.5: "crouch", 3.2: "stand"}),
                 forms={"smile": keys({0.0: 0.0, 0.8: 1.0, 2.2: 1.0, 3.2: 0.0}), "puff": keys({0.0: 0.0, 2.5: 1.0, 3.2: 0.0})})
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


shot = make()
variants = {"profile": make(True), "poses": poses(), "flat": flat()}
