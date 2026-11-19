"""Kai turning, posing and handling a mug.

`turn` uses the four main pages only; `turn8` adds the three-quarter pages.
"""
import sys
from pathlib import Path as FilePath
sys.path.insert(0, str(FilePath(__file__).resolve().parent.parent / "assets"))
from kai import INK, MAIN, MODEL, MODEL_8, pages
from cup import mug
from mavian import MANNEQUIN, Actor, Box, Ground, Prop, Shot, Style, Watch, grab, key, keys, release

STYLE = Style(ink=INK, line=.008, boil=0, pressure=0)


def turn(model=MODEL):
    hero = Actor(model, facing=keys({0: 0, 2: 90, 4: 180, 6: 270, 8: 360}, ease="linear"))
    return Shot(actors=[hero], camera=Watch(pos=(0, 1.2, 5.2), target=(0, 0.92, 0), fov=24),
                size=(800, 1000), fps=24, length=8, draw_on=1, ground=Ground(grid=False), style=STYLE)


def poses():
    hero = Actor(MODEL, poses=keys({0: "rest", .8: "relaxed", 1.6: "wave", 2.4: "guard", 3.2: "crouch", 4: "rest"}),
                 facing=keys({0: 0, 2: 0, 4: 35}))
    return Shot(actors=[hero], camera=Watch(pos=(0, 1.2, 5.2), target=(0, 0.92, 0), fov=24),
                size=(800, 1000), fps=24, length=4, draw_on=1, ground=Ground(grid=False), style=STYLE)


def cup(profile=False, model=MODEL, rest="rest"):
    hero = Actor(model, poses=keys({0: key(rest, plant="l"), 1: key(rest, plant="l"), 1.45: key("carry", plant="l"),
                                     1.8: key("carry", plant="l"), 2.75: key(rest, plant="l")}))
    stand = Prop(Box(.4, .95, .4), at=(-.36, 0, .36), name="stand", fill="#a6af9b")
    mug_prop = mug((-.36, .95, .36), turn=45, name="mug")
    camera = Watch(pos=(1.7, 1.35, .55) if profile else (-.1, 1.35, 1.9), target=(-.24, 1.08, .24), fov=34)
    return Shot(actors=[hero], props=[stand, mug_prop], camera=camera,
                actions=[grab(hero, "hand_r", mug_prop, at=1), release(hero, "hand_r", mug_prop, at=2.4, onto=stand)],
                size=(900, 800), fps=24, length=3, draw_on=1, ground=Ground(grid=False), style=STYLE)


def dressed():
    """The same pages on the stock mannequin rig: its proportions, poses, proxies
    and contacts (its hand proxy is a ball, so it takes a box by its side)."""
    model = MANNEQUIN.with_projections(pages(MAIN)).with_poses({"carry": MANNEQUIN.pose("stand", arm_r=(65, 6), elbow_r=100)})
    hero = Actor(model, poses=keys({0: key("stand", plant="l"), 1: key("stand", plant="l"), 1.45: key("carry", plant="l"),
                                     1.8: key("carry", plant="l"), 2.75: key("stand", plant="l")}))
    stand = Prop(Box(.4, 1, .4), at=(-.30, 0, .35), name="stand", fill="#a6af9b")
    box = Prop(Box(.13, .17, .13), at=(-.30, 1, .35), name="box", fill="#e8c77e")
    return Shot(actors=[hero], props=[stand, box], camera=Watch(pos=(3.6, 1.8, .65), target=(-.12, .95, .1), fov=36),
                actions=[grab(hero, "hand_r", box, at=1), release(hero, "hand_r", box, at=2.4, onto=stand)],
                size=(900, 800), fps=24, length=3, draw_on=1, ground=Ground(grid=False), style=STYLE)


shot = turn()
variants = {"turn8": turn(MODEL_8), "poses": poses(), "cup": cup(), "cup-profile": cup(True), "dressed": dressed()}
