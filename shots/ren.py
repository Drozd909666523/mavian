"""Ren (pages generated from a MakeHuman character) turning and posing.

`turn` uses the four main pages only; `turn8` adds the three-quarter pages;
`high` and `low` turn him under a camera above and below; `turn-<pose>` turns him
in one of his poses; `poses` goes through them.
"""
import sys
from pathlib import Path as FilePath
sys.path.insert(0, str(FilePath(__file__).resolve().parent.parent / "assets"))
from ren import INK, MODEL, MODEL_8
from mavian import Actor, Ground, Shot, Style, Watch, keys

STYLE = Style(ink=INK, line=.008, boil=0, pressure=0)


def turn(model=MODEL, height=1.2, pose=None):
    posed = {"poses": keys({0: pose, 8: pose})} if pose else {}
    hero = Actor(model, facing=keys({0: 0, 2: 90, 4: 180, 6: 270, 8: 360}, ease="linear"), **posed)
    return Shot(actors=[hero], camera=Watch(pos=(0, height, 5.2), target=(0, 0.92, 0), fov=24),
                size=(800, 1000), fps=24, length=8, draw_on=1, ground=Ground(grid=False), style=STYLE)


def poses():
    hero = Actor(MODEL, poses=keys({0: "rest", .8: "relaxed", 1.6: "wave", 2.4: "guard", 3.2: "crouch", 4: "rest"}),
                 facing=keys({0: 0, 2: 0, 4: 35}))
    return Shot(actors=[hero], camera=Watch(pos=(0, 1.2, 5.2), target=(0, 0.92, 0), fov=24),
                size=(800, 1000), fps=24, length=4, draw_on=1, ground=Ground(grid=False), style=STYLE)


shot = turn()
variants = {"turn8": turn(MODEL_8), "high": turn(height=3.4), "low": turn(height=0.3), "poses": poses(),
            **{f"turn-{p}": turn(pose=p) for p in ("relaxed", "wave", "guard", "crouch", "look", "bow")}}
