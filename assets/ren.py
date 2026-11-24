"""Ren: a test character drawn on SVG pages (assets/ren_*.svg).

The pages are generated from a MakeHuman character (CC0 body, clothes and hair
from the MakeHuman system assets) by tools/character/mh: export.py builds it in
Blender, pages.py draws orthographic views. Unlike hand-drawn pages, the same
solids give the true view at any angle (`pages.py --grid`), to measure how well
the engine blends between pages.
"""
from pathlib import Path as FilePath
from mavian import Model, Projection

INK = "#2b2a33"
ASSET_DIR = FilePath(__file__).resolve().parent
MAIN = {0: "front", 90: "right", -180: "back", -90: "left"}
QUARTER = {45: "right_front", -45: "left_front", 135: "right_back", -135: "left_back"}
PARENTS = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
for side in ("l", "r"):
    PARENTS.update({f"arm_{side}": "chest", f"elbow_{side}": f"arm_{side}", f"hand_{side}": f"elbow_{side}",
                    f"leg_{side}": "pelvis", f"knee_{side}": f"leg_{side}", f"foot_{side}": f"knee_{side}",
                    f"toe_{side}": f"foot_{side}"})
FEET = [("l", "foot_l", "toe_l"), ("r", "foot_r", "toe_r")]


ROWS = (-60, -30, 30, 60)   # pitch rows of pages, degrees (+: seen from above); they are
                            # partial: the head and the hands only (recipe pages.rows),
                            # the three-quarter pages the hands only


def pages(names, pitch=0):
    if pitch == 0:
        return {angle: Projection.from_svg(ASSET_DIR / f"ren_{name}.svg") for angle, name in names.items()}
    return {(angle, pitch): Projection.from_svg(ASSET_DIR / f"ren_{name}_pitch{pitch:+d}.svg") for angle, name in names.items()}


def poses(model):
    return model.with_poses({
        "relaxed": model.pose("rest", arm=(0, -14)),
        "wave": model.pose("rest", arm_l=(0, 120), elbow_l=(0, 80), arm_r=(0, -14)),
        "guard": model.pose("rest", arm=(0, 75), elbow=(0, 120)),
        "crouch": model.pose("rest", spine=14, leg=(38, 0), knee=70, foot=-32, arm=(25, -12), elbow=40),
        "look": model.pose("rest", neck=(0, 0, 20), head=(12, 0, 25)),
        "bow": model.pose("rest", spine=25, chest=15, arm=(-20, 0)),
    })


def parts(names):
    """Partial three-quarter pages, level and in the rows: the hands only
    (recipe pages.quarter_parts)."""
    return {(angle, p): Projection.from_svg(ASSET_DIR / f"ren_{name}_parts{f'_pitch{p:+d}' if p else ''}.svg")
            for p in (0,) + ROWS for angle, name in names.items()}


def rows(names):
    return {k: v for p in (0,) + ROWS for k, v in pages(names, p).items()}


MODEL = poses(Model.from_projections("ren", PARENTS, {**rows(MAIN), **parts(QUARTER)}, feet=FEET, shadow=.3))
MODEL_LEVEL = poses(Model.from_projections("ren_level", PARENTS, pages(MAIN), feet=FEET, shadow=.3))
MODEL_8 = poses(Model.from_projections("ren_8", PARENTS, {**pages(MAIN), **pages(QUARTER)}, feet=FEET, shadow=.3))
