"""Ren: a test character drawn on SVG pages (assets/ren_*.svg).

The pages are generated from a MakeHuman character (CC0 body, clothes and hair
from the MakeHuman system assets) by tools/character/mh: export.py builds it in
Blender, pages.py draws orthographic views. Unlike hand-drawn pages, the same
solids give the true view at any angle (`pages.py --grid`), to measure how well
the engine blends between pages.
"""
from pathlib import Path as FilePath
from mavian import Drawing, Model, Projection

INK = "#2b2a33"
ASSET_DIR = FilePath(__file__).resolve().parent
MAIN = {0: "front", 90: "right", -180: "back", -90: "left"}
QUARTER = {45: "right_front", -45: "left_front", 135: "right_back", -135: "left_back"}
# eighth views of the shoes (their toe tapers as it turns), the head's outline
# and the far eye
EIGHTH = {a * s: f"{'right' if s > 0 else 'left'}{a:05.1f}".replace(".", "_") for a in (22.5, 67.5, 112.5, 157.5) for s in (1, -1)}
PARENTS = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
for side in ("l", "r"):
    PARENTS.update({f"arm_{side}": "chest", f"elbow_{side}": f"arm_{side}", f"hand_{side}": f"elbow_{side}",
                    f"leg_{side}": "pelvis", f"knee_{side}": f"leg_{side}", f"foot_{side}": f"knee_{side}",
                    f"toe_{side}": f"foot_{side}"})
FEET = [("l", "foot_l", "toe_l"), ("r", "foot_r", "toe_r")]


# Partial pitch rows for the head, hands, hips and shirt, in degrees. From
# below the thighs hide the shirt's hem fast past 15 degrees and hardly before:
# a row at -15 keeps the hem whole near eye level.
ROWS = (-60, -30, -15, 30, 60)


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
    """Selected three-quarter views, with the hips and shirt on tilted rows."""
    return {(angle, p): Projection.from_svg(ASSET_DIR / f"ren_{name}_parts{f'_pitch{p:+d}' if p else ''}.svg")
            for p in (0,) + ROWS for angle, name in names.items()}


def fine(names):
    """Eighth views of the parts in the recipe's fine_parts, level and on the rows."""
    return {(angle, p): Projection.from_svg(ASSET_DIR / f"ren_{name}_fine{f'_pitch{p:+d}' if p else ''}.svg")
            for p in (0,) + ROWS for angle, name in names.items()}


# A row of their own for the shoes: from a little above eye level the toe
# dips fast, too fast to blend between the level row and the one at 30.
SHOE_ROWS = (15,)


def shoe_rows():
    return {(angle, p): Projection.from_svg(ASSET_DIR / f"ren_{name}{kind}_pitch{p:+d}.svg")
            for p in SHOE_ROWS for names, kind in ((MAIN, ""), (QUARTER, "_parts"), (EIGHTH, "_fine"))
            for angle, name in names.items()}


def rows(names):
    return {k: v for p in (0,) + ROWS for k, v in pages(names, p).items()}


# The far eye and brow over the face fill: near profile the cheek's fill,
# blended between pages, covers them where the pages still show them.
FEATURES_OVER_FACE = Drawing([], over=[(f"{feature}_{side}", "face") for feature in ("eye", "iris", "brow") for side in ("l", "r")])
MODEL = poses(Model.from_projections("ren", PARENTS, {**rows(MAIN), **parts(QUARTER), **fine(EIGHTH), **shoe_rows()},
                                     overlays=FEATURES_OVER_FACE, feet=FEET, shadow=.3))
MODEL_LEVEL = poses(Model.from_projections("ren_level", PARENTS, pages(MAIN), feet=FEET, shadow=.3))
MODEL_8 = poses(Model.from_projections("ren_8", PARENTS, {**pages(MAIN), **pages(QUARTER)}, feet=FEET, shadow=.3))
