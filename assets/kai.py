"""Kai: an original test character drawn on SVG pages (assets/kai_*.svg).

The four main pages (front, right, back, left) are enough to build him;
`MODEL_8` also reads the four three-quarter pages, to compare what drawn
three-quarter views add over blending.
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


def pages(names):
    return {angle: Projection.from_svg(ASSET_DIR / f"kai_{name}.svg") for angle, name in names.items()}


def poses(model):
    return model.with_poses({
        "relaxed": model.pose("rest", arm=(0, -18)),
        "wave": model.pose("rest", arm_l=(0, 120), elbow_l=(0, 80), arm_r=(0, -18)),
        "guard": model.pose("rest", arm=(0, 75), elbow=(0, 120)),
        "crouch": model.pose("rest", spine=-14, leg=(38, 0), knee=-70, foot=32, arm=(-25, -12), elbow=40),
        "carry": model.pose("rest", arm_r=(28, 10), elbow_r=70),
    })


MODEL = poses(Model.from_projections("kai", PARENTS, pages(MAIN), feet=FEET, shadow=.3))
MODEL_8 = poses(Model.from_projections("kai_8", PARENTS, {**pages(MAIN), **pages(QUARTER)}, feet=FEET, shadow=.3))
