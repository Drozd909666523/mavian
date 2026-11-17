"""A complete character loaded from editable, labelled SVG turnaround pages.

The SVG files are the source of joint positions, shapes and drawing rules.
This module supplies hierarchy, poses and optional contact-owned finger details.
"""
from pathlib import Path as FilePath
from mavian import Contour, Drawing, Model, Path, Projection

SKIN = "#dba27b"
INK = "#30343a"

PARENTS = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
for side in ("l", "r"):
    PARENTS.update({f"arm_{side}": "chest", f"elbow_{side}": f"arm_{side}", f"hand_{side}": f"elbow_{side}",
                    f"leg_{side}": "pelvis", f"knee_{side}": f"leg_{side}", f"foot_{side}": f"knee_{side}", f"toe_{side}": f"foot_{side}"})


ASSET_DIR = FilePath(__file__).resolve().parent
FILES = {-180:"back",-135:"left_back",-90:"left",-45:"left_front",0:"front",45:"right_front",90:"right",135:"right_back"}
PROJECTIONS = {angle:Projection.from_svg(ASSET_DIR / f"projection_{name}.svg") for angle,name in FILES.items()}
MODEL = Model.from_projections("projection_hero", PARENTS, PROJECTIONS,
                               feet=[("l","foot_l","toe_l"),("r","foot_r","toe_r")],shadow=.28)
MODEL = MODEL.with_poses({
    "wave": MODEL.pose("rest", arm_l=(-150,12), elbow_l=35),
    "crouch": MODEL.pose("rest", spine=-20, leg=(55,3), knee=-95, foot=40, arm=(-35,12), elbow=40),
})


def grip_overlays():
    # Contact-owned details are separate from the static orthographic pages.
    grip = (Path().move_to(-.04,-.025).cubic_to(-.05,.005,-.045,.04,-.034,.06)
            .line_to(-.03,.085).cubic_to(-.02,.105,-.01,.095,0,.083)
            .cubic_to(.025,.10,.04,.085,.037,.06).line_to(.04,.02)
            .cubic_to(.045,-.015,.015,-.035,-.04,-.025).close())
    return Drawing([Contour("grip_r","hand_r",grip,fill=SKIN,grip=True,root="hand_r",depth=.008)])
