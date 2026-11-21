"""Write a model's poses as joint frames for export.py --poses.

    mavian py tools/character/mh/poses.py tools/character/mh/ren.json [pose ...]

Every joint's rest and posed position and the world rotation from rest to pose
(engine frame, actor scale 1), for all of the model's poses or the ones named:
out/characters/<name>/poses.json.
"""
import importlib
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]


def main():
    recipe = json.loads(Path(sys.argv[1]).read_text())
    sys.path.insert(0, str(ROOT / "assets"))
    model = importlib.import_module(recipe["name"]).MODEL
    wanted = sys.argv[2:] or recipe.get("check_poses", [])
    rest = model.joint_frames()
    out = {}
    for name in wanted:
        pose = model.joint_frames(name)
        out[name] = {j: {"rest": list(rest[j][0]), "pose": list(pose[j][0]),
                         "delta": (np.array(pose[j][1]) @ np.array(rest[j][1]).T).tolist()} for j in rest}
    path = ROOT / "out" / "characters" / recipe["name"] / "poses.json"
    path.write_text(json.dumps(out))
    print("wrote", path.relative_to(ROOT), "poses:", ", ".join(out))
    sys.stdout.flush()


if __name__ == "__main__":
    main()
