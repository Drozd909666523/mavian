"""Compare a model's blended views with the true views of its source solids.

    mavian py tools/character/mh/compare.py tools/character/mh/ren.json [--model MODEL_8] [--pitch] [--tag name]
    mavian py tools/character/mh/compare.py --summary out/characters/ren/compare-name.csv

The model (assets/<name>.py) is built from a few drawn pages; the solids that
produced them give the true outline of every part at any angle. For each view
of a yaw grid (7.5 degree steps; with --pitch also at -30 and +30 degrees) and
each part this measures:
- IoU: overlap of the filled shapes (1 is perfect);
- distance: mean distance between the outlines, both ways, in millimetres
  at the character's scale (1.75 m tall).
A part present in one only counts as IoU 0. Writes
out/characters/<name>/compare[-tag].csv and prints a summary.
"""
import csv
import importlib
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pages
from solids import basis, project

ROOT = Path(__file__).resolve().parents[3]
PX = 1500.0


def fill(polys, x0, y1, w, h):
    image = Image.new("1", (w, h), 0)
    draw = ImageDraw.Draw(image)
    for poly in polys:
        draw.polygon([((x - x0) * PX, (y1 - y) * PX) for x, y in poly], fill=1)
    return np.array(image, dtype=bool)


def dense(poly, step=0.002):
    """Points along a closed polygon every 'step' metres."""
    out = []
    for a, b in zip(poly, poly[1:] + poly[:1]):
        n = max(int(np.hypot(b[0] - a[0], b[1] - a[1]) / step), 1)
        for k in range(n):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return np.array(out)


def mean_distance(a, b):
    pa, pb = dense(a), dense(b)
    d = np.sqrt(((pa[:, None, :] - pb[None, :, :]) ** 2).sum(axis=2))
    return 0.5 * (d.min(axis=1).mean() + d.min(axis=0).mean())


def measure(truth, drawn):
    """IoU and mean outline distance (metres) of two polygons."""
    xs = [p[0] for p in truth + drawn]
    ys = [p[1] for p in truth + drawn]
    x0, y1 = min(xs) - 0.005, max(ys) + 0.005
    w, h = int((max(xs) - x0) * PX) + 8, int((y1 - min(ys)) * PX) + 8
    a, b = fill([truth], x0, y1, w, h), fill([drawn], x0, y1, w, h)
    union = (a | b).sum()
    return (a & b).sum() / union if union else 1.0, mean_distance(truth, drawn)


def main():
    args = sys.argv[1:]
    if args[0] == "--summary":
        # re-read an earlier run: mavian py compare.py --summary out/.../compare.csv
        with open(args[1]) as f:
            rows = [(float(r["pitch"]), float(r["yaw"]), r["part"], float(r["iou"]), float(r["distance_mm"]), r["note"]) for r in csv.DictReader(f)]
        summary(rows, list(dict.fromkeys(r[2] for r in rows)))
        sys.stdout.flush()
        return
    recipe = json.loads(Path(args[0]).read_text())
    model_name = args[args.index("--model") + 1] if "--model" in args else "MODEL"
    tag = args[args.index("--tag") + 1] if "--tag" in args else ""
    sys.path.insert(0, str(ROOT / "assets"))
    model = getattr(importlib.import_module(recipe["name"]), model_name)
    solids, joints = pages.load(recipe)
    parts = [p for p in model.drawing_parts if "@" not in p]
    pitches = (-30, 0, 30) if "--pitch" in args else (0,)
    rows = []
    for pitch in pitches:
        for k in range(48):
            yaw = -180 + 7.5 * k
            view = basis(yaw, pitch)
            truth = pages.shapes_in(recipe, solids, view)
            for part in parts:
                got = model.outline(part, yaw, pitch)
                drawn = None
                if got is not None:
                    joint, points = got
                    o = project(joints[joint], view)
                    drawn = [(o[0] + x, o[1] + y) for x, y in points]
                if part not in truth and drawn is None:
                    continue
                if part not in truth or drawn is None or len(drawn) < 3:
                    rows.append((pitch, yaw, part, 0.0, float("nan"), "presence"))
                    continue
                iou, dist = measure(truth[part], drawn)
                rows.append((pitch, yaw, part, iou, dist * 1000, ""))
        print(f"pitch {pitch}: done", file=sys.stderr)
    out = ROOT / "out" / "characters" / recipe["name"] / (f"compare-{tag}.csv" if tag else "compare.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["pitch", "yaw", "part", "iou", "distance_mm", "note"])
        w.writerows(rows)
    print(f"{model_name}: {len(rows)} part views, written to {out.relative_to(ROOT)}")
    summary(rows, parts)
    sys.stdout.flush()


def summary(rows, parts):
    """Per part, then per yaw."""
    print(f"{'part':10s} {'IoU mean':>8s} {'IoU min':>8s} {'at yaw':>7s} {'dist mm':>8s} {'worst mm':>8s}")
    for part in parts:
        r = [x for x in rows if x[2] == part]
        if not r:
            continue
        ious = np.array([x[3] for x in r])
        dists = np.array([x[4] for x in r if x[4] == x[4]])
        worst = min(r, key=lambda x: x[3])
        print(f"{part:10s} {ious.mean():8.3f} {ious.min():8.3f} {worst[1]:7.1f} {dists.mean() if len(dists) else float('nan'):8.1f} {dists.max() if len(dists) else float('nan'):8.1f}")
    allious = np.array([x[3] for x in rows])
    alld = np.array([x[4] for x in rows if x[4] == x[4]])
    print(f"{'all':10s} {allious.mean():8.3f} {allious.min():8.3f} {'':7s} {alld.mean():8.1f} {alld.max():8.1f}")
    print("per yaw (pitch 0): mean IoU over parts")
    line = []
    for k in range(48):
        yaw = -180 + 7.5 * k
        r = [x[3] for x in rows if x[0] == 0 and x[1] == yaw]
        line.append(f"{yaw:+.1f}:{np.mean(r):.2f}")
    for i in range(0, 48, 8):
        print("  " + "  ".join(line[i:i + 8]))
    sys.stdout.flush()


if __name__ == "__main__":
    main()
