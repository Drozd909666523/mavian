"""One picture per pose to look at: the true view, the engine's frame and their
difference, from five sides.

    mavian py tools/character/mh/sheet.py tools/character/mh/ren.json [--facings 0,45,...] [pose ...]

Without poses: rest and every pose in the recipe's check_poses. Rows: truth
(pages drawn from the solids, solids-<pose>.npz for a pose), engine (the
model's frame, paint and lines), difference (pixels whose colour differs, in
red; outlines in dark grey are left out). Columns: facing 0, 45, 90, 135, 180 degrees. Writes
out/characters/<name>/sheets/<pose>.png.
"""
import hashlib
import importlib
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import pages
from solids import basis

ROOT = Path(__file__).resolve().parents[3]
PX = 800.0                       # pixels per metre
W, H = 960, 1560                 # the page's viewBox (-0.6 -1.9 1.2 1.95) at PX
DISTANCE = 25.0
FACINGS = (0, 45, 90, 135, 180)
PAPER = np.array([245, 240, 230])


def figure_mask(rgb, background):
    """The figure: neither paper nor the engine's grey ground shadow."""
    c = rgb.astype(int)
    paperish = np.abs(c - background).sum(axis=2) <= 40
    shadow = (c.max(axis=2) - c.min(axis=2) < 24) & (c.sum(axis=2) > 560)
    return ~(paperish | shadow)


def shifted(a, dj, di, fill):
    """a moved by (dj, di) pixels, the uncovered border filled (no wrap-around)."""
    out = np.empty_like(a)
    out[...] = fill
    h, w = a.shape[:2]
    out[max(dj, 0):h + min(dj, 0), max(di, 0):w + min(di, 0)] = a[max(-dj, 0):h + min(-dj, 0), max(-di, 0):w + min(-di, 0)]
    return out


def main():
    args = sys.argv[1:]
    recipe = json.loads(Path(args[0]).read_text())
    facings = FACINGS
    if "--facings" in args:
        i = args.index("--facings")
        facings = tuple(float(x) for x in args[i + 1].split(","))
        args = args[:i] + args[i + 2:]
    model = "MODEL"
    if "--model" in args:
        i = args.index("--model")
        model = args[i + 1]
        args = args[:i] + args[i + 2:]
    poses = args[1:] or ["rest"] + recipe.get("check_poses", [])
    name = recipe["name"]
    out = ROOT / "out" / "characters" / name / "sheets"
    out.mkdir(parents=True, exist_ok=True)
    fov = 2 * math.degrees(math.atan(1600 / PX / 2 / DISTANCE))
    for pose in poses:
        last = len(facings) - 1
        posed = "" if pose == "rest" else f", poses=keys({{0: {pose!r}, {max(last, 1)}: {pose!r}}})"
        turns = ", ".join(f"{k}: {f!r}" for k, f in enumerate(facings))
        tagged = pose if facings == FACINGS else f"{pose}-" + "_".join(f"{f:g}" for f in facings)
        if model != "MODEL":
            tagged += "-" + model.lower()
        stem = f"{name}-sheet-{tagged}"   # one shot per pose: poses can run side by side
        shot = out / f"{stem}.py"
        shot.write_text(
            "import sys\n"
            f"sys.path.insert(0, {str(ROOT / 'assets')!r})\n"
            f"from {name} import {model} as MODEL, INK\n"
            "from mavian import Actor, Ground, Shot, Style, Watch, keys\n"
            f"hero = Actor(MODEL, facing=keys({{{turns}}}, ease='linear'){posed})\n"
            f"shot = Shot(actors=[hero], camera=Watch(pos=(0, 0.9, {DISTANCE}), target=(0, 0.9, 0), fov={fov!r}),"
            f" size=(1000, 1600), fps=1, length={len(facings)}, draw_on=1, ground=Ground(grid=False), style=Style(ink=INK, line=.008, boil=0, pressure=0))\n")
        subprocess.run([str(ROOT / "target" / "release" / "mavian"), "render", str(shot), "--no-video"],
                       check=True, stdout=subprocess.DEVNULL)
        solids_file = ROOT / "out" / "characters" / name / ("solids.npz" if pose == "rest" else f"solids-{pose}.npz")
        stat = solids_file.stat()
        digest = hashlib.sha1(json.dumps([pages.truth_key(recipe), W, H, stat.st_size, stat.st_mtime_ns], sort_keys=True).encode()).hexdigest()[:12]
        cache = ROOT / "out" / "characters" / name / "truth-cache" / f"sheet-{pose}-{digest}"
        missing = [f for f in facings if not (cache / f"{f:g}.png").exists()]
        solids, joints = pages.load(recipe, None if pose == "rest" else pose) if missing else (None, None)
        cells = []
        for k, facing in enumerate(facings):
            png = cache / f"{facing:g}.png"
            if not png.exists():
                cache.mkdir(parents=True, exist_ok=True)
                svg = cache / f"{facing:g}.svg"
                tree = pages.view_page(recipe, solids, joints, -facing, 0, pose)
                # the page's width/height attributes do not share its viewBox's aspect: draw at PX
                tree.getroot().set("width", str(W))
                tree.getroot().set("height", str(H))
                tree.write(svg, encoding="utf-8", xml_declaration=True)
                subprocess.run(["rsvg-convert", "-w", str(W), "-h", str(H), "-b", "#f5f0e6", str(svg), "-o", str(png)], check=True)
            truth = np.asarray(Image.open(png).convert("RGB"))
            engine = np.asarray(Image.open(ROOT / "out" / stem / "png" / f"{k:04d}.png").convert("RGB"))[:H, 20:20 + W]
            # the engine stands a posed figure on the ground: move the truth onto it
            mt, me = figure_mask(truth, PAPER), figure_mask(engine, PAPER)
            jt, it = np.nonzero(mt)
            je, ie = np.nonzero(me)
            dj, di = int(round(je.mean() - jt.mean())), int(round(ie.mean() - it.mean()))
            truth = shifted(truth, dj, di, PAPER)
            mt = shifted(mt, dj, di, False)
            # outlines are drawn differently (width, taper): fills are compared
            ink = (truth.astype(int).sum(axis=2) < 250) | (engine.astype(int).sum(axis=2) < 250)
            differ = (np.abs(truth.astype(int) - engine.astype(int)).sum(axis=2) > 60) & (mt | me) & ~ink
            diff = np.full_like(engine, 255)
            diff[mt | me] = (205, 205, 205)
            diff[ink & (mt | me)] = (150, 150, 150)
            diff[differ] = (220, 30, 30)
            cells.append((truth, engine, diff, (differ.sum() / max((mt | me).sum(), 1))))
        rows = [np.concatenate([c[r] for c in cells], axis=1) for r in range(3)]
        sheet = Image.fromarray(np.concatenate(rows, axis=0)).resize((len(facings) * W // 3, H))
        draw = ImageDraw.Draw(sheet)
        cw, ch = W // 3, H // 3
        for r, label in enumerate(("truth", "engine", "difference")):
            draw.text((6, r * ch + 6), label, fill=(60, 60, 60))
        for k, facing in enumerate(facings):
            draw.text((k * cw + cw - 70, 6), f"{facing:g} deg", fill=(60, 60, 60))
            draw.text((k * cw + cw - 70, 2 * ch + 6), f"{100 * cells[k][3]:.1f}% differ", fill=(160, 20, 20))
        sheet.save(out / f"{tagged}.png")
        print("wrote", (out / f"{tagged}.png").relative_to(ROOT))
        sys.stdout.flush()


if __name__ == "__main__":
    main()
