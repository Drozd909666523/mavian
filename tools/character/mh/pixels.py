"""Compare what is seen: per pixel, which part shows in the engine's frame and
in the true view.

    mavian py tools/character/mh/pixels.py tools/character/mh/ren.json [--model MODEL_8] [--tag name] [--step 7.5] [--pose name]

Renders the model turning on the spot through the engine's debug layer of part
ids, seen from 25 m (nearly orthographic, 800 px per metre), and paints the
true pages of the same views in their drawing order. Per view:
- silhouette IoU: the character against the background;
- agreement: of the pixels where either shows the character, the share where
  the same colour shows (parts of one fill, such as the jeans' waist and a leg,
  look alike); also by part. Edge pixels of the anti-aliased frame are left out;
and per part the IoU of the region where it shows. With --pose the model takes
one of its poses and the truth comes from solids-<pose>.npz (export.py --poses);
the engine stands the posed figure on the ground, so the truth is shifted to
the engine's silhouette first (the shift is reported). Writes
out/characters/<name>/pixels[-tag].csv and, for every 45 degrees, a picture
(the true labels are cached per pose in out/characters/<name>/truth-cache;
poses can run in parallel, each renders its own shot)
pixels[-tag]/yaw<yaw>.png: truth | engine | colour mismatches in red.
"""
import csv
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
W, H, PX = 1000, 1600, 800.0      # frame size, pixels per metre
CENTRE_Y = 0.9                     # page height at the frame's centre
DISTANCE = 25.0                    # near enough for the depth buffer to tell a
                                   # forearm from the torso, far enough to be
                                   # nearly orthographic (scale within 1.2%)


def palette(count):
    """The debug layer's colour of part id 1..count (gpu/src/shader.wgsl, shade)."""
    out = []
    for a in range(1, count + 1):
        h = (a * 2654435761) % 2 ** 32
        out.append([round((((h >> s) & 255) / 255 * 0.6 + 0.35) * 255) for s in (8, 16, 24)])
    return np.array(out, dtype=np.int32)


def decode(png, colours):
    """Part index per pixel (-1 background, -2 undecided edge)."""
    rgb = np.asarray(Image.open(png).convert("RGB"), dtype=np.int32)
    d = ((rgb[:, :, None, :] - colours[None, None, :, :]) ** 2).sum(axis=3)
    best = d.argmin(axis=2)
    out = np.where(d.min(axis=2) <= 12, best, -2)
    paper = np.array([[245, 240, 230], [233, 228, 218]])
    bg = (((rgb[:, :, None, :] - paper[None, None]) ** 2).sum(axis=3).min(axis=2)) <= 300
    out[bg & (out == -2)] = -1
    return out


def truth_labels(recipe, solids, view, names):
    shapes = pages.shapes_in(recipe, solids, view)
    merged = pages.merged(recipe, solids)
    image = Image.new("I", (W, H), -1)
    draw = ImageDraw.Draw(image)
    for name in pages.draw_order(recipe, merged, shapes, view):
        # a part that rises under another (the shoe's fill under the hem) only
        # stands in for what the true view has there: the truth has none
        if name in names and not recipe["pages"]["parts"][name].get("rise"):
            draw.polygon([(W / 2 + x * PX, H / 2 - (y - CENTRE_Y) * PX) for x, y in shapes[name]], fill=names.index(name))
    return np.asarray(image, dtype=np.int32)


def truth_cache(recipe, pose, names, step):
    """Where the true labels of one pose live: they depend only on the solids,
    the page recipe and the frame, not on the engine, so a run after an engine
    change reuses them."""
    solids = ROOT / "out" / "characters" / recipe["name"] / (f"solids-{pose}.npz" if pose else "solids.npz")
    stat = solids.stat()
    key = json.dumps([pages.truth_key(recipe), names, step, W, H, PX, CENTRE_Y, stat.st_size, stat.st_mtime_ns], sort_keys=True)
    digest = hashlib.sha1(key.encode()).hexdigest()[:12]
    return ROOT / "out" / "characters" / recipe["name"] / "truth-cache" / f"pixels-{pose or 'rest'}-{digest}.npz"


def main():
    args = sys.argv[1:]
    recipe = json.loads(Path(args[0]).read_text())
    model_name = args[args.index("--model") + 1] if "--model" in args else "MODEL"
    tag = args[args.index("--tag") + 1] if "--tag" in args else ""
    step = float(args[args.index("--step") + 1]) if "--step" in args else 7.5
    pose = args[args.index("--pose") + 1] if "--pose" in args else None
    out = ROOT / "out" / "characters" / recipe["name"]
    tag = "-".join(x for x in (tag, pose) if x)
    pics = out / (f"pixels-{tag}" if tag else "pixels")
    pics.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(ROOT / "assets"))
    model = getattr(importlib.import_module(recipe["name"]), model_name)
    names = list(model.drawing_parts)
    count = int(round(360 / step))
    # the engine's frames: frame k faces k * step, seen as page yaw -k * step
    # one shot per pose, so poses can run side by side; rendered to out/<shot>
    stem = f"{recipe['name']}-pixels-{pose or 'rest'}"
    shot = pics / f"{stem}.py"
    fov = 2 * math.degrees(math.atan(H / PX / 2 / DISTANCE))
    posed = f", poses=keys({{0: {pose!r}, {count}: {pose!r}}})" if pose else ""
    shot.write_text(
        "import sys\n"
        f"sys.path.insert(0, {str(ROOT / 'assets')!r})\n"
        f"from {recipe['name']} import {model_name} as MODEL\n"
        "from mavian import Actor, Ground, Shot, Style, Watch, keys\n"
        f"hero = Actor(MODEL, facing=keys({{0: 0, {count}: 360}}, ease='linear'){posed})\n"
        f"shot = Shot(actors=[hero], camera=Watch(pos=(0, {CENTRE_Y}, {DISTANCE}), target=(0, {CENTRE_Y}, 0), fov={fov!r}),"
        f" size=({W}, {H}), fps=1, length={count}, draw_on=1, ground=Ground(grid=False), style=Style(boil=0, pressure=0))\n")
    subprocess.run([str(ROOT / "target" / "release" / "mavian"), "render", str(shot),
                    "--layers", "ids", "--no-video"], check=True, stdout=subprocess.DEVNULL)
    frames = ROOT / "out" / stem / "png"
    cache = truth_cache(recipe, pose, names, step)
    cached = dict(np.load(cache)) if cache.exists() else None
    solids, joints = (None, None) if cached else pages.load(recipe, pose)
    fresh = {}
    colours = palette(len(names))
    fills = [recipe["pages"]["parts"].get(n, {}).get("fill", n) for n in names]
    fill_of = np.array([sorted(set(fills)).index(f) for f in fills])
    rows, part_rows, shifts = [], [], []
    for k in range(count):
        facing = k * step
        yaw = ((-facing + 180) % 360) - 180
        if cached is not None:
            truth = cached[f"yaw{k}"]
        else:
            truth = truth_labels(recipe, solids, basis(yaw, 0), names)
            fresh[f"yaw{k}"] = truth.astype(np.int16)
        engine = decode(frames / f"{k:04d}.png", colours)
        known = engine != -2
        if pose:
            # stand the truth where the engine put the figure: match silhouette centroids
            jt, it = np.nonzero(truth >= 0)
            je, ie = np.nonzero(engine >= 0)
            dj, di = int(round(je.mean() - jt.mean())), int(round(ie.mean() - it.mean()))
            truth = np.roll(np.roll(truth, dj, 0), di, 1)
            shifts.append((dj, di))
        fg_t, fg_e = truth >= 0, engine >= 0
        sil = (fg_t & fg_e & known).sum() / max(((fg_t | fg_e) & known).sum(), 1)
        either = (fg_t | fg_e) & known
        agree_part = ((truth == engine) & either).sum() / max(either.sum(), 1)
        tc, ec = fill_of[np.clip(truth, 0, None)], fill_of[np.clip(engine, 0, None)]
        tc[truth < 0], ec[engine < 0] = -1, -1
        agree = ((tc == ec) & either).sum() / max(either.sum(), 1)
        rows.append((yaw, sil, agree, agree_part))
        if abs(yaw / 45 - round(yaw / 45)) < 1e-9:
            mismatch = either & (tc != ec)
        for i, name in enumerate(names):
            a, b = (truth == i) & known, (engine == i) & known
            union = (a | b).sum()
            if union:
                part_rows.append((yaw, name, (a & b).sum() / union, int(a.sum()), int(b.sum())))
            paint = lambda lab: np.where(lab[:, :, None] >= 0, colours[np.clip(lab, 0, None)], 255).astype(np.uint8)
            diff = np.full((H, W, 3), 255, np.uint8)
            diff[either] = (200, 200, 200)
            diff[mismatch] = (220, 30, 30)
            pic = np.concatenate([paint(truth), paint(np.where(engine == -2, -1, engine)), diff], axis=1)
            Image.fromarray(pic).resize((3 * W // 2, H // 2)).save(pics / f"yaw{yaw:+06.1f}.png")
    if fresh:
        cache.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(cache, **fresh)
    with open(out / (f"pixels-{tag}.csv" if tag else "pixels.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["yaw", "part", "iou", "truth_px", "engine_px"])
        w.writerows(part_rows)
    if shifts:
        print(f"truth shifted by {np.mean([s[0] for s in shifts]) / PX * 1000:.0f} mm down, {np.mean([s[1] for s in shifts]) / PX * 1000:.0f} mm right on average")
    print(f"{model_name}{' ' + pose if pose else ''}: silhouette IoU {np.mean([r[1] for r in rows]):.3f}, agreement by colour {np.mean([r[2] for r in rows]):.3f}, by part {np.mean([r[3] for r in rows]):.3f}")
    print("per yaw: agreement by colour")
    line = [f"{r[0]:+.1f}:{r[2]:.2f}" for r in sorted(rows)]
    for i in range(0, len(line), 8):
        print("  " + "  ".join(line[i:i + 8]))
    print(f"{'part':10s} {'IoU':>6s} {'min':>6s} {'at yaw':>7s}  (area-weighted over views)")
    for name in names:
        r = [x for x in part_rows if x[1] == name]
        if r:
            weights = np.array([x[3] + x[4] for x in r], dtype=float)
            ious = np.array([x[2] for x in r])
            worst = min(r, key=lambda x: x[2])
            print(f"{name:10s} {np.average(ious, weights=weights):6.3f} {ious.min():6.3f} {worst[0]:7.1f}")
    print("pictures in", pics.relative_to(ROOT))
    sys.stdout.flush()


if __name__ == "__main__":
    main()
