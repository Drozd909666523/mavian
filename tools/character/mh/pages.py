"""Drawn pages from exported character solids (tools/character/mh/export.py).

    python3 tools/character/mh/pages.py tools/character/mh/ren.json            # main pages
    python3 tools/character/mh/pages.py tools/character/mh/ren.json --quarter  # plus three-quarter pages
    python3 tools/character/mh/pages.py tools/character/mh/ren.json --grid     # reference views in out/
    python3 tools/character/mh/pages.py tools/character/mh/ren.json --quarter --rows -60,-30,30,60  # also pitch rows
    python3 tools/character/mh/pages.py tools/character/mh/ren.json --quarter-parts  # three-quarter views of some parts

Each page is an orthographic view. A part is drawn one of two ways:
- "full": its whole silhouette; the engine's layers and draw order cover it;
- "visible": only where it is the nearest surface among the parts of its group
  (hair around a face, eyes in their sockets, a sleeve over an arm), which is
  what an illustrator draws for features that wrap around their base;
- "against": a list of parts from other groups that trim it where they are
  nearer (the skin of the neck under a collar).
"lift" (metres) moves a part's solids towards the camera when visibility is
decided, so it wins over another part sharing its surface (the lips, also part
of the head). "solid" draws a part from another part's solids: the whole head under the hair
and, over the hair, the face where the skin shows. "close" (metres) fills
notches in a part's outline, such as the hair's cut around an ear drawn as
its own part: a notch has no counterpart between views and only slides.
"hidden_by" lists parts of other groups that also hide a "visible" part (the
neck under the jaw: seen from behind and below, the lips are nearest among the
head's parts only through the opening of the neck).
"hidden_by_below" adds occluders only on views from below. For a shirt
hem, the part can carry overlap with the trousers on a level page and show
only the exposed fabric when seen under their waist.
"row_quarter_parts" adds selected parts to three-quarter pages off eye level.
"yaw_parts" adds parts to the three-quarter and eighth pages at one yaw
either side only, by its absolute value in degrees: the far eye, seen to
70 degrees, on the 45 and 67.5 pages, the head's outline on the 22.5 pages.
"tube" builds a part's solid as a tube of rings along a bone (see tube_solid).
"absorb" lists parts drawn under this one (the arm under its sleeve) whose
thin strips beside it, up to 2 x ABSORB wide, it covers: hidden by a third
part on the page (the shirt at the armpit), they show once that one moves;
they also follow other joints as this part does.
"smooth" (metres) is the outline's smoothing (a Gaussian along it), half of
"clean" by default: a neck an artist draws as a smooth tube, not the
skin's small folds and steps.
"clean" (metres) opens and closes a part's mask by that radius and smooths
its outline: fitted clothes have small folds and slivers a drawing would not.
Pure Python with numpy and Pillow.
"""
import json
import multiprocessing
import os
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from solids import basis, ccw, curves, ends, extremes, project, simplify, trace

ROOT = Path(__file__).resolve().parents[3]
MAIN = {0: "front", 90: "right", -180: "back", -90: "left"}
QUARTERS = {45: "right_front", -45: "left_front", 135: "right_back", -135: "left_back"}
# eighth views between the main and three-quarter ones (see --fine-parts)
EIGHTHS = {a * s: f"{'right' if s > 0 else 'left'}{a:05.1f}".replace(".", "_") for a in (22.5, 67.5, 112.5, 157.5) for s in (1, -1)}
# How far each layer sits behind its neighbours where they meet, metres: the
# neck behind the head, a leg behind the jacket's hem, a boot behind the trousers.
INSETS = {"head": 0.0, "neck": 0.025, "torso": 0.012, "pelvis": 0.012, "arm": 0.02, "hand": 0.035, "leg": 0.04, "foot": 0.06}


def follow_fits(recipe):
    """How much parts follow other chains near their joints, fitted to the skin
    weights by export.py: {part: [[joint, radius, strength], ...]}."""
    data = np.load(ROOT / "out" / "characters" / recipe["name"] / "solids.npz")
    return json.loads(str(data["follow"])) if "follow" in data.files else {}


def load(recipe, pose=None):
    """Part solids and joints at rest, or in a pose exported with export.py --poses.
    Parts with a "tube" get their solid built from it (see tube_solid)."""
    data = np.load(ROOT / "out" / "characters" / recipe["name"] / (f"solids-{pose}.npz" if pose else "solids.npz"))
    solids = {k[5:]: data[k].astype(np.float64) for k in data.files if k.startswith("part:")}
    joints = json.loads(str(data["joints"]))
    for name, part in recipe["pages"]["parts"].items():
        if part.get("tube"):
            solids[name] = tube_solid(part["tube"], joints)
    return solids, joints


def tube_solid(tube, joints, segments=32):
    """Triangles of a closed tube along the bone from "joint" towards "toward":
    each ring (h, rx, rz) sits h metres along the bone, an ellipse with radius
    rx across (the body's x) and rz front to back. A shoe's shaft: a round
    lineless fill from inside the shoe up under the trouser hem, so hem and shoe
    never part over paper whatever the view, with no corners of its own."""
    origin = np.array(joints[tube["joint"]])
    axis = np.array(joints[tube["toward"]]) - origin
    axis /= np.linalg.norm(axis)
    across = np.array([1.0, 0.0, 0.0]) - axis[0] * axis
    across /= np.linalg.norm(across)
    front = np.cross(across, axis)
    a = np.arange(segments + 1) * 2 * np.pi / segments
    rings = [origin + h * axis + rx * np.cos(a)[:, None] * across + rz * np.sin(a)[:, None] * front
             for h, rx, rz in tube["rings"]]
    tris = []
    for lo, hi in zip(rings, rings[1:]):
        for i in range(segments):
            tris += [(lo[i], lo[i + 1], hi[i]), (hi[i], lo[i + 1], hi[i + 1])]
    return np.array(tris)


def flat(tris, view):
    """Screen x, y and depth (towards the camera) of every triangle corner."""
    right, up, toward = (np.array(v) for v in view)
    return tris @ right, tris @ up, tris @ toward


class Raster:
    """A pixel grid over a page region, metres to pixels."""

    def __init__(self, x0, y1, x1, y0, px):
        self.x0, self.y1, self.px = x0, y1, px
        self.w = int((x1 - x0) * px) + 3
        self.h = int((y1 - y0) * px) + 3

    def pixel(self, x, y):
        return (x - self.x0) * self.px, (self.y1 - y) * self.px

    def page(self, i, j):
        return (self.x0 + i / self.px, self.y1 - j / self.px)

    def coverage(self, tris, view):
        sx, sy, _ = flat(tris, view)
        image = Image.new("L", (self.w, self.h), 0)
        draw = ImageDraw.Draw(image)
        for xs, ys in zip(sx, sy):
            draw.polygon([self.pixel(x, y) for x, y in zip(xs, ys)], fill=255, outline=255)
        return np.array(image) > 127

    def nearest(self, sets, view, lifts=None):
        """Index of the nearest set per pixel (-1: empty), by z-buffer; 'lifts'
        moves sets towards the camera (metres) to win ties with shared surface."""
        depth = np.full((self.h, self.w), -np.inf)
        owner = np.full((self.h, self.w), -1, dtype=np.int32)
        jj, ii = np.mgrid[0:self.h, 0:self.w]
        for index, tris in enumerate(sets):
            sx, sy, sz = flat(tris, view)
            if lifts:
                sz = sz + lifts[index]
            px, py = self.pixel(sx, sy)
            for (ax, bx, cx), (ay, by, cy), (az, bz, cz) in zip(px, py, sz):
                i0, i1 = int(max(min(ax, bx, cx), 0)), int(min(max(ax, bx, cx), self.w - 1)) + 1
                j0, j1 = int(max(min(ay, by, cy), 0)), int(min(max(ay, by, cy), self.h - 1)) + 1
                if i1 <= i0 or j1 <= j0:
                    continue
                area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
                if abs(area) < 1e-12:
                    continue
                x = ii[j0:j1, i0:i1] + 0.5
                y = jj[j0:j1, i0:i1] + 0.5
                w1 = ((x - ax) * (cy - ay) - (cx - ax) * (y - ay)) / area
                w2 = ((bx - ax) * (y - ay) - (x - ax) * (by - ay)) / area
                w0 = 1 - w1 - w2
                inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
                z = w0 * az + w1 * bz + w2 * cz
                d = depth[j0:j1, i0:i1]
                o = owner[j0:j1, i0:i1]
                win = inside & (z > d)
                d[win] = z[win]
                o[win] = index
        return owner


def largest(mask):
    """The largest 8-connected blob of a mask (run-length labelling)."""
    parent = {}

    def find(a):
        while parent.setdefault(a, a) != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    runs, previous = [], []
    for j in range(mask.shape[0]):
        row = mask[j]
        if not row.any():
            previous = []
            continue
        edges = np.flatnonzero(np.diff(np.concatenate(([0], row.view(np.int8), [0]))))
        current = []
        for a, b in zip(edges[::2], edges[1::2]):
            label = len(runs)
            runs.append((j, a, b))
            find(label)
            for (pa, pb, pl) in previous:
                if pa <= b and pb >= a:   # touching, diagonals included
                    parent[find(pl)] = find(label)
            current.append((a, b, label))
        previous = current
    if not runs:
        return mask
    sizes = {}
    for label, (j, a, b) in enumerate(runs):
        root = find(label)
        sizes[root] = sizes.get(root, 0) + b - a
    best = max(sizes, key=sizes.get)
    out = np.zeros_like(mask)
    for label, (j, a, b) in enumerate(runs):
        if find(label) == best:
            out[j, a:b] = True
    return out


def gaussian_smooth(points, sigma):
    """Smooth a closed traced outline (pixel-dense points) along its length."""
    pts = np.array(points, dtype=float)
    n = len(pts)
    if sigma <= 0 or n < 8:
        return points
    k = int(3 * sigma)
    w = np.exp(-0.5 * (np.arange(-k, k + 1) / sigma) ** 2)
    w /= w.sum()
    out = np.zeros_like(pts)
    for i, wi in zip(range(-k, k + 1), w):
        out += wi * np.roll(pts, -i, axis=0)
    return [tuple(p) for p in out]


def contour(mask, raster, eps, smooth=0.0):
    mask = largest(mask)
    js, is_ = np.nonzero(mask)
    if len(js) < 6:
        return None
    k = np.argmin(js * mask.shape[1] + is_)
    inside = lambda x, y: 0 <= x < raster.w and 0 <= y < raster.h and mask[y, x]
    points = [raster.page(x + 0.5, y + 0.5) for x, y in trace(inside, (int(is_[k]), int(js[k])))]
    if len(points) < 3:
        return None
    points = gaussian_smooth(points, smooth * raster.px)
    points = ccw(simplify(points, eps))
    # a sliver (a part seen edge-on) is no drawing: under 4 mm^2 or fewer
    # than three distinct points
    area = 0.5 * abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1])))
    if len(set(points)) < 3 or area < 4e-6:
        return None
    return points


ABSORB = 0.006   # metres, see "absorb"
PAGE_SETS = ("rows", "quarter_parts", "row_quarter_parts", "fine_parts", "part_rows", "yaw_parts")   # which pages hold which parts: not the truth


def truth_key(recipe):
    """The part of a recipe the true views depend on (for caches)."""
    return {k: v for k, v in recipe["pages"].items() if k not in PAGE_SETS}


def merged(recipe, solids):
    """Solids per drawn part: a part's "solid" names another part's solids, or a
    list of them joined (the head with the lips, so they stay inside its outline)."""
    out = dict(solids)
    for name, part in recipe["pages"]["parts"].items():
        source = part.get("solid")
        if source:
            names = [source] if isinstance(source, str) else source
            if all(n in solids for n in names):
                out[name] = np.concatenate([solids[n] for n in names])
    return out


def shapes_in(recipe, solids, view):
    """Every part's outline in one view (page coordinates), absent parts left out."""
    spec = recipe["pages"]
    px = spec.get("pixels_per_metre", 2500.0)
    eps = spec.get("simplify", 0.0006)
    shapes = {}
    masks = {}
    groups = {}
    solids = merged(recipe, solids)
    for name, part in spec["parts"].items():
        if name in solids:
            groups.setdefault(part.get("group", name), []).append(name)
    for group, names in groups.items():
        allpts = np.concatenate([solids[n] for n in names])
        sx, sy, _ = flat(allpts, view)
        pad = 0.01
        raster = Raster(sx.min() - pad, sy.max() + pad, sx.max() + pad, sy.min() - pad, spec["parts"][names[0]].get("pixels", px))
        owner = None
        for name in names:
            part = spec["parts"][name]
            if part.get("against"):
                # trimmed where parts of other groups cover it (skin under a collar)
                others = [n for n in part["against"] if n in solids]
                sub = Raster(raster.x0, raster.y1, 0, 0, raster.px)
                sub.w, sub.h = raster.w, raster.h
                mask = sub.nearest([solids[name]] + [solids[n] for n in others], view) == 0
                if part.get("tuck"):
                    # it goes on down under what covers it by this much
                    # (metres): a neck drawn on below the collar, so the
                    # shirt's edge and the neck's need not meet exactly between
                    # views. Straight down only: the part's solids reach on
                    # into the shoulders, and a flare there puts corners on
                    # the neck's sides between views
                    mask = extend_down(mask, int(round(part["tuck"] * raster.px)))
                if part.get("clean"):
                    r = int(round(part["clean"] * raster.px))
                    mask = closing(opening(mask, r), r)
                outline = contour(mask, raster, eps, part.get("smooth", part.get("clean", 0.0) * 0.5))
                if outline:
                    shapes[name] = outline
                continue
            if part.get("mode", "full") == "full":
                mask = raster.coverage(solids[name], view)
            else:
                hidden_by = part.get("hidden_by", [])
                if view[2][1] < 0.0:
                    hidden_by = hidden_by + part.get("hidden_by_below", [])
                own = bool(part.get("ignore") or hidden_by)
                if owner is None or own:
                    # parts of other groups that hide it go last: ties on a
                    # shared surface stay with the group
                    others = [n for n in names if n not in part.get("ignore", [])]
                    others += [n for n in hidden_by if n in solids and n not in others]
                    owner_names = others
                    owner = raster.nearest([solids[n] for n in others], view, [spec["parts"][n].get("lift", 0.0) for n in others])
                mask = owner == owner_names.index(name)
                min_px = part.get("min_pixels", 12)
                if mask.sum() < min_px:
                    continue
                if own:
                    owner = None
            if part.get("close"):
                mask = closing(mask, int(round(part["close"] * raster.px)))
            if part.get("clean"):
                # small spikes off and notches in a fitted garment's outline go
                # (opening, then closing), then the outline is smoothed along
                r = int(round(part["clean"] * raster.px))
                mask = closing(opening(mask, r), r)
            for other in part.get("absorb", []):
                # thin strips of a part under this one that stick out beside it
                # (the arm by a sleeve at the armpit, hidden by the shirt on the
                # page, bare once the shirt moves): this part covers them
                if other in masks:
                    rest = masks[other] & ~mask
                    mask = mask | (rest & ~opening(rest, int(round(ABSORB * raster.px))))
            masks[name] = mask
            outline = contour(mask, raster, eps, part.get("smooth", part.get("clean", 0.0) * 0.5))
            if outline:
                shapes[name] = outline
    return shapes


def opening(mask, radius):
    """Morphological opening: removes spikes and slivers thinner than 2 * radius."""
    return ~closing(~np.pad(mask, 1), radius)[1:-1, 1:-1] if radius >= 1 else mask


def extend_down(mask, length):
    """A part going on down under what covers it, by 'length' pixels: its two
    sides continue straight in the direction they had just above the cut. A
    straight drop put a kink where a slanted side met it, and the kink sat at
    the collar's height, which differs between views: blended, it crept up
    the neck as the figure turned."""
    rows = np.nonzero(mask.any(axis=1))[0]
    if len(rows) < 12 or length < 1:
        return mask
    top, bottom = int(rows[0]), int(rows[-1])
    height = bottom - top
    left = np.array([np.argmax(r) for r in mask[top:bottom + 1]]) .astype(float)
    right = np.array([len(r) - 1 - np.argmax(r[::-1]) for r in mask[top:bottom + 1]]).astype(float)
    filled = mask[top:bottom + 1].any(axis=1)
    js = np.arange(top, bottom + 1)
    # the sides over a stretch above the bottom (the collar cuts the last rows)
    near = filled & (js >= bottom - 0.4 * height) & (js <= bottom - 0.1 * height)
    if near.sum() < 4:
        return mask
    fl = np.polyfit(js[near], left[near], 1)
    fr = np.polyfit(js[near], right[near], 1)
    out = mask.copy()
    start = int(bottom - 0.1 * height)
    for j in range(start, min(bottom + length + 1, mask.shape[0])):
        a, b = int(round(np.polyval(fl, j))), int(round(np.polyval(fr, j)))
        if b > a:
            out[j, max(a, 0):min(b, mask.shape[1] - 1) + 1] = True
    return out


def dilate(mask, radius):
    """Grow a mask by radius pixels (octagonal kernel)."""
    if radius < 1:
        return mask
    pad = radius + 1
    m = np.pad(mask, pad)
    for k in range(radius):
        shifts = ((1, 0), (-1, 0), (0, 1), (0, -1)) if k % 2 == 0 else [(dj, di) for dj in (-1, 0, 1) for di in (-1, 0, 1)]
        n = m.copy()
        for dj, di in shifts:
            n = n | np.roll(np.roll(m, dj, 0), di, 1)
        m = n
    return m[pad:-pad, pad:-pad]


def closing(mask, radius):
    """Morphological closing with an octagonal kernel: fills notches narrower
    than 2 * radius (the hair cut around an ear, drawn as its own part)."""
    if radius < 1:
        return mask
    pad = 2 * radius + 2
    m = np.pad(mask, pad)

    def step(m, k, grow):
        shifts = ((1, 0), (-1, 0), (0, 1), (0, -1)) if k % 2 == 0 else [(dj, di) for dj in (-1, 0, 1) for di in (-1, 0, 1)]
        n = m.copy()
        for dj, di in shifts:
            moved = np.roll(np.roll(m, dj, 0), di, 1)
            n = n | moved if grow else n & moved
        return n
    for k in range(radius):
        m = step(m, k, True)
    for k in range(radius):
        m = step(m, k, False)
    return m[pad:-pad, pad:-pad]


def support_marks(points, count):
    """Marks at the outline's farthest points in 'count' screen directions
    (offset half a step so flat tops and sides do not tie). The same directions
    on every page give correspondence that slides with the silhouette as it
    turns, instead of arc length that spins the outline around."""
    pts = []
    for a, b in zip(points, points[1:] + points[:1]):   # dense: marks between vertices too
        n = max(int(np.hypot(b[0] - a[0], b[1] - a[1]) / 0.0005), 1)
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
    pts = np.array(pts)
    n = len(pts)
    gap = max(1, min(8, n // (2 * count)))   # marks at least 4 mm apart where it fits
    first = int(np.argmax(pts @ np.array([np.cos(np.pi / count), np.sin(np.pi / count)])))
    pts = np.roll(pts, -first, axis=0)
    order = [0]
    for k in range(1, count):
        a = 2 * np.pi * (k + 0.5) / count
        # the farthest point in this direction among those still left in order,
        # leaving room for the remaining marks
        lo, hi = order[-1] + gap, n - (count - k) * gap
        if hi < lo:
            return {}   # too short to mark (a sliver); a page the model reads then fails to load, naming it
        order.append(lo + int(np.argmax(pts[lo:hi + 1] @ np.array([np.cos(a), np.sin(a)]))))
    return {f"s{k:02d}": tuple(pts[o]) for k, o in enumerate(order)}


def radial_marks(points, count):
    """Marks where 'count' rays from the middle of the outline's box (scaled to
    a square, offset half a step) cross it. Unlike the farthest points, which
    jump across a waist (a shoe's sole) as it turns, these stay spread along
    straight and hollow stretches, so like stretches of two pages blend."""
    q = np.asarray(points, dtype=float)
    centre, radii = (q.min(0) + q.max(0)) / 2, np.maximum((q.max(0) - q.min(0)) / 2, 1e-9)
    a = (q - centre) / radii
    d = np.roll(a, -1, axis=0) - a
    found = {}
    for k in range(count):
        angle = 2 * np.pi * (k + 0.5) / count
        ray = np.array([np.cos(angle), np.sin(angle)])
        den = ray[0] * d[:, 1] - ray[1] * d[:, 0]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (a[:, 0] * d[:, 1] - a[:, 1] * d[:, 0]) / den
            f = (a[:, 0] * ray[1] - a[:, 1] * ray[0]) / den
        hits = t[(np.abs(den) > 1e-15) & (t > 0) & (f >= 0) & (f < 1)]
        if not len(hits):
            return {}   # a page the model reads then fails to load, naming it
        found[f"r{k:02d}"] = tuple(centre + hits.max() * ray * radii)   # the outermost crossing
    return found


def draw_order(recipe, solids, shapes, view):
    """Parts in drawing order: groups nearer the camera where they overlap come
    later (an arm over the shirt seen from its side, under it from the other),
    then each group's own order."""
    spec = recipe["pages"]
    groups = {}
    for name in shapes:
        groups.setdefault(spec["parts"][name].get("group", name), []).append(name)
    names = list(groups)
    allpts = np.concatenate([solids[n] for g in names for n in groups[g]])
    sx, sy, _ = flat(allpts, view)
    raster = Raster(sx.min() - 0.01, sy.max() + 0.01, sx.max() + 0.01, sy.min() - 0.01, 500.0)
    depth = []
    for g in names:
        tris = np.concatenate([solids[n] for n in groups[g]])
        depth.append(depth_map(raster, tris, view))
    after = {g: set() for g in names}   # g -> groups drawn before g
    for i, a in enumerate(names):
        for j in range(i + 1, len(names)):
            both = ~np.isnan(depth[i]) & ~np.isnan(depth[j])
            if both.sum() < 4:
                continue
            nearer = np.mean(depth[i][both] > depth[j][both])
            if nearer > 0.5:
                after[a].add(names[j])
            else:
                after[names[j]].add(a)
    mean = {g: np.nanmean(depth[i]) for i, g in enumerate(names)}
    done, out = set(), []
    while len(done) < len(names):
        ready = [g for g in names if g not in done and after[g] <= done]
        if not ready:   # a cycle: the farthest group first
            ready = [min((g for g in names if g not in done), key=lambda g: mean[g])]
        g = min(ready, key=lambda g: mean[g])
        done.add(g)
        out += sorted(groups[g], key=lambda n: (spec["parts"][n].get("order", 0.0), list(spec["parts"]).index(n)))
    return out


def depth_map(raster, tris, view):
    """Nearest depth per pixel of a set of triangles (NaN where empty)."""
    depth = np.full((raster.h, raster.w), -np.inf)
    jj, ii = np.mgrid[0:raster.h, 0:raster.w]
    sx, sy, sz = flat(tris, view)
    px, py = raster.pixel(sx, sy)
    for (ax, bx, cx), (ay, by, cy), (az, bz, cz) in zip(px, py, sz):
        i0, i1 = int(max(min(ax, bx, cx), 0)), int(min(max(ax, bx, cx), raster.w - 1)) + 1
        j0, j1 = int(max(min(ay, by, cy), 0)), int(min(max(ay, by, cy), raster.h - 1)) + 1
        if i1 <= i0 or j1 <= j0:
            continue
        area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay)
        if abs(area) < 1e-12:
            continue
        x, y = ii[j0:j1, i0:i1] + 0.5, jj[j0:j1, i0:i1] + 0.5
        w1 = ((x - ax) * (cy - ay) - (cx - ax) * (y - ay)) / area
        w2 = ((bx - ax) * (y - ay) - (x - ax) * (by - ay)) / area
        w0 = 1 - w1 - w2
        inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        z = w0 * az + w1 * bz + w2 * cz
        d = depth[j0:j1, i0:i1]
        win = inside & (z > d)
        d[win] = z[win]
    depth[np.isinf(depth)] = np.nan
    return depth


def main_rank(recipe, solids, yaw):
    """Draw order on the main eye-level page nearest to a yaw: the one the
    engine places a partial page's parts against."""
    near = min(MAIN, key=lambda a: min((a - yaw) % 360, (yaw - a) % 360))
    view = basis(near, 0)
    order = draw_order(recipe, merged(recipe, solids), shapes_in(recipe, solids, view), view)
    return {name: i for i, name in enumerate(order)}


def placed_by(rank, drawn, placed):
    """Move the parts in 'placed' among the others where the main page has
    them. The engine gives a partial page's parts the main page's places of
    the same parts in the partial page's own order. Groups that do not
    overlap in a view (the head and a shoe) come in any order, and a head
    drawn before a shoe there takes the shoe's place, above the hair."""
    rest = [n for n in drawn if n not in placed]
    # those the main page lacks (the far eye) after those it has: the engine
    # puts such a part just above the one before it
    moved = sorted((n for n in drawn if n in placed), key=lambda n: n not in rank)
    if not moved:
        return drawn
    at = min(rank.get(n, float("inf")) for n in moved)
    i = next((k for k, n in enumerate(rest) if rank.get(n, -1) > at), len(rest))
    return rest[:i] + moved + rest[i:]


def view_page(recipe, solids, joints, yaw, pitch, title, only=None, placed=None):
    """One page; 'only' makes it partial: views of these parts alone, those
    in 'placed' ordered as on the nearest main page."""
    spec = recipe["pages"]
    view = basis(yaw, pitch)
    shapes = shapes_in(recipe, solids, view)
    rank = main_rank(recipe, solids, yaw) if placed else {}
    solids = merged(recipe, solids)
    root = ET.Element("svg", {"xmlns": "http://www.w3.org/2000/svg", "width": "900", "height": "1300",
                              "viewBox": "-0.6 -1.9 1.2 1.95", "data-mavian-scale": "1", "data-mavian-origin": "0 0",
                              "data-mavian-line-width": f"{spec['line_width']}", "data-over": "[]"})
    ET.SubElement(root, "title").text = f"{recipe['title']}, {title} view"
    drawn = draw_order(recipe, solids, shapes, view)
    if only is not None:
        root.set("data-mavian-parts", " ".join(only))
        drawn = placed_by(rank, [name for name in drawn if name in only], placed or [])
    marks = []
    for name in drawn:
        part, points = spec["parts"][name], shapes[name]
        d = " ".join(c + " ".join(f"{q[0]:.5f} {-q[1]:.5f}" for q in pts) for c, pts in curves(points))
        line = part.get("line", 0.6)
        attrs = {"id": name, "data-bind": " ".join(part["bind"]), "d": d, "fill": part["fill"],
                 "stroke": spec["ink"] if line else "none", "stroke-width": f"{spec['line_width'] * line:.5f}",
                 "stroke-linejoin": "round", "stroke-linecap": "round"}
        for key in ("layer", "clip", "root"):
            if part.get(key):
                attrs["data-" + key] = part[key]
        if part.get("anchor_depth"):
            attrs["data-anchor-depth"] = "true"
        if part.get("follow"):
            attrs["data-follow"] = " ".join(f"{j}:{r}:{s}" for j, r, s in part["follow"])
        # the inset by kind of layer, either side (a shoe's layer "foot_l")
        layer = (part.get("layer") or part["bind"][0]).removesuffix("_l").removesuffix("_r")
        inset = part.get("inset", INSETS.get(layer, 0.0))
        if inset:
            attrs["data-depth"] = f"{-inset:.4f}"
        ET.SubElement(root, "path", attrs)
        kind = part.get("marks", "support")
        if kind == "support":
            found = support_marks(points, part.get("support", spec.get("support", 12)))
        elif kind == "radial":
            found = radial_marks(points, part.get("support", spec.get("support", 12)))
        elif kind == "ends":
            a, b = project(joints[part["bind"][0]], view), project(joints[part["bind"][-1]], view)
            if abs(a[0] - b[0]) + abs(a[1] - b[1]) < 1e-6:
                b = (a[0], a[1] - 1.0)
            found = ends(points, a, b)
        elif kind == "four":
            found = extremes(points)
        elif kind == "none":
            found = {}
        else:
            e = extremes(points)
            found = {"top": e["top"], "bottom": e["bottom"]}
        marks += [(name, k, q) for k, q in found.items()]
    g = ET.SubElement(root, "g", {"id": "outline-marks", "display": "none", "visibility": "hidden"})
    for of, k, q in marks:
        ET.SubElement(g, "circle", {"data-mark": k, "data-of": of, "cx": f"{q[0]:.5f}", "cy": f"{-q[1]:.5f}", "r": "0.004"})
    g = ET.SubElement(root, "g", {"id": "joint-marks", "display": "none", "visibility": "hidden"})
    for name, p in joints.items():
        q = project(p, view)
        ET.SubElement(g, "circle", {"data-joint": name, "cx": f"{q[0]:.5f}", "cy": f"{-q[1]:.5f}", "r": "0.006"})
    ET.indent(root)
    return ET.ElementTree(root)


def main():
    recipe_file = Path(sys.argv[1])
    recipe = json.loads(recipe_file.read_text())
    solids, joints = load(recipe)
    for name, follow in follow_fits(recipe).items():
        recipe["pages"]["parts"][name]["follow"] = follow
    for name, part in recipe["pages"]["parts"].items():
        # what a part covers moves with it where it covers it (the arm's skin
        # under its sleeve holds back with the sleeve, so none shows past it)
        for other in part.get("absorb", []):
            if part.get("follow"):
                recipe["pages"]["parts"][other]["follow"] = part["follow"]
    # page name: (yaw, pitch, the parts a partial page holds or None)
    views = {f"{recipe['name']}_{name}": (yaw, 0, None) for yaw, name in MAIN.items()}
    target = ROOT / "assets"
    if "--quarter" in sys.argv:
        views.update({f"{recipe['name']}_{name}": (yaw, 0, None) for yaw, name in QUARTERS.items()})
    rows = [int(p) for p in sys.argv[sys.argv.index("--rows") + 1].split(",")] if "--rows" in sys.argv else []
    # Partial rows hold the parts whose silhouette needs a drawn pitch view.
    # Pitch in degrees, positive when seen from above.
    views.update({f"{recipe['name']}_{name}_pitch{p:+d}": (yaw, p, recipe["pages"].get("rows")) for p in rows for yaw, name in MAIN.items()})
    # parts a few partial pages hold at one yaw either side only (the far eye
    # on the front three-quarter and eighth pages, not on the back ones)
    at_yaw = {float(a): held for a, held in recipe["pages"].get("yaw_parts", {}).items()}
    placed = {}
    if "--quarter-parts" in sys.argv:
        # Three-quarter views of the selected parts, level and in the rows.
        for p in [0] + rows:
            suffix = f"_pitch{p:+d}" if p else ""
            for yaw, name in QUARTERS.items():
                # off eye level only the parts that have rows there, so no part
                # gets a row of three-quarter views without the main ones
                held = recipe["pages"].get("quarter_parts", []) + at_yaw.get(abs(yaw), [])
                if p != 0:
                    pitched = held + recipe["pages"].get("row_quarter_parts", [])
                    held = [n for n in pitched if n in recipe["pages"].get("rows", [])]
                views[f"{recipe['name']}_{name}_parts{suffix}"] = (yaw, p, held)
    if "--fine-parts" in sys.argv:
        # Eighth views of parts whose outline changes too much
        # between a main and a three-quarter view to blend (a shoe's toe
        # coming round tapers; the blend of the round front and the pointed
        # three-quarter toe is a blunt blob).
        # On the rows too, for those of them that have rows.
        for p in [0] + rows:
            suffix = f"_pitch{p:+d}" if p else ""
            for yaw, name in EIGHTHS.items():
                held = recipe["pages"].get("fine_parts", []) + at_yaw.get(abs(yaw), [])
                held = [n for n in held if p == 0 or n in recipe["pages"].get("rows", [])]
                if held:
                    views[f"{recipe['name']}_{name}_fine{suffix}"] = (yaw, p, held)
                    placed[f"{recipe['name']}_{name}_fine{suffix}"] = [n for n in at_yaw.get(abs(yaw), []) if n in held]
    if rows:
        # Rows of their own for a few parts at every yaw the generator draws
        # them (main, three-quarter and eighth views): seen from a little above
        # eye level a shoe's toe dips fast, too fast to blend from 0 to 30.
        for p, held in recipe["pages"].get("part_rows", {}).items():
            p = int(p)
            for names, kind in ((MAIN, ""), (QUARTERS, "_parts"), (EIGHTHS, "_fine")):
                views.update({f"{recipe['name']}_{name}{kind}_pitch{p:+d}": (yaw, p, held) for yaw, name in names.items()})
    if "--grid" in sys.argv:
        target = ROOT / "out" / "characters" / recipe["name"] / "views"
        target.mkdir(parents=True, exist_ok=True)
        views = {f"yaw{yaw:+04d}_pitch{pitch:+03d}": (yaw, pitch, None) for pitch in (-30, 0, 30) for yaw in range(-180, 180, 15)}
    jobs = [(recipe, solids, joints, yaw, pitch, name, target, only, placed.get(name)) for name, (yaw, pitch, only) in views.items()]
    with multiprocessing.Pool(min(len(jobs), os.cpu_count() or 1)) as pool:
        for written in pool.imap(write_page, jobs):
            print("wrote", written.relative_to(ROOT))


def write_page(job):
    recipe, solids, joints, yaw, pitch, name, target, only, placed = job
    path = target / f"{name}.svg"
    view_page(recipe, solids, joints, yaw, pitch, name, only, placed).write(path, encoding="utf-8", xml_declaration=True)
    return path


if __name__ == "__main__":
    main()
