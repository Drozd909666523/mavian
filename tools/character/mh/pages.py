"""Drawn pages from exported character solids (tools/character/mh/export.py).

    python3 tools/character/mh/pages.py tools/character/mh/ren.json            # main pages
    python3 tools/character/mh/pages.py tools/character/mh/ren.json --quarter  # plus three-quarter pages
    python3 tools/character/mh/pages.py tools/character/mh/ren.json --grid     # reference views in out/

Each page is an orthographic view. A part is drawn one of two ways:
- "full": its whole silhouette; the engine's layers and draw order cover it;
- "visible": only where it is the nearest surface among the parts of its group
  (hair around a face, eyes in their sockets, a sleeve over an arm), which is
  what an illustrator draws for features that wrap around their base;
- "against": a list of parts from other groups that trim it where they are
  nearer (the skin of the neck under a collar).
Pure Python with numpy and Pillow.
"""
import json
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
# How far each layer sits behind its neighbours where they meet (as Kai's pages).
INSETS = {"head": 0.0, "neck": 0.035, "torso": 0.012, "pelvis": 0.012, "arm": 0.02, "hand": 0.035, "leg": 0.04, "foot": 0.06}


def load(recipe):
    data = np.load(ROOT / "out" / "characters" / recipe["name"] / "solids.npz")
    solids = {k[5:]: data[k].astype(np.float64) for k in data.files if k.startswith("part:")}
    return solids, json.loads(str(data["joints"]))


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

    def nearest(self, sets, view):
        """Index of the nearest set per pixel (-1: empty), by z-buffer."""
        depth = np.full((self.h, self.w), -np.inf)
        owner = np.full((self.h, self.w), -1, dtype=np.int32)
        jj, ii = np.mgrid[0:self.h, 0:self.w]
        for index, tris in enumerate(sets):
            sx, sy, sz = flat(tris, view)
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


def contour(mask, raster, eps):
    mask = largest(mask)
    js, is_ = np.nonzero(mask)
    if len(js) < 6:
        return None
    k = np.argmin(js * mask.shape[1] + is_)
    inside = lambda x, y: 0 <= x < raster.w and 0 <= y < raster.h and mask[y, x]
    points = [raster.page(x + 0.5, y + 0.5) for x, y in trace(inside, (int(is_[k]), int(js[k])))]
    if len(points) < 3:
        return None
    return ccw(simplify(points, eps))


def view_page(recipe, solids, joints, yaw, pitch, title):
    spec = recipe["pages"]
    view = basis(yaw, pitch)
    px = spec.get("pixels_per_metre", 2500.0)
    eps = spec.get("simplify", 0.0006)
    shapes = {}
    groups = {}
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
                outline = contour(mask, raster, eps)
                if outline:
                    shapes[name] = outline
                continue
            if part.get("mode", "full") == "full":
                mask = raster.coverage(solids[name], view)
            else:
                if owner is None or part.get("ignore"):
                    others = [n for n in names if n not in part.get("ignore", [])]
                    owner_names = others
                    owner = raster.nearest([solids[n] for n in others], view)
                mask = owner == owner_names.index(name)
                min_px = part.get("min_pixels", 12)
                if mask.sum() < min_px:
                    continue
                if part.get("ignore"):
                    owner = None
            outline = contour(mask, raster, eps)
            if outline:
                shapes[name] = outline
    root = ET.Element("svg", {"xmlns": "http://www.w3.org/2000/svg", "width": "900", "height": "1300",
                              "viewBox": "-0.6 -1.9 1.2 1.95", "data-mavian-scale": "1", "data-mavian-origin": "0 0",
                              "data-mavian-line-width": f"{spec['line_width']}", "data-over": "[]"})
    ET.SubElement(root, "title").text = f"{recipe['title']}, {title} view"
    drawn = sorted(shapes, key=lambda n: (spec["parts"][n].get("order", 0.0), list(spec["parts"]).index(n)))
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
        layer = part.get("layer") or part["bind"][0].removesuffix("_l").removesuffix("_r")
        inset = part.get("inset", INSETS.get(layer, 0.0))
        if inset:
            attrs["data-depth"] = f"{-inset:.4f}"
        ET.SubElement(root, "path", attrs)
        kind = part.get("marks", "tb")
        if kind == "ends":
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
    g = ET.SubElement(root, "g", {"id": "outline-marks", "display": "none"})
    for of, k, q in marks:
        ET.SubElement(g, "circle", {"data-mark": k, "data-of": of, "cx": f"{q[0]:.5f}", "cy": f"{-q[1]:.5f}", "r": "0.004"})
    g = ET.SubElement(root, "g", {"id": "joint-marks", "display": "none"})
    for name, p in joints.items():
        q = project(p, view)
        ET.SubElement(g, "circle", {"data-joint": name, "cx": f"{q[0]:.5f}", "cy": f"{-q[1]:.5f}", "r": "0.006"})
    ET.indent(root)
    return ET.ElementTree(root)


def main():
    recipe_file = Path(sys.argv[1])
    recipe = json.loads(recipe_file.read_text())
    solids, joints = load(recipe)
    views = {(yaw, 0): f"{recipe['name']}_{name}" for yaw, name in MAIN.items()}
    target = ROOT / "assets"
    if "--quarter" in sys.argv:
        views.update({(yaw, 0): f"{recipe['name']}_{name}" for yaw, name in QUARTERS.items()})
    if "--grid" in sys.argv:
        target = ROOT / "out" / "characters" / recipe["name"] / "views"
        target.mkdir(parents=True, exist_ok=True)
        views = {(yaw, pitch): f"yaw{yaw:+04d}_pitch{pitch:+03d}" for pitch in (-30, 0, 30) for yaw in range(-180, 180, 15)}
    for (yaw, pitch), name in views.items():
        view_page(recipe, solids, joints, yaw, pitch, name).write(target / f"{name}.svg", encoding="utf-8", xml_declaration=True)
        print("wrote", (target / f"{name}.svg").relative_to(ROOT))


if __name__ == "__main__":
    main()
