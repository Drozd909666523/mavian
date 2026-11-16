"""Code-authored and GLB-imported versions of the same articulated mesh.

Left: Model / Joint / MeshPart API. Right: imported GLB. The tail blends two
bones; the wings and head are rigid attachments. The lantern is a visual mesh
on a conservative Box interaction proxy. No interaction solver is enabled.
"""
from pathlib import Path
import sys
from math import cos, sin, tau
from mavian import Actor, Box, Ground, Joint, Material, Mesh, MeshPart, Model, Prop, Shot, Style, Watch, keys, load_gltf

ASSETS = Path(__file__).resolve().parent.parent / "assets"
sys.path.insert(0, str(ASSETS))
from mechanical_bird import bird, loft


def from_code():
    joints, data = bird()
    parts = []
    for p in data:
        mesh = Mesh(p["vertices"], p["triangles"], joints=p.get("joints"), weights=p.get("weights"))
        parts.append(MeshPart(p["name"], mesh, p["joint"], offset=p["offset"], material=Material(p["color"], crease=55), bones=p.get("bones")))
    return Model("mechanical_bird", [Joint(**j) for j in joints], parts)


def animated(model, imported=False):
    def name(n):
        if not imported:
            return n
        return next(j for j in model.joints if j.startswith(n + "#"))
    return model.with_poses({
        "open": model.pose("rest", **{name("wing_l"): (0, -40), name("wing_r"): (0, 40), name("tail_tip"): (28, 0, 15), name("head"): (0, 0, 18)}),
        "fold": model.pose("rest", **{name("wing_l"): (0, 50), name("wing_r"): (0, -50), name("tail_tip"): (-25, 0, -12), name("head"): (0, 0, -18)}),
    })


def lantern():
    # A shaped enclosure generated around Y rather than a primitive Box.
    def upright(rings):
        p, q = loft(rings, 8)
        return Mesh([(x, z, y) for x, y, z in p], q)
    body = upright([(0, 0, 0.04, 0.14, 0.14), (0, 0, 0.09, 0.17, 0.17),
                    (0, 0, 0.31, 0.13, 0.13), (0, 0, 0.37, 0.08, 0.08)])
    base = upright([(0, 0, 0, 0.17, 0.17), (0, 0, 0.045, 0.17, 0.17)])
    v, t = [], []
    for i in range(25):
        a = tau * (i % 24) / 24
        for j in range(6):
            b = tau * j / 6
            r = 0.13 + 0.018 * cos(b)
            v.append((r * cos(a), 0.43 + r * sin(a), 0.018 * sin(b)))
    for i in range(24):
        for j in range(6):
            a, b = i * 6 + j, i * 6 + (j + 1) % 6
            t.extend([(a, b, a + 6), (b, b + 6, a + 6)])
    return Model("lantern", [Joint("root")], [
        MeshPart("glass", body, material=Material("#edc879", crease=55)),
        MeshPart("base", base, material=Material("#4c6062")),
        MeshPart("handle", Mesh(v, t), material=Material("#4c6062", crease=55)),
    ])


code = animated(from_code())
imported = animated(load_gltf(ASSETS / "mechanical_bird.glb"), imported=True)
track = keys({0.0: "rest", 1.0: "open", 2.0: "fold", 3.0: "open", 4.0: "rest"})
actors = [Actor(code, path=(-0.95, 0), poses=track, facing=15, squash=0),
            Actor(imported, path=(0.95, 0), poses=track, facing=15, squash=0)]
props = [Prop(Box(0.34, 0.58, 0.34), at=(0, 0, 0.55), name="lantern", visual=lantern())]
shot = Shot(actors=actors, props=props,
    camera=Watch(pos=(3.0, 2.5, 5.7), target=(0, 0.85, 0), fov=38),
    ground=Ground(grid=False), style=Style(line=0.016, boil=0, pressure=0),
    fps=24, length=4, draw_on=1, size=(800, 600),
)

# The rear view makes weighted tail deformation visible.
variants = {"rear": Shot(actors=actors, props=props, camera=Watch(pos=(3, 2.5, -5.7), target=(0, 0.85, 0), fov=38),
    ground=Ground(grid=False), style=Style(line=0.016, boil=0, pressure=0), fps=24, length=4, draw_on=1, size=(800, 600))}
