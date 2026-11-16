"""Original CC0 demo geometry. Rebuild mechanical_bird.glb with Python 3.

The same source data is used by shots/assets.py to exercise code authoring.
No Mavian or third-party Python dependency is needed to regenerate the GLB.
"""
from math import cos, sin, tau
from pathlib import Path
import json
import struct


def loft(rings, segments=16):
    """Closed elliptical rings: (x, y, z, horizontal radius, vertical radius)."""
    vertices = [(x + rx * cos(tau * i / segments), y + ry * sin(tau * i / segments), z)
                for x, y, z, rx, ry in rings for i in range(segments)]
    triangles = []
    for k in range(len(rings) - 1):
        for i in range(segments):
            a, b = k * segments + i, k * segments + (i + 1) % segments
            triangles.extend([(a, b, a + segments), (b, b + segments, a + segments)])
    for k, reverse in [(0, True), (len(rings) - 1, False)]:
        c = len(vertices)
        vertices.append(rings[k][:3])
        for i in range(segments):
            a, b = k * segments + i, k * segments + (i + 1) % segments
            triangles.append((c, b, a) if reverse else (c, a, b))
    return vertices, triangles


def panel(outline, depth):
    """Extrude a convex XY outline about Z=0."""
    n = len(outline)
    vertices = [(x, y, z) for z in (-depth / 2, depth / 2) for x, y in outline]
    triangles = []
    for i in range(1, n - 1):
        triangles.extend([(0, i + 1, i), (n, n + i, n + i + 1)])
    for i in range(n):
        j = (i + 1) % n
        triangles.extend([(i, j, n + i), (j, n + j, n + i)])
    return vertices, triangles


def bird():
    joints = [
        dict(name="root", parent=None, offset=(0, 0, 0)),
        dict(name="wing_l", parent="root", offset=(0.25, 1.05, 0)),
        dict(name="wing_r", parent="root", offset=(-0.25, 1.05, 0)),
        dict(name="tail", parent="root", offset=(0, 0.78, -0.24)),
        dict(name="tail_tip", parent="tail", offset=(0, 0, -0.55)),
        dict(name="head", parent="root", offset=(0, 1.40, 0.12)),
    ]
    parts = []

    def add(name, geometry, color, joint="root", offset=(0, 0, 0), **extra):
        v, t = geometry
        parts.append(dict(name=name, vertices=v, triangles=t, color=color, joint=joint, offset=offset, **extra))

    add("body_shell", loft([(0, 0.86, -0.30, 0.13, 0.20), (0, 0.95, -0.18, 0.31, 0.36),
                            (0, 0.98, 0.10, 0.34, 0.38), (0, 0.98, 0.30, 0.22, 0.26)]), "#78a59b")
    add("breast_plate", loft([(0, 0.96, 0.305, 0.22, 0.26), (0, 0.97, 0.36, 0.18, 0.22)]), "#e7d5a9")
    add("head_shell", loft([(0, 0, -0.12, 0.14, 0.15), (0, 0.03, 0.03, 0.23, 0.23),
                            (0, 0.02, 0.22, 0.19, 0.18)]), "#78a59b", "head")
    add("beak", loft([(0, -0.04, 0.22, 0.14, 0.06), (0, -0.10, 0.44, 0.035, 0.018)], 4), "#e2a24c", "head")
    for side, sign in [("l", 1), ("r", -1)]:
        outline = [(sign * x, y) for x, y in [(0, 0.10), (0.22, 0.07), (0.58, -0.27), (0.49, -0.42), (0.15, -0.29), (0, -0.05)]]
        if sign < 0:
            outline.reverse()
        add(f"wing_panel_{side}", panel(outline, 0.10), "#597d99", f"wing_{side}")
        for i in range(3):
            add(f"wing_feather_{side}_{i}", panel([(0, 0), (sign * 0.10, 0.04), (sign * 0.24, -0.22), (sign * 0.14, -0.24)], 0.035),
                "#aec7cf", f"wing_{side}", (sign * (0.20 + i * 0.085), -0.08 - i * 0.06, 0.07))
        add(f"foot_{side}", panel([(-0.09, 0), (0.09, 0), (0.055, 0.63), (-0.035, 0.63)], 0.25), "#667879", offset=(sign * 0.17, 0, 0.08))
        add(f"eye_{side}", loft([(sign * 0.175, 0.06, 0.18, 0.045, 0.065), (sign * 0.175, 0.06, 0.20, 0.045, 0.065)], 10),
            "#263238", "head")
    rings = [(0, 0.78 - i * 0.012, -0.24 - i * 0.16, 0.16 - i * 0.018, 0.055) for i in range(6)]
    v, t = loft(rings, 12)
    weights = []
    for i in range(len(v)):
        ring = i // 12 if i < 72 else (0 if i == 72 else 5)
        w = max(0, min(1, (ring - 1) / 3))
        weights.append((1 - w, w, 0, 0))
    add("flexible_tail", (v, t), "#d3a259", bones=["tail", "tail_tip"],
        joints=[(0, 1, 0, 0)] * len(v), weights=weights)
    return joints, parts


def export_glb(path):
    joints, parts = bird()
    binary = bytearray()
    views, accessors = [], []

    def accessor(values, fmt, kind, component, bounds=False):
        while len(binary) % 4:
            binary.append(0)
        start = len(binary)
        for row in values:
            binary.extend(struct.pack("<" + fmt, *row))
        views.append(dict(buffer=0, byteOffset=start, byteLength=len(binary) - start))
        a = dict(bufferView=len(views) - 1, componentType=component, count=len(values), type=kind)
        if bounds:
            a.update(min=[min(v[i] for v in values) for i in range(3)], max=[max(v[i] for v in values) for i in range(3)])
        accessors.append(a)
        return len(accessors) - 1

    nodes = [dict(name=j["name"], translation=j["offset"], children=[]) for j in joints]
    index = {j["name"]: i for i, j in enumerate(joints)}
    world = []
    for i, j in enumerate(joints):
        parent = index[j["parent"]] if j["parent"] else None
        if parent is not None:
            nodes[parent]["children"].append(i)
        world.append(tuple(j["offset"][k] + (world[parent][k] if parent is not None else 0) for k in range(3)))
    meshes, materials, skins = [], [], []
    for p in parts:
        attributes = dict(POSITION=accessor(p["vertices"], "3f", "VEC3", 5126, True))
        if "weights" in p:
            attributes["JOINTS_0"] = accessor(p["joints"], "4H", "VEC4", 5123)
            attributes["WEIGHTS_0"] = accessor(p["weights"], "4f", "VEC4", 5126)
        indices = accessor([(i,) for t in p["triangles"] for i in t], "I", "SCALAR", 5125)
        rgb = [int(p["color"][i:i + 2], 16) / 255 for i in (1, 3, 5)]
        linear = [v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4 for v in rgb]
        materials.append(dict(name=p["name"], pbrMetallicRoughness=dict(baseColorFactor=linear + [1], metallicFactor=0, roughnessFactor=1)))
        meshes.append(dict(name=p["name"], primitives=[dict(attributes=attributes, indices=indices, material=len(materials) - 1)]))
        node = dict(name=p["name"], mesh=len(meshes) - 1, translation=p["offset"])
        if "bones" in p:
            palette = [index[b] for b in p["bones"]]
            matrices = [(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, -world[i][0], -world[i][1], -world[i][2], 1) for i in palette]
            skins.append(dict(joints=palette, inverseBindMatrices=accessor(matrices, "16f", "MAT4", 5126)))
            node["skin"] = len(skins) - 1
        nodes[index[p["joint"]]]["children"].append(len(nodes))
        nodes.append(node)
    for n in nodes:
        if not n.get("children"):
            n.pop("children", None)
    doc = dict(asset=dict(version="2.0", generator="Mavian original demo generator"), scene=0, scenes=[dict(nodes=[0])],
               nodes=nodes, meshes=meshes, skins=skins, materials=materials, accessors=accessors,
               bufferViews=views, buffers=[dict(byteLength=len(binary))])
    data = json.dumps(doc, separators=(",", ":")).encode()
    data += b" " * (-len(data) % 4)
    binary += b"\0" * (-len(binary) % 4)
    result = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(data) + 8 + len(binary))
    result += struct.pack("<II", len(data), 0x4E4F534A) + data
    result += struct.pack("<II", len(binary), 0x004E4942) + binary
    Path(path).write_bytes(result)


if __name__ == "__main__":
    export_glb(Path(__file__).with_suffix(".glb"))
