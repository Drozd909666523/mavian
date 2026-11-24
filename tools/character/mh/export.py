"""Export an MPFB (MakeHuman) character as part solids for drawn pages.

Runs inside Blender with the MPFB extension and the CC0 MakeHuman system assets:

    blender --background --python tools/character/mh/export.py -- tools/character/mh/ren.json [--poses poses.json]

Builds the character from its recipe (body, clothes, hair, eyes), lowers the arms
to the page rest pose, then writes every page part as world triangles in the
engine's frame (x: the character's left, y: up, z: front, metres) together with
the joint positions: out/characters/<name>/solids.npz. tools/character/mh/pages.py
turns that into drawn pages. With --poses (written by poses.py from the
engine's model) it also writes solids-<pose>.npz with the skeleton in each pose,
the reference for checking the engine's posed drawings.
"""
import json
import os
import sys
from math import atan2, degrees, radians

import bpy
import numpy as np
from mathutils import Matrix, Vector

from bl_ext.blender_org.mpfb.services.humanservice import HumanService
from bl_ext.blender_org.mpfb.services.locationservice import LocationService
from bl_ext.blender_org.mpfb.services.targetservice import TargetService

# the chain a followed joint turns, by the joint's name (without its side)
FOLLOW_CHAINS = {"arm": ["arm", "elbow", "hand"], "leg": ["leg", "knee", "foot", "toe"]}

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))


def bone_segment(name):
    """The engine joint a MakeHuman bone's weights belong to."""
    side = "_l" if name.endswith(".L") else "_r" if name.endswith(".R") else ""
    base = name[:-2] if side else name
    if base in ("root", "pelvis"):
        return "pelvis"
    if base in ("spine05", "spine04", "spine03"):
        return "spine"
    if base.startswith(("spine", "breast", "clavicle", "shoulder")):
        return "chest"
    if base.startswith("neck"):
        return "neck"
    if base.startswith("upperarm"):
        return "arm" + side
    if base.startswith("lowerarm"):
        return "elbow" + side
    if base.startswith(("wrist", "finger", "metacarpal")):
        return "hand" + side
    if base.startswith("upperleg"):
        return "leg" + side
    if base.startswith("lowerleg"):
        return "knee" + side
    if base == "foot":
        return "foot" + side
    if base.startswith("toe"):
        return "toe" + side
    return "head"   # head, jaw, eyes, tongue and the face's muscles


def to_engine(v):
    """Blender (character faces -y, z up) to the engine's frame."""
    return (v[0], v[2], -v[1])


def build(recipe):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    macro = TargetService.get_default_macro_info_dict()
    for key, value in recipe.get("macro", {}).items():
        if key == "race":
            macro["race"].update(value)
        else:
            macro[key] = value
    body = HumanService.create_human(macro_detail_dict=macro)
    rig = HumanService.add_builtin_rig(body, "default")
    data = LocationService.get_user_data()
    assets = {}
    for kind, name in recipe["assets"]:
        folder = {"Clothes": "clothes", "Hair": "hair", "Eyebrows": "eyebrows", "Eyes": "eyes"}[kind]
        path = os.path.join(data, folder, name, name + ".mhclo")
        assets[name] = HumanService.add_mhclo_asset(path, body, asset_type=kind, subdiv_levels=0, material_type="MAKESKIN")
    # a drawn character has clean lines: smooth away the small folds and dents
    # of the fitted clothes (recipe "smooth": {object: [factor, iterations]}),
    # after posing, so pages, poses and true views all get the same surface
    # (a volume-keeping Laplacian smooth was tried: it ballooned the shirt)
    for name, (factor, iterations) in recipe.get("smooth", {}).items():
        obj = body if name == "body" else assets[name]
        mod = obj.modifiers.new("Clean folds", "SMOOTH")
        mod.factor, mod.iterations = factor, iterations
    return body, rig, assets


def relax_hands(rig, hands):
    """Curl the fingers and turn the palms towards the thighs (MPFB's rest hand
    is flat and spread)."""
    curl, twist = hands.get("curl", 25.0), hands.get("twist", 40.0)
    for pb in rig.pose.bones:
        side = 1.0 if pb.name.endswith(".L") else -1.0
        if pb.name.startswith("finger") and pb.name.split("-")[1][0].isdigit():
            k = int(pb.name.split("-")[1][0])
            pb.rotation_mode = "XYZ"
            pb.rotation_euler.x = radians(curl * (0.5 if pb.name.startswith("finger1") else 1.0) * (0.6 if k == 1 else 1.0))
        if pb.name.startswith(("lowerarm01", "lowerarm02")):
            pb.rotation_mode = "XYZ"
            pb.rotation_euler.y = radians(side * twist / 2)
    bpy.context.view_layer.update()


def swing(pb, target):
    """Turn a pose bone about its head so that it points along 'target'."""
    head = pb.head.copy()
    now = (pb.tail - head).normalized()
    r = now.rotation_difference(target.normalized()).to_matrix().to_4x4()
    pb.matrix = Matrix.Translation(head) @ r @ Matrix.Translation(-head) @ pb.matrix
    bpy.context.view_layer.update()


def straighten_forearms(rig, bend):
    """Hang the forearms under the upper arms, bent 'bend' degrees forwards
    (MPFB's rest forearm reaches far forwards)."""
    for side in ("L", "R"):
        upper = rig.pose.bones[f"upperarm02.{side}"]
        d = (upper.tail - rig.pose.bones[f"upperarm01.{side}"].head).normalized()
        target = Matrix.Rotation(radians(-bend), 3, "X") @ d   # towards -y: the character's front
        swing(rig.pose.bones[f"lowerarm01.{side}"], target)


def lower_arms(rig, angle):
    """Swing both upper arms in the frontal plane until they hang 'angle' degrees
    from vertical (the page rest pose)."""
    bpy.context.view_layer.update()
    for side, sign in (("L", 1.0), ("R", -1.0)):
        pb = rig.pose.bones[f"upperarm01.{side}"]
        head = pb.head.copy()
        d = rig.pose.bones[f"lowerarm01.{side}"].tail - head
        now = degrees(atan2(abs(d.x), -d.z))
        turn = radians(now - angle) * sign
        r = Matrix.Translation(head) @ Matrix.Rotation(turn, 4, "Y") @ Matrix.Translation(-head)
        pb.matrix = r @ pb.matrix
        bpy.context.view_layer.update()


def joints(rig):
    p = {b.name: (rig.matrix_world @ b.head, rig.matrix_world @ b.tail) for b in rig.pose.bones}
    head = lambda n: p[n][0]
    j = {"pelvis": head("spine05"), "spine": head("spine03"), "chest": head("spine01"),
         "neck": head("neck01"), "head": head("head")}
    for s, S in (("l", "L"), ("r", "R")):
        toe = head(f"toe3-1.{S}").copy()
        toe.z = 0.0
        j.update({f"arm_{s}": head(f"upperarm01.{S}"), f"elbow_{s}": head(f"lowerarm01.{S}"),
                  f"hand_{s}": (head(f"wrist.{S}") + head(f"finger3-1.{S}")) / 2,
                  f"leg_{s}": head(f"upperleg01.{S}"), f"knee_{s}": head(f"lowerleg01.{S}"),
                  f"foot_{s}": head(f"foot.{S}"), f"toe_{s}": toe})
    return {k: to_engine(v) for k, v in j.items()}


def triangles(obj):
    """Posed world vertex positions and triangles (source vertex indices, loop
    indices) and UVs; mask modifiers are left out (see 'kept')."""
    masks = [m for m in obj.modifiers if m.type == "MASK"]
    for m in masks:
        m.show_viewport = False
    bpy.context.view_layer.update()
    deps = bpy.context.evaluated_depsgraph_get()
    ev = obj.evaluated_get(deps)
    mesh = ev.to_mesh()
    mesh.calc_loop_triangles()
    co = np.array([tuple(obj.matrix_world @ v.co) for v in mesh.vertices])
    tris = np.array([tuple(t.vertices) for t in mesh.loop_triangles], dtype=np.int64)
    loops = np.array([tuple(t.loops) for t in mesh.loop_triangles], dtype=np.int64)
    uv = None
    if mesh.uv_layers.active is not None:
        uv = np.array([tuple(d.uv) for d in mesh.uv_layers.active.data])
    ev.to_mesh_clear()
    for m in masks:
        m.show_viewport = True
    assert len(co) == len(obj.data.vertices), obj.name
    return co, tris, loops, uv


def kept(obj):
    """Source vertices the mask modifiers keep (clothes delete the body under them)."""
    keep = np.ones(len(obj.data.vertices), dtype=bool)
    for m in obj.modifiers:
        if m.type != "MASK" or not m.vertex_group:
            continue
        member = group_members(obj, m.vertex_group)
        keep &= ~member if m.invert_vertex_group else member
    return keep


def segments(obj, rig):
    """Per source vertex: summed weight per engine joint."""
    names = {b.name for b in rig.data.bones}
    index = {g.index: bone_segment(g.name) for g in obj.vertex_groups if g.name in names}
    out = [dict() for _ in obj.data.vertices]
    for v in obj.data.vertices:
        for g in v.groups:
            seg = index.get(g.group)
            if seg:
                out[v.index][seg] = out[v.index].get(seg, 0.0) + g.weight
    return out


def group_members(obj, name):
    if name not in obj.vertex_groups:
        return np.zeros(len(obj.data.vertices), dtype=bool)
    gi = obj.vertex_groups[name].index
    return np.array([any(g.group == gi and g.weight > 0.5 for g in v.groups) for v in obj.data.vertices])


def texture(obj):
    """The diffuse texture of an asset as an (h, w, 3) array, or None."""
    for slot in obj.material_slots:
        if slot.material is None or slot.material.node_tree is None:
            continue
        for node in slot.material.node_tree.nodes:
            if node.type == "TEX_IMAGE" and node.image is not None and "diffuse" in node.image.name.lower():
                img = node.image
                px = np.array(img.pixels[:]).reshape(img.size[1], img.size[0], img.channels)
                return px[:, :, :3]
    return None


def components(tris, chosen):
    """Connected pieces (shared vertices) of the chosen triangles, largest first."""
    parent = {}

    def find(a):
        while parent.setdefault(a, a) != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    for t in chosen:
        a, b, c = (int(x) for x in tris[t])
        ra = find(a)
        parent[find(b)] = ra
        parent[find(c)] = ra
    groups = {}
    for t in chosen:
        groups.setdefault(find(int(tris[t][0])), []).append(t)
    return sorted((np.array(g) for g in groups.values()), key=len, reverse=True)


def follow(name):
    """The engine joint whose rigid motion a MakeHuman bone follows when the
    skeleton takes an engine pose (the segment the bone lies on)."""
    side = "_l" if name.endswith(".L") else "_r" if name.endswith(".R") else ""
    base = name[:-2] if side else name
    if base in ("root", "pelvis", "spine05", "spine04"):
        return "pelvis"
    if base in ("spine03", "spine02"):
        return "spine"
    if base.startswith(("spine", "breast", "clavicle", "shoulder")):
        return "chest"
    return bone_segment(name)


def ordered(rig):
    """Pose bones, parents before children."""
    out, seen = [], set()

    def visit(pb):
        if pb.name not in seen:
            if pb.parent:
                visit(pb.parent)
            seen.add(pb.name)
            out.append(pb)
    for pb in rig.pose.bones:
        visit(pb)
    return out


def fraction(seg, joints):
    """Per vertex: the share of its weight on the given engine joints."""
    out = np.zeros(len(seg))
    for i, w in enumerate(seg):
        total = sum(w.values())
        if total > 0:
            out[i] = sum(w.get(j, 0.0) for j in joints) / total
    return out


def clip(co, tris, f, level, above):
    """The parts of triangles on one side of the iso-line f = level, f linear
    over each triangle: a smooth cut instead of a jagged triangle boundary."""
    out = []
    for t in tris:
        values = f[t] - level
        inside = values > 0 if above else values < 0
        if inside.all():
            out.append(co[t])
            continue
        if not inside.any():
            continue
        poly = []
        for k in range(3):
            a, b = t[k], t[(k + 1) % 3]
            va, vb = values[k], values[(k + 1) % 3]
            if inside[k]:
                poly.append(co[a])
            if inside[k] != inside[(k + 1) % 3]:
                s = va / (va - vb)
                poly.append(co[a] + (co[b] - co[a]) * s)
        for k in range(1, len(poly) - 1):
            out.append(np.array([poly[0], poly[k], poly[k + 1]]))
    return np.array(out).reshape(-1, 3, 3)


def fit_follow(co, verts, seg, joint, joints_of, split, counter=False):
    """Radius and strength of a part following 'joint' (DrawStyle::follow),
    fitted to the skin weights, as strength * smoothstep of the distance from
    the joint. A part left on the body by the split (weight on the followed
    chain below 'split') follows by that weight; with 'counter', the part cut
    off along the chain (a sleeve) holds back by the weight left on the body,
    and the strength comes out negative."""
    j = np.array(joint)
    d = np.array([np.linalg.norm(np.array(to_engine(co[i])) - j) for i in verts])
    w = np.array([fraction([seg[i]], joints_of)[0] for i in verts])
    keep = ((w > split) if counter else (w < split)) & (d < 0.5)
    d, w = d[keep], (1 - w[keep]) if counter else w[keep]
    best = (float("inf"), 0.1, 0.0)
    for radius in np.arange(0.04, 0.401, 0.01):
        t = np.clip(1 - d / radius, 0, 1)
        s_shape = t * t * (3 - 2 * t)
        denom = (s_shape * s_shape).sum()
        if denom <= 0:
            continue
        strength = float(np.clip((s_shape * w).sum() / denom, 0.0, 1.0))
        err = float(((strength * s_shape - w) ** 2).sum())
        if err < best[0]:
            best = (err, float(radius), strength)
    return round(best[1], 3), round(-best[2] if counter else best[2], 3)


def main():
    recipe_file = sys.argv[sys.argv.index("--") + 1]
    with open(recipe_file) as f:
        recipe = json.load(f)
    body, rig, assets = build(recipe)
    relax_hands(rig, recipe.get("hands", {}))
    lower_arms(rig, recipe.get("arm_angle", 22.0))
    straighten_forearms(rig, recipe.get("elbow_bend", 12.0))
    joint_pos = joints(rig)
    follow_fits = {}
    def collect():
        parts = {}
        follow_fits.clear()

        def put(name, coords):
            if len(coords):
                parts.setdefault(name, []).append(coords[:, :, [0, 2, 1]] * np.array([1.0, 1.0, -1.0]))

        def put_tris(name, co, tris):
            put(name, co[tris])

        for source, rule in recipe["parts"].items():
            obj = body if source == "body" else assets[source]
            co, tris, loops, uv = triangles(obj)
            alive = kept(obj)[tris].all(axis=1)
            seg = segments(obj, rig)
            tri_seg = []
            for t in tris:
                total = {}
                for i in t:
                    for k, w in seg[i].items():
                        total[k] = total.get(k, 0.0) + w
                tri_seg.append(max(total, key=total.get) if total else "head")
            # garments of one mesh told apart by their texture colour
            garment = [""] * len(tris)
            if "colours" in rule:
                img = texture(obj)
                refs = {g: np.array([int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)]) for g, c in rule["colours"].items()}
                h, w = img.shape[:2]
                for k in range(len(tris)):
                    u, v = uv[loops[k]].mean(axis=0)
                    c = img[min(int(v * h), h - 1), min(int(u * w), w - 1)]
                    garment[k] = min(refs, key=lambda g: float(((refs[g] - c) ** 2).sum()))
            groups = {g: group_members(obj, g)[tris].all(axis=1) for g in rule.get("groups", {})}
            x = co[tris].mean(axis=1)[:, 0]
            names = []
            for k in range(len(tris)):
                name = None
                if alive[k]:
                    for g, target in rule.get("groups", {}).items():
                        if groups[g][k]:
                            name = target
                            break
                    if name is None:
                        prefix = garment[k] + ":" if garment[k] else ""
                        name = rule["map"].get(prefix + tri_seg[k], rule["map"].get(prefix + "*"))
                    if name and "{s}" in name:
                        name = name.replace("{s}", "l" if x[k] > 0 else "r")
                names.append(name)
            selected = {}
            for name in sorted({n for n in names if n}):
                chosen = [k for k, n in enumerate(names) if n == name]
                # stray triangles (texture seams, weight noise): keep the big pieces only
                pieces = components(tris, chosen)
                big = [p for p in pieces if len(p) >= max(8, 0.03 * len(chosen))] or pieces
                selected[name] = tris[np.concatenate(big)]
                print("part", name, "from", source, len(chosen), "triangles,", len(pieces), "pieces,", len(big), "kept")
            # how much a part follows another chain near its joint, from the weights
            # each entry: the part, the chain it follows, and for a part cut off
            # along that chain ("counter"), the part it was cut from
            for entry in rule.get("follow", []):
                chain, counter = entry["chain"], entry.get("counter", False)
                for s in ("l", "r"):
                    source_part = entry.get("from", entry["part"]).replace("{s}", s)
                    if source_part not in selected:
                        continue
                    verts = np.unique(selected[source_part])
                    side = np.array([(co[i][0] > 0) == (s == "l") for i in verts])
                    names = [j + "_" + s for j in FOLLOW_CHAINS[chain]]
                    split = 0.45 if counter else 0.55   # where the split leaves vertices to each side
                    radius, strength = fit_follow(co, verts[side], seg, joint_pos[chain + "_" + s], names, split, counter)
                    part_name = entry["part"].replace("{s}", s)
                    follow_fits.setdefault(part_name, []).append([chain + "_" + s, radius, strength])
                    print("follow", part_name, chain + "_" + s, "radius", radius, "strength", strength)
            # smooth cuts along the skin weights: a sleeve off the shirt, a hand off the arm
            for split in rule.get("splits", []):
                for s in ("l", "r"):
                    source_name = split["from"].replace("{s}", s)
                    if source_name not in selected:
                        continue
                    f = fraction(seg, [j + "_" + s if j not in ("pelvis", "spine", "chest", "neck", "head") else j for j in split["joints"]])
                    part_tris = selected[source_name]
                    if "{s}" not in split["from"]:
                        side = (co[part_tris].mean(axis=1)[:, 0] > 0) == (s == "l")
                        rest, part_tris = part_tris[~side], part_tris[side]
                    else:
                        rest = part_tris[:0]
                    overlap = split.get("overlap", 0.1)
                    cut = clip(co, part_tris, f, 0.5 - overlap / 2, True)
                    kept_part = clip(co, part_tris, f, 0.5 + overlap / 2, False)
                    if split.get("part"):
                        put(split["part"].replace("{s}", s), cut)
                    selected[source_name] = rest
                    put(source_name, kept_part)
                    print("split", split.get("part"), "off", source_name, len(cut), "/", len(kept_part))
            for name, part_tris in selected.items():
                put_tris(name, co, part_tris)

        # eyes: the eyeball, and its iris as a cap facing front
        if "eyes" in recipe:
            obj = assets[recipe["eyes"]["asset"]]
            co, tris, loops, uv = triangles(obj)
            cosine = np.cos(np.radians(recipe["eyes"].get("iris_degrees", 30.0)))
            centres = co[tris].mean(axis=1)
            for s in ("l", "r"):
                side = centres[:, 0] > 0 if s == "l" else centres[:, 0] <= 0
                c = co[tris[side]].reshape(-1, 3).mean(axis=0)
                d = centres - c
                d /= np.linalg.norm(d, axis=1, keepdims=True)
                iris = side & (d @ np.array([0.0, -1.0, 0.0]) > cosine)
                put_tris(f"eye_{s}", co, tris[side])
                put_tris(f"iris_{s}", co, tris[iris])
                print("part", f"eye_{s}", int(side.sum()), "iris", int(iris.sum()))
        return parts

    def write(name, parts, joint_pos):
        follow = dict(follow_fits)
        out = os.path.join(ROOT, "out", "characters", recipe["name"])
        os.makedirs(out, exist_ok=True)
        arrays = {f"part:{k}": np.concatenate(v).astype(np.float32) for k, v in parts.items()}
        arrays["joints"] = np.array(json.dumps(joint_pos))
        arrays["follow"] = np.array(json.dumps(follow))
        np.savez_compressed(os.path.join(out, name), **arrays)
        print("wrote", os.path.join(out, name))

    write("solids.npz", collect(), joint_pos)
    out = os.path.join(ROOT, "out", "characters", recipe["name"])
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out, "character.blend"))
    # the engine's poses (tools/character/mh/poses.py writes them): every bone
    # follows the rigid motion of the engine joint whose segment it lies on
    if "--poses" in sys.argv:
        with open(sys.argv[sys.argv.index("--poses") + 1]) as f:
            poses = json.load(f)
        rest = {pb.name: pb.matrix.copy() for pb in rig.pose.bones}
        world = rig.matrix_world.copy()
        to_arm = world.inverted()
        c = Matrix(((1, 0, 0), (0, 0, -1), (0, 1, 0)))   # engine (x, y, z) -> Blender (x, -z, y)
        for name, frames in poses.items():
            for pb in ordered(rig):
                f = frames[follow(pb.name)]
                d = (c @ Matrix(f["delta"]) @ c.transposed()).to_4x4()
                p_rest = to_arm @ (c @ Vector(f["rest"]))
                p_pose = to_arm @ (c @ Vector(f["pose"]))
                pb.matrix = Matrix.Translation(p_pose) @ d @ Matrix.Translation(-p_rest) @ rest[pb.name]
                bpy.context.view_layer.update()
            write(f"solids-{name}.npz", collect(), {j: f["pose"] for j, f in frames.items()})
        for pb in ordered(rig):
            pb.matrix = rest[pb.name]
            bpy.context.view_layer.update()


main()
