# Mavian

**Animation scenes written in Python, evaluated and rendered in Rust.**

Mavian is an engine for creating stylized 3D animation from code.
Describe characters, poses, movement, cameras and object interactions in a
Python shot file, then render it to PNG frames and an MP4 video.

The renderer combines 3D geometry with expressive outlines, flat fills,
hand-drawn line variation and stylized effects.

![A mannequin placing a cup on a crate, rendered by Mavian](docs/preview.png)

*A frame from [interact.py](shots/interact.py), rendered on the GPU.*

## Features

- **Rigged characters:** built-in stick figure, mannequin and fighter models;
  reusable poses, pose tracks, walking, jumps and foot planting.
- **Vector characters:** drawn views on a yaw x pitch grid blended without
  collapse, correspondence marks, limbs bent along joint chains, layers by
  drawing order, shape channels and replacement drawings; whole characters
  from editable SVG pages. No 3D surface or skin weights are required.
- **Custom assets:** code-authored triangle meshes and glTF/GLB geometry,
  node hierarchies, rigid attachments, flat materials and four-weight skinning.
- **Object interactions:** grabbing, carrying, placing and pushing props;
  prioritized limb contacts, inverse kinematics and prop-clearance checks.
- **Explicit assistance:** optional torso adjustment and bounded preparatory
  steps, with a pose lock for precise authoring.
- **Camera choreography:** fixed and orbit cameras, cuts, joint tracking,
  smoothing, fisheye projection and camera shake.
- **Drawing controls:** line boil, pressure variation, held drawings, facial
  features, shadows, attached wire geometry and depth-aware fire effects.
- **Multiple output paths:** a Vulkan GPU renderer, a CPU reference renderer,
  SVG sketches and vector line export.
- **Repeatable evaluation:** seeded drawing effects, arbitrary-time frame
  sampling, frame caching and CPU/GPU regression comparisons.

Mavian is under active development. APIs and animation behavior may change.
The current implementation is kinematic; it is not a general rigid-body or
balance simulator.

## Build and render

### Requirements

Development currently targets Linux. You will need:

- A recent Rust toolchain with Cargo and Rust 2024 support.
- CPython 3, including development headers and a shared `libpython`, for the
  embedded interpreter.
- A native compiler/linker toolchain.
- A Vulkan-capable GPU and driver for GPU rendering. CPU rendering is available
  with `--cpu`.
- `ffmpeg` with the `libx264` encoder for MP4 output and contact sheets.
- `rsvg-convert` from librsvg for SVG rendering and overlays, including labels,
  contact diagnostics, sketches and fire composition.

Make `python3`, `ffmpeg` and `rsvg-convert` available on `PATH`.
If multiple Python installations are present, select one at build time with
`PYO3_PYTHON=/path/to/python3`.

### Quick start

From the repository root:

```sh
cargo build --release -p mavian-cli
./target/release/mavian render shots/interact.py
```

By default, rendering uses the low-power GPU adapter. To use a different path:

```sh
./target/release/mavian render shots/interact.py --cpu
./target/release/mavian render shots/interact.py --gpu high-performance
```

The low-power path avoids loading NVIDIA's Vulkan driver by default. Use
`--gpu high-performance` when requesting an NVIDIA or discrete adapter.

The default output is:

```text
out/interact/
├── png/             # Numbered PNG frames
├── interact.mp4     # H.264 video
└── sheet.png        # Overview of sampled frames
```

Rendering a shot again replaces its output directory and reuses matching frames
from `out/.cache`. Set `MAVIAN_OUT` to choose another output root.
Use `--no-video` to skip video and contact-sheet generation.

The `mavian` Python module is embedded in the executable. Load shot files
through the CLI; a separate `pip install mavian` is not part of this workflow.

## Write a shot

Save this as `shots/hello.py`:

```python
from mavian import Actor, Ground, MANNEQUIN, Shot, Style, Watch, keys, walk

hero = Actor(
    MANNEQUIN,
    path=(0.0, -1.0),
    poses=keys(walk(0.0, steps=4, step=0.5, stop="stand")),
)

shot = Shot(
    actors=[hero],
    camera=Watch(pos=(3.0, 1.8, 4.2), target=(0.0, 0.9, 0.2), fov=40),
    ground=Ground(grid=False),
    style=Style(boil=0.8),
    fps=24,
    length=3.0,
    draw_on=2,
    size=(1280, 720),
)
```

Then render it:

```sh
./target/release/mavian render shots/hello.py
```

A shot file defines `shot`. It can also define a `variants` dictionary mapping
names to alternative shots. `draw_on=2` holds each character drawing for two
output frames; `draw_on=1` updates it every frame.

## Explore the examples

| Shot | What it demonstrates |
| --- | --- |
| [vector.py](shots/vector.py) | Vector character, cup contact, shape keys, replacement hands and an XY-only rig |
| [assets.py](shots/assets.py) | Code-authored and GLB-imported mechanical birds, weighted tail deformation and a detailed visual prop |
| [three_cams.py](shots/three_cams.py) | Walking, camera cuts, fisheye and a jump past the camera |
| [jump.py](shots/jump.py) | Jump planning, flight, landing and pose variants |
| [interact.py](shots/interact.py) | Picking up a cup, carrying it, placing it on a crate and pushing the crate |
| [fight.py](shots/fight.py) | Strikes, guards, misses, recoil and impact timing |
| [fire.py](shots/fire.py) | Stylized fire, sparks and depth composition |
| [contacts.py](shots/contacts.py) | Support constraints, contact residuals and explicit torso assistance |
| [approach.py](shots/approach.py) | Preparatory steps, blocked paths, distance budgets and pose locking |
| [grasp.py](shots/grasp.py) | Acquisition, obstruction and smooth rejected attempts |
| [place.py](shots/place.py) | Verified placement, retained grips and high/blocked/narrow supports |

Select a variant with `-v`, or render every variant with `--all`:

```sh
./target/release/mavian render shots/interact.py -v wide
./target/release/mavian render shots/contacts.py --all --contacts
```

## Draw a vector character

A vector character is a drawing first. The rig only supplies two things: the
angle at which the camera sees each joint, and where the joints are on screen.
Nothing in a drawing moves the rig, a contact or a prop.

### Parts, views and blending

```python
from mavian import MANNEQUIN, Contour, Drawing, Path

head = Contour("head", "head", keys={
    "front": front_head, "right": right_profile, "back": back_head, "left": left_profile,
    (0, 40): head_from_above,              # (yaw, pitch): seen from above
})
eye = Contour("eye_l", "head", keys={0: eye_front, 45: eye_turned, -90: None})  # None: absent
model = MANNEQUIN.with_drawing(Drawing([head, eye]))
```

- A part is drawn in one or more **views** on a yaw x pitch grid. Yaw 0 is the
  view joint's front, 90 its right side (`"right"`), -90/`"left"`, -180/`"back"`;
  positive pitch looks from above. The view joint defaults to the first bound
  joint; `view="chest"` picks another.
- Keys may be drawn with any number and kind of nodes. Between views the
  outline is resampled at corresponding places and blended linearly; sharp
  corners stay sharp.
- **Marks** tell which places correspond between views:
  `Path().move_to(...).line_to(...).mark("top")`, or `.mark("bottom", at=(x, y))`
  for the outline point nearest to `(x, y)`. Every view of a part needs the same
  marks in the same order around the outline, and a mark must mean the same
  place in every view (the shaft's top, the sole's lowest point): a mark that
  means two different things pulls the outline out of shape between views.
  Without marks, each view's start is turned to best match the front view.
- A single-joint part drawn from the front and from a side gets a **3D
  position**, as joints do; between views its drawing travels along that
  point's true projection, so an eye slides to the edge of the face as it turns.
- A view set to `None` hides the part: turning towards it, the part narrows and
  is gone halfway.

### Binding and layers

- `Contour(name, "head", path)` follows one joint: the drawing turns with the
  joint's up axis on screen.
- `Contour(name, ["arm_l", "elbow_l", "hand_l"], path)` binds a chain. One drawn
  limb bends with the chain: each outline point follows the nearby bone segments,
  along the bone by fraction and across it in metres.
- Coordinates are metres in the view, y up, with the first bound joint at the
  origin. For a stock rig, the chain's rest positions in each view come from the
  rig; on a drawn page they come from the page's joint marks.
- Parts of one **layer** cover each other in drawing order, whatever their depth.
  The layer defaults to the first bound joint's name; set `layer="body"` to group
  parts. Between layers the actual depth decides, per pixel, so crossing limbs
  sort themselves.
- `Drawing(parts, over=[("head", "neck")])` adds explicit rules across layers.
  `clip="head"` shows a part only inside another part's fill. `root="body"` joins
  same-colour parts without a seam. If a limb layer's base is rooted on its
  parent joint, the layer starts at that joint's depth.
- `order={view: n}` changes draw order per view (a mug's handle in front of
  or behind its body). `depth=-0.03` sets a part back by 3 cm where layers
  meet: a neck behind the head, a leg behind the hem, a boot behind the
  trousers. Prefer it to `over` rules, which force a second render pass.
- `morphs={"smile": target}` adds a shape channel driven by `Actor(forms=...)`.
  `variants={"fist": drawing or {view: drawing}}` are replacement drawings,
  switched by `Actor(drawings=...)`. A hand's `"reach"` drawing shows by
  itself while a grab, release or push moves it, and `"hold"` while it holds a
  prop; holding drawings are seen from the prop's side, with +y towards the
  prop's centre. `grip=True` parts (fingers) show only while holding and cover
  the prop.

`Ribbon(name, joints, widths)` remains as a quick procedural limb.

A prop can be drawn the same way: `Prop(..., visual=Model("mug", [Joint("cup")],
drawing=...), handle=(x, y, z))` draws it from views around it and sends a
grabbing hand to the handle point. See `assets/cup.py`.

### A whole character from drawn pages

```python
from mavian import Model, Projection

pages = {angle: Projection.from_svg(f"assets/ren_{name}.svg")
         for angle, name in {0: "front", 90: "right", -180: "back", -90: "left"}.items()}
ren = Model.from_projections("ren", PARENTS, pages, feet=[("l", "foot_l", "toe_l"), ("r", "foot_r", "toe_r")])
dressed = MANNEQUIN.with_projections(pages)   # the same art on the stock rig
```

Each page is one view of the whole character, keyed by yaw or `(yaw, pitch)`.
Four pages (front, right, back, left) are enough; three-quarter pages refine
details where blending is not good enough. The front and one side page build
the 3D rest rig (x, y from the front, depth from the side; joint heights must
agree within `tolerance`, default 2 cm). Every other page is free art: its joint
marks only say where that page's parts hang. A part missing from a page is
absent in that view.

`assets/ren_*.svg` is the test character: pages generated from a MakeHuman
character (CC0 assets) by `tools/character/mh`, which also draws the true view
at any angle and in any pose, to measure the engine against (see STATE.md).

### Page format (SVG)

Draw pages in any editor that writes plain SVG (Inkscape works).

| Markup | Meaning |
| --- | --- |
| `id` on a shape | Part name, the same on every page |
| `data-bind="elbow_l"` or `"arm_l elbow_l hand_l"` | Joint or joint chain; inherited from enclosing groups |
| `data-layer="body"` | Layer; inherited from groups. Document order is draw order |
| `<circle data-joint="elbow_l">` | Joint mark |
| `<circle data-mark="toe" data-of="shoe_l">` | Correspondence mark on a part's outline |
| `id="hand_r@hold"` | Replacement drawing `hold` of part `hand_r` in this view |
| `data-grip="true"`, `data-depth="-0.03"` | Shown only while holding; set back where layers meet |
| `data-clip`, `data-root` | Clip to another part, or join it without a seam. A limb layer rooted on its parent joint starts at the parent's depth. |
| `data-anchor-depth="true"` | A single-joint part sorts in its layer by its 3D anchor's depth (an ear turning behind the head) |
| `data-follow="arm_l:0.17:0.75"` | Near a joint of another chain (joint:radius m:strength) the part turns partly with it: a shirt's shoulder with the raised arm; a negative strength holds back (a sleeve's top stays with the shirt) |
| `data-view` | View joint |
| `data-over='[["head","neck"]]'` on the root | Cover rules across layers for this page |
| `data-mavian-parts="head hand_l"` on the root | A partial page: views of these parts only (a listed part it lacks is hidden there); other parts take no view from it. Their draw order among the rest follows the full page of the nearest yaw |
| `data-guide="true"` | Ignored helper art |

The root needs a `viewBox`. `data-mavian-scale` is metres per SVG unit (default
`0.001`) and `data-mavian-origin="x y"` the world origin. Fills are opaque flat
colours (`data-fill="paper"`/`"ink"` follows the theme); stroke width becomes the
line weight relative to `data-mavian-line-width` (default `0.014` m). Compound
paths, gradients, CSS, masks and filters are rejected with the file name.
`Projection.to_svg(path)` writes a page back. See `assets/ren_*.svg`,
`shots/ren.py` and the code-drawn `shots/vector.py`.

## Create and import complex models

Run the permanent example to see both authoring paths:

```sh
./target/release/mavian render shots/assets.py --all
```

The left bird is built with Python mesh data; the right bird is imported from
[mechanical_bird.glb](assets/mechanical_bird.glb). Both have 17 material parts,
articulated wings and heads, and a tail blended between two bones. The `rear`
variant shows the tail. [mechanical_bird.py](assets/mechanical_bird.py) contains
the original geometry and dependency-free GLB generator; regenerate it with
`python3 assets/mechanical_bird.py`.

### Author geometry in Python

`Mesh` stores indexed triangles; `Joint` defines a hierarchy, and `MeshPart`
attaches geometry to a joint. Parents must precede children. Models start with
an automatically created zero-angle `rest` pose:

```python
from mavian import Actor, Joint, Material, Mesh, MeshPart, Model, keys

wing = Mesh(
    vertices=[(0, 0, 0), (0.8, -0.2, 0), (0.5, 0.2, 0)],
    triangles=[(0, 1, 2)],
)
model = Model(
    "wing",
    joints=[Joint("root"), Joint("hinge", "root", offset=(0, 1, 0))],
    parts=[MeshPart("panel", wing, "hinge", material=Material("#597d99", crease=55))],
)
model = model.with_poses({"raised": model.pose("rest", hinge=(0, 45))})
actor = Actor(model, poses=keys({0.0: "rest", 1.0: "raised", 2.0: "rest"}), squash=0)
```

Coordinates use metres, +Y up and +Z forward. Rigid mesh vertices are local
to their attachment joint. `Joint` and `MeshPart` accept `offset`, `rotation`
(X/Y/Z degrees, applied as Rz × Ry × Rx) and `scale` triples. Pose angles retain
Mavian's pitch/roll/twist conventions and are additive within the joint's rest
orientation. `Model(..., root="joint_name")` selects the actor reference joint.
Nothing automatically recentres, resizes or retargets an asset.

For a deformable mesh, supply `Mesh(..., joints=[...], weights=[...])`, with
four palette indices and four nonnegative weights per vertex, plus
`MeshPart(..., bones=["bone_a", "bone_b", ...])`. Weights are normalized;
weighted vertices use model rest coordinates, and inverse bind matrices are
computed from the authored rest skeleton. The tail in the example demonstrates
mixed weights. Geometry is immutable and shared between actor instances.

`Material(fill=None, crease=45)` uses the scene paper color when no fill is
provided. Boundary edges, silhouettes and edges sharper than `crease` degrees
receive outlines; internal coplanar triangle edges do not. Equal-position UV
splits are welded for outline topology when their bone influences also match.
Mesh fills and contours share the same posed geometry on CPU and GPU. Mesh
sketches and vector exports use depth-tested lines; the mesh sketch path adds
paper but currently omits the legacy sketch ground grid and shadow blobs.

### Import glTF 2.0 / GLB

```python
from pathlib import Path
from mavian import Actor, load_gltf

model = load_gltf(Path(__file__).resolve().parent / "character.glb")
print(model.joints, model.parts)
actor = Actor(model)
```

The importer reads the default scene (or the first scene), triangle primitives,
node rest transforms, opaque flat material colors, rigid attachments and skins
with up to four influences per vertex. `.glb`, relative external buffers and
base64 buffer data URIs are supported. Imported joint names are
`original_name#node_index`, with a synthetic `__asset_root`; inspect `model.joints`
and author poses with `model.pose("rest", **{"joint#3": (20, 0, 0)})`.

This is a geometry/rig importer, not a complete glTF player. Built-in animation
clips require `ignore_animations=True` to import only the rest rig. Textures,
vertex colors and transparency require `flat=True` to explicitly discard those
appearance channels and retain opaque base-color factors. Material factors are
converted from linear glTF RGB to the renderer's display palette; PBR lighting,
normal maps and emissive shading are not rendered. Morph targets, sparse
accessors, required extensions, nontriangle primitives, singular/sheared local
node transforms and more than four influences are rejected. Cameras and lights
are not imported. See the [glTF 2.0 specification](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html)
for the source format.

Arbitrary imported rigs can be animated through pose tracks. Existing walking,
foot-planting and humanoid interaction helpers still require their expected
joint names and support metadata; there is no automatic humanoid retargeting
or Python foot-mapping API yet.

### Give a prop detailed geometry

```python
from mavian import Box, Prop, load_gltf

visual = load_gltf("assets/mechanical_bird.glb")
statue = Prop(Box(1.7, 1.8, 2.1), visual=visual, at=(0, 0, 1), name="bird_statue")
```

The executable demo also builds a lantern visual in code. A prop's visual model is sampled at its `rest` pose and
follows the prop's world translation and yaw. Its materials remain separate;
`Prop(fill="#RRGGBB")` overrides all of them. The `Box` or `Sphere` remains the
explicit interaction, support and shadow proxy. Align the visual model's origin
with the proxy's bottom centre. Triangle geometry does not automatically become
a collider, and arbitrary character meshes do not add new collision response.

## Keep control of the animation

Automatic adjustments are configurable rather than an implicit replacement
for authored poses.

| Option | Default | Behavior |
| --- | --- | --- |
| `Actor(..., body_reach=20.0)` | `0.0` | Permits bounded torso assistance for hand contacts; the value is an angle in degrees |
| `Actor(..., pose_lock=True)` | `False` | Preserves the sampled pose against IK, prop avoidance and preparatory steps |
| `grab(..., auto_step=0.25)` / `push(..., auto_step=0.25)` | `0.0` | Permits a preparatory step with a maximum horizontal translation in metres |
| `step_duration=0.9` on `grab` or `push` | `0.8` seconds | Sets the preparation duration before the hand starts reaching |

Limb IK and prop-clearance corrections remain active by default. Use
`pose_lock=True` to prevent those adjustments.

Pose locking preserves the animation of pose keys, paths and explicitly
configured squash/stretch; it does not freeze the actor in time.

Preparatory steps require a suitable stationary interval. They can be refused
because of authored motion, reserved contacts, insufficient time or an obstacle.
The resulting horizontal offset persists in subsequent motion. Inspect the
decision with the `steps` command.

`grab` attaches only when the final hand reaches the selected surface anchor at
`at` (within 2 mm) and the grabbing arm has no prop penetration deeper than
1 mm. The decision is compiled once, so reverse and isolated frame rendering
produce the same binding. A missed grab leaves the prop in its previous motion;
a later release without a successful binding does nothing. An occupied hand or
already-held prop cannot acquire a second binding. `at` remains the authored
acquisition instant; no automatic waiting or retiming is added.

An obstructed grab limits its generated reach to a clear partial attempt, then
returns with smooth easing. The compiler checks both arm segments and their
motion between samples, leaving clearance from the blocker and nearby supports.
The acquisition remains rejected; `grabs` reports the stopped hand and its
remaining distance to the requested anchor. Author pose tracks remain active.

Grab and placement transitions use fixed wrist endpoints sampled from the
animated, deformed pose. Difficult prop-action intervals receive a deterministic
arm route with sampled clearance against props, the torso and the head. The
held item's volume can lift the wrist above a support without sliding the grip.
Automatic `onto=prop` placement accounts for the item's yawed footprint and grip
offset; explicit point targets keep their authored coordinates. Naming a support
does not request the item's original position. Use `onto=(x, y, z)` to specify
an exact placement point.

Placement onto a named prop (`onto=support`) transfers ownership only when the
final held item reaches its target within 2 mm, touches the support top, fits
its footprint and has no detected arm/item obstruction. The verified transform
is preserved at handoff. A refused placement keeps the item held and limits the
attempt before withdrawal; it does not automatically release later. The intent
and decision remain available in `placements` and `placements.csv`.

This gate applies to named supports. Explicit world-point releases retain their
existing target/fall semantics; omitting `onto` still requests a free drop.

Contact diagnostics distinguish satisfied, blending, unreachable, conflicting,
invalid and obstructed goals. `volume:` and `self:` entries identify unresolved
held-item and arm/body penetration. A failed target is reported rather than silently
stretching the limb to reach it.

## Rendering and diagnostics

```sh
# Show contact targets and residuals; also write contacts.csv
./target/release/mavian render shots/contacts.py --contacts

# Inspect contacts, preparation and acquisition decisions without rendering
./target/release/mavian contacts shots/interact.py
./target/release/mavian steps shots/approach.py
./target/release/mavian grabs shots/interact.py
./target/release/mavian placements shots/interact.py

# Render the acquisition regression with diagnostics
./target/release/mavian render shots/grasp.py --contacts

# Render the sketch layer, or export vector lines alongside the usual output
./target/release/mavian render shots/interact.py --layers sketch
./target/release/mavian render shots/interact.py --vector

# Inspect the frame-input digest or compare GPU output with the CPU reference
./target/release/mavian digest shots/three_cams.py
./target/release/mavian compare shots/interact.py
```

`grabs` prints each acquisition decision and its residual, including failed
attempts after the reach has ended. `render --contacts` also saves `grabs.csv`.
The permanent `grasp.py` fixture has `far`, `locked` and `blocked` variants.
`shots/place.py` adds blocked, unreachable and undersized-support placement
variants. Clean renders of named-support placements also write `placements.csv`;
`--contacts` adds the decision label over the handoff/withdrawal frames.

`--vector` writes SVG lines to `out/<shot>/lines/`. Sketch mode uses an SVG
rendering path and produces PNG/video output through the usual pipeline.
`mavian list` lists the built-in Rust shots; the Python examples are in `shots/`.

## Project structure

| Location | Responsibility |
| --- | --- |
| [crates/core](crates/core), [crates/graph](crates/graph) | Math, time, seeded noise, fingerprints and caching |
| [crates/assets](crates/assets) | Validated mesh geometry, topology, transforms and glTF/GLB import |
| [crates/rig](crates/rig), [crates/models](crates/models) | Skeletons, poses and built-in character models |
| [crates/scene](crates/scene) | Actors, cameras, actions, contacts, props and effects |
| [crates/frame](crates/frame) | Shared frame geometry and drawing inputs |
| [crates/gpu](crates/gpu), [crates/cpu](crates/cpu), [crates/render](crates/render) | GPU rendering, CPU reference rendering and SVG output |
| [crates/py](crates/py), [crates/cli](crates/cli) | Embedded Python API and command-line interface |
| [crates/check](crates/check), [crates/shots](crates/shots) | Validation and Rust reference shots |
| [shots](shots) | Executable Python scene descriptions |

## Development

```sh
cargo test --release --workspace -- --test-threads=1
cargo clippy --workspace --all-targets -- -D warnings
```

Regression tests exercise the original interaction and fight shots, support
anchors, bone lengths, collision checks, authoring permissions, repeatable
sampling and CPU/GPU agreement. GPU tests may return early when no usable
adapter is available; use a real Vulkan adapter when validating renderer changes.
CPU and GPU output can differ slightly at rasterization boundaries.

## Current limitations

- Acquisition is checked at the authored instant, without a search for a later
  contact or finger-level grip simulation. Later actions that invalidate an
  earlier verified acquisition are rejected during compilation; separate their
  contact intervals.
- Named-support placement is contact-gated at the authored instant, without
  automatic retiming. Explicit world-point releases keep their legacy behavior.
  Pushing is not yet gated by actual palm contact.
- Placement uses conservative upright shape proxies and projected containment.
  It does not simulate friction, balance or dynamic stability on curved supports.
- Preparatory motion is a bounded step with a trailing-foot follow. It does
  not navigate around obstacles, plan multiple steps or simulate balance.
- Clearance checks use conservative primitives and sampled trajectories.
  Arm/body correction applies to prop-action arms; free authored animation is
  diagnosed without adding general full-body collision response. Proximal
  shoulder tissue is excluded from the arm/torso proxy check. This is not a
  rigid-body simulation or continuous collision detection for arbitrary geometry.
- A difficult prop-action interval must have a connected route in the sampled
  configuration graph; compilation reports an error if it cannot find one.
- Vector characters show only what was drawn: views are blended, never
  invented from a single drawing. Two layers meeting at one joint at equal depth
  need an explicit `over` rule or one shared layer.
- Some strike poses and contact transitions still need visual refinement.
  The API and renderer are experimental, with Linux as the current development
  platform.
