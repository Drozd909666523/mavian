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
- **Vector characters:** projected 2D contours and joint-following ribbons,
  continuous shape controls and explicit replacement drawings; no authored
  3D surface or skin weights are required.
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

### Build a complete character from projections

```sh
./target/release/mavian render shots/projections.py --all
```

[The character asset](assets/projection_character.py) loads editable SVG
drawings with named joint marks and body parts. It supplies front, right, back,
left and four three-quarter pages; authors supply only 2D coordinates and paths.
[The shot](shots/projections.py) demonstrates a full turn, waving/crouching,
four simultaneous views, and cup interaction using an existing motion rig.
The new character contains no authored mesh, skin weights or ribbon limbs.

Each `Projection(joints, parts, over=...)` is a whole drawing in **metres**, X
right and Y up, with a shared origin, scale and reference pose across pages.
`joints` maps names to marked `(x,y)` positions, including hidden joints.
`parts` contains named `Contour` paths in the page's absolute coordinates.
Bindings (`joint`, `end`, `orient`, `frame`) identify which marks carry a part;
the compiler calculates local coordinates and all per-part angular paths.

```python
from mavian import Model, Projection

projections = {
    "front": Projection(front_marks, front_parts),
    "right": Projection(right_marks, right_parts),
    "back": Projection(back_marks, back_parts),
    "left": Projection(left_marks, left_parts),
}
model = Model.from_projections(
    "hero", parents, projections,
    feet=[("l", "foot_l", "toe_l"), ("r", "foot_r", "toe_r")],
    shadow=0.28,
)
```

Here the mark dictionaries, contour lists and `parents` mapping are authored
input; the linked asset is a complete runnable example. `parents` maps every
joint name to its parent, with one `None` root; input order need not be sorted.
The compiler recovers rest joint X/Y from the front and depth from the right
view, then derives local bone offsets. All four sides are required explicitly;
the left side is not silently assumed symmetric. Additional integer azimuths
in `[-180,180]` supply corrective views. Angles are **camera azimuths**: right
means a camera on the character's +X side. The coordinate conventions are
front `(x,y)`, right `(-z,y)`, back `(-x,y)`, left `(z,y)`. Mark consistency
is checked across every view, with a default `tolerance=0.002` metres. Invalid
marks, mismatched bindings/materials, winding or path commands fail at loading.

For an existing motion/contact rig, use:

```python
from mavian import MANNEQUIN

model = MANNEQUIN.with_projections(projections)
blank_front_marks = MANNEQUIN.projection_joints("front", pose="stand")
```

`with_projections` registers the drawings on the existing joint spans, retaining
that rig's dimensions, poses, feet and physical proxies. It requires the same
joint names; it does not resize the skeleton to match the source pages.
`from_projections` instead builds a new rig with a `rest` pose from the marks;
its joint axes use the normal generic joint conventions and `_l`/`_r` side
signs. Named foot lengths are derived from the reconstructed heel/toe marks.
The new rig has no inferred collision volumes. Use a suitable template for
existing interactions, or supply physical proxies separately through the
lower-level model APIs.

Corresponding parts must use the same path commands, binding, material and masks
in every supplied view. Omit an invisible part from that page: presence blends
cyclically between views, shrinking about the interpolated path centre; at an
absent key it emits no geometry. Shared head/body frames keep details together,
while masks and same-color roots join the assembled drawing. A page's `over`
pairs apply at its nearest view key, with the ordinary depth bias; the engine
does not infer painter order from list order. Split articulated limbs at their
joints so each path follows its bone. Root joins on spanning contours trim only
near the attachment, preserving distal crossing outlines.

Optional `overlays=Drawing(...)` adds low-level morphs, replacements or
contact-owned finger paths to either constructor. Overlays may reference the
compiled parts in masks/roots. The interaction variant uses this for `grip=True`
details without manually timing their visibility. `shadow=0.0` is the new-model
default; a supplied value sets its ground shadow radius in metres.

This workflow compiles **labelled vector projections**. It does not segment a
PNG, interpret arbitrary unlabelled SVG documents, reconstruct a continuous body surface, or
infer hidden-side artwork. Intermediate views blend authored paths; pitch,
extreme perspective and new silhouettes may need extra drawing controls.

### Edit the projection artwork as SVG

The example's artwork lives in eight SVG files, including
[front](assets/projection_front.svg), [right](assets/projection_right.svg),
[back](assets/projection_back.svg) and [left](assets/projection_left.svg).
Open a file in a vector editor, edit its paths and retain the binding metadata.
The Python asset contains the hierarchy, pose definitions and grip overlay;
the SVG files are the source of the static contours, joint marks and view rules.
The editor shows the overlapping source parts. The engine applies the masks,
root joins and view rules when assembling the rendered character.

```python
from mavian import Projection

front = Projection.from_svg("assets/projection_front.svg")
front.to_svg("front.svg")  # Export a labelled, editable page.
```

`Projection.from_svg(path)` reads one page. Feed the loaded pages into either
model constructor above. It also accepts ordinary SVG geometry in numeric user
units: paths, circles, ellipses, rectangles without rounded corners, polygons,
polylines and lines. Paths support absolute/relative `M L H V C S Q T A Z`,
implicit repeated groups and compact arc flags. Quadratics and elliptical arcs
become cubics; arcs use segments of at most 90 degrees and are approximations.
Nested groups and matrix/translate/scale/rotate/skew transforms apply to both
art and joint marks, following [SVG path](https://www.w3.org/TR/SVG11/paths.html)
and [transform](https://www.w3.org/TR/SVG11/coords.html#TransformAttribute) conventions.

The metadata contract is explicit:

| Attribute | Meaning |
| --- | --- |
| `id`, `data-bind` on a shape | Stable part name and attachment joint |
| `data-joint` on a circle | Joint mark name; `cx/cy` locate it, even in a hidden mark layer |
| `data-end` | Second joint for a spanning contour |
| `data-orient` | JSON pair of joints defining the point contour's up axis |
| `data-frame`, `data-root`, `data-clip` | Shared frame, same-fill join and silhouette clip |
| `data-covered-by` | JSON array of covering part names |
| `data-view-joint` | Joint whose local viewing angle selects this part's view |
| `data-depth` | Render-only depth offset in metres |
| `data-clip-to-frame="false"` | Allow a shared-frame feature beyond its frame's silhouette |
| `data-over` on the root | JSON array of directed `[above,below]` part-name pairs |

For example, a binding and mark can be written as:

```xml
<path id="forearm_l" data-bind="elbow_l" data-end="hand_l"
      fill="#577f86" d="M 200 400 L 240 400 L 240 650 L 200 650 Z"/>
<circle data-joint="elbow_l" cx="220" cy="400" r="3"/>
```

The root requires a finite positive `viewBox`. `data-mavian-scale` sets metres
per SVG user unit (default `0.001`), and `data-mavian-origin="x y"` marks world
XY zero in page coordinates (default: viewBox bottom centre). The loader flips
SVG's downward Y axis. Exported example pages explicitly use scale 1 and origin
`0 0`, preserving their metre coordinates; changing the display viewBox alone
does not move those marks. All sides must use consistent scale/origin/reference
pose, as checked by the model compiler.

Flat fills support `#RGB`, `#RRGGBB`, black, white and none, including inherited
inline styles. Edit the ordinary SVG `fill` to change a colour. Optional
`data-fill="paper"` or `"ink"` keeps a theme binding instead. Strokes use the
scene's ink and round drawing style; individual SVG stroke colours/caps/joins
are not reproduced. Width is converted to a line multiplier against the root's
`data-mavian-line-width` (default `0.014` m); nonuniform transforms use the square
root of the absolute determinant for this scalar width approximation. An
explicit `data-line` supplies the multiplier for an enabled stroke. Exports include an original-width
hint to preserve it exactly while unchanged; editing `stroke-width`, disabling
stroke or rescaling exported geometry makes the visible SVG width authoritative.

Keep hidden joints in a separate layer. Unbound visible geometry fails loading;
tag non-art guides with `data-guide="true"`. A hidden part is omitted from that
page. The importer rejects compound paths, CSS stylesheets, gradients, opacity,
SVG masks/clips/filters, dashes, images, text and `use` instances; split subpaths
into named parts and use Projection masks instead. Errors include the filename.
This is a labelled character-art subset, not a general SVG renderer or automatic
segmentation tool.

### Lower-level drawing controls

```sh
./target/release/mavian render shots/vector.py --all
```

The main scene and `profile` variant grab and place a cup. `poses` demonstrates
bending, waving and shape controls on held drawings; `flat` is a separate
character authored entirely with XY joint offsets and vector paths. `turn`
rotates the character through 360 degrees with authored front/side/back paths.

Attach a drawing to an existing motion/contact rig:

```python
from mavian import MANNEQUIN, Actor, Contour, Drawing, Path, Ribbon, keys

head = Path.ellipse(0.18, 0.21)
wide_head = Path.ellipse(0.23, 0.21)
fist = Path.polygon([(-0.05, -0.04), (0.05, -0.04), (0.05, 0.04), (-0.05, 0.04)])
appearance = Drawing([
    Ribbon("arm", ["arm_r", "elbow_r", "hand_r"], [0.05, 0.045, 0.035], fill="#e4b18b"),
    Contour("hand", "hand_r", Path.ellipse(0.045, 0.05), fill="#e4b18b", variants={"fist": fist}),
    Contour("head", "head", head, fill="#e4b18b", morphs={"wide": wide_head}),
], over=[("hand", "arm")])
model = MANNEQUIN.with_drawing(appearance)
hero = Actor(model, forms={"wide": keys({0.0: 0.0, 1.0: 1.0, 2.0: 0.0})},
             drawings={"hand": keys({1.0: "fist", 2.0: "default"})})
```

This short example draws only those three parts. The complete example includes
a body, legs, shoes, hair, eyes and a morphing mouth. `with_drawing` hides the
native rendered parts while preserving the model's rig, poses, feet and
interaction proxies. Drawing changes do not modify joint targets or action
decisions. Choose proxies that fit the intended character dimensions; changing
a silhouette does not automatically resize its collision volumes.

To define a separate rig without native geometry, use
`Model(name, joints=[...], drawing=appearance)`; `Joint(offset=(x, y))` supplies
zero Z. Optional `feet=[("l", "heel", "toe", length), ...]` provides foot-plant
metadata. Such a model has no body/arm collision volumes unless supplied through
its native parts; for humanoid interactions the stock rig/proxy route is the
current convenient starting point. `model.parts` lists native parts;
`model.drawing_parts` lists the visible vector parts.

`Path()` is immutable: `move_to(x,y)`, `line_to(x,y)`,
`cubic_to(cx1,cy1,cx2,cy2,x,y)` and `close()` return new paths. Helpers include
`Path.ellipse(rx, ry, center=(x,y))` and `Path.polygon(points)`. The current API
supports one contour per path. Concave and self-intersecting fills use a nonzero
winding rule through [Lyon tessellation](https://docs.rs/lyon_tessellation/1.0.23/lyon_tessellation/struct.FillTessellator.html).
The GPU receives transient fill triangles; authors do not construct a 3D mesh.

A `Contour(name, joint, path, ...)` uses local X right and Y up in the image,
with dimensions in metres at actor scale 1. Optional `orient=(joint_a,joint_b)`
aligns its up direction to their projected axis. With `end=joint_b`, Y instead
measures a fraction of the projected joint-to-end span; X retains its metre
width. This lets a shirt follow the torso while keeping its drawn silhouette.
A `Ribbon` takes joint names and one **half-width** in metres per joint. Its
projected tapered segments and round joints are united before outlining, so
segment triangulation does not add internal lines.

`fill` accepts `"paper"`, `"ink"`, `"#RRGGBB"` or `None`; a contour with no fill
can be an open stroked path. `line=0.6` multiplies the scene's line width;
`line=0` disables its outline. `depth=0.0` is a render-only offset towards the
camera in metres at actor scale 1; it changes occlusion without moving projected
anchors. `Drawing(over=[(part, below), ...])` uses the existing renderer's local
overlap rules with a 5 cm bias at scale 1. These are bounded depth preferences,
not an unrestricted painter-order override or a general layer graph.

`morphs={channel: target_path}` adds weighted control-point deltas to the base
path. `Actor(forms={channel: number_or_keys})` supplies finite weights in [0,1].
Commands must correspond between base and target. Multiple channels add their
deltas; authors remain responsible for the resulting design. Replacement paths
in `variants` may have different topology on a contour without morphs. On a
morphed contour, every replacement must retain compatible commands.

`Actor(drawings={part: keys({time: state})})` switches discretely at each key,
regardless of its easing. Before the first key the default path remains active;
`"default"` restores it. Shape controls and replacements use world time sampled
at the character's held drawing time, so twos and isolated/reverse frame
sampling stay repeatable. Unknown anchors, controls/states, invalid widths,
nonfinite data and incompatible morphs are rejected during authoring.

Contours can now supply `views={-180: back, -90: right_profile, 90: left_profile}`.
The base path supplies angle 0 unless explicitly overridden. Keys are signed
integer degrees in [-180,180); the signed view angle comes from the camera
relative to the part's joint orientation. `view_joint="chest"` can give a body
contour its own orientation source. Head contours and facial features normally
use the head joint, so independently authored head turns work. Corresponding
path commands interpolate cyclically through the rear seam. Explicit replacement
states override the view path, and morph deltas are added afterward.

Closed view keys must preserve winding as well as command topology. Mirroring
coordinates alone reverses the contour: reindex the landmarks in the original
orientation before interpolation. The importer rejects reversed winding instead
of allowing a head/hair silhouette to collapse between views. Open strokes also
need consistent endpoint correspondence; the example keeps the mouth's left and
right endpoints in the same order in every view.

A child contour can set `frame="head"`. It inherits that contour's projected
origin, span/up axes and view-angle source, and is clipped to its actual filled
silhouette by default. Hair, eyes and mouth can therefore share one head frame
while retaining their own authored view paths and depth offsets. Frames currently
support one direct contour parent. `clip="part"` can also explicitly clip a
contour to another filled part.

Facial contours can use `at=(x,y), forward=distance` in a point-anchored
shared frame. The XY landmark and forward offset (metres at actor scale 1) are
transformed by the head's orientation/deformation and projected by the camera.
The vector glyph is then drawn around that projected point, without rotating a
flat glyph plane edge-on. This separates feature position from feature shape.
The example uses one head coordinate system for eye, mouth and nose landmarks.

`clip_to_frame=False` lets an attached feature extend past the parent silhouette.
The nose example uses this with `root="head"`: same-color contour roots join
their visible outlines to the head near the feature's projected bounding box.
The cranium remains round in three-quarter views; a separately projected nose
patch reaches its outline only near profile. An interior nose mark supplies the
front drawing. Facial forward offsets are explicit artistic support data, not
an inferred face surface or an authored 3D mesh. Contour roots retain the same
opaque-fill requirement as ribbon roots.

`covered_by=["body"]` removes a subject's fill and outline wherever the named
part covers it in the image, independently of spatial depth. It is available on
contours and ribbons. The example uses it for the neck and top of the trousers,
and keeps cuffs behind hands. Filled triangles are intersected/subtracted in
screen space while retaining subject depth; curves are clipped against the same
masks. Mask inputs are the original unmasked fills of the named parts; this is
an explicit drawing operation, not recursive mask composition or a collision
constraint. Garment masking does not move the rig or resize its collision proxy.

Facial contours can set `visible=(-110,110)`. They disappear outside that signed
range and shrink about their local centre over the final 10 degrees near each
edge. This supports hiding the far eye in profile and the entire face from
behind. It is an authored visibility rule, not automatic feature reconstruction.

A same-color ribbon can declare `root="body"`. Internal outline samples of the
ribbon and named parent are removed where they enter the other's actual fill
within 2.8 starting half-widths of the projected root. Fill triangles and motion
anchors are preserved. The restriction to identical opaque fills prevents
silently removing a skin/clothing material boundary. This creates a continuous
sleeve/body outline without hiding all subsequent arm crossings.

`Ribbon(..., foreshorten=1.0)` optionally straightens the intermediate projected
chain when its projected length is small relative to spatial chain length.
The correction blends from zero at ratio 0.55 to full at 0.30, retaining the
first and last projected anchors. Default is 0.0. It changes only drawn
intermediate controls; it does not move IK joints or grip endpoints.

A point-anchored `Contour(..., grip=True)` draws an explicitly authored closed
hand or finger detail while its joint actually holds a prop. Local origin stays
at the final hand joint; local +Y points towards the projected centre of that
prop, and both coordinates remain in metres. It appears only for `Held` motion
(including a held item being lowered above a support), so failed acquisition,
approach and completed release do not leave floating fingers. It requires no
`end`, `orient` or shared `frame`. The renderer places this contour above only
the item held by that joint; the ordinary palm and sleeve retain their existing
behind-item ordering. This changes drawings, not hand poses, contact targets,
grip offsets or prop trajectories. A nearly end-on grip uses screen up when
the projected hand-to-centre direction is degenerate. Finger shape, reach and
proportions remain authored; this is not finger IK or automatic handle grasping.

The vector example uses angular shoe outlines with a raised upper and an inset
sole instead of foot-to-toe ribbon capsules. Both projected support anchors
remain inside the shoe throughout its turn. Masked side panels on the trousers
change with the view; these are authored vector fills, not mesh lighting.

View drawings must be supplied by the author. The engine does not automatically
choose expressions from actions, import arbitrary SVG documents or raster cutouts,
or supply a general graphic-constraint solver. Expressions and hand shapes
are authored explicitly; `grip=True` gates visibility on actual ownership.
Legacy `face` / `blink` settings affect the
native face; vector facial features use drawing controls. Parts whose required
anchors are behind the camera are omitted. Mesh-only prop visuals remain a
separate feature; vector prop appearances are not implemented. Vector sketches
use the existing depth-tested line exporter and currently omit the legacy
sketch grid/shadow blobs, while raster output retains ground and shadows.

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
- Some strike poses and contact transitions still need visual refinement.
  The API and renderer are experimental, with Linux as the current development
  platform.
