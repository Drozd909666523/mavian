//! Drawn appearance of a character. The drawing is the master: the rig only
//! supplies view angles and anchor points, and a drawing never moves the rig.
//!
//! A contour part is drawn in one or more views (keys) on a yaw x pitch grid.
//! Between keys its outline is blended (see `shape`); outside the drawn views it
//! may be absent. A part is bound to one joint (it follows that joint) or to a
//! chain of joints (it bends with the chain, like one drawn limb).
use crate::{ModelError, Rig, shape};
use mavian_core::{Fingerprint, StableHasher, m};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::Arc,
};

pub type Point2 = (f64, f64);
#[derive(Clone, Debug, PartialEq)]
pub enum PathCommand {
    Move(Point2),
    Line(Point2),
    Cubic(Point2, Point2, Point2),
    Close,
}
/// One outline with optional named marks that tell which places correspond
/// between views of the same part.
#[derive(Clone, Debug, PartialEq)]
pub struct VectorPath {
    commands: Vec<PathCommand>,
    marks: Vec<(String, Point2)>,
}
fn mix(a: Point2, b: Point2, u: f64) -> Point2 {
    (a.0 + (b.0 - a.0) * u, a.1 + (b.1 - a.1) * u)
}
fn finite(p: Point2) -> bool {
    p.0.is_finite() && p.1.is_finite() && p.0.abs() <= 100.0 && p.1.abs() <= 100.0
}
impl VectorPath {
    pub fn new(commands: Vec<PathCommand>) -> Result<Self, ModelError> {
        Self::with_marks(commands, Vec::new())
    }
    pub fn with_marks(commands: Vec<PathCommand>, marks: Vec<(String, Point2)>) -> Result<Self, ModelError> {
        let p = Self { commands, marks };
        p.validate()?;
        Ok(p)
    }
    pub fn commands(&self) -> &[PathCommand] {
        &self.commands
    }
    pub fn marks(&self) -> &[(String, Point2)] {
        &self.marks
    }
    pub fn closed(&self) -> bool {
        matches!(self.commands.last(), Some(PathCommand::Close))
    }
    /// The same outline with every point (and mark) mapped by `f`.
    pub fn map(&self, f: impl Fn(Point2) -> Point2) -> Self {
        let commands = self
            .commands
            .iter()
            .map(|c| match c {
                PathCommand::Move(p) => PathCommand::Move(f(*p)),
                PathCommand::Line(p) => PathCommand::Line(f(*p)),
                PathCommand::Cubic(a, b, c) => PathCommand::Cubic(f(*a), f(*b), f(*c)),
                PathCommand::Close => PathCommand::Close,
            })
            .collect();
        Self { commands, marks: self.marks.iter().map(|(n, p)| (n.clone(), f(*p))).collect() }
    }
    pub fn validate(&self) -> Result<(), ModelError> {
        if self.commands.len() < 2 || self.commands.len() > 4096 || !matches!(self.commands[0], PathCommand::Move(_)) {
            return Err(ModelError("a vector path needs one initial move and 1..4095 following commands".into()));
        }
        for (i, c) in self.commands.iter().enumerate() {
            let points = match c {
                PathCommand::Move(p) => {
                    if i != 0 {
                        return Err(ModelError("a vector path holds one outline; split subpaths into named parts".into()));
                    }
                    vec![*p]
                }
                PathCommand::Line(p) => vec![*p],
                PathCommand::Cubic(a, b, c) => vec![*a, *b, *c],
                PathCommand::Close => {
                    if i + 1 != self.commands.len() {
                        return Err(ModelError("close must end a vector path".into()));
                    }
                    Vec::new()
                }
            };
            if points.iter().any(|p| !finite(*p)) {
                return Err(ModelError("vector coordinates must be finite and within +/-100 local units".into()));
            }
        }
        if self.closed() && self.flatten(0.001).len() < 3 {
            return Err(ModelError("a closed vector path needs at least three distinct points".into()));
        }
        let mut names = BTreeSet::new();
        for (name, p) in &self.marks {
            if name.is_empty() || !names.insert(name) || !finite(*p) {
                return Err(ModelError("path marks need unique nonempty names and finite positions".into()));
            }
        }
        Ok(())
    }
    /// Adaptive cubic subdivision; tolerance is measured in local drawing units.
    pub fn flatten(&self, tolerance: f64) -> Vec<Point2> {
        fn curve(a: Point2, b: Point2, c: Point2, d: Point2, tol: f64, depth: u32, out: &mut Vec<Point2>) {
            let line = (d.0 - a.0, d.1 - a.1);
            let length = m::hypot(line.0, line.1);
            let distance = |p: Point2| {
                if length < 1e-12 { m::hypot(p.0 - a.0, p.1 - a.1) } else { ((p.0 - a.0) * line.1 - (p.1 - a.1) * line.0).abs() / length }
            };
            // Collinear controls can overshoot the endpoints: also bound the
            // control polygon's excess length before replacing it by a chord.
            let polygon = m::hypot(b.0 - a.0, b.1 - a.1) + m::hypot(c.0 - b.0, c.1 - b.1) + m::hypot(d.0 - c.0, d.1 - c.1);
            if depth >= 12 || (distance(b).max(distance(c)) <= tol && polygon - length <= tol * 2.0) {
                out.push(d);
                return;
            }
            let ab = mix(a, b, 0.5);
            let bc = mix(b, c, 0.5);
            let cd = mix(c, d, 0.5);
            let abc = mix(ab, bc, 0.5);
            let bcd = mix(bc, cd, 0.5);
            let mid = mix(abc, bcd, 0.5);
            curve(a, ab, abc, mid, tol, depth + 1, out);
            curve(mid, bcd, cd, d, tol, depth + 1, out);
        }
        let mut out = Vec::new();
        let mut previous = (0.0, 0.0);
        for c in &self.commands {
            match *c {
                PathCommand::Move(p) | PathCommand::Line(p) => {
                    out.push(p);
                    previous = p;
                }
                PathCommand::Cubic(a, b, c) => {
                    curve(previous, a, b, c, tolerance.max(1e-6), 0, &mut out);
                    previous = c;
                }
                PathCommand::Close => {}
            }
        }
        out.dedup_by(|a, b| (a.0 - b.0).abs() + (a.1 - b.1).abs() < 1e-10);
        if self.closed() && out.len() > 1 && (out[0].0 - out.last().unwrap().0).abs() + (out[0].1 - out.last().unwrap().1).abs() < 1e-10 {
            out.pop();
        }
        out
    }
}
#[derive(Clone, Debug, PartialEq)]
pub enum Paint {
    Paper,
    Ink,
    Color([f32; 4]),
}

/// One drawn view of a contour part.
#[derive(Clone, Debug, PartialEq)]
pub struct Key {
    /// Degrees. Yaw 0 shows the view joint's front, 90 its right side.
    pub yaw: f64,
    /// Degrees. Positive: seen from above.
    pub pitch: f64,
    /// `None`: the part is absent from this view.
    pub path: Option<VectorPath>,
    /// Rest positions of the bound joints in this view, the first at the origin.
    /// `None`: taken from the rig's rest pose projected into this view.
    pub bones: Option<Vec<Point2>>,
    /// Draw order within the part's layer in this view (higher covers lower).
    pub order: f64,
    /// Parts this part covers in this view whatever their depth.
    pub over: Vec<String>,
}
impl Key {
    pub fn new(yaw: f64, pitch: f64, path: Option<VectorPath>) -> Self {
        Self { yaw, pitch, path, bones: None, order: 0.0, over: Vec::new() }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct DrawStyle {
    pub fill: Option<Paint>,
    /// Fraction of the scene line width; zero disables the outline.
    pub line: f64,
    /// Render-only depth offset towards the camera, metres at actor scale 1.
    pub depth: f64,
    /// Parts of one layer cover each other by draw order, whatever their depth.
    /// Default: the first bound joint's name.
    pub layer: Option<String>,
    /// Show the part only inside another part's fill.
    pub clip: Option<String>,
    /// Seamless attachment to another part with the same fill.
    pub root: Option<String>,
    /// Contact-facing contour shown only while its joint holds a prop.
    pub grip: bool,
    /// Ribbons only: straighten a strongly foreshortened chain.
    pub foreshorten: f64,
}
impl Default for DrawStyle {
    fn default() -> Self {
        Self { fill: Some(Paint::Paper), line: 0.6, depth: 0.0, layer: None, clip: None, root: None, grip: false, foreshorten: 0.0 }
    }
}
#[derive(Clone, Debug)]
pub enum DrawKind {
    Contour {
        /// One joint (the part follows it) or a chain (the part bends with it).
        bind: Vec<usize>,
        /// The joint whose orientation to the camera selects the view.
        view: usize,
        keys: Vec<Key>,
        /// Shape channels: targets drawn against the base key, added by weight.
        morphs: BTreeMap<String, VectorPath>,
        /// Replacement drawings (hand phases, mouth shapes), each with its own
        /// views; selected on a track or by interaction state.
        variants: BTreeMap<String, Vec<Key>>,
        /// Where the part sits in 3D, relative to its joint in the rest pose,
        /// when front and side drawings give it; between views the drawing is
        /// moved to this point's projection instead of sliding linearly.
        anchor: Option<[f64; 3]>,
    },
    /// Joint-following 2D ribbons, with one half-width in metres per joint.
    Ribbon { joints: Vec<usize>, widths: Vec<f64> },
}
#[derive(Clone, Debug)]
pub struct DrawPart {
    pub name: String,
    pub kind: DrawKind,
    pub style: DrawStyle,
}
impl DrawPart {
    /// Does the part end at (or hang on) joint `j`?
    pub fn touches(&self, j: usize) -> bool {
        match &self.kind {
            DrawKind::Contour { bind, .. } => bind.last() == Some(&j),
            DrawKind::Ribbon { joints, .. } => joints.last() == Some(&j),
        }
    }
    pub fn first_joint(&self) -> usize {
        match &self.kind {
            DrawKind::Contour { bind, .. } => bind[0],
            DrawKind::Ribbon { joints, .. } => joints[0],
        }
    }
}

#[derive(Clone, Debug)]
struct PreparedKey {
    yaw: f64,
    pitch: f64,
    samples: Option<Vec<Point2>>,
    bones: Vec<Point2>,
    order: f64,
    over: Vec<String>,
}
#[derive(Clone, Debug)]
struct Prepared {
    closed: bool,
    anchor: Option<[f64; 3]>,
    keys: Vec<PreparedKey>,
    /// per-sample offsets of each shape channel
    morphs: BTreeMap<String, Vec<Point2>>,
    variants: BTreeMap<String, Prepared>,
}

/// A part's outline for one frame, in its first bound joint's view coordinates.
#[derive(Clone, Debug)]
pub struct Shape<'a> {
    pub points: Vec<Point2>,
    pub closed: bool,
    /// Rest positions of the bound joints in the same coordinates.
    pub bones: Vec<Point2>,
    pub order: f64,
    pub over: &'a [String],
}

#[derive(Clone)]
pub struct Drawing {
    parts: Vec<DrawPart>,
    over: Vec<(String, String)>,
    prepared: Vec<Option<Prepared>>,
    fingerprint: Fingerprint,
}
impl std::fmt::Debug for Drawing {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Drawing(parts={}, digest={})", self.parts.len(), self.fingerprint)
    }
}

/// The orthographic view basis for a yaw and pitch, in the view joint's frame.
pub fn view_basis(yaw: f64, pitch: f64) -> ([f64; 3], [f64; 3]) {
    let (sa, ca) = m::sin_cos(yaw.to_radians());
    let (sp, cp) = m::sin_cos(pitch.to_radians());
    ([ca, 0.0, -sa], [-sa * sp, cp, -ca * sp])
}

/// Linear weights of grid keys at (yaw, pitch): rows of equal pitch, yaw cyclic
/// within a row.
fn grid_weights(keys: &[(f64, f64)], yaw: f64, pitch: f64) -> Vec<(usize, f64)> {
    let mut rows: Vec<f64> = keys.iter().map(|k| k.1).collect();
    rows.sort_by(f64::total_cmp);
    rows.dedup();
    let pitch = pitch.clamp(rows[0], *rows.last().unwrap());
    let upper = rows.partition_point(|r| *r < pitch).min(rows.len() - 1);
    let row_weights: Vec<(f64, f64)> = if rows[upper] == pitch || upper == 0 {
        vec![(rows[upper], 1.0)]
    } else {
        let (a, b) = (rows[upper - 1], rows[upper]);
        let t = (pitch - a) / (b - a);
        vec![(a, 1.0 - t), (b, t)]
    };
    let yaw = (yaw + 180.0).rem_euclid(360.0) - 180.0;
    let mut out = Vec::new();
    for (row, w) in row_weights {
        let mut entries: Vec<(f64, usize)> = keys.iter().enumerate().filter(|(_, k)| k.1 == row).map(|(i, k)| (k.0, i)).collect();
        entries.sort_by(|a, b| a.0.total_cmp(&b.0));
        if entries.len() == 1 {
            out.push((entries[0].1, w));
            continue;
        }
        let n = entries.len();
        let next = entries.partition_point(|e| e.0 <= yaw);
        let (a, b) = if next == 0 || next == n {
            (entries[n - 1], entries[0])
        } else {
            (entries[next - 1], entries[next])
        };
        let span = (b.0 - a.0).rem_euclid(360.0);
        let t = if span > 0.0 { (yaw - a.0).rem_euclid(360.0) / span } else { 0.0 };
        out.push((a.1, w * (1.0 - t)));
        out.push((b.1, w * t));
    }
    out.retain(|(_, w)| *w > 0.0);
    out
}

impl Prepared {
    fn shape(&self, yaw: f64, pitch: f64, forms: &BTreeMap<String, f64>) -> Option<Shape<'_>> {
        let grid: Vec<_> = self.keys.iter().map(|k| (k.yaw, k.pitch)).collect();
        let weights = grid_weights(&grid, yaw, pitch);
        let present: Vec<_> = weights.iter().filter(|(i, w)| *w > 0.0 && self.keys[*i].samples.is_some()).copied().collect();
        let total: f64 = present.iter().map(|(_, w)| w).sum();
        let all: f64 = weights.iter().map(|(_, w)| w).sum();
        if present.is_empty() || total < 0.5 * all - 1e-9 {
            return None;
        }
        let nearest = present.iter().copied().max_by(|a, b| a.1.total_cmp(&b.1).then(b.0.cmp(&a.0))).unwrap().0;
        let key = &self.keys[nearest];
        let bones: Vec<Point2> = (0..key.bones.len())
            .map(|b| {
                present.iter().fold((0.0, 0.0), |acc, (i, w)| {
                    let p = self.keys[*i].bones[b];
                    (acc.0 + p.0 * w / total, acc.1 + p.1 * w / total)
                })
            })
            .collect();
        let views: Vec<(&[Point2], f64)> = present.iter().map(|(i, w)| (self.keys[*i].samples.as_deref().unwrap(), w / total)).collect();
        let mut points = shape::blend(&views, self.closed);
        // turning towards a view where it is absent, the part narrows to nothing
        // across the screen, as a feature turning away does, instead of popping
        let presence = total / all;
        if presence < 1.0 - 1e-9 {
            let squash = ((presence - 0.5) / 0.5).clamp(0.0, 1.0);
            let c = shape::centroid(&points);
            for p in &mut points {
                p.0 = c.0 + (p.0 - c.0) * squash;
            }
        }
        if let Some(a) = self.anchor {
            // Drawn views stay exactly as drawn: the anchor only bends the
            // straight path that linear blending takes between them into the
            // point's true projection. (Moving the centroid onto the anchor
            // instead displaced parts whose drawn centroid is no fixed point,
            // such as hair drawn where it shows around a face.)
            let project = |yaw: f64, pitch: f64| {
                let (r, u) = view_basis(yaw, pitch);
                (a[0] * r[0] + a[1] * r[1] + a[2] * r[2], a[0] * u[0] + a[1] * u[1] + a[2] * u[2])
            };
            let want = project(yaw, pitch);
            let along = present.iter().fold((0.0, 0.0), |acc, (i, w)| {
                let p = project(self.keys[*i].yaw, self.keys[*i].pitch);
                (acc.0 + p.0 * w / total, acc.1 + p.1 * w / total)
            });
            for p in &mut points {
                p.0 += want.0 - along.0;
                p.1 += want.1 - along.1;
            }
        }
        for (name, delta) in &self.morphs {
            if let Some(w) = forms.get(name) {
                for (p, d) in points.iter_mut().zip(delta) {
                    p.0 += d.0 * w;
                    p.1 += d.1 * w;
                }
            }
        }
        Some(Shape { points, closed: self.closed, bones, order: key.order, over: &key.over })
    }
}

impl Drawing {
    pub fn new(parts: Vec<DrawPart>, over: Vec<(String, String)>, rig: &Rig) -> Result<Arc<Self>, ModelError> {
        let mut h = StableHasher::new();
        h.add(&format!("{parts:?}{over:?}"));
        let mut drawing = Self { parts, over, prepared: Vec::new(), fingerprint: h.finish() };
        drawing.validate(rig)?;
        drawing.prepared = drawing.parts.iter().map(|p| prepare(p, rig)).collect::<Result<_, _>>()?;
        Ok(Arc::new(drawing))
    }
    pub fn parts(&self) -> &[DrawPart] {
        &self.parts
    }
    pub fn over(&self) -> &[(String, String)] {
        &self.over
    }
    pub fn part(&self, name: &str) -> Option<usize> {
        self.parts.iter().position(|p| p.name == name)
    }
    pub fn layer<'a>(&'a self, part: usize, rig: &'a Rig) -> &'a str {
        let p = &self.parts[part];
        p.style.layer.as_deref().unwrap_or_else(|| rig.joints()[p.first_joint()].name.as_str())
    }
    pub fn channels(&self) -> BTreeSet<&str> {
        self.parts
            .iter()
            .flat_map(|p| match &p.kind {
                DrawKind::Contour { morphs, .. } => morphs.keys().map(String::as_str).collect::<Vec<_>>(),
                _ => Vec::new(),
            })
            .collect()
    }
    /// The part's outline seen at (yaw, pitch) degrees, or `None` where it is
    /// absent. Ribbons have no outline here.
    pub fn shape(&self, part: usize, yaw: f64, pitch: f64, forms: &BTreeMap<String, f64>, variant: Option<&str>) -> Option<Shape<'_>> {
        let prepared = self.prepared[part].as_ref()?;
        match variant.and_then(|v| prepared.variants.get(v)) {
            Some(v) => v.shape(yaw, pitch, &BTreeMap::new()),
            None => prepared.shape(yaw, pitch, forms),
        }
    }
    /// Does the part have this replacement drawing?
    pub fn has_variant(&self, part: usize, name: &str) -> bool {
        matches!(&self.parts[part].kind, DrawKind::Contour { variants, .. } if variants.contains_key(name))
    }
    /// Check one set of views; returns whether its outlines are closed.
    fn validate_keys(&self, what: &str, name: &str, bound: usize, keys: &[Key], filled: bool) -> Result<bool, ModelError> {
        if keys.is_empty() || keys.iter().all(|k| k.path.is_none()) {
            return Err(ModelError(format!("{what}: needs at least one drawn view")));
        }
        let mut grid = BTreeSet::new();
        let closed = keys.iter().find_map(|k| k.path.as_ref()).unwrap().closed();
        for k in keys {
            if !k.yaw.is_finite() || !k.pitch.is_finite() || !(-180.0..=180.0).contains(&k.yaw) || !(-90.0..=90.0).contains(&k.pitch) {
                return Err(ModelError(format!("{what}: view keys need yaw in [-180,180] and pitch in [-90,90]")));
            }
            let yaw = if k.yaw == 180.0 { -180.0 } else { k.yaw };
            if !grid.insert((yaw.to_bits(), k.pitch.to_bits())) {
                return Err(ModelError(format!("{what}: two keys at yaw {} pitch {}", k.yaw, k.pitch)));
            }
            if let Some(b) = &k.bones
                && (b.len() != bound || b.iter().any(|p| !finite(*p)))
            {
                return Err(ModelError(format!("{what}: key bones must give one finite point per bound joint")));
            }
            if !k.order.is_finite() || k.over.iter().any(|n| n == name || self.part(n).is_none()) {
                return Err(ModelError(format!("{what}: key order must be finite and over rules must name other known parts")));
            }
            if let Some(path) = &k.path {
                path.validate()?;
                if path.closed() != closed {
                    return Err(ModelError(format!("{what}: all views must be closed outlines or all open lines")));
                }
            }
        }
        if filled && !closed {
            return Err(ModelError(format!("{what}: filled contours must be closed")));
        }
        Ok(closed)
    }
    pub fn validate(&self, rig: &Rig) -> Result<(), ModelError> {
        let mut names = BTreeSet::new();
        if self.parts.is_empty() || self.parts.len() > 4096 {
            return Err(ModelError("a drawing needs 1..4096 parts".into()));
        }
        for p in &self.parts {
            let what = &p.name;
            if p.name.is_empty() || !names.insert(&p.name) {
                return Err(ModelError("drawing part names must be nonempty and unique".into()));
            }
            if !p.style.foreshorten.is_finite() || !(0.0..=1.0).contains(&p.style.foreshorten) {
                return Err(ModelError(format!("{what}: foreshorten must be in [0,1]")));
            }
            if !p.style.line.is_finite() || p.style.line < 0.0 || p.style.line > 10.0 || !p.style.depth.is_finite() || p.style.depth.abs() > 1.0 {
                return Err(ModelError(format!("{what}: line must be in [0,10] and depth in [-1,1] metres")));
            }
            if let Some(Paint::Color(c)) = &p.style.fill
                && (c[3] != 1.0 || c.iter().any(|v| !v.is_finite() || !(0.0..=1.0).contains(v)))
            {
                return Err(ModelError(format!("{what}: fill must be an opaque finite color")));
            }
            if p.style.layer.as_ref().is_some_and(String::is_empty) {
                return Err(ModelError(format!("{what}: layer names must be nonempty")));
            }
            if let Some(name) = &p.style.clip {
                let i = self.part(name).ok_or_else(|| ModelError(format!("{what}: unknown clip part '{name}'")))?;
                if name == &p.name || self.parts[i].style.fill.is_none() {
                    return Err(ModelError(format!("{what}: a clip needs another, filled part")));
                }
            }
            if let Some(root) = &p.style.root {
                let parent = self.part(root).ok_or_else(|| ModelError(format!("{what}: unknown root part '{root}'")))?;
                if root == &p.name || p.style.fill.is_none() || p.style.fill != self.parts[parent].style.fill {
                    return Err(ModelError(format!("{what}: a seamless root needs another part with the same opaque fill")));
                }
            }
            match &p.kind {
                DrawKind::Contour { bind, view, keys, morphs, variants, anchor } => {
                    if anchor.is_some_and(|a| a.iter().any(|v| !v.is_finite() || v.abs() > 100.0)) {
                        return Err(ModelError(format!("{what}: a 3D anchor must be finite")));
                    }
                    if bind.is_empty() || bind.len() > 64 || bind.iter().chain([view]).any(|j| *j >= rig.len()) {
                        return Err(ModelError(format!("{what}: bind 1..64 joints of the rig")));
                    }
                    if bind.windows(2).any(|w| w[0] == w[1]) {
                        return Err(ModelError(format!("{what}: a bound chain cannot repeat a joint")));
                    }
                    if p.style.grip && bind.len() != 1 {
                        return Err(ModelError(format!("{what}: a grip drawing binds exactly one joint")));
                    }
                    let closed = self.validate_keys(what, &p.name, bind.len(), keys, p.style.fill.is_some())?;
                    for (name, views) in variants {
                        if name.is_empty() || name == "default" {
                            return Err(ModelError(format!("{what}: state names must be nonempty and cannot be 'default'")));
                        }
                        self.validate_keys(&format!("{what} '{name}'"), &p.name, bind.len(), views, p.style.fill.is_some())?;
                    }
                    for (name, target) in morphs {
                        if name.is_empty() || name == "default" {
                            return Err(ModelError(format!("{what}: channel names must be nonempty and cannot be 'default'")));
                        }
                        target.validate()?;
                        if target.closed() != closed {
                            return Err(ModelError(format!("{what}: a morph target must be closed exactly when the part is")));
                        }
                    }
                }
                DrawKind::Ribbon { joints, widths } => {
                    if joints.len() < 2
                        || joints.len() > 64
                        || joints.len() != widths.len()
                        || joints.iter().any(|j| *j >= rig.len())
                        || widths.iter().any(|w| !w.is_finite() || *w <= 0.0 || *w > 10.0)
                    {
                        return Err(ModelError(format!("{what}: a ribbon needs 2..64 rig joints and positive finite half-widths")));
                    }
                }
            }
        }
        for (a, b) in &self.over {
            if a == b || self.part(a).is_none() || self.part(b).is_none() {
                return Err(ModelError("drawing overlap rules need two distinct known part names".into()));
            }
        }
        Ok(())
    }
}

/// Resample every view of a contour part to corresponding samples.
fn prepare(part: &DrawPart, rig: &Rig) -> Result<Option<Prepared>, ModelError> {
    let DrawKind::Contour { bind, view, keys, morphs, variants, anchor } = &part.kind else { return Ok(None) };
    let rest = rig.pose().build().map_err(|e| ModelError(e.0))?;
    let (joints, rots) = rig.fk(&rest, 0.0, 1.0);
    let rest_bones = |yaw: f64, pitch: f64| -> Vec<Point2> {
        let (r, u) = view_basis(yaw, pitch);
        let frame = rots[*view];
        let axis = |v: [f64; 3]| frame * mavian_core::Vec3 { x: v[0], y: v[1], z: v[2] };
        let (right, up) = (axis(r), axis(u));
        bind.iter()
            .map(|j| {
                let d = joints[*j] - joints[bind[0]];
                (d.dot(right), d.dot(up))
            })
            .collect()
    };
    let mut prepared = prepare_views(&part.name, keys, morphs, &rest_bones)?;
    // A single-joint part drawn from the front and from a side has a 3D
    // position, as joints do: across from the front, depth from the side. Between
    // views its drawing moves along that point's true projection. A chain places
    // its drawing by its bones instead.
    let centre = |yaw: f64| {
        keys.iter().find(|k| k.yaw == yaw && k.pitch == 0.0).and_then(|k| k.path.as_ref()).map(|p| shape::centroid(&p.flatten(0.001)))
    };
    let derived = match (centre(0.0), centre(90.0), centre(-90.0)) {
        (Some(f), Some(r), _) => Some([f.0, f.1, -r.0]),
        (Some(f), None, Some(l)) => Some([f.0, f.1, l.0]),
        _ => None,
    };
    prepared.anchor = if bind.len() == 1 { anchor.or(derived) } else { None };
    for (name, views) in variants {
        prepared.variants.insert(name.clone(), prepare_views(&format!("{} '{name}'", part.name), views, &BTreeMap::new(), &rest_bones)?);
    }
    Ok(Some(prepared))
}

fn prepare_views(
    what: &str,
    keys: &[Key],
    morphs: &BTreeMap<String, VectorPath>,
    rest_bones: &dyn Fn(f64, f64) -> Vec<Point2>,
) -> Result<Prepared, ModelError> {
    let drawn: Vec<(usize, &VectorPath)> = keys.iter().enumerate().filter_map(|(i, k)| k.path.as_ref().map(|p| (i, p))).collect();
    let base_index = drawn.iter().find(|(i, _)| keys[*i].yaw == 0.0 && keys[*i].pitch == 0.0).unwrap_or(&drawn[0]).0;
    let base_path = keys[base_index].path.as_ref().unwrap();
    let outline = |p: &VectorPath| shape::Outline::new(p.flatten(0.0005), p.closed());
    let base = outline(base_path);
    let mut order: Vec<(f64, String)> = base_path.marks().iter().map(|(n, p)| (base.locate(*p), n.clone())).collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let order: Vec<String> = order.into_iter().map(|(_, n)| n).collect();
    let section = |label: String, p: &VectorPath| -> Result<shape::Sections, ModelError> {
        let o = shape::orient(outline(p), &base, p.marks(), &order);
        shape::sections(&o, p.marks(), &order, &format!("{what}: {label}"))
    };
    let mut views = Vec::new();
    for (i, path) in &drawn {
        views.push(section(format!("view yaw {} pitch {}", keys[*i].yaw, keys[*i].pitch), path)?);
    }
    let mut targets = Vec::new();
    for (name, path) in morphs {
        targets.push((name.clone(), section(format!("morph '{name}'"), path)?));
    }
    let counts = shape::counts(&views.iter().chain(targets.iter().map(|(_, s)| s)).cloned().collect::<Vec<_>>());
    let mut samples: BTreeMap<usize, Vec<Point2>> = BTreeMap::new();
    for ((i, _), s) in drawn.iter().zip(&views) {
        samples.insert(*i, s.sample(&counts));
    }
    let base_samples = samples[&base_index].clone();
    if order.is_empty() && base_path.closed() {
        // no marks: turn each view's start to its best match with the base view
        for (i, s) in samples.iter_mut() {
            if *i != base_index {
                shape::align(s, &base_samples);
            }
        }
    }
    let morphs = targets
        .iter()
        .map(|(name, s)| (name.clone(), s.sample(&counts).iter().zip(&base_samples).map(|(t, b)| (t.0 - b.0, t.1 - b.1)).collect()))
        .collect();
    let keys = keys
        .iter()
        .enumerate()
        .map(|(i, k)| PreparedKey {
            yaw: if k.yaw == 180.0 { -180.0 } else { k.yaw },
            pitch: k.pitch,
            samples: samples.remove(&i),
            bones: k.bones.clone().unwrap_or_else(|| rest_bones(k.yaw, k.pitch)),
            order: k.order,
            over: k.over.clone(),
        })
        .collect();
    Ok(Prepared { closed: base_path.closed(), anchor: None, keys, morphs, variants: BTreeMap::new() })
}

#[cfg(test)]
mod tests {
    use super::grid_weights;
    #[test]
    fn grid_weights_wrap_yaw_and_clamp_pitch() {
        let keys = [(0.0, 0.0), (90.0, 0.0), (-90.0, 0.0), (-180.0, 0.0), (0.0, 45.0)];
        let w = grid_weights(&keys, 45.0, 0.0);
        assert_eq!(w, vec![(0, 0.5), (1, 0.5)]);
        let w = grid_weights(&keys, 170.0, 0.0);
        assert!(w[0].0 == 1 && (w[0].1 - 1.0 / 9.0).abs() < 1e-12 && w[1].0 == 3 && (w[1].1 - 8.0 / 9.0).abs() < 1e-12);
        let w = grid_weights(&keys, 0.0, 90.0);
        assert_eq!(w, vec![(4, 1.0)]);
        let w = grid_weights(&keys, 0.0, 22.5);
        assert_eq!(w, vec![(0, 0.5), (4, 0.5)]);
    }
}
