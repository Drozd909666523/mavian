//! Two-dimensional authoring data. Projection never changes the motion rig.
use crate::{ModelError, Rig};
use mavian_core::{Fingerprint, StableHasher};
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
#[derive(Clone, Debug, PartialEq)]
pub struct VectorPath {
    commands: Vec<PathCommand>,
}
fn mix(a: Point2, b: Point2, u: f64) -> Point2 {
    (a.0 + (b.0 - a.0) * u, a.1 + (b.1 - a.1) * u)
}
impl VectorPath {
    pub fn new(commands: Vec<PathCommand>) -> Result<Self, ModelError> {
        let p = Self { commands };
        p.validate()?;
        Ok(p)
    }
    pub fn commands(&self) -> &[PathCommand] {
        &self.commands
    }
    pub fn closed(&self) -> bool {
        matches!(self.commands.last(), Some(PathCommand::Close))
    }
    pub fn validate(&self) -> Result<(), ModelError> {
        if self.commands.len() < 2 || self.commands.len() > 512 || !matches!(self.commands[0], PathCommand::Move(_)) {
            return Err(ModelError("a vector path needs one initial move and 1..511 following commands".into()));
        }
        for (i, c) in self.commands.iter().enumerate() {
            let points = match c {
                PathCommand::Move(p) => {
                    if i != 0 {
                        return Err(ModelError("a vector path currently supports one contour".into()));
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
            if points.iter().any(|p| !p.0.is_finite() || !p.1.is_finite() || p.0.abs() > 100.0 || p.1.abs() > 100.0) {
                return Err(ModelError("vector coordinates must be finite and within +/-100 local units".into()));
            }
        }
        if self.closed() && self.flatten(0.001).len() < 3 {
            return Err(ModelError("a closed vector path needs at least three distinct points".into()));
        }
        Ok(())
    }
    pub fn compatible(&self, other: &Self) -> bool {
        self.commands.len() == other.commands.len()
            && self.commands.iter().zip(&other.commands).all(|(a, b)| std::mem::discriminant(a) == std::mem::discriminant(b))
    }
    /// Add the target's control-point delta, retaining command topology.
    pub fn add_delta(&mut self, base: &Self, target: &Self, weight: f64) {
        let add = |p: &mut Point2, b: Point2, t: Point2| {
            p.0 += (t.0 - b.0) * weight;
            p.1 += (t.1 - b.1) * weight;
        };
        for ((p, b), t) in self.commands.iter_mut().zip(&base.commands).zip(&target.commands) {
            match (p, b, t) {
                (PathCommand::Move(p), PathCommand::Move(b), PathCommand::Move(t))
                | (PathCommand::Line(p), PathCommand::Line(b), PathCommand::Line(t)) => add(p, *b, *t),
                (PathCommand::Cubic(p, q, r), PathCommand::Cubic(a, b, c), PathCommand::Cubic(x, y, z)) => {
                    add(p, *a, *x);
                    add(q, *b, *y);
                    add(r, *c, *z);
                }
                _ => {}
            }
        }
    }
    /// Adaptive cubic subdivision; tolerance is measured in local drawing units.
    pub fn flatten(&self, tolerance: f64) -> Vec<Point2> {
        fn curve(a: Point2, b: Point2, c: Point2, d: Point2, tol: f64, depth: u32, out: &mut Vec<Point2>) {
            let line = (d.0 - a.0, d.1 - a.1);
            let length = mavian_core::m::hypot(line.0, line.1);
            let distance = |p: Point2| {
                if length < 1e-12 {
                    mavian_core::m::hypot(p.0 - a.0, p.1 - a.1)
                } else {
                    ((p.0 - a.0) * line.1 - (p.1 - a.1) * line.0).abs() / length
                }
            };
            // Collinear controls can overshoot the endpoints: also bound the
            // control polygon's excess length before replacing it by a chord.
            let polygon = mavian_core::m::hypot(b.0 - a.0, b.1 - a.1)
                + mavian_core::m::hypot(c.0 - b.0, c.1 - b.1)
                + mavian_core::m::hypot(d.0 - c.0, d.1 - c.1);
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
        if self.closed() && out.len() > 1 && out.first() == out.last() {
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
#[derive(Clone, Debug, PartialEq)]
pub struct DrawView {
    pub joint: usize,
    pub paths: BTreeMap<i32, VectorPath>,
    pub visible: Option<(f64, f64)>,
    /// Complete projection keys, including views where this part is absent.
    pub presence: BTreeMap<i32, f64>,
    pub over: BTreeMap<i32, Vec<String>>,
}
impl DrawView {
    pub fn visibility(&self, angle: f64) -> f64 {
        let range = self.visible.map_or(1.0, |(a, b)| ((angle - a) / 10.0).clamp(0.0, 1.0).min(((b - angle) / 10.0).clamp(0.0, 1.0)));
        let mut keys: Vec<_> = self.presence.iter().map(|(a, w)| (*a as f64, *w)).collect();
        if keys.is_empty() {
            return range;
        }
        keys.insert(0, (keys.last().unwrap().0 - 360.0, keys.last().unwrap().1));
        keys.push((keys[1].0 + 360.0, keys[1].1));
        range
            * keys
                .windows(2)
                .find_map(|w| {
                    (angle >= w[0].0 && angle <= w[1].0).then(|| {
                        let u = (angle - w[0].0) / (w[1].0 - w[0].0);
                        w[0].1 + (w[1].1 - w[0].1) * u
                    })
                })
                .unwrap_or(0.0)
    }
    pub fn over_at(&self, angle: f64) -> &[String] {
        let distance = |a: i32| ((angle - a as f64 + 180.0).rem_euclid(360.0) - 180.0).abs();
        self.over.iter().min_by(|(a, _), (b, _)| distance(**a).total_cmp(&distance(**b))).map_or(&[], |(_, v)| v)
    }
}
#[derive(Clone, Debug, PartialEq)]
pub struct DrawStyle {
    pub view: Option<DrawView>,
    pub frame: Option<String>,
    /// Project an XY facial landmark with a forward offset in the parent frame.
    pub landmark: Option<[f64; 3]>,
    /// Contact-facing contour shown only while its joint holds a prop.
    pub grip: bool,
    pub clip: Option<String>,
    pub covered_by: Vec<String>,
    /// Seamless attachment near a ribbon root or within a contour's bounds.
    pub root: Option<String>,
    pub foreshorten: f64,
    pub fill: Option<Paint>,
    /// Fraction of the scene line width; zero disables the outline.
    pub line: f64,
    /// Render-only depth offset towards the camera, metres at actor scale 1.
    pub depth: f64,
}
impl Default for DrawStyle {
    fn default() -> Self {
        Self {
            fill: Some(Paint::Paper),
            line: 0.6,
            depth: 0.0,
            view: None,
            frame: None,
            landmark: None,
            grip: false,
            clip: None,
            covered_by: Vec::new(),
            root: None,
            foreshorten: 0.0,
        }
    }
}
#[derive(Clone, Debug)]
pub enum DrawKind {
    Contour {
        joint: usize,
        /// With an end anchor, local Y is a fraction of its projected span;
        /// local X remains a width in metres. Otherwise both axes use metres.
        end: Option<usize>,
        orient: Option<[usize; 2]>,
        path: VectorPath,
        morphs: BTreeMap<String, VectorPath>,
        variants: BTreeMap<String, VectorPath>,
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
    pub fn touches(&self, j: usize) -> bool {
        match &self.kind {
            DrawKind::Contour { joint, end, .. } => *joint == j || *end == Some(j),
            DrawKind::Ribbon { joints, .. } => joints.last() == Some(&j),
        }
    }
    pub fn view_path(&self, forms: &BTreeMap<String, f64>, variant: Option<&str>, angle: f64) -> Option<VectorPath> {
        let DrawKind::Contour { path, morphs, variants, .. } = &self.kind else { return None };
        let mut result = path.clone();
        if let Some(view) = &self.style.view
            && !view.paths.is_empty()
        {
            let mut paths = view.paths.clone();
            paths.entry(0).or_insert_with(|| path.clone());
            let mut keys: Vec<_> = paths.iter().map(|(a, p)| (*a as f64, p)).collect();
            keys.insert(0, (keys.last().unwrap().0 - 360.0, keys.last().unwrap().1));
            keys.push((keys[1].0 + 360.0, keys[1].1));
            for w in keys.windows(2) {
                if angle >= w[0].0 && angle <= w[1].0 {
                    result = w[0].1.clone();
                    result.add_delta(w[0].1, w[1].1, (angle - w[0].0) / (w[1].0 - w[0].0));
                    break;
                }
            }
        }
        if let Some(p) = variant.and_then(|n| variants.get(n)) {
            result = p.clone();
        }
        for (n, t) in morphs {
            if let Some(w) = forms.get(n) {
                result.add_delta(path, t, *w);
            }
        }
        Some(result)
    }
    pub fn path(&self, forms: &BTreeMap<String, f64>, variant: Option<&str>) -> Option<VectorPath> {
        let DrawKind::Contour { path, morphs, variants, .. } = &self.kind else { return None };
        let mut result = variant.and_then(|s| variants.get(s)).unwrap_or(path).clone();
        for (name, target) in morphs {
            if let Some(w) = forms.get(name) {
                result.add_delta(path, target, *w);
            }
        }
        Some(result)
    }
}
#[derive(Clone)]
pub struct Drawing {
    parts: Vec<DrawPart>,
    over: Vec<(String, String)>,
    fingerprint: Fingerprint,
}
impl std::fmt::Debug for Drawing {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Drawing(parts={}, digest={})", self.parts.len(), self.fingerprint)
    }
}
impl Drawing {
    pub fn new(parts: Vec<DrawPart>, over: Vec<(String, String)>, rig: &Rig) -> Result<Arc<Self>, ModelError> {
        let mut h = StableHasher::new();
        h.add(&format!("{parts:?}{over:?}"));
        let drawing = Self { parts, over, fingerprint: h.finish() };
        drawing.validate(rig)?;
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
    pub fn channels(&self) -> BTreeSet<&str> {
        self.parts
            .iter()
            .flat_map(|p| match &p.kind {
                DrawKind::Contour { morphs, .. } => morphs.keys().map(String::as_str).collect::<Vec<_>>(),
                _ => Vec::new(),
            })
            .collect()
    }
    pub fn validate(&self, rig: &Rig) -> Result<(), ModelError> {
        let mut names = BTreeSet::new();
        if self.parts.is_empty() || self.parts.len() > 4096 {
            return Err(ModelError("a drawing needs 1..4096 parts".into()));
        }
        for p in &self.parts {
            if p.name.is_empty() || !names.insert(&p.name) {
                return Err(ModelError("drawing part names must be nonempty and unique".into()));
            }
            if !p.style.foreshorten.is_finite() || !(0.0..=1.0).contains(&p.style.foreshorten) {
                return Err(ModelError("foreshorten must be in [0,1]".into()));
            }
            if !p.style.line.is_finite() || p.style.line < 0.0 || p.style.line > 10.0 || !p.style.depth.is_finite() || p.style.depth.abs() > 1.0 {
                return Err(ModelError("drawing line must be in [0,10] and depth in [-1,1] metres".into()));
            }
            if let Some(Paint::Color(c)) = &p.style.fill
                && (c[3] != 1.0 || c.iter().any(|v| !v.is_finite() || !(0.0..=1.0).contains(v)))
            {
                return Err(ModelError("drawing fill must be an opaque finite color".into()));
            }
            for name in p.style.frame.iter().chain(p.style.clip.iter()).chain(p.style.covered_by.iter()) {
                let i = self.part(name).ok_or_else(|| ModelError("unknown drawing mask/frame".into()))?;
                if name == &p.name || self.parts[i].style.fill.is_none() {
                    return Err(ModelError("drawing masks/frames require a distinct filled part".into()));
                }
            }
            if let Some(point) = p.style.landmark {
                if p.style.frame.is_none() || point.iter().any(|v| !v.is_finite() || v.abs() > 10.0) {
                    return Err(ModelError("landmarks require a contour frame and finite coordinates within +/-10 metres".into()));
                }
                let parent = &self.parts[self.part(p.style.frame.as_ref().unwrap()).unwrap()];
                if !matches!(parent.kind, DrawKind::Contour { end: None, .. }) {
                    return Err(ModelError("landmarks require a point-anchored contour frame".into()));
                }
            }
            if p.style.grip && (!matches!(p.kind, DrawKind::Contour { end: None, orient: None, .. }) || p.style.frame.is_some()) {
                return Err(ModelError("grip drawings require an independent point-anchored contour without orient".into()));
            }
            if let Some(name) = &p.style.frame {
                let parent = &self.parts[self.part(name).unwrap()];
                if !matches!(parent.kind, DrawKind::Contour { .. }) || !matches!(p.kind, DrawKind::Contour { .. }) || parent.style.frame.is_some() {
                    return Err(ModelError("shared contour frames require a direct contour parent".into()));
                }
            }
            if let Some(view) = &p.style.view {
                if view.joint >= rig.len()
                    || view.paths.keys().any(|a| *a < -180 || *a >= 180)
                    || view.presence.iter().any(|(a, w)| *a < -180 || *a >= 180 || !w.is_finite() || !(0.0..=1.0).contains(w))
                    || view.over.iter().any(|(a, names)| *a < -180 || *a >= 180 || names.iter().any(|n| n == &p.name || self.part(n).is_none()))
                    || view.visible.is_some_and(|(a, b)| !a.is_finite() || !b.is_finite() || a >= b || a < -180.0 || b > 180.0)
                {
                    return Err(ModelError("invalid vector view anchors or angle range".into()));
                }
                let DrawKind::Contour { path, .. } = &p.kind else {
                    return Err(ModelError("view paths require a contour".into()));
                };
                for target in view.paths.values() {
                    target.validate()?;
                    let area = |p: &VectorPath| {
                        let points = p.flatten(0.001);
                        points.iter().zip(points.iter().cycle().skip(1)).take(points.len()).map(|(a, b)| a.0 * b.1 - a.1 * b.0).sum::<f64>()
                    };
                    if path.closed() && area(path) * area(target) <= 0.0 {
                        return Err(ModelError("closed angular views must preserve winding and landmark correspondence".into()));
                    }
                    if !path.compatible(target) {
                        return Err(ModelError("view paths require corresponding commands".into()));
                    }
                }
            }
            if let Some(root) = &p.style.root {
                let parent = self.part(root).ok_or_else(|| ModelError("unknown drawing root".into()))?;
                if root == &p.name || p.style.fill.is_none() || p.style.fill != self.parts[parent].style.fill {
                    return Err(ModelError("seamless roots require distinct parts with the same opaque fill".into()));
                }
            }
            match &p.kind {
                DrawKind::Contour { joint, end, orient, path, morphs, variants } => {
                    if std::iter::once(*joint).chain(end.iter().copied()).chain(orient.iter().flatten().copied()).any(|j| j >= rig.len()) {
                        return Err(ModelError("drawing anchor is outside the rig".into()));
                    }
                    if end == &Some(*joint) {
                        return Err(ModelError("a contour's span anchors must be distinct".into()));
                    }
                    path.validate()?;
                    for (name, target) in morphs.iter().chain(variants) {
                        if name.is_empty() || name == "default" {
                            return Err(ModelError("drawing state/channel names must be nonempty and cannot be 'default'".into()));
                        }
                        target.validate()?;
                    }
                    if morphs.values().any(|t| !path.compatible(t)) || (!morphs.is_empty() && variants.values().any(|t| !path.compatible(t))) {
                        return Err(ModelError("morphs and replacements on a morphed contour must have matching path commands".into()));
                    }
                    if p.style.fill.is_some() && std::iter::once(path).chain(morphs.values()).chain(variants.values()).any(|t| !t.closed()) {
                        return Err(ModelError("filled vector contours must be closed".into()));
                    }
                }
                DrawKind::Ribbon { joints, widths } => {
                    if joints.len() < 2
                        || joints.len() > 64
                        || joints.len() != widths.len()
                        || joints.iter().any(|j| *j >= rig.len())
                        || widths.iter().any(|w| !w.is_finite() || *w <= 0.0 || *w > 10.0)
                    {
                        return Err(ModelError("a ribbon needs 2..64 rig joints and positive finite half-widths".into()));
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
