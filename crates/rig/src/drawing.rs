//! Drawn appearance of a character. The drawing is the master: the rig only
//! supplies view angles and anchor points, and a drawing never moves the rig.
//!
//! A contour part is drawn in one or more views (keys) on a yaw x pitch grid.
//! Between keys its outline is blended (see `shape`); outside the drawn views it
//! may be absent. A part is bound to one joint (it follows that joint) or to a
//! chain of joints (it bends with the chain, like one drawn limb).
use crate::{ModelError, Rig, shape};
use mavian_core::{Fingerprint, Mat3, StableHasher, Vec3, m};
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
    /// A single-joint part with a 3D anchor sorts against the other parts of
    /// its layer by the anchor's depth, not by draw order alone: an ear turning
    /// behind the head goes behind the face, a face turning away goes under
    /// the hair. Off by default: hand-drawn pages are ordered by the artist.
    pub anchor_depth: bool,
    /// Joints of other chains this part partly follows near them: the shirt's
    /// shoulder with a raised arm, the jeans' top with a bent leg.
    pub follow: Vec<Follow>,
}

/// A part following a joint it is not bound to, near that joint: within
/// `radius` (metres at actor scale 1) of the joint at rest, a point turns
/// with the joint (relative to the joint's parent) by up to `strength` (0..1)
/// of its turn, in 3D about the joint, fading smoothly to nothing at the radius.
/// A negative strength holds back: a sleeve bound to the arm keeps its top with
/// the shirt by turning back a share of the arm's turn near the shoulder.
#[derive(Clone, Debug, PartialEq)]
pub struct Follow {
    pub joint: String,
    pub radius: f64,
    pub strength: f64,
}
impl Default for DrawStyle {
    fn default() -> Self {
        Self { fill: Some(Paint::Paper), line: 0.6, depth: 0.0, layer: None, clip: None, root: None, grip: false, foreshorten: 0.0, anchor_depth: false, follow: Vec::new() }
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
    /// followed joints: (joint, parent, rest turn, the joint's offset from the
    /// first bound joint in the view joint's frame, radius, strength)
    follow: Vec<FollowRest>,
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
    /// A chain between drawn views: each view's (weight, points, bones), to
    /// skin one by one before blending (empty: use points and bones).
    pub keyed: Vec<(f64, Vec<Point2>, Vec<Point2>)>,
    /// How far the part's 3D anchor sits towards the camera from its joint,
    /// metres at actor scale 1 (0 without an anchor); see DrawStyle::anchor_depth.
    pub lift: f64,
    /// Followed bones in this view (see DrawStyle::follow): joint, child,
    /// their rest positions in the outline's coordinates, radius, strength.
    pub follow: Vec<FollowedBone>,
    /// A limb (see 'limb_like'): skinned as rigid pieces, one per bone, with
    /// round caps over its inner joints ('skinned', 'joint_caps').
    pub limb: bool,
}

/// A joint a part partly follows, as seen in one view.
#[derive(Clone, Debug)]
pub struct FollowedBone {
    pub joint: usize,
    /// the joint's parent: the part follows the joint's turn relative to it
    pub parent: Option<usize>,
    /// rest rotations, joint^T * parent: the turn at rest, taken out
    pub rest_turn: Mat3,
    /// the joint at rest in the outline's coordinates
    pub at: Point2,
    pub radius: f64,
    pub strength: f64,
}
impl FollowedBone {
    /// How much a point of the outline (rest coordinates) follows: the
    /// strength, fading smoothly to nothing at the radius.
    pub fn weight(&self, p: Point2) -> f64 {
        let t = (1.0 - m::hypot(p.0 - self.at.0, p.1 - self.at.1) / self.radius).clamp(0.0, 1.0);
        self.strength * t * t * (3.0 - 2.0 * t)
    }
}

/// The bone (index of its first joint among `segments`) nearest to a point.
fn nearest_bone(p: Point2, bones: &[Point2], segments: &[usize]) -> usize {
    let distance = |s: usize| {
        let (a, z) = (bones[s], bones[s + 1]);
        let d = (z.0 - a.0, z.1 - a.1);
        let t = (((p.0 - a.0) * d.0 + (p.1 - a.1) * d.1) / (d.0 * d.0 + d.1 * d.1)).clamp(0.0, 1.0);
        m::hypot(p.0 - a.0 - d.0 * t, p.1 - a.1 - d.1 * t)
    };
    segments.iter().copied().min_by(|a, b| distance(*a).total_cmp(&distance(*b))).unwrap_or(0)
}

impl Shape<'_> {
    /// For a limb, the bone (index of its first joint) each outline point goes
    /// with: its nearest bone in the most weighted drawn view, the same for all
    /// views, so the views' placements blend point by point. None otherwise.
    pub fn limb_assignment(&self) -> Option<Vec<usize>> {
        if !self.limb {
            return None;
        }
        let (points, bones) = match self.keyed.iter().max_by(|a, b| a.0.total_cmp(&b.0)) {
            Some((_, p, b)) => (&p[..], &b[..]),
            None => (&self.points[..], &self.bones[..]),
        };
        let segments: Vec<usize> = (0..bones.len() - 1).filter(|&s| m::hypot(bones[s + 1].0 - bones[s].0, bones[s + 1].1 - bones[s].1) > 1e-5).collect();
        if segments.is_empty() {
            return None;
        }
        Some(points.iter().map(|&p| nearest_bone(p, bones, &segments)).collect())
    }
    /// A limb as polygons to fill together, the way a thick polyline is stroked
    /// with round joins: per bone the whole drawing carried by that bone alone,
    /// cut flat across the bone at its inner joints, plus a disc over each
    /// inner joint as wide as the limb there. Pieces neither stick past the joint on the inside of
    /// a bend nor leave a gap on the outside. None for parts that are not limbs.
    /// `adjust` moves each placed piece (index by index with `points`) as the
    /// rest of the outline is moved after skinning (following other joints).
    ///
    ///
    /// `toward` holds per bone how much it points at the viewer (cos of the
    /// angle between the bone and the line of sight, positive when its far
    /// joint is nearer; empty: all in the screen plane). A limb is a tube: each
    /// cross-section across a bone is a circle, on screen an ellipse as wide as
    /// the limb across the bone and |toward| times that along it, so a
    /// foreshortened piece gets the ellipses of its sections too (a sleeve seen
    /// end-on is round, not the sliver its drawing squeezes to). A part that
    /// ends before a joint (a sleeve above the elbow) is open there: when that
    /// end comes towards the viewer, it reports the opening (see `Opening`).
    pub fn limb_fill(&self, anchors: &[Anchor], scale: f64, toward: &[f64], adjust: &dyn Fn(&mut [Point2])) -> Option<LimbFill> {
        if !self.limb || self.bones.len() < 2 {
            return None;
        }
        let views: Vec<(f64, &[Point2], &[Point2])> = if self.keyed.is_empty() {
            vec![(1.0, &self.points[..], &self.bones[..])]
        } else {
            self.keyed.iter().map(|(w, p, b)| (*w, &p[..], &b[..])).collect()
        };
        let caps = self.cap_centres(anchors, scale);
        let dir = |s: usize| {
            let d = (anchors[s + 1].x - anchors[s].x, anchors[s + 1].y - anchors[s].y);
            let l = m::hypot(d.0, d.1).max(1e-9);
            (d.0 / l, d.1 / l)
        };
        // bones past an inner joint the drawing does not reach (a sleeve ends
        // above the elbow) carry nothing
        let reach = (1..self.bones.len() - 1).find(|j| !caps.iter().any(|c| c.0 == *j)).unwrap_or(self.bones.len() - 1);
        let mut out = Vec::new();
        let mut bones = Vec::new();
        let mut openings = Vec::new();
        for s in 0..reach {
            if m::hypot(anchors[s + 1].x - anchors[s].x, anchors[s + 1].y - anchors[s].y) < 1e-9 && self.bones.len() > 2 {
                continue;
            }
            // the whole drawing carried by this bone alone, cut to its stretch
            let mut piece = vec![(0.0, 0.0); views[0].1.len()];
            for &(w, points, bones) in &views {
                for (o, p) in piece.iter_mut().zip(skin(points, &bones[s..s + 2], &anchors[s..s + 2], scale)) {
                    o.0 += p.0 * w;
                    o.1 += p.1 * w;
                }
            }
            adjust(&mut piece);
            // flat ends across the bone at its inner joints (through the cap's
            // centre, so the cap's half-width meets the end's)
            for &(j, c, _) in &caps {
                if j == s && s > 0 {
                    piece = clip_half_plane(&piece, c, dir(s));
                } else if j == s + 1 && j < reach {
                    let d = dir(s);
                    piece = clip_half_plane(&piece, c, (-d.0, -d.1));
                }
            }
            if piece.len() >= 3 {
                let t = toward.get(s).copied().unwrap_or(0.0);
                if t.abs() > 0.05 {
                    let (o, d) = ((anchors[s].x, anchors[s].y), dir(s));
                    let sections = tube_sections(&piece, o, d);
                    for &(at, across, centre) in &sections {
                        out.push(ellipse(o, d, (at, centre), (across * t.abs(), across), (0.0, std::f64::consts::TAU)));
                        bones.push(s);
                    }
                    // the open end turned to the viewer: what comes out of it
                    // is nearer; past OPEN_FROM its far edge shows as a line
                    if s + 1 == reach
                        && reach < self.bones.len() - 1
                        && t > 0.05
                        && let Some(&(at, across, centre)) = sections.last()
                    {
                        let far = if t > OPEN_FROM {
                            let (along, a) = (across * t * OPEN, across * OPEN);
                            let half = std::f64::consts::FRAC_PI_2;
                            let mut far = ellipse(o, d, (at, centre), (along, a), (half, 3.0 * half));
                            far.push(from_bone(o, d, at, centre - a));
                            far
                        } else {
                            Vec::new()
                        };
                        openings.push(Opening { far, reach });
                    }
                }
                out.push(piece);
                bones.push(s);
            }
        }
        for (j, c, r) in caps {
            bones.push(j);
            out.push(
                (0..32)
                    .map(|k| {
                        let (s, co) = m::sin_cos(k as f64 * std::f64::consts::TAU / 32.0);
                        (c.0 + r * co, c.1 + r * s)
                    })
                    .collect(),
            );
        }
        Some(LimbFill { pieces: out, bones, openings })
    }
    /// Joint discs of a limb on screen: (joint, centre, radius), at inner
    /// joints the drawing covers. Between drawn views the outline is
    /// placed view by view (keyed): each view's disc from its own drawing and
    /// bones, blended by weight.
    pub fn cap_centres(&self, anchors: &[Anchor], scale: f64) -> Vec<(usize, Point2, f64)> {
        if !self.limb || self.bones.len() < 3 {
            return Vec::new();
        }
        let views: Vec<(f64, &[Point2], &[Point2])> = if self.keyed.is_empty() {
            vec![(1.0, &self.points[..], &self.bones[..])]
        } else {
            self.keyed.iter().map(|(w, p, b)| (*w, &p[..], &b[..])).collect()
        };
        let mut caps = Vec::new();
        for j in 1..self.bones.len() - 1 {
            let mut sum = (0.0, 0.0, 0.0, 0.0);
            for &(w, points, bones) in &views {
                let Some((c, r)) = joint_cap(points, bones, j) else { continue };
                let place = |s: usize, p: Point2| skin(&[p], &bones[s..s + 2], &anchors[s..s + 2], scale)[0];
                let (c1, c2) = (place(j - 1, c), place(j, c));
                sum = (sum.0 + (c1.0 + c2.0) * 0.5 * w, sum.1 + (c1.1 + c2.1) * 0.5 * w, sum.2 + r * w, sum.3 + w);
            }
            if sum.3 > 0.0 {
                caps.push((j, (sum.0 / sum.3, sum.1 / sum.3), sum.2 / sum.3 * anchors[j].scale * scale));
            }
        }
        caps
    }
}

/// A limb's fill on screen: pieces to merge into one outline (with the bone
/// each lies on; a joint's disc counts with the bone that starts there), and
/// the open ends that face the viewer.
#[derive(Debug, Clone)]
pub struct LimbFill {
    pub pieces: Vec<Vec<Point2>>,
    pub bones: Vec<usize>,
    pub openings: Vec<Opening>,
}

/// An open end of a limb part (a sleeve's hem) turned towards the viewer,
/// on the part's last bone (`reach` bones carry it). What the part covers
/// on the same chain past that bone (the arm's elbow and forearm) comes out
/// of it towards the viewer and is drawn over it, with its own outline; the
/// far arc of the edge (`far`, empty while the end is turned only a little)
/// is a line on the part, its near arc the part's own outline. Inside the
/// opening the part keeps its fill (cutting it showed the arm as a lid).
#[derive(Debug, Clone)]
pub struct Opening {
    pub far: Vec<Point2>,
    pub reach: usize,
}

/// The share of an open end's width that is opening (the rest is rim).
const OPEN: f64 = 0.8;
/// How far an open end must turn to the viewer (|cos| of its bone to the line
/// of sight) before its far edge is drawn; below, the arc lies along the
/// part's own end and doubles its line.
const OPEN_FROM: f64 = 0.35;
/// How much wider than its median width a tube section may be.
const WIDEST: f64 = 1.15;

/// A tube's cross-sections along a piece of limb, in the bone's frame (axis
/// through `origin` along unit `d`): (position along, half-width across,
/// centre across) at evenly spaced sections, as wide as the piece there but
/// at most WIDEST times its median (a sleeve's top widens into the shoulder,
/// which is not part of the tube).
fn tube_sections(piece: &[Point2], origin: Point2, d: Point2) -> Vec<(f64, f64, f64)> {
    const SECTIONS: usize = 12;
    let local: Vec<(f64, f64)> =
        piece.iter().map(|p| ((p.0 - origin.0) * d.0 + (p.1 - origin.1) * d.1, (p.1 - origin.1) * d.0 - (p.0 - origin.0) * d.1)).collect();
    let (lo, hi) = local.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.0), b.max(p.0)));
    let mut found = Vec::new();
    for k in 0..SECTIONS {
        let t = lo + (hi - lo) * (k as f64 + 0.5) / SECTIONS as f64;
        let (mut qmin, mut qmax) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..local.len() {
            let (a, b) = (local[i], local[(i + 1) % local.len()]);
            if (a.0 - t) * (b.0 - t) <= 0.0 && a.0 != b.0 {
                let q = a.1 + (b.1 - a.1) * (t - a.0) / (b.0 - a.0);
                qmin = qmin.min(q);
                qmax = qmax.max(q);
            }
        }
        if qmax > qmin {
            found.push((t, (qmax - qmin) * 0.5, (qmax + qmin) * 0.5));
        }
    }
    let mut widths: Vec<f64> = found.iter().map(|f| f.1).collect();
    widths.sort_by(f64::total_cmp);
    let typical = widths.get(widths.len() / 2).copied().unwrap_or(0.0) * WIDEST;
    found.into_iter().map(|(t, across, centre)| (t, across.min(typical), centre)).collect()
}

/// A point of the bone's frame (along, across) on screen.
fn from_bone(origin: Point2, d: Point2, u: f64, v: f64) -> Point2 {
    (origin.0 + u * d.0 - v * d.1, origin.1 + u * d.1 + v * d.0)
}

/// An ellipse in the bone's frame: centre (t, centre), half-axes `along` and
/// `across`, from angle `from` to `to` (radians, 0 = along the bone).
fn ellipse(origin: Point2, d: Point2, (t, centre): (f64, f64), (along, across): (f64, f64), (from, to): (f64, f64)) -> Vec<Point2> {
    const STEPS: usize = 24;
    (0..STEPS)
        .map(|i| {
            let (s, c) = m::sin_cos(from + (to - from) * i as f64 / STEPS as f64);
            from_bone(origin, d, t + along * c, centre + across * s)
        })
        .collect()
}

/// Smooth a closed outline near given joints: resampled evenly, then each
/// point moves towards its neighbours' mean, fully within a joint's radius
/// times `reach` and fading to nothing at twice that. Turns the steps where a
/// limb's pieces meet into curves and leaves the rest of the outline alone.
pub fn smooth_near(outline: &[Point2], joints: &[(Point2, f64)], reach: f64, step: f64) -> Vec<Point2> {
    let n = outline.len();
    if n < 3 || joints.is_empty() {
        return outline.to_vec();
    }
    // even resampling, so the smoothing acts at one scale everywhere
    let mut pts = Vec::new();
    for i in 0..n {
        let (a, b) = (outline[i], outline[(i + 1) % n]);
        let len = m::hypot(b.0 - a.0, b.1 - a.1);
        let k = (len / step).ceil().max(1.0) as usize;
        for t in 0..k {
            let f = t as f64 / k as f64;
            pts.push((a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f));
        }
    }
    let n = pts.len();
    let weight: Vec<f64> = pts
        .iter()
        .map(|p| {
            joints
                .iter()
                .map(|(c, r)| {
                    let d = m::hypot(p.0 - c.0, p.1 - c.1) / (r * reach).max(1e-9);
                    (2.0 - d).clamp(0.0, 1.0)
                })
                .fold(0.0, f64::max)
        })
        .collect();
    if weight.iter().all(|w| *w == 0.0) {
        return outline.to_vec();
    }
    // as many rounds as it takes to spread over about a joint's radius
    let radius = joints.iter().map(|j| j.1).fold(0.0, f64::max);
    let rounds = (m::powi(radius / step, 2) * 0.25).clamp(4.0, 400.0) as usize;
    for _ in 0..rounds {
        let before = pts.clone();
        for i in 0..n {
            let w = weight[i];
            if w == 0.0 {
                continue;
            }
            let (a, b) = (before[(i + n - 1) % n], before[(i + 1) % n]);
            pts[i] = (before[i].0 + ((a.0 + b.0) * 0.5 - before[i].0) * 0.5 * w, before[i].1 + ((a.1 + b.1) * 0.5 - before[i].1) * 0.5 * w);
        }
    }
    pts
}

/// The part of a polygon on the side of a line through `at` that `normal`
/// points to (Sutherland–Hodgman against one half-plane).
fn clip_half_plane(poly: &[Point2], at: Point2, normal: Point2) -> Vec<Point2> {
    let side = |p: Point2| (p.0 - at.0) * normal.0 + (p.1 - at.1) * normal.1;
    let mut out = Vec::with_capacity(poly.len());
    for i in 0..poly.len() {
        let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
        let (sp, sq) = (side(p), side(q));
        if sp >= 0.0 {
            out.push(p);
        }
        if (sp >= 0.0) != (sq >= 0.0) {
            let t = sp / (sp - sq);
            out.push((p.0 + (q.0 - p.0) * t, p.1 + (q.1 - p.1) * t));
        }
    }
    out
}

/// A cap over joint `j` of a drawn limb (page coordinates): centre and radius
/// of the disc spanning the outline's two sides by the joint, each side's point
/// nearest to the joint; None where the drawing does not cover the joint.
fn joint_cap(points: &[Point2], bones: &[Point2], j: usize) -> Option<(Point2, f64)> {
    let (a, z) = (bones[j], bones[j + 1]);
    let d = (z.0 - a.0, z.1 - a.1);
    let len = m::hypot(d.0, d.1);
    if len < 1e-5 {
        return None;
    }
    let dir = (d.0 / len, d.1 / len);
    let (mut lo, mut hi) = ((f64::INFINITY, a), (f64::INFINITY, a));
    for &p in points {
        let r = (p.0 - a.0, p.1 - a.1);
        let side = if dir.0 * r.1 - dir.1 * r.0 > 0.0 { &mut hi } else { &mut lo };
        let dist = m::hypot(r.0, r.1);
        if dist < side.0 {
            *side = (dist, p);
        }
    }
    let ((dl, pl), (dh, ph)) = (lo, hi);
    if !dl.is_finite() || !dh.is_finite() || dl + dh > 0.5 * len {
        return None;
    }
    Some((((pl.0 + ph.0) * 0.5, (pl.1 + ph.1) * 0.5), m::hypot(ph.0 - pl.0, ph.1 - pl.1) * 0.5))
}

/// Soften corners that posing made: wherever the placed outline turns more
/// sharply than the drawing at the same place (a kink under a bent elbow, a
/// spike where a shirt follows an arm), the point moves towards its
/// neighbours, a little at a time, until the turn is no sharper than drawn
/// plus a tolerance. Corners the artist drew (a cuff, a collar) turn as sharply
/// on the page and stay. `rest` are the same samples on the page (y up).
pub fn soften_new_corners(placed: &mut [Point2], rest: &[Point2], closed: bool) {
    // turns are measured over SPAN samples each way (samples are ~3 mm apart
    // on the page), so sample noise does not count as a corner
    const SPAN: usize = 3;
    /// how much sharper than drawn a turn may get before it is softened
    const TOLERANCE: f64 = 0.2; // radians, 11 degrees
    /// a turn below this is never a corner
    const FLOOR: f64 = 0.35; // radians, 20 degrees
    const ROUNDS: usize = 12;
    let n = placed.len();
    if n < 2 * SPAN + 3 || rest.len() != n {
        return;
    }
    let turn = |p: &[Point2], i: usize| -> Option<f64> {
        let (a, b) = if closed {
            ((i + n - SPAN) % n, (i + SPAN) % n)
        } else {
            if i < SPAN || i + SPAN >= n {
                return None;
            }
            (i - SPAN, i + SPAN)
        };
        let u = (p[i].0 - p[a].0, p[i].1 - p[a].1);
        let v = (p[b].0 - p[i].0, p[b].1 - p[i].1);
        Some(m::atan2(u.0 * v.1 - u.1 * v.0, u.0 * v.0 + u.1 * v.1).abs())
    };
    let drawn: Vec<Option<f64>> = (0..n).map(|i| turn(rest, i)).collect();
    // a corner spans several samples: soften its whole neighbourhood, with
    // weights falling off over REACH samples each way
    const REACH: usize = 6;
    let at = |i: isize| -> Option<usize> {
        if closed {
            Some(i.rem_euclid(n as isize) as usize)
        } else {
            (i >= 0 && (i as usize) < n).then_some(i as usize)
        }
    };
    for _ in 0..ROUNDS {
        let before = placed.to_vec();
        let flagged: Vec<usize> = (0..n)
            .filter(|&i| matches!((turn(&before, i), drawn[i]), (Some(now), Some(was)) if now > FLOOR && now > was + TOLERANCE))
            .collect();
        if flagged.is_empty() {
            break;
        }
        // how strongly each sample is pulled towards its neighbours' mean
        let mut pull = vec![0.0f64; n];
        for &i in &flagged {
            for k in -(REACH as isize)..=REACH as isize {
                if let Some(j) = at(i as isize + k) {
                    let t = 1.0 - k.unsigned_abs() as f64 / (REACH as f64 + 1.0);
                    pull[j] = pull[j].max(0.5 * t);
                }
            }
        }
        for j in 0..n {
            if pull[j] <= 0.0 {
                continue;
            }
            let (Some(a), Some(b)) = (at(j as isize - 1), at(j as isize + 1)) else { continue };
            let mean = ((before[a].0 + before[b].0) * 0.5, (before[a].1 + before[b].1) * 0.5);
            placed[j] = (before[j].0 + (mean.0 - before[j].0) * pull[j], before[j].1 + (mean.1 - before[j].1) * pull[j]);
        }
    }
}

/// A share `k` (0..1) of a rotation: the same axis, `k` times the angle.
pub fn partial_rotation(r: &Mat3, k: f64) -> Mat3 {
    let a = r.0;
    let cos = ((a[0][0] + a[1][1] + a[2][2] - 1.0) * 0.5).clamp(-1.0, 1.0);
    let angle = m::acos(cos);
    if angle < 1e-9 {
        return Mat3::IDENT;
    }
    let mut axis = Vec3 { x: a[2][1] - a[1][2], y: a[0][2] - a[2][0], z: a[1][0] - a[0][1] };
    if axis.length() < 1e-6 {
        // a half turn: the axis is the longest column of (r + I)
        let cols = [Vec3 { x: a[0][0] + 1.0, y: a[1][0], z: a[2][0] }, Vec3 { x: a[0][1], y: a[1][1] + 1.0, z: a[2][1] }, Vec3 { x: a[0][2], y: a[1][2], z: a[2][2] + 1.0 }];
        axis = cols.into_iter().max_by(|p, q| p.length().total_cmp(&q.length())).unwrap();
    }
    let n = axis.norm();
    let (s, c) = m::sin_cos(angle * k);
    let t = 1.0 - c;
    Mat3([
        [t * n.x * n.x + c, t * n.x * n.y - s * n.z, t * n.x * n.z + s * n.y],
        [t * n.x * n.y + s * n.z, t * n.y * n.y + c, t * n.y * n.z - s * n.x],
        [t * n.x * n.z - s * n.y, t * n.y * n.z + s * n.x, t * n.z * n.z + c],
    ])
}
impl Shape<'_> {
    /// The outline skinned onto projected joints: a limb by rigid pieces
    /// ('skin_rigid'), anything else blended ('skin').
    pub fn skinned(&self, anchors: &[Anchor], scale: f64) -> Vec<Point2> {
        let assignment = self.limb_assignment();
        let place = |points: &[Point2], bones: &[Point2]| match &assignment {
            Some(a) => points.iter().zip(a).map(|(p, &s)| skin(&[*p], &bones[s..s + 2], &anchors[s..s + 2], scale)[0]).collect(),
            None => skin(points, bones, anchors, scale),
        };
        if self.keyed.is_empty() {
            return place(&self.points, &self.bones);
        }
        let mut out = vec![(0.0, 0.0); self.points.len()];
        for (w, points, bones) in &self.keyed {
            for (o, p) in out.iter_mut().zip(place(points, bones)) {
                o.0 += p.0 * w;
                o.1 += p.1 * w;
            }
        }
        out
    }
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

type FollowRest = (usize, Option<usize>, Mat3, [f64; 3], f64, f64);

/// Can each view of a chain be skinned on its own? Only for a limb: thin
/// around its bones (a wide part such as a torso would swing its far edges
/// with every bend of the chain) and with every bone clearly visible in
/// every view (a foot seen from the front has almost no foot bone to follow).
fn limb_like(present: &[(usize, f64)], keys: &[PreparedKey]) -> bool {
    let seg = |b: &[Point2], s: usize| m::hypot(b[s + 1].0 - b[s].0, b[s + 1].1 - b[s].1);
    let n = keys[present[0].0].bones.len();
    for s in 0..n - 1 {
        let longest = present.iter().map(|(i, _)| seg(&keys[*i].bones, s)).fold(0.0, f64::max);
        if present.iter().any(|(i, _)| seg(&keys[*i].bones, s) < 0.5 * longest) {
            return false;
        }
    }
    present.iter().all(|(i, _)| {
        let (bones, samples) = (&keys[*i].bones, keys[*i].samples.as_deref().unwrap_or(&[]));
        let length: f64 = (0..n - 1).map(|s| seg(bones, s)).sum();
        let far = samples
            .iter()
            .map(|p| {
                (0..n - 1)
                    .map(|s| {
                        let (a, z) = (bones[s], bones[s + 1]);
                        let d = (z.0 - a.0, z.1 - a.1);
                        let t = (((p.0 - a.0) * d.0 + (p.1 - a.1) * d.1) / (d.0 * d.0 + d.1 * d.1).max(1e-12)).clamp(0.0, 1.0);
                        m::hypot(p.0 - a.0 - d.0 * t, p.1 - a.1 - d.1 * t)
                    })
                    .fold(f64::INFINITY, f64::min)
            })
            .fold(0.0, f64::max);
        far < LIMB_WIDTH * length
    })
}

/// A limb reaches at most this fraction of its chain's length from its bones.
const LIMB_WIDTH: f64 = 0.2;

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
        // A chain also keeps each view with its own bones: skinned onto the
        // frame's joints one by one and blended after, an arm drawn slanting
        // in one view and upright in the next turns instead of thinning.
        let limb = key.bones.len() > 1 && limb_like(&present, &self.keys);
        let mut keyed: Vec<(f64, Vec<Point2>, Vec<Point2>)> = if limb && present.len() > 1 {
            present.iter().map(|(i, w)| (w / total, self.keys[*i].samples.clone().unwrap(), self.keys[*i].bones.clone())).collect()
        } else {
            Vec::new()
        };
        // turning towards a view where it is absent, the part narrows to nothing
        // across the screen, as a feature turning away does, instead of popping
        let presence = total / all;
        if presence < 1.0 - 1e-9 {
            let squash = ((presence - 0.5) / 0.5).clamp(0.0, 1.0);
            let c = shape::centroid(&points);
            for p in points.iter_mut().chain(keyed.iter_mut().flat_map(|k| k.1.iter_mut())) {
                p.0 = c.0 + (p.0 - c.0) * squash;
            }
        }
        let mut lift = 0.0;
        if let Some(a) = self.anchor {
            let (sa, ca) = m::sin_cos(yaw.to_radians());
            let (sp, cp) = m::sin_cos(pitch.to_radians());
            lift = a[0] * sa * cp + a[1] * sp + a[2] * ca * cp;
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
            for p in points.iter_mut().chain(keyed.iter_mut().flat_map(|k| k.1.iter_mut())) {
                p.0 += want.0 - along.0;
                p.1 += want.1 - along.1;
            }
        }
        for (name, delta) in &self.morphs {
            if let Some(w) = forms.get(name) {
                for pts in std::iter::once(&mut points).chain(keyed.iter_mut().map(|k| &mut k.1)) {
                    for (p, d) in pts.iter_mut().zip(delta) {
                        p.0 += d.0 * w;
                        p.1 += d.1 * w;
                    }
                }
            }
        }
        let follow = self
            .follow
            .iter()
            .map(|&(joint, parent, rest_turn, v, radius, strength)| {
                let (r, u) = view_basis(yaw, pitch);
                let o = bones.first().copied().unwrap_or((0.0, 0.0));
                let at = (o.0 + v[0] * r[0] + v[1] * r[1] + v[2] * r[2], o.1 + v[0] * u[0] + v[1] * u[1] + v[2] * u[2]);
                FollowedBone { joint, parent, rest_turn, at, radius, strength }
            })
            .collect();
        Some(Shape { points, closed: self.closed, bones, order: key.order, over: &key.over, keyed, lift, follow, limb })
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
            for f in &p.style.follow {
                let j = rig.joint(&f.joint).map_err(|_| ModelError(format!("{what}: follows unknown joint '{}'", f.joint)))?;
                if !f.radius.is_finite() || f.radius <= 0.0 || f.radius > 2.0 || !f.strength.is_finite() || f.strength == 0.0 || f.strength.abs() > 1.0 {
                    return Err(ModelError(format!("{what}: follow '{}' needs a radius in (0, 2] m and a strength in [-1, 1], not 0", f.joint)));
                }
                let _ = j;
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
    let frame = rots[*view];
    let local = |j: usize| {
        let d = joints[j] - joints[bind[0]];
        [d.dot(frame.col(0)), d.dot(frame.col(1)), d.dot(frame.col(2))]
    };
    prepared.follow = part
        .style
        .follow
        .iter()
        .filter_map(|f| {
            let j = rig.joint(&f.joint).ok()?;
            let parent = rig.joints()[j].parent.as_deref().and_then(|p| rig.joint(p).ok());
            let rest_turn = rots[j].transpose() * parent.map_or(Mat3::IDENT, |p| rots[p]);
            Some((j, parent, rest_turn, local(j), f.radius, f.strength))
        })
        .collect();
    for (name, views) in variants {
        let mut v = prepare_views(&format!("{} '{name}'", part.name), views, &BTreeMap::new(), &rest_bones)?;
        v.follow = prepared.follow.clone();
        prepared.variants.insert(name.clone(), v);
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
    Ok(Prepared { closed: base_path.closed(), anchor: None, follow: Vec::new(), keys, morphs, variants: BTreeMap::new() })
}

/// A projected joint for skinning: screen position (y down) and scale.
#[derive(Clone, Copy, Debug)]
pub struct Anchor {
    pub x: f64,
    pub y: f64,
    pub scale: f64,
}

/// Skin a chain part's outline from its rest bones (page coordinates, y up)
/// onto projected joints (screen coordinates, y down; each with its scale).
///
/// Every bone maps the page onto the screen by its own linear map (turned,
/// stretched along the bone as it foreshortens, scaled across it). A point
/// near several bones blends them by inverse distance, but the maps are blended
/// as turn and stretch, not as positions: a point by an elbow turns about the
/// joint by an angle between the two bones' and keeps its distance from it, so
/// a bent limb keeps its thickness instead of pinching on the inside (blending
/// positions collapses towards the joint, more the sharper the bend).
pub fn skin(points: &[Point2], bones: &[Point2], anchors: &[Anchor], scale: f64) -> Vec<Point2> {
    let length = |a: Point2| m::hypot(a.0, a.1);
    let sub = |a: Point2, b: Point2| (a.0 - b.0, a.1 - b.1);
    let dot = |a: Point2, b: Point2| a.0 * b.0 + a.1 * b.1;
    let segments: Vec<usize> = (0..bones.len() - 1).filter(|&s| length(sub(bones[s + 1], bones[s])) > 1e-5).collect();
    if segments.is_empty() {
        let o = anchors[0];
        let xs = o.scale * scale;
        return points.iter().map(|p| (o.x + (p.0 - bones[0].0) * xs, o.y - (p.1 - bones[0].1) * xs)).collect();
    }
    // per bone: rest start, direction and length; screen start and direction;
    // and its linear map with the page's y flipped out, as a turn and a
    // symmetric stretch (polar decomposition)
    struct Bone {
        a: Point2,
        dir: Point2,
        len: f64,
        qa: Anchor,
        e: Point2,
        turn: f64,
        stretch: [[f64; 2]; 2],
    }
    let bones_maps: Vec<Bone> = segments
        .iter()
        .map(|&s| {
            let (a, z) = (bones[s], bones[s + 1]);
            let d = sub(z, a);
            let len = length(d);
            let dir = (d.0 / len, d.1 / len);
            let (qa, qz) = (anchors[s], anchors[s + 1]);
            let e = (qz.x - qa.x, qz.y - qa.y);
            let el = length(e);
            let n = if el > 1e-9 { (e.1 / el, -e.0 / el) } else { (-1.0, 0.0) };
            // the map r -> e (r.dir)/len + n xs (r.perp), with perp = (-dir.1, dir.0)
            // and xs the mean scale along the bone; then the page's y flipped
            let xs = (qa.scale + qz.scale) * 0.5 * scale;
            let perp = (-dir.1, dir.0);
            let col = |k: usize| {
                let (dk, pk) = if k == 0 { (dir.0, perp.0) } else { (dir.1, perp.1) };
                (e.0 / len * dk + n.0 * xs * pk, e.1 / len * dk + n.1 * xs * pk)
            };
            let (c0, c1) = (col(0), col(1));
            let (m00, m10, m01, m11) = (c0.0, c0.1, -c1.0, -c1.1);
            let turn = m::atan2(m10 - m01, m00 + m11);
            let (s_, c_) = m::sin_cos(turn);
            let stretch = [[c_ * m00 + s_ * m10, c_ * m01 + s_ * m11], [-s_ * m00 + c_ * m10, -s_ * m01 + c_ * m11]];
            Bone { a, dir, len, qa, e, turn, stretch }
        })
        .collect();
    points
        .iter()
        .map(|&p| {
            // weights by distance to each bone, and each bone's nearest point to p
            // (its pivot) on the page and on the screen
            let mut total = 0.0;
            let mut pivot = (0.0, 0.0);
            let mut moved = (0.0, 0.0);
            let mut stretch = [[0.0; 2]; 2];
            let mut weights = Vec::with_capacity(bones_maps.len());
            for b in &bones_maps {
                let rel = sub(p, b.a);
                let u = dot(rel, b.dir) / b.len;
                let c = u.clamp(0.0, 1.0);
                let foot = (b.a.0 + b.dir.0 * b.len * c, b.a.1 + b.dir.1 * b.len * c);
                let w = 1.0 / m::powi(length(sub(p, foot)) + 0.004, 4);
                let at = (b.qa.x + b.e.0 * c, b.qa.y + b.e.1 * c);
                pivot = (pivot.0 + foot.0 * w, pivot.1 + foot.1 * w);
                moved = (moved.0 + at.0 * w, moved.1 + at.1 * w);
                for (r, row) in stretch.iter_mut().enumerate() {
                    for (k, v) in row.iter_mut().enumerate() {
                        *v += b.stretch[r][k] * w;
                    }
                }
                weights.push(w);
                total += w;
            }
            let pivot = (pivot.0 / total, pivot.1 / total);
            let moved = (moved.0 / total, moved.1 / total);
            for row in &mut stretch {
                for v in row.iter_mut() {
                    *v /= total;
                }
            }
            // the turns blend as angles about the most weighted bone's
            let heaviest = weights.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).map_or(0, |(i, _)| i);
            let base = bones_maps[heaviest].turn;
            let wrap = |x: f64| (x + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI;
            let turn = base + bones_maps.iter().zip(&weights).map(|(b, w)| wrap(b.turn - base) * w).sum::<f64>() / total;
            let (s, c) = m::sin_cos(turn);
            // r on the page, y flipped, stretched, then turned
            let r = (p.0 - pivot.0, -(p.1 - pivot.1));
            let st = (stretch[0][0] * r.0 + stretch[0][1] * r.1, stretch[1][0] * r.0 + stretch[1][1] * r.1);
            (moved.0 + c * st.0 - s * st.1, moved.1 + s * st.0 + c * st.1)
        })
        .collect()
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
