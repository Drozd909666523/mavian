//! A whole character from drawn pages, one page per view.
//!
//! Each page is a drawing of the character in one view: named parts in page
//! coordinates plus joint marks. Front and one side give the 3D rest rig; every
//! other page is free art: its joint marks only say where that page's parts hang.
use super::*;
use crate::drawing::{PyContour, PyDrawing, PyVectorPath, Spec, SpecKey, SpecKind, view_key};
use mavian_core::v3;
use mavian_rig::{Joint, Paint, PathCommand, Point2, Rig, view_basis};
use std::collections::{BTreeMap, BTreeSet};

fn error(message: impl Into<String>) -> PyErr {
    PyValueError::new_err(message.into())
}

#[pyclass(name = "Projection", frozen)]
#[derive(Clone)]
pub struct PyProjection {
    joints: BTreeMap<String, Point2>,
    parts: Vec<Spec>,
    over: Vec<(String, String)>,
    /// The parts this page draws views of (None: all). A partial page adds
    /// views only to these parts; a listed part missing from it is hidden there.
    covers: Option<BTreeSet<String>>,
}

impl PyProjection {
    fn outline(part: &Spec) -> &mavian_rig::VectorPath {
        let SpecKind::Contour { keys, .. } = &part.kind else { unreachable!("page parts are contours") };
        keys[0].path.as_ref().unwrap()
    }
    fn bind(part: &Spec) -> &[String] {
        let SpecKind::Contour { bind, .. } = &part.kind else { unreachable!("page parts are contours") };
        bind
    }
}

#[pymethods]
impl PyProjection {
    /// One drawn page. Part paths and joint marks share page coordinates in
    /// metres, y up. Parts are listed in drawing order.
    #[new]
    /// `covers` makes a partial page: it holds views of the listed parts only
    /// (a row of pages from above for the head and hands, say); other parts
    /// take no view from it.
    #[pyo3(signature=(joints, parts, *, over=None, covers=None))]
    fn new(
        joints: BTreeMap<String, Point2>,
        parts: Vec<Py<PyContour>>,
        over: Option<Vec<(String, String)>>,
        covers: Option<Vec<String>>,
        py: Python<'_>,
    ) -> PyResult<Self> {
        let covers: Option<BTreeSet<String>> = covers.map(|c| c.into_iter().collect());
        if joints.is_empty()
            || joints.iter().any(|(n, p)| n.is_empty() || !p.0.is_finite() || !p.1.is_finite() || p.0.abs() > 100. || p.1.abs() > 100.)
        {
            return Err(error("a page needs named finite joint marks in metres within +/-100"));
        }
        let parts: Vec<_> = parts.iter().map(|p| p.bind(py).get().spec.clone()).collect();
        let mut names = BTreeSet::new();
        for part in &parts {
            if part.name.is_empty() || !names.insert(&part.name) {
                return Err(error("page part names must be nonempty and unique"));
            }
            let SpecKind::Contour { keys, morphs, variants, bind, .. } = &part.kind else { unreachable!() };
            if keys.len() != 1 || keys[0].yaw != 0.0 || keys[0].pitch != 0.0 || !morphs.is_empty() || !variants.is_empty() {
                return Err(error(format!(
                    "{}: a page part is one drawing in page coordinates; name replacement drawings part@state instead",
                    part.name
                )));
            }
            if let Some(j) = bind.iter().find(|j| !joints.contains_key(*j)) {
                return Err(error(format!("{}: the page has no mark for bound joint '{j}'", part.name)));
            }
        }
        let over = over.unwrap_or_default();
        for (a, b) in &over {
            if a == b || !names.contains(a) || !names.contains(b) {
                return Err(error(format!("page rule {a} over {b}: needs two distinct parts of this page")));
            }
        }
        if let Some(covers) = &covers {
            if let Some(part) = parts.iter().find(|p| !covers.contains(p.name.split('@').next().unwrap_or_default())) {
                return Err(error(format!("{}: a partial page draws only the parts it covers", part.name)));
            }
            if covers.is_empty() {
                return Err(error("a partial page covers at least one part"));
            }
        }
        Ok(Self { joints, parts, over, covers })
    }
    /// The parts a partial page covers, or None for a full page.
    #[getter]
    fn covers(&self) -> Option<Vec<String>> {
        self.covers.as_ref().map(|c| c.iter().cloned().collect())
    }
    #[getter]
    fn joints(&self) -> BTreeMap<String, Point2> {
        self.joints.clone()
    }
    #[getter]
    fn parts(&self) -> Vec<String> {
        self.parts.iter().map(|p| p.name.clone()).collect()
    }
    /// A part's outline as drawn on this page.
    fn path(&self, name: &str) -> PyResult<PyVectorPath> {
        let part = self.parts.iter().find(|p| p.name == name).ok_or_else(|| error(format!("no part '{name}' on this page")))?;
        Ok(PyVectorPath::from_path(Self::outline(part)))
    }
    #[staticmethod]
    fn from_svg(py: Python<'_>, path: std::path::PathBuf) -> PyResult<Py<PyProjection>> {
        Ok(svg_module(py)?.getattr("load")?.call1((path,))?.extract()?)
    }
    fn to_svg(&self, py: Python<'_>, path: std::path::PathBuf) -> PyResult<()> {
        let parts = PyList::empty(py);
        for part in &self.parts {
            let data = PyDict::new(py);
            let outline = Self::outline(part);
            let commands: Vec<_> = outline
                .commands()
                .iter()
                .map(|c| match c {
                    PathCommand::Move(p) => ("M", vec![*p]),
                    PathCommand::Line(p) => ("L", vec![*p]),
                    PathCommand::Cubic(a, b, c) => ("C", vec![*a, *b, *c]),
                    PathCommand::Close => ("Z", Vec::new()),
                })
                .collect();
            let fill = part.style.fill.as_ref().map(|p| match p {
                Paint::Paper => "paper".to_string(),
                Paint::Ink => "ink".to_string(),
                Paint::Color(c) => {
                    format!("#{:02x}{:02x}{:02x}", (c[0] * 255.).round() as u8, (c[1] * 255.).round() as u8, (c[2] * 255.).round() as u8)
                }
            });
            data.set_item("name", &part.name)?;
            data.set_item("bind", Self::bind(part))?;
            data.set_item("commands", commands)?;
            data.set_item("marks", outline.marks().to_vec())?;
            data.set_item("fill", fill)?;
            data.set_item("line", part.style.line)?;
            data.set_item("depth", part.style.depth)?;
            data.set_item("layer", &part.style.layer)?;
            data.set_item("root", &part.style.root)?;
            data.set_item("clip", &part.style.clip)?;
            data.set_item("view", &part.view)?;
            data.set_item("grip", part.style.grip)?;
            data.set_item("anchor_depth", part.style.anchor_depth)?;
            data.set_item("follow", part.style.follow.iter().map(|f| (f.joint.clone(), f.radius, f.strength)).collect::<Vec<_>>())?;
            parts.append(data)?;
        }
        svg_module(py)?.getattr("write")?.call1((path, &self.joints, parts, &self.over, self.covers()))?;
        Ok(())
    }
}

fn svg_module(py: Python<'_>) -> PyResult<Bound<'_, PyModule>> {
    let source = CString::new(include_str!("svg_projection.py")).expect("embedded SVG loader contains no NUL");
    PyModule::from_code(py, source.as_c_str(), c"mavian_svg_projection.py", c"mavian_svg_projection")
}

type Pages = Vec<((f64, f64), PyProjection)>;
fn pages(input: &Bound<'_, PyDict>) -> PyResult<Pages> {
    let mut result: Pages = Vec::new();
    for (k, v) in input.iter() {
        let at = view_key(&k)?;
        if result.iter().any(|(a, _)| *a == at) {
            return Err(error(format!("two pages for yaw {} pitch {} (back and 180 are the same view)", at.0, at.1)));
        }
        result.push((at, v.cast::<PyProjection>()?.get().clone()));
    }
    if !result.iter().any(|(a, _)| *a == (0.0, 0.0)) {
        return Err(error("the front page (yaw 0, pitch 0) is required"));
    }
    result.sort_by(|a, b| a.0.1.total_cmp(&b.0.1).then(a.0.0.total_cmp(&b.0.0)));
    Ok(result)
}

/// The 3D rest positions: x and y from the front page, depth from a side page.
fn reconstruct(pages: &Pages, tolerance: f64) -> PyResult<BTreeMap<String, Vec3>> {
    if !tolerance.is_finite() || !(0.0..=0.5).contains(&tolerance) {
        return Err(error("page tolerance must be in [0,0.5] metres"));
    }
    let page = |at: (f64, f64)| pages.iter().find(|(a, _)| *a == at).map(|(_, p)| p);
    let front = page((0.0, 0.0)).unwrap();
    let (side, sign) = match (page((90.0, 0.0)), page((-90.0, 0.0))) {
        (Some(p), _) => (p, -1.0),
        (None, Some(p)) => (p, 1.0),
        _ => return Err(error("a side page (right or left) is required to build the rig")),
    };
    let mut result = BTreeMap::new();
    for (name, &(x, y)) in &front.joints {
        let s = side.joints.get(name).ok_or_else(|| error(format!("the side page has no mark for joint '{name}'")))?;
        if (s.1 - y).abs() > tolerance + 1e-9 {
            return Err(error(format!(
                "joint {name} stands at height {y:.4} on the front page and {:.4} on the side page; tolerance {tolerance} m",
                s.1
            )));
        }
        result.insert(name.clone(), v3(x, y, sign * s.0));
    }
    Ok(result)
}

fn same_style(a: &Spec, b: &Spec) -> bool {
    a.style == b.style && a.view == b.view && PyProjection::bind(a) == PyProjection::bind(b)
}

/// Draw order of a page's parts. A full page orders by document position. A
/// partial page orders its parts among themselves, but they sit among the
/// parts it lacks as on the full page of the nearest yaw: its parts take that
/// page's positions of the same parts, in its own order (a part that page
/// lacks goes just above the one before it).
fn draw_orders(pages: &Pages, at: (f64, f64), page: &PyProjection) -> BTreeMap<String, f64> {
    let own = || page.parts.iter().enumerate().map(|(i, p)| (p.name.clone(), i as f64)).collect();
    if page.covers.is_none() {
        return own();
    }
    let turn = |a: f64, b: f64| {
        let d = (a - b).rem_euclid(360.0);
        d.min(360.0 - d)
    };
    let Some((_, full)) = pages
        .iter()
        .filter(|(_, p)| p.covers.is_none())
        .min_by(|(a, _), (b, _)| turn(a.0, at.0).total_cmp(&turn(b.0, at.0)).then(a.1.abs().total_cmp(&b.1.abs())))
    else {
        return own();
    };
    let position = |name: &str| full.parts.iter().position(|p| p.name == name);
    let mut slots: Vec<f64> = page.parts.iter().filter_map(|p| position(&p.name)).map(|i| i as f64).collect();
    slots.sort_by(f64::total_cmp);
    let mut slots = slots.into_iter();
    let mut last = -1.0;
    let mut result = BTreeMap::new();
    for part in &page.parts {
        last = if position(&part.name).is_some() { slots.next().unwrap_or(last + 1.0) } else { last + 0.01 };
        result.insert(part.name.clone(), last);
    }
    result
}

/// Turn pages into one drawing: every part gets a key per page, absent where
/// the page lacks it; its draw order and cover rules come from that page.
fn compile(pages: &Pages, rig: &Rig, overlays: Option<&Bound<'_, PyDrawing>>) -> PyResult<Arc<mavian_rig::Drawing>> {
    let front = &pages.iter().find(|(a, _)| *a == (0.0, 0.0)).unwrap().1;
    if front.covers.is_some() {
        return Err(error("the front page (yaw 0, pitch 0) must draw every part, not only some"));
    }
    let mut order: Vec<String> = front.parts.iter().map(|p| p.name.clone()).collect();
    for (_, page) in pages {
        for p in &page.parts {
            if !order.contains(&p.name) {
                order.push(p.name.clone());
            }
        }
    }
    let orders: Vec<BTreeMap<String, f64>> = pages.iter().map(|(at, page)| draw_orders(pages, *at, page)).collect();
    let key_from = |page: &PyProjection, part: &Spec, order: f64, name: &str, at: (f64, f64)| -> SpecKey {
        let bind = PyProjection::bind(part);
        let origin = page.joints[&bind[0]];
        let local = |p: Point2| (p.0 - origin.0, p.1 - origin.1);
        SpecKey {
            yaw: at.0,
            pitch: at.1,
            path: Some(PyProjection::outline(part).map(local)),
            bones: Some(bind.iter().map(|j| local(page.joints[j])).collect()),
            order: Some(order),
            over: page.over.iter().filter(|(a, _)| a == name).map(|(_, b)| b.clone()).collect(),
        }
    };
    let mut specs = Vec::new();
    for name in order.iter().filter(|n| !n.contains('@')) {
        let first = pages.iter().find_map(|(_, p)| p.parts.iter().find(|s| &s.name == name)).unwrap();
        let mut keys = Vec::new();
        let mut variants: BTreeMap<String, Vec<SpecKey>> = BTreeMap::new();
        for (((yaw, pitch), page), orders) in pages.iter().zip(&orders) {
            for part in &page.parts {
                let Some(state) = part.name.strip_prefix(name.as_str()).and_then(|r| r.strip_prefix('@')) else { continue };
                if PyProjection::bind(part) != PyProjection::bind(first) {
                    return Err(error(format!("{}: a replacement drawing binds the same joints as {name}", part.name)));
                }
                variants.entry(state.to_string()).or_default().push(key_from(page, part, orders[&part.name], name, (*yaw, *pitch)));
            }
            if page.covers.as_ref().is_some_and(|c| !c.contains(name)) {
                continue;
            }
            let Some(part) = page.parts.iter().find(|s| &s.name == name) else {
                keys.push(SpecKey { yaw: *yaw, pitch: *pitch, path: None, bones: None, order: None, over: Vec::new() });
                continue;
            };
            if !same_style(first, part) {
                return Err(error(format!("{name}: binding, layer, fill, line and masks must agree on every page (page yaw {yaw} pitch {pitch})")));
            }
            keys.push(key_from(page, part, orders[name], name, (*yaw, *pitch)));
        }
        let SpecKind::Contour { bind, .. } = &first.kind else { unreachable!() };
        specs.push(Spec {
            name: name.clone(),
            kind: SpecKind::Contour { bind: bind.clone(), keys, morphs: BTreeMap::new(), variants, anchor: None },
            style: first.style.clone(),
            view: first.view.clone(),
        });
    }
    if let Some(orphan) = order.iter().filter_map(|n| n.split_once('@')).find(|(base, _)| !order.iter().any(|n| n == base)) {
        return Err(error(format!("{}@{}: no part named {} to replace", orphan.0, orphan.1, orphan.0)));
    }
    let over = if let Some(overlays) = overlays {
        specs.extend(overlays.get().parts.clone());
        overlays.get().over.clone()
    } else {
        Vec::new()
    };
    PyDrawing { parts: specs, over }.resolve(rig)
}

pub(super) fn with_projections(
    model: &Model,
    input: &Bound<'_, PyDict>,
    overlays: Option<&Bound<'_, PyDrawing>>,
) -> PyResult<PyModel> {
    let pages = pages(input)?;
    let mut result = model.clone();
    result.drawing = Some(compile(&pages, &result.rig, overlays)?);
    result.validate().map_err(|e| error(e.0))?;
    Ok(PyModel { model: Arc::new(result) })
}

pub(super) fn from_projections(
    name: &str,
    parents: &Bound<'_, PyDict>,
    input: &Bound<'_, PyDict>,
    feet: Vec<(String, String, String)>,
    tolerance: f64,
    overlays: Option<&Bound<'_, PyDrawing>>,
    shadow: f64,
) -> PyResult<PyModel> {
    if !shadow.is_finite() || !(0.0..=5.0).contains(&shadow) {
        return Err(error("shadow radius must be in [0,5] metres"));
    }
    let pages = pages(input)?;
    let positions = reconstruct(&pages, tolerance)?;
    let mut pending = parents.iter().map(|(n, p)| Ok((n.extract::<String>()?, p.extract::<Option<String>>()?))).collect::<PyResult<Vec<_>>>()?;
    if pending.len() != positions.len()
        || pending.iter().any(|(n, _)| !positions.contains_key(n))
        || pending.iter().filter(|(_, p)| p.is_none()).count() != 1
    {
        return Err(error("parents must name every joint marked on the front page and exactly one root"));
    }
    let mut built = BTreeSet::new();
    let mut joints = Vec::new();
    while !pending.is_empty() {
        let index = pending
            .iter()
            .position(|(_, p)| p.as_ref().is_none_or(|p| built.contains(p)))
            .ok_or_else(|| error("joint parent cycle or unknown parent"))?;
        let (name, parent) = pending.remove(index);
        let pos = positions[&name];
        let mut joint = if let Some(parent) = &parent {
            let offset = pos - positions[parent];
            Joint::new(&name, parent, (offset.x, offset.y, offset.z))
        } else {
            let mut j = Joint::root(&name);
            j.offset = pos;
            j
        };
        joint.side = if name.ends_with("_l") {
            1.
        } else if name.ends_with("_r") {
            -1.
        } else {
            0.
        };
        // The built-in models' convention: a positive pitch flexes, forwards at
        // the shoulder, elbow, wrist and hip, backwards at the knee. Joints of a
        // drawn character follow it by name, so model.pose(leg=38, knee=70)
        // crouches every model alike (with +1 a hanging bone swung backwards).
        let base = name.trim_end_matches("_l").trim_end_matches("_r");
        if joint.side != 0.0 && matches!(base, "arm" | "elbow" | "hand" | "leg") {
            joint.pitch_sign = -1.0;
        }
        joints.push(joint);
        built.insert(name);
    }
    let feet = feet
        .iter()
        .map(|(s, a, b)| {
            let side = match s.as_str() {
                "l" => Side::L,
                "r" => Side::R,
                _ => return Err(error("foot side must be l or r")),
            };
            let a_pos = positions.get(a).ok_or_else(|| error("unknown heel joint"))?;
            let b_pos = positions.get(b).ok_or_else(|| error("unknown toe joint"))?;
            let length = (*b_pos - *a_pos).length();
            if length < 1e-6 {
                return Err(error("foot support marks must be distinct"));
            }
            Ok((side, a.as_str(), b.as_str(), length))
        })
        .collect::<PyResult<Vec<_>>>()?;
    let rig = Rig::new(joints, &feet).map_err(|e| error(e.0))?;
    let rest = rig.pose().build().map_err(|e| error(e.0))?;
    let mut model = Model::new(name, rig, Vec::new());
    model.shadow = shadow;
    model.add_pose("rest", rest).map_err(|e| error(e.0))?;
    model.drawing = Some(compile(&pages, &model.rig, overlays)?);
    model.validate().map_err(|e| error(e.0))?;
    Ok(PyModel { model: Arc::new(model) })
}

/// Joint positions of a pose seen orthographically in a view, page coordinates.
pub(super) fn joint_marks(model: &Model, view: &Bound<'_, PyAny>, pose: Option<&str>) -> PyResult<BTreeMap<String, Point2>> {
    let (yaw, pitch) = view_key(view)?;
    let (r, u) = view_basis(yaw, pitch);
    let pose = model.pose(pose.unwrap_or(&model.rest)).map_err(|e| error(e.0))?;
    let (points, _) = model.rig.fk(pose, 0., 1.);
    let dot = |p: Vec3, a: [f64; 3]| p.x * a[0] + p.y * a[1] + p.z * a[2];
    Ok(model.rig.joints().iter().zip(points).map(|(j, p)| (j.name.clone(), (dot(p, r), dot(p, u)))).collect())
}
