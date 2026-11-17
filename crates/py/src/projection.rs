//! Whole-character registration from labelled orthographic drawings.
use super::*;
use crate::drawing::{PyContour, PyDrawing, Spec, SpecKind};
use mavian_core::{m, v3};
use mavian_rig::{Joint, Paint, PathCommand, Point2, Rig, VectorPath};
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
}

#[pymethods]
impl PyProjection {
    #[new]
    #[pyo3(signature=(joints, parts, *, over=None))]
    fn new(joints: BTreeMap<String, Point2>, parts: Vec<Py<PyContour>>, over: Option<Vec<(String, String)>>, py: Python<'_>) -> PyResult<Self> {
        if joints.is_empty()
            || joints.iter().any(|(n, p)| n.is_empty() || !p.0.is_finite() || !p.1.is_finite() || p.0.abs() > 100. || p.1.abs() > 100.)
        {
            return Err(error("a projection needs named finite joint marks in metres within +/-100"));
        }
        let parts: Vec<_> = parts.iter().map(|p| p.bind(py).get().spec.clone()).collect();
        let mut names = BTreeSet::new();
        for part in &parts {
            if part.name.is_empty() || !names.insert(&part.name) {
                return Err(error("projection part names must be nonempty and unique"));
            }
            let SpecKind::Contour { morphs, variants, .. } = &part.kind else { unreachable!() };
            if !part.views.is_empty()
                || part.visible.is_some()
                || !morphs.is_empty()
                || !variants.is_empty()
                || part.style.landmark.is_some()
                || part.style.grip
            {
                return Err(error(format!(
                    "{}: projection paths use page coordinates; nested views, morphs, variants, landmarks and grip glyphs are unsupported",
                    part.name
                )));
            }
        }
        Ok(Self { joints, parts, over: over.unwrap_or_default() })
    }
    #[getter]
    fn joints(&self) -> BTreeMap<String, Point2> {
        self.joints.clone()
    }
    #[getter]
    fn parts(&self) -> Vec<String> {
        self.parts.iter().map(|p| p.name.clone()).collect()
    }
    #[staticmethod]
    fn from_svg(py: Python<'_>, path: std::path::PathBuf) -> PyResult<Py<PyProjection>> {
        Ok(svg_module(py)?.getattr("load")?.call1((path,))?.extract()?)
    }
    fn to_svg(&self, py: Python<'_>, path: std::path::PathBuf) -> PyResult<()> {
        let parts = PyList::empty(py);
        for part in &self.parts {
            let SpecKind::Contour { joint, end, orient, path, .. } = &part.kind else { unreachable!() };
            let data = PyDict::new(py);
            let commands: Vec<_> = path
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
            data.set_item("joint", joint)?;
            data.set_item("end", end)?;
            data.set_item("orient", orient)?;
            data.set_item("commands", commands)?;
            data.set_item("fill", fill)?;
            data.set_item("line", part.style.line)?;
            data.set_item("depth", part.style.depth)?;
            data.set_item("frame", &part.style.frame)?;
            data.set_item("root", &part.style.root)?;
            data.set_item("clip", &part.style.clip)?;
            data.set_item("covered-by", &part.style.covered_by)?;
            data.set_item("view-joint", &part.view_joint)?;
            parts.append(data)?;
        }
        svg_module(py)?.getattr("write")?.call1((path, &self.joints, parts, &self.over))?;
        Ok(())
    }
}

fn svg_module(py: Python<'_>) -> PyResult<Bound<'_, PyModule>> {
    let source = CString::new(include_str!("svg_projection.py")).expect("embedded SVG loader contains no NUL");
    PyModule::from_code(py, source.as_c_str(), c"mavian_svg_projection.py", c"mavian_svg_projection")
}

pub(super) fn angle(value: &Bound<'_, PyAny>) -> PyResult<i32> {
    let n = if let Ok(s) = value.extract::<String>() {
        match s.as_str() {
            "front" => 0,
            "right" => 90,
            "back" => -180,
            "left" => -90,
            _ => return Err(error("projection views are front/right/back/left or integer camera azimuths")),
        }
    } else {
        value.extract::<i32>()?
    };
    if !(-180..=180).contains(&n) {
        return Err(error("projection azimuth must be in [-180,180] degrees"));
    }
    Ok(if n == 180 { -180 } else { n })
}

type Views = BTreeMap<i32, PyProjection>;
fn views(input: &Bound<'_, PyDict>, tolerance: f64) -> PyResult<Views> {
    if !tolerance.is_finite() || !(0.0..=0.05).contains(&tolerance) {
        return Err(error("projection tolerance must be in [0,0.05] metres"));
    }
    let mut result = Views::new();
    for (k, v) in input.iter() {
        let a = angle(&k)?;
        if result.insert(a, v.cast::<PyProjection>()?.get().clone()).is_some() {
            return Err(error("duplicate projection angle (back and 180 denote the same view)"));
        }
    }
    for (a, name) in [(0, "front"), (90, "right"), (-180, "back"), (-90, "left")] {
        if !result.contains_key(&a) {
            return Err(error(format!("missing {name} projection; supply all four sides explicitly")));
        }
    }
    reconstruct(&result, tolerance)?;
    Ok(result)
}

fn reconstruct(views: &Views, tolerance: f64) -> PyResult<BTreeMap<String, Vec3>> {
    let front = &views[&0];
    let names: BTreeSet<_> = front.joints.keys().collect();
    if views.values().any(|p| p.joints.keys().collect::<BTreeSet<_>>() != names) {
        return Err(error("all projections must contain the same named joint marks, including hidden joints"));
    }
    let mut result = BTreeMap::new();
    for (name, &(x, y)) in &front.joints {
        let z = -views[&90].joints[name].0;
        for (a, p) in views {
            let r = (*a as f64).to_radians();
            let expected = (x * m::cos(r) - z * m::sin(r), y);
            let actual = p.joints[name];
            if (actual.0 - expected.0).abs() > tolerance + 1e-9 || (actual.1 - expected.1).abs() > tolerance + 1e-9 {
                return Err(error(format!(
                    "joint {name} disagrees in projection {a}: expected ({:.5},{:.5}), got ({:.5},{:.5}); tolerance {tolerance} m",
                    expected.0, expected.1, actual.0, actual.1
                )));
            }
        }
        result.insert(name.clone(), v3(x, y, z));
    }
    Ok(result)
}

fn map_path(path: &VectorPath, f: impl Fn(Point2) -> Point2) -> PyResult<VectorPath> {
    VectorPath::new(
        path.commands()
            .iter()
            .map(|c| match c {
                PathCommand::Move(p) => PathCommand::Move(f(*p)),
                PathCommand::Line(p) => PathCommand::Line(f(*p)),
                PathCommand::Cubic(a, b, c) => PathCommand::Cubic(f(*a), f(*b), f(*c)),
                PathCommand::Close => PathCommand::Close,
            })
            .collect(),
    )
    .map_err(|e| error(e.0))
}

fn registered(part: &Spec, projection: &PyProjection) -> PyResult<VectorPath> {
    let frame = if let Some(name) = &part.style.frame {
        projection
            .parts
            .iter()
            .find(|p| &p.name == name)
            .ok_or_else(|| error(format!("{}: shared frame {name} missing from this projection", part.name)))?
    } else {
        part
    };
    let SpecKind::Contour { joint, end, orient, .. } = &frame.kind else { unreachable!() };
    let mark = |n: &str| projection.joints.get(n).copied().ok_or_else(|| error(format!("{}: missing projection joint {n}", part.name)));
    let origin = mark(joint)?;
    let (axis, span) = if let Some(e) = end {
        let e = mark(e)?;
        ((e.0 - origin.0, e.1 - origin.1), true)
    } else if let Some((a, b)) = orient {
        let (a, b) = (mark(a)?, mark(b)?);
        ((b.0 - a.0, b.1 - a.1), false)
    } else {
        ((0., 1.), false)
    };
    let length = m::hypot(axis.0, axis.1);
    if length < 1e-6 {
        return Err(error(format!("{}: projected binding axis is degenerate; use a nondegenerate reference pose", part.name)));
    }
    let up = (axis.0 / length, axis.1 / length);
    let right = (up.1, -up.0);
    let SpecKind::Contour { path, .. } = &part.kind else { unreachable!() };
    map_path(path, |p| {
        let d = (p.0 - origin.0, p.1 - origin.1);
        (d.0 * right.0 + d.1 * right.1, (d.0 * up.0 + d.1 * up.1) / if span { length } else { 1. })
    })
}

fn binding_matches(a: &Spec, b: &Spec) -> bool {
    match (&a.kind, &b.kind) {
        (SpecKind::Contour { joint: aj, end: ae, orient: ao, .. }, SpecKind::Contour { joint: bj, end: be, orient: bo, .. }) => {
            aj == bj && ae == be && ao == bo && a.style == b.style && a.view_joint == b.view_joint
        }
        _ => false,
    }
}

fn compile(views: &Views, rig: &Rig, overlays: Option<&Bound<'_, PyDrawing>>) -> PyResult<Arc<mavian_rig::Drawing>> {
    let names: BTreeSet<_> = views.values().flat_map(|p| p.parts.iter().map(|p| p.name.clone())).collect();
    let mut specs = Vec::new();
    let mut controls = Vec::new();
    // Front ordering is retained; remaining named parts follow deterministically.
    let mut order: Vec<_> = views[&0].parts.iter().map(|p| p.name.clone()).collect();
    order.extend(names.into_iter().filter(|n| !views[&0].parts.iter().any(|p| &p.name == n)));
    for name in order {
        let available: Vec<_> = views.iter().filter_map(|(a, p)| p.parts.iter().find(|s| s.name == name).map(|s| (*a, p, s))).collect();
        let (_, _, first) = available.iter().find(|(a, _, _)| *a == 0).unwrap_or(&available[0]);
        let mut spec = (*first).clone();
        if available.iter().any(|(_, _, p)| !binding_matches(first, p)) {
            return Err(error(format!("{name}: joint binding, material and masks must agree across projections")));
        }
        let mut paths = BTreeMap::new();
        for (a, projection, part) in &available {
            paths.insert(*a, registered(part, projection)?);
        }
        let base = paths.get(&0).unwrap_or_else(|| paths.values().next().unwrap()).clone();
        let authored = paths.clone();
        let mut presence = BTreeMap::new();
        let mut over = BTreeMap::new();
        for (a, projection) in views {
            presence.insert(*a, if paths.contains_key(a) { 1.0 } else { 0.0 });
            if !paths.contains_key(a) {
                let (_, path) = authored.iter().min_by_key(|(k, _)| (a - *k + 180).rem_euclid(360).abs_diff(180)).unwrap();
                paths.insert(*a, path.clone());
            }
            let mut below = Vec::new();
            for (above, b) in &projection.over {
                if !projection.parts.iter().any(|p| &p.name == above) || !projection.parts.iter().any(|p| &p.name == b) || above == b {
                    return Err(error(format!("projection {a}: overlap rules require two distinct present parts")));
                }
                if above == &name {
                    below.push(b.clone());
                }
            }
            over.insert(*a, below);
        }
        if let SpecKind::Contour { path, .. } = &mut spec.kind {
            *path = base;
        }
        spec.views = paths;
        specs.push(spec);
        controls.push((presence, over));
    }
    let over = if let Some(overlays) = overlays {
        specs.extend(overlays.get().parts.clone());
        overlays.get().over.clone()
    } else {
        Vec::new()
    };
    let drawing = PyDrawing { parts: specs, over: over.clone() }.resolve(rig)?;
    let mut parts = drawing.parts().to_vec();
    for (p, (presence, over)) in parts.iter_mut().zip(controls) {
        let view = p.style.view.as_mut().expect("compiled projection keys");
        view.presence = presence;
        view.over = over;
    }
    mavian_rig::Drawing::new(parts, over, rig).map_err(|e| error(e.0))
}

pub(super) fn with_projections(
    model: &Model,
    input: &Bound<'_, PyDict>,
    tolerance: f64,
    overlays: Option<&Bound<'_, PyDrawing>>,
) -> PyResult<PyModel> {
    let views = views(input, tolerance)?;
    let expected: BTreeSet<_> = model.rig.joints().iter().map(|j| j.name.as_str()).collect();
    if views[&0].joints.keys().map(String::as_str).collect::<BTreeSet<_>>() != expected {
        return Err(error("projection joint marks must match the template rig's joint names exactly"));
    }
    let mut result = model.clone();
    result.drawing = Some(compile(&views, &result.rig, overlays)?);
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
    let views = views(input, tolerance)?;
    let positions = reconstruct(&views, tolerance)?;
    let mut pending = parents.iter().map(|(n, p)| Ok((n.extract::<String>()?, p.extract::<Option<String>>()?))).collect::<PyResult<Vec<_>>>()?;
    if pending.len() != positions.len()
        || pending.iter().any(|(n, _)| !positions.contains_key(n))
        || pending.iter().filter(|(_, p)| p.is_none()).count() != 1
    {
        return Err(error("parents must name every projection joint and exactly one root"));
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
    model.drawing = Some(compile(&views, &model.rig, overlays)?);
    model.validate().map_err(|e| error(e.0))?;
    Ok(PyModel { model: Arc::new(model) })
}

pub(super) fn joint_marks(model: &Model, view: &Bound<'_, PyAny>, pose: Option<&str>) -> PyResult<BTreeMap<String, Point2>> {
    let r = (angle(view)? as f64).to_radians();
    let pose = model.pose(pose.unwrap_or(&model.rest)).map_err(|e| error(e.0))?;
    let (points, _) = model.rig.fk(pose, 0., 1.);
    Ok(model.rig.joints().iter().zip(points).map(|(j, p)| (j.name.clone(), (p.x * m::cos(r) - p.z * m::sin(r), p.y))).collect())
}
