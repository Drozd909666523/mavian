//! Python authoring of drawn parts: outlines with correspondence marks, views on
//! a yaw x pitch grid, joint bindings, layers and replacement drawings.
use super::*;
use mavian_rig::{DrawKind, DrawPart, DrawStyle, Drawing, Key, Paint, PathCommand, Point2, Rig, VectorPath};
use std::collections::BTreeMap;
#[pyclass(name = "Path", frozen)]
#[derive(Clone)]
pub struct PyVectorPath {
    commands: Vec<PathCommand>,
    marks: Vec<(String, Point2)>,
}
impl PyVectorPath {
    fn last(&self) -> Option<Point2> {
        self.commands.iter().rev().find_map(|c| match c {
            PathCommand::Move(p) | PathCommand::Line(p) | PathCommand::Cubic(_, _, p) => Some(*p),
            PathCommand::Close => None,
        })
    }
    pub(super) fn path(&self) -> PyResult<VectorPath> {
        VectorPath::with_marks(self.commands.clone(), self.marks.clone()).map_err(|e| PyValueError::new_err(e.0))
    }
    pub(super) fn from_path(path: &VectorPath) -> Self {
        Self { commands: path.commands().to_vec(), marks: path.marks().to_vec() }
    }
}
#[pymethods]
impl PyVectorPath {
    #[new]
    fn new() -> Self {
        Self { commands: Vec::new(), marks: Vec::new() }
    }
    fn move_to(&self, x: f64, y: f64) -> Self {
        let mut p = self.clone();
        p.commands.push(PathCommand::Move((x, y)));
        p
    }
    fn line_to(&self, x: f64, y: f64) -> Self {
        let mut p = self.clone();
        p.commands.push(PathCommand::Line((x, y)));
        p
    }
    fn cubic_to(&self, cx1: f64, cy1: f64, cx2: f64, cy2: f64, x: f64, y: f64) -> Self {
        let mut p = self.clone();
        p.commands.push(PathCommand::Cubic((cx1, cy1), (cx2, cy2), (x, y)));
        p
    }
    fn close(&self) -> Self {
        let mut p = self.clone();
        p.commands.push(PathCommand::Close);
        p
    }
    /// Name a place on the outline that corresponds between views: at the
    /// current point, or at the outline point nearest to `at`.
    #[pyo3(signature=(name, at=None))]
    fn mark(&self, name: String, at: Option<(f64, f64)>) -> PyResult<Self> {
        let point = at.or_else(|| self.last()).ok_or_else(|| PyValueError::new_err("mark needs a point: draw first or pass at=(x, y)"))?;
        let mut p = self.clone();
        p.marks.retain(|(n, _)| n != &name);
        p.marks.push((name, point));
        Ok(p)
    }
    #[getter]
    fn marks(&self) -> BTreeMap<String, (f64, f64)> {
        self.marks.iter().cloned().collect()
    }
    #[staticmethod]
    #[pyo3(signature=(rx,ry,*,center=(0.0,0.0)))]
    fn ellipse(rx: f64, ry: f64, center: (f64, f64)) -> PyResult<Self> {
        if !rx.is_finite() || !ry.is_finite() || rx <= 0.0 || ry <= 0.0 {
            return Err(PyValueError::new_err("ellipse radii must be positive and finite"));
        }
        let (x, y) = center;
        let k = 0.5522847498307936;
        Ok(Self::new()
            .move_to(x + rx, y)
            .cubic_to(x + rx, y + k * ry, x + k * rx, y + ry, x, y + ry)
            .cubic_to(x - k * rx, y + ry, x - rx, y + k * ry, x - rx, y)
            .cubic_to(x - rx, y - k * ry, x - k * rx, y - ry, x, y - ry)
            .cubic_to(x + k * rx, y - ry, x + rx, y - k * ry, x + rx, y)
            .close())
    }
    #[staticmethod]
    fn polygon(points: Vec<(f64, f64)>) -> PyResult<Self> {
        if points.len() < 3 {
            return Err(PyValueError::new_err("a polygon needs at least three points"));
        }
        let mut p = Self::new().move_to(points[0].0, points[0].1);
        for (x, y) in points.into_iter().skip(1) {
            p = p.line_to(x, y);
        }
        Ok(p.close())
    }
}
pub(super) fn paint(fill: Option<&str>) -> PyResult<Option<Paint>> {
    fill.map(|s| match s {
        "paper" => Ok(Paint::Paper),
        "ink" => Ok(Paint::Ink),
        _ => {
            let hex = s.strip_prefix('#').ok_or_else(|| PyValueError::new_err("fill must be 'paper', 'ink', #RRGGBB or None"))?;
            if hex.len() != 6 || !hex.is_ascii() {
                return Err(PyValueError::new_err("drawing fill must be #RRGGBB"));
            }
            let mut c = [0.0; 4];
            c[3] = 1.0;
            for i in 0..3 {
                c[i] = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).map_err(|_| PyValueError::new_err("drawing fill must be #RRGGBB"))? as f32 / 255.0;
            }
            Ok(Paint::Color(c))
        }
    })
    .transpose()
}
fn paths(dict: Option<&Bound<'_, PyDict>>) -> PyResult<BTreeMap<String, VectorPath>> {
    dict.map_or_else(
        || Ok(BTreeMap::new()),
        |d| d.iter().map(|(k, v)| Ok((k.extract::<String>()?, v.cast::<PyVectorPath>()?.get().path()?))).collect(),
    )
}
/// A view on the grid: a yaw number, (yaw, pitch), or front/right/back/left.
pub(super) fn view_key(value: &Bound<'_, PyAny>) -> PyResult<(f64, f64)> {
    if let Ok(s) = value.extract::<String>() {
        return match s.as_str() {
            "front" => Ok((0.0, 0.0)),
            "right" => Ok((90.0, 0.0)),
            "back" => Ok((-180.0, 0.0)),
            "left" => Ok((-90.0, 0.0)),
            _ => Err(PyValueError::new_err("views are front/right/back/left, a yaw in degrees or (yaw, pitch)")),
        };
    }
    let (yaw, pitch) = if let Ok(v) = value.extract::<f64>() { (v, 0.0) } else { value.extract::<(f64, f64)>()? };
    if !yaw.is_finite() || !pitch.is_finite() || !(-180.0..=180.0).contains(&yaw) || !(-90.0..=90.0).contains(&pitch) {
        return Err(PyValueError::new_err("a view needs yaw in [-180,180] and pitch in [-90,90] degrees"));
    }
    Ok((if yaw == 180.0 { -180.0 } else { yaw }, pitch))
}
#[derive(Clone)]
pub(super) struct SpecKey {
    pub yaw: f64,
    pub pitch: f64,
    pub path: Option<VectorPath>,
    pub bones: Option<Vec<Point2>>,
    pub order: Option<f64>,
    pub over: Vec<String>,
}
#[derive(Clone)]
pub(super) enum SpecKind {
    Contour {
        bind: Vec<String>,
        keys: Vec<SpecKey>,
        morphs: BTreeMap<String, VectorPath>,
        variants: BTreeMap<String, Vec<SpecKey>>,
        anchor: Option<[f64; 3]>,
    },
    Ribbon { joints: Vec<String>, widths: Vec<f64> },
}
#[derive(Clone)]
pub(super) struct Spec {
    pub name: String,
    pub kind: SpecKind,
    pub style: DrawStyle,
    pub view: Option<String>,
}
/// `{view: Path | None}` as keys; a bare Path is the front view.
fn views_of(name: &str, value: &Bound<'_, PyAny>) -> PyResult<Vec<SpecKey>> {
    if let Ok(p) = value.cast::<PyVectorPath>() {
        return Ok(vec![SpecKey { yaw: 0.0, pitch: 0.0, path: Some(p.get().path()?), bones: None, order: None, over: Vec::new() }]);
    }
    let dict = value.cast::<PyDict>().map_err(|_| PyTypeError::new_err(format!("{name}: a drawing is a Path or a dict of views")))?;
    let mut views: Vec<SpecKey> = Vec::new();
    for (k, v) in dict.iter() {
        let (yaw, pitch) = view_key(&k)?;
        if views.iter().any(|e| e.yaw == yaw && e.pitch == pitch) {
            return Err(PyValueError::new_err(format!("{name}: two drawings for yaw {yaw} pitch {pitch}")));
        }
        let path = if v.is_none() { None } else { Some(v.cast::<PyVectorPath>()?.get().path()?) };
        views.push(SpecKey { yaw, pitch, path, bones: None, order: None, over: Vec::new() });
    }
    Ok(views)
}
fn bind_names(bind: &Bound<'_, PyAny>) -> PyResult<Vec<String>> {
    if let Ok(s) = bind.extract::<String>() {
        return Ok(vec![s]);
    }
    let names: Vec<String> = bind.extract().map_err(|_| PyTypeError::new_err("bind is a joint name or a list of joint names"))?;
    if names.is_empty() {
        return Err(PyValueError::new_err("bind needs at least one joint"));
    }
    Ok(names)
}
#[pyclass(name = "Contour", frozen)]
#[derive(Clone)]
pub struct PyContour {
    pub(super) spec: Spec,
}
#[pymethods]
impl PyContour {
    /// A drawn part. `path` is the front view (yaw 0, pitch 0); `keys` adds
    /// views, `None` marks a view where the part is absent. Coordinates are
    /// metres in that view, with the first bound joint at the origin, y up.
    /// `order={view: n}` sets the draw order within the layer per view (parts
    /// otherwise draw in list order: the n-th part has order n).
    /// `variants` are replacement drawings, a Path or a dict of views each;
    /// a hand's `"reach"` and `"hold"` switch on by themselves during a grab.
    /// `follow=[(joint, radius, strength)]`: near a joint of another chain the
    /// part moves partly with it (a shirt's shoulder with the raised arm).
    #[new]
    #[pyo3(signature=(name, bind, path=None, *, keys=None, view=None, layer=None, order=None, fill=Some("paper"), line=0.6, depth=0.0, morphs=None, variants=None, clip=None, root=None, grip=false, anchor_depth=false, follow=None))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        name: String,
        bind: &Bound<'_, PyAny>,
        path: Option<&Bound<'_, PyVectorPath>>,
        keys: Option<&Bound<'_, PyDict>>,
        view: Option<String>,
        layer: Option<String>,
        order: Option<&Bound<'_, PyDict>>,
        fill: Option<&str>,
        line: f64,
        depth: f64,
        morphs: Option<&Bound<'_, PyDict>>,
        variants: Option<&Bound<'_, PyDict>>,
        clip: Option<String>,
        root: Option<String>,
        grip: bool,
        anchor_depth: bool,
        follow: Option<Vec<(String, f64, f64)>>,
    ) -> PyResult<Self> {
        let mut views = Vec::new();
        if let Some(p) = path {
            views.push(SpecKey { yaw: 0.0, pitch: 0.0, path: Some(p.get().path()?), bones: None, order: None, over: Vec::new() });
        }
        for (k, v) in keys.iter().flat_map(|d| d.iter()) {
            let (yaw, pitch) = view_key(&k)?;
            if views.iter().any(|e: &SpecKey| e.yaw == yaw && e.pitch == pitch) {
                return Err(PyValueError::new_err(format!("{name}: two drawings for yaw {yaw} pitch {pitch}")));
            }
            let path = if v.is_none() { None } else { Some(v.cast::<PyVectorPath>()?.get().path()?) };
            views.push(SpecKey { yaw, pitch, path, bones: None, order: None, over: Vec::new() });
        }
        if views.iter().all(|k| k.path.is_none()) {
            return Err(PyValueError::new_err(format!("{name}: give a path or at least one drawn view in keys")));
        }
        for (k, v) in order.iter().flat_map(|d| d.iter()) {
            let (yaw, pitch) = view_key(&k)?;
            let key = views
                .iter_mut()
                .find(|e| e.yaw == yaw && e.pitch == pitch)
                .ok_or_else(|| PyValueError::new_err(format!("{name}: order names view yaw {yaw} pitch {pitch}, which has no drawing")))?;
            key.order = Some(v.extract::<f64>()?);
        }
        let follow = follow.unwrap_or_default().into_iter().map(|(joint, radius, strength)| mavian_rig::Follow { joint, radius, strength }).collect();
        let style = DrawStyle { fill: paint(fill)?, line, depth, layer, clip, root, grip, anchor_depth, follow, ..DrawStyle::default() };
        let variants = variants.map_or_else(
            || Ok(BTreeMap::new()),
            |d| d.iter().map(|(k, v)| Ok((k.extract::<String>()?, views_of(&name, &v)?))).collect::<PyResult<BTreeMap<_, _>>>(),
        )?;
        Ok(Self {
            spec: Spec {
                name,
                kind: SpecKind::Contour { bind: bind_names(bind)?, keys: views, morphs: paths(morphs)?, variants, anchor: None },
                style,
                view,
            },
        })
    }
}
#[pyclass(name = "Ribbon", frozen)]
#[derive(Clone)]
pub struct PyRibbon {
    spec: Spec,
}
#[pymethods]
impl PyRibbon {
    #[new]
    #[pyo3(signature=(name,joints,widths,*,fill=Some("paper"),line=0.6,depth=0.0,layer=None,root=None,foreshorten=0.0))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        name: String,
        joints: Vec<String>,
        widths: Vec<f64>,
        fill: Option<&str>,
        line: f64,
        depth: f64,
        layer: Option<String>,
        root: Option<String>,
        foreshorten: f64,
    ) -> PyResult<Self> {
        let style = DrawStyle { fill: paint(fill)?, line, depth, layer, root, foreshorten, ..DrawStyle::default() };
        Ok(Self { spec: Spec { name, kind: SpecKind::Ribbon { joints, widths }, style, view: None } })
    }
}
#[pyclass(name = "Drawing", frozen)]
pub struct PyDrawing {
    pub(super) parts: Vec<Spec>,
    pub(super) over: Vec<(String, String)>,
}
#[pymethods]
impl PyDrawing {
    /// Parts in drawing order: within a layer a later part covers an earlier one.
    #[new]
    #[pyo3(signature=(parts,*,over=None))]
    fn new(parts: &Bound<'_, PyList>, over: Option<Vec<(String, String)>>) -> PyResult<Self> {
        let parts = parts
            .iter()
            .map(|p| {
                if let Ok(c) = p.cast::<PyContour>() {
                    return Ok(c.get().spec.clone());
                }
                if let Ok(r) = p.cast::<PyRibbon>() {
                    return Ok(r.get().spec.clone());
                }
                Err(PyTypeError::new_err("Drawing parts must be Contour or Ribbon"))
            })
            .collect::<PyResult<Vec<_>>>()?;
        Ok(Self { parts, over: over.unwrap_or_default() })
    }
}
impl PyDrawing {
    pub fn resolve(&self, rig: &Rig) -> PyResult<Arc<Drawing>> {
        let joint = |name: &str| rig.joint(name).map_err(|e| PyValueError::new_err(e.0));
        let parts = self
            .parts
            .iter()
            .enumerate()
            .map(|(index, p)| {
                let kind = match &p.kind {
                    SpecKind::Contour { bind, keys, morphs, variants, anchor } => {
                        let bind = bind.iter().map(|j| joint(j)).collect::<PyResult<Vec<_>>>()?;
                        let convert = |keys: &[SpecKey]| -> Vec<Key> {
                            keys.iter()
                                .map(|k| Key {
                                    yaw: k.yaw,
                                    pitch: k.pitch,
                                    path: k.path.clone(),
                                    bones: k.bones.clone(),
                                    order: k.order.unwrap_or(index as f64),
                                    over: k.over.clone(),
                                })
                                .collect()
                        };
                        DrawKind::Contour {
                            view: p.view.as_deref().map(joint).transpose()?.unwrap_or(bind[0]),
                            bind,
                            keys: convert(keys),
                            morphs: morphs.clone(),
                            variants: variants.iter().map(|(n, v)| (n.clone(), convert(v))).collect(),
                            anchor: *anchor,
                        }
                    }
                    SpecKind::Ribbon { joints, widths } => {
                        DrawKind::Ribbon { joints: joints.iter().map(|j| joint(j)).collect::<PyResult<_>>()?, widths: widths.clone() }
                    }
                };
                Ok(DrawPart { name: p.name.clone(), kind, style: p.style.clone() })
            })
            .collect::<PyResult<Vec<_>>>()?;
        Drawing::new(parts, self.over.clone(), rig).map_err(|e| PyValueError::new_err(e.0))
    }
}
pub fn art(forms: Option<&Bound<'_, PyDict>>, drawings: Option<&Bound<'_, PyDict>>) -> PyResult<mavian_scene::Art> {
    let forms = forms
        .map_or_else(|| Ok(BTreeMap::new()), |d| d.iter().map(|(n, t)| Ok((n.extract::<String>()?, track_f64(&t)?))).collect::<PyResult<_>>())?;
    let drawings = drawings.map_or_else(
        || Ok(BTreeMap::new()),
        |d| {
            d.iter()
                .map(|(n, t)| {
                    let keys = t.cast::<PyKeys>().map_err(|_| PyTypeError::new_err("drawing replacements require keys({...})"))?.get();
                    if keys.clock != ClockKind::World {
                        return Err(PyValueError::new_err("drawing replacements use world time"));
                    }
                    let track = keys.convert(t.py(), |v| v.extract::<String>())?;
                    Ok((n.extract::<String>()?, track.items().iter().map(|(t, n, _)| (*t, n.clone())).collect()))
                })
                .collect::<PyResult<_>>()
        },
    )?;
    Ok(mavian_scene::Art { forms, drawings })
}
