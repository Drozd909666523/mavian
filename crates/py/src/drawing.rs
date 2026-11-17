//! Python authoring for projected contours, ribbons and drawing controls.
use super::*;
use mavian_rig::{DrawKind, DrawPart, DrawStyle, Drawing, Paint, PathCommand, Rig, VectorPath};
use std::collections::BTreeMap;
#[pyclass(name = "Path", frozen)]
#[derive(Clone)]
pub struct PyVectorPath {
    commands: Vec<PathCommand>,
}
#[pymethods]
impl PyVectorPath {
    #[new]
    fn new() -> Self {
        Self { commands: Vec::new() }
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
impl PyVectorPath {
    pub(super) fn path(&self) -> PyResult<VectorPath> {
        VectorPath::new(self.commands.clone()).map_err(|e| PyValueError::new_err(e.0))
    }
}
fn style(fill: Option<&str>, line: f64, depth: f64) -> PyResult<DrawStyle> {
    let fill = fill
        .map(|s| match s {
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
                    c[i] = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).map_err(|_| PyValueError::new_err("drawing fill must be #RRGGBB"))? as f32
                        / 255.0;
                }
                Ok(Paint::Color(c))
            }
        })
        .transpose()?;
    Ok(DrawStyle { fill, line, depth, ..DrawStyle::default() })
}
fn paths(dict: Option<&Bound<'_, PyDict>>) -> PyResult<BTreeMap<String, VectorPath>> {
    dict.map_or_else(
        || Ok(BTreeMap::new()),
        |d| d.iter().map(|(k, v)| Ok((k.extract::<String>()?, v.cast::<PyVectorPath>()?.get().path()?))).collect(),
    )
}
#[derive(Clone)]
pub(super) enum SpecKind {
    Contour {
        joint: String,
        end: Option<String>,
        orient: Option<(String, String)>,
        path: VectorPath,
        morphs: BTreeMap<String, VectorPath>,
        variants: BTreeMap<String, VectorPath>,
    },
    Ribbon {
        joints: Vec<String>,
        widths: Vec<f64>,
    },
}
#[derive(Clone)]
pub(super) struct Spec {
    pub name: String,
    pub kind: SpecKind,
    pub style: DrawStyle,
    pub views: BTreeMap<i32, VectorPath>,
    pub view_joint: Option<String>,
    pub visible: Option<(f64, f64)>,
}
#[pyclass(name = "Contour", frozen)]
#[derive(Clone)]
pub struct PyContour {
    pub(super) spec: Spec,
}
#[pymethods]
impl PyContour {
    #[new]
    #[pyo3(signature=(name,joint,path,*,end=None,orient=None,fill=Some("paper"),line=0.6,depth=0.0,morphs=None,variants=None,views=None,view_joint=None,visible=None,frame=None,clip=None,covered_by=None,clip_to_frame=true,at=None,forward=0.0,root=None,grip=false))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        name: String,
        joint: String,
        path: &Bound<'_, PyVectorPath>,
        end: Option<String>,
        orient: Option<(String, String)>,
        fill: Option<&str>,
        line: f64,
        depth: f64,
        morphs: Option<&Bound<'_, PyDict>>,
        variants: Option<&Bound<'_, PyDict>>,
        views: Option<&Bound<'_, PyDict>>,
        view_joint: Option<String>,
        visible: Option<(f64, f64)>,
        frame: Option<String>,
        clip: Option<String>,
        covered_by: Option<Vec<String>>,
        clip_to_frame: bool,
        at: Option<(f64, f64)>,
        forward: f64,
        root: Option<String>,
        grip: bool,
    ) -> PyResult<Self> {
        let mut style = style(fill, line, depth)?;
        style.clip = clip.or_else(|| if clip_to_frame { frame.clone() } else { None });
        style.landmark = at.map(|(x, y)| [x, y, forward]).or_else(|| (forward != 0.0).then_some([0.0, 0.0, forward]));
        style.root = root;
        style.grip = grip;
        style.frame = frame;
        style.covered_by = covered_by.unwrap_or_default();
        Ok(Self {
            spec: Spec {
                name,
                views: views.map_or_else(
                    || Ok(BTreeMap::new()),
                    |d| d.iter().map(|(a, p)| Ok((a.extract::<i32>()?, p.cast::<PyVectorPath>()?.get().path()?))).collect::<PyResult<_>>(),
                )?,
                view_joint,
                visible,
                kind: SpecKind::Contour { joint, end, orient, path: path.get().path()?, morphs: paths(morphs)?, variants: paths(variants)? },
                style,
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
    #[pyo3(signature=(name,joints,widths,*,fill=Some("paper"),line=0.6,depth=0.0,root=None,foreshorten=0.0,covered_by=None))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        name: String,
        joints: Vec<String>,
        widths: Vec<f64>,
        fill: Option<&str>,
        line: f64,
        depth: f64,
        root: Option<String>,
        foreshorten: f64,
        covered_by: Option<Vec<String>>,
    ) -> PyResult<Self> {
        let mut style = style(fill, line, depth)?;
        style.root = root;
        style.foreshorten = foreshorten;
        style.covered_by = covered_by.unwrap_or_default();
        Ok(Self { spec: Spec { name, kind: SpecKind::Ribbon { joints, widths }, style, views: BTreeMap::new(), view_joint: None, visible: None } })
    }
}
#[pyclass(name = "Drawing", frozen)]
pub struct PyDrawing {
    pub(super) parts: Vec<Spec>,
    pub(super) over: Vec<(String, String)>,
}
#[pymethods]
impl PyDrawing {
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
            .map(|p| {
                let kind = match &p.kind {
                    SpecKind::Contour { joint: j, end, orient, path, morphs, variants } => DrawKind::Contour {
                        joint: joint(j)?,
                        end: end.as_deref().map(joint).transpose()?,
                        orient: orient.as_ref().map(|(a, b)| Ok::<_, PyErr>([joint(a)?, joint(b)?])).transpose()?,
                        path: path.clone(),
                        morphs: morphs.clone(),
                        variants: variants.clone(),
                    },
                    SpecKind::Ribbon { joints, widths } => {
                        DrawKind::Ribbon { joints: joints.iter().map(|j| joint(j)).collect::<PyResult<_>>()?, widths: widths.clone() }
                    }
                };
                let mut style = p.style.clone();
                if !p.views.is_empty() || p.visible.is_some() {
                    let anchor = match &kind {
                        DrawKind::Contour { joint, .. } => *joint,
                        _ => 0,
                    };
                    style.view = Some(mavian_rig::DrawView {
                        joint: p.view_joint.as_deref().map(joint).transpose()?.unwrap_or(anchor),
                        paths: p.views.clone(),
                        visible: p.visible,
                        presence: BTreeMap::new(),
                        over: BTreeMap::new(),
                    });
                }
                Ok(DrawPart { name: p.name.clone(), kind, style })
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
