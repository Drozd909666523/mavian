use super::*;
use mavian_assets::{Influence, Material, Mesh, Skin, Transform};
use mavian_core::Mat3;
use mavian_rig::{Joint, Part, Rig};

fn transform(offset: (f64, f64, f64), rotation: (f64, f64, f64), scale: (f64, f64, f64)) -> PyResult<Transform> {
    let t = Transform {
        translation: offset.into(),
        linear: Mat3::rot_z(rotation.2)
            * Mat3::rot_y(rotation.1)
            * Mat3::rot_x(rotation.0)
            * Mat3([[scale.0, 0.0, 0.0], [0.0, scale.1, 0.0], [0.0, 0.0, scale.2]]),
    };
    t.validate().map_err(|e| PyValueError::new_err(e.0))?;
    Ok(t)
}

#[pyclass(name = "Mesh", frozen)]
pub struct PyMesh {
    pub mesh: Arc<Mesh>,
}
#[pymethods]
impl PyMesh {
    #[new]
    #[pyo3(signature=(vertices, triangles, *, joints=None, weights=None))]
    fn new(
        vertices: Vec<(f64, f64, f64)>,
        triangles: Vec<[usize; 3]>,
        joints: Option<Vec<[usize; 4]>>,
        weights: Option<Vec<[f64; 4]>>,
    ) -> PyResult<Self> {
        let influences = match (joints, weights) {
            (Some(j), Some(w)) => {
                if j.len() != w.len() {
                    return Err(PyValueError::new_err("joints and weights must have the same vertex count"));
                }
                Some(j.into_iter().zip(w).map(|(joints, weights)| Influence { joints, weights }).collect())
            }
            (None, None) => None,
            _ => return Err(PyValueError::new_err("provide both joints and weights")),
        };
        Ok(Self { mesh: Mesh::new(vertices.into_iter().map(Into::into).collect(), triangles, influences).map_err(|e| PyValueError::new_err(e.0))? })
    }
    #[getter]
    fn vertices(&self) -> Vec<(f64, f64, f64)> {
        self.mesh.positions().iter().map(|p| p.to_array().into()).collect()
    }
    #[getter]
    fn triangles(&self) -> Vec<[usize; 3]> {
        self.mesh.triangles().to_vec()
    }
    #[getter]
    fn fingerprint(&self) -> String {
        self.mesh.fingerprint().to_string()
    }
    fn __repr__(&self) -> String {
        format!("{:?}", self.mesh)
    }
}

#[pyclass(name = "Material", frozen)]
#[derive(Clone)]
pub struct PyMaterial {
    material: Material,
}
#[pymethods]
impl PyMaterial {
    #[new]
    #[pyo3(signature=(fill=None, *, crease=45.0))]
    fn new(fill: Option<&str>, crease: f64) -> PyResult<Self> {
        if !crease.is_finite() || !(0.0..=180.0).contains(&crease) {
            return Err(PyValueError::new_err("crease must be a finite angle in [0,180]"));
        }
        let fill = fill
            .map(|s| {
                let hex = s.strip_prefix('#').unwrap_or(s);
                if hex.len() != 6 || !hex.is_ascii() {
                    return Err(PyValueError::new_err("material fill must be #RRGGBB"));
                }
                let mut out = [0.0f32; 4];
                out[3] = 1.0;
                for i in 0..3 {
                    out[i] = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).map_err(|_| PyValueError::new_err("material fill must be #RRGGBB"))?
                        as f32
                        / 255.0;
                }
                Ok(out)
            })
            .transpose()?;
        Ok(Self { material: Material { fill, crease } })
    }
}

#[pyclass(name = "Joint", frozen)]
#[derive(Clone)]
pub struct PyJoint {
    joint: Joint,
}
#[pymethods]
impl PyJoint {
    #[new]
    #[pyo3(signature=(name, parent=None, *, offset=None, rotation=(0.0,0.0,0.0), scale=(1.0,1.0,1.0), pitch_sign=1.0, side=0.0))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        name: &str,
        parent: Option<&str>,
        offset: Option<&Bound<'_,PyAny>>,
        rotation: (f64, f64, f64),
        scale: (f64, f64, f64),
        pitch_sign: f64,
        side: f64,
    ) -> PyResult<Self> {
        let offset=offset.map(|p|p.extract::<(f64,f64)>().map(|(x,y)|(x,y,0.0)).or_else(|_|p.extract::<(f64,f64,f64)>())).transpose()?.unwrap_or((0.0,0.0,0.0));
        let t = transform(offset, rotation, scale)?;
        if name.is_empty() || !pitch_sign.is_finite() || !side.is_finite() {
            return Err(PyValueError::new_err("joint needs a name and finite axis signs"));
        }
        let mut joint = parent.map_or_else(|| Joint::root(name), |p| Joint::new(name, p, offset));
        joint.offset = t.translation;
        joint.basis = Mat3::rot_z(rotation.2) * Mat3::rot_y(rotation.1) * Mat3::rot_x(rotation.0);
        joint.stretch = scale.into();
        joint.pitch_sign = pitch_sign;
        joint.side = side;
        Ok(Self { joint })
    }
}

#[pyclass(name = "MeshPart", frozen)]
#[derive(Clone)]
pub struct PyMeshPart {
    name: String,
    joint: String,
    geometry: Arc<Mesh>,
    transform: Transform,
    material: Material,
    bones: Option<Vec<String>>,
}
#[pymethods]
impl PyMeshPart {
    #[new]
    #[pyo3(signature=(name, mesh, joint="root", *, offset=(0.0,0.0,0.0), rotation=(0.0,0.0,0.0), scale=(1.0,1.0,1.0), material=None, bones=None))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        name: &str,
        mesh: &Bound<'_, PyMesh>,
        joint: &str,
        offset: (f64, f64, f64),
        rotation: (f64, f64, f64),
        scale: (f64, f64, f64),
        material: Option<&Bound<'_, PyMaterial>>,
        bones: Option<Vec<String>>,
    ) -> PyResult<Self> {
        if name.is_empty() {
            return Err(PyValueError::new_err("mesh part needs a name"));
        }
        Ok(Self {
            name: name.into(),
            joint: joint.into(),
            geometry: Arc::clone(&mesh.get().mesh),
            transform: transform(offset, rotation, scale)?,
            material: material.map_or_else(Material::default, |m| m.get().material.clone()),
            bones,
        })
    }
}

#[allow(clippy::too_many_arguments)]
pub fn model(py: Python<'_>, name: &str, joints: Vec<Py<PyJoint>>, parts: Vec<Py<PyMeshPart>>, root: Option<&str>,drawing:Option<&Bound<'_,PyDrawing>>,feet:Vec<(String,String,String,f64)>) -> PyResult<PyModel> {
    if joints.is_empty() || (parts.is_empty() && drawing.is_none()) {
        return Err(PyValueError::new_err("a model needs joints and either mesh parts or a vector drawing"));
    }
    let feet=feet.iter().map(|(s,a,b,length)|{
        let side=match s.as_str(){"l"=>Side::L,"r"=>Side::R,_=>return Err(PyValueError::new_err("foot side must be 'l' or 'r'"))};
        if !length.is_finite() || *length<=0.0{return Err(PyValueError::new_err("foot length must be positive and finite"));}
        Ok((side,a.as_str(),b.as_str(),*length))
    }).collect::<PyResult<Vec<_>>>()?;
    let rig = Rig::new(joints.iter().map(|j| j.bind(py).get().joint.clone()).collect(), &feet).map_err(|e| PyValueError::new_err(e.0))?;
    let rest = rig.pose().build().map_err(|e| PyValueError::new_err(e.0))?;
    let (points, rotations) = rig.fk(&rest, 0.0, 1.0);
    let parts = parts
        .into_iter()
        .map(|p| {
            let p = p.bind(py).get();
            let skin = p
                .bones
                .as_ref()
                .map(|bones| {
                    let joints = bones.iter().map(|b| rig.joint(b).map_err(|e| PyValueError::new_err(e.0))).collect::<PyResult<Vec<_>>>()?;
                    let inverse_bind = joints
                        .iter()
                        .map(|j| Transform { linear: rotations[*j], translation: points[*j] }.inverse().map_err(|e| PyValueError::new_err(e.0)))
                        .collect::<PyResult<Vec<_>>>()?;
                    Ok::<_, PyErr>(Skin { joints, inverse_bind })
                })
                .transpose()?;
            Ok(Part::Mesh {
                name: p.name.clone(),
                joint: rig.joint(&p.joint).map_err(|e| PyValueError::new_err(e.0))?,
                geometry: Arc::clone(&p.geometry),
                transform: p.transform,
                material: p.material.clone(),
                skin,
            })
        })
        .collect::<PyResult<Vec<_>>>()?;
    let root = root.map_or(Ok(0), |r| rig.joint(r)).map_err(|e| PyValueError::new_err(e.0))?;
    let mut m = Model::new(name, rig, parts);
    m.root = root;
    m.add_pose("rest", rest).map_err(|e| PyValueError::new_err(e.0))?;
    m.drawing=drawing.map(|d|d.get().resolve(&m.rig)).transpose()?;
    m.validate().map_err(|e| PyValueError::new_err(e.0))?;
    Ok(PyModel { model: Arc::new(m) })
}

#[pyfunction]
#[pyo3(signature=(path, *, flat=false, ignore_animations=false))]
pub fn load_gltf(path: std::path::PathBuf, flat: bool, ignore_animations: bool) -> PyResult<PyModel> {
    let asset = mavian_assets::load_gltf(&path, flat, ignore_animations).map_err(|e| PyValueError::new_err(e.0))?;
    let model = Model::from_asset(asset).map_err(|e| PyValueError::new_err(e.0))?;
    Ok(PyModel { model: Arc::new(model) })
}
