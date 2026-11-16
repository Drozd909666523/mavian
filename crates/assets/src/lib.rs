//! Immutable, validated triangle geometry shared by imports and authored models.
use mavian_core::{Fingerprint, Mat3, StableHasher, Vec3};
use std::{collections::BTreeMap, fmt, sync::Arc};

mod gltf;
pub use gltf::load_gltf;

#[derive(Debug, Clone)]
pub struct AssetError(pub String);
impl fmt::Display for AssetError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for AssetError {}

/// An affine transform. Its linear part may include nonuniform scale.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    pub linear: Mat3,
    pub translation: Vec3,
}
impl Transform {
    pub const IDENTITY: Self = Self { linear: Mat3::IDENT, translation: Vec3::ZERO };
    pub fn point(self, p: Vec3) -> Vec3 {
        self.translation + self.linear * p
    }
    pub fn compose(self, b: Self) -> Self {
        Self { linear: self.linear * b.linear, translation: self.point(b.translation) }
    }
    pub fn inverse(self) -> Result<Self, AssetError> {
        let [a, b, c] = [self.linear.col(0), self.linear.col(1), self.linear.col(2)];
        let d = a.dot(b.cross(c));
        if !d.is_finite() || d.abs() < 1e-12 {
            return Err(AssetError("singular asset transform".into()));
        }
        let [x, y, z] = [b.cross(c) * (1.0 / d), c.cross(a) * (1.0 / d), a.cross(b) * (1.0 / d)];
        let linear = Mat3([x.to_array(), y.to_array(), z.to_array()]);
        Ok(Self { linear, translation: linear * (self.translation * -1.0) })
    }
    pub fn validate(self) -> Result<(), AssetError> {
        if !finite(self.translation) || self.linear.0.iter().flatten().any(|x| !x.is_finite()) {
            return Err(AssetError("asset transform must be finite".into()));
        }
        self.inverse().map(|_| ())
    }
    pub fn matrix(m: [[f32; 4]; 4]) -> Result<Self, AssetError> {
        if m.iter().flatten().any(|v| !v.is_finite()) || [m[0][3], m[1][3], m[2][3]].iter().any(|v| v.abs() > 1e-6) || (m[3][3] - 1.0).abs() > 1e-6 {
            return Err(AssetError("expected a finite affine matrix".into()));
        }
        let t = Self {
            linear: Mat3(std::array::from_fn(|i| std::array::from_fn(|j| m[j][i] as f64))),
            translation: Vec3 { x: m[3][0] as f64, y: m[3][1] as f64, z: m[3][2] as f64 },
        };
        t.validate()?;
        Ok(t)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Influence {
    pub joints: [usize; 4],
    pub weights: [f64; 4],
}
#[derive(Clone, Debug)]
pub struct Edge {
    pub vertices: [usize; 2],
    pub faces: Vec<usize>,
}

#[derive(Clone)]
pub struct Mesh {
    positions: Vec<Vec3>,
    triangles: Vec<[usize; 3]>,
    influences: Option<Vec<Influence>>,
    edges: Vec<Edge>,
    fingerprint: Fingerprint,
}
impl fmt::Debug for Mesh {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Mesh(vertices={}, triangles={}, digest={})", self.positions.len(), self.triangles.len(), self.fingerprint)
    }
}
impl Mesh {
    pub fn new(positions: Vec<Vec3>, triangles: Vec<[usize; 3]>, mut influences: Option<Vec<Influence>>) -> Result<Arc<Self>, AssetError> {
        if positions.is_empty() || positions.len() > 5_000_000 || triangles.is_empty() || triangles.len() > 5_000_000 {
            return Err(AssetError("mesh requires 1..=5000000 vertices and triangles".into()));
        }
        if positions.iter().any(|p| !finite(*p)) {
            return Err(AssetError("mesh positions must be finite".into()));
        }
        if triangles.iter().flatten().any(|i| *i >= positions.len()) {
            return Err(AssetError("mesh triangle index is out of range".into()));
        }
        if let Some(skin) = &mut influences {
            if skin.len() != positions.len() {
                return Err(AssetError("mesh needs one skin influence per vertex".into()));
            }
            for v in skin {
                let sum: f64 = v.weights.iter().sum();
                if v.weights.iter().any(|w| !w.is_finite() || *w < 0.0) || !sum.is_finite() || sum <= 1e-12 {
                    return Err(AssetError("skin weights must be finite, nonnegative and have positive sum".into()));
                }
                for w in &mut v.weights {
                    *w /= sum;
                }
            }
        }
        let mut h = StableHasher::new();
        h.add(&positions);
        h.add(&triangles.len());
        for t in &triangles {
            for j in t {
                h.add(j);
            }
        }
        if let Some(v) = &influences {
            h.u64(1);
            for i in v {
                for j in i.joints {
                    h.add(&j);
                }
                for w in i.weights {
                    h.f64(w);
                }
            }
        } else {
            h.u64(0);
        }
        // Weld equal rest positions for topology: UV/normal splits must not
        // introduce outlines along every imported triangle's duplicate vertices.
        let mut canonical = BTreeMap::new();
        let mut welded = Vec::with_capacity(positions.len());
        for (i, p) in positions.iter().enumerate() {
            let key = p.to_array().map(|v| if v == 0.0 { 0 } else { v.to_bits() });
            let skin = influences.as_ref().map(|v| (v[i].joints, v[i].weights.map(f64::to_bits)));
            welded.push(*canonical.entry((key, skin)).or_insert(i));
        }
        let mut edges: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        for (face, t) in triangles.iter().enumerate() {
            if (positions[t[1]] - positions[t[0]]).cross(positions[t[2]] - positions[t[0]]).length() < 1e-12 {
                return Err(AssetError("mesh contains a degenerate triangle".into()));
            }
            for [a, b] in [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]] {
                let (a, b) = (welded[a], welded[b]);
                edges.entry((a.min(b), a.max(b))).or_default().push(face);
            }
        }
        let edges = edges.into_iter().map(|((a, b), faces)| Edge { vertices: [a, b], faces }).collect();
        Ok(Arc::new(Self { positions, triangles, influences, edges, fingerprint: h.finish() }))
    }
    pub fn positions(&self) -> &[Vec3] {
        &self.positions
    }
    pub fn triangles(&self) -> &[[usize; 3]] {
        &self.triangles
    }
    pub fn influences(&self) -> Option<&[Influence]> {
        self.influences.as_deref()
    }
    pub fn edges(&self) -> &[Edge] {
        &self.edges
    }
    pub fn fingerprint(&self) -> Fingerprint {
        self.fingerprint
    }
}

#[derive(Clone, Debug)]
pub struct Material {
    pub fill: Option<[f32; 4]>,
    pub crease: f64,
}
impl Default for Material {
    fn default() -> Self {
        Self { fill: None, crease: 45.0 }
    }
}
#[derive(Clone, Debug)]
pub struct Node {
    pub name: String,
    pub parent: Option<usize>,
    pub transform: Transform,
}
#[derive(Clone, Debug)]
pub struct Skin {
    pub joints: Vec<usize>,
    pub inverse_bind: Vec<Transform>,
}
#[derive(Clone, Debug)]
pub struct Primitive {
    pub name: String,
    pub node: usize,
    pub mesh: Arc<Mesh>,
    pub material: Material,
    pub skin: Option<Skin>,
}
#[derive(Clone, Debug)]
pub struct Asset {
    pub name: String,
    pub nodes: Vec<Node>,
    pub primitives: Vec<Primitive>,
}

pub fn finite(v: Vec3) -> bool {
    v.to_array().iter().all(|x| x.is_finite())
}
