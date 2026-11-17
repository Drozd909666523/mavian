use crate::{Figure, Joint, Model, ModelError, Part, Rig};
use mavian_assets::{Asset, Transform};
use mavian_core::{Mat3, Vec3};

fn swing(from: Vec3, to: Vec3) -> Mat3 {
    let (a, b) = (from.norm(), to.norm());
    let c = a.dot(b).clamp(-1.0, 1.0);
    if a.length() < 1e-10 || b.length() < 1e-10 || c > 1.0 - 1e-12 {
        return Mat3::IDENT;
    }
    let v = a.cross(b);
    if c < -1.0 + 1e-10 {
        let axis = a.cross(if a.x.abs() < 0.8 { Vec3 { x: 1.0, y: 0.0, z: 0.0 } } else { Vec3::UP }).norm();
        return Mat3(std::array::from_fn(|i| {
            std::array::from_fn(|j| 2.0 * axis.to_array()[i] * axis.to_array()[j] - if i == j { 1.0 } else { 0.0 })
        }));
    }
    let map = |p: Vec3| p + v.cross(p) + v.cross(v.cross(p)) * (1.0 / (1.0 + c));
    let cols = [map(Vec3 { x: 1.0, y: 0.0, z: 0.0 }), map(Vec3::UP), map(Vec3 { x: 0.0, y: 0.0, z: 1.0 })];
    Mat3(std::array::from_fn(|i| std::array::from_fn(|j| cols[j].to_array()[i])))
}

impl Model {
    /// Import a selected glTF scene into a general hierarchy. Imported rest
    /// bases are retained; authored pose angles are additive in that frame.
    pub fn from_asset(asset: Asset) -> Result<Self, ModelError> {
        let root_name = "__asset_root";
        let mut joints = vec![Joint::root(root_name)];
        for (index, n) in asset.nodes.iter().enumerate() {
            n.transform.validate().map_err(|e| ModelError(e.0))?;
            if n.parent.is_some_and(|p| p >= index) {
                return Err(ModelError("asset parents must precede their children".into()));
            }
            let parent = n.parent.map_or(root_name, |i| asset.nodes[i].name.as_str());
            let mut j = Joint::new(&n.name, parent, n.transform.translation.to_array().into());
            let mut scales = [0.0;3];
            for (k, s) in scales.iter_mut().enumerate() {
                *s = n.transform.linear.col(k).length();
            }
            let determinant = n.transform.linear.col(0).dot(n.transform.linear.col(1).cross(n.transform.linear.col(2)));
            if determinant < 0.0 {
                scales[0] = -scales[0];
            }
            let basis = Mat3(std::array::from_fn(|r| std::array::from_fn(|c| n.transform.linear.0[r][c] / scales[c])));
            if (0..3).any(|a| (a + 1..3).any(|b| basis.col(a).dot(basis.col(b)).abs() > 1e-5)) {
                return Err(ModelError("sheared glTF nodes are not supported".into()));
            }
            j.basis = basis;
            j.stretch = Vec3 { x: scales[0], y: scales[1], z: scales[2] };
            joints.push(j);
        }
        let rig = Rig::new(joints, &[])?;
        let mut parts = Vec::new();
        for p in asset.primitives {
            if p.node >= asset.nodes.len() {
                return Err(ModelError("asset primitive node is out of range".into()));
            }
            if p.skin.as_ref().is_some_and(|s| s.joints.iter().any(|j| *j >= asset.nodes.len())) {
                return Err(ModelError("asset skin joint is out of range".into()));
            }
            let skin = p.skin.map(|mut s| {
                for j in &mut s.joints {
                    *j += 1;
                }
                s
            });
            parts.push(Part::Mesh { name: p.name, joint: p.node + 1, geometry: p.mesh, transform: Transform::IDENTITY, material: p.material, skin });
        }
        let mut model = Model::new(&asset.name, rig, parts);
        let rest = model.rig.pose().build()?;
        model.add_pose("rest", rest)?;
        model.validate()?;
        Ok(model)
    }

    pub fn validate(&self) -> Result<(), ModelError> {
        let n = self.rig.len();
        if n == 0 || self.root >= n {
            return Err(ModelError("model needs a valid root joint".into()));
        }
        self.pose(&self.rest)?;
        if let Some(drawing)=&self.drawing {drawing.validate(&self.rig)?;}
        let mut names = std::collections::BTreeSet::new();
        for part in &self.parts {
            if !names.insert(part.name(&self.rig)) {
                return Err(ModelError("model part names must be unique".into()));
            }
            if let Part::Mesh { joint, geometry, transform, skin, material, .. } = part {
                if *joint >= n {
                    return Err(ModelError("mesh attachment joint is out of range".into()));
                }
                transform.validate().map_err(|e| ModelError(e.0))?;
                if !material.crease.is_finite()
                    || !(0.0..=180.0).contains(&material.crease)
                    || material.fill.is_some_and(|v| v[3] != 1.0 || v.iter().any(|c| !c.is_finite() || !(0.0..=1.0).contains(c)))
                {
                    return Err(ModelError("mesh material needs opaque finite colors in [0,1] and crease angle in [0,180]".into()));
                }
                match (skin, geometry.influences()) {
                    (Some(s), Some(v)) => {
                        if s.joints.is_empty() || s.joints.len() != s.inverse_bind.len() || s.joints.iter().any(|j| *j >= n) {
                            return Err(ModelError("invalid mesh skin palette".into()));
                        }
                        for m in &s.inverse_bind {
                            m.validate().map_err(|e| ModelError(e.0))?;
                        }
                        if v.iter().any(|v| v.joints.iter().zip(v.weights).any(|(j, w)| w > 0.0 && *j >= s.joints.len())) {
                            return Err(ModelError("mesh skin influence is outside its bone palette".into()));
                        }
                    }
                    (None, None) => {}
                    _ => return Err(ModelError("mesh weights and a skin palette must be provided together".into())),
                }
            }
        }
        for (a, b) in &self.over {
            if self.part(a).is_none() || self.part(b).is_none() {
                return Err(ModelError("overlap rule references an unknown part".into()));
            }
        }
        Ok(())
    }
}

impl Figure {
    /// Reconcile authored orientations with final IK joint positions, keeping
    /// authored twist. A rigid/weighted mesh follows the same final skeleton.
    pub fn mesh_rotations(&self, rig: &Rig) -> Vec<Mat3> {
        let mut corrections = vec![Mat3::IDENT; rig.len()];
        let mut children = vec![None; rig.len()];
        for child in 0..rig.len() {
            if rig.joints()[child].offset.length() > 1e-10
                && let Some(parent) = rig.parent(child)
                && children[parent].is_none()
            {
                children[parent] = Some(child);
            }
        }
        for j in 0..rig.len() {
            if let Some(child) = children[j] {
                corrections[j] = swing(self.deformation * self.rots[j] * rig.joints()[child].offset, self.joints[child] - self.joints[j]);
            } else if let Some(parent) = rig.parent(j) {
                corrections[j] = corrections[parent];
            }
        }
        self.rots.iter().zip(corrections).map(|(r, c)| c * self.deformation * *r).collect()
    }

    pub fn mesh_positions(&self, part: &Part, rotations: &[Mat3], scale: f64) -> Vec<Vec3> {
        let Part::Mesh { joint, geometry, transform, skin, .. } = part else { return Vec::new() };
        if let Some(s) = skin {
            geometry
                .positions()
                .iter()
                .zip(geometry.influences().expect("validated skin"))
                .map(|(p, v)| {
                    let mut out = Vec3::ZERO;
                    for k in 0..4 {
                        if v.weights[k] == 0.0 {
                            continue;
                        }
                        let slot = v.joints[k];
                        let bone = s.joints[slot];
                        let local = s.inverse_bind[slot].point(transform.point(*p)) * scale;
                        out = out + (self.joints[bone] + rotations[bone] * local) * v.weights[k];
                    }
                    out
                })
                .collect()
        } else {
            geometry.positions().iter().map(|p| self.joints[*joint] + rotations[*joint] * (transform.point(*p) * scale)).collect()
        }
    }
}
