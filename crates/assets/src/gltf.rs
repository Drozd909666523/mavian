use crate::*;
use base64::Engine;
use std::path::Path;

/// Import triangle geometry, node rest transforms and four-weight skins.
/// Unsupported appearance/clip features require explicit acknowledgement.
pub fn load_gltf(path: &Path, flat: bool, ignore_animations: bool) -> Result<Asset, AssetError> {
    let source = ::gltf::Gltf::open(path).map_err(|e| AssetError(format!("{}: {e}", path.display())))?;
    if source.animations().len() > 0 && !ignore_animations {
        return Err(AssetError(
            "glTF contains animation clips; clip playback is not implemented, pass ignore_animations=True to import its rig/rest pose explicitly"
                .into(),
        ));
    }
    if source.extensions_required().next().is_some() {
        return Err(AssetError("required glTF extensions are not supported".into()));
    }
    let mut buffers = Vec::new();
    for b in source.buffers() {
        let data = match b.source() {
            ::gltf::buffer::Source::Bin => source.blob.clone().ok_or_else(|| AssetError("missing GLB binary chunk".into()))?,
            ::gltf::buffer::Source::Uri(uri) if uri.starts_with("data:") => {
                let (header, data) = uri.split_once(',').ok_or_else(|| AssetError("invalid glTF buffer data URI".into()))?;
                if !header.ends_with(";base64") {
                    return Err(AssetError("only base64 glTF buffer data URIs are supported".into()));
                }
                base64::engine::general_purpose::STANDARD.decode(data).map_err(|e| AssetError(format!("invalid glTF base64 buffer: {e}")))?
            }
            ::gltf::buffer::Source::Uri(uri) => {
                if uri.contains(':') || Path::new(uri).is_absolute() {
                    return Err(AssetError("glTF buffer URI must be a relative local path".into()));
                }
                let mut bytes = Vec::new();
                let mut chars = uri.bytes();
                while let Some(c) = chars.next() {
                    if c == b'%' {
                        let pair = [
                            chars.next().ok_or_else(|| AssetError("invalid URI escape".into()))?,
                            chars.next().ok_or_else(|| AssetError("invalid URI escape".into()))?,
                        ];
                        let text = std::str::from_utf8(&pair).map_err(|_| AssetError("invalid URI escape".into()))?;
                        bytes.push(u8::from_str_radix(text, 16).map_err(|_| AssetError("invalid URI escape".into()))?);
                    } else {
                        bytes.push(c);
                    }
                }
                let relative = String::from_utf8(bytes).map_err(|_| AssetError("buffer URI must be UTF-8".into()))?;
                if relative.contains(':') || Path::new(&relative).is_absolute() {
                    return Err(AssetError("glTF buffer URI must be a relative local path".into()));
                }
                std::fs::read(path.parent().unwrap_or(Path::new(".")).join(relative)).map_err(|e| AssetError(format!("glTF buffer: {e}")))?
            }
        };
        if data.len() < b.length() {
            return Err(AssetError("glTF buffer is shorter than its declared byteLength".into()));
        }
        buffers.push(data);
    }
    // Validate accessor ranges before the library's typed readers index buffers.
    for view in source.views() {
        if view.offset().checked_add(view.length()).is_none_or(|n| n > view.buffer().length() || n > buffers[view.buffer().index()].len()) {
            return Err(AssetError("glTF buffer view exceeds its buffer".into()));
        }
    }
    for a in source.accessors() {
        if a.sparse().is_some() {
            return Err(AssetError("sparse glTF accessors are not supported; export dense attributes".into()));
        }
        if let Some(v) = a.view() {
            let stride = v.stride().unwrap_or(a.size());
            if stride < a.size() {
                return Err(AssetError("glTF accessor stride is smaller than its element".into()));
            }
            let n = a.count().saturating_sub(1).checked_mul(stride).and_then(|n| n.checked_add(a.offset())).and_then(|n| n.checked_add(a.size()));
            if n.is_none_or(|n| n > v.length()) {
                return Err(AssetError("glTF accessor exceeds its buffer view".into()));
            }
        }
    }
    let scene = source.default_scene().or_else(|| source.scenes().next()).ok_or_else(|| AssetError("glTF has no scene".into()))?;
    let mut nodes = Vec::new();
    let mut map = BTreeMap::new();
    let mut originals = Vec::new();
    fn visit<'a>(
        node: ::gltf::Node<'a>,
        parent: Option<usize>,
        nodes: &mut Vec<Node>,
        map: &mut BTreeMap<usize, usize>,
        originals: &mut Vec<::gltf::Node<'a>>,
    ) -> Result<(), AssetError> {
        if map.contains_key(&node.index()) {
            return Err(AssetError("glTF scene contains a cycle or a multiply-parented node".into()));
        }
        let index = nodes.len();
        map.insert(node.index(), index);
        let name = format!("{}#{}", node.name().unwrap_or("node"), node.index());
        nodes.push(Node { name, parent, transform: Transform::matrix(node.transform().matrix())? });
        originals.push(node.clone());
        for child in node.children() {
            visit(child, Some(index), nodes, map, originals)?;
        }
        Ok(())
    }
    for root in scene.nodes() {
        visit(root, None, &mut nodes, &mut map, &mut originals)?;
    }
    let mut primitives = Vec::new();
    let mut geometry_cache = BTreeMap::<(usize, usize), std::sync::Arc<Mesh>>::new();
    for node in originals {
        let Some(m) = node.mesh() else { continue };
        for primitive in m.primitives() {
            if primitive.mode() != ::gltf::mesh::Mode::Triangles {
                return Err(AssetError("glTF currently requires TRIANGLES primitives".into()));
            }
            if primitive.morph_targets().next().is_some() {
                return Err(AssetError("glTF morph targets are not supported".into()));
            }
            let pbr = primitive.material().pbr_metallic_roughness();
            if !flat
                && (pbr.base_color_texture().is_some()
                    || pbr.metallic_roughness_texture().is_some()
                    || primitive.material().normal_texture().is_some()
                    || primitive.material().occlusion_texture().is_some()
                    || primitive.material().emissive_texture().is_some()
                    || primitive.material().alpha_mode() != ::gltf::material::AlphaMode::Opaque
                    || primitive.attributes().any(|(semantic, _)| matches!(semantic, ::gltf::Semantic::Colors(_))))
            {
                return Err(AssetError(
                    "textured, transparent or vertex-colored glTF needs flat=True; this renderer uses opaque flat material factors".into(),
                ));
            }
            use ::gltf::accessor::{DataType as D, Dimensions as T};
            for (semantic, a) in primitive.attributes() {
                let valid = match semantic {
                    ::gltf::Semantic::Positions => a.data_type() == D::F32 && a.dimensions() == T::Vec3 && !a.normalized(),
                    ::gltf::Semantic::Joints(0) => matches!(a.data_type(), D::U8 | D::U16) && a.dimensions() == T::Vec4 && !a.normalized(),
                    ::gltf::Semantic::Weights(0) => {
                        a.dimensions() == T::Vec4
                            && ((a.data_type() == D::F32 && !a.normalized()) || (matches!(a.data_type(), D::U8 | D::U16) && a.normalized()))
                    }
                    ::gltf::Semantic::Joints(_) | ::gltf::Semantic::Weights(_) => {
                        return Err(AssetError("glTF supports at most four skin influences per vertex".into()));
                    }
                    _ => continue,
                };
                if !valid || a.view().is_none() || a.count() == 0 {
                    return Err(AssetError(format!("unsupported glTF {semantic:?} accessor layout")));
                }
            }
            if let Some(a) = primitive.indices()
                && (!matches!(a.data_type(), D::U8 | D::U16 | D::U32) || a.dimensions() != T::Scalar || a.normalized() || a.view().is_none())
            {
                return Err(AssetError("unsupported glTF index accessor layout".into()));
            }
            let key = (m.index(), primitive.index());
            let mesh = if let Some(cached) = geometry_cache.get(&key) {
                std::sync::Arc::clone(cached)
            } else {
                let reader = primitive.reader(|b| Some(buffers[b.index()].as_slice()));
                let positions = reader
                    .read_positions()
                    .ok_or_else(|| AssetError("glTF primitive has no readable POSITION".into()))?
                    .map(|v| Vec3 { x: v[0] as f64, y: v[1] as f64, z: v[2] as f64 })
                    .collect::<Vec<_>>();
                let indices = reader
                    .read_indices()
                    .map(|i| i.into_u32().map(|n| n as usize).collect::<Vec<_>>())
                    .unwrap_or_else(|| (0..positions.len()).collect());
                if indices.len() % 3 != 0 {
                    return Err(AssetError("glTF triangle index count is not divisible by three".into()));
                }
                let triangles = indices.as_chunks::<3>().0.to_vec();
                let influences = match (reader.read_joints(0), reader.read_weights(0)) {
                    (Some(j), Some(w)) => {
                        let j = j.into_u16().collect::<Vec<_>>();
                        let w = w.into_f32().collect::<Vec<_>>();
                        if j.len() != positions.len() || w.len() != positions.len() {
                            return Err(AssetError("glTF skin attribute counts differ from POSITION".into()));
                        }
                        Some(j.into_iter().zip(w).map(|(j, w)| Influence { joints: j.map(|n| n as usize), weights: w.map(|n| n as f64) }).collect())
                    }
                    (None, None) => None,
                    _ => return Err(AssetError("glTF needs both JOINTS_0 and WEIGHTS_0".into())),
                };
                let mesh = Mesh::new(positions, triangles, influences)?;
                geometry_cache.insert(key, std::sync::Arc::clone(&mesh));
                mesh
            };
            let skin = if let Some(s) = node.skin() {
                let joints = s
                    .joints()
                    .map(|j| map.get(&j.index()).copied().ok_or_else(|| AssetError("skin joint is outside the selected glTF scene".into())))
                    .collect::<Result<Vec<_>, _>>()?;
                if let Some(a) = s.inverse_bind_matrices()
                    && (a.data_type() != D::F32 || a.dimensions() != T::Mat4 || a.normalized() || a.view().is_none() || a.count() != joints.len())
                {
                    return Err(AssetError("unsupported glTF inverse bind accessor layout".into()));
                }
                let inverse_bind = s
                    .reader(|b| Some(buffers[b.index()].as_slice()))
                    .read_inverse_bind_matrices()
                    .map(|m| m.map(Transform::matrix).collect::<Result<Vec<_>, _>>())
                    .transpose()?
                    .unwrap_or_else(|| vec![Transform::IDENTITY; joints.len()]);
                if inverse_bind.len() != joints.len() || mesh.influences().is_none() {
                    return Err(AssetError("glTF skin needs matching joints, inverse bind matrices and vertex weights".into()));
                }
                if mesh.influences().unwrap().iter().any(|v| v.joints.iter().zip(v.weights).any(|(j, w)| w > 0.0 && *j >= joints.len())) {
                    return Err(AssetError("glTF skin influence is outside its joint palette".into()));
                }
                Some(Skin { joints, inverse_bind })
            } else {
                if mesh.influences().is_some() {
                    return Err(AssetError("weighted glTF mesh has no skin".into()));
                }
                None
            };
            let rgb = pbr.base_color_factor();
            // glTF factors are linear; Mavian's flat palette is display sRGB.
            let fill = std::array::from_fn(|i| {
                if i == 3 {
                    1.0
                } else {
                    let x = rgb[i] as f64;
                    if x <= 0.0031308 { (12.92 * x) as f32 } else { (1.055 * mavian_core::m::pow(x, 1.0 / 2.4) - 0.055) as f32 }
                }
            });
            primitives.push(Primitive {
                name: format!("{}:{}", nodes[map[&node.index()]].name, primitive.index()),
                node: map[&node.index()],
                mesh,
                material: Material { fill: Some(fill), ..Material::default() },
                skin,
            });
        }
    }
    if primitives.is_empty() {
        return Err(AssetError("glTF scene has no triangle meshes".into()));
    }
    Ok(Asset { name: path.file_stem().and_then(|s| s.to_str()).unwrap_or("asset").into(), nodes, primitives })
}
