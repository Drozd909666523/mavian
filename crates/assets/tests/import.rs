use base64::Engine;
use mavian_assets::{Influence, Mesh, Transform, load_gltf};
use mavian_core::{Mat3, Vec3, v3};
use serde_json::{Value, json};
use std::{
    path::PathBuf,
    sync::atomic::{AtomicUsize, Ordering},
};

struct File(PathBuf);
impl Drop for File {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}
fn file(data: &[u8], extension: &str) -> File {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let path = std::env::temp_dir().join(format!("mavian-asset-{}-{}.{}", std::process::id(), NEXT.fetch_add(1, Ordering::Relaxed), extension));
    std::fs::write(&path, data).unwrap();
    File(path)
}
fn doc() -> Value {
    let bytes: Vec<_> = [0.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0].into_iter().flat_map(f32::to_le_bytes).collect();
    let uri = format!("data:application/octet-stream;base64,{}", base64::engine::general_purpose::STANDARD.encode(bytes));
    json!({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],"nodes":[{"name":"panel","mesh":0}],
        "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],"buffers":[{"byteLength":36,"uri":uri}],
        "bufferViews":[{"buffer":0,"byteLength":36}],"accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[1,1,0]}]})
}
fn load(v: Value, flat: bool) -> Result<mavian_assets::Asset, mavian_assets::AssetError> {
    let f = file(v.to_string().as_bytes(), "gltf");
    load_gltf(&f.0, flat, false)
}
#[test]
fn affine_inverse_includes_translation_nonuniform_scale_and_reflection() {
    let t = Transform { linear: Mat3::rot_y(38.0) * Mat3([[-2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 0.5]]), translation: v3(4.0, -1.0, 2.0) };
    let p = v3(0.2, 3.0, -0.5);
    assert!((t.inverse().unwrap().point(t.point(p)) - p).length() < 1e-12);
}
#[test]
fn mesh_validates_indices_positions_weights_and_normalizes() {
    let p = vec![Vec3::ZERO, v3(1.0, 0.0, 0.0), Vec3::UP];
    assert!(Mesh::new(p.clone(), vec![[0, 1, 3]], None).is_err());
    assert!(Mesh::new(p.clone(), vec![[0, 1, 1]], None).is_err());
    let bad = Influence { joints: [0; 4], weights: [0.0; 4] };
    assert!(Mesh::new(p.clone(), vec![[0, 1, 2]], Some(vec![bad; 3])).is_err());
    let good = Influence { weights: [2.0, 2.0, 0.0, 0.0], ..bad };
    let mesh = Mesh::new(p, vec![[0, 1, 2]], Some(vec![good; 3])).unwrap();
    assert_eq!(mesh.influences().unwrap()[0].weights, [0.5, 0.5, 0.0, 0.0]);
}
#[test]
fn topology_welds_uv_splits_but_keeps_different_bone_influences() {
    let p = vec![Vec3::ZERO, v3(1.0, 0.0, 0.0), Vec3::UP, Vec3::ZERO, Vec3::UP, v3(-1.0, 0.0, 0.0)];
    let triangles = vec![[0, 1, 2], [3, 4, 5]];
    let plain = Mesh::new(p.clone(), triangles.clone(), None).unwrap();
    assert_eq!(plain.edges().len(), 5);
    let mut influences = vec![Influence { joints: [0; 4], weights: [1.0, 0.0, 0.0, 0.0] }; 6];
    for v in &mut influences[3..] {
        v.joints = [1; 4];
    }
    let skin = Mesh::new(p, triangles, Some(influences)).unwrap();
    assert_eq!(skin.edges().len(), 6);
    assert_ne!(plain.fingerprint(), skin.fingerprint());
}
#[test]
fn gltf_reads_nonindexed_base64_and_external_buffers() {
    let mut instanced = doc();
    instanced["nodes"].as_array_mut().unwrap().push(json!({"name":"copy","mesh":0,"translation":[2,0,0]}));
    instanced["scenes"][0]["nodes"] = json!([0, 1]);
    let instances = load(instanced, false).unwrap();
    assert!(std::sync::Arc::ptr_eq(&instances.primitives[0].mesh, &instances.primitives[1].mesh));
    let asset = load(doc(), false).unwrap();
    assert_eq!(asset.primitives[0].mesh.triangles(), &[[0, 1, 2]]);
    let bytes: Vec<_> = [0.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0].into_iter().flat_map(f32::to_le_bytes).collect();
    let bin = file(&bytes, "bin");
    let mut d = doc();
    d["buffers"][0]["uri"] = bin.0.file_name().unwrap().to_str().unwrap().into();
    assert_eq!(load(d, false).unwrap().primitives[0].mesh.fingerprint(), asset.primitives[0].mesh.fingerprint());
}
#[test]
fn imported_appearance_requires_explicit_flat_conversion() {
    let mut d = doc();
    d["materials"] = json!([{"alphaMode":"BLEND","pbrMetallicRoughness":{"baseColorFactor":[0.25,0.5,0.75,0.3]}}]);
    d["meshes"][0]["primitives"][0]["material"] = 0.into();
    assert!(load(d.clone(), false).unwrap_err().0.contains("flat=True"));
    let color = load(d, true).unwrap().primitives[0].material.fill.unwrap();
    assert!((color[0] - 0.5370987).abs() < 1e-6);
    assert_eq!(color[3], 1.0);
}
#[test]
fn bad_ranges_sparse_and_encoded_absolute_paths_return_errors() {
    let mut invalid = doc();
    invalid["accessors"][0]["type"] = "VEC2".into();
    assert!(load(invalid, false).is_err());
    let mut invalid = doc();
    invalid["meshes"][0]["primitives"][0]["indices"] = 0.into();
    assert!(load(invalid, false).is_err());
    let mut d = doc();
    d["accessors"][0]["count"] = 4.into();
    assert!(load(d, false).unwrap_err().0.contains("accessor"));
    let mut d = doc();
    d["accessors"][0]["sparse"] = json!({"count":1,"indices":{"bufferView":0,"componentType":5121},"values":{"bufferView":0}});
    assert!(load(d, false).unwrap_err().0.contains("sparse"));
    let mut d = doc();
    d["buffers"][0]["uri"] = "%2Fetc%2Fpasswd".into();
    assert!(load(d, false).unwrap_err().0.contains("relative"));
}
#[test]
fn original_glb_contains_hierarchy_materials_and_a_two_bone_skin() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets/mechanical_bird.glb");
    let asset = load_gltf(&path, false, false).unwrap();
    assert_eq!(asset.primitives.len(), 17);
    let tail = asset.primitives.iter().find(|p| p.skin.is_some()).unwrap();
    let skin = tail.skin.as_ref().unwrap();
    assert_eq!(skin.joints.len(), 2);
    assert_eq!(tail.mesh.positions().len(), 74);
    assert!(tail.mesh.influences().unwrap().iter().any(|v| v.weights[0] > 0.0 && v.weights[1] > 0.0));
    let index = skin.joints[1];
    let parent = asset.nodes[index].parent.unwrap();
    assert_eq!(asset.nodes[parent].name, "tail#3");
    assert!((skin.inverse_bind[1].translation.z - 0.79).abs() < 1e-6);
}
#[test]
fn animation_clips_require_explicit_rest_pose_import() {
    let mut d = doc();
    d["accessors"].as_array_mut().unwrap().push(json!({"bufferView":0,"componentType":5126,"count":3,"type":"SCALAR","min":[0],"max":[1]}));
    d["animations"] = json!([{"samplers":[{"input":1,"output":0}],"channels":[{"sampler":0,"target":{"node":0,"path":"translation"}}]}]);
    let f = file(d.to_string().as_bytes(), "gltf");
    assert!(load_gltf(&f.0, false, false).unwrap_err().0.contains("ignore_animations"));
    assert!(load_gltf(&f.0, false, true).is_ok());
}
