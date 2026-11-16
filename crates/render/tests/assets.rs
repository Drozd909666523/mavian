use mavian_assets::{Material, Mesh, Transform};
use mavian_core::{Vec3, v3};
use mavian_rig::{Joint, Model, Part, Rig};
use mavian_scene::{Actor, CameraRig, Shot, Watch};
use std::sync::Arc;
fn model(x: f64) -> Model {
    let rig = Rig::new(vec![Joint::root("root")], &[]).unwrap();
    let rest = rig.pose().build().unwrap();
    let geometry = Mesh::new(vec![Vec3::ZERO, v3(x, 0.0, 0.0), Vec3::UP], vec![[0, 1, 2]], None).unwrap();
    let mut m = Model::new(
        "same_name",
        rig,
        vec![Part::Mesh { name: "panel".into(), joint: 0, geometry, transform: Transform::IDENTITY, material: Material::default(), skin: None }],
    );
    m.add_pose("rest", rest).unwrap();
    m
}
#[test]
fn mesh_source_edits_invalidate_frame_cache_and_export_depth_tested_svg() {
    let mut shot = Shot {
        actors: vec![Actor::new(Arc::new(model(1.0)))],
        size: (96, 96),
        length: 0.1,
        camera: CameraRig::Watch(Watch::new((0.3, 0.6, 3.0), (0.3, 0.5, 0.0))),
        ..Shot::default()
    };
    let f = shot.frame(&shot.timeline(), 0);
    let before = mavian_render::frame_key(&shot, &f);
    let svg = mavian_render::svg(&shot, &f);
    assert!(svg.contains("<path"));
    assert!(!svg.contains("NaN"));
    shot.actors[0].model = Arc::new(model(0.8));
    let after = mavian_render::frame_key(&shot, &f);
    assert_ne!(before, after);
    if let Part::Mesh { material, .. } = &mut Arc::make_mut(&mut shot.actors[0].model).parts[0] {
        material.fill = Some([1.0, 0.0, 0.0, 1.0]);
    }
    assert_ne!(after, mavian_render::frame_key(&shot, &f));
}
