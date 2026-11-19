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
#[test]
fn vector_controls_invalidate_cache_and_svg_uses_projected_contours() {
    use mavian_rig::{DrawKind,DrawPart,DrawStyle,Drawing,Key,PathCommand as C,VectorPath};
    use std::collections::BTreeMap;
    let mut m=model(1.0);m.parts.clear();
    let path=VectorPath::new(vec![C::Move((0.0,0.0)),C::Line((0.5,0.0)),C::Line((0.0,0.5)),C::Close]).unwrap();
    let target=VectorPath::new(vec![C::Move((0.0,0.0)),C::Line((0.7,0.0)),C::Line((0.0,0.5)),C::Close]).unwrap();
    m.drawing=Some(Drawing::new(vec![DrawPart{name:"outline".into(),kind:DrawKind::Contour{bind:vec![0],view:0,keys:vec![Key::new(0.0,0.0,Some(path.clone()))],morphs:BTreeMap::from([("wide".into(),target)]),variants:BTreeMap::from([("other".into(),vec![Key::new(0.0,0.0,Some(path))])]),anchor:None},style:DrawStyle::default()}],Vec::new(),&m.rig).unwrap());
    let mut shot=Shot{actors:vec![Actor::new(Arc::new(m))],size:(96,96),length:0.1,camera:CameraRig::Watch(Watch::new((0.3,0.6,3.0),(0.3,0.5,0.0))),..Shot::default()};
    let f=shot.frame(&shot.timeline(),0);let base=mavian_render::frame_key(&shot,&f);
    shot.actors[0].art.forms.insert("wide".into(),1.0.into());let wide=mavian_render::frame_key(&shot,&f);assert_ne!(base,wide);
    shot.actors[0].art.drawings.insert("outline".into(),vec![(0.0,"other".into())]);assert_ne!(wide,mavian_render::frame_key(&shot,&f));
    let svg=mavian_render::svg(&shot,&f);assert!(svg.contains("<path"));assert!(!svg.contains("NaN"));
}
