use mavian_core::Vec3;
use mavian_rig::{DrawKind, Part, PathCommand, VectorPath};
use mavian_scene::{Art, Shot};
use std::{collections::BTreeMap, path::Path, sync::Arc};
fn shots() -> Vec<(String, Shot)> {
    mavian_py::load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../shots/vector.py")).unwrap()
}
#[test]
fn drawing_changes_neither_final_contact_poses_nor_acquisition_and_placement() {
    let mut shot = shots().remove(0).1;
    assert!(shot.grab_reports.iter().all(|r| r.status == mavian_scene::GrabStatus::Attached));
    assert!(shot.placement_reports.iter().all(|r| r.status == mavian_scene::PlacementStatus::Placed));
    let expected: Vec<_> = (0..=180)
        .map(|i| {
            let w = i as f64 / 60.0;
            (shot.posed(0, w).0, (0..shot.props.len()).map(|p| shot.prop_rest(p, w)).collect::<Vec<_>>())
        })
        .collect();
    let mut model = (*shot.actors[0].model).clone();
    model.drawing = None;
    shot.actors[0].model = Arc::new(model);
    shot.actors[0].art = Art::default();
    shot.compile().unwrap();
    for (i, (fig, props)) in expected.iter().enumerate().rev() {
        let w = i as f64 / 60.0;
        assert_eq!(&shot.posed(0, w).0, fig);
        for (p, value) in props.iter().enumerate() {
            assert_eq!(&shot.prop_rest(p, w), value);
        }
    }
}
#[test]
fn held_drawing_time_holds_forms_and_switches_and_reverse_frames_are_repeatable() {
    let mut shot = shots().into_iter().find(|(n, _)| n.ends_with("poses")).unwrap().1;
    shot.size = (240, 180);
    let tl = shot.timeline();
    let a = shot.frame(&tl, 24);
    let b = shot.frame(&tl, 25);
    assert_eq!(a.w, b.w);
    assert_eq!(shot.actors[0].art.forms_at(a.w), shot.actors[0].art.forms_at(b.w));
    let positions = |n| mavian_frame::build(&shot, &shot.frame(&tl, n)).vertices.into_iter().map(|v| v.pos).collect::<Vec<_>>();
    assert_eq!(positions(24), positions(25));
    let first = positions(24);
    let _ = positions(60);
    assert_eq!(first, positions(24));
}
#[test]
fn pure_xy_character_renders_without_native_parts_or_meshes() {
    let shot = shots().into_iter().find(|(n, _)| n.ends_with("flat")).unwrap().1;
    assert!(shot.actors[0].model.parts.is_empty());
    assert!(shot.actors[0].model.rig.joints().iter().all(|j| j.offset.z == 0.0));
    let f = shot.frame(&shot.timeline(), 18);
    let mesh = mavian_frame::build(&shot, &f);
    assert!(mesh.vertices.len() > 30);
    assert!(mesh.curves.len() >= 2);
    assert!(mesh.vertices.iter().all(|v| v.pos.iter().all(|c| c.is_finite())));
}
#[test]
fn actual_render_vertices_keep_the_authored_hand_anchor_after_replacement() {
    let mut shot = shots().remove(0).1;
    shot.style.boil = 0.0;
    let model = Arc::make_mut(&mut shot.actors[0].model);
    let rig = Arc::clone(&model.rig);
    let hand = rig.joint("hand_r").unwrap();
    let path =
        VectorPath::new(vec![PathCommand::Move((0.0, 0.0)), PathCommand::Line((0.04, 0.0)), PathCommand::Line((0.0, 0.04)), PathCommand::Close])
            .unwrap();
    let mut parts = model.drawing.as_ref().unwrap().parts().to_vec();
    let index = parts.iter().position(|p| p.name == "hand_r").unwrap();
    if let DrawKind::Contour { path: p, variants, .. } = &mut parts[index].kind {
        *p = path.clone();
        *variants = BTreeMap::from([("grip".into(), path)]);
    }
    model.drawing = Some(mavian_rig::Drawing::new(parts, Vec::new(), &rig).unwrap());
    for n in [0, 23, 24, 35, 57, 58, 59, 71] {
        let f = shot.frame(&shot.timeline(), n);
        let target = f.cam.project(f.figures[0].joints[hand]).unwrap();
        let mesh = mavian_frame::build(&shot, &f);
        let distance = mesh
            .vertices
            .iter()
            .filter(|v| v.id == index as u32 + 1)
            .filter_map(|v| f.cam.project(Vec3 { x: v.pos[0] as f64, y: v.pos[1] as f64, z: v.pos[2] as f64 }))
            .map(|p| mavian_core::m::hypot(p.x - target.x, p.y - target.y))
            .fold(f64::INFINITY, f64::min);
        assert!(distance < 0.001, "frame {n}: visible anchor moved {distance}px");
    }
    assert!(shot.actors[0].model.parts.iter().all(|p| !matches!(p, Part::Mesh { .. })));
}
#[test]
fn xy_support_metadata_and_bad_drawing_controls_are_checked_at_authoring() {
    let file = std::env::temp_dir().join(format!("mavian-vector-api-{}.py", std::process::id()));
    let source = r#"from mavian import *
p=Path.polygon([(0,0),(.1,0),(0,.1)])
d=Drawing([Contour("body","root",p)])
m=Model("xy",[Joint("root"),Joint("foot","root",offset=(0,-1)),Joint("toe","foot",offset=(.1,0))],drawing=d,feet=[("l","foot","toe",.1)])
a=Actor(m,poses=keys({0:key("rest",plant="l")}))
shot=Shot(actors=[a])
"#;
    std::fs::write(&file, source).unwrap();
    let shot = mavian_py::load_file(&file).unwrap().remove(0).1;
    assert!(shot.actors[0].model.rig.foot(mavian_rig::Side::L).is_some());
    let bad = source.replace(r#"a=Actor(m,poses=keys({0:key("rest",plant="l")}))"#, "a=Actor(m,forms={'unknown':.5})");
    std::fs::write(&file, bad).unwrap();
    let err = mavian_py::load_file(&file).err().unwrap();
    assert!(err.contains("unknown drawing morph channel"), "{err}");
    std::fs::remove_file(file).unwrap();
}
#[test]
fn joined_shoulders_remove_interior_curves_without_moving_fill_or_rig() {
    let mut shot = shots().into_iter().find(|(n, _)| n.ends_with("poses")).unwrap().1;
    let tl = shot.timeline();
    let f = shot.frame(&tl, 24);
    let joined = mavian_frame::build(&shot, &f);
    let model = Arc::make_mut(&mut shot.actors[0].model);
    let mut parts = model.drawing.as_ref().unwrap().parts().to_vec();
    for p in &mut parts {
        p.style.root = None;
    }
    model.drawing = Some(mavian_rig::Drawing::new(parts, model.drawing.as_ref().unwrap().over().to_vec(), &model.rig).unwrap());
    let separate = mavian_frame::build(&shot, &f);
    let positions = |m: &mavian_frame::FrameMesh| m.vertices.iter().chain(&m.top).map(|v| (v.id, v.pos)).collect::<Vec<_>>();
    assert_eq!(positions(&joined), positions(&separate));
    assert!(joined.curves.iter().map(|c| c.points.len()).sum::<usize>() < separate.curves.iter().map(|c| c.points.len()).sum::<usize>());
}
#[test]
fn back_view_hides_facial_features_and_head_pose_selects_its_own_view() {
    let mut shot = shots().into_iter().find(|(n, _)| n.ends_with("turn")).unwrap().1;
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let eye = drawing.part("eye_l").unwrap() as u32 + 1;
    let count = |shot: &Shot, n| {
        let m = mavian_frame::build(shot, &shot.frame(&shot.timeline(), n));
        m.vertices.iter().chain(&m.top).filter(|v| v.id == eye).count()
    };
    assert!(count(&shot, 0) > 0);
    assert_eq!(count(&shot, 96), 0);
    shot.actors[0].facing = 0.0.into();
    let model = Arc::make_mut(&mut shot.actors[0].model);
    let pose = model.rig.pose().base(model.pose("stand").unwrap()).set("head", (0, 0, 180)).build().unwrap();
    model.add_pose("back_head", pose).unwrap();
    shot.actors[0].poses = mavian_scene::Poses::Fixed("back_head".into());
    shot.actors[0].forget();
    assert_eq!(count(&shot, 0), 0);
}
