use mavian_core::Vec3;
use mavian_gpu::{Gpu, Layers};
use mavian_rig::{Joint, Model, Part, Rig};
use mavian_scene::{Actor, CameraRig, Shot, Watch};
use std::{path::Path, sync::Arc};
fn compare(gpu: &mut Gpu, shot: &Shot, frames: &[usize]) {
    let tl = shot.timeline();
    let cpu = mavian_cpu::Cpu::new();
    for n in frames {
        let f = shot.frame(&tl, *n);
        let layers = Layers { paint: true, lines: true, ids: false };
        let a = gpu.render(shot, &f, layers);
        let b = cpu.render(shot, &f, layers);
        let difference = a.as_chunks::<4>().0.iter().zip(b.as_chunks::<4>().0).filter(|(p, q)| (0..3).any(|k| p[k].abs_diff(q[k]) > 24)).count();
        assert!(difference <= 20, "frame {n}: {difference} visibly differing pixels");
        assert!(a.as_chunks::<4>().0.iter().filter(|p| p[0] < 80).count() > 100, "mesh outlines must be visible");
    }
}
#[test]
fn articulated_imports_authored_meshes_and_visual_props_match_cpu() {
    let Ok(mut gpu) = Gpu::new(true) else {
        eprintln!("no GPU here, skipping");
        return;
    };
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../shots/assets.py");
    for (_, mut shot) in mavian_py::load_file(&path).unwrap() {
        shot.size = (320, 240);
        compare(&mut gpu, &shot, &[0, 12, 24, 36, 48, 72, 95]);
    }
}
#[test]
fn more_than_64_parts_preserve_overlap_rules_and_unique_actor_prop_ids() {
    let Ok(mut gpu) = Gpu::new(true) else {
        eprintln!("no GPU here, skipping");
        return;
    };
    // A named head overlays part #70. Legacy u64 masks lost this rule and
    // fixed ID ranges aliased the second actor / first prop at this size.
    let mut joints = vec![Joint::root("root")];
    for i in 0..72 {
        joints.push(Joint::new(&format!("piece_{i}"), "root", (((i % 9) as f64 - 4.0) * 0.12, 0.4 + (i / 9) as f64 * 0.12, 0.0)));
    }
    let rig = Rig::new(joints, &[]).unwrap();
    let mut parts = vec![Part::head(&rig, "piece_0", 0.1).unwrap()];
    for i in 1..72 {
        parts.push(Part::ball(&rig, &format!("piece_{i}"), 0.055).unwrap());
    }
    let rest = rig.pose().build().unwrap();
    let mut model = Model::new("many_parts", rig, parts);
    model.add_pose("rest", rest).unwrap();
    model.over.push(("piece_0".into(), "piece_70".into()));
    model.validate().unwrap();
    let mut shot = Shot {
        actors: vec![Actor::new(Arc::new(model.clone())), Actor::new(Arc::new(model)).path((1.5, 0.0))],
        size: (320, 240),
        length: 0.1,
        camera: CameraRig::Watch(Watch::new((1.0, 1.2, 4.5), (0.6, 0.8, 0.0))),
        ..Shot::default()
    };
    shot.props.push(mavian_scene::Prop::new("box", mavian_scene::Shape::Box { sx: 0.2, sy: 0.2, sz: 0.2 }, Vec3::ZERO));
    let f = shot.frame(&shot.timeline(), 0);
    let mesh = mavian_frame::build(&shot, &f);
    assert!(mesh.parts.len() > 145);
    let p = &mesh.parts[1];
    assert_eq!(&mesh.overrides[p.over_start as usize..(p.over_start + p.over_count) as usize], &[71]);
    assert!(mesh.vertices.iter().chain(&mesh.top).any(|v| v.id == 74));
    assert!(mesh.vertices.iter().any(|v| v.id == 147));
    compare(&mut gpu, &shot, &[0]);
}
