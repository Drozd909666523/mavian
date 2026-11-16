use mavian_core::Vec3;
use mavian_rig::Part;
use std::path::Path;
fn load() -> mavian_scene::Shot {
    mavian_py::load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../shots/assets.py")).unwrap().remove(0).1
}
#[test]
fn code_and_glb_share_rest_geometry_and_animated_world_deformation() {
    let shot = load();
    assert_eq!(shot.actors[0].model.parts.len(), 17);
    assert_eq!(shot.actors[1].model.parts.len(), 17);
    let mut fingerprints = Vec::new();
    for time in [0.0, 0.375, 1.0, 1.625, 2.0, 3.125] {
        let figures: Vec<_> = shot.actors.iter().enumerate().map(|(i, _)| shot.posed(i, time).0).collect();
        let mut pair = Vec::new();
        for (i, a) in shot.actors.iter().enumerate() {
            let fig = &figures[i];
            let rotations = fig.mesh_rotations(&a.model.rig);
            let origin: Vec3 = if i == 0 { (-0.95, 0.0, 0.0).into() } else { (0.95, 0.0, 0.0).into() };
            let mut parts = Vec::new();
            for part in &a.model.parts {
                parts.push(fig.mesh_positions(part, &rotations, a.scale).into_iter().map(|p| p - origin).collect::<Vec<_>>());
            }
            // Imported traversal order groups parts by bone; source part names
            // identify the corresponding primitive independently of node order.
            pair.push(parts);
        }
        for (k, part) in shot.actors[0].model.parts.iter().enumerate() {
            let name = part.name(&shot.actors[0].model.rig);
            let imported =
                shot.actors[1].model.parts.iter().position(|p| p.name(&shot.actors[1].model.rig).starts_with(&format!("{name}#"))).unwrap();
            for (a, b) in pair[0][k].iter().zip(&pair[1][imported]) {
                assert!((*a - *b).length() < 3e-7, "{name} at {time}: {a:?} vs {b:?}");
            }
        }
        let f = shot.frame(&shot.timeline(), (time * 24.0) as usize);
        let m = mavian_frame::build(&shot, &f);
        assert!(!m.vertices.is_empty());
        fingerprints.push((time, figures));
    }
    for (time, expected) in fingerprints.into_iter().rev() {
        for (i, e) in expected.iter().enumerate() {
            assert_eq!(&shot.posed(i, time).0, e);
        }
    }
    let tail = shot.actors[0].model.parts.iter().find(|p| p.name(&shot.actors[0].model.rig) == "flexible_tail").unwrap();
    let Part::Mesh { skin: Some(skin), .. } = tail else { panic!("tail needs a skin") };
    assert_eq!(skin.joints.len(), 2);
    assert_eq!(shot.props[0].visual.as_ref().unwrap().parts.len(), 3);
}
#[test]
fn invalid_authored_skin_returns_a_python_error() {
    let path = std::env::temp_dir().join(format!("mavian-invalid-skin-{}.py", std::process::id()));
    std::fs::write(
        &path,
        r#"from mavian import *
mesh=Mesh([(0,0,0),(1,0,0),(0,1,0)],[(0,1,2)],joints=[(7,0,0,0)]*3,weights=[(1,0,0,0)]*3)
model=Model("bad",[Joint("root")],[MeshPart("skin",mesh,bones=["root"])])
shot=Shot(actors=[Actor(model)])
"#,
    )
    .unwrap();
    let error = mavian_py::load_file(&path).err().expect("invalid palette must fail");
    std::fs::remove_file(path).unwrap();
    assert!(error.contains("outside its bone palette"), "{error}");
}
