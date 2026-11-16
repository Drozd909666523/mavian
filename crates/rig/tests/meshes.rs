use mavian_assets::{Asset, Influence, Material, Mesh, Node, Primitive, Skin, Transform};
use mavian_core::{Mat3, Vec3, v3};
use mavian_rig::{Joint, Model, Part, Rig};
fn geometry() -> std::sync::Arc<Mesh> {
    Mesh::new(vec![Vec3::ZERO, v3(0.1, 0.0, 0.0), Vec3::UP], vec![[0, 1, 2]], None).unwrap()
}
#[test]
fn imported_rotation_is_between_rest_orientation_and_local_scale() {
    let asset = Asset {
        name: "scaled".into(),
        nodes: vec![Node {
            name: "root".into(),
            parent: None,
            transform: Transform {
                linear: Mat3::rot_z(30.0) * Mat3([[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 0.5]]),
                translation: v3(1.0, 2.0, 3.0),
            },
        }],
        primitives: vec![Primitive { name: "panel".into(), node: 0, mesh: geometry(), material: Material::default(), skin: None }],
    };
    let model = Model::from_asset(asset).unwrap();
    let pose = model.rig.pose().set("root", 20).build().unwrap();
    let (p, r) = model.rig.fk(&pose, 45.0, 2.0);
    let fig = model.rig.place(p, r, (4.0, -2.0), 0.4);
    let points = fig.mesh_positions(&model.parts[0], &fig.mesh_rotations(&model.rig), 2.0);
    let expected = v3(4.0, 0.4, -2.0) + Mat3::rot_y(45.0) * (v3(1.0, 2.0, 3.0) + Mat3::rot_z(30.0) * Mat3::rot_x(20.0) * v3(0.0, 3.0, 0.0)) * 2.0;
    assert!((points[2] - expected).length() < 1e-10);
}
fn skinned() -> Model {
    let rig = Rig::new(vec![Joint::root("root"), Joint::new("tip", "root", (0.0, 1.0, 0.0))], &[]).unwrap();
    let influence = Influence { joints: [0, 1, 0, 0], weights: [0.5, 0.5, 0.0, 0.0] };
    let mesh = Mesh::new(vec![Vec3::ZERO, v3(0.1, 0.0, 0.0), Vec3::UP], vec![[0, 1, 2]], Some(vec![influence; 3])).unwrap();
    let part = Part::Mesh {
        name: "skin".into(),
        joint: 0,
        geometry: mesh,
        transform: Transform::IDENTITY,
        material: Material::default(),
        skin: Some(Skin {
            joints: vec![0, 1],
            inverse_bind: vec![Transform::IDENTITY, Transform { linear: Mat3::IDENT, translation: v3(0.0, -1.0, 0.0) }],
        }),
    };
    let mut model = Model::new("skin", rig, vec![part]);
    model.add_pose("rest", model.rig.pose().build().unwrap()).unwrap();
    model.validate().unwrap();
    model
}
#[test]
fn skin_uses_inverse_binds_world_joints_scale_and_weighted_rotation() {
    let model = skinned();
    let pose = model.rig.pose().set("tip", 90).build().unwrap();
    let (p, r) = model.rig.fk(&pose, 0.0, 2.0);
    let fig = model.rig.place(p, r, (3.0, 4.0), 0.5);
    let points = fig.mesh_positions(&model.parts[0], &fig.mesh_rotations(&model.rig), 2.0);
    // Root contribution is (3,.5,4); rotated tip contribution is (3,2.5,2).
    assert!((points[0] - v3(3.0, 1.5, 3.0)).length() < 1e-12);
}
#[test]
fn final_ik_direction_and_global_squash_reach_mesh_vertices() {
    let mut model = skinned();
    let rigid = Part::Mesh {
        name: "rigid".into(),
        joint: 0,
        geometry: geometry(),
        transform: Transform::IDENTITY,
        material: Material::default(),
        skin: None,
    };
    model.parts.push(rigid);
    let (p, r) = model.rig.fk(model.pose("rest").unwrap(), 0.0, 1.0);
    let mut fig = model.rig.place(p, r, (0.0, 0.0), 0.0);
    fig.joints[1] = v3(1.0, 0.0, 0.0);
    let points = fig.mesh_positions(&model.parts[1], &fig.mesh_rotations(&model.rig), 1.0);
    assert!((points[2] - fig.joints[1]).length() < 1e-12);
    let (p, r) = model.rig.fk(model.pose("rest").unwrap(), 0.0, 1.0);
    let fig = model.rig.place(p, r, (0.0, 0.0), 0.0);
    let fig = fig.stretched_about(Some(Mat3([[2.0, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 1.0]])), Vec3::ZERO);
    let points = fig.mesh_positions(&model.parts[0], &fig.mesh_rotations(&model.rig), 1.0);
    assert!((points[1] - v3(0.2, 0.0, 0.0)).length() < 1e-12);
    assert!((points[2] - v3(0.0, 0.5, 0.0)).length() < 1e-12);
}
#[test]
fn malformed_bone_palettes_and_nonfinite_poses_are_rejected() {
    let mut m = skinned();
    if let Part::Mesh { skin: Some(s), .. } = &mut m.parts[0] {
        s.joints[1] = 20;
    }
    assert!(m.validate().unwrap_err().0.contains("palette"));
    let mut m = skinned();
    let mut p = m.pose("rest").unwrap().clone();
    p.angles[0].x = f64::NAN;
    assert!(m.add_pose("invalid", p).is_err());
}
