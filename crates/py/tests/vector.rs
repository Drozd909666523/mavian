use mavian_core::Vec3;
use mavian_rig::{DrawKind, Key, Part, PathCommand, VectorPath};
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
    if let DrawKind::Contour { keys, variants, .. } = &mut parts[index].kind {
        *keys = vec![Key::new(0.0, 0.0, Some(path.clone()))];
        *variants = BTreeMap::from([("grip".into(), vec![Key::new(0.0, 0.0, Some(path))])]);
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
fn screen_triangles(shot: &Shot, frame: &mavian_scene::FrameState, mesh: &mavian_frame::FrameMesh, id: u32) -> Vec<[(f64, f64); 3]> {
    let _ = shot;
    mesh.vertices
        .as_chunks::<3>()
        .0
        .iter()
        .chain(mesh.top.as_chunks::<3>().0)
        .chain(mesh.contacts.as_chunks::<3>().0)
        .filter(|t| t[0].id == id)
        .map(|t| {
            t.map(|v| {
                let p = frame.cam.project(Vec3 { x: v.pos[0] as f64, y: v.pos[1] as f64, z: v.pos[2] as f64 }).unwrap();
                (p.x, p.y)
            })
        })
        .collect()
}
fn triangle_area(t: &[(f64, f64); 3]) -> f64 {
    ((t[1].0 - t[0].0) * (t[2].1 - t[0].1) - (t[1].1 - t[0].1) * (t[2].0 - t[0].0)).abs()
}
fn inside_triangle(p: (f64, f64), t: &[(f64, f64); 3], margin: f64) -> bool {
    let sign = ((t[1].0 - t[0].0) * (t[2].1 - t[0].1) - (t[1].1 - t[0].1) * (t[2].0 - t[0].0)).signum();
    (0..3).all(|i| {
        let (a, b) = (t[i], t[(i + 1) % 3]);
        ((b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0)) * sign >= margin
    })
}
#[test]
fn every_turn_frame_keeps_head_volume_and_hair_inside_its_shared_frame() {
    let shot = shots().into_iter().find(|(n, _)| n.ends_with("turn")).unwrap().1;
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let head = drawing.part("head").unwrap() as u32 + 1;
    let hair = drawing.part("hair").unwrap() as u32 + 1;
    let tl = shot.timeline();
    for n in 0..tl.len() {
        let f = shot.frame(&tl, n);
        let mesh = mavian_frame::build(&shot, &f);
        let hs = screen_triangles(&shot, &f, &mesh, head);
        let hair = screen_triangles(&shot, &f, &mesh, hair);
        let points: Vec<_> = hs.iter().flatten().copied().collect();
        let x = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max) - points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let y = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) - points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        assert!(x / y > 0.65, "head collapsed at frame {n}: {}", x / y);
        let ratio = hair.iter().map(triangle_area).sum::<f64>() / hs.iter().map(triangle_area).sum::<f64>();
        assert!((0.1..=1.001).contains(&ratio), "hair volume at {n}: {ratio}");
        for p in hair.iter().flatten() {
            assert!(hs.iter().any(|t| inside_triangle(*p, t, -0.02)), "hair detached at {n}: {p:?}");
        }
    }
}
#[test]
fn the_shirt_covers_neck_hips_and_legs_wherever_they_overlap() {
    let mut checked = 0;
    for (name, mut shot) in shots().into_iter().filter(|(n, _)| n.ends_with("poses") || n.ends_with("turn")) {
        shot.size = (320, 240);
        let drawing = shot.actors[0].model.drawing.as_ref().unwrap().clone();
        let id = |name: &str| drawing.part(name).unwrap() as u32 + 1;
        let tl = shot.timeline();
        let cpu = mavian_cpu::Cpu::new();
        for n in (0..tl.len()).step_by(tl.len() / 6) {
            let f = shot.frame(&tl, n);
            let mesh = mavian_frame::build(&shot, &f);
            let pixels = cpu.render(&shot, &f, mavian_frame::Layers { paint: true, lines: false, ids: false });
            let body = screen_triangles(&shot, &f, &mesh, id("body"));
            for under in ["neck", "leg_l", "leg_r", "waist"] {
                for t in screen_triangles(&shot, &f, &mesh, id(under)) {
                    let c = ((t[0].0 + t[1].0 + t[2].0) / 3., (t[0].1 + t[1].1 + t[2].1) / 3.);
                    // only points well inside the shirt, two pixels from its edge
                    let covered = |p: (f64, f64)| body.iter().any(|t| inside_triangle(p, t, 0.0));
                    if ![(0., 0.), (2., 0.), (-2., 0.), (0., 2.), (0., -2.)].iter().all(|d| covered((c.0 + d.0, c.1 + d.1))) {
                        continue;
                    }
                    checked += 1;
                    let i = (c.1 as usize * shot.size.0 as usize + c.0 as usize) * 4;
                    let colour = if under == "neck" { [228, 177, 139] } else { [86, 108, 133] };
                    assert_ne!(pixels[i..i + 3], colour, "{name} frame {n}: {under} shows through the shirt at {c:?}");
                }
            }
        }
    }
    assert!(checked > 20, "only {checked} overlap points checked");
}
#[test]
fn mouth_keeps_its_width_through_the_turn() {
    let shot = shots().remove(0).1;
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let mouth = drawing.part("mouth").unwrap();
    for yaw in [-90., -75., -45., 0., 45., 75., 90.] {
        let points = drawing.shape(mouth, yaw, 0.0, &BTreeMap::from([("smile".into(), 1.)]), None).unwrap().points;
        let width = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max) - points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let height = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) - points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        assert!(width / height > 2.0, "mouth became a vertical slit at {yaw}: {width}/{height}");
    }
}
#[test]
fn nose_stays_on_the_face_at_three_quarters_and_enters_the_profile_silhouette() {
    let shot = shots().into_iter().find(|(n, _)| n.ends_with("turn")).unwrap().1;
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let id = |name: &str| drawing.part(name).unwrap() as u32 + 1;
    let tl = shot.timeline();
    for n in [0, 24, 48, 96, 144, 168] {
        let f = shot.frame(&tl, n);
        let mesh = mavian_frame::build(&shot, &f);
        let head = screen_triangles(&shot, &f, &mesh, id("head"));
        let nose = screen_triangles(&shot, &f, &mesh, id("nose"));
        if n == 96 {
            assert!(nose.is_empty());
            continue;
        }
        assert!(!nose.is_empty());
        if n == 0 || n == 24 || n == 168 {
            for p in nose.iter().flatten() {
                assert!(head.iter().any(|t| inside_triangle(*p, t, -0.02)), "nose inflated the head edge at frame {n}: {p:?}");
            }
        } else {
            let bound = |ts: &Vec<[(f64, f64); 3]>, right: bool| {
                ts.iter().flatten().map(|p| p.0).fold(if right { f64::NEG_INFINITY } else { f64::INFINITY }, if right { f64::max } else { f64::min })
            };
            let right = n == 48;
            let sign = if right { 1.0 } else { -1.0 };
            assert!((bound(&nose, right) - bound(&head, right)) * sign > 2.0, "no profile nose at {n}");
            // facing screen right, the character shows its right side
            let near = if right { "eye_r" } else { "eye_l" };
            let far = if right { "eye_l" } else { "eye_r" };
            assert!(!screen_triangles(&shot, &f, &mesh, id(near)).is_empty(), "near eye vanished at {n}");
            assert!(screen_triangles(&shot, &f, &mesh, id(far)).is_empty());
            let eye = screen_triangles(&shot, &f, &mesh, id(near));
            assert!((bound(&nose, right) - bound(&eye, right)) * sign > 2.0, "nose is behind the eye at {n}");
        }
    }
}

#[test]
fn turning_shoes_contain_both_support_anchors_and_keep_a_raised_upper_and_any_sole_inside() {
    let shot = shots().into_iter().find(|(n, _)| n.ends_with("turn")).unwrap().1;
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let tl = shot.timeline();
    for n in 0..tl.len() {
        let f = shot.frame(&tl, n);
        let mesh = mavian_frame::build(&shot, &f);
        for side in ["l", "r"] {
            let shoe = screen_triangles(&shot, &f, &mesh, drawing.part(&format!("shoe_{side}")).unwrap() as u32 + 1);
            let sole = screen_triangles(&shot, &f, &mesh, drawing.part(&format!("sole_{side}")).unwrap() as u32 + 1);
            let foot = f.cam.project(f.figures[0].joints[shot.actors[0].model.rig.joint(&format!("foot_{side}")).unwrap()]).unwrap();
            for anchor in ["foot", "toe"] {
                let p = f.cam.project(f.figures[0].joints[shot.actors[0].model.rig.joint(&format!("{anchor}_{side}")).unwrap()]).unwrap();
                // inside the shoe, or within the width of its outline
                let near = |t: &[(f64, f64); 3]| {
                    inside_triangle((p.x, p.y), t, -0.02)
                        || (0..3).any(|i| {
                            let (a, b) = (t[i], t[(i + 1) % 3]);
                            let d = (b.0 - a.0, b.1 - a.1);
                            let u = (((p.x - a.0) * d.0 + (p.y - a.1) * d.1) / (d.0 * d.0 + d.1 * d.1).max(1e-12)).clamp(0.0, 1.0);
                            mavian_core::m::hypot(p.x - a.0 - d.0 * u, p.y - a.1 - d.1 * u) < 2.5
                        })
                };
                assert!(shoe.iter().any(near), "{anchor}_{side} outside shoe at {n}");
            }
            let top = shoe.iter().flatten().map(|p| p.1).fold(f64::INFINITY, f64::min);
            assert!(foot.y - top > foot.scale * 0.055, "shoe upper collapsed at {n}");
            let ratio = sole.iter().map(triangle_area).sum::<f64>() / shoe.iter().map(triangle_area).sum::<f64>();
            assert!(ratio < 0.25, "sole volume at {n}: {ratio}");
            for p in sole.iter().flatten() {
                assert!(shoe.iter().any(|t| inside_triangle(*p, t, -0.02)), "sole detached at {n}");
            }
        }
    }
}

#[test]
fn closed_grip_wraps_the_actual_cup_and_only_its_fingers_override_the_held_prop() {
    for (name, shot) in shots().into_iter().filter(|(n, _)| n == "vector" || n.ends_with("profile")) {
        let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
        let id = |name: &str| drawing.part(name).unwrap() as u32 + 1;
        let tl = shot.timeline();
        for n in [0, 23, 24, 35, 57, 58, 71] {
            let f = shot.frame(&tl, n);
            let mesh = mavian_frame::build(&shot, &f);
            let grip = screen_triangles(&shot, &f, &mesh, id("grip_r"));
            let held = (24..58).contains(&n);
            assert_eq!(!grip.is_empty(), held, "{name} grip lifecycle at {n}");
            assert!(screen_triangles(&shot, &f, &mesh, id("grip_l")).is_empty());
            if !held {
                continue;
            }
            let hand = shot.actors[0].model.rig.joint("hand_r").unwrap();
            let p = f.cam.project(f.figures[0].joints[hand]).unwrap();
            assert!(grip.iter().any(|t| inside_triangle((p.x, p.y), t, -0.02)), "grip detached from wrist");
            let first_prop = 1 + ((drawing.parts().len() + 1) as u32).max(mavian_frame::PARTS_PER_ACTOR);
            let cup_id = first_prop + 1;
            let cup = screen_triangles(&shot, &f, &mesh, cup_id);
            let over = |a: u32, b: u32| {
                let p = &mesh.parts[a as usize];
                mesh.overrides[p.over_start as usize..(p.over_start + p.over_count) as usize].contains(&b)
            };
            assert!(over(id("grip_r"), cup_id) && over(id("fingers_r"), cup_id));
            assert!(!over(cup_id, id("grip_r")) && over(cup_id, id("hand_r")));
            assert!(!over(id("grip_r"), first_prop), "grip incorrectly overrides the support");
            let overlap = grip
                .iter()
                .map(|t| ((t[0].0 + t[1].0 + t[2].0) / 3., (t[0].1 + t[1].1 + t[2].1) / 3.))
                .filter(|p| cup.iter().any(|t| inside_triangle(*p, t, 0.01)))
                .count();
            assert!(overlap > 0, "{name} fingers only touch the cup tangentially at {n}");
            if n == 35 {
                let pixels = mavian_cpu::Cpu::new().render(&shot, &f, mavian_frame::Layers { paint: true, lines: false, ids: false });
                let mut visible = 0;
                for (i, rgba) in pixels.as_chunks::<4>().0.iter().enumerate() {
                    let p = ((i % shot.size.0 as usize) as f64 + 0.5, (i / shot.size.0 as usize) as f64 + 0.5);
                    if rgba[..3] == [228, 177, 139]
                        && grip.iter().any(|t| inside_triangle(p, t, 0.1))
                        && cup.iter().any(|t| inside_triangle(p, t, 0.1))
                    {
                        visible += 1;
                    }
                }
                assert!(visible > 4, "{name}: contact pass hid the fingers, {visible} skin pixels on cup");
            }
        }
    }
}
