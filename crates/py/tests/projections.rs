use mavian_core::{Vec3, v3};
use mavian_rig::DrawKind;
use mavian_scene::{Art, Shot};
use std::{path::Path, sync::Arc};

fn shots() -> Vec<(String, Shot)> {
    mavian_py::load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../shots/projections.py")).unwrap()
}
fn load(source: &str) -> Result<Shot, String> {
    let file = std::env::temp_dir().join(format!("mavian-projection-{}-{}.py", std::process::id(), std::thread::current().name().unwrap_or("api")));
    std::fs::write(&file, source).unwrap();
    let result = mavian_py::load_file(&file).map(|mut s| s.remove(0).1);
    std::fs::remove_file(file).unwrap();
    result
}
const INPUT: &str = r#"from mavian import *
def page(angle):
    import math
    r=math.radians(angle)
    marks={'root':(0,0),'tip':(0.2*math.cos(r)-0.1*math.sin(r),1)}
    body=Path.polygon([(-0.2,0),(0.3,0),(0.3,1.2),(-0.2,1.2)])
    stripe=Path.polygon([(-0.1,0.2),(0.1,0.2),(0.1,0.8),(-0.1,0.8)])
    parts=[Contour('body','root',body,end='tip',fill='#558899'),Contour('stripe','root',stripe,fill='#ddaa77')]
    over=[('stripe','body')] if angle==0 else [('body','stripe')]
    return Projection(marks,parts,over=over)
pages={a:page(a) for a in [0,90,-180,-90]}
model=Model.from_projections('registered',{'tip':'root','root':None},pages)
shot=Shot(actors=[Actor(model)],size=(320,240),camera=Watch(pos=(0,0,1000),target=(0,0,0),fov=0.2),style=Style(boil=0,pressure=0))
"#;

#[test]
fn full_character_is_constructed_from_2d_pages_without_meshes_or_ribbons() {
    let shot = shots().remove(0).1;
    let model = &shot.actors[0].model;
    assert!(model.parts.is_empty());
    assert_eq!(model.rig.len(), 19);
    let (joints, _) = model.rig.fk(model.pose("rest").unwrap(), 0., 1.);
    assert!((joints[model.rig.joint("head").unwrap()] - v3(0., 1.62, 0.)).length() < 1e-10);
    assert!((joints[model.rig.joint("toe_l").unwrap()] - v3(0.13, 0., 0.17)).length() < 1e-10);
    let drawing = model.drawing.as_ref().unwrap();
    assert!(drawing.parts().len() >= 30);
    for p in drawing.parts() {
        assert!(matches!(p.kind, DrawKind::Contour { .. }));
        assert_eq!(p.style.view.as_ref().unwrap().paths.len(), 8);
        assert_eq!(p.style.view.as_ref().unwrap().presence.len(), 8);
    }
}

#[test]
fn registration_reproduces_page_controls_and_source_layer_rules() {
    let mut shot = load(INPUT).unwrap();
    let model = &shot.actors[0].model;
    let drawing = model.drawing.as_ref().unwrap();
    let body = drawing.part("body").unwrap();
    let stripe = drawing.part("stripe").unwrap();
    let path = drawing.parts()[body].view_path(&Default::default(), None, 0.).unwrap();
    // Undo normalization using the front page's marked, tilted binding axis.
    let length = 1.04f64.sqrt();
    let up = (0.2 / length, 1. / length);
    let right = (up.1, -up.0);
    let expected = [(-0.2, 0.), (0.3, 0.), (0.3, 1.2), (-0.2, 1.2)];
    for (p, expected) in path.flatten(0.001).iter().zip(expected) {
        assert!((right.0 * p.0 + up.0 * p.1 * length - expected.0).abs() < 1e-10);
        assert!((right.1 * p.0 + up.1 * p.1 * length - expected.1).abs() < 1e-10);
    }
    for (pos, front) in [(v3(0., 0., 1000.), true), (v3(1000., 0., 0.), false)] {
        if let mavian_scene::CameraRig::Watch(watch) = &mut shot.camera {
            watch.pos = pos.into();
        } else {
            panic!()
        }
        let f = shot.frame(&shot.timeline(), 0);
        let mesh = mavian_frame::build(&shot, &f);
        let over = |a: usize, b: usize| {
            let p = &mesh.parts[a + 1];
            mesh.overrides[p.over_start as usize..(p.over_start + p.over_count) as usize].contains(&(b as u32 + 1))
        };
        assert_eq!(over(stripe, body), front);
        assert_eq!(over(body, stripe), !front);
        let origin = f.cam.project(Vec3::ZERO).unwrap();
        let page: Vec<_> = mesh
            .vertices
            .iter()
            .chain(&mesh.top)
            .filter(|v| v.id == body as u32 + 1)
            .map(|v| {
                let p = f.cam.project(v3(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64)).unwrap();
                ((p.x - origin.x) / origin.scale, (origin.y - p.y) / origin.scale)
            })
            .collect();
        // The actual fill vertices reproduce each orthographic source corner.
        for expected in expected {
            assert!(
                page.iter().any(|p| (p.0 - expected.0).abs() < 0.001 && (p.1 - expected.1).abs() < 0.001),
                "missing source corner {expected:?}: {page:?}"
            );
        }
    }
}

#[test]
fn inconsistent_joint_marks_bindings_and_path_topology_are_rejected() {
    let cases = [
        ("pages.pop(90)", "missing right"),
        ("pages[180]=pages[-180]", "duplicate projection"),
        ("pages[90]=Projection({'root':(0,0),'tip':(-0.1,1.1)},[])", "joint tip disagrees"),
        ("pages[90]=Projection({'root':(0,0)},[])", "same named joint"),
        ("pages[90]=Projection({'root':(0,0),'tip':(-0.1,1)},[Contour('body','tip',Path.ellipse(0.1,0.2),fill='#558899')])", "binding"),
        (
            "pages[90]=Projection({'root':(0,0),'tip':(-0.1,1)},[Contour('body','root',Path.ellipse(0.1,0.2),end='tip',fill='#558899')])",
            "corresponding commands",
        ),
        ("parents={'root':'tip','tip':'root'}", "exactly one root"),
    ];
    for (change, expected) in cases {
        let source = INPUT.replace("model=Model.from_projections", &format!("{change}\nmodel=Model.from_projections"));
        let source = if change.starts_with("parents=") { source.replace("{'tip':'root','root':None},pages", "parents,pages") } else { source };
        let error = load(&source).err().expect("invalid projection accepted");
        assert!(error.contains(expected), "expected {expected}, got {error}");
    }
}

fn triangles(shot: &Shot, f: &mavian_scene::FrameState, mesh: &mavian_frame::FrameMesh, id: u32) -> Vec<[(f64, f64); 3]> {
    let _ = shot;
    mesh.vertices
        .as_chunks::<3>()
        .0
        .iter()
        .chain(mesh.top.as_chunks::<3>().0)
        .filter(|t| t[0].id == id)
        .map(|t| {
            t.map(|v| {
                let p = f.cam.project(v3(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64)).unwrap();
                (p.x, p.y)
            })
        })
        .collect()
}
fn inside(p: (f64, f64), t: &[(f64, f64); 3]) -> bool {
    let cross = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;
    let sub = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0, a.1 - b.1);
    let sign = cross(sub(t[1], t[0]), sub(t[2], t[0])).signum();
    (0..3).all(|i| cross(sub(t[(i + 1) % 3], t[i]), sub(p, t[i])) * sign >= -0.02)
}

#[test]
fn all_turn_frames_keep_features_registered_and_supports_inside_the_shoe() {
    let shot = shots().remove(0).1;
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let id = |n: &str| drawing.part(n).unwrap() as u32 + 1;
    let tl = shot.timeline();
    for n in 0..tl.len() {
        let f = shot.frame(&tl, n);
        let mesh = mavian_frame::build(&shot, &f);
        let head = triangles(&shot, &f, &mesh, id("head"));
        let points: Vec<_> = head.iter().flatten().collect();
        let width = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max) - points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let height = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) - points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        assert!(width / height > 0.60, "collapsed head at {n}");
        for feature in ["hair", "eye_l", "eye_r", "mouth"] {
            for p in triangles(&shot, &f, &mesh, id(feature)).iter().flatten() {
                assert!(head.iter().any(|t| inside(*p, t)), "{feature} detached at {n}");
            }
        }
        if (72..=120).contains(&n) {
            for feature in ["eye_l", "eye_r", "mouth", "nose"] {
                assert!(triangles(&shot, &f, &mesh, id(feature)).is_empty(), "rear facial feature {feature} at {n}");
            }
        }
        for side in ["l", "r"] {
            let shoe = triangles(&shot, &f, &mesh, id(&format!("shoe_{side}")));
            for anchor in ["foot", "toe"] {
                let joint = shot.actors[0].model.rig.joint(&format!("{anchor}_{side}")).unwrap();
                let p = f.cam.project(f.figures[0].joints[joint]).unwrap();
                assert!(shoe.iter().any(|t| inside((p.x, p.y), t)), "{anchor}_{side} outside shoe at {n}");
            }
        }
    }
}

#[test]
fn template_projection_binding_preserves_original_rig_poses_proxies_and_prop_transforms() {
    let mut shot = shots().into_iter().find(|(n, _)| n.ends_with("interact")).unwrap().1;
    assert!(shot.grab_reports.iter().all(|r| r.attached()));
    assert!(shot.placement_reports.iter().all(|r| r.status == mavian_scene::PlacementStatus::Placed));
    assert!(!shot.actors[0].model.parts.is_empty());
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let forearm = drawing.part("forearm_r").unwrap() as u32 + 1;
    let f = shot.frame(&shot.timeline(), 35);
    let mesh = mavian_frame::build(&shot, &f);
    let cup = 2 + ((drawing.parts().len() + 1) as u32).max(mavian_frame::PARTS_PER_ACTOR);
    let style = &mesh.parts[cup as usize];
    assert!(
        mesh.overrides[style.over_start as usize..(style.over_start + style.over_count) as usize].contains(&forearm),
        "contact prop must cover a contour whose end is the holding hand"
    );
    let expected: Vec<_> = (0..=180)
        .map(|n| {
            let w = n as f64 / 60.;
            (shot.posed(0, w).0, (0..shot.props.len()).map(|p| shot.prop_rest(p, w)).collect::<Vec<_>>())
        })
        .collect();
    let model = Arc::make_mut(&mut shot.actors[0].model);
    model.drawing = None;
    shot.actors[0].art = Art::default();
    shot.compile().unwrap();
    for (n, (f, props)) in expected.iter().enumerate().rev() {
        let w = n as f64 / 60.;
        assert_eq!(&shot.posed(0, w).0, f);
        for (p, transform) in props.iter().enumerate() {
            assert_eq!(&shot.prop_rest(p, w), transform);
        }
    }
}

#[test]
fn spanning_contour_roots_keep_distal_crossing_outlines() {
    let addition = r#"
for a in pages:
    body=Contour('body','root',Path.polygon([(-.5,0),(.5,0),(.5,1.5),(-.5,1.5)]),fill='#558899')
    arm=Contour('arm','root',Path.polygon([(-.04,0),(.04,0),(.24,1),(.16,1)]),end='tip',fill='#558899',root='body')
    pages[a]=Projection(pages[a].joints,[body,arm])
"#;
    let shot = load(&INPUT.replace("model=Model.from_projections", &format!("{addition}\nmodel=Model.from_projections"))).unwrap();
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let arm = drawing.part("arm").unwrap() as u32 + 1;
    let f = shot.frame(&shot.timeline(), 0);
    let mesh = mavian_frame::build(&shot, &f);
    let origin = f.cam.project(Vec3::ZERO).unwrap();
    assert!(
        mesh.curves.iter().filter(|c| c.id == arm).flat_map(|c| &c.points).any(|p| {
            let p = f.cam.project(*p).unwrap();
            (origin.y - p.y) / origin.scale > 0.8
        }),
        "a local root join erased the entire crossing contour"
    );
}
