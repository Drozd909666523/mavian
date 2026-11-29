use mavian_core::{Vec3, v3};
use mavian_rig::DrawKind;
use mavian_scene::{Art, Shot};
use std::{path::Path, sync::Arc};

/// Ren's head joint at rest (assets/ren_*.svg, from the MakeHuman skeleton).
const HEAD: Vec3 = Vec3 { x: 0.0, y: 1.579, z: 0.047 };
fn shots() -> Vec<(String, Shot)> {
    mavian_py::load_file(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../shots/ren.py")).unwrap()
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
    body=Path.polygon([(-0.2,0),(0.3,0),(0.3,1.2),(-0.2,1.2)]).mark('corner',(0.3,0))
    stripe=Path.polygon([(-0.1,0.2),(0.1,0.2),(0.1,0.8),(-0.1,0.8)])
    parts=[Contour('body',['root','tip'],body,fill='#558899'),Contour('stripe','root',stripe,fill='#ddaa77')]
    # document order is draw order: the stripe shows only on the front page
    return Projection(marks,parts if angle==0 else parts[::-1])
pages={a:page(a) for a in [0,90,-180,-90]}
model=Model.from_projections('registered',{'tip':'root','root':None},pages)
shot=Shot(actors=[Actor(model)],size=(320,240),camera=Watch(pos=(0,0,60),target=(0,0,0),fov=3.33),style=Style(boil=0,pressure=0))
"#;

#[test]
fn full_character_is_constructed_from_2d_pages_without_meshes_or_ribbons() {
    let shot = shots().remove(0).1;
    let model = &shot.actors[0].model;
    assert!(model.parts.is_empty());
    assert_eq!(model.rig.len(), 19);
    let (joints, _) = model.rig.fk(model.pose("rest").unwrap(), 0., 1.);
    assert!((joints[model.rig.joint("head").unwrap()] - HEAD).length() < 2e-3);
    assert!(joints[model.rig.joint("toe_l").unwrap()].y.abs() < 2e-3, "toes on the ground");
    let drawing = model.drawing.as_ref().unwrap();
    assert!(drawing.parts().len() >= 20);
    // Each part reads the partial views selected in the character recipe.
    // The hips, shirt, shoes and shoe shafts have three-quarter views level and
    // on the rows (the shoes eighth views too), the legs level only; the head
    // two eighth views on each row, the eyes and brows the two front
    // three-quarter and two eighth views on each row.
    let rows = [
        "head", "face", "ear_l", "ear_r", "mouth", "eye_l", "eye_r", "iris_l", "iris_r", "brow_l", "brow_r", "hair",
    ];
    for p in drawing.parts() {
        let DrawKind::Contour { keys, .. } = &p.kind else { panic!("{} is not a drawn contour", p.name) };
        // five pitch rows (-60, -30, -15, 30, 60) of four main and four quarter pages
        let expected = if p.name.starts_with("shoe_") {
            // and eighth views on every row, and a row of their own at 15
            8 + 5 * 8 + 6 * 8 + 16
        } else if p.name == "head" {
            8 + 5 * 8 + 6 * 2
        } else if p.name.starts_with("hand_")
            || p.name.starts_with("eye_")
            || p.name.starts_with("iris_")
            || p.name.starts_with("brow_")
            || matches!(p.name.as_str(), "hair" | "face" | "ear_l" | "ear_r" | "hips" | "tee" | "ankle_l" | "ankle_r")
        {
            // the eyes: 4 + 5 * 4 main, 6 * 2 three-quarter and 6 * 2 eighth views
            8 + 5 * 8
        } else if rows.contains(&p.name.as_str()) {
            4 + 5 * 4
        } else if matches!(p.name.as_str(), "neck" | "leg_l" | "leg_r") {
            8
        } else {
            4
        };
        assert_eq!(keys.len(), expected, "{}: one view per page it is drawn on", p.name);
    }
}

#[test]
fn partial_pages_add_views_of_their_parts_only_and_keep_the_draw_order() {
    let rows = r#"
marks={'root':(0,0),'tip':(0.2,1)}
stripe=Contour('stripe','root',Path.polygon([(-0.1,0.2),(0.1,0.2),(0.1,0.7),(-0.1,0.7)]),fill='#ddaa77')
body=Contour('body',['root','tip'],Path.polygon([(-0.2,0),(0.3,0),(0.3,1.2),(-0.2,1.2)]).mark('corner',(0.3,0)),fill='#558899')
pages[(0,30)]=Projection(marks,[stripe],covers=['stripe'])
pages[(0,-30)]=Projection(marks,[body],covers=['stripe','body'])
"#;
    let shot = load(&INPUT.replace("model=Model.from_projections", &format!("{rows}
model=Model.from_projections"))).unwrap();
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let keys = |name: &str| {
        let DrawKind::Contour { keys, .. } = &drawing.parts()[drawing.part(name).unwrap()].kind else { unreachable!() };
        keys.iter().map(|k| (k.pitch, k.path.is_some(), k.order)).collect::<Vec<_>>()
    };
    let stripe = keys("stripe");
    let body = keys("body");
    assert_eq!(stripe.len(), 6, "four level pages and both rows: {stripe:?}");
    assert_eq!(body.len(), 5, "the row from above does not cover the body: {body:?}");
    // on the front page the stripe is drawn over the body (order 1); alone on
    // the partial page it keeps that place rather than going under it
    assert!(stripe.contains(&(30.0, true, 1.0)), "{stripe:?}");
    assert!(stripe.iter().any(|k| k.0 == -30.0 && !k.1), "listed but not drawn: hidden there: {stripe:?}");
    assert!(body.contains(&(-30.0, true, 0.0)), "{body:?}");
    for (source, message) in [
        ("pages[(0,30)]=Projection(marks,[stripe],covers=['body'])", "only the parts it covers"),
        ("pages[0]=Projection(pages[0].joints,[stripe,body],covers=['stripe','body'])", "must draw every part"),
    ] {
        let error = load(&INPUT.replace("model=Model.from_projections", &format!("{rows}
{source}
model=Model.from_projections")))
            .err()
            .unwrap_or_default();
        assert!(error.contains(message), "{source}: {error}");
    }
}

#[test]
fn drawn_characters_flex_like_the_built_in_models() {
    // positive pitch flexes: the hip and the elbow forwards, the knee backwards,
    // as on the stick figure and the mannequin
    let shot = shots().remove(0).1;
    let model = &shot.actors[0].model;
    let rig = &model.rig;
    let pose = rig.pose().set("leg", (38.0, 0.0)).set("knee", 70.0).set("arm", (25.0, 0.0)).set("elbow", 40.0).build().unwrap();
    let (rest, _) = rig.fk(model.pose("rest").unwrap(), 0., 1.);
    let (posed, _) = rig.fk(&pose, 0., 1.);
    let at = |p: &[Vec3], j: &str| p[rig.joint(j).unwrap()];
    for s in ["l", "r"] {
        assert!(at(&posed, &format!("knee_{s}")).z > at(&rest, &format!("knee_{s}")).z + 0.15, "the hip flexes forwards");
        assert!(at(&posed, &format!("foot_{s}")).z < at(&posed, &format!("knee_{s}")).z - 0.15, "the knee bends backwards");
        assert!(at(&posed, &format!("elbow_{s}")).z > at(&rest, &format!("elbow_{s}")).z + 0.05, "the shoulder flexes forwards");
        assert!(at(&posed, &format!("hand_{s}")).z > at(&posed, &format!("elbow_{s}")).z + 0.05, "the elbow flexes forwards");
    }
}

#[test]
fn pages_reproduce_their_drawings_and_their_draw_order() {
    let mut shot = load(INPUT).unwrap();
    let model = &shot.actors[0].model;
    let drawing = model.drawing.as_ref().unwrap();
    let body = drawing.part("body").unwrap();
    let stripe = drawing.part("stripe").unwrap();
    let shape = drawing.shape(body, 0.0, 0.0, &Default::default(), None).unwrap();
    let expected = [(-0.2, 0.), (0.3, 0.), (0.3, 1.2), (-0.2, 1.2)];
    for corner in expected {
        assert!(shape.points.iter().any(|p| (p.0 - corner.0).abs() < 1e-9 && (p.1 - corner.1).abs() < 1e-9), "{corner:?}");
    }
    let _ = stripe;
    for (pos, front) in [(v3(0., 0., 60.), true), (v3(60., 0., 0.), false)] {
        if let mavian_scene::CameraRig::Watch(watch) = &mut shot.camera {
            watch.pos = pos.into();
        } else {
            panic!()
        }
        let f = shot.frame(&shot.timeline(), 0);
        let mesh = mavian_frame::build(&shot, &f);
        let pixels = mavian_cpu::Cpu::new().render(&shot, &f, mavian_frame::Layers { paint: true, lines: false, ids: false });
        let centre = f.cam.project(v3(0., 0.5, 0.)).unwrap();
        let i = (centre.y as usize * shot.size.0 as usize + centre.x as usize) * 4;
        let stripe_shows = pixels[i..i + 3] == [0xdd, 0xaa, 0x77];
        assert_eq!(stripe_shows, front, "page draw order decides what covers what: front {front}, pixel {:?} at {:?}", &pixels[i..i + 3], (centre.x, centre.y));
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
                page.iter().any(|p| (p.0 - expected.0).abs() < 0.005 && (p.1 - expected.1).abs() < 0.005),
                "missing source corner {expected:?}: {page:?}"
            );
        }
    }
}

#[test]
fn missing_pages_disagreeing_heights_bindings_and_marks_are_rejected() {
    let cases = [
        ("pages.pop(0)", "front page"),
        ("pages.pop(90);pages.pop(-90)", "side page"),
        ("pages[180]=pages[-180]", "two pages"),
        ("pages[90]=Projection({'root':(0,0),'tip':(-0.1,1.1)},[])", "stands at height"),
        ("pages[90]=Projection({'root':(0,0)},[])", "no mark for joint 'tip'"),
        ("pages[90]=Projection({'root':(0,0),'tip':(-0.1,1)},[Contour('body','tip',Path.ellipse(0.1,0.2),fill='#558899')])", "binding"),
        (
            "pages[90]=Projection({'root':(0,0),'tip':(-0.1,1)},[Contour('body',['root','tip'],Path.ellipse(0.1,0.2),fill='#558899')])",
            "marks",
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

/// Distance in pixels from a point to a triangle's nearest edge.
fn edge_distance(p: (f64, f64), t: &[(f64, f64); 3]) -> f64 {
    (0..3)
        .map(|i| {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            let d = (b.0 - a.0, b.1 - a.1);
            let u = (((p.0 - a.0) * d.0 + (p.1 - a.1) * d.1) / (d.0 * d.0 + d.1 * d.1).max(1e-12)).clamp(0.0, 1.0);
            mavian_core::m::hypot(p.0 - a.0 - d.0 * u, p.1 - a.1 - d.1 * u)
        })
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn head_parts_keep_their_visible_regions_through_both_profiles() {
    let shot = shots().remove(0).1;
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let head = drawing.part("head").unwrap() as u32 + 1;
    let timeline = shot.timeline();
    let cpu = mavian_cpu::Cpu::with_threads(2);
    let layers = mavian_frame::Layers { ids: true, lines: false, paint: false };
    let (width, height) = (shot.size.0 as usize, shot.size.1 as usize);
    // At this shot's scale a 1.875-degree turn moves the edge of the head
    // about two pixels. An entire 5x5 interior patch changing ownership
    // between frames exposes a layer swap, even when the silhouette agrees.
    let solid = |rgba: &[u8], x: usize, y: usize| {
        let pixel = |x, y| &rgba[4 * (y * width + x)..][..4];
        let centre = pixel(x, y);
        (y - 2..=y + 2).all(|row| (x - 2..=x + 2).all(|col| pixel(col, row) == centre))
    };
    for frames in [46..=50, 138..=145] {
        let mut previous: Option<Vec<u8>> = None;
        for n in frames {
            let f = shot.frame(&timeline, n);
            let rgba = cpu.render(&shot, &f, layers);
            if let Some(old) = &previous {
                let mesh = mavian_frame::build(&shot, &f);
                let points = triangles(&shot, &f, &mesh, head);
                assert!(!points.is_empty());
                let (mut left, mut top, mut right, mut bottom) = (width, height, 0, 0);
                for &(x, y) in points.iter().flatten() {
                    left = left.min(x as usize);
                    top = top.min(y as usize);
                    right = right.max(x as usize);
                    bottom = bottom.max(y as usize);
                }
                for y in top.max(2)..=bottom.min(height - 3) {
                    for x in left.max(2)..=right.min(width - 3) {
                        let i = 4 * (y * width + x);
                        if old[i..i + 4] != rgba[i..i + 4] {
                            assert!(!(solid(old, x, y) && solid(&rgba, x, y)), "part switched at frame {n}, pixel ({x}, {y})");
                        }
                    }
                }
            }
            previous = Some(rgba);
        }
    }
}

#[test]
fn jeans_follow_pelvis_depth_seen_from_above_in_a_crouch() {
    let mut shot = shots().into_iter().find(|(name, _)| name.ends_with("turn-crouch")).unwrap().1;
    shot.size = (500, 580);
    shot.actors[0].facing = 135.0.into();
    shot.camera = mavian_scene::CameraRig::Watch(mavian_scene::Watch::new((0.0, 22.35, 12.5), (0.0, 0.7, 0.0)).fov(2.13));
    let f = shot.frame(&shot.timeline(), 0);
    let mesh = mavian_frame::build(&shot, &f);
    let model = &shot.actors[0].model;
    let drawing = model.drawing.as_ref().unwrap();
    let leg = drawing.part("leg_r").unwrap();
    let pelvis = model.rig.joint("pelvis").unwrap();
    let depth = f.cam.project(f.figures[0].joints[pelvis]).unwrap().depth;
    let inset = -drawing.parts()[leg].style.depth;
    let mut nearest = f64::INFINITY;
    for v in mesh.vertices.iter().chain(&mesh.top).filter(|v| v.id == leg as u32 + 1) {
        let point = v3(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64);
        nearest = nearest.min(f.cam.project(point).unwrap().depth);
    }
    assert!(nearest.is_finite(), "the leg must be drawn");
    // The raised, bent thigh recedes from this camera. Its top starts at the
    // pelvis so it cannot surface through the shirt as their selected pages
    // change. Allow 0.1 mm for the fill vertices' f32 world coordinates.
    assert!(nearest >= depth + inset - 0.0001, "leg is ahead of its joined depth at {nearest} m");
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
        for feature in ["eye_l", "eye_r", "iris_l", "iris_r", "mouth"] {
            // inside the head, or on its outline (Ren's lips reach the profile)
            for p in triangles(&shot, &f, &mesh, id(feature)).iter().flatten() {
                assert!(head.iter().any(|t| inside(*p, t) || edge_distance(*p, t) < 3.0), "{feature} detached at {n}");
            }
        }
        // behind the head (past 135 degrees from the front: the side pages show
        // the mouth, so at exactly 135 it is half present and narrowed to nothing)
        if (73..=119).contains(&n) {
            for feature in ["eye_l", "eye_r", "mouth"] {
                assert!(triangles(&shot, &f, &mesh, id(feature)).is_empty(), "rear facial feature {feature} at {n}");
            }
        }
        for side in ["l", "r"] {
            let shoe = triangles(&shot, &f, &mesh, id(&format!("shoe_{side}")));
            for anchor in ["foot", "toe"] {
                let joint = shot.actors[0].model.rig.joint(&format!("{anchor}_{side}")).unwrap();
                let p = f.cam.project(f.figures[0].joints[joint]).unwrap();
                // inside the shoe, or within the width of its outline (Ren's toe
                // joint lies on the ground, on the sole's edge)
                let near = |t: &[(f64, f64); 3]| inside((p.x, p.y), t) || edge_distance((p.x, p.y), t) < 4.0;
                assert!(shoe.iter().any(near), "{anchor}_{side} outside the shoe at {n}");
            }
        }
    }
}

#[test]
fn template_projection_binding_preserves_original_rig_poses_proxies_and_prop_transforms() {
    let mut shot = shots().into_iter().find(|(n, _)| n.ends_with("dressed")).unwrap().1;
    assert!(shot.grab_reports.iter().all(|r| r.attached()));
    assert!(shot.placement_reports.iter().all(|r| r.status == mavian_scene::PlacementStatus::Placed));
    assert!(!shot.actors[0].model.parts.is_empty());
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let forearm = drawing.part("sleeve_r").unwrap() as u32 + 1;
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
    arm=Contour('arm',['root','tip'],Path.polygon([(-.04,0),(.04,0),(.24,1),(.16,1)]),fill='#558899',root='body')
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
