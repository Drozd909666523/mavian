use mavian_rig::{DrawKind, DrawPart, DrawStyle, Drawing, Joint, Key, PathCommand as C, Rig, VectorPath};
use std::collections::BTreeMap;
fn rig() -> Rig {
    Rig::new(vec![Joint::root("root"), Joint::new("tip", "root", (0.0, 1.0, 0.0))], &[]).unwrap()
}
fn square(r: f64) -> VectorPath {
    VectorPath::new(vec![C::Move((-r, -r)), C::Line((r, -r)), C::Line((r, r)), C::Line((-r, r)), C::Close]).unwrap()
}
fn part(keys: Vec<Key>) -> DrawPart {
    DrawPart {
        name: "box".into(),
        kind: DrawKind::Contour { bind: vec![0], view: 0, keys, morphs: BTreeMap::new(), variants: BTreeMap::new(), anchor: None },
        style: DrawStyle::default(),
    }
}
fn area(p: &[(f64, f64)]) -> f64 {
    p.iter().zip(p.iter().cycle().skip(1)).take(p.len()).map(|(a, b)| a.0 * b.1 - a.1 * b.0).sum::<f64>().abs() * 0.5
}
fn centroid(p: &[(f64, f64)]) -> (f64, f64) {
    let n = p.len() as f64;
    (p.iter().map(|q| q.0).sum::<f64>() / n, p.iter().map(|q| q.1).sum::<f64>() / n)
}
#[test]
fn adaptive_curves_preserve_endpoints_and_collinear_overshoot() {
    let p = VectorPath::new(vec![C::Move((0., 0.)), C::Cubic((0.3, 0.), (1.4, 0.), (1., 0.))]).unwrap();
    let points = p.flatten(0.001);
    assert_eq!(points.first(), Some(&(0., 0.)));
    assert_eq!(points.last(), Some(&(1., 0.)));
    assert!(points.iter().any(|q| q.0 > 1.05), "the overshoot of the control polygon must survive flattening");
}
#[test]
fn a_view_drawn_with_other_nodes_blends_with_the_front_without_shrinking() {
    // the side view is the same square drawn from another start with extra nodes
    let side = VectorPath::new(vec![
        C::Move((0.5, 0.5)),
        C::Line((-0.5, 0.5)),
        C::Line((-0.5, 0.0)),
        C::Line((-0.5, -0.5)),
        C::Line((0.5, -0.5)),
        C::Line((0.5, 0.0)),
        C::Close,
    ])
    .unwrap();
    let d = Drawing::new(vec![part(vec![Key::new(0.0, 0.0, Some(square(0.5))), Key::new(90.0, 0.0, Some(side))])], Vec::new(), &rig()).unwrap();
    for yaw in [0.0, 30.0, 45.0, 60.0, 90.0, -120.0] {
        let s = d.shape(0, yaw, 0.0, &BTreeMap::new(), None).unwrap();
        assert!((area(&s.points) - 1.0).abs() < 0.03, "yaw {yaw}: area {}", area(&s.points));
    }
}
#[test]
fn marks_decide_correspondence_and_must_keep_their_order() {
    let a = square(0.5).clone();
    let a = VectorPath::with_marks(a.commands().to_vec(), vec![("top".into(), (0.0, 0.5)), ("bottom".into(), (0.0, -0.5))]).unwrap();
    let b = VectorPath::with_marks(square(0.5).commands().to_vec(), vec![("top".into(), (0.5, 0.0)), ("bottom".into(), (-0.5, 0.0))]).unwrap();
    let d = Drawing::new(vec![part(vec![Key::new(0.0, 0.0, Some(a.clone())), Key::new(90.0, 0.0, Some(b))])], Vec::new(), &rig()).unwrap();
    // the marked place moves straight from where one view has it to where the other has it
    let s = d.shape(0, 45.0, 0.0, &BTreeMap::new(), None).unwrap();
    assert!(s.points.iter().any(|p| (p.0 - 0.25).abs() < 1e-6 && (p.1 - 0.25).abs() < 1e-6));
    let missing = VectorPath::new(square(0.5).commands().to_vec()).unwrap();
    let err = Drawing::new(vec![part(vec![Key::new(0.0, 0.0, Some(a.clone())), Key::new(90.0, 0.0, Some(missing))])], Vec::new(), &rig());
    assert!(err.unwrap_err().0.contains("marks"));
    let three = |p: [(f64, f64); 3]| {
        VectorPath::with_marks(square(0.5).commands().to_vec(), vec![("a".into(), p[0]), ("b".into(), p[1]), ("c".into(), p[2])]).unwrap()
    };
    let base = three([(0.0, -0.5), (0.5, 0.0), (0.0, 0.5)]);
    let swapped = three([(0.0, -0.5), (0.0, 0.5), (0.5, 0.0)]);
    let err = Drawing::new(vec![part(vec![Key::new(0.0, 0.0, Some(base)), Key::new(90.0, 0.0, Some(swapped))])], Vec::new(), &rig());
    assert!(err.unwrap_err().0.contains("same order"));
}
#[test]
fn absent_views_hide_the_part_past_halfway() {
    let d = Drawing::new(vec![part(vec![Key::new(0.0, 0.0, Some(square(0.1))), Key::new(-180.0, 0.0, None)])], Vec::new(), &rig()).unwrap();
    assert!(d.shape(0, 80.0, 0.0, &BTreeMap::new(), None).is_some());
    assert!(d.shape(0, 100.0, 0.0, &BTreeMap::new(), None).is_none());
    assert!(d.shape(0, -100.0, 0.0, &BTreeMap::new(), None).is_none());
}
#[test]
fn pitch_rows_blend_and_clamp() {
    let low = square(0.5);
    let high = square(0.5).map(|p| (p.0, p.1 * 0.5 + 1.0));
    let d = Drawing::new(vec![part(vec![Key::new(0.0, 0.0, Some(low)), Key::new(0.0, 60.0, Some(high))])], Vec::new(), &rig()).unwrap();
    let mid = d.shape(0, 0.0, 30.0, &BTreeMap::new(), None).unwrap();
    assert!((centroid(&mid.points).1 - 0.5).abs() < 1e-6);
    let above = d.shape(0, 10.0, 89.0, &BTreeMap::new(), None).unwrap();
    assert!((centroid(&above.points).1 - 1.0).abs() < 1e-6);
}
#[test]
fn bones_come_from_the_rig_rest_pose_seen_in_each_view() {
    let rig = Rig::new(vec![Joint::root("root"), Joint::new("tip", "root", (0.3, 1.0, 0.4))], &[]).unwrap();
    let mut p = part(vec![Key::new(0.0, 0.0, Some(square(0.1))), Key::new(90.0, 0.0, Some(square(0.1)))]);
    if let DrawKind::Contour { bind, .. } = &mut p.kind {
        *bind = vec![0, 1];
    }
    let d = Drawing::new(vec![p], Vec::new(), &rig).unwrap();
    let front = d.shape(0, 0.0, 0.0, &BTreeMap::new(), None).unwrap();
    let side = d.shape(0, 90.0, 0.0, &BTreeMap::new(), None).unwrap();
    assert!((front.bones[1].0 - 0.3).abs() < 1e-9 && (front.bones[1].1 - 1.0).abs() < 1e-9);
    // seen from the right, depth z shows at page x = -z
    assert!((side.bones[1].0 + 0.4).abs() < 1e-9);
}
#[test]
fn morphs_add_by_weight_and_replacements_swap_the_drawing() {
    let mut p = part(vec![Key::new(0.0, 0.0, Some(square(0.5)))]);
    if let DrawKind::Contour { morphs, variants, .. } = &mut p.kind {
        morphs.insert("grow".into(), square(1.0));
        variants.insert("dot".into(), vec![Key::new(0.0, 0.0, Some(square(0.05)))]);
    }
    let d = Drawing::new(vec![p], Vec::new(), &rig()).unwrap();
    let grown = d.shape(0, 0.0, 0.0, &BTreeMap::from([("grow".to_string(), 0.5)]), None).unwrap();
    assert!((area(&grown.points) - 2.25).abs() < 0.03);
    let dot = d.shape(0, 0.0, 0.0, &BTreeMap::new(), Some("dot")).unwrap();
    assert!(area(&dot.points) < 0.011);
}
#[test]
fn invalid_parts_fail_before_rendering() {
    let r = rig();
    let make = |f: &dyn Fn(&mut DrawPart)| {
        let mut p = part(vec![Key::new(0.0, 0.0, Some(square(0.5)))]);
        f(&mut p);
        Drawing::new(vec![p], Vec::new(), &r)
    };
    assert!(make(&|p| if let DrawKind::Contour { bind, .. } = &mut p.kind { *bind = vec![7] }).is_err());
    assert!(make(&|p| if let DrawKind::Contour { keys, .. } = &mut p.kind { keys[0].path = None }).is_err());
    assert!(make(&|p| if let DrawKind::Contour { keys, .. } = &mut p.kind { keys.push(Key::new(180.0, 0.0, None)); keys.push(Key::new(-180.0, 0.0, None)) }).is_err());
    assert!(make(&|p| p.style.clip = Some("box".into())).is_err());
    assert!(make(&|p| p.style.grip = true).is_ok());
    assert!(make(&|p| { p.style.grip = true; if let DrawKind::Contour { bind, .. } = &mut p.kind { *bind = vec![0, 1] } }).is_err());
    let open = VectorPath::new(vec![C::Move((0., 0.)), C::Line((1., 0.))]).unwrap();
    assert!(make(&|p| if let DrawKind::Contour { keys, .. } = &mut p.kind { keys[0].path = Some(open.clone()) }).is_err(), "filled parts must be closed");
    let ribbon = DrawPart { name: "arm".into(), kind: DrawKind::Ribbon { joints: vec![0, 1], widths: vec![0.1, -0.1] }, style: DrawStyle::default() };
    assert!(Drawing::new(vec![ribbon], Vec::new(), &r).is_err());
    assert!(Drawing::new(vec![part(vec![Key::new(0.0, 0.0, Some(square(0.5)))])], vec![("box".into(), "box".into())], &r).is_err());
}

#[test]
fn a_share_of_a_rotation_keeps_its_axis_and_scales_its_angle() {
    use mavian_core::{Mat3, v3};
    use mavian_rig::partial_rotation;
    let r = Mat3::rot_z(150.0) * Mat3::rot_x(30.0);
    let close = |a: &Mat3, b: &Mat3| a.0.iter().flatten().zip(b.0.iter().flatten()).all(|(x, y)| (x - y).abs() < 1e-9);
    assert!(close(&partial_rotation(&r, 0.0), &Mat3::IDENT));
    assert!(close(&partial_rotation(&r, 1.0), &r));
    let half = partial_rotation(&r, 0.5);
    assert!(close(&(half * half), &r), "two halves make the whole turn");
    let back = partial_rotation(&r, -1.0);
    assert!(close(&(back * r), &Mat3::IDENT), "a negative share turns back");
    // a half turn still has an axis
    let flip = Mat3::rot_y(180.0);
    let q = partial_rotation(&flip, 0.5);
    assert!(close(&(q * q), &flip));
    let p = q * v3(1.0, 0.0, 0.0);
    assert!(p.y.abs() < 1e-9 && (p.x.abs() < 1e-9) && (p.z.abs() - 1.0).abs() < 1e-9);
}

#[test]
fn a_bent_limb_keeps_its_thickness_at_the_joint() {
    use mavian_rig::{Anchor, skin};
    // a straight limb 2 long, 0.2 thick, bones along y; bent 90 degrees at the middle
    let bones = vec![(0.0, 2.0), (0.0, 1.0), (0.0, 0.0)];
    let anchors = vec![Anchor { x: 0.0, y: -2.0, scale: 1.0 }, Anchor { x: 0.0, y: -1.0, scale: 1.0 }, Anchor { x: 1.0, y: -1.0, scale: 1.0 }];
    // points on both sides of the joint, 0.1 from the axis
    let points = vec![(0.1, 1.0), (-0.1, 1.0)];
    let placed = skin(&points, &bones, &anchors, 1.0);
    let joint = (0.0, -1.0);
    for q in placed {
        let r = mavian_core::m::hypot(q.0 - joint.0, q.1 - joint.1);
        assert!((r - 0.1).abs() < 1e-6, "a point beside the joint stays 0.1 from it (blended positions pinch to 0.07)");
    }
}

#[test]
fn only_corners_that_posing_made_are_softened() {
    use mavian_rig::soften_new_corners;
    // a square drawn with sharp corners stays square
    let mut square: Vec<(f64, f64)> = Vec::new();
    for k in 0..40 {
        let t = k as f64 / 10.0;
        square.push(match k / 10 { 0 => (t, 0.0), 1 => (1.0, t - 1.0), 2 => (3.0 - t, 1.0), _ => (0.0, 4.0 - t) });
    }
    let mut placed = square.clone();
    soften_new_corners(&mut placed, &square, true);
    assert_eq!(placed, square, "drawn corners stay");
    // a straight line drawn smooth, placed with a kink, gets softer
    let line: Vec<(f64, f64)> = (0..30).map(|k| (k as f64 * 0.1, 0.0)).collect();
    let mut kinked: Vec<(f64, f64)> = line.iter().map(|p| (p.0, if p.0 > 1.45 { (p.0 - 1.5) * 1.5 } else { 0.0 })).collect();
    let before = kinked.clone();
    soften_new_corners(&mut kinked, &line, false);
    assert!(kinked[15].1 > before[15].1 + 1e-4, "the kink's apex moves towards its neighbours");
}

fn inside_any(polygons: &[Vec<(f64, f64)>], p: (f64, f64)) -> bool {
    polygons.iter().any(|poly| {
        let mut c = false;
        for i in 0..poly.len() {
            let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
            if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) {
                c = !c;
            }
        }
        c
    })
}

#[test]
fn a_foreshortened_sleeve_is_a_tube_open_at_its_end() {
    use mavian_rig::Anchor;
    // a sleeve 0.2 wide over the upper 0.6 of an arm of two bones 1 long each
    let rig = Rig::new(vec![Joint::root("a"), Joint::new("b", "a", (0.0, -1.0, 0.0)), Joint::new("c", "b", (0.0, -1.0, 0.0))], &[]).unwrap();
    let sleeve = VectorPath::new(vec![C::Move((-0.1, 0.0)), C::Line((-0.1, -0.6)), C::Line((0.1, -0.6)), C::Line((0.1, 0.0)), C::Close]).unwrap();
    let part = DrawPart {
        name: "sleeve".into(),
        kind: DrawKind::Contour { bind: vec![0, 1, 2], view: 0, keys: vec![Key::new(0.0, 0.0, Some(sleeve))], morphs: BTreeMap::new(), variants: BTreeMap::new(), anchor: None },
        style: DrawStyle::default(),
    };
    let d = Drawing::new(vec![part], Vec::new(), &rig).unwrap();
    let s = d.shape(0, 0.0, 0.0, &BTreeMap::new(), None).unwrap();
    assert!(s.limb);
    // the upper arm points almost at the viewer: it projects to a fifth of its length
    let anchors = [Anchor { x: 0.0, y: 0.0, scale: 1.0 }, Anchor { x: 0.0, y: 0.2, scale: 1.0 }, Anchor { x: 0.0, y: 1.2, scale: 1.0 }];
    let flat = s.limb_fill(&anchors, 1.0, &[], &|_| {}).unwrap();
    let towards = s.limb_fill(&anchors, 1.0, &[0.98, 0.0], &|_| {}).unwrap();
    let away = s.limb_fill(&anchors, 1.0, &[-0.98, 0.0], &|_| {}).unwrap();
    // squeezed along the bone the drawing is 0.12 long; as a tube it is round
    assert!(!inside_any(&flat.pieces, (0.0, -0.06)) && !inside_any(&flat.pieces, (0.0, 0.18)));
    for fill in [&towards, &away] {
        assert!(inside_any(&fill.pieces, (0.0, -0.06)) && inside_any(&fill.pieces, (0.0, 0.18)), "round seen end-on");
        assert!(!inside_any(&fill.pieces, (0.0, 0.25)), "no longer than the tube");
    }
    // its end ahead of the arm's: open where it comes towards the viewer
    assert!(flat.openings.is_empty() && away.openings.is_empty());
    assert_eq!(towards.openings.len(), 1);
    // the far arc of its edge: towards the shoulder from the end, a rim in
    let far = &towards.openings[0].far;
    let (lo, hi) = far.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.1), b.max(p.1)));
    let wide = far.iter().map(|p| p.0.abs()).fold(0.0, f64::max);
    assert!(lo > 0.02 && hi < 0.125 && (0.07..0.09).contains(&wide), "{lo} {hi} {wide}");
}

#[test]
fn a_bent_limb_fills_like_a_round_joined_stroke() {
    use mavian_rig::Anchor;
    // a limb 2 long and 0.2 thick on three joints, bent 90 degrees at the middle
    let rig = Rig::new(vec![Joint::root("a"), Joint::new("b", "a", (0.0, -1.0, 0.0)), Joint::new("c", "b", (0.0, -1.0, 0.0))], &[]).unwrap();
    let limb = VectorPath::new(vec![C::Move((-0.1, 0.0)), C::Line((-0.1, -2.0)), C::Line((0.1, -2.0)), C::Line((0.1, 0.0)), C::Close]).unwrap();
    let part = DrawPart {
        name: "limb".into(),
        kind: DrawKind::Contour { bind: vec![0, 1, 2], view: 0, keys: vec![Key::new(0.0, 0.0, Some(limb))], morphs: BTreeMap::new(), variants: BTreeMap::new(), anchor: None },
        style: DrawStyle::default(),
    };
    let d = Drawing::new(vec![part], Vec::new(), &rig).unwrap();
    let s = d.shape(0, 0.0, 0.0, &BTreeMap::new(), None).unwrap();
    assert!(s.limb);
    // screen, y down: down to the elbow, then to the right
    let anchors = [Anchor { x: 0.0, y: 0.0, scale: 1.0 }, Anchor { x: 0.0, y: 1.0, scale: 1.0 }, Anchor { x: 1.0, y: 1.0, scale: 1.0 }];
    let polygons = s.limb_fill(&anchors, 1.0, &[], &|_| {}).unwrap().pieces;
    let inside = |p: (f64, f64)| {
        polygons.iter().any(|poly| {
            let mut c = false;
            for i in 0..poly.len() {
                let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) {
                    c = !c;
                }
            }
            c
        })
    };
    assert!(inside((-0.06, 1.06)), "the outside of the bend is round and filled");
    assert!(inside((0.0, 0.5)) && inside((0.5, 1.0)), "both halves are there");
    assert!(!inside((0.05, 1.5)), "the upper half does not stick past the joint");
    assert!(!inside((-0.09, 1.09)), "the outside corner is round, not mitred");
}
