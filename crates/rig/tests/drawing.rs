use mavian_rig::{DrawKind, DrawPart, DrawStyle, Drawing, Joint, PathCommand as C, Rig, VectorPath};
use std::collections::BTreeMap;
fn rig() -> Rig {
    Rig::new(vec![Joint::root("root"), Joint::new("tip", "root", (0.0, 1.0, 0.0))], &[]).unwrap()
}
fn triangle() -> VectorPath {
    VectorPath::new(vec![C::Move((0.0, 0.0)), C::Line((1.0, 0.0)), C::Line((0.0, 1.0)), C::Close]).unwrap()
}
fn contour() -> DrawPart {
    DrawPart {
        name: "body".into(),
        kind: DrawKind::Contour { joint: 0, end: Some(1), orient: None, path: triangle(), morphs: BTreeMap::new(), variants: BTreeMap::new() },
        style: DrawStyle::default(),
    }
}
#[test]
fn adaptive_curves_preserve_endpoints_and_collinear_overshoot() {
    let p = VectorPath::new(vec![C::Move((0.0, 0.0)), C::Cubic((2.0, 0.0), (-1.0, 0.0), (1.0, 0.0))]).unwrap();
    let points = p.flatten(0.001);
    assert!(points.len() > 4);
    assert_eq!(points[0], (0.0, 0.0));
    assert_eq!(points.last(), Some(&(1.0, 0.0)));
    let looped = VectorPath::new(vec![C::Move((0.0, 0.0)), C::Cubic((1.0, 1.0), (-1.0, 1.0), (0.0, 0.0)), C::Close]).unwrap();
    assert!(looped.flatten(0.001).iter().any(|p| p.1 > 0.7));
}
#[test]
fn morphs_move_control_points_and_discrete_replacements_allow_new_topology() {
    let mut part = contour();
    let target = VectorPath::new(vec![C::Move((0.0, 0.0)), C::Line((2.0, 0.0)), C::Line((0.0, 1.0)), C::Close]).unwrap();
    if let DrawKind::Contour { morphs, .. } = &mut part.kind {
        morphs.insert("wide".into(), target);
    }
    let forms = BTreeMap::from([("wide".into(), 0.25)]);
    let p = part.path(&forms, None).unwrap();
    assert_eq!(p.commands()[0], C::Move((0.0, 0.0)));
    assert_eq!(p.commands()[1], C::Line((1.25, 0.0)));
    let replacement =
        VectorPath::new(vec![C::Move((0.0, 0.0)), C::Cubic((0.0, 1.0), (1.0, 1.0), (1.0, 0.0)), C::Line((0.0, 0.0)), C::Close]).unwrap();
    if let DrawKind::Contour { variants, .. } = &mut part.kind {
        variants.insert("curved".into(), replacement);
    }
    assert!(Drawing::new(vec![part.clone()], Vec::new(), &rig()).is_err());
    if let DrawKind::Contour { morphs, .. } = &mut part.kind {
        morphs.clear();
    }
    let drawing = Drawing::new(vec![part.clone()], Vec::new(), &rig()).unwrap();
    assert_ne!(part.path(&BTreeMap::new(), None), part.path(&BTreeMap::new(), Some("curved")));
    assert_eq!(drawing.parts().len(), 1);
}
#[test]
fn invalid_paths_bindings_and_overlap_rules_fail_before_rendering() {
    assert!(VectorPath::new(vec![C::Line((0.0, 0.0)), C::Line((1.0, 0.0))]).is_err());
    assert!(VectorPath::new(vec![C::Move((f64::NAN, 0.0)), C::Line((1.0, 0.0))]).is_err());
    let mut part = contour();
    if let DrawKind::Contour { joint, .. } = &mut part.kind {
        *joint = 99;
    }
    assert!(Drawing::new(vec![part], Vec::new(), &rig()).is_err());
    assert!(Drawing::new(vec![contour()], vec![("body".into(), "missing".into())], &rig()).is_err());
    let part = DrawPart { name: "arm".into(), kind: DrawKind::Ribbon { joints: vec![0, 1], widths: vec![0.1, -0.1] }, style: DrawStyle::default() };
    assert!(Drawing::new(vec![part], Vec::new(), &rig()).is_err());
}
#[test]
fn angular_paths_interpolate_cyclically_and_reject_incompatible_keys() {
    let mut p = contour();
    let base = triangle();
    let target = VectorPath::new(vec![C::Move((0., 0.)), C::Line((2., 0.)), C::Line((0., 1.)), C::Close]).unwrap();
    p.style.view = Some(mavian_rig::DrawView {
        joint: 0,
        paths: BTreeMap::from([(90, target.clone()), (-180, base)]),
        visible: None,
        presence: BTreeMap::new(),
        over: BTreeMap::new(),
    });
    assert_eq!(p.view_path(&BTreeMap::new(), None, 45.).unwrap().commands()[1], C::Line((1.5, 0.)));
    assert_eq!(p.view_path(&BTreeMap::new(), None, 90.).unwrap(), target);
    let a = p.view_path(&BTreeMap::new(), None, 179.999).unwrap();
    let b = p.view_path(&BTreeMap::new(), None, -179.999).unwrap();
    let x = |p: VectorPath| if let C::Line((x, _)) = p.commands()[1] { x } else { panic!() };
    assert!((x(a) - x(b)).abs() < 0.0001);
    p.style.view.as_mut().unwrap().paths.insert(45, VectorPath::new(vec![C::Move((0., 0.)), C::Line((1., 0.))]).unwrap());
    assert!(Drawing::new(vec![p], Vec::new(), &rig()).is_err());
}
#[test]
fn mirrored_angular_winding_is_rejected_instead_of_collapsing_between_keys() {
    let mut p = contour();
    let mirrored = VectorPath::new(vec![C::Move((0., 0.)), C::Line((-1., 0.)), C::Line((0., 1.)), C::Close]).unwrap();
    p.style.view = Some(mavian_rig::DrawView {
        joint: 0,
        paths: BTreeMap::from([(90, mirrored)]),
        visible: None,
        presence: BTreeMap::new(),
        over: BTreeMap::new(),
    });
    assert!(Drawing::new(vec![p], Vec::new(), &rig()).unwrap_err().0.contains("winding"));
}
#[test]
fn facial_landmarks_need_a_valid_point_frame_and_finite_offsets() {
    let mut p = contour();
    p.style.landmark = Some([0.0, 0.0, 0.15]);
    assert!(Drawing::new(vec![p.clone()], Vec::new(), &rig()).unwrap_err().0.contains("landmarks"));
    p.name = "child".into();
    p.style.frame = Some("body".into());
    assert!(Drawing::new(vec![contour(), p.clone()], Vec::new(), &rig()).unwrap_err().0.contains("point-anchored"));
    let mut parent = contour();
    if let DrawKind::Contour { end, .. } = &mut parent.kind {
        *end = None;
    }
    assert!(Drawing::new(vec![parent.clone(), p.clone()], Vec::new(), &rig()).is_ok());
    p.style.landmark = Some([0.0, f64::NAN, 0.0]);
    assert!(Drawing::new(vec![parent, p], Vec::new(), &rig()).is_err());
}

#[test]
fn grip_drawings_reject_spans_shared_frames_and_explicit_orientation() {
    let mut p = contour();
    p.style.grip = true;
    assert!(Drawing::new(vec![p.clone()], Vec::new(), &rig()).unwrap_err().0.contains("grip drawings"));
    if let DrawKind::Contour { end, .. } = &mut p.kind {
        *end = None;
    }
    assert!(Drawing::new(vec![p.clone()], Vec::new(), &rig()).is_ok());
    if let DrawKind::Contour { orient, .. } = &mut p.kind {
        *orient = Some([0, 1]);
    }
    assert!(Drawing::new(vec![p], Vec::new(), &rig()).is_err());
    let mut p = contour();
    p.name = "child".into();
    p.style.grip = true;
    p.style.frame = Some("body".into());
    if let DrawKind::Contour { end, .. } = &mut p.kind {
        *end = None;
    }
    assert!(Drawing::new(vec![contour(), p], Vec::new(), &rig()).is_err());
}

#[test]
fn projection_presence_and_layer_rules_sample_cyclically() {
    let mut part = contour();
    let view = mavian_rig::DrawView {
        joint: 0,
        paths: BTreeMap::new(),
        visible: None,
        presence: BTreeMap::from([(-180, 0.), (-90, 0.), (0, 1.), (90, 0.)]),
        over: BTreeMap::from([(-180, vec!["rear".into()]), (0, vec!["front".into()])]),
    };
    assert_eq!(view.visibility(0.), 1.);
    assert_eq!(view.visibility(45.), 0.5);
    assert_eq!(view.visibility(-45.), 0.5);
    assert_eq!(view.visibility(179.9), 0.);
    assert_eq!(view.over_at(179.9), ["rear"]);
    assert_eq!(view.over_at(-179.9), ["rear"]);
    part.style.view = Some(view);
    assert!(Drawing::new(vec![part.clone()], Vec::new(), &rig()).unwrap_err().0.contains("view anchors"));
    let view = part.style.view.as_mut().unwrap();
    view.over.clear();
    view.presence.insert(0, f64::NAN);
    assert!(Drawing::new(vec![part], Vec::new(), &rig()).is_err());
}
