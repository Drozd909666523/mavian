use mavian_core::{ClockKind, Ease, Keys};
use mavian_rig::{DrawKind, DrawPart, DrawStyle, Drawing, Joint, Key, PathCommand as C, Rig, VectorPath};
use mavian_scene::Art;
use std::collections::BTreeMap;
fn drawing() -> std::sync::Arc<Drawing> {
    let rig = Rig::new(vec![Joint::root("root")], &[]).unwrap();
    let path = VectorPath::new(vec![C::Move((0.0, 0.0)), C::Line((1.0, 0.0)), C::Line((0.0, 1.0)), C::Close]).unwrap();
    Drawing::new(
        vec![DrawPart {
            name: "face".into(),
            kind: DrawKind::Contour {
                bind: vec![0],
                view: 0,
                keys: vec![Key::new(0.0, 0.0, Some(path.clone()))],
                morphs: BTreeMap::from([("smile".into(), path.clone())]),
                variants: BTreeMap::from([("open".into(), vec![Key::new(0.0, 0.0, Some(path))])]),
                anchor: None,
            },
            style: DrawStyle::default(),
        }],
        Vec::new(),
        &rig,
    )
    .unwrap()
}
#[test]
fn replacement_changes_exactly_at_its_key_and_defaults_before_the_first_key() {
    let mut art = Art::default();
    art.drawings.insert("face".into(), vec![(1.0, "open".into()), (2.0, "default".into())]);
    art.validate(Some(&drawing())).unwrap();
    for t in [3.0, 2.0, 1.999, 1.0, 0.999, -1.0] {
        assert_eq!(
            art.variant("face", t),
            if t < 1.0 {
                None
            } else if t < 2.0 {
                Some("open")
            } else {
                Some("default")
            }
        );
    }
}
#[test]
fn forms_sample_independently_and_reject_unknown_nonfinite_or_wrong_clock_values() {
    let drawing = drawing();
    let mut art = Art::default();
    art.forms.insert("smile".into(), Keys::new(Ease::Linear).key(0.0, 0.0).key(2.0, 1.0).into());
    art.validate(Some(&drawing)).unwrap();
    assert_eq!(art.forms_at(0.5)["smile"], 0.25);
    art.forms.insert("smile".into(), Keys::new(Ease::Linear).clock(ClockKind::Shot).key(0.0, 0.0).into());
    assert!(art.validate(Some(&drawing)).is_err());
    art.forms.insert("smile".into(), f64::NAN.into());
    assert!(art.validate(Some(&drawing)).is_err());
    art.forms.clear();
    art.forms.insert("unknown".into(), 0.5.into());
    assert!(art.validate(Some(&drawing)).is_err());
    assert!(art.validate(None).is_err());
}
