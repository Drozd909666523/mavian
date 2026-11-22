use mavian_rig::{DrawKind, Paint, PathCommand, VectorPath};
use mavian_scene::Shot;
use std::path::PathBuf;

fn front(kind: &DrawKind) -> &VectorPath {
    let DrawKind::Contour { keys, .. } = kind else { panic!("contour expected") };
    keys.iter().find(|k| k.yaw == 0.0 && k.pitch == 0.0).and_then(|k| k.path.as_ref()).unwrap()
}

fn fixture(svg: &str, roundtrip: bool) -> Shot {
    let base = std::env::temp_dir().join(format!("mavian-svg-{}-{}", std::process::id(), std::thread::current().name().unwrap_or("api")));
    let svg_file = base.with_extension("svg");
    let exported = base.with_extension("export.svg");
    let script = base.with_extension("py");
    std::fs::write(&svg_file, svg).unwrap();
    let extra = if roundtrip {
        format!(
            "p.to_svg({:?})\nq=Projection.from_svg({:?})\nm2=Model.from_projections('roundtrip',{{'root':None}},{{a:q for a in [0,90,-180,-90]}})\nactors.append(Actor(m2))",
            exported.to_string_lossy(),
            exported.to_string_lossy()
        )
    } else {
        String::new()
    };
    let source = format!(
        "from mavian import *\np=Projection.from_svg({:?})\nm=Model.from_projections('svg',{{'root':None}},{{a:p for a in [0,90,-180,-90]}})\nactors=[Actor(m)]\n{extra}\nshot=Shot(actors=actors)\n",
        svg_file.to_string_lossy()
    );
    std::fs::write(&script, source).unwrap();
    let result = mavian_py::load_file(&script);
    for file in [&svg_file, &exported, &script] {
        let _ = std::fs::remove_file(file);
    }
    result.unwrap().remove(0).1
}

fn document(art: &str) -> String {
    format!(
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="-2 -2 4 4" data-mavian-scale="1" data-mavian-origin="0 0">
<g display="none"><circle data-joint="root" cx="0" cy="0" r="0.01"/></g>{art}</svg>"##
    )
}

#[test]
fn svg_nested_transforms_units_marks_materials_and_export_roundtrip_are_preserved() {
    let svg = r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 200 200">
<g transform="translate(100 200) scale(10 -10)" fill="#abc">
<g display="none"><circle data-joint="root" cx="0" cy="0" r=".1"/></g>
<path id="body" data-bind="root" data-line="0.5" stroke="black" data-depth="0.01" d="m-1-1 2 0 v2 h-2z"/>
</g></svg>"##;
    let shot = fixture(svg, true);
    let a = shot.actors[0].model.drawing.as_ref().unwrap();
    let b = shot.actors[1].model.drawing.as_ref().unwrap();
    for (a, b) in a.parts().iter().zip(b.parts()) {
        assert_eq!(a.style, b.style);
        let (path, other) = (front(&a.kind), front(&b.kind));
        assert_eq!(path, other);
        let expected = [(-0.01, -0.01), (0.01, -0.01), (0.01, 0.01), (-0.01, 0.01)];
        for (p, q) in path.flatten(0.0001).iter().zip(expected) {
            assert!((p.0 - q.0).abs() < 1e-12 && (p.1 - q.1).abs() < 1e-12);
        }
    }
}

#[test]
fn svg_quadratic_smooth_relative_curves_and_compact_arc_flags_become_correct_cubics() {
    let svg = document(
        r##"<path id="quadratic" data-bind="root" fill="none" d="M0 0 q1 2 2 0 t2 0"/>
<path id="cubic" data-bind="root" fill="none" d="M0 0 c1 2 2 2 3 0 s2-2 3 0"/>
<path id="arc" data-bind="root" fill="none" d="M0 0 A1 1 0 011 1"/>"##,
    );
    let shot = fixture(&svg, false);
    let drawing = shot.actors[0].model.drawing.as_ref().unwrap();
    let path = |n: &str| front(&drawing.parts()[drawing.part(n).unwrap()].kind);
    let PathCommand::Cubic(a, b, end) = path("quadratic").commands()[1] else { panic!() };
    assert!((a.0 - 2. / 3.).abs() < 1e-12 && (a.1 + 4. / 3.).abs() < 1e-12);
    assert!((b.0 - 4. / 3.).abs() < 1e-12);
    assert_eq!(end, (2., 0.));
    let PathCommand::Cubic(a, _, end) = path("cubic").commands()[2] else { panic!() };
    assert_eq!(a, (4., 2.));
    assert_eq!(end, (6., 0.));
    let PathCommand::Cubic(a, _, end) = path("arc").commands()[1] else { panic!() };
    assert!((a.0 - 0.5522847498307936).abs() < 1e-12 && a.1.abs() < 1e-12);
    assert_eq!(end, (1., -1.));
    for p in path("arc").flatten(0.00001) {
        assert!((mavian_core::m::hypot(p.0, p.1 + 1.) - 1.).abs() < 0.0003);
    }
}

#[test]
fn unsupported_svg_features_and_missing_bindings_fail_with_file_context() {
    let cases = [
        (r##"<path id="a" d="M0 0L1 0L0 1Z"/>"##, "data-bind"),
        (r##"<path id="a" data-bind="root" d="M0 0L1 0L0 1Z M2 2L3 3"/>"##, "compound"),
        (r##"<path id="a" data-bind="root" fill="url(#gradient)" d="M0 0L1 0L0 1Z"/>"##, "gradients"),
        (r##"<path id="a" data-bind="root" fill-rule="evenodd" d="M0 0L1 0L0 1Z"/>"##, "nonzero"),
        (r##"<g opacity="0.5"><path id="a" data-bind="root" opacity="1" d="M0 0L1 0L0 1Z"/></g>"##, "transparent"),
        (r##"<style>.x{fill:red}</style>"##, "CSS"),
        (r##"<circle data-joint="root" r="1"/>"##, "uniquely"),
    ];
    for (i, (art, expected)) in cases.iter().enumerate() {
        let base = std::env::temp_dir().join(format!("mavian-bad-svg-{}-{i}", std::process::id()));
        let svg_file = base.with_extension("svg");
        let script: PathBuf = base.with_extension("py");
        std::fs::write(&svg_file, document(art)).unwrap();
        std::fs::write(&script, format!("from mavian import *\np=Projection.from_svg({:?})\n", svg_file.to_string_lossy())).unwrap();
        let error = mavian_py::load_file(&script).err().expect("unsupported SVG accepted");
        assert!(error.contains(expected) && error.contains(svg_file.to_string_lossy().as_ref()), "{error}");
        std::fs::remove_file(&svg_file).unwrap();
        std::fs::remove_file(&script).unwrap();
    }
}

#[test]
fn complete_svg_character_roundtrip_retains_bindings_masks_marks_order_and_source_curves() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../assets").canonicalize().unwrap();
    let base = std::env::temp_dir().join(format!("mavian-svg-character-{}", std::process::id()));
    let script = base.with_extension("py");
    let source = format!(
        r#"import sys
sys.path.insert(0,{:?})
from ren import PARENTS,MAIN,pages
PROJECTIONS=pages(MAIN)
from mavian import *
from pathlib import Path
copies={{}}
for angle,p in PROJECTIONS.items():
    filename=Path({:?}+str(angle)+'.svg')
    p.to_svg(filename)
    copies[angle]=Projection.from_svg(filename)
    filename.unlink()
a=Model.from_projections('before',PARENTS,PROJECTIONS)
b=Model.from_projections('after',PARENTS,copies)
shot=Shot(actors=[Actor(a),Actor(b)])
"#,
        root.to_string_lossy(),
        base.to_string_lossy()
    );
    std::fs::write(&script, source).unwrap();
    let result = mavian_py::load_file(&script);
    std::fs::remove_file(&script).unwrap();
    let shot = result.unwrap().remove(0).1;
    let a = &shot.actors[0].model;
    let b = &shot.actors[1].model;
    assert_eq!(a.rig.fk(a.pose("rest").unwrap(), 0., 1.), b.rig.fk(b.pose("rest").unwrap(), 0., 1.));
    let a = a.drawing.as_ref().unwrap();
    let b = b.drawing.as_ref().unwrap();
    assert_eq!(a.parts().len(), b.parts().len());
    for (a, b) in a.parts().iter().zip(b.parts()) {
        assert_eq!(a.name, b.name);
        assert_eq!(a.style, b.style);
        assert_eq!(format!("{:?}", a.kind), format!("{:?}", b.kind));
    }
}

#[test]
fn editor_fill_and_stroke_edits_override_exported_preview_hints() {
    let svg = document(
        r##"<path id="body" data-bind="root" fill="#f00" data-fill="#00ff00" stroke="black"
stroke-width="0.014" data-stroke-width="0.0084" data-line="0.6" d="M0 0L1 0L0 1Z"/>"##,
    );
    let shot = fixture(&svg, false);
    let part = &shot.actors[0].model.drawing.as_ref().unwrap().parts()[0];
    assert_eq!(part.style.fill, Some(Paint::Color([1., 0., 0., 1.])));
    assert_eq!(part.style.line, 1.);
}

#[test]
fn groups_pass_bindings_and_layers_down_and_circles_mark_outline_places() {
    let svg = r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="-2 -2 4 4" data-mavian-scale="1" data-mavian-origin="0 0">
<g display="none"><circle data-joint="root" cx="0" cy="0" r="0.01"/><circle data-joint="tip" cx="0" cy="-1" r="0.01"/></g>
<g data-bind="root tip" data-layer="limb">
  <path id="sleeve" d="M-0.1 0.1 L0.1 0.1 L0.1 -1.1 L-0.1 -1.1 Z"/>
  <path id="stripe" fill="none" stroke="black" stroke-width="0.007" d="M0 0 L0 -1"/>
</g>
<g display="none"><circle data-mark="cuff" data-of="sleeve" cx="0" cy="-1.1" r="0.01"/></g>
</svg>"##;
    let base = std::env::temp_dir().join(format!("mavian-svg-groups-{}", std::process::id()));
    let (svg_file, script) = (base.with_extension("svg"), base.with_extension("py"));
    std::fs::write(&svg_file, svg).unwrap();
    std::fs::write(
        &script,
        format!(
            "from mavian import *\np=Projection.from_svg({:?})\nm=Model.from_projections('g',{{'root':None,'tip':'root'}},{{0:p,90:p}})\nshot=Shot(actors=[Actor(m)])\n",
            svg_file.to_string_lossy()
        ),
    )
    .unwrap();
    let result = mavian_py::load_file(&script);
    std::fs::remove_file(&svg_file).unwrap();
    std::fs::remove_file(&script).unwrap();
    let shot = result.unwrap().remove(0).1;
    let model = &shot.actors[0].model;
    let drawing = model.drawing.as_ref().unwrap();
    let sleeve = &drawing.parts()[drawing.part("sleeve").unwrap()];
    let DrawKind::Contour { bind, keys, .. } = &sleeve.kind else { panic!() };
    assert_eq!(bind.len(), 2);
    assert_eq!(drawing.layer(drawing.part("stripe").unwrap(), &model.rig), "limb");
    let marks = keys[0].path.as_ref().unwrap().marks();
    assert_eq!(marks.len(), 1);
    assert!((marks[0].1.1 - 1.1).abs() < 1e-9, "mark positions are page coordinates relative to the first bound joint");
    // later in the document draws later
    let order = |n: &str| match &drawing.parts()[drawing.part(n).unwrap()].kind {
        DrawKind::Contour { keys, .. } => keys[0].order,
        _ => unreachable!(),
    };
    assert!(order("stripe") > order("sleeve"));
}

#[test]
fn retired_attributes_are_rejected_with_a_hint() {
    let base = std::env::temp_dir().join(format!("mavian-svg-legacy-{}", std::process::id()));
    let (svg_file, script) = (base.with_extension("svg"), base.with_extension("py"));
    std::fs::write(&svg_file, document(r##"<path id="a" data-bind="root" data-covered-by='["b"]' d="M0 0L1 0L0 1Z"/>"##)).unwrap();
    std::fs::write(&script, format!("from mavian import *\np=Projection.from_svg({:?})\n", svg_file.to_string_lossy())).unwrap();
    let error = mavian_py::load_file(&script).err().expect("retired attribute accepted");
    std::fs::remove_file(&svg_file).unwrap();
    std::fs::remove_file(&script).unwrap();
    assert!(error.contains("covered-by") && error.contains("data-bind"), "{error}");
}
