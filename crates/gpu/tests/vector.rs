use mavian_gpu::{Gpu, Layers};
use std::path::Path;
#[test]
fn projected_contours_morphs_replacements_and_contact_props_match_cpu() {
    let Ok(mut gpu) = Gpu::new(true) else {
        eprintln!("no GPU here, skipping");
        return;
    };
    let cpu = mavian_cpu::Cpu::new();
    for file in ["vector.py", "ren.py"] {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../shots").join(file);
        for (name, mut shot) in mavian_py::load_file(&path).unwrap() {
            // Ren's other variants are more turns and poses of the same pages
            if file == "ren.py" && !["base", "turn8", "poses", "dressed"].contains(&name.as_str()) {
                continue;
            }
            shot.size = (320, 240);
            let tl = shot.timeline();
            let frames = if name.ends_with("turn") || name.ends_with("turn8") || (file == "ren.py" && name == "base") {
                vec![0, 24, 48, 72, 96, 120, 144, 168, 191]
            } else {
                vec![0, 23, 24, 35, 57, 58, 59, 71]
            };
            let frames: std::collections::BTreeSet<_> = frames.into_iter().map(|n| n.min(tl.len() - 1)).collect();
            for n in frames {
                let f = shot.frame(&tl, n);
                let layers = Layers { paint: true, lines: true, ids: false };
                let a = gpu.render(&shot, &f, layers);
                let b = cpu.render(&shot, &f, layers);
                let different =
                    a.as_chunks::<4>().0.iter().zip(b.as_chunks::<4>().0).filter(|(p, q)| (0..3).any(|k| p[k].abs_diff(q[k]) > 24)).count();
                assert!(different <= 30, "{name} frame {n}: {different} visibly differing pixels");
                assert!(a.as_chunks::<4>().0.iter().filter(|p| p[0] < 90).count() > 100, "vector contours must contain visible ink");
                assert_eq!(a, gpu.render(&shot, &f, layers), "isolated frames must repeat");
            }
        }
    }
}
