//! Boolean screen-space masks for assembled vector drawings. Depth remains an
//! attribute of the subject; a garment mask never changes a motion anchor.
use super::*;
type P = [f64; 3];
fn cross(a: Point2, b: Point2) -> f64 {
    a.0 * b.1 - a.1 * b.0
}
fn xy(p: P) -> Point2 {
    (p[0], p[1])
}
fn area(p: &[P]) -> f64 {
    p.iter().zip(p.iter().cycle().skip(1)).take(p.len()).map(|(a, b)| a[0] * b[1] - a[1] * b[0]).sum()
}
fn half(poly: &[P], a: P, z: P, sign: f64, inside: bool) -> Vec<P> {
    if poly.is_empty() {
        return Vec::new();
    }
    let d = sub(xy(z), xy(a));
    let distance = |p: P| cross(d, sub(xy(p), xy(a))) * sign;
    let mut out = Vec::new();
    let mut prev = *poly.last().unwrap();
    let mut dp = distance(prev);
    let mut was = if inside { dp >= 0.0 } else { dp <= 0.0 };
    for &p in poly {
        let v = distance(p);
        let yes = if inside { v >= 0.0 } else { v <= 0.0 };
        if was != yes {
            let t = dp / (dp - v);
            out.push(std::array::from_fn(|i| prev[i] + (p[i] - prev[i]) * t));
        }
        if yes {
            out.push(p);
        }
        prev = p;
        dp = v;
        was = yes;
    }
    out
}
fn overlaps(a: &[P], b: &[P]) -> bool {
    (0..2).all(|i| {
        a.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min) <= b.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max)
            && b.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min) <= a.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max)
    })
}
fn intersection(mut poly: Vec<P>, mask: &[P; 3]) -> Vec<P> {
    let sign = area(mask).signum();
    for i in 0..3 {
        poly = half(&poly, mask[i], mask[(i + 1) % 3], sign, true);
    }
    poly
}
fn inside(p: Point2, triangles: &[[P; 3]]) -> bool {
    triangles.iter().any(|t| {
        let sign = area(t).signum();
        (0..3).all(|i| cross(sub(xy(t[(i + 1) % 3]), xy(t[i])), sub(p, xy(t[i]))) * sign >= -1e-5)
    })
}
pub(super) fn apply(
    b: &mut Builder,
    drawing: &mavian_rig::Drawing,
    ids: &[Vec<u32>],
    first_vertex: usize,
    first_curve: usize,
    top: &mut Vec<Vertex>,
    first_top: usize,
) {
    let cam = b.cam;
    let mut raw = BTreeMap::<u32, Vec<[P; 3]>>::new();
    for t in b.out[first_vertex..].as_chunks::<3>().0.iter().chain(top[first_top..].as_chunks::<3>().0) {
        let points: Option<Vec<_>> = t
            .iter()
            .map(|v| cam.project(Vec3 { x: v.pos[0] as f64, y: v.pos[1] as f64, z: v.pos[2] as f64 }).map(|p| [p.x, p.y, 1.0 / p.depth]))
            .collect();
        if let Some(p) = points {
            let triangle = [p[0], p[1], p[2]];
            if area(&triangle).abs() > 1e-7 {
                raw.entry(t[0].id).or_default().push(triangle);
            }
        }
    }
    let specs: BTreeMap<_, _> = drawing.parts().iter().enumerate().map(|(i, p)| (ids[i][0], &p.style)).collect();
    // A mask that is itself clipped (an iris in an eye clipped to the head)
    // masks with what remains of it: resolve clips along their chains first.
    let mut shapes = raw.clone();
    for _ in 0..4 {
        let mut next = shapes.clone();
        for (i, part) in drawing.parts().iter().enumerate() {
            let Some(name) = &part.style.clip else { continue };
            let mask = shapes.get(&ids[drawing.part(name).unwrap()][0]).cloned().unwrap_or_default();
            let own = raw.get(&ids[i][0]).cloned().unwrap_or_default();
            let clipped: Vec<[P; 3]> = own
                .into_iter()
                .flat_map(|t| {
                    let poly = t.to_vec();
                    mask.iter().filter(|m| overlaps(&poly, *m)).map(|m| intersection(poly.clone(), m)).collect::<Vec<_>>()
                })
                .filter(|p| p.len() >= 3)
                .flat_map(|p| (1..p.len() - 1).map(move |k| [p[0], p[k], p[k + 1]]).collect::<Vec<_>>())
                .filter(|t| area(t).abs() > 1e-7)
                .collect();
            next.insert(ids[i][0], clipped);
        }
        shapes = next;
    }
    let masks = |name: &str| shapes.get(&ids[drawing.part(name).unwrap()][0]).map(Vec::as_slice).unwrap_or(&[]);
    let convert = |vertices: Vec<Vertex>| {
        let mut out = Vec::new();
        for t in vertices.as_chunks::<3>().0 {
            let style = specs[&t[0].id];
            if style.clip.is_none() {
                out.extend_from_slice(t);
                continue;
            }
            let points: Option<Vec<_>> = t
                .iter()
                .map(|v| cam.project(Vec3 { x: v.pos[0] as f64, y: v.pos[1] as f64, z: v.pos[2] as f64 }).map(|p| [p.x, p.y, 1.0 / p.depth]))
                .collect();
            let Some(points) = points else { continue };
            let mut pieces = vec![points];
            if let Some(name) = &style.clip {
                pieces = pieces
                    .into_iter()
                    .flat_map(|p| {
                        let mut result = Vec::new();
                        for m in masks(name) {
                            if overlaps(&p, m) {
                                result.push(intersection(p.clone(), m));
                            }
                        }
                        result
                    })
                    .filter(|p| p.len() >= 3 && area(p).abs() > 1e-7)
                    .collect();
            }
            for p in pieces {
                for i in 1..p.len() - 1 {
                    if area(&[p[0], p[i], p[i + 1]]).abs() <= 1e-7 {
                        continue;
                    }
                    for point in [p[0], p[i], p[i + 1]] {
                        let world = cam.unproject(point[0], point[1], 1.0 / point[2]);
                        out.push(Vertex { pos: [world.x as f32, world.y as f32, world.z as f32], id: t[0].id });
                    }
                }
            }
        }
        out
    };
    let vertices = b.out.split_off(first_vertex);
    b.out.extend(convert(vertices));
    let vertices = top.split_off(first_top);
    top.extend(convert(vertices));
    // A part clipped to another (the lips to the face) lies inside it, so on
    // the figure's outline it never covers the line of that part or of the
    // parts seamlessly joined to it: where that line runs under it (the lips
    // reaching the profile), the line comes just in front of it.
    let names: BTreeMap<u32, &str> = drawing.parts().iter().enumerate().map(|(i, p)| (ids[i][0], p.name.as_str())).collect();
    let over: Vec<(&str, &Vec<[P; 3]>)> = drawing
        .parts()
        .iter()
        .enumerate()
        .filter_map(|(i, part)| Some((part.style.clip.as_deref()?, shapes.get(&ids[i][0])?)))
        .collect();
    let mut curves = b.curves.split_off(first_curve);
    for c in curves.iter_mut() {
        let own = names.get(&c.id).copied().unwrap_or("");
        let root = specs[&c.id].root.as_deref();
        for (target, tris) in &over {
            if own != *target && root != Some(*target) {
                continue;
            }
            // the target and the parts joined to it, for "outside the figure"
            let body: Vec<&[[P; 3]]> = drawing
                .parts()
                .iter()
                .enumerate()
                .filter(|(_, p)| p.name == *target || p.style.root.as_deref() == Some(*target))
                .filter_map(|(i, _)| raw.get(&ids[i][0]).map(Vec::as_slice))
                .collect();
            let screen: Vec<Option<(f64, f64, f64)>> = c.points.iter().map(|p| cam.project(*p).map(|q| (q.x, q.y, q.depth))).collect();
            let n = screen.len();
            for i in 0..n {
                let Some((x, y, depth)) = screen[i] else { continue };
                let (px, py, _) = screen[(i + n - 1) % n].unwrap_or((x, y, depth));
                let (nx, ny, _) = screen[(i + 1) % n].unwrap_or((x, y, depth));
                let (dx, dy) = (nx - px, ny - py);
                let l = (dx * dx + dy * dy).sqrt();
                if l < 1e-9 {
                    continue;
                }
                let off = (-dy / l * 1.5, dx / l * 1.5);
                let outside = [(x + off.0, y + off.1), (x - off.0, y - off.1)].iter().any(|q| !body.iter().any(|t| inside(*q, t)));
                if !outside {
                    continue;
                }
                // the nearest depth of the clipped part near this point (a
                // stroke's width around it)
                let mut nearest: Option<f64> = None;
                for q in [(x, y), (x + off.0 * 2.0, y + off.1 * 2.0), (x - off.0 * 2.0, y - off.1 * 2.0)] {
                    for t in tris.iter() {
                        let det = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1]);
                        if det.abs() < 1e-12 {
                            continue;
                        }
                        let u = ((q.0 - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (q.1 - t[0][1])) / det;
                        let v = ((t[1][0] - t[0][0]) * (q.1 - t[0][1]) - (q.0 - t[0][0]) * (t[1][1] - t[0][1])) / det;
                        if u < -1e-6 || v < -1e-6 || u + v > 1.0 + 1e-6 {
                            continue;
                        }
                        // third coordinate is 1 / depth, linear on screen
                        let d = 1.0 / (t[0][2] + (t[1][2] - t[0][2]) * u + (t[2][2] - t[0][2]) * v);
                        nearest = Some(nearest.map_or(d, |m: f64| m.min(d)));
                    }
                }
                if let Some(d) = nearest
                    && d < depth + 1e-3
                {
                    c.points[i] = cam.unproject(x, y, d - (depth - d).abs().max(1e-3));
                }
            }
        }
    }
    for c in curves {
        let style = specs[&c.id];
        if style.clip.is_none() {
            b.curves.push(c);
            continue;
        }
        let hidden: Vec<_> = c
            .points
            .iter()
            .map(|p| {
                cam.project(*p).is_none_or(|p| {
                    let point = (p.x, p.y);
                    style.clip.as_ref().is_some_and(|n| !inside(point, masks(n)))
                })
            })
            .collect();
        if !hidden.iter().any(|h| *h) {
            b.curves.push(c);
            continue;
        }
        let n = c.points.len();
        if n == 0 {
            continue;
        }
        let start = if c.closed { hidden.iter().position(|h| *h).unwrap() + 1 } else { 0 };
        let mut run = Vec::new();
        for k in 0..=n {
            let i = (start + k) % n;
            if k < n && !hidden[i] {
                run.push(c.points[i]);
            } else if !run.is_empty() {
                if run.len() > 1 {
                    let mut piece = c.clone();
                    piece.points = std::mem::take(&mut run);
                    piece.closed = false;
                    piece.taper.clear();
                    b.curves.push(piece);
                } else {
                    run.clear();
                }
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn clipping_keeps_only_the_overlap_with_the_mask() {
        let subject = vec![[0., 0., 1.], [2., 0., 1.], [0., 2., 1.]];
        let mask = [[0., 0., 2.], [1., 0., 2.], [0., 1., 2.]];
        let overlap = intersection(subject, &mask);
        assert!((area(&overlap).abs() - 1.).abs() < 1e-9);
        assert!(overlaps(&overlap, &mask));
    }
}
