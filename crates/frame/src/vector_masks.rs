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
fn subtract(poly: Vec<P>, mask: &[P; 3]) -> Vec<Vec<P>> {
    if !overlaps(&poly, mask) {
        return vec![poly];
    }
    let sign = area(mask).signum();
    let mut remaining = poly;
    let mut out = Vec::new();
    for i in 0..3 {
        let outside = half(&remaining, mask[i], mask[(i + 1) % 3], sign, false);
        if outside.len() >= 3 && area(&outside).abs() > 1e-7 {
            out.push(outside);
        }
        remaining = half(&remaining, mask[i], mask[(i + 1) % 3], sign, true);
        if remaining.len() < 3 {
            break;
        }
    }
    out
}
fn inside(p: Point2, triangles: &[[P; 3]]) -> bool {
    triangles.iter().any(|t| {
        let sign = area(t).signum();
        (0..3).all(|i| cross(sub(xy(t[(i + 1) % 3]), xy(t[i])), sub(p, xy(t[i]))) * sign >= -1e-5)
    })
}
pub(super) fn apply(
    b: &mut Builder,
    actor: &mavian_scene::Actor,
    ids: &[Vec<u32>],
    first_vertex: usize,
    first_curve: usize,
    top: &mut Vec<Vertex>,
    first_top: usize,
) {
    let drawing = actor.model.drawing.as_ref().unwrap();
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
    let masks = |name: &str| raw.get(&ids[drawing.part(name).unwrap()][0]).map(Vec::as_slice).unwrap_or(&[]);
    let convert = |vertices: Vec<Vertex>| {
        let mut out = Vec::new();
        for t in vertices.as_chunks::<3>().0 {
            let style = specs[&t[0].id];
            if style.clip.is_none() && style.covered_by.is_empty() {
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
            for name in &style.covered_by {
                for mask in masks(name) {
                    pieces = pieces.into_iter().flat_map(|p| subtract(p, mask)).collect();
                }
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
    let curves = b.curves.split_off(first_curve);
    for c in curves {
        let style = specs[&c.id];
        if style.clip.is_none() && style.covered_by.is_empty() {
            b.curves.push(c);
            continue;
        }
        let hidden: Vec<_> = c
            .points
            .iter()
            .map(|p| {
                cam.project(*p).is_none_or(|p| {
                    let point = (p.x, p.y);
                    style.clip.as_ref().is_some_and(|n| !inside(point, masks(n))) || style.covered_by.iter().any(|n| inside(point, masks(n)))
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
    fn convex_subtraction_preserves_subject_area_outside_the_mask() {
        let subject = vec![[0., 0., 1.], [2., 0., 1.], [0., 2., 1.]];
        let mask = [[0., 0., 2.], [1., 0., 2.], [0., 1., 2.]];
        let pieces = subtract(subject.clone(), &mask);
        let outside: f64 = pieces.iter().map(|p| area(p).abs()).sum();
        let overlap = intersection(subject, &mask);
        assert!((outside - 3.).abs() < 1e-9);
        assert!((area(&overlap).abs() - 1.).abs() < 1e-9);
        assert!(pieces.iter().flatten().all(|p| p[2] == 1.));
    }
}
