//! Project vector appearances after the final contact solve. GPU triangles are
//! transient fill data; no authored surface or skin weights are required.
use super::*;
use lyon_tessellation::{
    FillOptions, FillRule, FillTessellator, FillVertex,
    geometry_builder::{BuffersBuilder, VertexBuffers},
    math::point,
    path::Path,
};
use mavian_rig::{DrawKind, Paint, Point2};
use std::collections::{BTreeMap, BTreeSet};
fn sub(a: Point2, b: Point2) -> Point2 {
    (a.0 - b.0, a.1 - b.1)
}
fn dot(a: Point2, b: Point2) -> f64 {
    a.0 * b.0 + a.1 * b.1
}
fn length(a: Point2) -> f64 {
    m::hypot(a.0, a.1)
}
fn add_polygon(builder: &mut lyon_tessellation::path::path::Builder, points: &[Point2], normalize: bool) {
    if points.len() < 3 {
        return;
    }
    let area: f64 = points.iter().zip(points.iter().cycle().skip(1)).take(points.len()).map(|(a, b)| a.0 * b.1 - a.1 * b.0).sum();
    let indices: Vec<_> = if normalize && area > 0.0 { (0..points.len()).rev().collect() } else { (0..points.len()).collect() };
    builder.begin(point(points[indices[0]].0 as f32, points[indices[0]].1 as f32));
    for i in indices.iter().skip(1) {
        builder.line_to(point(points[*i].0 as f32, points[*i].1 as f32));
    }
    builder.end(true);
}
fn point_in_polygon(p: Point2, poly: &[Point2]) -> bool {
    let mut inside = false;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (b.0 - a.0) * (p.1 - a.1) / (b.1 - a.1) {
            inside = !inside;
        }
    }
    inside
}
fn signed_area(p: &[Point2]) -> f64 {
    (0..p.len()).map(|i| { let (a, b) = (p[i], p[(i + 1) % p.len()]); a.0 * b.1 - b.0 * a.1 }).sum::<f64>() * 0.5
}
fn polygon_area(p: &[Point2]) -> f64 {
    (0..p.len()).map(|i| { let (a, b) = (p[i], p[(i + 1) % p.len()]); a.0 * b.1 - b.0 * a.1 }).sum::<f64>().abs() * 0.5
}
fn paths_union(polygons: &[Vec<Point2>], normalize: bool) -> VertexBuffers<[f32; 2], u32> {
    let mut builder = Path::builder();
    for p in polygons {
        add_polygon(&mut builder, p, normalize);
    }
    let path = builder.build();
    let mut buffers = VertexBuffers::new();
    FillTessellator::new()
        .tessellate_path(
            &path,
            &FillOptions::default().with_tolerance(0.2).with_fill_rule(FillRule::NonZero),
            &mut BuffersBuilder::new(&mut buffers, |v: FillVertex| v.position().to_array()),
        )
        .expect("finite projected drawing must tessellate");
    buffers
}
fn boundaries(mesh: &VertexBuffers<[f32; 2], u32>) -> Vec<Vec<Point2>> {
    let mut canonical = BTreeMap::new();
    let mut indices = Vec::new();
    let mut positions = Vec::new();
    for p in &mesh.vertices {
        let key = p.map(|v| if v == 0.0 { 0 } else { v.to_bits() });
        let id = *canonical.entry(key).or_insert_with(|| {
            positions.push((p[0] as f64, p[1] as f64));
            positions.len() - 1
        });
        indices.push(id);
    }
    let mut counts = BTreeMap::new();
    for triangle in mesh.indices.as_chunks::<3>().0 {
        let t = triangle.map(|i| indices[i as usize]);
        for [a, b] in [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]] {
            if a != b {
                *counts.entry((a.min(b), a.max(b))).or_insert(0usize) += 1;
            }
        }
    }
    let mut edges: BTreeSet<_> = counts.into_iter().filter_map(|(e, n)| (n == 1).then_some(e)).collect();
    let mut neighbors = BTreeMap::<usize, Vec<usize>>::new();
    for (a, b) in &edges {
        neighbors.entry(*a).or_default().push(*b);
        neighbors.entry(*b).or_default().push(*a);
    }
    let mut out = Vec::new();
    while let Some((a, b)) = edges.pop_first() {
        let mut path = vec![positions[a], positions[b]];
        let mut current = b;
        while current != a {
            let next = neighbors[&current].iter().copied().find(|next| edges.contains(&(current.min(*next), current.max(*next))));
            let Some(next) = next else { break };
            edges.remove(&(current.min(next), current.max(next)));
            path.push(positions[next]);
            current = next;
        }
        if path.len() > 2 {
            if current == a {
                path.pop();
            }
            out.push(path);
        }
    }
    out
}
fn curve(b: &mut Builder, id: u32, path: &[Point2], closed: bool, depth: &impl Fn(Point2) -> f64, style: (f64, f64, [f32; 4])) {
    if path.len() < 2 || style.0 == 0.0 {
        return;
    }
    let mut points = Vec::new();
    let n = path.len();
    for i in 0..if closed { n } else { n - 1 } {
        let a = path[i];
        let z = path[(i + 1) % n];
        let steps = (length(sub(z, a)) / CURVE_STEP).ceil().clamp(1.0, 400.0) as usize;
        for k in 0..steps {
            let t = k as f64 / steps as f64;
            let p = (a.0 + (z.0 - a.0) * t, a.1 + (z.1 - a.1) * t);
            points.push(b.cam.unproject(p.0, p.1, depth(p)));
        }
    }
    if !closed {
        let p = path[n - 1];
        points.push(b.cam.unproject(p.0, p.1, depth(p)));
    }
    b.curves.push(Curve {
        points,
        solid: usize::MAX,
        part: usize::MAX,
        closed,
        ball: false,
        tube: true,
        id,
        base: style.0,
        sref: style.1,
        gamma: 1.0,
        color: style.2,
        taper: Vec::new(),
    });
}
fn fill(
    b: &mut Builder,
    id: u32,
    polygons: &[Vec<Point2>],
    normalize: bool,
    painted: bool,
    depth: &impl Fn(Point2) -> f64,
    style: (f64, f64, [f32; 4]),
) {
    fill_lined(b, id, polygons, normalize, painted, depth, style, &|_| true);
}
/// `fill` with outline only where `lined` holds (runs of it, open).
#[allow(clippy::too_many_arguments)]
fn fill_lined(
    b: &mut Builder,
    id: u32,
    polygons: &[Vec<Point2>],
    normalize: bool,
    painted: bool,
    depth: &impl Fn(Point2) -> f64,
    style: (f64, f64, [f32; 4]),
    lined: &dyn Fn(Point2) -> bool,
) {
    let mesh = paths_union(polygons, normalize);
    if painted {
        for t in mesh.indices.as_chunks::<3>().0 {
            let p = t.map(|i| {
                let p = mesh.vertices[i as usize];
                (p[0] as f64, p[1] as f64)
            });
            depth_true_tri(b, id, p, depth, 0);
        }
    }
    for path in boundaries(&mesh) {
        if path.iter().all(|p| lined(*p)) {
            curve(b, id, &path, true, depth, style);
            continue;
        }
        // open runs, starting after a point left out so none wraps around
        let n = path.len();
        let start = path.iter().position(|p| !lined(*p)).unwrap_or(0);
        let mut run = Vec::new();
        for k in 1..=n {
            let p = path[(start + k) % n];
            if lined(p) {
                run.push(p);
            } else if !run.is_empty() {
                if run.len() > 1 {
                    curve(b, id, &run, false, depth, style);
                }
                run.clear();
            }
        }
        if run.len() > 1 {
            curve(b, id, &run, false, depth, style);
        }
    }
}
/// Depth error a fill triangle may have against the layer's depth function
/// (metres): a limb layer's depth follows its nearest bone, which a large
/// triangle spanning a bone that points at the viewer interpolates badly, and
/// the part under it (an arm under its sleeve) then shows through.
const DEPTH_TOLERANCE: f64 = LAYER_STEP * 0.25;
/// Emit a fill triangle, split into four while its edges' midpoints miss the
/// depth function by more than DEPTH_TOLERANCE (a few levels at most).
fn depth_true_tri(b: &mut Builder, id: u32, p: [Point2; 3], depth: &impl Fn(Point2) -> f64, level: u32) {
    let d = p.map(depth);
    let mid = |i: usize, j: usize| ((p[i].0 + p[j].0) * 0.5, (p[i].1 + p[j].1) * 0.5);
    let m = [mid(0, 1), mid(1, 2), mid(2, 0)];
    let off = (depth(m[0]) - (d[0] + d[1]) * 0.5).abs().max((depth(m[1]) - (d[1] + d[2]) * 0.5).abs()).max((depth(m[2]) - (d[2] + d[0]) * 0.5).abs());
    if level < 4 && off > DEPTH_TOLERANCE {
        for t in [[p[0], m[0], m[2]], [m[0], p[1], m[1]], [m[2], m[1], p[2]], [m[0], m[1], m[2]]] {
            depth_true_tri(b, id, t, depth, level + 1);
        }
        return;
    }
    let q = [0, 1, 2].map(|i| b.cam.unproject(p[i].0, p[i].1, d[i]));
    b.tri(id, q[0], q[1], q[2]);
}
#[allow(clippy::too_many_arguments)]
fn join_contours(
    b: &mut Builder,
    drawing: &mavian_rig::Drawing,
    scale: f64,
    fig: &mavian_rig::Figure,
    ids: &[Vec<u32>],
    first_curve: usize,
    first_vertex: usize,
    top: &[Vertex],
) {
    let mut triangles = BTreeMap::<u32, Vec<[Point2; 3]>>::new();
    let mut deep = BTreeMap::<u32, (Vec<[(f64, f64, f64); 3]>, (Point2, Point2))>::new();
    for t in b.out[first_vertex..].as_chunks::<3>().0.iter().chain(top.as_chunks::<3>().0) {
        let points: Option<Vec<_>> = t.iter().map(|v| b.cam.project(Vec3 { x: v.pos[0] as f64, y: v.pos[1] as f64, z: v.pos[2] as f64 })).collect();
        if let Some(p) = points {
            triangles.entry(t[0].id).or_default().push([(p[0].x, p[0].y), (p[1].x, p[1].y), (p[2].x, p[2].y)]);
            let e = deep.entry(t[0].id).or_insert((Vec::new(), ((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY))));
            e.0.push([(p[0].x, p[0].y, p[0].depth), (p[1].x, p[1].y, p[1].depth), (p[2].x, p[2].y, p[2].depth)]);
            for q in &p {
                e.1.0 = (e.1.0.0.min(q.x), e.1.0.1.min(q.y));
                e.1.1 = (e.1.1.0.max(q.x), e.1.1.1.max(q.y));
            }
        }
    }
    // the part seen at a screen point: the nearest fill there
    let seen = |p: Point2| -> Option<u32> {
        let mut best: Option<(f64, u32)> = None;
        for (id, (ts, (lo, hi))) in &deep {
            if p.0 < lo.0 || p.1 < lo.1 || p.0 > hi.0 || p.1 > hi.1 {
                continue;
            }
            for t in ts {
                let det = (t[1].0 - t[0].0) * (t[2].1 - t[0].1) - (t[2].0 - t[0].0) * (t[1].1 - t[0].1);
                if det.abs() < 1e-12 {
                    continue;
                }
                let u = ((p.0 - t[0].0) * (t[2].1 - t[0].1) - (t[2].0 - t[0].0) * (p.1 - t[0].1)) / det;
                let v = ((t[1].0 - t[0].0) * (p.1 - t[0].1) - (p.0 - t[0].0) * (t[1].1 - t[0].1)) / det;
                if u < 0.0 || v < 0.0 || u + v > 1.0 {
                    continue;
                }
                let depth = t[0].2 + (t[1].2 - t[0].2) * u + (t[2].2 - t[0].2) * v;
                if best.is_none_or(|(d, _)| depth < d) {
                    best = Some((depth, *id));
                }
            }
        }
        best.map(|(_, id)| id)
    };
    let inside = |p: Point2, id: u32| {
        triangles.get(&id).is_some_and(|ts| {
            ts.iter().any(|t| {
                let cross = |a: Point2, b: Point2| a.0 * b.1 - a.1 * b.0;
                let sign = cross(sub(t[1], t[0]), sub(t[2], t[0])).signum();
                (0..3).all(|i| {
                    let d = sub(t[(i + 1) % 3], t[i]);
                    cross(d, sub(p, t[i])) * sign > 1e-6
                })
            })
        })
    };
    let mut joins = Vec::new();
    for (i, p) in drawing.parts().iter().enumerate() {
        if let Some(root) = &p.style.root {
            let target = ids[drawing.part(root).unwrap()][0];
            match &p.kind {
                DrawKind::Ribbon { joints, widths } => {
                    if let Some(center) = b.cam.project(fig.joints[joints[0]]) {
                        joins.push((ids[i][0], target, (center.x, center.y), center.scale * scale * widths[0] * 2.8));
                    }
                }
                DrawKind::Contour { bind, .. } => {
                    if let Some(ts) = triangles.get(&ids[i][0]) {
                        let points: Vec<_> = ts.iter().flatten().copied().collect();
                        if bind.len() > 1
                            && let (Some(a), Some(z)) = (b.cam.project(fig.joints[bind[0]]), b.cam.project(fig.joints[bind[1]]))
                        {
                            let d = (z.x - a.x, z.y - a.y);
                            let len = length(d);
                            let width = points.iter().map(|p| ((p.0 - a.x) * d.1 - (p.1 - a.y) * d.0).abs() / len.max(1e-8)).fold(0.0, f64::max);
                            joins.push((ids[i][0], target, (a.x, a.y), width.min(len) * 2.8));
                            continue;
                        }
                        let lo = (points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min), points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min));
                        let hi = (
                            points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max),
                            points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max),
                        );
                        joins.push((ids[i][0], target, ((lo.0 + hi.0) * 0.5, (lo.1 + hi.1) * 0.5), length(sub(hi, lo)) * 0.8));
                    }
                }
            }
        }
    }
    // Parts joined to one root (two legs on the hips) are one surface where
    // they overlap inside the root's fill: the line between them starts below
    // it, where the legs part (the crotch), as an occluding contour does.
    let mut siblings = Vec::new();
    for (a, ra, ..) in &joins {
        for (z, rz, ..) in &joins {
            if a != z && ra == rz && !siblings.contains(&(*a, *z, *ra)) {
                siblings.push((*a, *z, *ra));
            }
        }
    }
    // screen bone where a limb leaves its root: (start, end) of the length merged
    let merged: BTreeMap<u32, (Point2, Point2)> = drawing
        .parts()
        .iter()
        .enumerate()
        .filter_map(|(i, p)| {
            let DrawKind::Contour { bind, .. } = &p.kind else { return None };
            if p.style.root.is_none() || bind.len() < 2 {
                return None;
            }
            let (a, z) = (fig.joints[bind[0]], fig.joints[bind[1]]);
            let end = a + (z - a) * 0.27;
            let (pa, pz) = (b.cam.project(a)?, b.cam.project(end)?);
            Some((ids[i][0], ((pa.x, pa.y), (pz.x, pz.y))))
        })
        .collect();
    let near_root = |id: u32, p: Point2| {
        merged.get(&id).is_some_and(|(a, z)| {
            let d = sub(*z, *a);
            let l2 = dot(d, d);
            l2 > 1e-9 && dot(sub(p, *a), d) / l2 < 1.0
        })
    };
    let curves = b.curves.split_off(first_curve);
    for c in curves {
        let screen: Vec<Option<Point2>> = c.points.iter().map(|p| b.cam.project(*p).map(|p| (p.x, p.y))).collect();
        let n = screen.len();
        let hidden: Vec<_> = (0..n)
            .map(|i| {
                let Some(p) = screen[i] else { return false };
                // both sides of the line: one of 'keep', or (open) nothing
                let across = |keep: &[u32], open: bool| {
                    let (prev, next) = (screen[(i + n - 1) % n].unwrap_or(p), screen[(i + 1) % n].unwrap_or(p));
                    let d = sub(next, prev);
                    let l = length(d);
                    if l < 1e-9 {
                        return true;
                    }
                    let off = (-d.1 / l * 1.5, d.0 / l * 1.5);
                    [(p.0 + off.0, p.1 + off.1), (p.0 - off.0, p.1 - off.1)].iter().map(|q| seen(*q)).all(|s| s.map_or(open, |s| keep.contains(&s)))
                };
                let sibling = siblings.iter().any(|(a, z, root)| *a == c.id && inside(p, *z) && near_root(*a, p) && across(&[*a, *z, *root], false));
                sibling || joins.iter().any(|(a, z, center, r)| {
                    let other = if c.id == *a {
                        *z
                    } else if c.id == *z {
                        *a
                    } else {
                        return false;
                    };
                    if length(sub(p, *center)) >= *r || !inside(p, other) {
                        return false;
                    }
                    // a seam only where the joined part is what shows across the
                    // line: a sleeve's hem over an arm hanging in front of the
                    // shirt keeps its line, and where either side is empty paper the
                    // line is the figure's outline (the crotch between the legs)
                    let (prev, next) = (screen[(i + n - 1) % n].unwrap_or(p), screen[(i + 1) % n].unwrap_or(p));
                    let d = sub(next, prev);
                    let l = length(d);
                    if l < 1e-9 {
                        return true;
                    }
                    let off = (-d.1 / l * 1.5, d.0 / l * 1.5);
                    [(p.0 + off.0, p.1 + off.1), (p.0 - off.0, p.1 - off.1)]
                        .iter()
                        .map(|q| seen(*q))
                        .all(|s| s.is_some_and(|s| s == c.id || s == other))
                })
            })
            .collect::<Vec<_>>();
        if !hidden.iter().any(|h| *h) {
            b.curves.push(c);
            continue;
        }
        // a scrap of line left between hidden stretches (shorter than SCRAP)
        // reads as a dot: hide it too
        let mut hidden = hidden;
        let first = hidden.iter().position(|h| *h).unwrap();
        let mut k = 0;
        while k < n {
            let i = (first + k) % n;
            if hidden[i] {
                k += 1;
                continue;
            }
            let run: Vec<usize> = (k..n).map(|k| (first + k) % n).take_while(|i| !hidden[*i]).collect();
            k += run.len();
            let bounded = c.closed || (run[0] > 0 && run[run.len() - 1] < n - 1 && run[0] <= run[run.len() - 1]);
            let long = run.windows(2).map(|w| screen[w[0]].zip(screen[w[1]]).map_or(0.0, |(a, z)| length(sub(z, a)))).sum::<f64>();
            let px = b.cam.project(c.points[run[0]]).map_or(0.0, |q| q.scale * scale * SCRAP);
            // a scrap on the figure's outline (paper on one side) stays: the
            // hips between the legs' tops
            let outline = run.iter().any(|&i| {
                let Some(p) = screen[i] else { return false };
                let (prev, next) = (screen[(i + n - 1) % n].unwrap_or(p), screen[(i + 1) % n].unwrap_or(p));
                let d = sub(next, prev);
                let l = length(d);
                l > 1e-9 && {
                    let off = (-d.1 / l * 1.5, d.0 / l * 1.5);
                    seen((p.0 + off.0, p.1 + off.1)).is_none() || seen((p.0 - off.0, p.1 - off.1)).is_none()
                }
            });
            if bounded && !outline && long < px {
                for i in run {
                    hidden[i] = true;
                }
            }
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

fn paint(p: &Paint, paper: [f32; 4], ink: [f32; 4]) -> [f32; 4] {
    match p {
        Paint::Paper => paper,
        Paint::Ink => ink,
        Paint::Color(c) => *c,
    }
}
pub(super) fn held_by(motion: Option<&mavian_scene::Motion>) -> Option<(usize, usize)> {
    match motion? {
        mavian_scene::Motion::Held { actor, hand, .. } => Some((*actor, *hand)),
        mavian_scene::Motion::Above { held, .. } => held_by(Some(held)),
        _ => None,
    }
}
/// Depth step between neighbouring parts of one layer, metres at actor scale 1.
const LAYER_STEP: f64 = 0.0005;
/// Shortest piece of a seam-cut outline kept, metres at actor scale 1.
const SCRAP: f64 = 0.012;
/// Yaw and pitch (degrees) at which the camera sees joint `j`'s own frame.
pub(super) fn view_angles(fig: &mavian_rig::Figure, cam: &mavian_scene::Camera, j: usize) -> (f64, f64) {
    frame_angles(fig.joints[j], &fig.rots[j], cam)
}
/// Yaw and pitch (degrees) at which the camera sees a frame at `pos`.
fn frame_angles(pos: Vec3, r: &Mat3, cam: &mavian_scene::Camera) -> (f64, f64) {
    let to_cam = (cam.pos - pos).norm();
    let (x, y, z) = (to_cam.dot(r.col(0).norm()), to_cam.dot(r.col(1).norm()), to_cam.dot(r.col(2).norm()));
    let yaw = (m::atan2(x, z).to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
    (yaw, m::asin(y.clamp(-1.0, 1.0)).to_degrees())
}
/// Screen direction of a joint's up axis; falls back to screen up where the
/// axis points at the camera.
fn screen_up(fig: &mavian_rig::Figure, cam: &mavian_scene::Camera, j: usize, reach: f64) -> Point2 {
    let (Some(o), Some(t)) = (cam.project(fig.joints[j]), cam.project(fig.joints[j] + fig.rots[j].col(1).norm() * reach)) else {
        return (0.0, -1.0);
    };
    let d = (t.x - o.x, t.y - o.y);
    let len = length(d);
    let full = reach * o.scale;
    let w = if full > 0.0 { ((len / full - 0.2) / 0.3).clamp(0.0, 1.0) } else { 0.0 };
    if len < 1e-9 || w == 0.0 {
        return (0.0, -1.0);
    }
    let up = (d.0 / len * w, (w - 1.0) + d.1 / len * w);
    let l = length(up);
    if l < 1e-9 { (0.0, -1.0) } else { (up.0 / l, up.1 / l) }
}
/// Depth at a screen point, interpolated between the joints of the layer.
fn plane_depth(anchors: &[mavian_scene::Projected], p: Point2, limb: bool) -> f64 {
    // a limb's layer: along its nearest bone, so a bent arm's forearm is as
    // deep as the forearm, not as a straight line from shoulder to hand (which
    // put a raised forearm behind an ear); other chains (a torso) keep one plane
    if limb && anchors.len() > 2 {
        let mut best = (f64::INFINITY, anchors[0].depth);
        for w in anchors.windows(2) {
            let (a, z) = (w[0], w[1]);
            let d = (z.x - a.x, z.y - a.y);
            let len2 = dot(d, d);
            let t = if len2 < 1e-9 { 0.0 } else { (dot(sub(p, (a.x, a.y)), d) / len2).clamp(0.0, 1.0) };
            let dist = length(sub(p, (a.x + d.0 * t, a.y + d.1 * t)));
            if dist < best.0 {
                best = (dist, a.depth + (z.depth - a.depth) * t);
            }
        }
        return best.1;
    }
    let (a, z) = (anchors[0], anchors[anchors.len() - 1]);
    let d = (z.x - a.x, z.y - a.y);
    let len2 = dot(d, d);
    if len2 < 1e-9 {
        return a.depth;
    }
    // A contour may extend past the chain, for example a shirt hem below
    // the pelvis. Extrapolating depth there sends the hem behind an attached
    // leg as the camera looks down through the torso.
    let t = (dot(sub(p, (a.x, a.y)), d) / len2).clamp(0.0, 1.0);
    a.depth + (z.depth - a.depth) * t
}

/// Bend a rest outline with a projected joint chain: each point follows the
/// rest bone segments near it, along the segment by fraction and across it in
/// metres, weighted by distance.
/// A drawing to put into one frame, whoever owns it: an actor or a prop.
pub(super) struct Sheet<'a> {
    pub drawing: &'a mavian_rig::Drawing,
    pub rig: &'a mavian_rig::Rig,
    pub fig: &'a mavian_rig::Figure,
    pub scale: f64,
    pub ink: [f32; 4],
    pub paper: [f32; 4],
    pub flash: bool,
    /// pixels per metre at the owner's reference point
    pub sref: f64,
    pub forms: BTreeMap<String, f64>,
    /// per part: the replacement drawing in force
    pub variants: Vec<Option<String>>,
    /// per part: the held prop's frame and the screen direction from the
    /// part's joint to the prop's centre, while the part shows a hold
    pub held: Vec<Option<(Vec3, Mat3, Point2)>>,
}
#[allow(clippy::too_many_arguments)]
pub(super) fn draw(
    b: &mut Builder,
    f: &FrameState,
    st: &mavian_scene::Style,
    sheet: &Sheet,
    ids: &[Vec<u32>],
    parts: &mut [PartStyle],
    overrides: &mut Vec<u32>,
    top: &mut Vec<Vertex>,
) {
    let (drawing, fig, ink, paper, sref) = (sheet.drawing, sheet.fig, sheet.ink, sheet.paper, sheet.sref);
    let scale = sheet.scale;
    let first_curve = b.curves.len();
    let first_vertex = b.out.len();
    let first_top = top.len();
    // every part's outline for this frame, then the cover rules between them
    let shapes: Vec<Option<mavian_rig::Shape>> = drawing
        .parts()
        .iter()
        .enumerate()
        .map(|(k, part)| match &part.kind {
            DrawKind::Contour { view, .. } => {
                let (yaw, pitch) = match &sheet.held[k] {
                    Some((pos, rot, _)) => frame_angles(*pos, rot, &f.cam),
                    None => view_angles(fig, &f.cam, *view),
                };
                drawing.shape(k, yaw, pitch, &sheet.forms, sheet.variants[k].as_deref())
            }
            DrawKind::Ribbon { .. } => None,
        })
        .collect();
    let order = |k: usize| shapes[k].as_ref().map_or(k as f64, |s| s.order);
    let shown = |k: usize| matches!(drawing.parts()[k].kind, DrawKind::Ribbon { .. }) || shapes[k].is_some();
    // One layer shares one depth function, taken from its first part's joints;
    // its parts stack by draw order with a tiny step towards the camera. Across
    // layers depth stays per pixel, so crossing limbs still sort correctly.
    let layers: Vec<&str> = (0..drawing.parts().len()).map(|k| drawing.layer(k, sheet.rig)).collect();
    let mut rank = vec![0usize; layers.len()];
    let mut base = BTreeMap::<&str, usize>::new();
    // a layer's depth comes from its part binding the longest chain (the
    // shirt's pelvis-to-neck, not the jeans' pelvis alone: a bent back
    // brings the shirt's top forward and the neck with it)
    let chain_len = |k: usize| match &drawing.parts()[k].kind {
        DrawKind::Contour { bind, .. } => bind.len(),
        DrawKind::Ribbon { joints, .. } => joints.len(),
    };
    for (k, layer) in layers.iter().enumerate() {
        let entry = base.entry(layer).or_insert(k);
        if chain_len(k) > chain_len(*entry) {
            *entry = k;
        }
        let mut members: Vec<usize> = (0..layers.len()).filter(|&j| layers[j] == *layer && shown(j)).collect();
        members.sort_by(|a, b| order(*a).total_cmp(&order(*b)).then(a.cmp(b)));
        rank[k] = members.iter().position(|&j| j == k).unwrap_or(0);
    }
    let joints_of = |k: usize| match &drawing.parts()[k].kind {
        DrawKind::Contour { bind, .. } => bind.clone(),
        DrawKind::Ribbon { joints, .. } => joints.clone(),
    };
    // A chain's layer (a limb) tucked under the body on the drawing starts at
    // its parent's depth where it joins the body: its depth runs linearly from
    // the parent joint's depth at its first joint to its last joint's own
    // depth. Where a leg leaves the hips it is as deep as the hips, so their
    // covering parts (a shirt's hem) stay over it in every view, while its far
    // end still sorts by its own depth. Tucked: on the nearest drawn page the
    // layer is drawn under every part of the layer that binds the parent joint
    // (an arm hanging beside the shirt is drawn over it, and keeps its depth).
    // A limb explicitly joined to a part on its parent joint also starts there.
    // This keeps the join in place when the two layers read different pages.
    // Limbs only: a wide chain (a neck) would take a parent joint deep inside
    // the body (the chest, far back) and come out over the shirt seen from
    // behind.
    let tucked = |k: usize, parent: usize| {
        let own = order(k);
        let mut covered = false;
        for (j, p) in drawing.parts().iter().enumerate() {
            if layers[j] == layers[k] || !shown(j) {
                continue;
            }
            let binds = match &p.kind {
                DrawKind::Contour { bind, .. } => bind.contains(&parent),
                DrawKind::Ribbon { joints, .. } => joints.contains(&parent),
            };
            if binds {
                if order(j) < own {
                    return false;
                }
                covered = true;
            }
        }
        covered
    };
    let rooted = |k: usize, parent: usize| {
        drawing.parts()[k].style.root.as_deref().and_then(|name| drawing.part(name)).is_some_and(|r| {
            layers[r] != layers[k] && drawing.parts()[r].first_joint() == parent
        })
    };
    let layer_anchors: BTreeMap<&str, Option<Vec<mavian_scene::Projected>>> = base
        .iter()
        .map(|(layer, k)| {
            let joints = joints_of(*k);
            let mut anchors: Option<Vec<mavian_scene::Projected>> = joints.iter().map(|j| f.cam.project(fig.joints[*j])).collect();
            if let Some(a) = anchors.as_mut()
                && joints.len() > 1
                && shapes[*k].as_ref().is_some_and(|s| s.limb)
                && let Some(parent) = sheet.rig.joints()[joints[0]].parent.as_deref().and_then(|p| sheet.rig.joint(p).ok())
                && (rooted(*k, parent) || tucked(*k, parent))
                && let Some(pp) = f.cam.project(fig.joints[parent])
            {
                a[0].depth = pp.depth;
            }
            (*layer, anchors)
        })
        .collect();
    // open ends facing the viewer, limb pieces by bone, and how each filled
    // part was drawn (shift, style, step), for the open ends below
    let mut openings = Vec::<(usize, mavian_rig::Opening)>::new();
    let mut limbs = BTreeMap::<usize, Vec<(usize, Vec<Point2>)>>::new();
    let mut outlines = BTreeMap::<usize, Vec<Point2>>::new();
    let mut drawn = BTreeMap::<usize, (f64, (f64, f64, [f32; 4]), f64)>::new();
    for (k, part) in drawing.parts().iter().enumerate() {
        let id = ids[k][0];
        let start = b.out.len();
        let over_start = overrides.len() as u32;
        let explicit = drawing.over().iter().filter(|(a, _)| a == &part.name).map(|(_, below)| below);
        for below in explicit.chain(shapes[k].iter().flat_map(|s| s.over.iter())) {
            let j = drawing.part(below).unwrap();
            if shown(j) && !overrides[over_start as usize..].contains(&ids[j][0]) {
                overrides.push(ids[j][0]);
            }
        }
        let count = overrides.len() as u32 - over_start;
        parts[id as usize] = PartStyle {
            fill: if sheet.flash { ink } else { part.style.fill.as_ref().map_or(paper, |p| paint(p, paper, ink)) },
            line: ink,
            sref: sref as f32,
            gamma: 1.0,
            group: id,
            _pad: [1, 0, 0],
            over_start,
            over_count: count,
            bias: 1000.0,
            ..PartStyle::default()
        };
        let Some(layer_anchors) = layer_anchors[layers[k]].as_deref() else { continue };
        // Parts of one layer share the same depth at each point, before any
        // depth offset or draw-order step.
        let limb_layer = shapes[base[layers[k]]].as_ref().is_some_and(|s| s.limb);
        let layer_depth = |p: Point2| plane_depth(layer_anchors, p, limb_layer);
        let base = st.line * part.style.line * scale * m::pow(sref, st.zoom) * m::pow(SCALE0, 1.0 - st.zoom);
        let style = (base, sref, ink);
        // the step must stay above the depth buffer's resolution at this distance
        let resolution = layer_anchors.first().map_or(0.0, |a| a.depth * a.depth * 8.0 * f32::EPSILON as f64 / f.cam.near.max(1e-6));
        let shift = part.style.depth * scale + rank[k] as f64 * (LAYER_STEP * scale).max(resolution);
        match &part.kind {
            DrawKind::Contour { bind, .. } => {
                let Some(shape) = &shapes[k] else { continue };
                let anchors: Option<Vec<_>> = bind.iter().map(|j| f.cam.project(fig.joints[*j])).collect();
                let Some(anchors) = anchors else { continue };
                let origin = anchors[0];
                let mut points: Vec<Point2> = if bind.len() > 1 {
                    let anchors: Vec<mavian_rig::Anchor> = anchors.iter().map(|a| mavian_rig::Anchor { x: a.x, y: a.y, scale: a.scale }).collect();
                    shape.skinned(&anchors, scale)
                } else {
                    let up = if let Some((_, _, toward)) = sheet.held[k] {
                        toward
                    } else if part.style.grip {
                        continue;
                    } else {
                        screen_up(fig, &f.cam, bind[0], 0.1 * scale)
                    };
                    let right = (-up.1, up.0);
                    let xs = origin.scale * scale;
                    shape
                        .points
                        .iter()
                        .map(|p| (origin.x + (right.0 * p.0 + up.0 * p.1) * xs, origin.y + (right.1 * p.0 + up.1 * p.1) * xs))
                        .collect()
                };
                // joints of other chains this part follows near them: a point turns
                // in 3D about the joint by a share of the joint's turn relative to
                // its parent, taken as lying in the screen plane through the joint
                let follow = |placed: &mut [Point2]| {
                    for fb in &shape.follow {
                        let (jpos, jrot) = (fig.joints[fb.joint], fig.rots[fb.joint]);
                        let parent = fb.parent.map_or(mavian_core::Mat3::IDENT, |p| fig.rots[p]);
                        let turn = jrot * fb.rest_turn * parent.transpose();
                        let Some(jp) = f.cam.project(jpos) else { continue };
                        for (o, p) in placed.iter_mut().zip(&shape.points) {
                            let k = fb.weight(*p);
                            if k == 0.0 {
                                continue;
                            }
                            let p3 = f.cam.unproject(o.0, o.1, jp.depth);
                            if let Some(q) = f.cam.project(jpos + mavian_rig::partial_rotation(&turn, k) * (p3 - jpos)) {
                                *o = (q.x, q.y);
                            }
                        }
                    }
                };
                follow(&mut points);
                if bind.len() > 1 || !shape.follow.is_empty() {
                    mavian_rig::soften_new_corners(&mut points, &shape.points, shape.closed);
                }
                let shift = if part.style.anchor_depth { shift + shape.lift * scale } else { shift };
                let depth = |p: Point2| layer_depth(p) - shift;
                if anchors.iter().chain(layer_anchors).any(|a| a.depth - shift <= f.cam.near) {
                    continue;
                }
                if part.style.fill.is_some() {
                    let limb = if bind.len() > 1 {
                        // how much each bone points at the viewer, from its
                        // foreshortening (projected over true length)
                        let toward: Vec<f64> = bind
                            .windows(2)
                            .zip(anchors.windows(2))
                            .map(|(j, a)| {
                                let length = (fig.joints[j[1]] - fig.joints[j[0]]).length() * 0.5 * (a[0].scale + a[1].scale);
                                let ratio = (m::hypot(a[1].x - a[0].x, a[1].y - a[0].y) / length.max(1e-9)).min(1.0);
                                let nearer = if a[1].depth < a[0].depth { 1.0 } else { -1.0 };
                                nearer * (1.0 - ratio * ratio).max(0.0).sqrt()
                            })
                            .collect();
                        let anchors: Vec<mavian_rig::Anchor> = anchors.iter().map(|a| mavian_rig::Anchor { x: a.x, y: a.y, scale: a.scale }).collect();
                        shape.limb_fill(&anchors, scale, &toward, &follow)
                    } else {
                        None
                    };
                    let polygons: Vec<Vec<Point2>> = match limb {
                        // the pieces merged into one outline, smoothed where they meet
                        Some(limb) => {
                            let anchors: Vec<mavian_rig::Anchor> = anchors.iter().map(|a| mavian_rig::Anchor { x: a.x, y: a.y, scale: a.scale }).collect();
                            let joints: Vec<(Point2, f64)> = shape.cap_centres(&anchors, scale).into_iter().map(|(_, c, r)| (c, r)).collect();
                            // each piece split into simple loops first: a piece
                            // squeezed along a bone pointing at the viewer can
                            // cross itself, and a lobe wound the other way would
                            // cut a hole where it overlaps another piece
                            let simple: Vec<Vec<Point2>> =
                                limb.pieces.iter().flat_map(|p| boundaries(&paths_union(std::slice::from_ref(p), false))).collect();
                            let merged = boundaries(&paths_union(&simple, true));                            let outer = merged.into_iter().max_by(|a, b| polygon_area(a).total_cmp(&polygon_area(b)));
                            let wound = |mut p: Vec<Point2>, sign: f64| {
                                if signed_area(&p) * sign < 0.0 {
                                    p.reverse();
                                }
                                p
                            };
                            openings.extend(limb.openings.into_iter().map(|o| (k, o)));
                            limbs.insert(k, limb.bones.iter().copied().zip(limb.pieces.iter().cloned()).collect());
                            match outer {
                                Some(o) => {
                                    let o = wound(mavian_rig::smooth_near(&o, &joints, 1.5, 1.0), -1.0);
                                    outlines.insert(k, o.clone());
                                    vec![o]
                                }
                                None => limb.pieces.into_iter().map(|p| wound(p, -1.0)).collect(),
                            }
                        }
                        None => vec![points],
                    };
                    fill(b, id, &polygons, false, true, &depth, style);
                    drawn.insert(k, (shift, style, (LAYER_STEP * scale).max(resolution)));
                } else {
                    curve(b, id, &points, shape.closed, &depth, style);
                }
            }
            DrawKind::Ribbon { joints, widths } => {
                let anchors: Option<Vec<_>> = joints.iter().map(|j| f.cam.project(fig.joints[*j])).collect();
                let Some(mut anchors) = anchors else { continue };
                if part.style.foreshorten > 0.0 && anchors.len() > 2 {
                    let physical: f64 = joints.windows(2).map(|j| (fig.joints[j[1]] - fig.joints[j[0]]).length()).sum();
                    let projected: f64 = anchors.windows(2).map(|p| length((p[1].x - p[0].x, p[1].y - p[0].y))).sum();
                    let ratio = projected / (physical * anchors[0].scale).max(1e-8);
                    let blend = ((0.55 - ratio) / 0.25).clamp(0.0, 1.0) * part.style.foreshorten;
                    let (a, z) = (anchors[0], *anchors.last().unwrap());
                    let count = anchors.len() - 1;
                    for (i, p) in anchors.iter_mut().enumerate().skip(1).take(count - 1) {
                        let u = i as f64 / count as f64;
                        p.x += (a.x + (z.x - a.x) * u - p.x) * blend;
                        p.y += (a.y + (z.y - a.y) * u - p.y) * blend;
                    }
                }
                if anchors.iter().any(|p| p.depth - shift <= f.cam.near) {
                    continue;
                }
                let radii: Vec<_> = anchors.iter().zip(widths).map(|(p, w)| p.scale * w * scale).collect();
                let mut polygons = Vec::new();
                for (a, p) in anchors.iter().enumerate() {
                    let r = radii[a];
                    let steps = ((r / 0.2).sqrt() * std::f64::consts::PI).ceil().clamp(12.0, 96.0) as usize;
                    {
                        polygons.push(
                            (0..steps)
                                .map(|i| {
                                    let t = std::f64::consts::TAU * i as f64 / steps as f64;
                                    (p.x + r * m::cos(t), p.y + r * m::sin(t))
                                })
                                .collect(),
                        );
                    }
                    if a == 0 {
                        continue;
                    }
                    let prev = anchors[a - 1];
                    let d = (p.x - prev.x, p.y - prev.y);
                    let len = length(d);
                    if len < 1e-8 {
                        continue;
                    }
                    let n = (-d.1 / len, d.0 / len);
                    let r0 = radii[a - 1];
                    polygons.push(vec![
                        (prev.x + n.0 * r0, prev.y + n.1 * r0),
                        (p.x + n.0 * r, p.y + n.1 * r),
                        (p.x - n.0 * r, p.y - n.1 * r),
                        (prev.x - n.0 * r0, prev.y - n.1 * r0),
                    ]);
                }
                let depth = |p: Point2| {
                    let mut best = f64::INFINITY;
                    let mut depth = anchors[0].depth;
                    for (i, w) in anchors.windows(2).enumerate() {
                        let a = (w[0].x, w[0].y);
                        let d = (w[1].x - a.0, w[1].y - a.1);
                        let u = (dot(sub(p, a), d) / dot(d, d).max(1e-12)).clamp(0.0, 1.0);
                        let q = (a.0 + d.0 * u, a.1 + d.1 * u);
                        let r = radii[i] + (radii[i + 1] - radii[i]) * u;
                        let distance = dot(sub(p, q), sub(p, q)) / (r * r).max(1e-12);
                        let candidate = w[0].depth + (w[1].depth - w[0].depth) * u;
                        if distance < best - 1e-6 {
                            best = distance;
                            depth = candidate;
                        } else if (distance - best).abs() < 1e-6 {
                            depth = depth.min(candidate);
                        }
                    }
                    depth - shift
                };
                fill(b, id, &polygons, true, part.style.fill.is_some(), &depth, style);
            }
        }
        if count > 0 {
            top.extend(b.out.drain(start..));
        }
    }
    // An open end facing the viewer (a sleeve's hem): what the part covers on
    // the same chain past it (the arm's elbow and forearm) comes out towards
    // the viewer and is drawn over it; the far arc of its edge is a line on it.
    for (k, opening) in &openings {
        let (Some(la), Some(&(shift, style, step))) = (layer_anchors[layers[*k]].as_deref(), drawn.get(k)) else { continue };
        let limb_layer = shapes[base[layers[*k]]].as_ref().is_some_and(|s| s.limb);
        let depth = |p: Point2| plane_depth(la, p, limb_layer) - shift;
        if !opening.far.is_empty() {
            curve(b, ids[*k][0], &opening.far, false, &depth, style);
        }
        for (j, pieces) in &limbs {
            if *j == *k || layers[*j] != layers[*k] || order(*j) >= order(*k) || joints_of(*j) != joints_of(*k) {
                continue;
            }
            let Some(&(_, inner, _)) = drawn.get(j) else { continue };
            let past: Vec<Vec<Point2>> = pieces
                .iter()
                .filter(|(bone, _)| *bone >= opening.reach)
                .flat_map(|(_, p)| boundaries(&paths_union(std::slice::from_ref(p), false)))
                .collect();
            // its outline only where it lies on the part, not across itself
            if !past.is_empty() && let Some(over) = outlines.get(k) {
                fill_lined(b, ids[*j][0], &past, true, true, &|p| depth(p) - step, inner, &|p| point_in_polygon(p, over));
            }
        }
    }
    masks::apply(b, drawing, ids, first_vertex, first_curve, top, first_top);
    join_contours(b, drawing, scale, fig, ids, first_curve, first_vertex, &top[first_top..]);
}

#[allow(clippy::too_many_arguments)]
pub(super) fn actor(
    b: &mut Builder,
    shot: &Shot,
    f: &FrameState,
    index: usize,
    ids: &[Vec<u32>],
    parts: &mut [PartStyle],
    overrides: &mut Vec<u32>,
    top: &mut Vec<Vertex>,
) {
    let actor = &shot.actors[index];
    let model = &actor.model;
    let drawing = model.drawing.as_ref().expect("vector drawing");
    let fig = &f.figures[index];
    let st = crate::frame_style(shot, f);
    let ink = if f.flash { color(&st.ink) } else { actor.color.as_deref().map(color).unwrap_or_else(|| color(&st.ink)) };
    let sref = f.cam.project(fig.joints[model.root]).map_or(SCALE0, |p| p.scale);
    let held_prop = |j: usize| shot.props.iter().position(|p| held_by(p.segment(f.w)) == Some((index, j)));
    // A hand shows its "hold" drawing while it holds a prop and its "reach"
    // drawing while a grab, release or push moves it; a track overrides both.
    let variants: Vec<Option<String>> = drawing
        .parts()
        .iter()
        .enumerate()
        .map(|(k, part)| {
            if let Some(v) = actor.art.variant(&part.name, f.w) {
                return (v != "default").then(|| v.to_string());
            }
            let DrawKind::Contour { bind, .. } = &part.kind else { return None };
            let hand = *bind.last().unwrap();
            if drawing.has_variant(k, "hold") && held_prop(hand).is_some() {
                return Some("hold".into());
            }
            let moving = actor.auto_contacts.iter().any(|c| c.chain[2] == hand && c.weight_at(f.w) > 0.0);
            (drawing.has_variant(k, "reach") && moving).then(|| "reach".into())
        })
        .collect();
    let held = drawing
        .parts()
        .iter()
        .enumerate()
        .map(|(k, part)| {
            let DrawKind::Contour { bind, .. } = &part.kind else { return None };
            if bind.len() != 1 || !(part.style.grip || variants[k].as_deref() == Some("hold")) {
                return None;
            }
            let prop = held_prop(bind[0])?;
            let (pos, rot) = shot.prop_rest(prop, f.w);
            let centre = pos + Vec3::UP * (shot.props[prop].shape.top() * 0.5);
            let (Some(c), Some(o)) = (f.cam.project(centre), f.cam.project(fig.joints[bind[0]])) else { return None };
            let d = (c.x - o.x, c.y - o.y);
            let len = length(d);
            Some((centre, rot, if len > 1e-8 { (d.0 / len, d.1 / len) } else { (0.0, -1.0) }))
        })
        .collect();
    let sheet = Sheet {
        drawing,
        rig: &model.rig,
        fig,
        scale: actor.scale,
        ink,
        paper: color(&st.paper),
        flash: f.flash,
        sref,
        forms: actor.art.forms_at(f.w),
        variants,
        held,
    };
    draw(b, f, &st, &sheet, ids, parts, overrides, top);
    if actor.trails > 0.0 {
        for &j in &model.trails {
            let past: Vec<_> =
                (0..=TRAIL_STEPS).map(|k| shot.drawn_figure(index, f.w - actor.trails * k as f64 / TRAIL_STEPS as f64, &f.cam)).collect();
            let speed = (past[0].joints[j] - past[TRAIL_STEPS].joints[j]).length() / actor.trails;
            let gain = ((speed - TRAIL_FROM) / TRAIL_FROM).clamp(0.0, 1.0);
            if gain == 0.0 {
                continue;
            }
            let owner = drawing.parts().iter().rposition(|p| p.touches(j)).unwrap_or(0);
            b.curves.push(Curve {
                points: past.iter().map(|p| p.joints[j]).collect(),
                solid: usize::MAX,
                part: usize::MAX,
                closed: false,
                ball: false,
                tube: true,
                id: ids[owner][0],
                base: st.line * 0.55 * gain * actor.scale * m::pow(sref, st.zoom) * m::pow(SCALE0, 1.0 - st.zoom),
                sref,
                gamma: st.depth_gamma,
                color: ink,
                taper: (0..=TRAIL_STEPS).map(|k| 1.0 - k as f64 / TRAIL_STEPS as f64).collect(),
            });
        }
    }
}

#[path = "vector_masks.rs"]
mod masks;

#[cfg(test)]
mod tests {
    use super::plane_depth;
    use mavian_scene::Projected;

    #[test]
    fn chain_depth_stays_at_its_end_joints_beyond_their_projection() {
        let joints = [
            Projected { x: 20.0, y: 90.0, depth: 5.0, scale: 100.0 },
            Projected { x: 20.0, y: 40.0, depth: 4.0, scale: 125.0 },
        ];
        assert_eq!(plane_depth(&joints, (25.0, 65.0), false), 4.5);
        assert_eq!(plane_depth(&joints, (25.0, 110.0), false), 5.0);
        assert_eq!(plane_depth(&joints, (25.0, 20.0), false), 4.0);
    }
}
