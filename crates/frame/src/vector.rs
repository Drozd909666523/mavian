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
    let mesh = paths_union(polygons, normalize);
    if painted {
        for t in mesh.indices.as_chunks::<3>().0 {
            let p = t.map(|i| {
                let p = mesh.vertices[i as usize];
                let p = (p[0] as f64, p[1] as f64);
                b.cam.unproject(p.0, p.1, depth(p))
            });
            b.tri(id, p[0], p[1], p[2]);
        }
    }
    for path in boundaries(&mesh) {
        curve(b, id, &path, true, depth, style);
    }
}
fn paint(p: &Paint, paper: [f32; 4], ink: [f32; 4]) -> [f32; 4] {
    match p {
        Paint::Paper => paper,
        Paint::Ink => ink,
        Paint::Color(c) => *c,
    }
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
    let paper = color(&st.paper);
    let sref = f.cam.project(fig.joints[model.root]).map_or(SCALE0, |p| p.scale);
    let forms = actor.art.forms_at(f.w);
    for (k, part) in drawing.parts().iter().enumerate() {
        let id = ids[k][0];
        let start = b.out.len();
        let over_start = overrides.len() as u32;
        for (a, below) in drawing.over() {
            if a == &part.name {
                overrides.push(ids[drawing.part(below).unwrap()][0]);
            }
        }
        let count = overrides.len() as u32 - over_start;
        parts[id as usize] = PartStyle {
            fill: if f.flash { ink } else { part.style.fill.as_ref().map_or(paper, |p| paint(p, paper, ink)) },
            line: ink,
            sref: sref as f32,
            gamma: 1.0,
            group: id,
            _pad: [1, 0, 0],
            over_start,
            over_count: count,
            bias: (0.05 * actor.scale) as f32,
            ..PartStyle::default()
        };
        let base = st.line * part.style.line * actor.scale * m::pow(sref, st.zoom) * m::pow(SCALE0, 1.0 - st.zoom);
        let style = (base, sref, ink);
        let shift = part.style.depth * actor.scale;
        match &part.kind {
            DrawKind::Contour { joint, end, orient, .. } => {
                let Some(origin) = f.cam.project(fig.joints[*joint]) else { continue };
                let destination = match end {
                    Some(j) => {
                        let Some(p) = f.cam.project(fig.joints[*j]) else { continue };
                        Some(p)
                    }
                    None => None,
                };
                let axis = if let Some(e) = &destination {
                    (e.x - origin.x, e.y - origin.y)
                } else if let Some([a, z]) = orient {
                    match (f.cam.project(fig.joints[*a]), f.cam.project(fig.joints[*z])) {
                        (Some(a), Some(z)) => (z.x - a.x, z.y - a.y),
                        _ => (0.0, -1.0),
                    }
                } else {
                    (0.0, -1.0)
                };
                let len = length(axis);
                let up = if len > 1e-8 { (axis.0 / len, axis.1 / len) } else { (0.0, -1.0) };
                let right = (-up.1, up.0);
                let ys = if destination.is_some() { len } else { origin.scale * actor.scale };
                let xs = origin.scale * actor.scale;
                let path = part.path(&forms, actor.art.variant(&part.name, f.w)).unwrap();
                let local = path.flatten(0.2 / xs.max(ys).max(1.0));
                let points: Vec<_> = local
                    .iter()
                    .map(|p| (origin.x + right.0 * p.0 * xs + up.0 * p.1 * ys, origin.y + right.1 * p.0 * xs + up.1 * p.1 * ys))
                    .collect();
                let depth = |p: Point2| {
                    origin.depth
                        + destination
                            .as_ref()
                            .map_or(0.0, |e| (e.depth - origin.depth) * (dot(sub(p, (origin.x, origin.y)), up) / len.max(1e-8)).clamp(0.0, 1.0))
                        - shift
                };
                if points.iter().any(|p| depth(*p) <= f.cam.near) {
                    continue;
                }
                if part.style.fill.is_some() {
                    fill(b, id, &[points], false, true, &depth, style);
                } else {
                    curve(b, id, &points, path.closed(), &depth, style);
                }
            }
            DrawKind::Ribbon { joints, widths } => {
                let anchors: Option<Vec<_>> = joints.iter().map(|j| f.cam.project(fig.joints[*j])).collect();
                let Some(anchors) = anchors else { continue };
                if anchors.iter().any(|p| p.depth - shift <= f.cam.near) {
                    continue;
                }
                let radii: Vec<_> = anchors.iter().zip(widths).map(|(p, w)| p.scale * w * actor.scale).collect();
                let mut polygons = Vec::new();
                for (a, p) in anchors.iter().enumerate() {
                    let r = radii[a];
                    let steps = ((r / 0.2).sqrt() * std::f64::consts::PI).ceil().clamp(12.0, 96.0) as usize;
                    polygons.push(
                        (0..steps)
                            .map(|i| {
                                let t = std::f64::consts::TAU * i as f64 / steps as f64;
                                (p.x + r * m::cos(t), p.y + r * m::sin(t))
                            })
                            .collect(),
                    );
                    if a == 0 {
                        continue;
                    }
                    let prev = &anchors[a - 1];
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
