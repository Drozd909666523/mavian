//! Correspondence and blending of drawn outlines.
//!
//! An artist draws each view freely: any number of nodes, any curve types. Named
//! marks on the outline say which places correspond between views. Between two
//! marks the outline is resampled uniformly by arc length, with the same number of
//! samples in every view. Blending then works on edge directions and lengths
//! (an intrinsic blend), not on point positions, so a shape turning between two
//! views does not shrink or collapse halfway.
use crate::{ModelError, Point2};
use mavian_core::m;

/// Sample spacing along an outline, in drawing units (metres).
pub const STEP: f64 = 0.003;
/// A turn sharper than this (cosine of 25 degrees) at one node is a corner.
const CORNER_COS: f64 = 0.906;
/// Upper bound of samples on one outline.
pub const MAX_SAMPLES: usize = 4096;

fn sub(a: Point2, b: Point2) -> Point2 {
    (a.0 - b.0, a.1 - b.1)
}
fn length(a: Point2) -> f64 {
    m::hypot(a.0, a.1)
}
pub(crate) fn signed_area(points: &[Point2]) -> f64 {
    points.iter().zip(points.iter().cycle().skip(1)).take(points.len()).map(|(a, b)| a.0 * b.1 - a.1 * b.0).sum::<f64>() * 0.5
}
pub(crate) fn centroid(points: &[Point2]) -> Point2 {
    let n = points.len().max(1) as f64;
    (points.iter().map(|p| p.0).sum::<f64>() / n, points.iter().map(|p| p.1).sum::<f64>() / n)
}

/// A flattened outline with cumulative arc length.
#[derive(Clone, Debug)]
pub(crate) struct Outline {
    pub points: Vec<Point2>,
    pub closed: bool,
    /// cumulative length at each point; for a closed outline the last entry is
    /// followed by the closing edge
    cumulative: Vec<f64>,
    pub total: f64,
    /// arc lengths of sharp corners, where a sample must land exactly
    corners: Vec<f64>,
}
impl Outline {
    pub fn new(points: Vec<Point2>, closed: bool) -> Self {
        let mut cumulative = Vec::with_capacity(points.len());
        let mut s = 0.0;
        for i in 0..points.len() {
            cumulative.push(s);
            if i + 1 < points.len() {
                s += length(sub(points[i + 1], points[i]));
            }
        }
        if closed && points.len() > 1 {
            s += length(sub(points[0], *points.last().unwrap()));
        }
        let n = points.len();
        let corners = (0..n)
            .filter(|&i| closed || (i > 0 && i + 1 < n))
            .filter(|&i| {
                let (a, b, c) = (points[(i + n - 1) % n], points[i], points[(i + 1) % n]);
                let (u, v) = (sub(b, a), sub(c, b));
                let (lu, lv) = (length(u), length(v));
                lu > 0.0 && lv > 0.0 && (u.0 * v.0 + u.1 * v.1) / (lu * lv) < CORNER_COS
            })
            .map(|i| cumulative[i])
            .collect();
        Self { points, closed, cumulative, total: s, corners }
    }
    pub fn reversed(&self) -> Self {
        let mut points = self.points.clone();
        points.reverse();
        if self.closed {
            // keep the start point where it was
            points.rotate_right(1);
        }
        Self::new(points, self.closed)
    }
    fn edges(&self) -> usize {
        if self.closed { self.points.len() } else { self.points.len().saturating_sub(1) }
    }
    /// Arc length of the outline point nearest to `p`.
    pub fn locate(&self, p: Point2) -> f64 {
        let n = self.points.len();
        let mut best = (f64::INFINITY, 0.0);
        for i in 0..self.edges() {
            let a = self.points[i];
            let b = self.points[(i + 1) % n];
            let d = sub(b, a);
            let len2 = d.0 * d.0 + d.1 * d.1;
            let u = if len2 > 0.0 { (((p.0 - a.0) * d.0 + (p.1 - a.1) * d.1) / len2).clamp(0.0, 1.0) } else { 0.0 };
            let q = (a.0 + d.0 * u, a.1 + d.1 * u);
            let dist = length(sub(p, q));
            if dist < best.0 {
                best = (dist, self.cumulative[i] + u * len2.sqrt());
            }
        }
        if n == 1 {
            return 0.0;
        }
        best.1
    }
    /// The point at arc length `s` (wrapped on a closed outline).
    pub fn at(&self, s: f64) -> Point2 {
        let n = self.points.len();
        if n == 1 || self.total <= 0.0 {
            return self.points[0];
        }
        let s = if self.closed { s.rem_euclid(self.total) } else { s.clamp(0.0, self.total) };
        let i = self.cumulative.partition_point(|c| *c <= s).saturating_sub(1).min(self.edges().saturating_sub(1));
        let a = self.points[i];
        let b = self.points[(i + 1) % n];
        let end = if i + 1 < n { self.cumulative[i + 1] } else { self.total };
        let u = if end > self.cumulative[i] { (s - self.cumulative[i]) / (end - self.cumulative[i]) } else { 0.0 };
        (a.0 + (b.0 - a.0) * u, a.1 + (b.1 - a.1) * u)
    }
}

/// Where the corresponding sections of one view begin, in arc length.
#[derive(Clone, Debug)]
pub(crate) struct Sections {
    pub outline: Outline,
    /// start of each section; a closed outline wraps from the last to the first
    pub starts: Vec<f64>,
}
impl Sections {
    pub fn lengths(&self) -> Vec<f64> {
        let total = self.outline.total;
        let k = self.starts.len();
        (0..k)
            .map(|i| {
                if self.outline.closed {
                    (self.starts[(i + 1) % k] - self.starts[i]).rem_euclid(total).max(if k == 1 { total } else { 0.0 })
                } else {
                    self.starts.get(i + 1).copied().unwrap_or(total) - self.starts[i]
                }
            })
            .collect()
    }
    /// Uniform samples with `counts[i]` points per section; an open outline also
    /// gets its end point.
    pub fn sample(&self, counts: &[usize]) -> Vec<Point2> {
        let lengths = self.lengths();
        let total = self.outline.total;
        let mut out = Vec::with_capacity(counts.iter().sum::<usize>() + 1);
        for (i, &n) in counts.iter().enumerate() {
            let mut at: Vec<f64> = (0..n).map(|k| self.starts[i] + lengths[i] * k as f64 / n as f64).collect();
            // snap the nearest free sample onto each sharp corner of this section
            let step = lengths[i] / n as f64;
            let mut taken = vec![false; n];
            taken[0] = true;
            for &c in &self.outline.corners {
                let offset = if self.outline.closed { (c - self.starts[i]).rem_euclid(total) } else { c - self.starts[i] };
                if step <= 0.0 || offset <= 0.0 || offset >= lengths[i] {
                    continue;
                }
                let k = ((offset / step).round() as usize).min(n - 1);
                let k = [k, k.saturating_sub(1), (k + 1).min(n - 1)].into_iter().find(|&k| !taken[k]);
                if let Some(k) = k {
                    taken[k] = true;
                    at[k] = self.starts[i] + offset;
                }
            }
            at.sort_by(f64::total_cmp);
            out.extend(at.iter().map(|s| self.outline.at(*s)));
        }
        if !self.outline.closed {
            out.push(*self.outline.points.last().unwrap());
        }
        out
    }
}

/// Split one view's outline into sections at the named marks, in the order the
/// base view defines. `order` is empty when the outline has no marks.
pub(crate) fn sections(outline: &Outline, marks: &[(String, Point2)], order: &[String], what: &str) -> Result<Sections, ModelError> {
    let find = |name: &str| {
        marks.iter().find(|(n, _)| n == name).map(|(_, p)| *p).ok_or_else(|| ModelError(format!("{what}: mark '{name}' is missing")))
    };
    if marks.len() != order.len() {
        return Err(ModelError(format!("{what}: needs exactly the marks {order:?}")));
    }
    let s: Vec<f64> = order.iter().map(|n| find(n).map(|p| outline.locate(p))).collect::<Result<_, _>>()?;
    if outline.closed {
        if s.is_empty() {
            return Ok(Sections { outline: outline.clone(), starts: vec![0.0] });
        }
        let descents = (0..s.len()).filter(|&i| s[(i + 1) % s.len()] <= s[i]).count();
        if s.len() > 1 && descents != 1 {
            return Err(ModelError(format!("{what}: marks {order:?} must follow the outline in the same order as in the base view")));
        }
        return Ok(Sections { outline: outline.clone(), starts: s });
    }
    if s.windows(2).any(|w| w[1] < w[0]) {
        return Err(ModelError(format!("{what}: marks {order:?} must follow the line in the same order as in the base view")));
    }
    let mut starts = vec![0.0];
    starts.extend(s);
    Ok(Sections { outline: outline.clone(), starts })
}

/// Bring one view's outline to the base view's direction before sectioning.
pub(crate) fn orient(outline: Outline, base: &Outline, marks: &[(String, Point2)], order: &[String]) -> Outline {
    if outline.closed {
        if signed_area(&outline.points) * signed_area(&base.points) < 0.0 {
            return outline.reversed();
        }
        return outline;
    }
    if order.len() >= 2 {
        let pos = |name: &str| marks.iter().find(|(n, _)| n == name).map(|(_, p)| outline.locate(*p));
        if let (Some(a), Some(b)) = (pos(&order[0]), pos(order.last().unwrap()))
            && b < a
        {
            return outline.reversed();
        }
        return outline;
    }
    let (s, e) = (outline.points[0], *outline.points.last().unwrap());
    let (bs, be) = (base.points[0], *base.points.last().unwrap());
    if length(sub(s, bs)) + length(sub(e, be)) > length(sub(s, be)) + length(sub(e, bs)) { outline.reversed() } else { outline }
}

/// Samples per section, shared by all views: dense enough for the longest view.
pub(crate) fn counts(views: &[Sections]) -> Vec<usize> {
    let k = views[0].starts.len();
    let mut counts: Vec<usize> =
        (0..k).map(|i| (views.iter().map(|v| v.lengths()[i]).fold(0.0, f64::max) / STEP).ceil().clamp(2.0, MAX_SAMPLES as f64) as usize).collect();
    let total: usize = counts.iter().sum();
    if total > MAX_SAMPLES {
        for c in &mut counts {
            *c = (*c * MAX_SAMPLES / total).max(2);
        }
    }
    counts
}

fn wrap(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// Edge directions (unwrapped along the outline) and lengths.
fn intrinsic(points: &[Point2], closed: bool) -> (Vec<f64>, Vec<f64>) {
    let n = points.len();
    let edges = if closed { n } else { n - 1 };
    let mut angles = Vec::with_capacity(edges);
    let mut lengths = Vec::with_capacity(edges);
    let mut last: Option<f64> = None;
    for i in 0..edges {
        let d = sub(points[(i + 1) % n], points[i]);
        let l = length(d);
        let a = if l > 1e-12 { m::atan2(d.1, d.0) } else { last.unwrap_or(0.0) };
        let a = match last {
            Some(prev) => prev + wrap(a - prev),
            None => a,
        };
        angles.push(a);
        lengths.push(l);
        last = Some(a);
    }
    (angles, lengths)
}

/// Blend corresponding samples by edge direction and length. Weights must be
/// positive and sum to one. The result keeps the weighted centroid.
pub fn blend(views: &[(&[Point2], f64)], closed: bool) -> Vec<Point2> {
    if views.len() == 1 {
        return views[0].0.to_vec();
    }
    let n = views[0].0.len();
    if n < 2 {
        return views[0].0.to_vec();
    }
    let parts: Vec<_> = views.iter().map(|(p, _)| intrinsic(p, closed)).collect();
    let edges = parts[0].0.len();
    let mut angles = vec![0.0; edges];
    let mut lengths = vec![0.0; edges];
    for ((a, l), (_, w)) in parts.iter().zip(views) {
        // keep each view's first edge within half a turn of the first view's
        let offset = parts[0].0[0] + wrap(a[0] - parts[0].0[0]) - a[0];
        for i in 0..edges {
            angles[i] += w * (a[i] + offset);
            lengths[i] += w * l[i];
        }
    }
    let mut points = Vec::with_capacity(n);
    let mut p = (0.0, 0.0);
    let mut cumulative = Vec::with_capacity(n);
    let mut s = 0.0;
    for i in 0..n {
        points.push(p);
        cumulative.push(s);
        if i < edges {
            let (sn, cs) = m::sin_cos(angles[i]);
            p = (p.0 + lengths[i] * cs, p.1 + lengths[i] * sn);
            s += lengths[i];
        }
    }
    // a closed outline must end where it began: spread the miss along the
    // arc length. An open line keeps its blended shape, chord included.
    if closed && s > 0.0 {
        for (q, c) in points.iter_mut().zip(&cumulative) {
            q.0 -= p.0 * c / s;
            q.1 -= p.1 * c / s;
        }
    }
    let want = views.iter().fold((0.0, 0.0), |acc, (v, w)| {
        let c = centroid(v);
        (acc.0 + w * c.0, acc.1 + w * c.1)
    });
    let have = centroid(&points);
    for q in &mut points {
        q.0 += want.0 - have.0;
        q.1 += want.1 - have.1;
    }
    points
}

#[cfg(test)]
mod tests {
    use super::*;
    fn square(r: f64, turn: f64) -> Vec<Point2> {
        let (s, c) = m::sin_cos(turn);
        let raw: Vec<Point2> = [(-r, -r), (r, -r), (r, r), (-r, r)].iter().map(|p| (p.0 * c - p.1 * s, p.0 * s + p.1 * c)).collect();
        let o = Outline::new(raw, true);
        let sec = Sections { outline: o, starts: vec![0.0] };
        sec.sample(&[64])
    }
    #[test]
    fn blending_a_turning_shape_keeps_its_size() {
        let a = square(1.0, 0.0);
        let b = square(1.0, std::f64::consts::FRAC_PI_2 * 0.9);
        let mid = blend(&[(&a, 0.5), (&b, 0.5)], true);
        let area = signed_area(&mid).abs();
        // a point lerp of the same two squares loses about a third of the area
        assert!((area - 4.0).abs() < 0.05, "area {area}");
    }
    #[test]
    fn one_view_or_equal_views_come_back_unchanged() {
        let a = square(0.5, 0.3);
        assert_eq!(blend(&[(&a, 1.0)], true), a);
        let same = blend(&[(&a, 0.25), (&a, 0.75)], true);
        assert!(same.iter().zip(&a).all(|(p, q)| length(sub(*p, *q)) < 1e-9));
    }
    #[test]
    fn open_lines_turn_without_shortening() {
        let a: Vec<Point2> = (0..=10).map(|i| (i as f64 * 0.1, 0.0)).collect();
        let b: Vec<Point2> = (0..=10).map(|i| (0.0, i as f64 * 0.1)).collect();
        let mid = blend(&[(&a, 0.5), (&b, 0.5)], false);
        // a point lerp would give a 0.71 long diagonal
        let chord = sub(mid[10], mid[0]);
        assert!((length(chord) - 1.0).abs() < 1e-9 && (chord.0 - chord.1).abs() < 1e-9);
        let c = centroid(&mid);
        assert!((c.0 - 0.25).abs() < 1e-9 && (c.1 - 0.25).abs() < 1e-9);
    }
    #[test]
    fn marks_split_outlines_into_corresponding_sections() {
        let o = Outline::new(vec![(0., 0.), (4., 0.), (4., 1.), (0., 1.)], true);
        let marks = vec![("a".to_string(), (2.0, 0.0)), ("b".to_string(), (2.0, 1.0))];
        let order = vec!["a".to_string(), "b".to_string()];
        let s = sections(&o, &marks, &order, "test").unwrap();
        assert_eq!(s.lengths(), vec![5.0, 5.0]);
        let swapped = vec!["b".to_string(), "a".to_string()];
        assert!(sections(&o, &marks, &swapped, "test").is_ok());
        let three = vec![("a".to_string(), (2.0, 0.0)), ("b".to_string(), (2.0, 1.0)), ("c".to_string(), (4.0, 0.5))];
        let wrong = vec!["a".to_string(), "b".to_string(), "c".to_string()];
        assert!(sections(&o, &three, &wrong, "test").is_err());
    }
}
