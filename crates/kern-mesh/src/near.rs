//! Which triangles are near, and how far two meshes lie apart.
use crate::Mesh;
use kern_math::{Aabb3, Vec3};
use rayon::prelude::*;

#[derive(Clone, Copy)]
struct Box3 { b: Aabb3, /** First in the order of a leaf, or the second child. */ at: u32, /** Triangles of a leaf, 0 for a branch. The first child follows it. */ n: u32 }
/// The triangles of a mesh in boxes in boxes.
pub struct Tree<'a> { pub m: &'a Mesh, boxes: Vec<Box3>, order: Vec<u32> }

fn far(b: &Aabb3, p: Vec3) -> f64 { let d = (b.min - p).max(p - b.max).max(Vec3::ZERO); d.norm2() }

impl<'a> Tree<'a> {
    pub fn new(m: &'a Mesh) -> Self {
        let mut items: Vec<(Aabb3, u32)> = (0..m.t.len()).into_par_iter().map(|t| (Aabb3::from_points(m.corners(t)), t as u32)).collect();
        let mut boxes = vec![Box3 { b: Aabb3::EMPTY, at: 0, n: 0 }; nodes(items.len()).0];
        if !items.is_empty() { grow(&mut items, 0, &mut boxes, 0); }
        Self { m, boxes, order: items.into_iter().map(|i| i.1).collect() }
    }
    /// The squared distance to the nearest triangle and which one it is, if it is nearer than `most` (squared).
    pub fn nearest(&self, p: Vec3, most: f64) -> Option<(f64, u32)> {
        if self.boxes.is_empty() { return None; }
        let mut best = (most, u32::MAX);
        // one place for each level, and the tree is balanced
        let mut open = [(0.0f64, 0u32); 64];
        let mut n = 1;
        while n > 0 {
            n -= 1;
            let (d, i) = open[n];
            if d >= best.0 { continue; }
            let x = &self.boxes[i as usize];
            if x.n > 0 { for t in &self.order[x.at as usize..(x.at + x.n) as usize] { let d = to_triangle(p, self.m.corners(*t as usize)).norm2(); if d < best.0 { best = (d, *t); } } continue; }
            let (l, r) = (i + 1, x.at);
            let (dl, dr) = (far(&self.boxes[l as usize].b, p), far(&self.boxes[r as usize].b, p));
            if dl < dr { open[n] = (dr, r); open[n + 1] = (dl, l); } else { open[n] = (dl, l); open[n + 1] = (dr, r); }
            n += 2;
        }
        (best.1 != u32::MAX).then_some(best)
    }
    /// All triangles whose box touches this one.
    pub fn touching(&self, b: &Aabb3, f: &mut impl FnMut(u32)) {
        let mut open = vec![0u32];
        while let Some(i) = open.pop() {
            let Some(x) = self.boxes.get(i as usize) else { return };
            if !x.b.intersects(b) { continue; }
            if x.n > 0 { for t in &self.order[x.at as usize..(x.at + x.n) as usize] { f(*t); } } else { open.push(x.at); open.push(i + 1); }
        }
    }
    /// How often the skin goes around a point: 1 inside of a closed mesh, 0 outside. Counted along one line, so it is off by some if that hits an edge.
    pub fn winding(&self, p: Vec3, dir: Vec3) -> i32 {
        let mut n = 0;
        let mut open = vec![0u32];
        while let Some(i) = open.pop() {
            let Some(x) = self.boxes.get(i as usize) else { return 0 };
            if !meets(&x.b, p, dir) { continue; }
            if x.n == 0 { open.push(x.at); open.push(i + 1); continue; }
            for t in &self.order[x.at as usize..(x.at + x.n) as usize] {
                let [a, b, c] = self.m.corners(*t as usize).map(|q| q - p);
                let (u, v, w) = (dir.dot(b.cross(c)), dir.dot(c.cross(a)), dir.dot(a.cross(b)));
                if !((u > 0.0 && v > 0.0 && w > 0.0) || (u < 0.0 && v < 0.0 && w < 0.0)) { continue; }
                if (a * u + b * v + c * w).dot(dir) / (u + v + w) > 0.0 { n += if u > 0.0 { 1 } else { -1 }; }
            }
        }
        n
    }
    /// The same along three lines, and what most of them say.
    pub fn inside(&self, p: Vec3) -> bool {
        let l = [Vec3::new(0.5377, 0.2189, 0.8142), Vec3::new(-0.7311, 0.6137, 0.2983), Vec3::new(0.1093, -0.8872, 0.4481)].map(|d| self.winding(p, d) > 0);
        (l[0] as u8 + l[1] as u8 + l[2] as u8) >= 2
    }
}
fn meets(b: &Aabb3, p: Vec3, d: Vec3) -> bool {
    let (mut lo, mut hi) = (0.0f64, f64::INFINITY);
    for (a, c, p, d) in [(b.min.x, b.max.x, p.x, d.x), (b.min.y, b.max.y, p.y, d.y), (b.min.z, b.max.z, p.z, d.z)] { let (s, t) = ((a - p) / d, (c - p) / d); lo = lo.max(s.min(t)); hi = hi.min(s.max(t)); }
    lo <= hi * (1.0 + 1e-12) + 1e-12
}
/// How many boxes so many triangles need, and one more of them.
fn nodes(n: usize) -> (usize, usize) {
    if n <= 5 { return (usize::from(n > 0), 1); }
    if n == 6 { return (1, 3); }
    let (x, y) = nodes(n / 2);
    if n % 2 == 0 { (1 + 2 * x, 1 + x + y) } else { (1 + x + y, 1 + 2 * y) }
}
/// Fills `out`, whose first place is `me` in the whole.
fn grow(l: &mut [(Aabb3, u32)], at: u32, out: &mut [Box3], me: u32) {
    let b = l.iter().fold(Aabb3::EMPTY, |b, x| b.union(x.0));
    if l.len() <= 6 { out[0] = Box3 { b, at, n: l.len() as u32 }; return; }
    let s = b.size();
    let key = |x: &(Aabb3, u32)| { let c = x.0.min + x.0.max; if s.x >= s.y && s.x >= s.z { c.x } else if s.y >= s.z { c.y } else { c.z } };
    let h = l.len() / 2;
    l.select_nth_unstable_by(h, |x, y| key(x).total_cmp(&key(y)).then(x.1.cmp(&y.1)));
    let (x, y) = l.split_at_mut(h);
    let k = nodes(h).0;
    let r = me + 1 + k as u32;
    out[0] = Box3 { b, at: r, n: 0 };
    let (p, q) = out[1..].split_at_mut(k);
    if x.len() > 4000 { rayon::join(|| grow(x, at, p, me + 1), || grow(y, at + h as u32, q, r)); } else { grow(x, at, p, me + 1); grow(y, at + h as u32, q, r); }
}

/// The way from a point to the nearest place of a triangle.
pub fn to_triangle(p: Vec3, [a, b, c]: [Vec3; 3]) -> Vec3 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let on = |v: f64, w: f64| a + ab * v + ac * w - p;
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 { return on(0.0, 0.0); }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 { return on(1.0, 0.0); }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 && d1 > d3 { return on(d1 / (d1 - d3), 0.0); }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 { return on(0.0, 1.0); }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 && d2 > d6 { return on(0.0, d2 / (d2 - d6)); }
    let va = d3 * d6 - d5 * d4;
    let (e, f) = (d4 - d3, d5 - d6);
    if va <= 0.0 && e >= 0.0 && f >= 0.0 && e + f > 0.0 { let w = e / (e + f); return on(1.0 - w, w); }
    let s = va + vb + vc;
    if s > 0.0 { return on(vb / s, vc / s); }
    // a line: whichever end is nearest is near enough
    [on(0.0, 0.0), on(1.0, 0.0), on(0.0, 1.0)].into_iter().min_by(|x, y| x.norm2().total_cmp(&y.norm2())).unwrap_or(Vec3::ZERO)
}

/// How far two skins lie apart.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Off { /** At the worst place. */ pub most: f64, /** On average over the area, as the root of the mean square. */ pub mean: f64 }
impl Off { pub(crate) fn and(self, o: Self) -> Self { Self { most: self.most.max(o.most), mean: self.mean.max(o.mean) } } }

/// Measured both ways, at the corners, the edges and the middle of each triangle, and closer together where one is large.
pub fn off(a: &Mesh, b: &Mesh) -> Off { if a.is_empty() || b.is_empty() { return Off::default(); } let (x, y) = rayon::join(|| from(a, &Tree::new(b)), || from(b, &Tree::new(a))); x.and(y) }
/// How far a mesh lies from another one, but not the other way.
pub fn from(a: &Mesh, to: &Tree<'_>) -> Off { over(a, to, f64::INFINITY).0 }
/// And the places that are farther off than `limit`, as boxes that reach to what they should have met.
pub(crate) fn over(a: &Mesh, to: &Tree<'_>, limit: f64) -> (Off, Vec<Aabb3>) {
    // about as many places as there are corners in the finer one, but never fewer than twenty thousand
    let cell = a.area() / (a.t.len().max(to.m.t.len()).max(20_000) as f64);
    let used: Vec<usize> = { let mut used = vec![false; a.p.len()]; for c in a.t.iter().flatten() { used[*c as usize] = true; } (0..a.p.len()).filter(|i| used[*i]).collect() };
    let corners: Vec<f64> = used.par_iter().map(|i| to.nearest(a.p[*i], f64::INFINITY).map_or(0.0, |d| d.0)).collect();
    let far = |d: f64| d > limit * limit;
    let mut bad: Vec<Aabb3> = corners.iter().zip(used).filter(|(d, _)| far(**d)).map(|(d, i)| Aabb3::from_points([a.p[i]]).inflate(d.sqrt() * 2.0)).collect();
    let inner: Vec<(f64, f64, f64, Vec3)> = (0..a.t.len()).into_par_iter().map(|t| {
        let [x, y, z] = a.corners(t);
        let area = (y - x).cross(z - x).norm() / 2.0;
        let n = ((area / cell).sqrt().ceil() as usize).clamp(1, 60);
        let (mut most, mut sum, mut count, mut near) = (0.0f64, 0.0, 0.0, f64::INFINITY);
        let mut worst = x;
        for i in 0..n { for j in 0..n - i { for up in [false, true] {
            if up && j + i + 1 >= n { continue; }
            let k = if up { 2.0 } else { 1.0 } / 3.0;
            let (u, v) = ((i as f64 + k) / n as f64, (j as f64 + k) / n as f64);
            let p = x + (y - x) * u + (z - x) * v;
            // the next place is only one step away from this one
            let d = to.nearest(p, near).or_else(|| to.nearest(p, f64::INFINITY)).map_or(0.0, |d| d.0);
            near = (d.sqrt() + (area * 2.0).sqrt() * 2.0).powi(2);
            if d > most { most = d; worst = p; } sum += d; count += 1.0;
        } } }
        (most, if count > 0.0 { sum / count * area } else { 0.0 }, area, worst)
    }).collect();
    bad.extend(inner.iter().filter(|x| far(x.0)).map(|x| Aabb3::from_points([x.3]).inflate(x.0.sqrt() * 2.0)));
    let (most, s, area) = inner.iter().fold((0.0f64, 0.0, 0.0), |s, x| (s.0.max(x.0), s.1 + x.1, s.2 + x.2));
    (Off { most: corners.into_iter().fold(most, f64::max).sqrt(), mean: if area > 0.0 { (s / area).sqrt() } else { 0.0 } }, bad)
}

/// How far two meshes lie apart. 0 if they touch, or if one of them is inside of the other.
pub fn distance(a: &Mesh, b: &Mesh) -> f64 {
    if a.is_empty() || b.is_empty() { return f64::INFINITY; }
    let (a, b) = if a.t.len() <= b.t.len() { (a, b) } else { (b, a) };
    let (ta, tb) = (Tree::new(a), Tree::new(b));
    // a corner of each piece is enough to know whether it lies inside
    let lies_in = |x: &Mesh, t: &Tree<'_>| { if !t.m.is_closed() { return false; } let (of, n) = x.pieces(); let mut seen = vec![false; n]; x.t.iter().zip(of).any(|(f, k)| !std::mem::replace(&mut seen[k as usize], true) && t.inside(x.at(f[0]))) };
    if lies_in(a, &tb) || lies_in(b, &ta) { return 0.0; }
    let best = std::sync::atomic::AtomicU64::new(f64::INFINITY.to_bits());
    // (the bits of numbers that are not negative have the same order as they have)
    let less = |d: f64| { best.fetch_min(d.to_bits(), std::sync::atomic::Ordering::Relaxed); };
    let now = || f64::from_bits(best.load(std::sync::atomic::Ordering::Relaxed));
    a.t.par_iter().step_by((a.t.len() / 2000).max(1)).for_each(|t| if let Some(d) = tb.nearest(a.at(t[0]), now()) { less(d.0); });
    (0..a.t.len()).into_par_iter().for_each(|t| {
        let p = a.corners(t);
        let r = Aabb3::from_points(p);
        let gap = |x: &Box3| (x.b.min - r.max).max(r.min - x.b.max).max(Vec3::ZERO).norm2();
        let mut open = vec![0u32];
        while let Some(i) = open.pop() {
            let x = &tb.boxes[i as usize];
            if gap(x) >= now() { continue; }
            if x.n > 0 { for o in &tb.order[x.at as usize..(x.at + x.n) as usize] { less(between(p, b.corners(*o as usize))); } }
            else { let (l, r) = (i + 1, x.at); if gap(&tb.boxes[l as usize]) < gap(&tb.boxes[r as usize]) { open.push(r); open.push(l); } else { open.push(l); open.push(r); } }
        }
    });
    let d = now().sqrt();
    if d < 1e-12 * (a.size() + b.size()) { 0.0 } else { d }
}
/// The squared distance of two triangles.
fn between(p: [Vec3; 3], q: [Vec3; 3]) -> f64 {
    let mut d = f64::INFINITY;
    for k in 0..3 {
        d = d.min(to_triangle(p[k], q).norm2()).min(to_triangle(q[k], p).norm2());
        for j in 0..3 { d = d.min(lines(p[k], p[(k + 1) % 3], q[j], q[(j + 1) % 3])); }
        for (a, b, t) in [(p[k], p[(k + 1) % 3], q), (q[k], q[(k + 1) % 3], p)] { if crate::check::through(a, b, t) { return 0.0; } }
    }
    d
}
/// The squared distance of two lines with ends.
fn lines(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> f64 {
    let (u, v, w) = (b - a, d - c, a - c);
    let (uu, vv, uv, uw, vw) = (u.norm2(), v.norm2(), u.dot(v), u.dot(w), v.dot(w));
    let k = uu * vv - uv * uv;
    let mut s = if k > 1e-14 * uu * vv { ((uv * vw - vv * uw) / k).clamp(0.0, 1.0) } else { 0.0 };
    let mut t = if vv > 0.0 { (uv * s + vw) / vv } else { 0.0 };
    if !(0.0..=1.0).contains(&t) { t = t.clamp(0.0, 1.0); s = if uu > 0.0 { ((uv * t - uw) / uu).clamp(0.0, 1.0) } else { 0.0 }; }
    (w + u * s - v * t).norm2()
}
