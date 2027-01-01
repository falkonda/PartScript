//! What is wrong with a mesh.
use crate::near::Tree;
use crate::{Mesh, Res, Stop, go, join, root};
use kern_math::{Aabb3, Vec3};
use rayon::prelude::*;

/// One side of a triangle. `back` runs from the larger number to the smaller one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Side { pub a: u32, pub b: u32, pub back: bool, pub t: u32 }
/// All of them, those of one edge beside each other.
pub(crate) fn edges(m: &Mesh) -> Vec<Side> {
    let mut l: Vec<Side> = m.t.par_iter().enumerate().flat_map_iter(|(i, t)| (0..3).map(move |k| { let (a, b) = (t[k], t[(k + 1) % 3]); Side { a: a.min(b), b: a.max(b), back: a > b, t: i as u32 } })).collect();
    l.par_sort_unstable();
    l
}

/// What was found. The counts are 0 for a mesh that is fine.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Report {
    pub triangles: usize,
    pub corners: usize,
    /// Parts that do not hang together.
    pub pieces: usize,
    /// Rims where the skin just ends.
    pub holes: usize,
    /// Triangles that face another way than those around them, and those of pieces that are inside out.
    pub turned: usize,
    /// Triangles that lie there twice.
    pub doubled: usize,
    /// Triangles without any area.
    pub empty: usize,
    /// Triangles that run through others.
    pub crossing: usize,
    /// How many pairs of triangles that makes: the work it takes to cut them where they meet.
    pub pairs: usize,
    /// Edges where more than two triangles meet.
    pub crowded: usize,
    /// Pieces so small that they are only dirt.
    pub loose: usize,
    pub area: f64,
    /// Only right if it is closed and nothing crosses.
    pub volume: f64,
    pub closed: bool,
    /// Where it is: the open edges, and the edges of crossing triangles.
    pub rims: Vec<[Vec3; 2]>,
    pub crosses: Vec<[Vec3; 2]>,
}
impl Report {
    pub fn fine(&self) -> bool { self.closed && self.triangles > 0 && self.holes + self.turned + self.doubled + self.empty + self.crossing + self.crowded == 0 }
    /// What is wrong, one after the other, in words. Empty if nothing is.
    pub fn words(&self) -> Vec<String> {
        let n = |n: usize, one: &str, more: &str| (n > 0).then(|| if n == 1 { format!("1 {one}") } else { format!("{n} {more}") });
        [n(self.holes, "hole", "holes"), n(self.turned, "triangle faces the wrong way", "triangles face the wrong way"), n(self.crossing, "triangle runs through others", "triangles run through each other"), n(self.doubled, "triangle lies there twice", "triangles lie there twice"),
            n(self.empty, "triangle has no area", "triangles have no area"), n(self.crowded, "edge has more than two triangles", "edges have more than two triangles"), n(self.loose, "loose bit", "loose bits")].into_iter().flatten().collect()
    }
}

/// A piece this much smaller than the whole is dirt.
pub(crate) const DIRT: f64 = 0.01;

pub fn check(m: &Mesh, stop: Stop<'_>) -> Res<Report> {
    let mut r = Report { triangles: m.t.len(), area: m.area(), volume: m.volume(), ..Report::default() };
    { let mut used = vec![false; m.p.len()]; for c in m.t.iter().flatten() { used[*c as usize] = true; } r.corners = used.into_iter().filter(|u| *u).count(); }
    if m.is_empty() { return Ok(r); }
    let size = m.size();
    let flat = |t: usize| { let [a, b, c] = m.corners(t); let l = (b - a).norm2().max((c - b).norm2()).max((a - c).norm2()); m.across(t).norm2() <= l * (1e-9 * size).powi(2) || m.t[t][0] == m.t[t][1] || m.t[t][1] == m.t[t][2] || m.t[t][2] == m.t[t][0] };
    r.empty = (0..m.t.len()).into_par_iter().filter(|t| flat(*t)).count();
    let mut keys: Vec<[u32; 3]> = m.t.par_iter().map(|t| { let mut k = *t; k.sort_unstable(); k }).collect();
    keys.par_sort_unstable();
    r.doubled = keys.windows(2).filter(|w| w[0] == w[1]).count();
    drop(keys);
    go(stop)?;

    let e = edges(m);
    let runs: Vec<&[Side]> = e.chunk_by(|x, y| (x.a, x.b) == (y.a, y.b)).collect();
    let balance = |c: &[Side]| c.iter().map(|s| if s.back { -1i32 } else { 1 }).sum::<i32>();
    r.closed = runs.iter().all(|c| balance(c) == 0);
    r.crowded = runs.iter().filter(|c| c.len() > 2).count();
    // rims: open edges that hang together at their ends
    let rim: Vec<&Side> = runs.iter().filter(|c| c.len() == 1).map(|c| &c[0]).collect();
    r.rims = rim.iter().map(|s| [m.at(s.a), m.at(s.b)]).collect();
    r.holes = {
        let mut ends: Vec<u32> = rim.iter().flat_map(|s| [s.a, s.b]).collect();
        ends.sort_unstable(); ends.dedup();
        let at = |c: u32| ends.binary_search(&c).unwrap_or(0) as u32;
        let mut up: Vec<u32> = (0..ends.len() as u32).collect();
        for s in &rim { join(&mut up, at(s.a), at(s.b)); }
        (0..ends.len() as u32).filter(|i| root(&mut up, *i) == *i).count()
    };
    // which way they face: from one to the next over every edge with two triangles
    let mut next: Vec<(u32, u32, bool)> = runs.iter().filter(|c| c.len() == 2).flat_map(|c| { let same = c[0].back != c[1].back; [(c[0].t, c[1].t, same), (c[1].t, c[0].t, same)] }).collect();
    next.par_sort_unstable();
    let from: Vec<u32> = { let mut f = vec![0u32; m.t.len() + 1]; for n in &next { f[n.0 as usize + 1] += 1; } for i in 0..m.t.len() { f[i + 1] += f[i]; } f };
    let mut way = vec![0i8; m.t.len()];
    let mut pieces: Vec<Vec<u32>> = vec![];
    for s in 0..m.t.len() {
        if way[s] != 0 { continue; }
        way[s] = 1;
        let mut l = vec![s as u32];
        let mut k = 0;
        while k < l.len() {
            let t = l[k] as usize; k += 1;
            for n in &next[from[t] as usize..from[t + 1] as usize] { let w = way[t]; let o = &mut way[n.1 as usize]; if *o == 0 { *o = if n.2 { w } else { -w }; l.push(n.1); } }
        }
        let back: usize = l.iter().filter(|t| way[**t as usize] < 0).count();
        r.turned += back.min(l.len() - back);
        pieces.push(l);
    }
    let (of, count) = m.pieces();
    r.pieces = count;
    go(stop)?;
    let mut own: Vec<(Aabb3, f64)> = vec![(Aabb3::EMPTY, 0.0); count];
    let o = m.at(m.t[0][0]);
    for (t, k) in of.iter().enumerate() { let c = m.corners(t); let x = &mut own[*k as usize]; x.0 = c.iter().fold(x.0, |b, p| b.include(*p)); let [a, b, c] = c.map(|p| p - o); x.1 += a.dot(b.cross(c)) / 6.0; }
    r.loose = own.iter().filter(|x| x.0.size().norm() < DIRT * size).count();
    // a closed piece that is inside out, and does not lie in another one as its hollow
    if r.closed && r.turned == 0 {
        let counts = { let mut c = vec![0usize; count]; for k in &of { c[*k as usize] += 1; } c };
        if own.iter().any(|x| x.1 < 0.0) {
            let tree = Tree::new(m);
            let mut first = vec![None; count];
            for (t, k) in of.iter().enumerate() { if first[*k as usize].is_none() && !flat(t) { first[*k as usize] = Some(t); } }
            r.turned += (0..count).into_par_iter().filter(|k| own[*k].1 < 0.0 && counts[*k] > 0).filter(|k| {
                let Some(t) = first[*k] else { return false };
                let [a, b, c] = m.corners(t);
                let n = m.across(t).normalized().unwrap_or(Vec3::Z);
                // for a hollow there is material on the side that its skin turns its back to
                !tree.inside((a + b + c) * (1.0 / 3.0) - n * (1e-6 * size))
            }).map(|k| counts[k]).sum::<usize>();
        }
    }
    go(stop)?;
    let x = crossings(m, stop)?;
    let mut l: Vec<u32> = x.iter().flat_map(|p| [p.0, p.1]).collect();
    l.sort_unstable(); l.dedup();
    (r.crossing, r.pairs) = (l.len(), x.len());
    r.crosses = l.iter().take(20_000).flat_map(|t| { let [a, b, c] = m.corners(*t as usize); [[a, b], [b, c], [c, a]] }).collect();
    Ok(r)
}

fn side(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> f64 { let k = |p: Vec3| robust::Coord3D { x: p.x, y: p.y, z: p.z }; robust::orient3d(k(a), k(b), k(c), k(d)) }

/// All pairs of triangles that run through each other or lie on each other. Those that only touch are left out. It is exact.
pub fn crossings(m: &Mesh, stop: Stop<'_>) -> Res<Vec<(u32, u32)>> {
    let tree = Tree::new(m);
    let stopped = std::sync::atomic::AtomicBool::new(false);
    let mut l: Vec<(u32, u32, Meet)> = (0..m.t.len()).into_par_iter().flat_map_iter(|t| {
        let mut l = vec![];
        if t % 4096 == 0 && stop() { stopped.store(true, std::sync::atomic::Ordering::Relaxed); }
        if stopped.load(std::sync::atomic::Ordering::Relaxed) { return l; }
        let a = m.corners(t);
        tree.touching(&Aabb3::from_points(a), &mut |o| if o > t as u32 { let w = cross(m, t, o as usize); if w != Meet::Not { l.push((t as u32, o, w)); } });
        l
    }).collect();
    if stopped.into_inner() { return Err(crate::No::Stopped); }
    if l.iter().any(|p| p.2 == Meet::Lies) {
        // an edge that only lies on a triangle does nothing, unless the skin goes on beyond it on the other side
        let e = edges(m);
        let on = |x: u32, y: u32| {
            let (f, q) = (m.t[x as usize], m.corners(y as usize));
            let s = m.corners(x as usize).map(|c| side(q[0], q[1], q[2], c));
            let Some(k) = (0..3).find(|k| s[*k] != 0.0 && s[(k + 1) % 3] == 0.0 && s[(k + 2) % 3] == 0.0) else { return false };
            let (a, b) = (f[(k + 1) % 3], f[(k + 2) % 3]);
            let w = (a.min(b), a.max(b));
            let i = e.partition_point(|z| (z.a, z.b) < w);
            e[i..].iter().take_while(|z| (z.a, z.b) == w).any(|z| m.t[z.t as usize].iter().any(|c| *c != a && *c != b && side(q[0], q[1], q[2], m.at(*c)) * s[k].signum() < 0.0))
        };
        l = l.into_par_iter().filter(|(x, y, w)| *w == Meet::Cross || on(*x, *y) || on(*y, *x)).collect();
    }
    let mut l: Vec<(u32, u32)> = l.into_iter().map(|p| (p.0, p.1)).collect();
    l.sort_unstable();
    Ok(l)
}
/// How two triangles meet: not at all or as neighbours do, one with an edge on the other, or through each other.
#[derive(Clone, Copy, PartialEq)]
enum Meet { Not, Lies, Cross }
fn cross(m: &Mesh, t: usize, o: usize) -> Meet {
    let (a, b) = (m.t[t], m.t[o]);
    if a[0] == a[1] || a[1] == a[2] || a[2] == a[0] || b[0] == b[1] || b[1] == b[2] || b[2] == b[0] { return Meet::Not; }
    // corners in the same place count as one, whatever their numbers are
    let same = |x: u32, y: u32| x == y || m.at(x) == m.at(y);
    let shared: Vec<(usize, usize)> = (0..3).flat_map(|i| (0..3).map(move |j| (i, j))).filter(|(i, j)| same(a[*i], b[*j])).collect();
    let (p, q) = (m.corners(t), m.corners(o));
    let s: [f64; 3] = q.map(|c| side(p[0], p[1], p[2], c));
    if s.iter().all(|v| *v > 0.0) || s.iter().all(|v| *v < 0.0) { return Meet::Not; }
    if s == [0.0; 3] { return if shared.len() < 3 && flat_overlap(p, q) { Meet::Cross } else { Meet::Not }; }
    let hit = match shared.len() {
        0 => (0..3).any(|k| pierces(q[k], q[(k + 1) % 3], s[k], s[(k + 1) % 3], p)) || (0..3).any(|k| through(p[k], p[(k + 1) % 3], q)),
        1 => { let (i, j) = shared[0]; pierces(q[(j + 1) % 3], q[(j + 2) % 3], s[(j + 1) % 3], s[(j + 2) % 3], p) || through(p[(i + 1) % 3], p[(i + 2) % 3], q) }
        // hinged at an edge they only meet there
        _ => false,
    };
    if !hit { return Meet::Not; }
    // all of it on one side, and an edge in the plane of the other
    let edge = |s: [f64; 3]| s.iter().filter(|v| **v == 0.0).count() == 2;
    if edge(s) || edge(p.map(|c| side(q[0], q[1], q[2], c))) { Meet::Lies } else { Meet::Cross }
}
pub(crate) fn through(a: Vec3, b: Vec3, t: [Vec3; 3]) -> bool { pierces(a, b, side(t[0], t[1], t[2], a), side(t[0], t[1], t[2], b), t) }
/// Whether the line between two points goes through the inside of a triangle, or through one of its edges. `s` says on which side of it they lie.
fn pierces(a: Vec3, b: Vec3, sa: f64, sb: f64, t: [Vec3; 3]) -> bool {
    if sa * sb >= 0.0 && !(sa > 0.0 && sb < 0.0 || sa < 0.0 && sb > 0.0) { return false; }
    let e = [side(a, b, t[0], t[1]), side(a, b, t[1], t[2]), side(a, b, t[2], t[0])];
    let (up, down) = (e.iter().filter(|v| **v > 0.0).count(), e.iter().filter(|v| **v < 0.0).count());
    // through an edge counts, through a corner not
    (up == 0 || down == 0) && up + down >= 2
}
/// Two triangles in one plane that lie on each other.
fn flat_overlap(p: [Vec3; 3], q: [Vec3; 3]) -> bool {
    let n = (p[1] - p[0]).cross(p[2] - p[0]);
    // seen along the axis that is nearest to the normal, so nothing is rounded
    let drop = |v: Vec3| if n.x.abs() >= n.y.abs() && n.x.abs() >= n.z.abs() { [v.y, v.z] } else if n.y.abs() >= n.z.abs() { [v.z, v.x] } else { [v.x, v.y] };
    let turn = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| { let k = |p: [f64; 2]| robust::Coord { x: p[0], y: p[1] }; robust::orient2d(k(a), k(b), k(c)) };
    let left = |t: [Vec3; 3]| { let mut t = t.map(drop); if turn(t[0], t[1], t[2]) < 0.0 { t.swap(1, 2); } t };
    let (p, q) = (left(p), left(q));
    if turn(p[0], p[1], p[2]) == 0.0 || turn(q[0], q[1], q[2]) == 0.0 { return false; }
    // apart if one edge of either has all of the other one on its right or on it
    let apart = |a: &[[f64; 2]; 3], b: &[[f64; 2]; 3]| (0..3).any(|k| b.iter().all(|c| turn(a[k], a[(k + 1) % 3], *c) <= 0.0));
    !apart(&p, &q) && !apart(&q, &p)
}
