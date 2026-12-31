//! Fewer triangles, as close to the old skin as so few can be.
//!
//! Edges shrink to a point, always the one next that costs least: Garland and Heckbert, "Surface simplification using quadric error metrics" (1997).
//! The new point lies where it is nearest to all planes that it stands for. Large meshes are worked on in parts side by side, up to a cost that is the
//! same for all of them, and the last steps go over the whole. The result is measured against the old mesh, it is not guessed.
use crate::check::edges;
use crate::near::{Off, Tree, off, over};
use crate::{Mesh, No, Res, Stop, crossings, go};
use kern_math::{Aabb3, Vec3};
use rayon::prelude::*;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Goal { /** So many triangles, or as few as the shape allows. */ Count(usize), /** As few as possible, and nowhere farther off than this. */ Off(f64) }

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Less { pub mesh: Mesh, /** Measured both ways. */ pub off: Off }

/// Planes, each with an area: the sum of the squared distances of a point from them.
#[derive(Clone, Copy, Default)]
struct Planes { a: [f64; 6], b: Vec3, c: f64, w: f64 }
impl Planes {
    fn one(n: Vec3, o: Vec3, w: f64) -> Self { let d = -n.dot(o); Self { a: [n.x * n.x, n.x * n.y, n.x * n.z, n.y * n.y, n.y * n.z, n.z * n.z].map(|v| v * w), b: n * (w * d), c: w * d * d, w } }
    fn add(&mut self, o: &Self) { for i in 0..6 { self.a[i] += o.a[i]; } self.b = self.b + o.b; self.c += o.c; self.w += o.w; }
    fn at(&self, p: Vec3) -> f64 { let a = &self.a; (p.x * (a[0] * p.x + 2.0 * (a[1] * p.y + a[2] * p.z + self.b.x)) + p.y * (a[3] * p.y + 2.0 * (a[4] * p.z + self.b.y)) + p.z * (a[5] * p.z + 2.0 * self.b.z) + self.c).max(0.0) }
    /// The point nearest to all of them, held a little to `mid` in the directions that none of them say anything about.
    fn best(&self, mid: Vec3) -> Option<Vec3> {
        let k = 1e-3 * (self.a[0] + self.a[3] + self.a[5]);
        let a = [self.a[0] + k, self.a[1], self.a[2], self.a[3] + k, self.a[4], self.a[5] + k];
        let r = mid * k - self.b;
        let (x, y, z) = (a[3] * a[5] - a[4] * a[4], a[2] * a[4] - a[1] * a[5], a[1] * a[4] - a[2] * a[3]);
        let d = a[0] * x + a[1] * y + a[2] * z;
        if !(d > 1e-60) { return None; }
        let (u, v, w) = (a[0] * a[5] - a[2] * a[2], a[1] * a[2] - a[0] * a[4], a[0] * a[3] - a[1] * a[1]);
        Some(Vec3::new(x * r.x + y * r.y + z * r.z, y * r.x + u * r.y + v * r.z, z * r.x + v * r.y + w * r.z) * (1.0 / d))
    }
}

/// How dear a step is: by the area it moves, or only by how far.
#[derive(Clone, Copy, PartialEq)]
enum By { Area, Way }
#[derive(Clone, Copy, PartialEq)]
struct Cost(f32);
impl Eq for Cost {}
impl PartialOrd for Cost { fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
impl Ord for Cost { fn cmp(&self, o: &Self) -> std::cmp::Ordering { self.0.total_cmp(&o.0) } }
type Edge = Reverse<(Cost, u32, u32, u32, u32)>;

const NONE: u32 = u32::MAX;
/// A mesh, or a part of one, that shrinks.
struct Work {
    p: Vec<Vec3>, q: Vec<Planes>, t: Vec<[u32; 3]>,
    /// The first corner of each point, and the next one of the same point. Corner 3 t + k is that of triangle t.
    head: Vec<u32>, next: Vec<u32>,
    /// Points that must not move, and those at an open rim.
    held: Vec<bool>, rim: Vec<bool>,
    /// How much dearer than usual a point is, where something went wrong before.
    dear: Vec<f32>,
    stamp: Vec<u32>, mark: Vec<u32>, now: u32,
    live: usize, heap: BinaryHeap<Edge>, by: By,
}
impl Work {
    fn new(p: Vec<Vec3>, q: Vec<Planes>, t: Vec<[u32; 3]>, held: Vec<bool>, rim: Vec<bool>, dear: Vec<f32>, by: By) -> Self {
        let n = p.len();
        let (mut head, mut next) = (vec![NONE; n], vec![NONE; t.len() * 3]);
        for (i, f) in t.iter().enumerate().rev() { for k in (0..3).rev() { let c = (i * 3 + k) as u32; next[c as usize] = head[f[k] as usize]; head[f[k] as usize] = c; } }
        let mut w = Self { live: t.len(), p, q, t, head, next, held, rim, dear, stamp: vec![0; n], mark: vec![0; n], now: 0, heap: BinaryHeap::new(), by };
        w.fill();
        w
    }
    /// All edges with their costs.
    fn fill(&mut self) {
        let w = &*self;
        let l: Vec<Edge> = w.t.par_iter().with_min_len(2048).flat_map_iter(|f| (0..3).filter_map(move |k| {
            if f[0] == NONE { return None; }
            let (a, b) = (f[k], f[(k + 1) % 3]);
            // an open edge comes only once, whichever way it runs
            if a > b && !(w.rim[a as usize] && w.rim[b as usize]) || w.held[a as usize] || w.held[b as usize] { return None; }
            let (a, b) = (a.min(b), a.max(b));
            Some(Reverse((Cost(w.cost(a, b).0 as f32), a, b, w.stamp[a as usize], w.stamp[b as usize])))
        })).collect();
        self.heap = l.into();
    }
    fn cost(&self, a: u32, b: u32) -> (f64, Vec3) {
        let (x, y) = (self.p[a as usize], self.p[b as usize]);
        let mut s = self.q[a as usize];
        s.add(&self.q[b as usize]);
        let mid = (x + y) * 0.5;
        let len = x.dist(y);
        let mut best = (s.at(mid), mid);
        for c in [Some(x), Some(y), s.best(mid).filter(|c| c.dist(mid) < 2.0 * len)].into_iter().flatten() { let e = s.at(c); if e < best.0 { best = (e, c); } }
        // where all of it is flat the short ones go first
        let e = best.0 + 1e-9 * len * len * s.w;
        (e * self.times(a, b, s.w), best.1)
    }
    fn times(&self, a: u32, b: u32, w: f64) -> f64 { f64::from(self.dear[a as usize].max(self.dear[b as usize])) / if self.by == By::Way { w.max(1e-300) } else { 1.0 } }
    /// The triangles at a point; those that are gone are taken out of the list on the way.
    fn around(&mut self, a: u32, l: &mut Vec<u32>) {
        l.clear();
        let (mut c, mut last) = (self.head[a as usize], NONE);
        while c != NONE {
            let n = self.next[c as usize];
            if self.t[c as usize / 3][0] == NONE { if last == NONE { self.head[a as usize] = n; } else { self.next[last as usize] = n; } } else { l.push(c / 3); last = c; }
            c = n;
        }
    }
    /// Shrinks edges as long as they cost no more than `most`, down to `least` triangles.
    fn run(&mut self, most: f64, least: usize, stop: Stop<'_>) -> Res<()> {
        let (mut fa, mut fb) = (vec![], vec![]);
        let mut count = 0u32;
        while self.live > least {
            let Some(Reverse(e)) = self.heap.peek().copied() else { break };
            if f64::from(e.0.0) > most { break; }
            self.heap.pop();
            let (a, b) = (e.1, e.2);
            if self.stamp[a as usize] != e.3 || self.stamp[b as usize] != e.4 { continue; }
            count += 1;
            if count % 8192 == 0 { go(stop)?; }
            self.around(a, &mut fa);
            self.around(b, &mut fb);
            // the points that both have beside them: one for each triangle at the edge, or the skin would be pinched together
            let m = self.now + 1;
            self.now += 2;
            let mut at = 0;
            for f in &fa { let f = self.t[*f as usize]; if f.contains(&b) { at += 1; } for c in f { self.mark[c as usize] = m; } }
            let mut both = 0;
            for f in &fb { for c in self.t[*f as usize] { if c != a && c != b && self.mark[c as usize] == m { self.mark[c as usize] = m + 1; both += 1; } } }
            let open = at == 1;
            if at == 0 || at > 2 || both != at || !open && self.rim[a as usize] && self.rim[b as usize] { continue; }
            if fb.iter().any(|f| { let f = self.t[*f as usize]; !f.contains(&a) && f.iter().filter(|c| **c != b && self.mark[**c as usize] == m + 1).count() == 2 }) { continue; }
            let to = self.cost(a, b).1;
            let to = if self.fits(a, b, &fa, &fb, to) { to } else {
                // one of the two ends may still do, if it is not much worse
                let mut s = self.q[a as usize];
                s.add(&self.q[b as usize]);
                let k = self.times(a, b, s.w);
                let mut l = [self.p[a as usize], self.p[b as usize]].map(|p| (s.at(p) * k, p));
                l.sort_by(|x, y| x.0.total_cmp(&y.0));
                match l.into_iter().find(|(c, p)| *c <= 2.0 * f64::from(e.0.0) && self.fits(a, b, &fa, &fb, *p)) { Some(x) => x.1, None => continue }
            };
            self.p[a as usize] = to;
            let q = self.q[b as usize];
            self.q[a as usize].add(&q);
            self.rim[a as usize] |= self.rim[b as usize];
            self.dear[a as usize] = self.dear[a as usize].max(self.dear[b as usize]);
            for f in &fb { let g = &mut self.t[*f as usize]; if g.contains(&a) { *g = [NONE; 3]; self.live -= 1; } else { for c in g.iter_mut() { if *c == b { *c = a; } } } }
            // the corners of b go on the end of those of a
            let mut c = self.head[a as usize];
            if c == NONE { self.head[a as usize] = self.head[b as usize]; } else { while self.next[c as usize] != NONE { c = self.next[c as usize]; } self.next[c as usize] = self.head[b as usize]; }
            self.head[b as usize] = NONE;
            self.stamp[b as usize] = NONE;
            self.stamp[a as usize] += 1;
            self.around(a, &mut fa);
            self.now += 1;
            let m = self.now;
            for f in &fa { for c in self.t[*f as usize] {
                if c == a || self.mark[c as usize] == m || self.held[c as usize] { continue; }
                self.mark[c as usize] = m;
                self.heap.push(Reverse((Cost(self.cost(a, c).0 as f32), a, c, self.stamp[a as usize], self.stamp[c as usize])));
            } }
        }
        Ok(())
    }
    /// No triangle turns over or folds back onto the next one, and none gets thinner than it was if it is thin.
    fn fits(&self, a: u32, b: u32, fa: &[u32], fb: &[u32], to: Vec3) -> bool {
        let mut fan: [(u32, Vec3); 48] = [(NONE, Vec3::ZERO); 48];
        let mut n = 0;
        [(a, b, fa), (b, a, fb)].into_iter().all(|(u, w, l)| l.iter().all(|f| {
            let f = self.t[*f as usize];
            if f.contains(&w) { return true; }
            let k = f.iter().position(|c| *c == u).unwrap_or(0);
            let (o, x, y) = (self.p[u as usize], self.p[f[(k + 1) % 3] as usize], self.p[f[(k + 2) % 3] as usize]);
            let (old, new) = ((x - o).cross(y - o), (x - to).cross(y - to));
            let (lo, ln) = (old.norm(), new.norm());
            let far = |o: Vec3| (x - o).norm2().max((y - o).norm2()).max((x - y).norm2());
            let (so, sn) = (lo / far(o).max(1e-300), ln / far(to).max(1e-300));
            if !((lo == 0.0 || old.dot(new) > 0.2 * lo * ln) && (sn > 0.02 || sn > 0.7 * so) && sn > 1e-9) { return false; }
            let new = new * (1.0 / ln);
            for c in [f[(k + 1) % 3], f[(k + 2) % 3]] {
                if fan[..n].iter().any(|(d, m)| *d == c && m.dot(new) < -0.94) { return false; }
                if n < fan.len() { fan[n] = (c, new); n += 1; }
            }
            true
        }))
    }
}

/// The quadrics of a mesh, which points are at an open rim, and which have to stay as something is wrong around them.
fn ready(m: &Mesh) -> (Vec<Planes>, Vec<bool>, Vec<bool>) {
    let mut q = vec![Planes::default(); m.p.len()];
    let faces: Vec<Planes> = (0..m.t.len()).into_par_iter().map(|t| { let x = m.across(t); let l = x.norm(); if l > 0.0 { Planes::one(x * (1.0 / l), m.at(m.t[t][0]), l / 6.0) } else { Planes::default() } }).collect();
    for (t, f) in m.t.iter().zip(&faces) { for c in t { q[*c as usize].add(f); } }
    let (mut rim, mut held) = (vec![false; m.p.len()], vec![false; m.p.len()]);
    for c in edges(m).chunk_by(|x, y| (x.a, x.b) == (y.a, y.b)) {
        let (a, b) = (c[0].a as usize, c[0].b as usize);
        if c.len() == 1 {
            rim[a] = true; rim[b] = true;
            // a wall that stands on the rim, so that it stays where it is
            let along = m.p[b] - m.p[a];
            if let Some(n) = along.cross(m.across(c[0].t as usize)).normalized() { let w = Planes::one(n, m.p[a], along.norm2()); q[a].add(&w); q[b].add(&w); }
        } else if c.len() > 2 || c[0].back == c[1].back { held[a] = true; held[b] = true; }
    }
    (q, rim, held)
}

/// Places where something went wrong, of one try after the other. Each time they get dearer, so that they stay finer than the rest.
type Places = Vec<Vec<Aabb3>>;
fn dear(p: &[Vec3], t: &[[u32; 3]], l: &Places) -> Vec<f32> {
    let mut d = vec![1.0f32; p.len()];
    for l in l {
        // each box as a triangle from one end to the other
        let m = Mesh { p: l.iter().flat_map(|b| [b.min, b.max]).collect(), t: (0..l.len() as u32).map(|i| [2 * i, 2 * i + 1, 2 * i + 1]).collect() };
        let tree = Tree::new(&m);
        // all corners of the triangles that reach into one
        let hit: Vec<bool> = t.par_iter().map(|t| { let mut hit = false; tree.touching(&Aabb3::from_points(t.map(|c| p[c as usize])), &mut |_| hit = true); hit }).collect();
        let mut new = vec![false; p.len()];
        for (t, _) in t.iter().zip(hit).filter(|x| x.1) { for c in t { new[*c as usize] = true; } }
        for (d, _) in d.iter_mut().zip(new).filter(|x| x.1) { *d *= 16.0; }
    }
    d
}

/// More triangles than this are worked on in parts.
const LARGE: usize = 60_000;
/// A mesh from which some of the steps are done already, and what the points of it stand for.
#[derive(Clone)]
struct Half { p: Vec<Vec3>, q: Vec<Planes>, t: Vec<[u32; 3]>, held: Vec<bool>, rim: Vec<bool> }
/// The first steps, that a large mesh takes in parts: down to three times `count`, or up to a cost of `most`.
fn half(m: &Mesh, count: usize, most: f64, by: By, bad: &Places, stop: Stop<'_>) -> Res<Half> {
    let (mut q, mut rim, mut held) = ready(m);
    let dear = dear(&m.p, &m.t, bad);
    let (mut p, mut t) = (m.p.clone(), m.t.clone());
    go(stop)?;
    if t.len() > LARGE && t.len() > count * 4 {
        // the number of parts does not depend on the cores, so everybody gets the same result
        let mut of: Vec<(Vec3, u32)> = (0..t.len()).into_par_iter().map(|i| { let [a, b, c] = m.corners(i); (a + b + c, i as u32) }).collect();
        let parts = 1 << (t.len() / LARGE).ilog2().clamp(1, 5);
        halve(&mut of, parts);
        let size = t.len().div_ceil(parts);
        let mut home = vec![NONE; p.len()];
        const MANY: u32 = NONE - 1;
        for (k, l) in of.chunks(size).enumerate() { for (_, i) in l { for c in t[*i as usize] { let h = &mut home[c as usize]; *h = if *h == NONE || *h == k as u32 { k as u32 } else { MANY }; } } }
        let mut works: Vec<(Work, Vec<u32>)> = of.par_chunks(size).map(|l| {
            let mut l: Vec<u32> = l.iter().map(|x| x.1).collect();
            l.sort_unstable();
            let mut names: Vec<u32> = l.iter().flat_map(|i| t[*i as usize]).collect();
            names.sort_unstable(); names.dedup();
            let name = |c: u32| names.binary_search(&c).unwrap_or(0) as u32;
            let get = |f: &dyn Fn(usize) -> bool| names.iter().map(|c| f(*c as usize)).collect::<Vec<_>>();
            (Work::new(names.iter().map(|c| p[*c as usize]).collect(), names.iter().map(|c| q[*c as usize]).collect(), l.iter().map(|i| t[*i as usize].map(name)).collect(), get(&|c| held[c] || home[c] == MANY), get(&|c| rim[c]), names.iter().map(|c| dear[*c as usize]).collect(), by), names)
        }).collect();
        drop(home);
        // all parts up to the same cost, which grows
        let mut costs: Vec<f32> = works.iter().flat_map(|w| w.0.heap.iter().step_by(37).map(|e| e.0.0.0)).collect();
        costs.sort_unstable_by(f32::total_cmp);
        let mut upto = costs.get(costs.len() / 4).copied().map_or(most, f64::from).max(1e-30);
        let least: Vec<usize> = works.iter().map(|w| w.0.t.len() * count / t.len() * 3 / 2).collect();
        loop {
            let limit = upto.min(most);
            works.par_iter_mut().zip(&least).try_for_each(|(w, l)| w.0.run(limit, *l, stop))?;
            let live: usize = works.iter().map(|w| w.0.live).sum();
            if live <= count * 3 || limit >= most || works.iter().all(|w| w.0.heap.is_empty()) { break; }
            upto *= 1.6;
        }
        // back together
        t.clear();
        for (w, names) in works {
            for (k, c) in names.iter().enumerate() { if w.stamp[k] != 0 && w.stamp[k] != NONE { let c = *c as usize; p[c] = w.p[k]; q[c] = w.q[k]; rim[c] |= w.rim[k]; } }
            t.extend(w.t.iter().filter(|t| t[0] != NONE).map(|t| t.map(|c| names[c as usize])));
        }
        // close by in the memory again
        let mut to = vec![NONE; p.len()];
        let mut l = vec![];
        for c in t.iter_mut().flatten() { if to[*c as usize] == NONE { to[*c as usize] = l.len() as u32; l.push(*c as usize); } *c = to[*c as usize]; }
        p = l.iter().map(|c| p[*c]).collect(); q = l.iter().map(|c| q[*c]).collect(); rim = l.iter().map(|c| rim[*c]).collect(); held = l.iter().map(|c| held[*c]).collect();
    }
    Ok(Half { p, q, t, held, rim })
}
/// The same, but it does not run through itself if the mesh does not, and with a tree of the mesh it is nowhere farther off than `d`.
fn sound(m: &Mesh, count: usize, most: f64, by: By, far: Option<(&Tree<'_>, f64)>, stop: Stop<'_>) -> Res<Half> {
    let mut whole = None;
    let mut bad: Places = vec![];
    for round in 0..6 {
        let h = half(m, count << round, most, by, &bad, stop)?;
        if h.t.len() == m.t.len() { return Ok(h); }
        let new = Mesh { p: h.p.clone(), t: h.t.clone() };
        let mut l = vec![];
        if let Some((old, d)) = far { let tree = Tree::new(&new); let (x, y) = rayon::join(|| over(m, &tree, d).1, || over(&new, old, d).1); l = x; l.extend(y); }
        let x = crossings(&new, stop)?;
        if !x.is_empty() && *whole.get_or_insert(crossings(m, stop)?.is_empty()) { l.extend(around(&new, &x)); }
        if l.is_empty() { return Ok(h); }
        bad.push(l);
    }
    let (q, rim, held) = ready(m);
    Ok(Half { p: m.p.clone(), q, t: m.t.clone(), held, rim })
}
fn rest(h: &Half, count: usize, most: f64, by: By, bad: &Places, stop: Stop<'_>) -> Res<Mesh> {
    let h = h.clone();
    let dear = dear(&h.p, &h.t, bad);
    let mut w = Work::new(h.p, h.q, h.t, h.held, h.rim, dear, by);
    loop {
        let before = w.live;
        w.run(most, count, stop)?;
        // what did not go before may go now that the triangles around it are others
        if w.live <= count || (before - w.live) * 200 < before { break; }
        w.fill();
    }
    Ok(Mesh { p: w.p, t: w.t.into_iter().filter(|t| t[0] != NONE).collect() }.packed())
}
fn halve(l: &mut [(Vec3, u32)], parts: usize) {
    if parts < 2 || l.len() < 2 { return; }
    let b = Aabb3::from_points(l.iter().map(|x| x.0));
    let s = b.size();
    let key = |x: &(Vec3, u32)| if s.x >= s.y && s.x >= s.z { x.0.x } else if s.y >= s.z { x.0.y } else { x.0.z };
    // where `chunks` will cut
    let h = l.len().div_ceil(parts) * (parts / 2);
    if h >= l.len() { return; }
    l.select_nth_unstable_by(h, |x, y| key(x).total_cmp(&key(y)).then(x.1.cmp(&y.1)));
    let (x, y) = l.split_at_mut(h);
    rayon::join(|| halve(x, parts / 2), || halve(y, parts / 2));
}

/// Boxes around the triangles that run through each other.
fn around(m: &Mesh, x: &[(u32, u32)]) -> Vec<Aabb3> { x.iter().map(|(a, b)| { let b = Aabb3::from_points(m.corners(*a as usize).into_iter().chain(m.corners(*b as usize))); b.inflate(b.size().norm() * 0.1) }).collect() }

/// Corners in the same place have to be one before, as [`Mesh::joined`] makes them.
pub fn reduce(m: &Mesh, goal: Goal, stop: Stop<'_>) -> Res<Less> {
    let start = m.joined();
    if start.is_empty() { return Err(No::why("there are no triangles in it")); }
    match goal {
        Goal::Count(n) => {
            if n < 4 { return Err(No::why("a body needs at least 4 triangles")); }
            if n >= start.t.len() { return Ok(Less { mesh: start, off: Off::default() }); }
            // it does not run through itself where the mesh before did not either
            let mut bad: Places = vec![];
            let half = sound(&start, n, f64::INFINITY, By::Area, None, stop)?;
            let mut mesh = rest(&half, n, f64::INFINITY, By::Area, &bad, stop)?;
            let mut least = crossings(&mesh, stop)?;
            if !least.is_empty() && least.len() < 2000 && crossings(&start, stop)?.is_empty() {
                bad.push(around(&mesh, &least));
                for _ in 0..5 {
                    let r = rest(&half, n, f64::INFINITY, By::Area, &bad, stop)?;
                    let x = crossings(&r, stop)?;
                    bad.push(around(&r, &x));
                    if x.len() < least.len() { (mesh, least) = (r, x); }
                    if least.is_empty() { break; }
                }
            }
            Ok(Less { off: off(&start, &mesh), mesh })
        }
        Goal::Off(d) => {
            if !(d > 0.0) { return Err(No::why("the distance has to be more than zero")); }
            // what a step costs is an average. So all is measured, and where it is too far off the next try is more careful
            let mut best = Less { mesh: start.clone(), off: Off::default() };
            let (old, whole) = (Tree::new(&start), crossings(&start, stop)?.is_empty());
            let half = sound(&start, 4, (0.1 * d).min(3e-4 * start.size()).powi(2), By::Way, Some((&old, d)), stop)?;
            let mut k = 0.6 * d;
            let mut bad: Places = vec![];
            // the best one that runs through itself, for when there is no other
            let mut crossed: Option<(usize, Less)> = None;
            for _ in 0..10 {
                let mesh = rest(&half, 4, k * k, By::Way, &bad, stop)?;
                if mesh.t.len() < 4 { k *= 0.3; continue; }
                let ((x, mut l), (y, r)) = { let new = Tree::new(&mesh); rayon::join(|| over(&start, &new, d), || over(&mesh, &old, d)) };
                go(stop)?;
                l.extend(r);
                let off = x.and(y);
                // too bold nearly everywhere
                if l.len() * 20 > mesh.t.len() { k *= (0.8 * d / off.most).clamp(0.5, 0.8); bad.clear(); continue; }
                let c = if whole { crossings(&mesh, stop)? } else { vec![] };
                if l.is_empty() && c.is_empty() { best = Less { mesh, off }; break; }
                let far = !l.is_empty();
                l.extend(around(&mesh, &c));
                bad.push(l);
                if !far && crossed.as_ref().is_none_or(|x| c.len() < x.0) { crossed = Some((c.len(), Less { mesh, off })); }
            }
            if let (true, Some(x)) = (best.mesh.t.len() == start.t.len(), crossed) { best = x.1; }
            Ok(best)
        }
    }
}
