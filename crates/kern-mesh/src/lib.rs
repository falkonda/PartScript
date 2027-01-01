//! Meshes that stay meshes: what a scanner, a sculptor or an old file gives. They are read, checked, repaired, made lighter, smoothed, cut and joined
//! as triangles, without making faces of them first.
//!
//! Every tool says what it did in numbers, and what it could not do. A mesh that is fine is never changed.
mod check;
mod cut;
mod looks;
mod near;
mod pack;
mod read;
mod reduce;
mod repair;
mod smooth;
mod write;

pub use check::{Report, check, crossings};
pub use cut::{How, boolean, rings, slice};
pub use looks::looks;
pub use near::{Off, Tree, distance, off};
pub use pack::{pack, unpack};
pub use read::{Kind, Read, Thing, UNITS, read};
pub use reduce::{Goal, Less, reduce};
pub use repair::{KNOT, Mended, Ways, repair};
pub use smooth::{Smoothed, smooth};
pub use write::{obj, ply, stl};

use kern_math::{Aabb3, Transform, Vec3};
use rayon::prelude::*;

/// Whether the work is still wanted. It is asked now and then.
pub type Stop<'a> = &'a (dyn Fn() -> bool + Sync);
/// For work that always goes on to its end.
pub fn never() -> bool { false }

/// Why something was not done.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum No { /** It was not wanted any more. */ Stopped, /** A sentence for the person. */ Because(String) }
impl No { pub(crate) fn why(s: impl Into<String>) -> Self { Self::Because(s.into()) } }
impl std::fmt::Display for No { fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { f.write_str(match self { Self::Stopped => "stopped", Self::Because(s) => s }) } }
pub type Res<T> = Result<T, No>;
pub(crate) fn go(stop: Stop<'_>) -> Res<()> { if stop() { Err(No::Stopped) } else { Ok(()) } }

/// Corners, and triangles that run left around when seen from outside.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh { pub p: Vec<Vec3>, pub t: Vec<[u32; 3]> }

impl Mesh {
    pub fn new(p: Vec<Vec3>, t: Vec<[u32; 3]>) -> Self { Self { p, t } }
    #[inline] pub fn at(&self, i: u32) -> Vec3 { self.p[i as usize] }
    #[inline] pub fn corners(&self, t: usize) -> [Vec3; 3] { self.t[t].map(|c| self.at(c)) }
    /// Twice the area of a triangle, along its normal.
    #[inline] pub fn across(&self, t: usize) -> Vec3 { let [a, b, c] = self.corners(t); (b - a).cross(c - a) }
    pub fn is_empty(&self) -> bool { self.t.is_empty() }
    pub fn bounds(&self) -> Aabb3 { Aabb3::from_points(self.t.iter().flatten().map(|c| self.at(*c))) }
    /// From corner to corner of the box around it.
    pub fn size(&self) -> f64 { if self.is_empty() { 0.0 } else { self.bounds().size().norm() } }
    pub fn area(&self) -> f64 { sum((0..self.t.len()).into_par_iter().map(|t| self.across(t).norm() / 2.0)) }
    /// What it holds, if it is closed. Negative if it is inside out.
    pub fn volume(&self) -> f64 { let Some(o) = self.p.first().copied() else { return 0.0 }; sum((0..self.t.len()).into_par_iter().map(|t| { let [a, b, c] = self.corners(t).map(|p| p - o); a.dot(b.cross(c)) / 6.0 })) }
    /// The middle of what it holds, or of its skin if that is `open`.
    pub fn center(&self, open: bool) -> Vec3 {
        let Some(o) = self.p.first().copied() else { return Vec3::ZERO };
        let all: Vec<(Vec3, f64)> = (0..self.t.len()).into_par_iter().map(|t| { let [a, b, c] = self.corners(t).map(|p| p - o); if open { let w = (b - a).cross(c - a).norm() / 2.0; ((a + b + c) * (w / 3.0), w) } else { let v = a.dot(b.cross(c)) / 6.0; ((a + b + c) * (v / 4.0), v) } }).collect();
        let (m, w) = all.into_iter().fold((Vec3::ZERO, 0.0), |s, x| (s.0 + x.0, s.1 + x.1));
        if w == 0.0 { self.bounds().center() } else { o + m * (1.0 / w) }
    }
    /// The squares of the distances from `o`, xx, yy, zz, yz, zx and xy, summed over what it holds, or over its skin if that is `open`.
    pub fn squares(&self, o: Vec3, open: bool) -> [f64; 6] {
        let all: Vec<[f64; 6]> = (0..self.t.len()).into_par_iter().map(|t| {
            let v = self.corners(t).map(|p| p - o);
            let (w, s) = (if open { (v[1] - v[0]).cross(v[2] - v[0]).norm() / 24.0 } else { v[0].dot(v[1].cross(v[2])) / 120.0 }, v[0] + v[1] + v[2]);
            let f = |g: fn(Vec3) -> f64, h: fn(Vec3) -> f64| w * (v.iter().map(|p| g(*p) * h(*p)).sum::<f64>() + g(s) * h(s));
            let (x, y, z): (fn(Vec3) -> f64, fn(Vec3) -> f64, fn(Vec3) -> f64) = (|p| p.x, |p| p.y, |p| p.z);
            [f(x, x), f(y, y), f(z, z), f(y, z), f(z, x), f(x, y)]
        }).collect();
        all.iter().fold([0.0; 6], |s, q| std::array::from_fn(|k| s[k] + q[k]))
    }
    pub fn moved(&self, m: &Transform) -> Self {
        let p = self.p.par_iter().map(|p| m.point(*p)).collect();
        Self { p, t: if m.is_mirrored() { self.t.iter().map(|t| [t[0], t[2], t[1]]).collect() } else { self.t.clone() } }
    }
    /// Another size in each direction, counted from `at`.
    pub fn scaled(&self, at: Vec3, k: Vec3) -> Self {
        let p = self.p.iter().map(|p| { let d = *p - at; at + Vec3::new(d.x * k.x, d.y * k.y, d.z * k.z) }).collect();
        Self { p, t: if k.x * k.y * k.z < 0.0 { self.t.iter().map(|t| [t[0], t[2], t[1]]).collect() } else { self.t.clone() } }
    }
    pub fn turned(mut self) -> Self { for t in &mut self.t { t.swap(1, 2); } self }
    /// Only the corners that its triangles need, in the order in which they come.
    pub fn packed(&self) -> Self { self.only(self.t.iter().copied()) }
    pub(crate) fn only(&self, t: impl Iterator<Item = [u32; 3]>) -> Self {
        let mut to = vec![u32::MAX; self.p.len()];
        let mut p = vec![];
        let t = t.map(|t| t.map(|c| { let n = &mut to[c as usize]; if *n == u32::MAX { *n = p.len() as u32; p.push(self.at(c)); } *n })).collect();
        Self { p, t }
    }
    /// Corners in exactly the same place as one, without triangles that are only a line then.
    pub fn joined(&self) -> Self { self.same_by(|p| [p.x, p.y, p.z].map(|v| (v + 0.0).to_bits())) }
    /// The same for a file: what differs by nothing but the last digits of its numbers is one place too. They stay as written.
    pub fn read_in(&self) -> Self {
        let d = self.size() * 1e-9;
        if !(d > 0.0 && d.is_finite()) { return self.joined(); }
        self.same_by(|p| [p.x, p.y, p.z].map(|v| ((v / d).round() + 0.0).to_bits()))
    }
    fn same_by(&self, key: impl Fn(&Vec3) -> [u64; 3] + Sync) -> Self {
        let mut order: Vec<u32> = (0..self.p.len() as u32).collect();
        order.par_sort_unstable_by_key(|i| (key(&self.p[*i as usize]), *i));
        let mut to = vec![0u32; self.p.len()];
        let mut first = 0;
        for (k, i) in order.iter().enumerate() { if k == 0 || key(&self.p[*i as usize]) != key(&self.p[first as usize]) { first = *i; } to[*i as usize] = first; }
        self.only(self.t.iter().map(|t| t.map(|c| to[c as usize])).filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]))
    }
    /// Which piece each triangle belongs to, and how many there are. Pieces hang together at edges.
    pub fn pieces(&self) -> (Vec<u32>, usize) {
        let mut up: Vec<u32> = (0..self.t.len() as u32).collect();
        let e = check::edges(self);
        for w in e.windows(2) { if (w[0].a, w[0].b) == (w[1].a, w[1].b) { join(&mut up, w[0].t, w[1].t); } }
        let mut names = vec![u32::MAX; self.t.len()];
        let mut n = 0;
        let of = (0..self.t.len()).map(|t| { let r = root(&mut up, t as u32) as usize; if names[r] == u32::MAX { names[r] = n; n += 1; } names[r] }).collect();
        (of, n as usize)
    }
    pub fn apart(&self) -> Vec<Self> {
        let (of, n) = self.pieces();
        if n == 1 { return vec![self.packed()]; }
        let mut l: Vec<Vec<[u32; 3]>> = vec![vec![]; n];
        for (t, k) in self.t.iter().zip(&of) { l[*k as usize].push(*t); }
        // no list as long as all corners for each of many small pieces
        l.into_iter().map(|t| { let mut to = std::collections::HashMap::new(); let mut p = vec![]; let t = t.iter().map(|t| t.map(|c| *to.entry(c).or_insert_with(|| { p.push(self.at(c)); p.len() as u32 - 1 }))).collect(); Self { p, t } }).collect()
    }
    /// All of them as one, side by side.
    pub fn together<'a>(l: impl IntoIterator<Item = &'a Self>) -> Self {
        let mut m = Self::default();
        for x in l { let n = m.p.len() as u32; m.p.extend(&x.p); m.t.extend(x.t.iter().map(|t| t.map(|c| c + n))); }
        m
    }
    /// Each edge has as many triangles on the one side as on the other, so it has an inside.
    pub fn is_closed(&self) -> bool { !self.is_empty() && check::edges(self).chunk_by(|x, y| (x.a, x.b) == (y.a, y.b)).all(|c| c.iter().map(|e| if e.back { -1 } else { 1 }).sum::<i32>() == 0) }
}

/// A sum that comes out the same however many cores there are.
fn sum(l: impl IndexedParallelIterator<Item = f64>) -> f64 { l.collect::<Vec<_>>().into_iter().sum() }
pub(crate) fn root(up: &mut [u32], mut i: u32) -> u32 { while up[i as usize] != i { up[i as usize] = up[up[i as usize] as usize]; i = up[i as usize]; } i }
pub(crate) fn join(up: &mut [u32], a: u32, b: u32) { let (a, b) = (root(up, a), root(up, b)); if a != b { up[a.max(b) as usize] = a.min(b); } }
