//! The soft surface as triangles that follow the hand.
//!
//! Each corner is a sum of points of the cage, worked out once for as long as no face comes or goes. Moving points then only adds up, and only
//! where those points count. The corners lie on the same pieces that the solid is made of.
use crate::cap::{DEGREE, slope};
use crate::net::{NONE, Net, Weights};
use crate::skin::{Body, Pieces, Stuck, base, cage_face, cores, pieces};
use crate::star::cubic;
use kern_math::Vec3;

pub struct View {
    at: Weights,
    /// The two directions along the surface at each corner.
    du: Weights,
    dv: Weights,
    pub tris: Vec<[u32; 3]>,
    /// The face of the cage that each triangle belongs to.
    pub faces: Vec<u32>,
    /// Where the edges of the cage run on the surface: the two points of each, and the corners along it from the first to the second.
    pub lines: Vec<((u32, u32), Vec<u32>)>,
    /// The corners that each point of the cage has a say in.
    says: Vec<Vec<u32>>,
}

/// Where the corners are now, and which way the surface looks there.
#[derive(Clone, Debug, Default)]
pub struct Shown { pub at: Vec<Vec3>, pub normal: Vec<Vec3> }

/// How many steps a face of a cage with so many of them is cut into on each side, so that it looks round and still follows the hand.
pub fn fineness(faces: usize) -> usize { match faces { 0..=60 => 16, 61..=250 => 12, 251..=700 => 8, _ => 4 } }

/// How far the picture may be off the solid, in mm.
const NEAR: f64 = 0.02;

impl View {
    /// `per` steps along each side of a face, an even number.
    pub fn new(cage: &Net, points: &[Vec3], per: usize) -> Result<Self, Stuck> {
        let (n, w) = base(cage);
        let all = pieces(&n, &w, points, NEAR)?;
        let k = (per / if cage.quads() { 2 } else { 4 }).max(1);
        // Faces share their corners, but not over a hard edge. For each corner the face that works it out, and where on it.
        let mut asks: Vec<(u32, u16, u16)> = vec![];
        let mut point = vec![[NONE; 4]; n.faces()];
        let mut inner = vec![[NONE; 2]; n.edges.len()];
        let spot = [(0, 0), (k, 0), (k, k), (0, k)];
        for f in 0..n.faces() {
            for i in 0..4 {
                if point[f][i] != NONE { continue; }
                let id = asks.len() as u32;
                asks.push((f as u32, spot[i].0 as u16, spot[i].1 as u16));
                // Around the point, up to hard edges.
                let mut todo = vec![(f, i)];
                while let Some((g, j)) = todo.pop() {
                    if point[g][j] != NONE { continue; }
                    point[g][j] = id;
                    for (e, ahead) in [(n.around(g)[j], true), (n.around(g)[(j + 3) % 4], false)] {
                        let b = n.beside[e as usize];
                        let h = if b[0] == g as u32 { b[1] } else { b[0] };
                        if h == NONE || n.hard(e) { continue; }
                        let Some(x) = n.around(h as usize).iter().position(|x| *x == e) else { continue };
                        todo.push((h as usize, if ahead { (x + 1) % 4 } else { x }));
                    }
                }
            }
            for (i, e) in n.around(f).iter().enumerate() {
                let me = usize::from(n.beside[*e as usize][0] != f as u32);
                if inner[*e as usize][me] != NONE { continue; }
                let id = asks.len() as u32;
                inner[*e as usize][me] = id;
                if !n.hard(*e) { inner[*e as usize] = [id; 2]; }
                // From the first point of the edge to the second.
                let ahead = n.face(f)[i] == n.edges[*e as usize][0];
                let (a, b) = (spot[i], spot[(i + 1) % 4]);
                for q in 1..k { let t = if ahead { q } else { k - q }; asks.push((f as u32, ((a.0 * (k - t) + b.0 * t) / k) as u16, ((a.1 * (k - t) + b.1 * t) / k) as u16)); }
            }
        }
        let own = asks.len() as u32;
        for f in 0..n.faces() { for x in 1..k { for y in 1..k { asks.push((f as u32, x as u16, y as u16)); } } }
        // The corners along side `i` of a face, as the edge goes.
        let along = |f: usize, i: usize| -> Vec<u32> {
            let e = n.around(f)[i] as usize;
            let first = inner[e][usize::from(n.beside[e][0] != f as u32)];
            let (a, b) = (point[f][i], point[f][(i + 1) % 4]);
            let (a, b) = if n.face(f)[i] == n.edges[e][0] { (a, b) } else { (b, a) };
            std::iter::once(a).chain((0..k as u32 - 1).map(|q| first + q)).chain([b]).collect()
        };
        let made: Vec<[Weights; 3]> = std::thread::scope(|t| {
            let h: Vec<_> = asks.chunks(asks.len().div_ceil(cores()).max(1)).map(|a| { let all = &all; t.spawn(move || rows(all, cage.points, k, a)) }).collect();
            h.into_iter().filter_map(|h| h.join().ok()).collect()
        });
        let [at, du, dv] = made.into_iter().reduce(|mut a, b| { for (a, b) in a.iter_mut().zip(b) { a.append(b); } a }).unwrap_or_default();

        let (mut tris, mut faces) = (Vec::with_capacity(n.faces() * k * k * 2), vec![]);
        let mut g = vec![0u32; (k + 1) * (k + 1)];
        for f in 0..n.faces() {
            for i in 0..4 {
                let mut l = along(f, i);
                if n.face(f)[i] != n.edges[n.around(f)[i] as usize][0] { l.reverse(); }
                let (a, b) = (spot[i], spot[(i + 1) % 4]);
                for (t, p) in l.into_iter().enumerate() { g[(a.0 * (k - t) + b.0 * t) / k * (k + 1) + (a.1 * (k - t) + b.1 * t) / k] = p; }
            }
            for x in 1..k { for y in 1..k { g[x * (k + 1) + y] = own + (f * (k - 1) * (k - 1) + (x - 1) * (k - 1) + y - 1) as u32; } }
            let of = cage_face(cage, f as u32);
            for x in 0..k { for y in 0..k {
                let (a, b, c, d) = (g[x * (k + 1) + y], g[(x + 1) * (k + 1) + y], g[(x + 1) * (k + 1) + y + 1], g[x * (k + 1) + y + 1]);
                if (x + y) % 2 == 0 { tris.extend([[a, b, c], [a, c, d]]); } else { tris.extend([[a, b, d], [b, c, d]]); }
                faces.extend([of; 2]);
            } }
        }
        // Halving an edge gives two that begin at its ends and go to its middle.
        let lines = cage.edges.iter().enumerate().map(|(e, [a, b])| {
            let e = e as u32;
            let runs = if cage.quads() { vec![(2 * e, false), (2 * e + 1, true)] } else { vec![(4 * e, false), (4 * e + 1, true), (4 * e + 3, false), (4 * e + 2, true)] };
            let mut run: Vec<u32> = vec![];
            for (x, back) in runs {
                let Some(f) = n.beside[x as usize].into_iter().find(|f| *f != NONE) else { continue };
                let Some(i) = n.around(f as usize).iter().position(|y| *y == x) else { continue };
                let mut l = along(f as usize, i);
                if back { l.reverse(); }
                run.extend(&l[usize::from(!run.is_empty())..]);
            }
            ((*a, *b), run)
        }).collect();
        let mut says = vec![vec![]; cage.points];
        for i in 0..at.len() { for (p, _) in at.row(i) { says[p as usize].push(i as u32); } }
        Ok(Self { at, du, dv, tris, faces, lines, says })
    }
    pub fn corners(&self) -> usize { self.at.len() }
    /// Where one corner is, without the others.
    pub fn spot(&self, points: &[Vec3], corner: u32) -> Vec3 { self.at.row(corner as usize).fold(Vec3::ZERO, |s, (p, x)| s + points[p as usize] * x) }
    pub fn show(&self, points: &[Vec3]) -> Shown {
        let mut s = Shown { at: vec![Vec3::ZERO; self.corners()], normal: vec![Vec3::Z; self.corners()] };
        let n = self.corners().div_ceil(if self.corners() > 10_000 { cores() } else { 1 }).max(1);
        std::thread::scope(|t| for (c, (a, b)) in s.at.chunks_mut(n).zip(s.normal.chunks_mut(n)).enumerate() { t.spawn(move || for (i, (a, b)) in a.iter_mut().zip(b).enumerate() { (*a, *b) = self.one(points, c * n + i); }); });
        s
    }
    /// After only these points of the cage have moved. Gives the corners that moved with them.
    pub fn follow(&self, points: &[Vec3], moved: &[u32], s: &mut Shown) -> Vec<u32> {
        let mut seen = vec![false; self.corners()];
        let mut out = vec![];
        for p in moved { for i in self.says.get(*p as usize).into_iter().flatten() { if !std::mem::replace(&mut seen[*i as usize], true) { out.push(*i); } } }
        if out.len() * 2 > self.corners() { *s = self.show(points); } else { for i in &out { (s.at[*i as usize], s.normal[*i as usize]) = self.one(points, *i as usize); } }
        out
    }
    fn one(&self, points: &[Vec3], i: usize) -> (Vec3, Vec3) {
        let sum = |w: &Weights| w.row(i).fold(Vec3::ZERO, |s, (p, x)| s + points[p as usize] * x);
        let (u, v) = (sum(&self.du), sum(&self.dv));
        let n = u.cross(v);
        (sum(&self.at), if n.norm2() > 1e-16 * (u.norm2() * v.norm2()) { n.normalized().unwrap_or(Vec3::Z) } else { Vec3::Z })
    }
}

/// What the corners asked for are sums of, with the two directions there.
fn rows(all: &Pieces, points: usize, k: usize, asks: &[(u32, u16, u16)]) -> [Weights; 3] {
    let mut out: [Weights; 3] = std::array::from_fn(|_| Weights { start: vec![0], ..Weights::default() });
    let (mut sum, mut seen, mut list) = (vec![[0.0f64; 3]; points], vec![false; points], vec![]);
    for (f, x, y) in asks {
        let (x, y) = (f64::from(*x) / k as f64, f64::from(*y) / k as f64);
        let leaves = &all.leaves[*f as usize];
        let side = |l: &crate::skin::Leaf| { let s = 0.5f64.powi(l.level as i32); (x / s - f64::from(l.x), y / s - f64::from(l.y)) };
        let Some((l, (u, v))) = leaves.iter().map(|l| (l, side(l))).find(|(_, (u, v))| (0.0..=1.0).contains(u) && (0.0..=1.0).contains(v)) else { for o in &mut out { o.start.push(o.of.len() as u32); } continue };
        // As the piece itself counts.
        let (u, v) = match l.turn { 0 => (u, v), 1 => (v, 1.0 - u), 2 => (1.0 - u, 1.0 - v), _ => (1.0 - v, u) };
        let mut add = |w: &Weights, row: u32, z: [f64; 3]| for (q, x) in w.row(row as usize) { let q = q as usize; if !seen[q] { seen[q] = true; list.push(q as u32); } for (o, z) in sum[q].iter_mut().zip(z) { *o += x * z; } };
        match &l.body {
            Body::Spline(g) => { let (a, b) = (cubic(u), cubic(v)); for i in 0..4 { for j in 0..4 { add(&all.rows, g[i * 4 + j], [a[0][i] * b[0][j], a[1][i] * b[0][j], a[0][i] * b[1][j]]); } } }
            Body::Cap(c, s, star) => {
                let d = DEGREE + 1;
                let (a, b) = ([slope(DEGREE, 0, u), slope(DEGREE, 1, u)], [slope(DEGREE, 0, v), slope(DEGREE, 1, v)]);
                let mut z = vec![[0.0; 3]; star.len()];
                for i in 0..d { for j in 0..d { let w = [a[0][i] * b[0][j], a[1][i] * b[0][j], a[0][i] * b[1][j]]; if w != [0.0; 3] { for (z, x) in z.iter_mut().zip(c.weights.row((s * d + i) * d + j)) { for (z, w) in z.iter_mut().zip(w) { *z += w * x; } } } } }
                for (p, z) in star.iter().zip(z) { add(&all.levels[l.level as usize], *p, z); }
            }
        }
        for q in list.drain(..) { let v = std::mem::take(&mut sum[q as usize]); seen[q as usize] = false; for (o, x) in out.iter_mut().zip(v) { if x.abs() > 1e-13 { o.of.push(q); o.w.push(x); } } }
        for o in &mut out { o.start.push(o.of.len() as u32); }
    }
    out
}
