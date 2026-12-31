//! What takes the place of the endless small pieces around a point where not four faces meet: one exact piece for each sector.
//!
//! The pieces of all sectors are found at once, as close to the soft surface as they get while they
//! - go on from what lies around them without a jump up to the second derivative, and
//! - meet each other along the spokes without a jump in direction, nor in curvature.
//!
//! All of that is linear in the points of the cage, so it is solved once for each kind of point and kept. The idea to ask for the smooth joins as
//! linear conditions and to choose the rest by least squares is that of Loop and Schaefer, "G2 Tensor Product Splines over Extraordinary Vertices" (2008).
use crate::lin::{Mat, solve};
use crate::star::{Kind, Star, find};
use kern_math::Vec2;
use std::collections::HashMap;
use std::sync::{Arc, LazyLock, Mutex};

/// The degree of the pieces, both ways.
pub const DEGREE: usize = 8;
const D1: usize = DEGREE + 1;

/// For each sector the `D1 * D1` Bernstein points, along the first spoke by along the next, as weights on the points of the star.
pub struct Cap { pub kind: Kind, pub k: usize, pub weights: Mat, /// How far some of its places are off the soft surface.
    off: Mat, /// How far the conditions contradict each other. Only rounding if all is well.
    pub miss: f64 }

pub fn bernstein(d: usize, t: f64) -> Vec<f64> {
    let mut b = vec![0.0; d + 1];
    b[0] = 1.0;
    for i in 1..=d { let mut keep = 0.0; for x in b.iter_mut().take(i) { let y = *x; *x = keep + (1.0 - t) * y; keep = t * y; } b[i] = keep; }
    b
}
/// The weights of a derivative.
pub fn slope(d: usize, order: usize, t: f64) -> Vec<f64> {
    let mut b = bernstein(d - order, t);
    for q in d - order + 1..=d { let mut n = vec![0.0; q + 1]; for (i, x) in b.iter().enumerate() { n[i] -= q as f64 * x; n[i + 1] += q as f64 * x; } b = n; }
    b
}
/// Bernstein points of a higher degree for the same polynomial.
pub fn raise(p: &[Vec<f64>], to: usize) -> Vec<Vec<f64>> {
    let mut p = p.to_vec();
    while p.len() <= to {
        let d = p.len();
        p = (0..=d).map(|i| { let a = i as f64 / d as f64; (0..p[0].len()).map(|c| (if i > 0 { a * p[i - 1][c] } else { 0.0 }) + if i < d { (1.0 - a) * p[i][c] } else { 0.0 }).collect() }).collect();
    }
    p
}

/// How much a jump in curvature counts beside being off the soft surface. A jump in direction isn't allowed at all.
const EVEN: f64 = 3.0;
/// Places in each piece, both ways, where it is held against the soft surface, and every how many of them `Cap::off` keeps.
const S: usize = 12;
const SOME: usize = 3;

/// How much of the way along a spoke goes into the way across it. It is that of the flat star at the point, level there, and dies out to second order at the far end.
fn lean(turn: f64, u: f64) -> f64 { 2.0 * turn.cos() * (1.0 - u).powi(3) * (1.0 + 3.0 * u) }

/// `solve` where some unknowns are known already.
fn with(known: &HashMap<usize, Vec<f64>>, e: &Mat, f: &Mat, a: &Mat, b: &Mat) -> (Mat, f64) {
    let open: Vec<usize> = (0..e.n).filter(|i| !known.contains_key(i)).collect();
    let less = |e: &Mat, f: &Mat| {
        let (mut g, mut h) = (Mat::new(e.m, open.len()), f.clone());
        for i in 0..e.m { let r = e.row(i); for (o, j) in g.row_mut(i).iter_mut().zip(&open) { *o = r[*j]; } for (j, v) in known { if r[*j] != 0.0 { for (o, x) in h.row_mut(i).iter_mut().zip(v) { *o -= r[*j] * x; } } } }
        (g, h)
    };
    let ((g, h), (p, q)) = (less(e, f), less(a, b));
    let (x, miss) = solve(&g, &h, &p, &q);
    let mut out = Mat::new(e.n, f.n);
    for (i, j) in open.iter().enumerate() { out.row_mut(*j).copy_from_slice(x.row(i)); }
    for (j, v) in known { out.row_mut(*j).copy_from_slice(v); }
    (out, miss)
}

fn make(kind: Kind, k: usize) -> Cap {
    let s = Star::new(kind, k);
    let n = s.points();
    let deep = s.deep(&s.names().a, n, 24);
    let size = k * D1 * D1;
    let at = |p: usize, i: usize, j: usize| p * D1 * D1 + i * D1 + j;
    let (mut e, mut f) = (Mat::new(0, size), Mat::new(0, n));
    let mut known: HashMap<usize, Vec<f64>> = HashMap::new();
    let nil = vec![0.0; n];
    // What lies outside.
    for p in 0..k {
        for flip in [false, true] {
            let rim = s.rim(&deep, p, flip);
            let r: Vec<Vec<Vec<f64>>> = rim.iter().map(|r| raise(r, DEGREE)).collect();
            let d = DEGREE as f64;
            for j in 0..D1 {
                for back in 0..3 {
                    if flip && j >= D1 - 3 { continue; }
                    let i = DEGREE - back;
                    let v: Vec<f64> = (0..n).map(|c| { let (a, b, g) = (r[0][j][c], r[1][j][c] / d, r[2][j][c] / (d * (d - 1.0))); match back { 0 => a, 1 => a - b, _ => a - 2.0 * b + g } }).collect();
                    known.insert(if flip { at(p, j, i) } else { at(p, i, j) }, v);
                }
            }
        }
    }
    // The curves of sharp edges. At a dart nobody knows the curve beforehand, there both sides only have to agree.
    if !kind.closed() {
        for (p, flip) in [(0, false), (k - 1, true)] {
            // The mirrored continuation makes the edge a cubic: its four spline points.
            let c = |a: isize| -> Vec<f64> { let mut v = vec![0.0; n]; let mut put = |id: u32, w: f64| v[id as usize] += w; let spoke = if flip { k } else { 0 }; let id = |a: usize| if flip { s.id(k - 1, 0, a) } else { s.id(0, a, 0) }; let _ = spoke;
                if a >= 0 { put(id(a as usize), 1.0); } else if kind == Kind::Crease { put(if flip { s.id(0, 1, 0) } else { s.id(k - 1, 0, 1) }, 1.0); } else { put(0, 2.0); put(id(1), -1.0); } v };
            let q = [c(-1), c(0), c(1), c(2)];
            let b: Vec<Vec<f64>> = [[1.0, 4.0, 1.0, 0.0], [0.0, 4.0, 2.0, 0.0], [0.0, 2.0, 4.0, 0.0], [0.0, 1.0, 4.0, 1.0]].iter().map(|w| (0..n).map(|x| (0..4).map(|i| w[i] * q[i][x] / 6.0).sum()).collect()).collect();
            for (j, v) in raise(&b, DEGREE).into_iter().enumerate() { known.insert(if flip { at(p, 0, j) } else { at(p, j, 0) }, v); }
        }
    }
    let mut soft: Vec<Vec<f64>> = vec![];
    // The spokes: `a` lies before one, `b` behind it.
    for i in 0..if kind.closed() { k } else { k - 1 } {
        let (a, b) = (i, (i + 1) % k);
        for j in 0..D1 { let mut row = vec![0.0; size]; row[at(a, 0, j)] += 1.0; row[at(b, j, 0)] -= 1.0; e.push(&row); f.push(&nil); }
        if kind == Kind::Dart && b == 0 { continue; }
        let t = kind.turn(k);
        let m = DEGREE + 5;
        for q in 0..m {
            let u = 0.5 - 0.5 * ((q as f64 + 0.5) / m as f64 * std::f64::consts::PI).cos();
            let (b0, b1) = (slope(DEGREE, 0, u), slope(DEGREE, 1, u));
            let (x1, x2) = (slope(DEGREE, 1, 0.0), slope(DEGREE, 2, 0.0));
            let l = lean(t, u);
            let (mut one, mut two) = (vec![0.0; size], vec![0.0; size]);
            for g in 0..D1 { for h in 0..3 {
                // Across the spoke in `a` and in `b`, and along it.
                one[at(a, h, g)] += x1[h] * b0[g];
                one[at(b, g, h)] += x1[h] * b0[g];
                if h == 0 { one[at(b, g, 0)] -= l * b1[g]; }
                two[at(a, h, g)] += x2[h] * b0[g] - l * x1[h] * b1[g];
                two[at(b, g, h)] += -x2[h] * b0[g] + l * x1[h] * b1[g];
            } }
            e.push(&one); f.push(&nil);
            soft.push(two);
        }
    }
    // The flat star first, to know which place of the soft surface each place of the pieces stands for.
    let places: Vec<f64> = (0..S).map(|q| 0.5 - 0.5 * ((q as f64 + 0.5) / S as f64 * std::f64::consts::PI).cos()).collect();
    let mut a = Mat::new(0, size);
    for p in 0..k { for u in &places { for v in &places { let (x, y) = (bernstein(DEGREE, *u), bernstein(DEGREE, *v)); let mut row = vec![0.0; size]; for i in 0..D1 { for j in 0..D1 { row[at(p, i, j)] = x[i] * y[j]; } } a.push(&row); } } }

    for r in &soft { a.push(&r.iter().map(|x| x * EVEN).collect::<Vec<_>>()); }
    let sample = |to: &dyn Fn(usize, usize, Vec2) -> (usize, Vec2)| { let mut b = Mat::new(0, n); let mut q = 0; for p in 0..k { for u in &places { for v in &places { let (i, w) = to(q, p, Vec2::new(*u, *v)); b.push(&s.at(&deep, i, w.x, w.y)[..n]); q += 1; } } } for _ in &soft { b.push(&nil); } b };
    let (x, _) = with(&known, &e, &f, &a, &sample(&|_, p, w| (p, w)));
    let flat = Mat { m: n, n: 2, a: s.flat() };
    let plan = a.times(&x.times(&flat));
    let deep_flat = s.deep(&flat.a, 2, 24);
    let b = sample(&|q, p, w| find(&s, &deep_flat, p, w, Vec2::new(plan.a[2 * q], plan.a[2 * q + 1])));
    let (weights, miss) = with(&known, &e, &f, &a, &b);
    let mut off = Mat::new(0, n);
    for p in 0..k { for u in (1..S).step_by(SOME) { for v in (1..S).step_by(SOME) { let q = (p * S + u) * S + v; let r = Mat { m: 1, n: size, a: a.row(q).to_vec() }.times(&weights); off.push(&r.a.iter().zip(b.row(q)).map(|(x, y)| x - y).collect::<Vec<_>>()); } } }
    Cap { kind, k, weights, off, miss }
}

impl Cap {
    /// How far the pieces are off the soft surface at most, for the points of a star.
    pub fn off(&self, star: &[kern_math::Vec3]) -> f64 {
        (0..self.off.m).map(|i| self.off.row(i).iter().zip(star).fold(kern_math::Vec3::ZERO, |s, (w, p)| s + *p * *w).norm()).fold(0.0, f64::max)
    }
}

type Shelf = Mutex<HashMap<(Kind, usize), Arc<Cap>>>;
static MADE: LazyLock<Shelf> = LazyLock::new(Mutex::default);

/// Worked out the first time it is needed.
pub fn cap(kind: Kind, k: usize) -> Arc<Cap> {
    if let Ok(m) = MADE.lock() && let Some(c) = m.get(&(kind, k)) { return c.clone(); }
    let c = Arc::new(make(kind, k));
    if let Ok(mut m) = MADE.lock() { m.insert((kind, k), c.clone()); }
    c
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fits_everywhere() {
        {
            for (kind, k) in [(Kind::Soft, 3), (Kind::Soft, 4), (Kind::Soft, 5), (Kind::Soft, 6), (Kind::Soft, 12), (Kind::Dart, 3), (Kind::Dart, 4), (Kind::Crease, 1), (Kind::Crease, 2), (Kind::Crease, 3), (Kind::Crease, 4), (Kind::Corner, 1), (Kind::Corner, 2), (Kind::Corner, 3), (Kind::Inner, 2), (Kind::Inner, 3)] {
                let t = std::time::Instant::now();
                let c = make(kind, k);
                assert!(c.miss < 1e-11, "{kind:?} {k}: {:e}", c.miss);
                println!("{kind:?} {k}: miss {:.1e} off {:.2e} most {:.2} {:?}", c.miss, c.off.a.iter().fold(0.0f64, |m, x| m.max(x.abs())), c.weights.a.iter().fold(0.0f64, |m, x| m.max(x.abs())), t.elapsed());
            }
        }
    }
}
