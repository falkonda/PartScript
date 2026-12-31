//! The surface that bends least between places it has to go through, as a thin plate would, or the one whose bend changes least,
//! where that is given at the rim too. It is a spline over a flat piece of the plane. Where it has to lie against another surface only the direction square to that one is fixed; how
//! fast it leaves the edge is a wish, so that it stays round.
use crate::geom::gauss;
use crate::spline::{Axis, MOST};
use kern_math::{Vec2, Vec3};
use rayon::prelude::*;

const P: usize = 5;
/// What the plate weighs beyond the rim, where nobody sees it.
const BEYOND: f64 = 1e-4;
/// How hard it is held in place and in direction, and how strong the wish is beside that.
const HOLD: f64 = 1e12;
const LEAN: f64 = 1e6;
const WISH: f64 = 0.03;
const BEND: f64 = 1e3;
const ROUNDS: usize = 20;


/// How it has to leave its place: in the direction `to` of the plane, square to `n`, best as `want`. `firm` and `wish` are between 0 and 1.
/// `bend` holds two directions square to `n` and how far the other surface leaves its tangent plane towards `n` for the square of the first,
/// for twice both, and for the square of the second.
pub struct Lean { pub to: Vec2, pub n: Vec3, pub want: Vec3, pub firm: f64, pub wish: f64, pub bend: Option<([Vec3; 2], [f64; 3])> }

impl Lean {
    /// How far the second derivative has to go towards `n` for a first one of `x`.
    fn bends(&self, x: Vec3) -> Option<f64> { self.bend.as_ref().map(|([a, b], [aa, ab, bb])| { let (p, q) = (x.dot(*a), x.dot(*b)); aa * p * p + 2.0 * ab * p * q + bb * q * q }) }
}

/// The place `at` in the plane has to be at `p`; it stands for `len` of the rim.
pub struct Pin { pub at: Vec2, pub p: Vec3, pub len: f64, pub lean: Option<Lean> }

pub struct Plate { u: Axis, v: Axis, pub ku: Vec<f64>, pub kv: Vec<f64>, pub poles: Vec<Vec3>, pub across: usize }

fn times(k: &[f64]) -> Vec<i32> { let n = k.len(); (0..n).map(|i| if i == 0 || i == n - 1 { P as i32 + 1 } else { 1 }).collect() }

/// The weights of the 36 poles around a place, in one of the ways that `f` asks for.
fn row(u: &Axis, v: &Axis, across: usize, q: Vec2, f: impl Fn([f64; 3], [f64; 3]) -> f64) -> (usize, [f64; 36]) {
    let (mut add, mut bdd) = ([0.0; MOST], [0.0; MOST]);
    let (a, b) = (u.at(q.x, Some(&mut add)), v.at(q.y, Some(&mut bdd)));
    (a.first * across + b.first, std::array::from_fn(|k| { let (i, j) = (k / 6, k % 6); f([a.f[i], a.d[i], add[i]], [b.f[j], b.d[j], bdd[j]]) }))
}

/// A symmetric matrix with a narrow band, line by line up to the diagonal.
struct Band { n: usize, w: usize, a: Vec<f64> }

impl Band {
    fn add(&mut self, across: usize, first: usize, r: &[f64; 36], weight: f64) {
        for k in 0..36 {
            if r[k] == 0.0 { continue; }
            let i = first + k / 6 * across + k % 6;
            let x = weight * r[k];
            for l in 0..=k { let j = first + l / 6 * across + l % 6; self.a[i * (self.w + 1) + self.w + j - i] += x * r[l]; }
        }
    }

    /// The root of it, in place.
    fn root(&mut self) -> Option<()> {
        let (w, s) = (self.w, self.w + 1);
        for i in 0..self.n {
            let (done, rest) = self.a.split_at_mut(i * s);
            let low = i.saturating_sub(w);
            for j in low..=i {
                let from = low.max(j.saturating_sub(w));
                let mine = &rest[w + from - i..w + j - i];
                let x = rest[w + j - i] - if j == i { mine.iter().map(|x| x * x).sum::<f64>() } else { mine.iter().zip(&done[j * s + w + from - j..]).map(|(x, y)| x * y).sum::<f64>() };
                rest[w + j - i] = if j < i { x / done[j * s + w] } else if x > 0.0 { x.sqrt() } else { return None };
            }
        }
        Some(())
    }

    fn solve(&self, b: &mut [Vec3]) {
        let (w, s) = (self.w, self.w + 1);
        for i in 0..self.n {
            let low = i.saturating_sub(w);
            let r = (low..i).fold(b[i], |r, j| r - b[j] * self.a[i * s + w + j - i]);
            b[i] = r / self.a[i * s + w];
        }
        for i in (0..self.n).rev() {
            b[i] = b[i] / self.a[i * s + w];
            let x = b[i];
            for j in i.saturating_sub(w)..i { b[j] = b[j] - x * self.a[i * s + w + j - i]; }
        }
    }
}

fn blend(poles: &[Vec3], across: usize, (first, r): &(usize, [f64; 36])) -> Vec3 { (0..36).fold(Vec3::ZERO, |s, k| s + poles[first + k / 6 * across + k % 6] * r[k]) }

fn spread(into: &mut [Vec3], across: usize, (first, r): &(usize, [f64; 36]), v: Vec3) { for k in 0..36 { let p = &mut into[first + k / 6 * across + k % 6]; *p = *p + v * r[k]; } }

impl Plate {
    /// The cells lie between `ku` and `kv`. All lengths should be around 1.
    pub fn new(pins: &[Pin], inside: &(dyn Fn(Vec2) -> bool + Sync), ku: Vec<f64>, kv: Vec<f64>) -> Option<Self> {
        let cells = [ku.len() - 1, kv.len() - 1];
        let (u, v) = (Axis::new(P as i32, &ku, &times(&ku), None), Axis::new(P as i32, &kv, &times(&kv), None));
        let (along, across) = (cells[0] + P, cells[1] + P);
        let (n, w) = (along * across, P * across + P);
        let three = pins.iter().any(|p| p.lean.as_ref().is_some_and(|l| l.bend.is_some()));
        // How much it bends, or how much its bend changes, cell by cell.
        let g = gauss(P);
        let bent: Vec<Vec<f64>> = crate::fail::shared(|| (0..cells[0] * cells[1]).into_par_iter().map(|c| {
            let (i, j) = (c / cells[1], c % cells[1]);
            let (o, hu, hv) = (Vec2::new(ku[i], kv[j]), ku[i + 1] - ku[i], kv[j + 1] - kv[j]);
            let mut sum = vec![0.0; 36 * 36];
            for ((x, wx), (y, wy)) in g.iter().flat_map(|a| g.iter().map(move |b| (a, b))) {
                let q = o + Vec2::new(0.5 * hu * (1.0 + x), 0.5 * hv * (1.0 + y));
                let weight = 0.25 * hu * hv * wx * wy * if inside(q) { 1.0 } else { BEYOND };
                if three {
                    let (a, b) = (u.at(q.x, Some(&mut [0.0; MOST])), v.at(q.y, Some(&mut [0.0; MOST])));
                    let (mut add, mut bdd) = ([0.0; MOST], [0.0; MOST]);
                    u.at(q.x, Some(&mut add));
                    v.at(q.y, Some(&mut bdd));
                    let (a3, b3) = (u.third(q.x), v.third(q.y));
                    for (x, y, k) in [(&a3, &b.f, 1.0), (&add, &b.d, 3.0), (&a.d, &bdd, 3.0), (&a.f, &b3, 1.0)] {
                        let r: [f64; 36] = std::array::from_fn(|i| x[i / 6] * y[i % 6]);
                        for a in 0..36 { let x = weight * k * r[a]; for b in 0..=a { sum[a * 36 + b] += x * r[b]; } }
                    }
                    continue;
                }
                for (f, k) in [((|a, b| a[2] * b[0]) as fn([f64; 3], [f64; 3]) -> f64, 1.0), (|a, b| a[1] * b[1], 2.0), (|a, b| a[0] * b[2], 1.0)] {
                    let r = row(&u, &v, across, q, f).1;
                    for a in 0..36 { let x = weight * k * r[a]; for b in 0..=a { sum[a * 36 + b] += x * r[b]; } }
                }
            }
            sum
        }).collect());
        let mut m = Band { n, w, a: vec![0.0; n * (w + 1)] };
        for (c, s) in bent.iter().enumerate() {
            let first = c / cells[1] * across + c % cells[1];
            let at = |k: usize| first + k / 6 * across + k % 6;
            for a in 0..36 { for b in 0..=a { m.a[at(a) * (w + 1) + w + at(b) - at(a)] += s[a * 36 + b]; } }
        }
        drop(bent);
        let at: Vec<_> = pins.iter().map(|p| row(&u, &v, across, p.at, |a, b| a[0] * b[0])).collect();
        let to: Vec<_> = pins.iter().map(|p| p.lean.as_ref().filter(|l| l.firm.max(l.wish) > 0.0).map(|l| (l, row(&u, &v, across, p.at, |a, b| l.to.x * a[1] * b[0] + l.to.y * a[0] * b[1])))).collect();
        for (p, r) in pins.iter().zip(&at) { m.add(across, r.0, &r.1, HOLD * p.len); }
        for (p, r) in pins.iter().zip(&to) { if let Some((l, r)) = r { m.add(across, r.0, &r.1, LEAN * p.len * l.firm.max(l.wish)); } }
        let on: Vec<_> = pins.iter().map(|p| p.lean.as_ref().filter(|l| l.firm > 0.0 && l.bend.is_some()).map(|l| (l, row(&u, &v, across, p.at, |a, b| l.to.x * l.to.x * a[2] * b[0] + 2.0 * l.to.x * l.to.y * a[1] * b[1] + l.to.y * l.to.y * a[0] * b[2])))).collect();
        for (p, r) in pins.iter().zip(&on) { if let Some((l, r)) = r { m.add(across, r.0, &r.1, BEND * p.len * l.firm); } }
        m.root()?;
        // What is still missing is asked for once more on top, until it is there.
        let mut goal: Vec<(Vec3, Vec3)> = pins.iter().map(|p| (p.p, p.lean.as_ref().map_or(Vec3::ZERO, |l| l.want))).collect();
        let mut owed = vec![(Vec3::ZERO, Vec3::ZERO); pins.len()];
        // The same for the bend; along the other surface nothing is asked.
        let mut curve: Vec<(Vec3, Vec3)> = pins.iter().map(|p| (p.lean.as_ref().map_or(Vec3::ZERO, |l| l.n * l.bends(l.want).unwrap_or(0.0)), Vec3::ZERO)).collect();
        let mut poles = vec![];
        for k in 0..ROUNDS {
            let mut b = vec![Vec3::ZERO; n];
            for (i, p) in pins.iter().enumerate() {
                spread(&mut b, across, &at[i], goal[i].0 * (HOLD * p.len));
                if let Some((l, r)) = &to[i] { spread(&mut b, across, r, goal[i].1 * (LEAN * p.len * l.firm.max(l.wish))); }
                if let Some((l, r)) = &on[i] { spread(&mut b, across, r, curve[i].0 * (BEND * p.len * l.firm)); }
            }
            m.solve(&mut b);
            poles = b;
            if k + 1 == ROUNDS { break; }
            for (i, p) in pins.iter().enumerate() {
                owed[i].0 = owed[i].0 + p.p - blend(&poles, across, &at[i]);
                goal[i].0 = p.p + owed[i].0;
                let Some((l, r)) = &to[i] else { continue };
                // Square to the other surface it is held, along it only wished for.
                let is = blend(&poles, across, r);
                let x = is - owed[i].1;
                let wish = WISH * l.wish;
                let free = (l.want * wish + x) / (1.0 + wish);
                let z = free - l.n * (free.dot(l.n) * l.firm);
                owed[i].1 = owed[i].1 + z - is;
                goal[i].1 = z + owed[i].1;
                let Some((_, r)) = &on[i] else { continue };
                let is = blend(&poles, across, r);
                let y = is - curve[i].1;
                let z = y - l.n * (l.firm * (y.dot(l.n) - l.bends(z).unwrap_or(0.0)));
                curve[i].1 = curve[i].1 + z - is;
                curve[i].0 = z + curve[i].1;
            }
        }
        poles.iter().all(|p| p.is_finite()).then_some(Self { u, v, ku, kv, poles, across })
    }

    pub fn times(&self) -> [Vec<i32>; 2] { [times(&self.ku), times(&self.kv)] }

    /// The place and both directions.
    pub fn d1(&self, q: Vec2) -> [Vec3; 3] {
        let get = |f: fn([f64; 3], [f64; 3]) -> f64| blend(&self.poles, self.across, &row(&self.u, &self.v, self.across, q, f));
        [get(|a, b| a[0] * b[0]), get(|a, b| a[1] * b[0]), get(|a, b| a[0] * b[1])]
    }
}

impl Plate {
    /// The place, both directions, and the second derivatives by the first one, by both, and by the other.
    pub fn d2(&self, q: Vec2) -> [Vec3; 6] {
        let get = |f: fn([f64; 3], [f64; 3]) -> f64| blend(&self.poles, self.across, &row(&self.u, &self.v, self.across, q, f));
        [get(|a, b| a[0] * b[0]), get(|a, b| a[1] * b[0]), get(|a, b| a[0] * b[1]), get(|a, b| a[2] * b[0]), get(|a, b| a[1] * b[1]), get(|a, b| a[0] * b[2])]
    }

    /// The place in the plane whose place in space is nearest to `x`, from one near it.
    pub fn nearest(&self, x: Vec3, from: Vec2, lo: Vec2, hi: Vec2) -> Vec2 {
        let mut q = from;
        for _ in 0..30 {
            let [p, u, v] = self.d1(q);
            let (r, a, b, c) = (x - p, u.dot(u), u.dot(v), v.dot(v));
            let det = a * c - b * b;
            if !(det > 1e-12 * a * c) { break; }
            let d = Vec2::new((r.dot(u) * c - r.dot(v) * b) / det, (r.dot(v) * a - r.dot(u) * b) / det);
            let next = (q + d).max(lo).min(hi);
            let step = next.dist(q);
            q = next;
            if step < 1e-13 { break; }
        }
        q
    }
}

pub const DEGREE: i32 = P as i32;

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    /// A round rim with this height, and how it leaves it.
    fn round(cells: usize, z: impl Fn(f64) -> f64, lean: impl Fn(Vec3) -> Option<(Vec3, Vec3)>) -> Plate {
        let n = 8 * cells;
        let pins: Vec<Pin> = (0..n).map(|i| {
            let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
            let o = Vec3::new(c, s, 0.0);
            Pin { at: Vec2::new(c, s), p: o + Vec3::Z * z(TAU * i as f64 / n as f64), len: TAU / n as f64, lean: lean(o).map(|(n, want)| Lean { to: Vec2::new(-c, -s), n, want, firm: 1.0, wish: 1.0, bend: None }) }
        }).collect();
        let k: Vec<f64> = (0..=cells).map(|i| -1.05 + 2.1 * i as f64 / cells as f64).collect();
        Plate::new(&pins, &|q| q.dot(q) < 1.0, k.clone(), k).unwrap()
    }

    #[test]
    fn a_plate_bends_as_books_say() {
        // Clamped at the rim with a slope of 1: z = (1 - r²) / 2.
        let p = round(16, |_| 0.0, |o| Some(((o + Vec3::Z).normalized().unwrap(), Vec3::Z - o)));
        for r in [0.0, 0.3, 0.6, 0.9] { let x = p.d1(Vec2::new(r, 0.0))[0]; assert!((x.z - 0.5 * (1.0 - r * r)).abs() < 3e-4 && (x.x - r).abs() < 1e-4, "{r}: {x:?}"); }
        // Held at a rim that waves twice, free to lean: z = cos 2a (1.2 r² - 0.2 r⁴).
        let p = round(16, |a| (2.0 * a).cos(), |_| None);
        for r in [0.0f64, 0.3, 0.6, 0.9] { let z = p.d1(Vec2::new(r, 0.0))[0].z; assert!((z - 1.2 * r * r + 0.2 * r.powi(4)).abs() < 1e-3, "{r}: {z}"); }
    }

    #[test]
    fn it_goes_through_its_pins() {
        let mut last = 1.0;
        for cells in [8, 16, 32] {
            let z = |a: f64| 0.2 * (3.0 * a).cos() + 0.1 * a.sin();
            let p = round(cells, z, |o| Some((o, Vec3::Z)));
            let (mut off, mut turned) = (0.0f64, 0.0f64);
            for i in 0..997 { let a = TAU * i as f64 / 997.0; let (s, c) = a.sin_cos(); let [x, u, v] = p.d1(Vec2::new(c, s)); off = off.max(x.dist(Vec3::new(c, s, z(a)))); turned = turned.max(u.cross(v).normalized().unwrap().cross(Vec3::new(c, s, 0.0)).norm()); }
            println!("{cells}: {off:e} {turned:e}");
            assert!(off < last);
            last = off;
        }
        assert!(last < 1e-6);
    }
}
