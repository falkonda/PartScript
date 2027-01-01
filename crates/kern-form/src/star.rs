//! The soft surface close to one point, where it has no end of ever smaller pieces.
//!
//! Around the point stand sectors, each between two spokes. A sector is cut into a grid: `(i, a, b)` lies `a` steps along spoke `i` and `b` along the next.
//! Two steps are enough to know the surface on the first cell of each sector, up to its second derivatives at the far sides.
use crate::lin::Mat;
use crate::net::Net;
use kern_math::Vec2;

/// How a point sits in the surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Kind {
    /// Soft all around.
    Soft,
    /// Soft, but one sharp edge ends here, along spoke 0.
    Dart,
    /// One side of a sharp edge that runs through.
    Crease,
    /// Between two sharp edges at a corner that points outward.
    Corner,
    /// The same at one that points inward.
    Inner,
}

impl Kind {
    pub fn closed(self) -> bool { matches!(self, Self::Soft | Self::Dart) }
    /// How far a sector turns when there are `k`.
    pub fn turn(self, k: usize) -> f64 {
        use std::f64::consts::PI;
        (match self { Self::Soft | Self::Dart => 2.0 * PI, Self::Crease => PI, Self::Corner => 0.5 * PI, Self::Inner => 1.5 * PI }) / k as f64
    }
    /// How much closer to the point the middles of its soft edges go. Without it the surface is not smooth in every sector beside sharp edges, or folds:
    /// Biermann, Levin and Zorin, "Piecewise Smooth Subdivision Surfaces with Normal Control" (2000).
    pub fn pull(self, k: usize) -> f64 { if self.closed() { 0.0 } else { 0.25 * self.turn(k).cos() } }
    /// Whether ordinary pieces already fit there.
    pub fn plain(self, k: usize) -> bool { match self { Self::Soft => k == 4, Self::Dart => false, Self::Crease => k == 2, Self::Corner => k == 1, Self::Inner => false } }
}

pub struct Star { pub kind: Kind, pub k: usize, net: Net, finer: crate::net::Weights, next: Vec<Vec<u32>> }

/// Values at the points of a star and of the ever smaller ones inside it.
pub struct Deep { pub n: usize, own: Vec<f64>, fine: Vec<Vec<f64>> }

/// Uniform cubic B-spline weights and their first two derivatives.
pub fn cubic(t: f64) -> [[f64; 4]; 3] {
    let s = 1.0 - t;
    [[s * s * s / 6.0, (3.0 * t * t * t - 6.0 * t * t + 4.0) / 6.0, (3.0 * s * s * s - 6.0 * s * s + 4.0) / 6.0, t * t * t / 6.0],
     [-0.5 * s * s, 0.5 * (3.0 * t * t - 4.0 * t), 0.5 * (4.0 * s - 3.0 * s * s), 0.5 * t * t],
     [s, 3.0 * t - 2.0, 3.0 * s - 2.0, t]]
}

impl Star {
    pub fn new(kind: Kind, k: usize) -> Self {
        let mut s = Self { kind, k, net: Net::default(), finer: Default::default(), next: vec![] };
        let mut faces = vec![];
        for i in 0..k { for (a, b) in [(0, 0), (1, 0), (1, 1), (0, 1)] { faces.push(vec![s.id(i, a, b), s.id(i, a + 1, b), s.id(i, a + 1, b + 1), s.id(i, a, b + 1)]); } }
        let sharp = if kind == Kind::Dart { vec![(0, s.id(0, 1, 0), 99.0), (s.id(0, 1, 0), s.id(0, 2, 0), 99.0)] } else { vec![] };
        let pin = if matches!(kind, Kind::Corner | Kind::Inner) { vec![(0, 99.0)] } else { vec![] };
        s.net = Net::new(s.points(), &faces, &sharp, &pin).unwrap_or_default();
        if kind == Kind::Crease { s.net.pinned[0] = 0.0; }
        for e in 0..s.net.edges.len() { if s.net.sharp[e] == 0.0 { for c in 0..2 { if s.net.edges[e][c] == 0 { s.net.pull[e][c] = kind.pull(k); } } } }
        s.finer = s.net.finer().1;
        // Where the points of the next finer grid stand, up to three of its steps out.
        let (np, ne) = (s.net.points as u32, s.net.edges.len() as u32);
        s.next = (0..k).map(|i| (0..16).map(|c| {
            let (a, b) = (c / 4, c % 4);
            let p = |a: usize, b: usize| s.id(i, a, b);
            match (a % 2, b % 2) {
                (0, 0) => p(a / 2, b / 2),
                (1, 0) => np + s.net.edge(p(a / 2, b / 2), p(a / 2 + 1, b / 2)).unwrap_or(0),
                (0, 1) => np + s.net.edge(p(a / 2, b / 2), p(a / 2, b / 2 + 1)).unwrap_or(0),
                _ => np + ne + (4 * i + match (a / 2, b / 2) { (0, 0) => 0, (1, 0) => 1, (1, 1) => 2, _ => 3 }) as u32,
            }
        }).collect()).collect();
        s
    }
    pub fn spokes(&self) -> usize { self.k + usize::from(!self.kind.closed()) }
    pub fn points(&self) -> usize { 1 + 2 * self.spokes() + 4 * self.k }
    /// The number of a point of the grid, up to two steps out.
    pub fn id(&self, i: usize, a: usize, b: usize) -> u32 {
        let spoke = |i: usize, a: usize| (1 + 2 * (if self.kind.closed() { i % self.k } else { i }) + a - 1) as u32;
        match (a, b) { (0, 0) => 0, (a, 0) => spoke(i, a), (0, b) => spoke(i + 1, b), (a, b) => (1 + 2 * self.spokes() + 4 * i + 2 * (a - 1) + b - 1) as u32 }
    }
    /// The spoke is a sharp edge, or the end of the surface.
    pub fn sharp(&self, spoke: usize) -> bool { match self.kind { Kind::Soft => false, Kind::Dart => spoke.is_multiple_of(self.k), _ => spoke == 0 || spoke == self.k } }

    /// `own` holds `n` numbers for each point.
    pub fn deep(&self, own: &[f64], n: usize, levels: usize) -> Deep {
        let w = &self.finer;
        let mut fine = vec![];
        let mut at = own.to_vec();
        for _ in 0..levels {
            let f = w.apply_wide(&at, n);
            at = self.inner(&f, n);
            fine.push(f);
        }
        Deep { n, own: own.to_vec(), fine }
    }
    /// The points of the star half as large inside.
    pub fn inward(&self, own: &[kern_math::Vec3]) -> Vec<kern_math::Vec3> {
        let f = self.finer.apply(own);
        let mut at = own.to_vec();
        for i in 0..self.k { for a in 0..3 { for b in 0..3 { at[self.id(i, a, b) as usize] = f[self.next[i][a * 4 + b] as usize]; } } }
        at
    }
    /// The star of the next level out of its points.
    fn inner(&self, f: &[f64], n: usize) -> Vec<f64> {
        let mut at = vec![0.0; self.points() * n];
        for i in 0..self.k { for a in 0..3 { for b in 0..3 { let (to, from) = (self.id(i, a, b) as usize, self.next[i][a * 4 + b] as usize); at[to * n..(to + 1) * n].copy_from_slice(&f[from * n..(from + 1) * n]); } } }
        at
    }
    /// Adds `w` times the value at a point of a grid, which may stand one step outside of the sector.
    fn add(&self, v: &[f64], n: usize, fine: bool, i: usize, a: isize, b: isize, w: f64, out: &mut [f64]) {
        if w == 0.0 { return; }
        let mut put = |i: usize, a: usize, b: usize, w: f64| { let p = if fine { self.next[i][a * 4 + b] } else { self.id(i, a, b) } as usize; for (o, x) in out.iter_mut().zip(&v[p * n..(p + 1) * n]) { *o += w * x; } };
        if b < 0 {
            let a = a as usize;
            // Beyond a sharp edge the surface goes on as if it were mirrored there, which gives the edge its own curve.
            if self.sharp(i) { put(i, a, 0, 2.0 * w); put(i, a, 1, -w); } else { put((i + self.k - 1) % self.k, 1, a, w); }
        } else if a < 0 {
            let b = b as usize;
            if self.sharp(i + 1) { put(i, 0, b, 2.0 * w); put(i, 1, b, -w); } else { put((i + 1) % self.k, b, 1, w); }
        } else { put(i, a as usize, b as usize, w); }
    }
    /// The value and its two first derivatives at a place of the first cell of a sector, one after the other.
    pub fn at(&self, d: &Deep, i: usize, u: f64, v: f64) -> Vec<f64> {
        let (mut x, mut y, mut l, mut k) = (2.0 * u, 2.0 * v, 0, 2.0);
        while x.max(y) < 1.0 && l + 1 < d.fine.len() { x *= 2.0; y *= 2.0; l += 1; k *= 2.0; }
        let mut out = vec![0.0; 3 * d.n];
        if x.max(y) < 1.0 {
            // As deep as we go: the point itself.
            let c = &d.fine[l][self.next[0][0] as usize * d.n..];
            out[..d.n].copy_from_slice(&c[..d.n]);
            return out;
        }
        let (cx, cy) = ((x as isize).min(1), (y as isize).min(1));
        let (bx, by) = (cubic(x - cx as f64), cubic(y - cy as f64));
        let (p, r) = out.split_at_mut(d.n);
        let (du, dv) = r.split_at_mut(d.n);
        for (a, ((w, wd), _)) in bx[0].iter().zip(&bx[1]).zip(0..).enumerate() { for (b, (z, zd)) in by[0].iter().zip(&by[1]).enumerate() {
            let (a, b) = (cx - 1 + a as isize, cy - 1 + b as isize);
            self.add(&d.fine[l], d.n, true, i, a, b, w * z, p);
            self.add(&d.fine[l], d.n, true, i, a, b, k * wd * z, du);
            self.add(&d.fine[l], d.n, true, i, a, b, k * w * zd, dv);
        } }
        out
    }
    /// Value, first and second derivative across the far side of the first cell, as cubics along it in Bernstein form, `[across][along]`.
    /// `flip` takes the far side of the second direction.
    pub fn rim(&self, d: &Deep, i: usize, flip: bool) -> Vec<Vec<Vec<f64>>> {
        // From B-spline to Bernstein on the first cell.
        const B: [[f64; 4]; 4] = [[1.0, 4.0, 1.0, 0.0], [0.0, 4.0, 2.0, 0.0], [0.0, 2.0, 4.0, 0.0], [0.0, 1.0, 4.0, 1.0]];
        [[1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0], [-0.5, 0.0, 0.5], [1.0, -2.0, 1.0]].iter().map(|cross| B.iter().map(|along| {
            let mut out = vec![0.0; d.n];
            for (a, w) in cross.iter().enumerate() { for (b, z) in along.iter().enumerate() { let (a, b) = (a as isize, b as isize - 1); let (a, b) = if flip { (b, a) } else { (a, b) }; self.add(&d.own, d.n, false, i, a, b, w * z / 6.0, &mut out); } }
            out
        }).collect()).collect()
    }
    /// The flat star that keeps its form from level to level, apart from its size along x and y.
    pub fn flat(&self) -> Vec<f64> {
        let t = self.kind.turn(self.k);
        // The middle of the sectors lies on x, so that x is even and y is odd.
        let mid = 0.5 * t * self.k as f64;
        let mut p = vec![0.0; 2 * self.points()];
        for i in 0..self.k { for a in 0..3 { for b in 0..3 {
            let (s, c) = (t * i as f64 - mid).sin_cos();
            let (s2, c2) = (t * (i + 1) as f64 - mid).sin_cos();
            let at = 2 * self.id(i, a, b) as usize;
            let (a, b) = (a as f64, b as f64);
            if self.kind == Kind::Dart && a == 0.0 && i + 1 == self.k { continue; }
            p[at] = a * c + b * c2;
            p[at + 1] = a * s + b * s2;
        } } }
        let w = &self.finer;
        for _ in 0..600 {
            p = self.inner(&w.apply_wide(&p, 2), 2);
            for i in 0..self.k { for a in 0..3 { for b in 0..3 {
                let (q, r) = (2 * self.id(i, a, b) as usize, 2 * self.id(self.k - 1 - i, b, a) as usize);
                let (x, y) = (0.5 * (p[q] + p[r]), 0.5 * (p[q + 1] - p[r + 1]));
                (p[q], p[r], p[q + 1], p[r + 1]) = (x, x, y, if q == r { y } else { -y });
            } } }
            let o = [p[0], p[1]];
            let mut most = [1e-300f64; 2];
            for q in p.chunks_exact_mut(2) { for c in 0..2 { q[c] -= o[c]; most[c] = most[c].max(q[c].abs()); } }
            for q in p.chunks_exact_mut(2) { for c in 0..2 { q[c] /= most[c]; } }
        }
        p
    }
    pub fn names(&self) -> Mat { let n = self.points(); let mut m = Mat::new(n, n); for i in 0..n { m.a[i * n + i] = 1.0; } m }
}

/// Where in the first cells a flat star, laid out by `flat`, comes closest to a place: the sector, and the place in it.
pub fn find(s: &Star, d: &Deep, start: usize, from: Vec2, to: Vec2) -> (usize, Vec2) {
    let mut best = (f64::MAX, start, from);
    for i in [start as isize, start as isize - 1, start as isize + 1] {
        let i = if s.kind.closed() { i.rem_euclid(s.k as isize) } else { i };
        if i < 0 || i >= s.k as isize { continue; }
        let i = i as usize;
        for begin in [from, Vec2::new(0.5, 0.5)] {
            let mut q = Vec2::new(from.x.clamp(1e-9, 1.0), from.y.clamp(1e-9, 1.0));
            if begin != from { q = begin; }
            for _ in 0..40 {
                let v = s.at(d, i, q.x, q.y);
                let miss = to - Vec2::new(v[0], v[1]);
                if miss.norm() < best.0 { best = (miss.norm(), i, q); }
                let det = v[2] * v[5] - v[3] * v[4];
                if miss.norm() < 1e-14 || det.abs() < 1e-14 { break; }
                let step = Vec2::new((miss.x * v[5] - miss.y * v[4]) / det, (v[2] * miss.y - v[3] * miss.x) / det);
                q = Vec2::new((q.x + step.x.clamp(-0.3, 0.3)).clamp(1e-9, 1.0), (q.y + step.y.clamp(-0.3, 0.3)).clamp(1e-9, 1.0));
            }
            if best.0 < 1e-10 { return (best.1, best.2); }
        }
    }
    (best.1, best.2)
}

#[cfg(test)]
mod tests {
    use super::*;
    /// The surface runs through where the points of ever finer nets go, whatever the kind of the star.
    #[test]
    fn meets_the_limit() {
        for (kind, k) in [(Kind::Soft, 3), (Kind::Soft, 4), (Kind::Soft, 5), (Kind::Dart, 3), (Kind::Dart, 4), (Kind::Crease, 1), (Kind::Crease, 2), (Kind::Corner, 1), (Kind::Inner, 3)] {
            let s = Star::new(kind, k);
            let n = s.points();
            let d = s.deep(&s.names().a, n, 20);
            let (f, w) = s.net.finer();
            let (g, w2) = f.finer();
            let lim = g.limit().after(&w2, f.points).after(&w, n);
            // The middle of the first cell: the face point of the first level, then its limit.
            for i in 0..k {
                let p = s.next[i][5] as usize;
                let mut want = vec![0.0; n];
                for (j, x) in lim.row(p) { want[j as usize] = x; }
                let got = s.at(&d, i, 0.5, 0.5);
                let off = want.iter().zip(&got).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
                assert!(off < 1e-12, "{kind:?} {k}: {off:e}");
                // The far side agrees with the inside.
                for flip in [false, true] {
                    let r = s.rim(&d, i, flip);
                    let (u, v) = if flip { (0.3, 1.0) } else { (1.0, 0.3) };
                    let b = [0.343, 0.441, 0.189, 0.027];
                    let got = s.at(&d, i, u, v);
                    for c in 0..n {
                        let val: f64 = (0..4).map(|j| b[j] * r[0][j][c]).sum();
                        let der: f64 = (0..4).map(|j| b[j] * r[1][j][c]).sum();
                        assert!((val - got[c]).abs() < 1e-12 && (der - got[if flip { 2 } else { 1 } * n + c]).abs() < 1e-11, "{kind:?} {k}");
                    }
                }
            }
        }
    }
}
