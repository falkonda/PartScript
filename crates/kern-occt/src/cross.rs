//! The smoothest line through values at some places, written as weights of these values: a spline of degree 3 that bends least, or one of
//! degree 5 whose bend changes least. At its ends the direction and the bend can be given as well. A surface between lines is made of it.

const M: usize = 3;

/// What stands at a knot: the value, the direction, the bend.
fn hermite(five: bool, x: f64, k: usize) -> [f64; 2 * M] {
    // Polynomials in x for value, slope and bend at 0, then at 1; `k` is the derivative.
    const Q: [[f64; 6]; 6] = [
        [1.0, 0.0, 0.0, -10.0, 15.0, -6.0], [0.0, 1.0, 0.0, -6.0, 8.0, -3.0], [0.0, 0.0, 0.5, -1.5, 1.5, -0.5],
        [0.0, 0.0, 0.0, 10.0, -15.0, 6.0], [0.0, 0.0, 0.0, -4.0, 7.0, -3.0], [0.0, 0.0, 0.0, 0.5, -1.0, 0.5],
    ];
    const C: [[f64; 6]; 6] = [
        [1.0, 0.0, -3.0, 2.0, 0.0, 0.0], [0.0, 1.0, -2.0, 1.0, 0.0, 0.0], [0.0; 6],
        [0.0, 0.0, 3.0, -2.0, 0.0, 0.0], [0.0, 0.0, -1.0, 1.0, 0.0, 0.0], [0.0; 6],
    ];
    let p = if five { &Q } else { &C };
    p.map(|c| {
        let mut c = c;
        for _ in 0..k { for i in 0..5 { c[i] = c[i + 1] * (i + 1) as f64; } c[5] = 0.0; }
        c.iter().rev().fold(0.0, |s, a| s * x + a)
    })
}

/// Which derivatives are given at an end: none, the direction, or the bend too.
pub type Given = usize;

pub struct Cross {
    five: bool,
    pub at: Vec<f64>,
    period: Option<f64>,
    n: usize,
    /// For value, direction and bend at each knot the weights of what is given.
    of: Vec<Vec<f64>>,
}

impl Cross {
    /// Weights stand in the order of `at`, then direction and bend at the first end, then at the last one.
    pub fn new(at: Vec<f64>, ends: [Given; 2]) -> Option<Self> { Self::build(at, ends, None) }
    /// The same all around: what comes after the last place is the first one again.
    pub fn ring(at: Vec<f64>, period: f64) -> Option<Self> { Self::build(at, [0, 0], Some(period)) }

    fn build(at: Vec<f64>, ends: [Given; 2], period: Option<f64>) -> Option<Self> {
        let n = at.len();
        let five = ends[0].max(ends[1]) > 1;
        let mut knots = at.clone();
        if let Some(p) = period { knots.push(at[0] + p); }
        let last = knots.len() - 1;
        let data = n + 4;
        // A knot's three numbers: one of what is given, or an unknown.
        enum Is { Data(usize), Free(usize), None }
        let mut free = 0;
        let mut is: Vec<Is> = vec![];
        for k in 0..n {
            is.push(Is::Data(k));
            for d in 1..M {
                let end = if period.is_some() { None } else if k == 0 { Some(0) } else if k == n - 1 { Some(1) } else { None };
                is.push(match end { _ if d == 2 && !five => Is::None, Some(e) if ends[e] >= d => Is::Data(n + 2 * e + d - 1), _ => { free += 1; Is::Free(free - 1) } });
            }
        }
        let mut of = vec![vec![0.0; data]; n * M];
        for (i, x) in is.iter().enumerate() { if let Is::Data(k) = x { of[i][*k] = 1.0; } }
        if last > 0 && free > 0 {
            let mut a = vec![vec![0.0; free]; free];
            let mut b = vec![vec![0.0; data]; free];
            let k = if five { 3 } else { 2 };
            for i in 0..last {
                let h = knots[i + 1] - knots[i];
                if !(h > 0.0) { return None; }
                let own = |j: usize| if j < M { i * M + j } else { ((i + 1) % n) * M + j - M };
                // Its values stand for parts of 1: a direction there is one times the length.
                let unit = |j: usize| h.powi((j % M) as i32);
                for (x, w) in crate::geom::gauss(6) {
                    let f = hermite(five, 0.5 * (1.0 + x), k);
                    let w = 0.5 * w * h.powi(1 - 2 * k as i32);
                    for p in 0..2 * M { let Is::Free(r) = is[own(p)] else { continue }; for q in 0..2 * M {
                        let x = w * f[p] * unit(p) * f[q] * unit(q);
                        match is[own(q)] { Is::Free(c) => a[r][c] += x, Is::Data(c) => b[r][c] -= x, Is::None => {} }
                    } }
                }
            }
            solve(&mut a, &mut b)?;
            for (i, x) in is.iter().enumerate() { if let Is::Free(r) = x { of[i].clone_from(&b[*r]); } }
        }
        Some(Self { five, at: knots, period, n, of })
    }

    /// The weights at `t` for the value, or for its `k`th derivative. Beyond the ends it goes on straight.
    pub fn weights(&self, t: f64, k: usize) -> Vec<f64> {
        let data = self.n + 4;
        let (a, b) = (self.at[0], self.at[self.at.len() - 1]);
        let t = match self.period { Some(p) => a + (t - a).rem_euclid(p), None => t };
        let mut out = vec![0.0; data];
        let mut add = |row: &[f64], x: f64| for (o, w) in out.iter_mut().zip(row) { *o += x * w; };
        if self.at.len() == 1 { if k == 0 { add(&self.of[0], 1.0); } return out; }
        if self.period.is_none() && (t < a || t > b) {
            let (i, d) = if t < a { (0, t - a) } else { (self.n - 1, t - b) };
            if k == 0 { add(&self.of[i * M], 1.0); }
            if k < 2 { add(&self.of[i * M + 1], if k == 0 { d } else { 1.0 }); }
            return out;
        }
        let i = self.at[1..self.at.len() - 1].partition_point(|x| *x <= t);
        let h = self.at[i + 1] - self.at[i];
        let f = hermite(self.five, (t - self.at[i]) / h, k);
        for j in 0..2 * M { let own = if j < M { i * M + j } else { ((i + 1) % self.n) * M + j - M }; add(&self.of[own], f[j] * h.powi((j % M) as i32 - k as i32)); }
        out
    }

    /// The value for given ones.
    pub fn blend(&self, t: f64, k: usize, v: &[f64]) -> f64 { self.weights(t, k).iter().zip(v).map(|(w, v)| w * v).sum() }
}

/// `a x = b`, with the answer in `b`.
fn solve(a: &mut [Vec<f64>], b: &mut [Vec<f64>]) -> Option<()> {
    let n = a.len();
    for c in 0..n {
        let p = (c..n).max_by(|x, y| a[*x][c].abs().total_cmp(&a[*y][c].abs()))?;
        a.swap(c, p);
        b.swap(c, p);
        if !(a[c][c].abs() > 1e-300) { return None; }
        for r in 0..n {
            if r == c { continue; }
            let f = a[r][c] / a[c][c];
            if f == 0.0 { continue; }
            let (row, other) = if r < c { let (x, y) = a.split_at_mut(c); (&mut x[r], &y[0]) } else { let (x, y) = a.split_at_mut(r); (&mut y[0], &x[c]) };
            for k in c..n { row[k] -= f * other[k]; }
            let (row, other) = if r < c { let (x, y) = b.split_at_mut(c); (&mut x[r], &y[0]) } else { let (x, y) = b.split_at_mut(r); (&mut y[0], &x[c]) };
            for (x, y) in row.iter_mut().zip(other) { *x -= f * y; }
        }
    }
    for r in 0..n { let d = a[r][r]; b[r].iter_mut().for_each(|x| *x /= d); }
    Some(())
}

/// A bump that has the direction 1 (or the bend 1) at `x = 0`, and nothing else there or at `x = 1`. With `k` 0 it goes from 1 to 0.
pub fn bump(x: f64, k: usize) -> f64 { if x >= 1.0 { 0.0 } else { hermite(true, x.max(0.0), 0)[k] } }

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_runs_through_what_is_given() {
        let c = Cross::new(vec![0.0, 0.3, 0.7, 1.0], [2, 1]).unwrap();
        let v = [1.0, 2.0, -1.0, 0.5, 3.0, -7.0, 0.25, 99.0];
        for (t, x) in [(0.0, 1.0), (0.3, 2.0), (0.7, -1.0), (1.0, 0.5)] { assert!((c.blend(t, 0, &v) - x).abs() < 1e-12); }
        assert!((c.blend(0.0, 1, &v) - 3.0).abs() < 1e-10 && (c.blend(0.0, 2, &v) + 7.0).abs() < 1e-9 && (c.blend(1.0, 1, &v) - 0.25).abs() < 1e-10);
        // no corner and no jump of the bend at a place in the middle
        for k in 0..4 { let (a, b) = (c.blend(0.3 - 1e-9, k, &v), c.blend(0.3 + 1e-9, k, &v)); assert!((a - b).abs() < 1e-4 * (1.0 + a.abs()), "{k}: {a} {b}"); }
    }

    #[test]
    fn known_lines_come_back() {
        // Straight through two places, a parabola where the first end is known, x^3 where both are.
        let c = Cross::new(vec![0.0, 2.0], [0, 0]).unwrap();
        assert!((c.blend(0.5, 0, &[1.0, 5.0, 0.0, 0.0, 0.0, 0.0]) - 2.0).abs() < 1e-12 && (c.blend(3.0, 0, &[1.0, 5.0, 0.0, 0.0, 0.0, 0.0]) - 7.0).abs() < 1e-12);
        let c = Cross::new(vec![0.0, 1.0], [2, 0]).unwrap();
        assert!((c.blend(0.5, 0, &[0.0, 1.0, 0.0, 2.0, 0.0, 0.0]) - 0.25).abs() < 1e-12);
        let c = Cross::new(vec![0.0, 0.4, 1.0], [1, 1]).unwrap();
        assert!((c.blend(0.7, 0, &[0.0, 0.064, 1.0, 0.0, 0.0, 3.0, 0.0]) - 0.343).abs() < 1e-12);
    }

    #[test]
    fn a_ring_has_no_end() {
        let n = 12;
        let c = Cross::ring((0..n).map(|i| f64::from(i) / f64::from(n)).collect(), 1.0).unwrap();
        let v: Vec<f64> = (0..n).map(|i| (std::f64::consts::TAU * f64::from(i) / f64::from(n)).cos()).chain([0.0; 4]).collect();
        for i in 0..100 { let t = f64::from(i) / 100.0; assert!((c.blend(t, 0, &v) - (std::f64::consts::TAU * t).cos()).abs() < 3e-3); }
        for k in 0..3 { assert!((c.blend(1.0 - 1e-10, k, &v) - c.blend(1e-10, k, &v)).abs() < 1e-5); }
        let one = Cross::ring(vec![0.2], 1.0).unwrap();
        assert!((one.blend(0.7, 0, &[3.0, 0.0, 0.0, 0.0, 0.0]) - 3.0).abs() < 1e-12);
    }
}
