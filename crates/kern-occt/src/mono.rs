//! Maps that only grow: which part of one line belongs to which part of another.
use crate::cross::Cross;

/// One piece: from `x[0]` to `x[1]`, what stands there, and how fast it grows at both ends.
#[derive(Clone, Copy, Debug)]
struct Step { x: [f64; 2], y: [f64; 2], m: [f64; 2] }

impl Step {
    fn at(&self, x: f64, k: usize) -> f64 {
        let h = self.x[1] - self.x[0];
        let t = (x - self.x[0]) / h;
        let (d, a, b) = (self.y[1] - self.y[0], self.m[0] * h, self.m[1] * h);
        let (p, q) = (3.0 * d - 2.0 * a - b, a + b - 2.0 * d);
        match k { 0 => self.y[0] + t * (a + t * (p + t * q)), 1 => (a + t * (2.0 * p + t * 3.0 * q)) / h, _ => (2.0 * p + 6.0 * q * t) / (h * h) }
    }
    /// It grows all the way.
    fn grows(&self) -> bool { let s = (self.y[1] - self.y[0]) / (self.x[1] - self.x[0]); self.m.iter().all(|m| *m > 0.02 * s && *m <= 3.0 * s) }
}

/// Such a map. On a ring it goes on after one round, one further.
#[derive(Clone, Debug)]
pub struct Mono { steps: Vec<Step>, ring: bool }

impl Mono {
    pub fn same(ring: bool) -> Self { Self { steps: vec![Step { x: [0.0, 1.0], y: [0.0, 1.0], m: [1.0; 2] }], ring } }

    /// Through all of these pairs, smooth but where the third says that there may be a kink. On a ring the last pair is the first one, one
    /// round further.
    pub fn through(at: &[(f64, f64, bool)], ring: bool) -> Option<Self> {
        if at.len() < 2 || at.windows(2).any(|w| w[1].0 - w[0].0 < 1e-9 || w[1].1 - w[0].1 < 1e-9) { return None; }
        let n = at.len() - 1;
        let mut steps = vec![];
        let mut from = 0;
        for i in 1..=n {
            if i < n && !at[i].2 { continue; }
            let p = &at[from..=i];
            let round = ring && p.len() == at.len() && !at[0].2;
            let m = curved(p, round).filter(|m| span(p, m).iter().all(Step::grows)).unwrap_or_else(|| careful(p, round));
            steps.extend(span(p, &m));
            from = i;
        }
        Some(Self { steps, ring })
    }

    fn step(&self, x: f64) -> &Step { &self.steps[self.steps[..self.steps.len() - 1].partition_point(|s| s.x[1] <= x)] }
    /// What belongs to `x`, or how fast it grows there, or how that changes.
    pub fn at(&self, x: f64, k: usize) -> f64 {
        let (a, l) = (self.steps[0].x[0], self.steps[self.steps.len() - 1]);
        let round = if self.ring { ((x - a) / (l.x[1] - a)).floor() } else { 0.0 };
        // the very end belongs to this round
        let round = if round > 0.0 && x - a - round * (l.x[1] - a) < 1e-12 { round - 1.0 } else { round };
        let x = x - round * (l.x[1] - a);
        self.step(x).at(x, k) + if k == 0 { round * (l.y[1] - self.steps[0].y[0]) } else { 0.0 }
    }
    /// The way back.
    pub fn back(&self, y: f64) -> f64 {
        let (a, l) = (self.steps[0], self.steps[self.steps.len() - 1]);
        let round = if self.ring { ((y - a.y[0]) / (l.y[1] - a.y[0])).floor() } else { 0.0 };
        let y = y - round * (l.y[1] - a.y[0]);
        let s = self.steps[self.steps[..self.steps.len() - 1].partition_point(|s| s.y[1] <= y)];
        let (mut lo, mut hi) = (s.x[0], s.x[1]);
        let mut x = lo + (hi - lo) * ((y - s.y[0]) / (s.y[1] - s.y[0])).clamp(0.0, 1.0);
        for _ in 0..80 {
            let d = s.at(x, 0) - y;
            if d.abs() < 1e-15 { break; }
            if d > 0.0 { hi = x } else { lo = x }
            let n = x - d / s.at(x, 1);
            x = if n > lo && n < hi { n } else { 0.5 * (lo + hi) };
            if hi - lo < 1e-15 { break; }
        }
        x + round * (l.x[1] - a.x[0])
    }
    pub fn breaks(&self) -> Vec<f64> { self.steps[1..].iter().map(|s| s.x[0]).collect() }
}

fn span(p: &[(f64, f64, bool)], m: &[f64]) -> Vec<Step> { p.windows(2).zip(m.windows(2)).map(|(w, m)| Step { x: [w[0].0, w[1].0], y: [w[0].1, w[1].1], m: [m[0], m[1]] }).collect() }

/// The speeds of the line that bends least.
fn curved(p: &[(f64, f64, bool)], round: bool) -> Option<Vec<f64>> {
    let x: Vec<f64> = p.iter().map(|p| p.0).collect();
    let v = |n: usize| -> Vec<f64> { p[..n].iter().map(|p| p.1 - p.0).chain([0.0; 4]).collect() };
    let n = x.len();
    let (c, v) = if round { (Cross::ring(x[..n - 1].to_vec(), x[n - 1] - x[0])?, v(n - 1)) } else { (Cross::new(x.clone(), [0, 0])?, v(n)) };
    let mut m: Vec<f64> = x.iter().map(|x| 1.0 + c.blend(*x, 1, &v)).collect();
    if round { m[n - 1] = m[0]; }
    Some(m)
}

/// Speeds that never let it turn back.
fn careful(p: &[(f64, f64, bool)], round: bool) -> Vec<f64> {
    let s: Vec<f64> = p.windows(2).map(|w| (w[1].1 - w[0].1) / (w[1].0 - w[0].0)).collect();
    let mid = |a: f64, b: f64| 2.0 * a * b / (a + b);
    let n = s.len();
    (0..=n).map(|i| if i > 0 && i < n { mid(s[i - 1], s[i]) } else if round { mid(s[n - 1], s[0]) } else if i == 0 { s[0] } else { s[n - 1] }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_grows_and_comes_back() {
        for p in [vec![(0.0, 0.0, true), (0.2, 0.25, false), (0.5, 0.5, true), (1.0, 1.0, true)], vec![(0.0, 0.0, false), (0.05, 0.6, false), (0.9, 0.65, false), (1.0, 1.0, false)]] {
            for ring in [false, true] {
                let m = Mono::through(&p, ring).unwrap();
                for q in &p { assert!((m.at(q.0, 0) - q.1).abs() < 1e-14); }
                let mut last = -1.0;
                for i in 0..=1000 { let x = f64::from(i) / 1000.0; let y = m.at(x, 0); assert!(y > last, "{x}"); last = y; assert!((m.back(y) - x).abs() < 1e-9 || x == 1.0, "{x}"); }
                if ring { assert!((m.at(1.3, 0) - m.at(0.3, 0) - 1.0).abs() < 1e-14 && (m.back(1.3) - m.back(0.3) - 1.0).abs() < 1e-12); }
            }
        }
        assert!(Mono::through(&[(0.0, 0.0, true), (0.5, 0.0, true), (1.0, 1.0, true)], false).is_none());
    }
}
