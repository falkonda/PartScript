//! Free curves, exactly as a kernel keeps them.
use kern_math::{Point2, Point3};
use std::ops::{Add, Mul};

/// A spline that is pulled by its poles. It begins at the first one and ends at the last one.
#[derive(Clone, Debug, PartialEq)]
pub struct Nurbs<P> {
    /// 1 to 25.
    pub degree: usize,
    /// As many as poles, and one more than the degree. The first and the last one stand there `degree + 1` times.
    pub knots: Vec<f64>,
    /// At least one more than the degree.
    pub poles: Vec<P>,
    /// One for each pole, all more than zero. Empty if all pull equally.
    pub weights: Vec<f64>,
}

/// What the poles have to be able to do.
pub trait Pole: Copy + PartialEq + Add<Output = Self> + Mul<f64, Output = Self> {
    fn is_number(self) -> bool;
    /// The angle between two directions, 0 to pi.
    fn angle_to(self, o: Self) -> f64;
}
impl Pole for Point2 {
    fn is_number(self) -> bool { self.is_finite() }
    fn angle_to(self, o: Self) -> f64 { self.cross(o).atan2(self.dot(o)).abs() }
}
impl Pole for Point3 {
    fn is_number(self) -> bool { self.is_finite() }
    fn angle_to(self, o: Self) -> f64 { self.cross(o).norm().atan2(self.dot(o)) }
}

impl<P: Pole> Nurbs<P> {
    /// What is wrong with it, if anything.
    pub fn wrong(&self) -> Option<&'static str> {
        let (d, n, k) = (self.degree, self.poles.len(), &self.knots);
        if !(1..=25).contains(&d) || n <= d { return Some("a curve needs more poles than its degree, and that is 1 to 25"); }
        if k.len() != n + d + 1 || k.iter().any(|k| !k.is_finite()) || k.windows(2).any(|w| w[1] < w[0]) || k[n] <= k[d] { return Some("the knots do not fit the poles"); }
        if k[d] > k[0] || k[n + d] > k[n] { return Some("the knots do not hold the ends"); }
        // Once more, and the curve would be torn there.
        if k[1..n + d].windows(d + 1).any(|w| w[0] == w[d]) { return Some("a knot is repeated more often than the degree"); }
        if !self.weights.is_empty() && (self.weights.len() != n || self.weights.iter().any(|w| !(*w > 0.0 && w.is_finite()))) { return Some("each pole needs a weight of more than zero"); }
        self.poles.iter().any(|p| !p.is_number()).then_some("a pole is not a number")
    }

    /// A part of the ellipse `center + a cos(t) + b sin(t)`, from the angle `from` on by `turn`, exact. `turn` is more than zero.
    pub fn oval(center: P, a: P, b: P, from: f64, turn: f64) -> Self {
        // Pieces of a quarter at most: the tip between two ends lies on their tangents.
        let n = (turn / std::f64::consts::FRAC_PI_2 - 1e-9).ceil().max(1.0);
        let half = turn / n / 2.0;
        let (mut poles, mut weights, mut knots) = (vec![], vec![], vec![0.0; 3]);
        for i in 0..=2 * n as usize {
            let (s, c) = (from + half * i as f64).sin_cos();
            let w = if i % 2 == 1 { half.cos() } else { 1.0 };
            poles.push(center + a * (c / w) + b * (s / w));
            weights.push(w);
        }
        for i in 1..n as usize { knots.extend([i as f64; 2]); }
        knots.extend([n; 3]);
        Self { degree: 2, knots, poles, weights }
    }

    pub fn domain(&self) -> (f64, f64) { (self.knots[self.degree], self.knots[self.poles.len()]) }

    /// The place at `t`, by de Boor's way.
    pub fn at(&self, t: f64) -> P {
        let (d, n, k) = (self.degree, self.poles.len(), &self.knots);
        let i = k[d + 1..n].partition_point(|k| *k <= t) + d;
        let mut p: Vec<(P, f64)> = (i - d..=i).map(|j| { let w = self.weights.get(j).copied().unwrap_or(1.0); (self.poles[j] * w, w) }).collect();
        for r in 1..=d {
            for j in (r..=d).rev() {
                let (lo, hi) = (k[i - d + j], k[i + 1 + j - r]);
                let f = if hi > lo { (t - lo) / (hi - lo) } else { 0.0 };
                p[j] = (p[j - 1].0 * (1.0 - f) + p[j].0 * f, p[j - 1].1 * (1.0 - f) + p[j].1 * f);
            }
        }
        p[d].0 * (1.0 / p[d].1)
    }

    /// Points along it, `each` steps from one knot to the next. Both ends are the poles to the last digit.
    pub fn points(&self, each: usize) -> Vec<P> {
        let (d, n) = (self.degree, self.poles.len());
        let mut out = vec![self.poles[0]];
        for w in self.knots[d..=n].windows(2).filter(|w| w[1] > w[0]) { out.extend((1..=each).map(|i| self.at(w[0] + (w[1] - w[0]) * i as f64 / each as f64))); }
        if let Some(e) = out.last_mut() { *e = self.poles[n - 1]; }
        out
    }

    /// The same curve from its end to its start.
    pub fn reversed(&self) -> Self {
        let sum = self.knots[0] + self.knots[self.knots.len() - 1];
        Self { degree: self.degree, knots: self.knots.iter().rev().map(|k| sum - k).collect(), poles: self.poles.iter().rev().copied().collect(), weights: self.weights.iter().rev().copied().collect() }
    }

    /// The same curve as two that meet at `t`, exact. `t` lies between the ends.
    pub fn split(&self, t: f64) -> (Self, Self) {
        let d = self.degree;
        let mut knots = self.knots.clone();
        let mut poles: Vec<(P, f64)> = self.poles.iter().enumerate().map(|(i, p)| { let w = self.weights.get(i).copied().unwrap_or(1.0); (*p * w, w) }).collect();
        // The knot is put in until the curve passes through a pole there.
        for _ in knots.iter().filter(|k| **k == t).count()..d {
            let k = knots.partition_point(|k| *k <= t) - 1;
            let mut new = poles[..=k - d].to_vec();
            for i in k - d + 1..=k {
                let f = (t - knots[i]) / (knots[i + d] - knots[i]);
                new.push(if f == 0.0 { poles[i - 1] } else { (poles[i].0 * f + poles[i - 1].0 * (1.0 - f), poles[i].1 * f + poles[i - 1].1 * (1.0 - f)) });
            }
            new.extend(&poles[k..]);
            poles = new;
            knots.insert(k + 1, t);
        }
        let m = knots.partition_point(|k| *k < t);
        let part = |p: &[(P, f64)], knots: Vec<f64>| Self {
            degree: d,
            knots,
            poles: p.iter().map(|(p, w)| if self.weights.is_empty() { *p } else { *p * (1.0 / w) }).collect(),
            weights: if self.weights.is_empty() { vec![] } else { p.iter().map(|p| p.1).collect() },
        };
        (part(&poles[..m], knots[..m + d].iter().copied().chain([t]).collect()), part(&poles[m - 1..], std::iter::once(t).chain(knots[m..].iter().copied()).collect()))
    }

    /// In parts that have no corner between their ends. An edge of a body must not have one, or
    /// nothing can be done with the faces on it. A curve that ends in a corner where it starts
    /// is cut in the middle, so that this corner has two edges.
    pub fn smooth_parts(&self) -> Vec<Self> {
        let (d, n) = (self.degree, self.poles.len());
        let bent = |a: &Self, b: &Self| { let r = a.reversed(); (r.poles[0] + r.ahead() * -1.0).angle_to(b.ahead() + b.poles[0] * -1.0) > 1e-6 };
        let (mut out, mut rest, mut last) = (vec![], self.clone(), f64::NAN);
        for w in self.knots[d + 1..n].windows(d).filter(|w| w[0] == w[d - 1]) {
            if w[0] == last { continue; }
            last = w[0];
            let (a, b) = rest.split(w[0]);
            if bent(&a, &b) { out.push(a); rest = b; }
        }
        if out.is_empty() && self.poles[0] == self.ends().1 && bent(self, self) {
            let (from, to) = self.domain();
            let (a, b) = self.split((from + to) / 2.0);
            return vec![a, b];
        }
        out.push(rest);
        out
    }

    /// All poles moved, scaled, turned or put into space. The curve follows them.
    pub fn map<Q>(&self, f: impl FnMut(P) -> Q) -> Nurbs<Q> { Nurbs { degree: self.degree, knots: self.knots.clone(), poles: self.poles.iter().copied().map(f).collect(), weights: self.weights.clone() } }

    pub fn ends(&self) -> (P, P) { (self.poles[0], self.poles[self.poles.len() - 1]) }

    /// The next pole after the first that is somewhere else: the curve leaves towards it.
    pub fn ahead(&self) -> P { self.poles.iter().copied().find(|p| *p != self.poles[0]).unwrap_or(self.poles[0]) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f64, y: f64) -> Point2 { Point2::new(x, y) }

    #[test]
    fn parts_of_an_ellipse() {
        for turn in [0.3, 1.5707963267948966, 2.0, 4.0, 6.2] {
            let c = Nurbs::oval(p(5., 1.), p(30., 0.), p(0., 10.), 0.7, turn);
            assert_eq!(c.wrong(), None);
            assert!(c.points(9).iter().all(|q| (((q.x - 5.) / 30.).hypot((q.y - 1.) / 10.) - 1.0).abs() < 1e-14));
            assert!(c.ends().1.dist(p(5. + 30. * (0.7 + turn).cos(), 1. + 10. * (0.7 + turn).sin())) < 1e-13);
        }
    }

    #[test]
    fn two_halves_are_the_whole() {
        let c = Nurbs { degree: 3, knots: vec![0., 0., 0., 0., 1., 2., 2., 3., 3., 3., 3.], poles: (0..7).map(|i| p(i as f64, (i * i % 5) as f64)).collect(), weights: vec![1., 2., 0.5, 1., 3., 1., 1.] };
        for c in [c.clone(), Nurbs { weights: vec![], ..c }, Nurbs::oval(p(0., 0.), p(3., 0.), p(0., 1.), 0.0, 6.0)] {
            let end = c.domain().1;
            for t in [0.3, 1.0, 1.5, 2.0, 2.7] {
                let (a, b) = c.split(t);
                assert_eq!((a.wrong(), b.wrong()), (None, None), "{t}");
                assert_eq!((a.domain(), b.domain()), ((0.0, t), (t, end)));
                assert_eq!(a.ends().1, b.ends().0);
                for i in 0..=30 {
                    let s = end * i as f64 / 30.0;
                    assert!(if s < t { a.at(s) } else { b.at(s) }.dist(c.at(s)) < 1e-13, "{t} {s}");
                }
            }
        }
        // Corners cut it, smooth joints do not.
        assert_eq!(Nurbs { degree: 1, knots: vec![0., 0., 1., 2., 3., 3.], poles: vec![p(0., 0.), p(1., 0.), p(2., 0.), p(2., 1.)], weights: vec![] }.smooth_parts().len(), 2);
        let mut round = Nurbs::oval(p(0., 0.), p(3., 0.), p(0., 1.), 0.0, std::f64::consts::TAU);
        round.poles[8] = round.poles[0];
        assert_eq!(round.smooth_parts().len(), 1);
        round.poles[7] = p(4., -2.);
        assert_eq!(round.smooth_parts().len(), 2);
    }

    #[test]
    fn a_quarter_of_a_circle() {
        let w = 0.5f64.sqrt();
        let c = Nurbs { degree: 2, knots: vec![0., 0., 0., 1., 1., 1.], poles: vec![p(1., 0.), p(1., 1.), p(0., 1.)], weights: vec![1., w, 1.] };
        assert_eq!(c.wrong(), None);
        assert!(c.points(16).iter().all(|q| (q.norm() - 1.0).abs() < 1e-14));
        assert!(c.reversed().at(0.25).dist(c.at(0.75)) < 1e-15);
        assert_eq!(c.reversed().reversed(), c);
    }

    #[test]
    fn many_spans_and_mistakes() {
        let c = Nurbs { degree: 3, knots: vec![2., 2., 2., 2., 3., 5., 5., 5., 6., 6., 6., 6.], poles: (0..8).map(|i| p(f64::from(i), f64::from(i * i % 5))).collect(), weights: vec![] };
        assert_eq!(c.wrong(), None);
        assert_eq!((c.at(2.0), c.at(6.0)), c.ends());
        // Three equal knots of degree 3 hold it at a pole.
        assert!(c.at(5.0).dist(c.poles[4]) < 1e-15);
        assert_eq!(c.points(4).len(), 13);
        let bad = |f: &dyn Fn(&mut Nurbs<Point2>)| { let mut b = c.clone(); f(&mut b); assert!(b.wrong().is_some()); };
        bad(&|b| b.degree = 0);
        bad(&|b| b.degree = 9);
        bad(&|b| { b.knots.pop(); });
        bad(&|b| b.knots[4] = 9.0);
        bad(&|b| b.knots[4] = f64::NAN);
        bad(&|b| b.knots[0] = 1.0);
        bad(&|b| b.knots[4] = 5.0);
        bad(&|b| b.weights = vec![1.0; 7]);
        bad(&|b| b.weights = vec![0.0; 8]);
        bad(&|b| b.poles[2].x = f64::INFINITY);
    }
}
