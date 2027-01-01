//! Curves and surfaces of the port as this crate measures them: in space, with the location
//! of their edge or face applied, and with closed forms for the elementary kinds.
use crate::fail::{Explain, Res};
use crate::spline::{Base, Fast};
use kern_math::{Aabb3, Frame, Vec2, Vec3};
use kern_script::kernel::Nurbs;
use occt_geom::geom2d::Curve2d;
use occt_geom::{Curve as OCurve, GeomCurve, GeomSurface, HCurve, HSurface, Surface as OSurface};
use occt_gp::{Ax1, Ax2, Ax3, Dir, Pnt, Trsf};
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face, Location};
use rayon::prelude::*;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::{Arc, OnceLock};

pub type OVec = occt_gp::Vec3;

pub fn pnt(p: Vec3) -> Pnt { Pnt::new(p.x, p.y, p.z) }
pub fn ovec(v: Vec3) -> OVec { OVec::new(v.x, v.y, v.z) }
pub fn dir(v: Vec3) -> Res<Dir> { Dir::new(v.x, v.y, v.z).because("a direction has no length") }
pub fn at(p: &Pnt) -> Vec3 { Vec3::new(p.x(), p.y(), p.z()) }
pub fn of_vec(v: &OVec) -> Vec3 { Vec3::new(v.x(), v.y(), v.z()) }
pub fn ax1(o: Vec3, d: Vec3) -> Res<Ax1> { Ok(Ax1::new(pnt(o), dir(d)?)) }
pub fn ax2(f: &Frame) -> Res<Ax2> { Ax2::new(pnt(f.origin()), dir(f.z())?, dir(f.x())?).because("a plane has no direction") }
pub fn ax3(f: &Frame) -> Res<Ax3> { Ok(Ax3::from_ax2(&ax2(f)?)) }

pub fn coord(v: Vec3, i: usize) -> f64 { [v.x, v.y, v.z][i] }

/// Gauss-Legendre nodes and weights on `[-1, 1]`.
pub fn gauss(n: usize) -> &'static [(f64, f64)] {
    static T: OnceLock<Vec<Vec<(f64, f64)>>> = OnceLock::new();
    &T.get_or_init(|| (0..=24).map(rule).collect())[n]
}

fn rule(n: usize) -> Vec<(f64, f64)> {
    (0..n).map(|i| {
        // Newton on the Legendre polynomial from the usual first guess.
        let mut x = (PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        let mut dp = 1.0;
        for _ in 0..64 {
            let (mut p0, mut p1) = (1.0, x);
            for k in 2..=n { (p0, p1) = (p1, ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64); }
            dp = if n == 1 { 1.0 } else { n as f64 * (x * p1 - p0) / (x * x - 1.0) };
            let step = p1 / dp;
            x -= step;
            if step.abs() < 1e-16 { break; }
        }
        (x, 2.0 / ((1.0 - x * x) * dp * dp))
    }).collect()
}

/// No face needs more parts than this for its turns. Its span comes out of a file, and a broken one may be a thousand million turns long.
const MOST: f64 = 4096.0;

/// Equal parts so that none is longer than `step`, or [`MOST`].
fn cuts(a: f64, b: f64, step: f64, out: &mut Vec<f64>) {
    let n = ((b - a) / step - 1e-9).ceil().clamp(1.0, MOST) as usize;
    out.extend((0..=n).map(|i| a + (b - a) * i as f64 / n as f64));
}

/// The knots `k` of one period again and again, from `a` to `b`.
fn turns(k: &[f64], a: f64, b: f64) -> Vec<f64> {
    let period = k[k.len() - 1] - k[0];
    let (from, to) = (((a - k[0]) / period).floor(), ((b - k[0]) / period).ceil().min(((a - k[0]) / period).floor() + MOST));
    (from as i64..=to as i64).flat_map(|i| k[1..].iter().map(move |k| k + i as f64 * period)).collect()
}

/// `a`, `b` and the knots between them.
fn knots(a: f64, b: f64, all: &[f64], out: &mut Vec<f64>) {
    let e = 1e-9 * (b - a);
    out.push(a);
    out.extend(all.iter().copied().filter(|k| *k > a + e && *k < b - e));
    out.push(b);
}

/// A coordinate system that a mirrored copy may have turned left-handed.
#[derive(Clone, Copy, Debug)]
pub struct Axes { pub o: Vec3, pub x: Vec3, pub y: Vec3, pub z: Vec3 }

impl Axes {
    fn of(p: &Pnt, x: &Dir, y: &Dir, z: &Dir, t: Option<&Trsf>) -> Self {
        let (mut o, mut v) = (*p, [*x, *y, *z].map(|d| OVec::from_dir(&d)));
        if let Some(t) = t { o.transform(t); v.iter_mut().for_each(|v| v.transform(t)); }
        let [x, y, z] = v.map(|v| { let v = of_vec(&v); v.normalized().unwrap_or(v) });
        Self { o: at(&o), x, y, z }
    }
}

fn placed(l: &Location) -> Option<Trsf> { (!l.is_identity()).then(|| *l.transformation()) }
fn put(p: &Pnt, t: &Option<Trsf>) -> Vec3 { at(&t.as_ref().map_or(*p, |t| p.transformed(t))) }
fn turn(v: &OVec, t: &Option<Trsf>) -> Vec3 { of_vec(&t.as_ref().map_or(*v, |t| v.transformed(t))) }

#[derive(Clone, Copy, Debug)]
pub enum CurveKind {
    Line { o: Vec3, d: Vec3 },
    Circle { at: Axes, r: f64 },
    /// `o + cos t p + sin t q`.
    Ellipse { o: Vec3, p: Vec3, q: Vec3 },
    Other,
}

/// The curve of an edge between two parameters.
#[derive(Clone, Debug)]
pub struct Curve { pub kind: CurveKind, raw: HCurve, trsf: Option<Trsf>, pub a: f64, pub b: f64 }

pub fn basis_curve(c: &OCurve) -> &OCurve { if let OCurve::Trimmed(t) = c { basis_curve(t.basis_curve()) } else { c } }

/// Where the weights of a curve differ much it runs quickly here and slowly there, and no polynomial comes near it over a whole
/// piece. So pieces are halved until the speed in each of them is much the same.
fn graded(weights: &[f64], out: &mut Vec<f64>, speed: impl Fn(f64) -> f64) {
    let (lo, hi) = weights.iter().fold((f64::MAX, 0.0f64), |b, w| (b.0.min(*w), b.1.max(*w)));
    if hi <= 1.5 * lo || out.len() < 2 { return; }
    let (whole, mut open) = (std::mem::take(out), vec![]);
    out.push(whole[0]);
    for w in whole.windows(2) {
        open.push((w[0], w[1], 0));
        while let Some((a, b, deep)) = open.pop() {
            let v = [0.0, 0.25, 0.5, 0.75, 1.0].map(|s| speed(a + (b - a) * s));
            let (slow, fast) = v.iter().fold((f64::MAX, 0.0f64), |b, v| (b.0.min(*v), b.1.max(*v)));
            if deep < 12 && fast > 2.5 * slow { let m = 0.5 * (a + b); open.extend([(m, b, deep + 1), (a, m, deep + 1)]); } else { out.push(b); }
        }
    }
}

fn curve_breaks(c: &OCurve, a: f64, b: f64, out: &mut Vec<f64>) {
    match c {
        OCurve::Line(_) => out.extend([a, b]),
        OCurve::Circle(_) | OCurve::Ellipse(_) => cuts(a, b, FRAC_PI_2, out),
        OCurve::BSpline(s) => {
            let k = s.knots();
            // A periodic curve may be used beyond its first period.
            if s.is_periodic() && (a < k[0] - 1e-12 || b > k[k.len() - 1] + 1e-12) {
                let all = turns(k, a, b);
                knots(a, b, &all, out);
            } else { knots(a, b, k, out) }
            if let Some(w) = s.weights_opt() { graded(w, out, |t| c.d1(t).map_or(0.0, |r| of_vec(&r.d1).norm())); }
        }
        OCurve::Bezier(s) => { out.extend([a, b]); if let Some(w) = s.weights_opt() { graded(w, out, |t| c.d1(t).map_or(0.0, |r| of_vec(&r.d1).norm())); } }
        OCurve::Trimmed(t) => curve_breaks(t.basis_curve(), a, b, out),
        OCurve::Offset(o) => curve_breaks(o.basis_curve(), a, b, out),
        OCurve::Hyperbola(_) | OCurve::Parabola(_) => cuts(a, b, (b - a) / 8.0, out),
    }
}

/// A spline with more poles than this is worth being replaced by one with fewer.
const MANY: usize = 40;

/// The way along a curve by its length: where its pieces begin, and how long it is up to there.
pub struct Even { t: Vec<f64>, s: Vec<f64> }
impl Even {
    pub fn all(&self) -> f64 { self.s[self.s.len() - 1] }
    /// How long it is up to `t`.
    pub fn to(&self, c: &Curve, t: f64) -> f64 { let i = self.t.partition_point(|k| *k <= t).clamp(1, self.t.len() - 1) - 1; self.s[i] + c.piece(self.t[i], t) }
    /// Where it is so long.
    pub fn at(&self, c: &Curve, s: f64) -> f64 {
        let i = self.s.partition_point(|k| *k <= s).clamp(1, self.s.len() - 1) - 1;
        let (from, mut lo, mut hi, l) = (self.t[i], self.t[i], self.t[i + 1], self.s[i + 1] - self.s[i]);
        if s <= self.s[i] || l <= 0.0 { return from; }
        if s >= self.s[i + 1] { return hi; }
        let mut t = from + (hi - from) * (s - self.s[i]) / l;
        for _ in 0..50 {
            let off = self.s[i] + c.piece(from, t) - s;
            if off.abs() < 1e-11 * self.all() { break; }
            if off > 0.0 { hi = t } else { lo = t }
            let next = t - off / c.d1(t).1.norm();
            t = if next > lo && next < hi { next } else { 0.5 * (lo + hi) };
        }
        t
    }
}

impl Curve {
    /// `None` for an edge without a curve in space.
    pub fn of(e: &Edge) -> Option<Self> {
        let (c, l, a, b) = bt::curve(e);
        Some(Self::new(c?, placed(&l), a, b))
    }

    pub fn raw(&self) -> &OCurve { &self.raw }
    pub fn whole(c: &HCurve) -> Self { Self::new(c.clone(), None, c.first_parameter(), c.last_parameter()) }

    pub fn new(raw: HCurve, trsf: Option<Trsf>, a: f64, b: f64) -> Self {
        let t = trsf.as_ref();
        let scale = t.map_or(1.0, |t| t.scale_factor().abs());
        let kind = match basis_curve(&raw) {
            OCurve::Line(l) => { let v = turn(&OVec::from_dir(l.lin().direction()), &trsf); CurveKind::Line { o: put(l.lin().location(), &trsf), d: v } }
            OCurve::Circle(c) => { let p = c.position(); CurveKind::Circle { at: Axes::of(p.location(), p.x_direction(), p.y_direction(), p.direction(), t), r: c.radius() * scale } }
            OCurve::Ellipse(c) => {
                let p = c.position();
                let f = Axes::of(p.location(), p.x_direction(), p.y_direction(), p.direction(), t);
                CurveKind::Ellipse { o: f.o, p: f.x * (c.major_radius() * scale), q: f.y * (c.minor_radius() * scale) }
            }
            _ => CurveKind::Other,
        };
        Self { kind, raw, trsf, a, b }
    }

    /// The curve itself where it stands, with the same parameters.
    pub fn standing(&self) -> Option<HCurve> { match &self.trsf { None => Some(self.raw.clone()), Some(t) => self.raw.transformed(t).ok().map(Arc::new) } }

    pub fn d0(&self, t: f64) -> Vec3 {
        match self.kind {
            CurveKind::Line { o, d } => o + d * t,
            CurveKind::Circle { at, r } => { let (s, c) = t.sin_cos(); at.o + at.x * (r * c) + at.y * (r * s) }
            CurveKind::Ellipse { o, p, q } => { let (s, c) = t.sin_cos(); o + p * c + q * s }
            CurveKind::Other => self.raw.d0(t).map_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN), |p| put(&p, &self.trsf)),
        }
    }

    pub fn d1(&self, t: f64) -> (Vec3, Vec3) {
        match self.kind {
            CurveKind::Line { o, d } => (o + d * t, d),
            CurveKind::Circle { at, r } => { let (s, c) = t.sin_cos(); (at.o + at.x * (r * c) + at.y * (r * s), at.y * (r * c) - at.x * (r * s)) }
            CurveKind::Ellipse { o, p, q } => { let (s, c) = t.sin_cos(); (o + p * c + q * s, q * c - p * s) }
            CurveKind::Other => self.raw.d1(t).map_or((Vec3::new(f64::NAN, f64::NAN, f64::NAN), Vec3::ZERO), |r| (put(&r.p, &self.trsf), turn(&r.d1, &self.trsf))),
        }
    }

    pub fn d2(&self, t: f64) -> Option<(Vec3, Vec3, Vec3)> {
        let r = self.raw.d2(t).ok()?;
        Some((put(&r.p, &self.trsf), turn(&r.d1, &self.trsf), turn(&r.d2, &self.trsf)))
    }

    /// Like `d0`, but far beyond the ends of a free-form curve it goes straight on.
    pub fn beyond(&self, t: f64) -> Vec3 {
        if !matches!(self.kind, CurveKind::Other) || t >= self.a && t <= self.b { return self.d0(t); }
        let k = self.breaks();
        let c = t.clamp(self.a - 0.5 * (k[1] - k[0]), self.b + 0.5 * (k[k.len() - 1] - k[k.len() - 2]));
        let (p, d) = self.d1(c);
        p + d * (t - c)
    }

    /// The same way as one spline, from the first end to the last. It is exact where the curve is a spline, a circle or another conic, and
    /// within `tol` where it is not, like at a distance from another curve. The second value tells whether it is exact.
    pub fn nurbs(&self, tol: f64) -> Option<(Nurbs<Vec3>, bool)> {
        let (a, b) = (self.a, self.b);
        if !(b - a > 0.0 && (b - a).is_finite()) { return None; }
        let there = |n: &Nurbs<Vec3>| {
            let near = 1e-9 * n.poles.iter().fold(1.0, |m: f64, p| m.max(p.norm()));
            let (lo, hi) = n.domain();
            n.wrong().is_none() && [0.0, 0.5, 1.0].iter().all(|x| n.poles.len() > 1 && n.at(lo + (hi - lo) * x).dist(self.d0(a + (b - a) * x)) < 10.0 * near)
        };
        // Where walls cross, a spline goes through a great many places: far more than it takes to come as near to them as anybody can tell.
        let rich = |n: &Nurbs<Vec3>| n.poles.len() > MANY;
        let exact = self.spline().filter(there);
        if let Some(n) = exact.as_ref().filter(|n| !rich(n)) { return Some((n.clone(), true)); }
        let corners: Vec<f64> = exact.iter().flat_map(|n| n.knots[n.degree + 1..n.poles.len()].windows(n.degree).filter(|w| w[0] == w[n.degree - 1]).map(|w| w[0])).collect();
        let fit = || self.fitted(tol, &corners, |t| Some(self.d0(t)));
        match (fit(), exact) { (Some(f), Some(n)) if 4 * f.poles.len() > 3 * n.poles.len() => Some((n, true)), (Some(f), _) => Some((f, false)), (None, n) => n.map(|n| (n, true)) }
    }
    /// What `f` makes of the places of this curve, as one spline within `tol`. It runs evenly along its length. Only at `corners` it may have one.
    pub fn fitted(&self, tol: f64, corners: &[f64], f: impl Fn(f64) -> Option<Vec3>) -> Option<Nurbs<Vec3>> {
        // Such a spline does not run evenly. By its length it is smooth, and only a corner still is one.
        let even = self.even();
        let mut breaks = vec![0.0];
        breaks.extend(corners.iter().map(|t| even.to(self, *t)));
        breaks.dedup();
        breaks.push(even.all());
        // (where its pieces are made to run into each other it goes up to four times as far away)
        let s = crate::fit::curve(&breaks, tol / 4.0, |s| f(even.at(self, s)).filter(|p| p.is_finite()), |s, p| f(even.at(self, s)).map_or(f64::INFINITY, |q| p.dist(q)))?;
        let knots = s.knots.at.iter().zip(&s.knots.times).flat_map(|(k, n)| std::iter::repeat_n(*k, *n as usize)).collect();
        Some(Nurbs { degree: crate::fit::DEGREE, knots, poles: s.poles, weights: vec![] }).filter(|n| n.wrong().is_none())
    }
    /// Exactly the same, or nothing.
    pub fn spline(&self) -> Option<Nurbs<Vec3>> {
        let (a, b) = (self.a, self.b);
        // between two places of a conic: it leaves both towards the place `tip`, which pulls with `w`
        let conic = |tip: Vec3, w: f64| Nurbs { degree: 2, knots: vec![a, a, a, b, b, b], poles: vec![self.d0(a), tip, self.d0(b)], weights: if w == 1.0 { vec![] } else { vec![1.0, w, 1.0] } };
        match self.kind {
            CurveKind::Line { .. } => return Some(Nurbs { degree: 1, knots: vec![a, a, b, b], poles: vec![self.d0(a), self.d0(b)], weights: vec![] }),
            CurveKind::Circle { at, r } => return Some(Nurbs::oval(at.o, at.x * r, at.y * r, a, b - a)),
            CurveKind::Ellipse { o, p, q } => return Some(Nurbs::oval(o, p, q, a, b - a)),
            CurveKind::Other => {}
        }
        let up = |l: &[Pnt]| l.iter().map(|p| put(p, &self.trsf)).collect();
        match basis_curve(&self.raw) {
            OCurve::BSpline(s) => {
                let mut s = s.clone();
                let (from, to) = (s.knots()[0], s.knots()[s.knots().len() - 1]);
                if s.is_periodic() || a > from || b < to { s.segment(a, b, 1e-9 * (b - a)).ok()?; }
                if s.is_periodic() { s.set_not_periodic(); }
                let knots = s.knots().iter().zip(s.multiplicities()).flat_map(|(k, n)| std::iter::repeat_n(*k, *n as usize)).collect();
                Some(Nurbs { degree: s.degree() as usize, knots, poles: up(s.poles()), weights: s.weights_opt().map_or(vec![], <[f64]>::to_vec) })
            }
            OCurve::Bezier(s) => {
                let mut s = s.clone();
                if (a, b) != (0.0, 1.0) { s.segment(a, b).ok()?; }
                let n = s.degree() as usize + 1;
                Some(Nurbs { degree: n - 1, knots: [vec![0.0; n], vec![1.0; n]].concat(), poles: up(s.poles()), weights: s.weights_opt().map_or(vec![], <[f64]>::to_vec) })
            }
            OCurve::Parabola(_) => { let (p, d) = self.d1(a); Some(conic(p + d * (0.5 * (b - a)), 1.0)) }
            OCurve::Hyperbola(h) => {
                let (o, w) = (put(h.position().location(), &self.trsf), (0.5 * (b - a)).cosh());
                Some(conic(o + (self.d0(0.5 * (a + b)) - o) * (1.0 / w), w))
            }
            _ => None,
        }
    }

    /// Both lie on one line or circle.
    pub fn same(&self, o: &Self) -> bool {
        match (self.kind, o.kind) {
            (CurveKind::Line { o: p, d }, CurveKind::Line { o: q, d: e }) => d.cross(e).norm() < 1e-9 && (q - p).cross(d).norm() < 1e-6,
            (CurveKind::Circle { at: a, r }, CurveKind::Circle { at: b, r: s }) => (r - s).abs() < 1e-6 && a.o.dist(b.o) < 1e-6 && a.z.cross(b.z).norm() < 1e-9,
            _ => false,
        }
    }

    /// Between two of them the curve is smooth and turns by at most a right angle.
    pub fn breaks(&self) -> Vec<f64> {
        let mut v = vec![];
        curve_breaks(&self.raw, self.a, self.b, &mut v);
        v
    }

    /// What it really is: a spline that runs straight or around a place is a line or a circle, too. Some programs write nothing else.
    pub fn seen(&self) -> CurveKind {
        if !matches!(self.kind, CurveKind::Other) || !(self.b - self.a).is_finite() { return self.kind; }
        let mut l: Vec<Vec3> = self.breaks().windows(2).flat_map(|w| (0..4).map(move |i| w[0] + (w[1] - w[0]) * f64::from(i) / 4.0)).map(|t| self.d0(t)).collect();
        l.push(self.d0(self.b));
        let o = l[0];
        let Some(far) = l.iter().map(|p| *p - o).max_by(|a, b| a.norm2().total_cmp(&b.norm2())).filter(|f| f.norm() > 1e-6) else { return self.kind };
        let Some(d) = far.normalized() else { return self.kind };
        if l.iter().all(|p| (*p - o).cross(d).norm() < 1e-6) { return if l.windows(2).all(|w| (w[1] - w[0]).dot(d) > 0.0) { CurveKind::Line { o, d } } else { self.kind }; }
        // the circle through three of its places
        let (p, q) = (l[l.len() / 3] - o, l[2 * l.len() / 3] - o);
        let z = p.cross(q);
        let Some(n) = z.normalized() else { return self.kind };
        let c = o + (z.cross(p) * q.norm2() + q.cross(z) * p.norm2()) * (0.5 / z.norm2());
        let r = c.dist(o);
        if !l.iter().all(|p| ((*p - c).norm() - r).abs() < 1e-6 && (*p - c).dot(n).abs() < 1e-6) { return self.kind; }
        let x = (o - c) * (1.0 / r);
        CurveKind::Circle { at: Axes { o: c, x, y: n.cross(x), z: n }, r }
    }

    pub fn is_full(&self) -> bool { matches!(self.kind, CurveKind::Circle { .. } | CurveKind::Ellipse { .. }) && self.b - self.a > TAU - 1e-9 }

    pub fn length(&self) -> f64 {
        match self.kind {
            CurveKind::Line { d, .. } => (self.b - self.a) * d.norm(),
            CurveKind::Circle { r, .. } => (self.b - self.a) * r,
            _ => self.breaks().windows(2).map(|w| self.piece(w[0], w[1])).sum(),
        }
    }

    fn piece(&self, a: f64, b: f64) -> f64 {
        let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
        gauss(12).iter().map(|(x, w)| w * h * self.d1(m + h * x).1.norm()).sum()
    }

    pub fn even(&self) -> Even {
        let t = self.breaks();
        let mut s = vec![0.0];
        for w in t.windows(2) { s.push(s[s.len() - 1] + self.piece(w[0], w[1])); }
        Even { t, s }
    }

    /// Parameter at half the length.
    pub fn half(&self) -> f64 {
        if !matches!(self.kind, CurveKind::Ellipse { .. } | CurveKind::Other) { return 0.5 * (self.a + self.b); }
        let (k, mut left) = (self.breaks(), 0.5 * self.length());
        for w in k.windows(2) {
            let l = self.piece(w[0], w[1]);
            if l < left { left -= l; continue; }
            let (mut lo, mut hi) = (w[0], w[1]);
            for _ in 0..40 { let m = 0.5 * (lo + hi); if self.piece(w[0], m) < left { lo = m } else { hi = m } }
            return 0.5 * (lo + hi);
        }
        self.b
    }

    pub fn bounds(&self) -> Aabb3 {
        let mut b = Aabb3::from_points([self.d0(self.a), self.d0(self.b)]);
        match self.kind {
            CurveKind::Line { .. } => {}
            CurveKind::Circle { at, r } => self.conic(at.x * r, at.y * r, &mut b),
            CurveKind::Ellipse { p, q, .. } => self.conic(p, q, &mut b),
            CurveKind::Other => {
                const N: usize = 8;
                let k = self.breaks();
                let t: Vec<f64> = k.windows(2).flat_map(|w| (0..N).map(move |i| w[0] + (w[1] - w[0]) * i as f64 / N as f64)).chain([self.b]).collect();
                let p: Vec<Vec3> = t.iter().map(|t| self.d0(*t)).collect();
                b = p.iter().fold(b, |b, p| b.include(*p));
                for i in 0..3 {
                    for (j, w) in p.windows(3).enumerate() {
                        let (l, m, r) = (coord(w[0], i), coord(w[1], i), coord(w[2], i));
                        if (m - l) * (r - m) > 0.0 || (m - l == 0.0 && r - m == 0.0) { continue; }
                        // Only extremes that could still widen the box.
                        let reach = (m - l).abs().max((r - m).abs());
                        if m - reach > coord(b.min, i) && m + reach < coord(b.max, i) { continue; }
                        b = b.include(self.extreme(i, t[j], t[j + 1], t[j + 2]));
                    }
                }
            }
        }
        b
    }

    /// Newton for a zero of one coordinate's derivative.
    fn extreme(&self, i: usize, lo: f64, mut t: f64, hi: f64) -> Vec3 {
        for _ in 0..20 {
            let Some((_, d, dd)) = self.d2(t) else { break };
            let step = coord(d, i) / coord(dd, i);
            if !step.is_finite() { break; }
            let next = (t - step).clamp(lo, hi);
            if (next - t).abs() <= 1e-14 * (hi - lo) { break; }
            t = next;
        }
        self.d0(t)
    }

    fn conic(&self, p: Vec3, q: Vec3, b: &mut Aabb3) {
        for i in 0..3 {
            let t = coord(q, i).atan2(coord(p, i));
            for t in [t, t + PI] {
                let t = t + ((self.a - t) / TAU).ceil() * TAU;
                if t <= self.b { *b = b.include(self.d0(t)); }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum SurfKind {
    Plane,
    Cylinder { r: f64 },
    /// Radius `r` at height 0, growing with `sin` along the side.
    Cone { r: f64, sin: f64, cos: f64 },
    Sphere { r: f64 },
    Torus { major: f64, minor: f64 },
    Other,
}

/// The surface of a face. `at` means nothing for `Other`.
#[derive(Clone, Debug)]
pub struct Surf { pub kind: SurfKind, pub at: Axes, raw: HSurface, trsf: Option<Trsf>, wide: OnceLock<[f64; 4]>, fast: OnceLock<Option<Arc<Fast>>> }

/// Whether an edge runs straight over its face. Lines that a cut has made come as pieces of lines.
pub fn straight(c: &Curve2d) -> bool { match c { Curve2d::Line(_) => true, Curve2d::Trimmed(t) => straight(t.basis_curve()), _ => false } }
pub fn basis_surface(s: &OSurface) -> &OSurface { if let OSurface::RectangularTrimmed(t) = s { basis_surface(t.basis_surface()) } else { s } }

fn surface_breaks(s: &OSurface, along_u: bool, a: f64, b: f64, out: &mut Vec<f64>) {
    let knots_of = |k: &[f64], periodic: bool, out: &mut Vec<f64>| {
        if periodic {
            knots(a, b, &turns(k, a, b), out)
        } else { knots(a, b, k, out) }
    };
    match (s, along_u) {
        (OSurface::Plane(_), _) | (OSurface::Bezier(_), _) | (OSurface::Cylinder(_) | OSurface::Cone(_) | OSurface::LinearExtrusion(_), false) => out.extend([a, b]),
        (OSurface::Cylinder(_) | OSurface::Cone(_) | OSurface::Sphere(_) | OSurface::Torus(_), _) | (OSurface::Revolution(_), true) => cuts(a, b, FRAC_PI_2, out),
        // Beyond its ends a spline goes on as the last piece does.
        (OSurface::BSpline(s), true) if !s.is_u_periodic() => knots(a, b, &s.u_knots()[1..s.u_knots().len() - 1], out),
        (OSurface::BSpline(s), false) if !s.is_v_periodic() => knots(a, b, &s.v_knots()[1..s.v_knots().len() - 1], out),
        (OSurface::BSpline(s), true) => knots_of(s.u_knots(), s.is_u_periodic(), out),
        (OSurface::BSpline(s), false) => knots_of(s.v_knots(), s.is_v_periodic(), out),
        (OSurface::RectangularTrimmed(t), _) => surface_breaks(t.basis_surface(), along_u, a, b, out),
        (OSurface::Offset(o), _) => surface_breaks(o.basis_surface(), along_u, a, b, out),
        (OSurface::LinearExtrusion(e), true) => curve_breaks(e.basis_curve(), a, b, out),
        (OSurface::Revolution(r), false) => curve_breaks(r.basis_curve(), a, b, out),
    }
    if let OSurface::BSpline(f) = s && let Some(w) = f.weights_opt() {
        let middle = |k: &[f64]| 0.5 * (k[0] + k[k.len() - 1]);
        let other = if along_u { middle(f.v_knots()) } else { middle(f.u_knots()) };
        graded(w, out, |t| if along_u { s.d1(t, other) } else { s.d1(other, t) }.map_or(0.0, |r| of_vec(if along_u { &r.d1u } else { &r.d1v }).norm()));
    }
}

impl Surf {
    pub fn of(f: &Face) -> Res<Self> {
        let (s, l) = bt::surface(f);
        Ok(Self::new(s.because("a face has no surface")?, placed(&l)))
    }
    /// A surface where it was made.
    pub fn bare(raw: HSurface) -> Self { Self::new(raw, None) }

    fn new(raw: HSurface, trsf: Option<Trsf>) -> Self {
        let t = trsf.as_ref();
        let scale = t.map_or(1.0, |t| t.scale_factor().abs());
        let axes = |p: &Ax3| Axes::of(p.location(), p.x_direction(), p.y_direction(), p.direction(), t);
        let (kind, at) = match basis_surface(&raw) {
            OSurface::Plane(p) => (SurfKind::Plane, axes(p.position())),
            OSurface::Cylinder(c) => (SurfKind::Cylinder { r: c.radius() * scale }, axes(c.position())),
            OSurface::Cone(c) => { let (sin, cos) = c.semi_angle().sin_cos(); (SurfKind::Cone { r: c.ref_radius() * scale, sin, cos }, axes(c.position())) }
            OSurface::Sphere(c) => (SurfKind::Sphere { r: c.radius() * scale }, axes(c.position())),
            OSurface::Torus(c) => (SurfKind::Torus { major: c.major_radius() * scale, minor: c.minor_radius() * scale }, axes(c.position())),
            _ => (SurfKind::Other, Axes { o: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, z: Vec3::Z }),
        };
        Self { kind, at, raw, trsf, wide: OnceLock::new(), fast: OnceLock::new() }
    }

    /// A circle turned about an axis in its own plane, in the form of a torus: its place, both radii, and how
    /// much further `v` runs there. The port makes one where a round closes up to a point.
    pub fn ring(&self) -> Option<(Axes, f64, f64, f64)> {
        let OSurface::Revolution(r) = basis_surface(&self.raw) else { return None };
        let mut c = r.basis_curve();
        while let OCurve::Trimmed(t) = c.as_ref() { c = t.basis_curve(); }
        let OCurve::Circle(c) = c.as_ref() else { return None };
        let v = |d: &Dir| Vec3::new(d.x(), d.y(), d.z());
        let (p, a) = (c.position(), v(r.axis().direction()));
        let (o, m) = (at(r.axis().location()), at(p.location()));
        let (cx, cy) = (v(p.x_direction()), v(p.y_direction()));
        let foot = o + a * (m - o).dot(a);
        let major = m.dist(foot);
        if major < 1e-7 { return None; }
        let x = (m - foot) * (1.0 / major);
        let y = a.cross(x);
        if cx.dot(y).abs() > 1e-9 || cy.dot(y).abs() > 1e-9 { return None; }
        // The way in which the circle runs decides which way is up.
        let z = if cx.dot(x) * cy.dot(a) - cx.dot(a) * cy.dot(x) > 0.0 { a } else { -a };
        let scale = self.trsf.as_ref().map_or(1.0, |t| t.scale_factor().abs());
        let place = |d: Vec3| self.trsf.as_ref().map_or(Some(d), |t| turn(&OVec::new(d.x, d.y, d.z), &Some(t.clone())).normalized());
        let axes = Axes { o: put(&Pnt::new(foot.x, foot.y, foot.z), &self.trsf), x: place(x)?, y: place(y)?, z: place(z)? };
        Some((axes, major * scale, c.radius() * scale, cx.dot(z).atan2(cx.dot(x))))
    }

    pub fn is_plane(&self) -> bool { matches!(self.kind, SurfKind::Plane) }

    /// A spline surface ready for many points.
    pub fn fast(&self) -> Option<&Fast> { self.fast.get_or_init(|| Fast::of(basis_surface(&self.raw), |p| put(p, &self.trsf)).map(Arc::new)).as_deref() }

    /// Point and both derivatives.
    pub fn d1(&self, u: f64, v: f64) -> (Vec3, Vec3, Vec3) {
        // Distance from the axis, height along it, and their derivatives.
        let (rho, z, rho1, z1) = match self.kind {
            SurfKind::Plane => return (self.at.o + self.at.x * u + self.at.y * v, self.at.x, self.at.y),
            SurfKind::Other => return match self.fast() {
                Some(f) => f.d1(u, v),
                None => self.raw.d1(u, v).map_or((Vec3::new(f64::NAN, f64::NAN, f64::NAN), Vec3::ZERO, Vec3::ZERO), |r| (put(&r.p, &self.trsf), turn(&r.d1u, &self.trsf), turn(&r.d1v, &self.trsf))),
            },
            SurfKind::Cylinder { r } => (r, v, 0.0, 1.0),
            SurfKind::Cone { r, sin, cos } => (r + v * sin, v * cos, sin, cos),
            SurfKind::Sphere { r } => { let (s, c) = v.sin_cos(); (r * c, r * s, -r * s, r * c) }
            SurfKind::Torus { major, minor } => { let (s, c) = v.sin_cos(); (major + minor * c, minor * s, -minor * s, minor * c) }
        };
        let (s, c) = u.sin_cos();
        let (e, e1) = (self.at.x * c + self.at.y * s, self.at.y * c - self.at.x * s);
        (self.at.o + e * rho + self.at.z * z, e1 * rho, e * rho1 + self.at.z * z1)
    }

    pub fn d0(&self, u: f64, v: f64) -> Vec3 {
        if matches!(self.kind, SurfKind::Other) && self.fast().is_none() { return self.raw.d0(u, v).map_or(Vec3::new(f64::NAN, f64::NAN, f64::NAN), |p| put(&p, &self.trsf)); }
        self.d1(u, v).0
    }

    /// How far a free-form surface can be followed: half a piece beyond its bounds.
    fn limits(&self) -> [f64; 4] {
        *self.wide.get_or_init(|| {
            let (u0, u1, v0, v1) = self.raw.bounds();
            let s = basis_surface(&self.raw);
            let wider = |a: f64, b: f64, periodic: bool, k: &dyn Fn() -> Vec<f64>| {
                if periodic || !a.is_finite() || !b.is_finite() { return [f64::NEG_INFINITY, f64::INFINITY]; }
                let k = k();
                [a - 0.5 * (k[1] - k[0]), b + 0.5 * (k[k.len() - 1] - k[k.len() - 2])]
            };
            let ([a, b], [c, d]) = (wider(u0, u1, s.is_u_periodic(), &|| self.u_breaks(u0, u1)), wider(v0, v1, s.is_v_periodic(), &|| self.v_breaks(v0, v1)));
            [a, b, c, d]
        })
    }

    fn inside(&self, u: f64, v: f64) -> (f64, f64) { let [a, b, c, d] = self.limits(); (u.clamp(a, b), v.clamp(c, d)) }

    /// The breaks between two parameters that may lie beyond the bounds, with the places from where
    /// on `reach` goes straight.
    pub fn reach_breaks(&self, lo: Vec2, hi: Vec2) -> (Vec<f64>, Vec<f64>) {
        let [a, b, c, d] = self.limits();
        let with = |mut k: Vec<f64>, x: [f64; 2]| { let (lo, hi) = (k[0], k[k.len() - 1]); k.extend(x.into_iter().filter(|x| *x > lo && *x < hi)); k.sort_by(f64::total_cmp); k };
        (with(self.u_breaks(lo.x, hi.x), [a, b]), with(self.v_breaks(lo.y, hi.y), [c, d]))
    }

    /// Like `d1`, but far beyond the bounds of a free-form surface it goes straight on.
    pub fn reach(&self, u: f64, v: f64) -> (Vec3, Vec3, Vec3) {
        if !matches!(self.kind, SurfKind::Other) { return self.d1(u, v); }
        let (x, y) = self.inside(u, v);
        let (p, a, b) = self.d1(x, y);
        (p + a * (u - x) + b * (v - y), a, b)
    }

    /// Point and normal for `reach`.
    pub fn spot(&self, u: f64, v: f64) -> Option<(Vec3, Vec3)> {
        if !matches!(self.kind, SurfKind::Other) { return Some((self.d0(u, v), self.normal(u, v)?)); }
        let (x, y) = self.inside(u, v);
        self.on_from(self.d1(x, y), (x, y), (u, v))
    }

    /// From the place `(x, y)` inside the limits on to `(u, v)`.
    fn on_from(&self, (p, a, b): (Vec3, Vec3, Vec3), (x, y): (f64, f64), (u, v): (f64, f64)) -> Option<(Vec3, Vec3)> {
        let n = if a.norm() > 1e-9 && b.norm() > 1e-9 { a.cross(b).normalized() } else { None };
        Some((p + a * (u - x) + b * (v - y), n.or_else(|| self.normal(x, y))?))
    }

    /// `spot` for all pairs, `u` by `u`.
    pub fn spots(&self, us: &[f64], vs: &[f64]) -> Option<Vec<(Vec3, Vec3)>> { crate::fail::shared(|| self.all_spots(us, vs)) }
    fn all_spots(&self, us: &[f64], vs: &[f64]) -> Option<Vec<(Vec3, Vec3)>> {
        let fast = if matches!(self.kind, SurfKind::Other) { self.fast() } else { None };
        let Some(fast) = fast else { return us.par_iter().map(|u| vs.iter().map(|v| self.spot(*u, *v)).collect::<Option<Vec<_>>>()).collect::<Option<Vec<_>>>().map(|v| v.concat()) };
        let at: Vec<(f64, f64, Base)> = vs.iter().map(|v| { let y = self.inside(0.0, *v).1; (*v, y, fast.base(y)) }).collect();
        us.par_iter().with_min_len(16).map(|u| {
            let x = self.inside(*u, 0.0).0;
            let row = fast.row(x);
            at.iter().map(|(v, y, b)| self.on_from(row.at(b), (x, *y), (*u, *v))).collect::<Option<Vec<_>>>()
        }).collect::<Option<Vec<_>>>().map(|v| v.concat())
    }

    /// Point, first and second derivatives (by `u`, both, `v`) for `reach`. Where that goes
    /// straight on, the second ones are zero.
    pub fn bent(&self, u: f64, v: f64) -> [Vec3; 6] {
        let (x, y) = self.inside(u, v);
        if (x, y) != (u, v) { let (p, a, b) = self.reach(u, v); return [p, a, b, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO]; }
        if let Some(f) = self.fast() { return f.d2(u, v); }
        self.raw.d2(u, v).map_or([Vec3::new(f64::NAN, f64::NAN, f64::NAN); 6], |r| { let t = |v: &OVec| turn(v, &self.trsf); [put(&r.p, &self.trsf), t(&r.d1u), t(&r.d1v), t(&r.d2u), t(&r.d2uv), t(&r.d2v)] })
    }

    /// Direction of `du x dv`, also where one of them vanishes (the tip of a cone, the pole of a sphere).
    pub fn normal(&self, u: f64, v: f64) -> Option<Vec3> {
        let hand = if self.at.x.cross(self.at.y).dot(self.at.z) < 0.0 { -1.0 } else { 1.0 };
        let e = |u: f64| { let (s, c) = u.sin_cos(); self.at.x * c + self.at.y * s };
        match self.kind {
            SurfKind::Plane => Some(self.at.x.cross(self.at.y)),
            SurfKind::Cylinder { .. } => Some(e(u) * hand),
            // Beyond the tip the radius is negative and the normal turns over.
            SurfKind::Cone { r, sin, cos } => Some((e(u) * cos - self.at.z * sin) * if r + v * sin < 0.0 { -hand } else { hand }),
            SurfKind::Sphere { .. } => { let (s, c) = v.sin_cos(); Some((e(u) * c + self.at.z * s) * hand) }
            // So it does on the far side of the axis, where a tube is wider than its ring.
            SurfKind::Torus { major, minor } => { let (s, c) = v.sin_cos(); Some((e(u) * c + self.at.z * s) * if major + minor * c < 0.0 { -hand } else { hand }) }
            SurfKind::Other => {
                let n = |u, v| { let (_, a, b) = self.d1(u, v); a.cross(b).normalized().filter(|_| a.norm() > 1e-9 && b.norm() > 1e-9) };
                n(u, v).or_else(|| { let (u0, u1, v0, v1) = self.raw.bounds(); let c = |a: f64, b: f64, x: f64| if a.is_finite() && b.is_finite() { x + (0.5 * (a + b) - x) * 1e-4 } else { x }; n(c(u0, u1, u), c(v0, v1, v)) })
            }
        }
    }

    pub fn u_breaks(&self, a: f64, b: f64) -> Vec<f64> { let mut v = vec![]; surface_breaks(&self.raw, true, a, b, &mut v); v }
    pub fn v_breaks(&self, a: f64, b: f64) -> Vec<f64> { let mut v = vec![]; surface_breaks(&self.raw, false, a, b, &mut v); v }

    /// Gauss points per span that integrate position times normal exactly, or nearly so.
    pub fn points(&self) -> (usize, usize) {
        match basis_surface(&self.raw) {
            OSurface::Plane(_) => (2, 2),
            OSurface::Cylinder(_) | OSurface::Cone(_) => (8, 3),
            OSurface::Sphere(_) | OSurface::Torus(_) => (8, 8),
            // (with weights it is no polynomial)
            OSurface::BSpline(s) => { let n = |d: i32, w: bool| (2 * d as usize + 1).clamp(if w { 12 } else { 4 }, 16); (n(s.u_degree(), s.is_u_rational()), n(s.v_degree(), s.is_v_rational())) }
            OSurface::Bezier(s) => ((2 * s.u_degree() as usize + 1).clamp(4, 20), (2 * s.v_degree() as usize + 1).clamp(4, 20)),
            OSurface::LinearExtrusion(_) => (10, 3),
            _ => (10, 10),
        }
    }


    /// The normal if a free-form surface is really flat.
    pub fn flat(&self) -> Option<Vec3> {
        let poles = match basis_surface(&self.raw) {
            OSurface::Plane(_) => return self.normal(0.0, 0.0),
            OSurface::BSpline(s) => s.poles(),
            OSurface::Bezier(s) => s.poles(),
            _ => return None,
        };
        let p: Vec<Vec3> = poles.iter().map(|p| put(p, &self.trsf)).collect();
        // The largest triangle that starts at the first point.
        let o = p[0];
        let far = p.iter().map(|q| *q - o).max_by(|a, b| a.norm2().total_cmp(&b.norm2()))?;
        let n = p.iter().map(|q| far.cross(*q - o)).max_by(|a, b| a.norm2().total_cmp(&b.norm2()))?.normalized()?;
        if p.iter().any(|q| (*q - o).dot(n).abs() > 1e-7) { return None; }
        let (u0, u1, v0, v1) = self.raw.bounds();
        let m = self.normal(0.5 * (u0 + u1), 0.5 * (v0 + v1))?;
        Some(if m.dot(n) < 0.0 { -n } else { n })
    }

    /// Axis, radius, and whether the normal leads away from the axis, if a free-form surface is really a cylinder. Programs without
    /// cylinders write round walls and bends this way.
    pub fn round(&self) -> Option<(Vec3, Vec3, f64, bool)> {
        if !matches!(self.kind, SurfKind::Other) { return None; }
        let (u0, u1, v0, v1) = self.raw.bounds();
        if ![u0, u1, v0, v1].iter().all(|x| x.abs() < 1e99) { return None; }
        // four steps between two knots each, as every piece has a formula of its own
        let steps = |a: f64, b: f64, mut l: Vec<f64>| -> Vec<f64> {
            l.retain(|x| *x > a && *x < b);
            l.extend([a, b]);
            l.sort_by(f64::total_cmp);
            let mut v: Vec<f64> = l.windows(2).filter(|w| w[1] > w[0]).flat_map(|w| (0..4).map(move |i| w[0] + (w[1] - w[0]) * (f64::from(i) + 0.5) / 4.0)).collect();
            v.extend([a, b]);
            v
        };
        let (us, vs) = (steps(u0, u1, self.u_breaks(u0, u1)), steps(v0, v1, self.v_breaks(v0, v1)));
        let mut l: Vec<(Vec3, Vec3)> = Vec::with_capacity(us.len() * vs.len());
        let (o, n) = (self.d0(us[0], vs[0]), self.normal(us[0], vs[0])?);
        // most free-form surfaces are soon found to be none
        let mut axis: Option<Vec3> = None;
        for &u in &us { for &v in &vs {
            let m = self.normal(u, v)?;
            if let Some(a) = axis && m.dot(a).abs() > 1e-3 { return None; }
            if axis.is_none() && let c = n.cross(m) && c.norm() > 0.02 { axis = c.normalized(); }
            l.push((self.d0(u, v), m));
        } }
        let axis = l.iter().map(|q| n.cross(q.1)).max_by(|a, b| a.norm2().total_cmp(&b.norm2())).filter(|c| c.norm() > 1e-3)?.normalized()?;
        let across = |v: Vec3| v - axis * v.dot(axis);
        let (p, m) = l.iter().max_by(|a, b| (a.1 - n).norm2().total_cmp(&(b.1 - n).norm2()))?;
        let r = across(*p - o).dot(*m - n) / (*m - n).norm2();
        let c = across(o - n * r);
        let sound = r.abs() > 1e-6 && l.iter().all(|(p, m)| m.dot(axis).abs() < 1e-6 && (across(*p) - c - *m * r).norm() < 1e-6);
        sound.then(|| (c, axis, r.abs(), r > 0.0))
    }

    /// For two forms of one surface: their faces look the same way. `turned` if one face is used
    /// against its surface and the other is not.
    pub fn faces_like(&self, o: &Self, turned: bool) -> bool {
        let hand = |a: &Axes| a.x.cross(a.y).dot(a.z) < 0.0;
        let along = match self.kind { SurfKind::Plane => self.at.x.cross(self.at.y).dot(o.at.x.cross(o.at.y)) > 0.0, _ => hand(&self.at) == hand(&o.at) };
        along != turned
    }

    /// Both lie in one plane, cylinder, cone, sphere or torus, whichever way they face.
    pub fn same(&self, o: &Self) -> bool {
        let (a, b) = (&self.at, &o.at);
        let near = |x: f64, y: f64| (x - y).abs() <= 1e-7;
        let parallel = a.z.cross(b.z).norm() <= 1e-9;
        let d = b.o - a.o;
        match (self.kind, o.kind) {
            (SurfKind::Plane, SurfKind::Plane) => parallel && near(d.dot(a.z), 0.0),
            (SurfKind::Cylinder { r }, SurfKind::Cylinder { r: s }) => parallel && near(r, s) && d.cross(a.z).norm() <= 1e-7,
            (SurfKind::Sphere { r }, SurfKind::Sphere { r: s }) => near(r, s) && d.norm() <= 1e-7,
            (SurfKind::Torus { major, minor }, SurfKind::Torus { major: m, minor: n }) => parallel && near(major, m) && near(minor, n) && d.norm() <= 1e-7,
            (SurfKind::Cone { r, sin, cos }, SurfKind::Cone { r: s, sin: t, cos: c }) => {
                parallel && near(cos, c) && {
                    let (p, q) = (a.o - a.z * (r / sin * cos), b.o - b.z * (s / t * c));
                    // Two cones back to back share tip and axis; the sign tells them apart.
                    p.dist(q) <= 1e-7 && sin * t * a.z.dot(b.z) > 0.0
                }
            }
            _ => false,
        }
    }
}

/// A location of the port. `None` if it does more than turn and shift.
pub fn motion(l: &Location) -> Option<kern_math::Transform> {
    let t = placed(l);
    let [x, y, z] = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)].map(|(x, y, z)| turn(&OVec::new(x, y, z), &t));
    if x.cross(y).dist(z) > 1e-9 || (x.norm() - 1.0).abs() > 1e-9 { return None; }
    Some(kern_math::Transform::from_frame(&kern_math::Frame::new(put(&Pnt::new(0.0, 0.0, 0.0), &t), z, x)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A span comes out of a file. One of a thousand million turns asked for 135 GB, which ends a program.
    #[test]
    fn a_broken_span_takes_no_more_memory_than_a_good_one() {
        for (a, b) in [(0.0, 5e9), (-1e300, 1e300), (0.0, f64::INFINITY), (f64::NEG_INFINITY, f64::INFINITY), (0.0, f64::NAN)] {
            let mut out = Vec::new();
            cuts(a, b, 0.5, &mut out);
            assert!(out.len() <= MOST as usize + 1, "{a} to {b}: {}", out.len());
            assert!(turns(&[0.0, 0.25, 1.0], a, b).len() <= 2 * (MOST as usize + 1), "{a} to {b}");
        }
        let mut out = Vec::new();
        cuts(0.0, 2.0, 0.5, &mut out);
        assert_eq!(out, [0.0, 0.5, 1.0, 1.5, 2.0]);
        assert_eq!(turns(&[0.0, 0.25, 1.0], 0.5, 1.5), [0.25, 1.0, 1.25, 2.0, 2.25, 3.0]);
    }
}
