//! Sketches that solve themselves: lines, arcs and circles drawn roughly, and the rules and sizes that
//! put them in their place. What the rules leave open stays as near to the drawing as it can.
use crate::diag::num;
use crate::drawing::{self, Found, Step};
use crate::flat::{self, Loop};
use crate::kernel::{Cancel, Seg2};
use crate::shape::{Bad, bad, seg_ends, show, sweep_ccw};
use kern_math::{Point2, Vec2};
use std::array::from_fn;
use std::collections::BTreeSet;

/// Something in a sketch, by its number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mark { Point(usize), Line(usize), Round(usize) }

impl Mark {
    pub fn word(self) -> &'static str { match self { Mark::Point(_) => "a point", Mark::Line(_) => "a line", Mark::Round(_) => "a circle or an arc" } }
}

/// `held` points are places that the script gave, not drawn ones: nothing moves them.
struct Pt { at: Point2, held: bool }
struct Line { a: usize, b: usize, help: bool, row: u32 }
/// A circle, or an arc from the first of its ends to the second, counter-clockwise or not.
struct Round { c: usize, r: f64, ends: Option<(usize, usize, bool)>, help: bool, row: u32 }

/// What a rule asks for. Lines and rounds are given by their numbers, points too.
#[derive(Clone, Copy, Debug)]
pub enum Rule {
    /// Two points at the same height.
    Level(usize, usize),
    Upright(usize, usize),
    Together(usize, usize),
    Fix(usize),
    FixRadius(usize),
    OnLine(usize, usize),
    OnRound(usize, usize),
    /// A point halfway between two.
    Middle(usize, usize, usize),
    MiddleArc(usize, usize),
    Parallel(usize, usize),
    Square(usize, usize),
    Inline(usize, usize),
    /// A line and a round.
    Touch(usize, usize),
    /// Two rounds.
    Kiss(usize, usize),
    EqualLines(usize, usize),
    EqualRounds(usize, usize),
    /// Mirror images of each other about a line.
    Alike(usize, usize, usize),
    Dist(usize, usize, f64),
    /// Along x (`false`) or y.
    Along(usize, usize, bool, f64),
    Gap(usize, usize, f64),
    /// Two lines side by side.
    Apart(usize, usize, f64),
    Radius(usize, f64),
    Angle(usize, usize, f64),
}

/// One number that must become zero.
#[derive(Clone, Copy, Debug)]
enum Eq {
    X(usize, usize), Y(usize, usize),
    AtX(usize, f64), AtY(usize, f64),
    /// Distance of a point from a line, positive to its left.
    Off(usize, usize, f64),
    OffMiddle([usize; 2], usize, f64),
    /// Distance of a point from the centre of a round, less its radius.
    Rim(usize, usize),
    MidX([usize; 3]), MidY([usize; 3]),
    /// As far from one point as from another.
    Same(usize, usize, usize),
    /// The sine of the angle between two directions, less that angle.
    Turn([usize; 2], [usize; 2], f64),
    /// The line touches the round, which is on this side of it.
    Touch(usize, usize, f64),
    /// Two centres as far apart as the sum of the radii, or as their difference.
    Kiss(usize, usize, f64, f64),
    Long([usize; 2], [usize; 2]),
    Dist(usize, usize),
    Step(usize, usize, bool, f64),
    Radii(usize, usize),
    Radius(usize),
}

/// An equation and what should come out of it. A size is reached in steps from the drawn one.
struct Equation { eq: Eq, want: f64, sized: bool }

/// A number with its slopes along up to eight unknowns.
#[derive(Clone, Copy)]
struct D { v: f64, g: [f64; 8] }

impl D {
    fn new(v: f64) -> D { D { v, g: [0.0; 8] } }
    fn by(self, k: f64) -> D { D { v: self.v * k, g: self.g.map(|x| x * k) } }
    fn less(self, k: f64) -> D { D { v: self.v - k, ..self } }
    fn sqrt(self) -> D { let r = self.v.max(1e-300).sqrt(); D { v: r, g: self.g.map(|x| x / (2.0 * r)) } }
    fn abs(self) -> D { if self.v < 0.0 { self.by(-1.0) } else { self } }
}
impl std::ops::Add for D { type Output = D; fn add(self, o: D) -> D { D { v: self.v + o.v, g: from_fn(|i| self.g[i] + o.g[i]) } } }
impl std::ops::Sub for D { type Output = D; fn sub(self, o: D) -> D { self + o.by(-1.0) } }
#[allow(clippy::suspicious_arithmetic_impl)] // The rules for slopes.
impl std::ops::Mul for D { type Output = D; fn mul(self, o: D) -> D { D { v: self.v * o.v, g: from_fn(|i| self.g[i] * o.v + self.v * o.g[i]) } } }
#[allow(clippy::suspicious_arithmetic_impl)] // The rules for slopes.
impl std::ops::Div for D { type Output = D; fn div(self, o: D) -> D { D { v: self.v / o.v, g: from_fn(|i| (self.g[i] - self.v / o.v * o.g[i]) / o.v) } } }

type V = [D; 2];
fn sub(a: V, b: V) -> V { [a[0] - b[0], a[1] - b[1]] }
fn dot(a: V, b: V) -> D { a[0] * b[0] + a[1] * b[1] }
fn cross(a: V, b: V) -> D { a[0] * b[1] - a[1] * b[0] }
fn norm(a: V) -> D { dot(a, a).sqrt() }

/// The unknowns that an equation uses.
struct Slots<'a> { x: &'a [f64], points: usize, used: [usize; 8], n: usize }

impl Slots<'_> {
    fn get(&mut self, i: usize) -> D {
        let k = self.used[..self.n].iter().position(|u| *u == i).unwrap_or_else(|| { self.used[self.n] = i; self.n += 1; self.n - 1 });
        let mut d = D::new(self.x[i]);
        d.g[k] = 1.0;
        d
    }
    fn p(&mut self, i: usize) -> V { [self.get(2 * i), self.get(2 * i + 1)] }
    fn r(&mut self, i: usize) -> D { self.get(2 * self.points + i) }
}

/// Unknowns, and equations, above which solving would take too long.
const MOST: usize = 600;
/// How often rules are left out to find those that do not fit together.
const MOST_TRIES: u32 = 150;
/// The last digit that counts, in mm.
const DIGIT: f64 = 1e-9;

/// Where everything is.
pub struct Solved { x: Vec<f64>, points: usize, /// How many ways are left to move.
    pub free: usize, /// What to say about them, if they matter for the shape.
    pub loose: Option<String> }

impl Solved {
    pub fn point(&self, i: usize) -> Point2 { Point2::new(self.x[2 * i], self.x[2 * i + 1]) }
    pub fn radius(&self, i: usize) -> f64 { self.x[2 * self.points + i] }
}

/// The rules that do not fit together: the last one, and those that it is at odds with.
pub struct Clash { pub row: u32, pub with: Vec<u32> }

pub enum Fault { Clash(Clash), Bad(u32, Bad), Stopped }

#[derive(Default)]
pub struct Sketch {
    points: Vec<Pt>,
    lines: Vec<Line>,
    rounds: Vec<Round>,
    rules: Vec<(u32, Rule)>,
    axes: [Option<usize>; 2],
    pub solved: Option<Solved>,
}

impl Sketch {
    pub fn point(&mut self, at: Point2, held: bool) -> usize { self.solved = None; self.points.push(Pt { at, held }); self.points.len() - 1 }

    /// A drawn point: the one that was drawn at this place before, or a new one.
    pub fn spot(&mut self, at: Point2) -> usize { self.drawn_at(at).unwrap_or_else(|| self.point(at, false)) }
    pub fn drawn_at(&self, at: Point2) -> Option<usize> { self.points.iter().position(|p| !p.held && p.at.dist(at) < 1e-9) }

    /// The x axis, or with `true` the y axis.
    pub fn axis(&mut self, y: bool) -> usize {
        if let Some(l) = self.axes[usize::from(y)] { return l; }
        let (a, b) = (self.point(Point2::ZERO, true), self.point(if y { Vec2::new(0.0, 1.0) } else { Vec2::new(1.0, 0.0) }, true));
        self.lines.push(Line { a, b, help: true, row: 0 });
        self.axes[usize::from(y)] = Some(self.lines.len() - 1);
        self.lines.len() - 1
    }

    pub fn line(&mut self, a: usize, b: usize, help: bool, row: u32) -> Result<usize, Bad> {
        if self.points[a].at.dist(self.points[b].at) < 1e-6 { return bad("the line has no length", "draw it roughly as it should be: line([x,y],[x,y])"); }
        self.solved = None;
        self.lines.push(Line { a, b, help, row });
        Ok(self.lines.len() - 1)
    }

    pub fn circle(&mut self, c: usize, r: f64, help: bool, row: u32) -> usize {
        self.solved = None;
        self.rounds.push(Round { c, r, ends: None, help, row });
        self.rounds.len() - 1
    }

    pub fn arc(&mut self, a: usize, mid: Point2, b: usize, help: bool, row: u32) -> Result<usize, Bad> {
        let (p, q) = (self.points[a].at, self.points[b].at);
        let (u, v) = (mid - p, q - p);
        let turn = 2.0 * u.cross(v);
        if turn.abs() < 1e-6 * u.norm() * v.norm() || v.norm() < 1e-6 { return bad("the three points of the arc are in one line", "give a point in the middle that is off the straight line"); }
        let (uu, vv) = (u.dot(u), v.dot(v));
        let c = p + Vec2::new(v.y * uu - u.y * vv, u.x * vv - v.x * uu) * (1.0 / turn);
        let centre = self.point(c, false);
        self.rounds.push(Round { c: centre, r: c.dist(p), ends: Some((a, b, turn > 0.0)), help, row });
        Ok(self.rounds.len() - 1)
    }

    pub fn ends(&self, l: usize) -> [usize; 2] { [self.lines[l].a, self.lines[l].b] }
    pub fn centre(&self, o: usize) -> usize { self.rounds[o].c }
    pub fn arc_ends(&self, o: usize) -> Option<[usize; 2]> { self.rounds[o].ends.map(|e| [e.0, e.1]) }
    pub fn rule(&mut self, row: u32, r: Rule) { self.solved = None; self.rules.push((row, r)); }

    fn drawn(&self) -> Vec<f64> { self.points.iter().flat_map(|p| [p.at.x, p.at.y]).chain(self.rounds.iter().map(|o| o.r)).collect() }

    /// Points that are at one place, by the rules in use.
    fn places(&self, keep: &[bool]) -> Vec<usize> {
        let mut of: Vec<usize> = (0..self.points.len()).collect();
        for (i, (_, r)) in self.rules.iter().enumerate() {
            if let Rule::Together(p, q) = *r && keep[i] { let (a, b) = (of[p], of[q]); for o in &mut of { if *o == b { *o = a; } } }
        }
        of
    }

    /// The equations of these rules. How things lie to each other is taken from the drawing.
    fn equations(&self, keep: &[bool]) -> Vec<Equation> {
        let of = self.places(keep);
        let at = |i: usize| self.points[i].at;
        let ends = |l: usize| self.ends(l);
        let dir = |l: usize| { let [a, b] = ends(l); at(b) - at(a) };
        let left = |p: Point2, l: usize| if dir(l).cross(p - at(ends(l)[0])) < 0.0 { -1.0 } else { 1.0 };
        let turn = |l: usize, m: usize| dir(l).cross(dir(m)).atan2(dir(l).dot(dir(m)));
        // The nearest of the angles that two lines can have, whichever way they were drawn.
        let nearest = |now: f64, all: &[f64]| all.iter().copied().min_by(|a, b| { let off = |x: f64| wrap(x - now).abs(); off(*a).total_cmp(&off(*b)) }).unwrap_or(now);
        let kept = || self.rules.iter().zip(keep).filter(|r| *r.1).map(|r| r.0.1);
        let on_line = |p: usize, l: usize| ends(l).iter().any(|e| of[*e] == of[p]) || kept().any(|r| matches!(r, Rule::OnLine(q, m) if m == l && of[q] == of[p]));
        let on_round = |p: usize, o: usize| self.arc_ends(o).is_some_and(|e| e.iter().any(|e| of[*e] == of[p])) || kept().any(|r| matches!(r, Rule::OnRound(q, m) if m == o && of[q] == of[p]));
        // A point that a round and something else share. There they touch if they have the same direction, which
        // is a better equation than the distance: that one hardly changes near the solution.
        let shared = |o: usize, other: &dyn Fn(usize) -> bool| (0..self.points.len()).find(|p| on_round(*p, o) && other(*p));
        let mut out = vec![];
        let mut add = |eq: Eq, want: Option<f64>| out.push(Equation { eq, want: want.unwrap_or(0.0), sized: want.is_some() });
        for (i, o) in self.rounds.iter().enumerate() { if let Some((a, b, _)) = o.ends { add(Eq::Rim(a, i), None); add(Eq::Rim(b, i), None); } }
        for r in kept() {
            match r {
                Rule::Level(p, q) => add(Eq::Y(p, q), None),
                Rule::Upright(p, q) => add(Eq::X(p, q), None),
                Rule::Together(p, q) => { add(Eq::X(p, q), None); add(Eq::Y(p, q), None); }
                Rule::Fix(p) => { add(Eq::AtX(p, at(p).x), None); add(Eq::AtY(p, at(p).y), None); }
                Rule::FixRadius(o) => add(Eq::Radius(o), Some(self.rounds[o].r)),
                Rule::OnLine(p, l) => add(Eq::Off(p, l, 1.0), None),
                Rule::OnRound(p, o) => add(Eq::Rim(p, o), None),
                Rule::Middle(p, a, b) => { add(Eq::MidX([p, a, b]), None); add(Eq::MidY([p, a, b]), None); }
                Rule::MiddleArc(p, o) => { add(Eq::Rim(p, o), None); if let Some([a, b]) = self.arc_ends(o) { add(Eq::Same(p, a, b), None); } }
                Rule::Parallel(l, m) => add(Eq::Turn(ends(l), ends(m), nearest(turn(l, m), &[0.0, std::f64::consts::PI])), None),
                Rule::Square(l, m) => { let q = std::f64::consts::FRAC_PI_2; add(Eq::Turn(ends(l), ends(m), nearest(turn(l, m), &[q, -q])), None); }
                Rule::Inline(l, m) => for p in ends(m) { add(Eq::Off(p, l, 1.0), None); },
                Rule::Touch(l, o) => {
                    let c = self.centre(o);
                    match shared(o, &|p| on_line(p, l)) {
                        Some(p) => { let q = std::f64::consts::FRAC_PI_2 * -left(at(c), l); add(Eq::Turn(ends(l), [c, p], q), None); }
                        None => add(Eq::Touch(l, o, left(at(c), l)), None),
                    }
                }
                Rule::Kiss(o, k) => {
                    let (c, d) = (self.centre(o), self.centre(k));
                    let (r, s, far) = (self.rounds[o].r, self.rounds[k].r, at(c).dist(at(d)));
                    let outside = (far - r - s).abs() <= (far - (r - s).abs()).abs();
                    match shared(o, &|p| on_round(p, k)) {
                        Some(p) => add(Eq::Turn([c, p], [d, p], if outside { std::f64::consts::PI } else { 0.0 }), None),
                        None => add(if outside { Eq::Kiss(o, k, 1.0, 1.0) } else if r >= s { Eq::Kiss(o, k, 1.0, -1.0) } else { Eq::Kiss(o, k, -1.0, 1.0) }, None),
                    }
                }
                Rule::EqualLines(l, m) => add(Eq::Long(ends(l), ends(m)), None),
                Rule::EqualRounds(o, k) => add(Eq::Radii(o, k), None),
                Rule::Alike(p, q, l) => {
                    add(Eq::OffMiddle([p, q], l, 1.0), None);
                    let (d, [a, b]) = (at(q) - at(p), ends(l));
                    let t = std::f64::consts::FRAC_PI_2 * if (at(b) - at(a)).cross(d) < 0.0 { -1.0 } else { 1.0 };
                    add(Eq::Turn([a, b], [p, q], t), None);
                }
                Rule::Dist(p, q, v) => add(Eq::Dist(p, q), Some(v)),
                Rule::Along(p, q, y, v) => { let d = at(q) - at(p); add(Eq::Step(p, q, y, if (if y { d.y } else { d.x }) < 0.0 { -1.0 } else { 1.0 }), Some(v)); }
                Rule::Gap(p, l, v) => add(Eq::Off(p, l, left(at(p), l)), Some(v)),
                Rule::Apart(l, m, v) => {
                    let [a, b] = ends(m);
                    add(Eq::Turn(ends(l), [a, b], nearest(turn(l, m), &[0.0, std::f64::consts::PI])), None);
                    add(Eq::OffMiddle([a, b], l, left((at(a) + at(b)) * 0.5, l)), Some(v));
                }
                Rule::Radius(o, v) => add(Eq::Radius(o), Some(v)),
                Rule::Angle(l, m, deg) => {
                    let (v, half) = (deg.to_radians(), std::f64::consts::PI);
                    add(Eq::Turn(ends(l), ends(m), nearest(turn(l, m), &[v, -v, v + half, half - v])), Some(0.0));
                }
            }
        }
        out
    }

    /// What is left of an equation, before the size that it should have is taken away. `size` makes angles lengths.
    fn left(&self, eq: Eq, size: f64, s: &mut Slots<'_>) -> D {
        let half = |s: &mut Slots<'_>, [a, b]: [usize; 2]| { let (a, b) = (s.p(a), s.p(b)); [(a[0] + b[0]).by(0.5), (a[1] + b[1]).by(0.5)] };
        let off = |s: &mut Slots<'_>, p: V, l: usize| { let [a, b] = self.ends(l); let (a, b) = (s.p(a), s.p(b)); let d = sub(b, a); cross(d, sub(p, a)) / norm(d) };
        match eq {
            Eq::X(p, q) => s.p(q)[0] - s.p(p)[0],
            Eq::Y(p, q) => s.p(q)[1] - s.p(p)[1],
            Eq::AtX(p, x) => s.p(p)[0].less(x),
            Eq::AtY(p, y) => s.p(p)[1].less(y),
            Eq::Off(p, l, side) => { let p = s.p(p); off(s, p, l).by(side) }
            Eq::OffMiddle(e, l, side) => { let p = half(s, e); off(s, p, l).by(side) }
            Eq::Rim(p, o) => { let d = sub(s.p(p), s.p(self.centre(o))); norm(d) - s.r(o) }
            Eq::MidX([p, a, b]) => { let m = half(s, [a, b]); s.p(p)[0] - m[0] }
            Eq::MidY([p, a, b]) => { let m = half(s, [a, b]); s.p(p)[1] - m[1] }
            Eq::Same(p, a, b) => { let (p, a, b) = (s.p(p), s.p(a), s.p(b)); norm(sub(p, a)) - norm(sub(p, b)) }
            Eq::Turn([a, b], [c, d], t) => {
                let (u, v) = (sub(s.p(b), s.p(a)), sub(s.p(d), s.p(c)));
                let (sin, cos) = t.sin_cos();
                (cross(u, v).by(cos) - dot(u, v).by(sin)).by(size) / (norm(u) * norm(v))
            }
            Eq::Touch(l, o, side) => { let c = s.p(self.centre(o)); off(s, c, l).by(side) - s.r(o).abs() }
            Eq::Kiss(o, k, a, b) => { let d = sub(s.p(self.centre(o)), s.p(self.centre(k))); norm(d) - s.r(o).by(a) - s.r(k).by(b) }
            Eq::Long([a, b], [c, d]) => norm(sub(s.p(b), s.p(a))) - norm(sub(s.p(d), s.p(c))),
            Eq::Dist(p, q) => norm(sub(s.p(q), s.p(p))),
            Eq::Step(p, q, y, side) => { let k = usize::from(y); (s.p(q)[k] - s.p(p)[k]).by(side) }
            Eq::Radii(o, k) => s.r(o) - s.r(k),
            Eq::Radius(o) => s.r(o),
        }
    }

    /// The unknown that each number is, if it is one.
    fn columns(&self) -> (Vec<Option<usize>>, usize) {
        let mut n = 0;
        let held = self.points.iter().flat_map(|p| [p.held; 2]).chain(self.rounds.iter().map(|_| false));
        let of = held.map(|h| (!h).then(|| { n += 1; n - 1 })).collect();
        (of, n)
    }

    /// In a few steps, or in many if that is not enough.
    fn solve(&self, keep: &[bool]) -> Option<Vec<f64>> { self.steps(keep, 8.0).or_else(|| self.steps(keep, 40.0)) }

    fn steps(&self, keep: &[bool], fine: f64) -> Option<Vec<f64>> {
        let mut x = self.drawn();
        let size = self.size();
        let all = self.equations(keep);
        let (col, n) = self.columns();
        // First the rules, then the sizes in steps, so that nothing flips over on a long way.
        let rules: Vec<&Equation> = all.iter().filter(|e| !e.sized).collect();
        let start = |x: &[f64], e: &Equation| self.left(e.eq, size, &mut Slots { x, points: self.points.len(), used: [0; 8], n: 0 }).v;
        let settled = self.settle(&mut x, &rules.iter().map(|e| (e.eq, e.want)).collect::<Vec<_>>(), &col, n, size, 200);
        if !settled { return None; }
        let from: Vec<f64> = all.iter().map(|e| if e.sized { start(&x, e) } else { 0.0 }).collect();
        let far = all.iter().zip(&from).filter(|(e, _)| e.sized).map(|(e, f)| (e.want - f).abs() / size.min(e.want.abs().max(f.abs())).max(DIGIT)).fold(0.0, f64::max);
        let steps = (far * fine).ceil().clamp(1.0, fine * 1.5) as usize;
        for k in 1..=steps {
            let t = k as f64 / steps as f64;
            let now: Vec<(Eq, f64)> = all.iter().zip(&from).map(|(e, f)| (e.eq, if e.sized { f + (e.want - f) * t } else { 0.0 })).collect();
            // A step on the way may fail, the last one not.
            let ok = self.settle(&mut x, &now, &col, n, size, if k == steps { 400 } else { 15 });
            if k == steps && !ok { return None; }
        }
        Some(x)
    }

    fn size(&self) -> f64 {
        let free = || self.points.iter().filter(|p| !p.held);
        let (lo, hi) = free().fold((Point2::new(f64::MAX, f64::MAX), Point2::new(f64::MIN, f64::MIN)), |(a, b), p| (a.min(p.at), b.max(p.at)));
        let across = if lo.x <= hi.x { hi.dist(lo) } else { 0.0 };
        self.rounds.iter().map(|o| 2.0 * o.r).fold(across, f64::max).max(1e-3)
    }

    /// Levenberg and Marquardt's method. What the equations leave open moves as little as it can.
    fn settle(&self, x: &mut [f64], eqs: &[(Eq, f64)], col: &[Option<usize>], n: usize, size: f64, most: u32) -> bool {
        if eqs.is_empty() { return true; }
        let measure = |x: &[f64]| -> (Vec<f64>, Vec<Vec<(usize, f64)>>) {
            eqs.iter().map(|(e, want)| {
                let mut s = Slots { x, points: self.points.len(), used: [0; 8], n: 0 };
                let d = self.left(*e, size, &mut s);
                (d.v - want, (0..s.n).filter_map(|k| Some((col[s.used[k]]?, d.g[k]))).collect())
            }).unzip()
        };
        let total = |r: &[f64]| r.iter().map(|x| x * x).sum::<f64>();
        let (mut r, mut j) = measure(x);
        let order = Order::new(n, &j);
        let (mut damp, mut more) = (1e-3, 2.0);
        let (mut small, mut before) = (0, total(&r));
        for round in 1..=most {
            let worst = r.iter().fold(0.0, |a: f64, b| a.max(b.abs()));
            if !worst.is_finite() { return false; }
            // Two more steps once it is good, for the last digits.
            if worst < 1e-10 * size { small += 1; if small > 2 || worst < 1e-15 * size { break; } damp = LEAST; }
            // It gets no better.
            if round % 20 == 0 { let now = total(&r); if small == 0 && now > 0.95 * before { break; } before = now; }
            let step = order.solve(&j, &r, damp);
            let mut next = x.to_vec();
            for (x, c) in next.iter_mut().zip(col) { if let Some(c) = c { *x -= step[*c]; } }
            let (r2, j2) = measure(&next);
            // How much of what the slopes promise came true.
            let promised = total(&r) - j.iter().zip(&r).map(|(row, r)| (r - row.iter().map(|(c, g)| g * step[*c]).sum::<f64>()).powi(2)).sum::<f64>();
            let gain = (total(&r) - total(&r2)) / promised.max(1e-300);
            if total(&r2) < total(&r) {
                x.copy_from_slice(&next);
                r = r2;
                j = j2;
                damp = (damp * if gain > 0.9 { 0.05 } else { (1.0 - (2.0 * gain - 1.0).powi(3)).max(0.1) }).max(LEAST);
                more = 2.0;
            }
            else if small > 0 { break; }
            else { damp = damp.max(1e-8) * more; more *= 2.0; if damp > 1e9 { break; } }
        }
        r.iter().all(|r| r.abs() < 1e-8 * size)
    }

    /// Solves it, or says what does not fit together.
    pub fn work_out(&mut self, stop: &Cancel) -> Result<(), Fault> {
        if self.solved.is_some() { return Ok(()); }
        let all = vec![true; self.rules.len()];
        let count = self.columns().1.max(self.equations(&all).len());
        if count > MOST { return Err(Fault::Bad(0, (format!("the sketch has {count} unknowns or rules, more than {MOST}"), "make it from several sketches, or repeat a part of it".into()))); }
        let Some(mut x) = self.solve(&all) else { return Err(self.clash(stop).map_or(Fault::Stopped, Fault::Clash)) };
        for v in &mut x { *v = tidy(*v); }
        let (free, loose) = self.freedom(&x);
        let done = Solved { x, points: self.points.len(), free, loose };
        for l in self.lines.iter().filter(|l| l.row > 0) { if done.point(l.a).dist(done.point(l.b)) < 1e-6 { return Err(Fault::Bad(l.row, ("the rules leave this line no length".into(), "leave one of them out, or draw it nearer to the result".into()))); } }
        for (i, o) in self.rounds.iter().enumerate() { if done.radius(i) < 1e-6 { return Err(Fault::Bad(o.row, ("the rules leave this circle or arc no radius".into(), "leave one of them out, or draw it nearer to the result".into()))); } }
        self.solved = Some(done);
        Ok(())
    }

    /// The first rule that cannot be kept with those before it, and which of these it takes to rule it out.
    fn clash(&self, stop: &Cancel) -> Option<Clash> {
        let n = self.rules.len();
        let first = |k: usize| (0..n).map(|i| i < k).collect::<Vec<bool>>();
        let (mut good, mut wrong) = (0, n);
        while wrong - good > 1 { if stop.is_cancelled() { return None; } let k = usize::midpoint(good, wrong); if self.solve(&first(k)).is_some() { good = k; } else { wrong = k; } }
        let mut keep = first(wrong);
        // Those without which it still fails have nothing to do with it. Many at once first.
        let last = wrong.saturating_sub(1);
        let mut many = last.div_ceil(2);
        let mut tries = 0;
        while many > 0 {
            for from in (0..last).step_by(many) {
                let some: Vec<usize> = (from..last.min(from + many)).filter(|i| keep[*i]).collect();
                // Enough of that: what is left is not all to blame, but it is true.
                if some.is_empty() || tries > MOST_TRIES { continue; }
                tries += 1;
                if stop.is_cancelled() { return None; }
                for i in &some { keep[*i] = false; }
                if self.solve(&keep).is_some() { for i in &some { keep[*i] = true; } }
            }
            many /= 2;
        }
        let row = self.rules.get(wrong.wrapping_sub(1)).map_or(0, |r| r.0);
        let mut with: Vec<u32> = (0..last).filter(|i| keep[*i]).map(|i| self.rules[i].0).filter(|r| *r != row).collect();
        with.sort_unstable();
        with.dedup();
        Some(Clash { row, with })
    }

    /// How many ways are left to move, and whether that changes the shape.
    fn freedom(&self, x: &[f64]) -> (usize, Option<String>) {
        let (col, n) = self.columns();
        let size = self.size();
        let mut rows: Vec<Vec<f64>> = self.equations(&vec![true; self.rules.len()]).iter().map(|e| {
            let mut s = Slots { x, points: self.points.len(), used: [0; 8], n: 0 };
            let d = self.left(e.eq, size, &mut s);
            let mut row = vec![0.0; n];
            for k in 0..s.n { if let Some(c) = col[s.used[k]] { row[c] += d.g[k]; } }
            row
        }).collect();
        let base = basis(&mut rows, 1e-6);
        let free = n - base.len();
        if free == 0 { return (0, None); }
        let moves = |i: usize| col[i].is_some_and(|c| 1.0 - base.iter().map(|b| b[c] * b[c]).sum::<f64>() > 1e-6);
        let at = |p: usize| moves(2 * p) || moves(2 * p + 1);
        let r = |o: usize| moves(2 * self.points.len() + o);
        let line = self.lines.iter().filter(|l| !l.help && (at(l.a) || at(l.b))).map(|l| ("line", l.row));
        let round = self.rounds.iter().enumerate().filter(|(i, o)| !o.help && (at(o.c) || r(*i) || o.ends.is_some_and(|e| at(e.0) || at(e.1)))).map(|(_, o)| (if o.ends.is_some() { "arc" } else { "circle" }, o.row));
        let Some((what, row)) = line.chain(round).min_by_key(|m| m.1) else { return (free, None) };
        // Moving and turning everything at once.
        let mid = self.points.iter().enumerate().fold(Point2::ZERO, |a, (i, _)| a + Vec2::new(x[2 * i], x[2 * i + 1])) * (1.0 / self.points.len().max(1) as f64);
        let mut whole: Vec<Vec<f64>> = (0..3).map(|k| {
            let mut g = vec![0.0; n];
            for i in 0..self.points.len() {
                let v = match k { 0 => [1.0, 0.0], 1 => [0.0, 1.0], _ => [-(x[2 * i + 1] - mid.y) / size, (x[2 * i] - mid.x) / size] };
                for (d, v) in v.iter().enumerate() { if let Some(c) = col[2 * i + d] { g[c] = *v; } }
            }
            let long = g.iter().map(|x| x * x).sum::<f64>().sqrt().max(1e-9);
            // What of it the rules forbid.
            base.iter().map(|b| b.iter().zip(&g).map(|(b, g)| b * g).sum::<f64>() / long).collect()
        }).collect();
        let rigid = 3 - basis(&mut whole, 1e-6).len();
        let ways = if free == 1 { "in 1 way".into() } else { format!("in {free} ways") };
        Some(if rigid >= free { "the drawing as a whole can still move, so it stays where it was drawn".into() } else if rigid > 0 { format!("the sketch can still move {ways}, also as a whole; what is open stays as it was drawn") } else { format!("the sketch can still move {ways}, such as the {what} of line {row}; what is open stays as it was drawn") }).map_or((free, None), |t| (free, Some(t)))
    }

    /// The outlines, with their holes.
    pub fn outlines(&self) -> Result<Vec<(Loop, Vec<Loop>)>, Bad> {
        let Some(s) = &self.solved else { return bad("the sketch is not solved", "report this script as a bug") };
        self.crossed(s)?;
        let mut f = Found::default();
        for l in self.lines.iter().filter(|l| !l.help) { f.open.push(vec![Step { a: s.point(l.a), b: s.point(l.b), bulge: 0.0 }]); }
        for (i, o) in self.rounds.iter().enumerate().filter(|(_, o)| !o.help) {
            let c = s.point(o.c);
            match o.ends {
                None => f.circle(c, s.radius(i)),
                Some((a, b, ccw)) => {
                    let (a, b) = (s.point(a), s.point(b));
                    let turn = if ccw { sweep_ccw(a, b, c) } else { -sweep_ccw(b, a, c) };
                    f.open.push(vec![Step { a, b, bulge: (turn / 4.0).tan() }]);
                }
            }
        }
        drawing::closed_only(f).map_err(|open| match open {
            Some((p, q)) => (format!("the outline is open between {} and {}", show(p), show(q)), "make the ends meet with together(p,q), or draw what is only a guide with help=True".into()),
            None => ("there is no closed outline in the sketch".into(), "draw lines, arcs or circles that close".into()),
        })
    }

    fn sides(&self, s: &Solved) -> Vec<(u32, Seg2)> {
        let line = self.lines.iter().filter(|l| !l.help).map(|l| (l.row, Seg2::Line { a: s.point(l.a), b: s.point(l.b) }));
        let round = self.rounds.iter().enumerate().filter(|(_, o)| !o.help).map(|(i, o)| {
            let center = s.point(o.c);
            (o.row, match o.ends { None => Seg2::Circle { center, r: s.radius(i), ccw: true }, Some((a, b, ccw)) => Seg2::Arc { a: s.point(a), b: s.point(b), center, ccw } })
        });
        line.chain(round).collect()
    }

    /// Outlines may meet at ends only.
    fn crossed(&self, s: &Solved) -> Result<(), Bad> {
        let all = self.sides(s);
        let end = |s: &Seg2, p: Point2| seg_ends(s).is_some_and(|e| e.0.dist(p) < 1e-6 || e.1.dist(p) < 1e-6);
        for (i, (row, a)) in all.iter().enumerate() {
            for (other, b) in &all[..i] {
                let Some(p) = flat::meet(a, b).into_iter().find(|p| !(end(a, *p) && end(b, *p))) else { continue };
                return bad(format!("what lines {other} and {row} draw meets at {}, away from the ends", show(p)), "outlines may only meet at their ends: end one of them there, or draw it with help=True");
            }
        }
        Ok(())
    }

    /// How long an arc or a circle is.
    pub fn long(&self, o: usize) -> f64 {
        let Some(s) = &self.solved else { return 0.0 };
        let c = s.point(self.rounds[o].c);
        s.radius(o) * match self.rounds[o].ends { None => std::f64::consts::TAU, Some((a, b, true)) => sweep_ccw(s.point(a), s.point(b), c), Some((a, b, false)) => sweep_ccw(s.point(b), s.point(a), c) }
    }

    /// Which ends of two lines or arcs are mirror images of each other, as drawn.
    pub fn pairs(&self, [a, b]: [usize; 2], [c, d]: [usize; 2], l: usize) -> [Rule; 2] {
        let at = |i: usize| self.points[i].at;
        let [p, q] = self.ends(l).map(at);
        let u = (q - p) * (1.0 / q.dist(p));
        let image = |i: usize| { let v = at(i) - p; p + u * (2.0 * v.dot(u)) - v };
        let (x, y) = (image(a), image(b));
        if x.dist(at(c)) + y.dist(at(d)) <= x.dist(at(d)) + y.dist(at(c)) { [Rule::Alike(a, c, l), Rule::Alike(b, d, l)] } else { [Rule::Alike(a, d, l), Rule::Alike(b, c, l)] }
    }

    pub fn summary(&self) -> String {
        let count = |n: usize, what: &str| (n > 0).then(|| format!("{n} {what}{}", if n == 1 { "" } else { "s" }));
        let arcs = self.rounds.iter().filter(|o| o.ends.is_some()).count();
        let parts: Vec<String> = [count(self.lines.iter().filter(|l| l.row > 0).count(), "line"), count(arcs, "arc"), count(self.rounds.len() - arcs, "circle")].into_iter().flatten().collect();
        let free = self.solved.as_ref().map_or(0, |s| s.free);
        format!("sketch of {}, {}", if parts.is_empty() { "nothing".into() } else { parts.join(", ") }, match free { 0 => "nothing can move".into(), 1 => "can move in 1 way".into(), n => format!("can move in {n} ways") })
    }

    pub fn describe(&self, m: Mark) -> String {
        let Some(s) = &self.solved else { return m.word().into() };
        match m {
            Mark::Point(p) => show(s.point(p)),
            Mark::Line(l) => { let [a, b] = self.ends(l).map(|p| s.point(p)); format!("line {}..{}, len {}", show(a), show(b), num(a.dist(b))) }
            Mark::Round(o) => format!("{} around {}, r {}", if self.rounds[o].ends.is_some() { "arc" } else { "circle" }, show(s.point(self.centre(o))), num(s.radius(o))),
        }
    }
}

/// Between -half a turn and half a turn.
fn wrap(a: f64) -> f64 { let t = std::f64::consts::TAU; a - (a / t).round() * t }

/// 40 and not 39.9999999998. What is no such number keeps nearly all its digits.
fn tidy(x: f64) -> f64 { let r = (x * 1e3).round() / 1e3; (if (x - r).abs() < DIGIT { r } else { (x * 1e11).round() / 1e11 }) + 0.0 }

/// The least damping, which decides what does not move where the equations leave a choice.
const LEAST: f64 = 1e-10;

/// The order in which the unknowns are best eliminated: those with the fewest neighbours first, so that
/// most of the numbers stay 0.
struct Order { n: usize, /// Each with those that come after it and depend on it.
    steps: Vec<(usize, Vec<usize>)> }

impl Order {
    fn new(n: usize, rows: &[Vec<(usize, f64)>]) -> Order {
        let mut near = vec![BTreeSet::new(); n];
        for r in rows { for (a, _) in r { near[*a].extend(r.iter().map(|b| b.0).filter(|b| b != a)); } }
        let mut left: Vec<usize> = (0..n).collect();
        let mut steps = vec![];
        while let Some(i) = (0..left.len()).min_by_key(|i| near[left[*i]].len()) {
            let k = left.swap_remove(i);
            let next: Vec<usize> = std::mem::take(&mut near[k]).into_iter().collect();
            for a in &next { near[*a].remove(&k); near[*a].extend(next.iter().filter(|b| *b != a)); }
            steps.push((k, next));
        }
        Order { n, steps }
    }

    /// Solves `(Jt J + damp) x = Jt r` by Cholesky's method.
    fn solve(&self, j: &[Vec<(usize, f64)>], r: &[f64], damp: f64) -> Vec<f64> {
        let n = self.n;
        let (mut a, mut x) = (vec![0.0; n * n], vec![0.0; n]);
        for (row, r) in j.iter().zip(r) { for (i, g) in row { x[*i] += g * r; for (k, h) in row { a[i * n + k] += g * h; } } }
        for i in 0..n { a[i * n + i] += damp; }
        for (k, next) in &self.steps {
            let p = a[k * n + k].max(damp * 0.5);
            a[k * n + k] = p;
            for i in next {
                let f = a[i * n + k] / p;
                if f == 0.0 { continue; }
                x[*i] -= f * x[*k];
                for m in next { a[i * n + m] -= f * a[k * n + m]; }
            }
        }
        for (k, next) in self.steps.iter().rev() { x[*k] = (x[*k] - next.iter().map(|m| a[k * n + m] * x[*m]).sum::<f64>()) / a[k * n + k]; }
        x
    }
}

/// Directions of length 1, square to each other, that make up all the rows. The longest that is left comes first.
fn basis(rows: &mut Vec<Vec<f64>>, least: f64) -> Vec<Vec<f64>> {
    let long = |r: &[f64]| r.iter().map(|x| x * x).sum::<f64>().sqrt();
    for r in rows.iter_mut() { let l = long(r); if l > 1.0 { r.iter_mut().for_each(|x| *x /= l); } }
    let mut out: Vec<Vec<f64>> = vec![];
    while let Some((i, l)) = rows.iter().enumerate().map(|(i, r)| (i, long(r))).max_by(|a, b| a.1.total_cmp(&b.1)) {
        if l < least { break; }
        let mut q = rows.swap_remove(i);
        for o in &out { let d: f64 = q.iter().zip(o).map(|(a, b)| a * b).sum(); q.iter_mut().zip(o).for_each(|(a, b)| *a -= d * b); }
        let l = long(&q);
        if l < least { continue; }
        q.iter_mut().for_each(|x| *x /= l);
        for r in rows.iter_mut() { let d: f64 = r.iter().zip(&q).map(|(a, b)| a * b).sum(); if d != 0.0 { r.iter_mut().zip(&q).for_each(|(a, b)| *a -= d * b); } }
        out.push(q);
    }
    out
}
