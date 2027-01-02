//! Rounds whose radius changes along a smooth run of edges.
//!
//! In every plane square to the run the round is an arc of a circle that touches both faces. With `P` the edge,
//! `v` and `w` the ways into its two faces, square to it, and `r` the radius there, that arc has the poles
//! `P + k r v`, `P` and `P + k r w`. The weights do not depend on the radius, so along the edge the poles are all
//! there is to find: beside a straight edge they are the polynomials of the radius itself, elsewhere splines that
//! follow them to 1e-8.
//!
//! This holds where both faces go straight on along `v` and `w`: flat faces, walls that stand square on them, round
//! or free-form, and cones. The faces around are bounded anew and the round is put between them; no Boolean takes
//! part. An open run ends on flat faces, which may lean.
use crate::body::{Body, Tags, all, children};
use crate::fail::{Explain, Res, note};
use crate::fit;
use crate::geom::{Curve, CurveKind, SurfKind, at, gauss, pnt};
use crate::grow::solid;
use crate::measure::{Skin, onwards};
use crate::profile;
use kern_math::{Vec2, Vec3};
use kern_script::kernel::{Bend, KernelError, Law};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, HCurve2d, Line2d};
use occt_geom::{BSplineCurve, BSplineSurface, BezierCurve, Curve as OCurve, Surface};
use occt_gp::{Dir2d, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex, top_exp};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

const WHAT: &str = "the round cannot be built";
const TOL: f64 = 1e-7;
/// How close splines come to what they stand for.
const CLOSE: f64 = 1e-9;
/// The shortest edge that is left.
const SHORT: f64 = 1e-6;

/// Why there is no such round.
pub enum Stop {
    /// A smaller one may do.
    Big(String),
    /// Not on these edges, whatever the size.
    Never(String),
    Other(KernelError),
}

impl From<KernelError> for Stop { fn from(e: KernelError) -> Self { Stop::Other(e) } }

type Out<T> = Result<T, Stop>;

fn never<T>(why: impl Into<String>) -> Out<T> { Err(Stop::Never(why.into())) }
fn big<T>(why: impl Into<String>) -> Out<T> { Err(Stop::Big(why.into())) }

/// The radius by the place on the run, as pieces of cubic polynomials with their values and slopes at the ends.
struct Radius { x: Vec<f64>, r: Vec<f64>, d: Vec<f64>, smooth: bool }

impl Radius {
    fn of(law: &Law, closed: bool) -> Self {
        let (x, r): (Vec<f64>, Vec<f64>) = law.at.iter().map(|p| (p[0], p[1])).unzip();
        let n = x.len();
        let slope = |i: usize| (r[i + 1] - r[i]) / (x[i + 1] - x[i]);
        // Between a rise and a fall it is level. Elsewhere the slope is a mean of both sides that never lets it swing over.
        let mean = |(h0, s0): (f64, f64), (h1, s1): (f64, f64)| if s0 * s1 <= 0.0 { 0.0 } else { let (a, b) = (2.0 * h1 + h0, h1 + 2.0 * h0); (a + b) / (a / s0 + b / s1) };
        let side = |i: usize| (x[i + 1] - x[i], slope(i));
        let mut d: Vec<f64> = (0..n).map(|i| if i == 0 || i == n - 1 { 0.0 } else { mean(side(i - 1), side(i)) }).collect();
        if closed && n > 2 { d[0] = mean(side(n - 2), side(0)); d[n - 1] = d[0]; }
        Self { x, r, d, smooth: law.smooth }
    }

    /// The value and the slope. Beyond the ends a smooth one stays as it is, a straight one goes on.
    fn at(&self, x: f64) -> f64 {
        let n = self.x.len();
        if self.smooth && x <= self.x[0] { return self.r[0]; }
        if self.smooth && x >= self.x[n - 1] { return self.r[n - 1]; }
        let i = (1..n - 1).take_while(|i| self.x[*i] <= x).count();
        let (h, a, b) = (self.x[i + 1] - self.x[i], self.r[i], self.r[i + 1]);
        let t = (x - self.x[i]) / h;
        if !self.smooth { return a + (b - a) * t; }
        let (p, q) = (self.d[i] * h, self.d[i + 1] * h);
        a + t * (p + t * (3.0 * (b - a) - 2.0 * p - q + t * (p + q - 2.0 * (b - a))))
    }

    /// The places between the ends where it is another polynomial.
    fn inner(&self) -> &[f64] { &self.x[1..self.x.len() - 1] }
}

/// An edge of a run.
struct Link { edge: usize, rev: bool, faces: [usize; 2] }

struct Run { links: Vec<Link>, closed: bool }

/// The smooth runs that the chosen edges belong to. Open ones start at the lower, left or front end, closed ones with
/// the first chosen edge at that end of it.
fn runs(b: &Body, chosen: &[usize]) -> Res<Vec<Run>> {
    let ends = |i: usize| -> Res<[Vertex; 2]> { let (a, z) = top_exp::vertices(b.edge(i)?, false); Ok([a, z]) };
    let same = |a: &Vertex, b: &Vertex| a.as_shape().is_same(b.as_shape());
    let mut out: Vec<Run> = vec![];
    for i in chosen {
        if out.iter().any(|r| r.links.iter().any(|l| l.edge == *i)) { continue; }
        let sides = &b.parts.edges[*i].sides;
        let [s, t] = &sides[..] else { return Err(KernelError::failed(WHAT)) };
        let mut links = std::collections::VecDeque::from([Link { edge: *i, rev: false, faces: [s.face, t.face] }]);
        let first = ends(*i)?;
        let (mut from, mut to) = (first[0].clone(), first[1].clone());
        let mut closed = same(&from, &to);
        if !closed {
            for (j, last, faces) in onwards(b, &[*i])? {
                let on = |f: usize| faces.iter().find(|x| x.0 == f).map(|x| x.1);
                let e = ends(j)?;
                // Beyond the last edge or before the first one.
                let back = links.back().is_some_and(|l| l.edge == last) && e.iter().any(|v| same(v, &to));
                let l = if back { links.back() } else { links.front() }.because(WHAT)?;
                let (Some(p), Some(q)) = (on(l.faces[0]), on(l.faces[1])) else { return Err(KernelError::failed(WHAT)) };
                if back {
                    let rev = same(&e[1], &to);
                    to = e[usize::from(!rev)].clone();
                    links.push_back(Link { edge: j, rev, faces: [p, q] });
                } else {
                    let rev = same(&e[0], &from);
                    from = e[usize::from(rev)].clone();
                    links.push_front(Link { edge: j, rev, faces: [p, q] });
                }
            }
            closed = same(&from, &to);
        }
        let mut links: Vec<Link> = links.into();
        let turn = if closed {
            while links[0].edge != *i { links.rotate_left(1); }
            let c = Curve::of(b.edge(*i)?).because(WHAT)?;
            !up(c.d0(c.b) - c.d0(c.a), c.d1(c.a).1)
        } else { let (p, q) = (at(&bt::pnt(&from)), at(&bt::pnt(&to))); !up(q - p, Vec3::ZERO) };
        if turn {
            links.reverse();
            if closed { links.rotate_right(1); }
            for l in &mut links { l.rev = !l.rev; }
        }
        out.push(Run { links, closed });
    }
    Ok(out)
}

/// Whether a way goes up, or right, or back. Where it comes back to its start the direction there decides.
fn up(way: Vec3, start: Vec3) -> bool {
    let sign = |d: Vec3| [d.z, d.x, d.y].into_iter().find(|x| x.abs() > 1e-6).map(|x| x > 0.0);
    sign(way).or_else(|| sign(start)).unwrap_or(true)
}

/// A piece of a run on one edge. Its parameter grows along the run: by the length on straight and round edges, by the
/// edge's own parameter on others.
struct Part { link: usize, c: Curve, rev: bool, sides: [Side; 2], p: [f64; 2], long: Vec<(f64, f64)>, before: f64, unit: f64, whole: f64, breaks: Vec<f64> }

/// One of the two faces beside an edge.
#[derive(Clone)]
struct Side { face: usize, skin: Arc<Skin>, edge: Edge, reversed: bool, /// Which way the second parameter of the face goes, away from the edge.
    way: f64 }

/// Where a part is at a parameter: the point, the direction, and the ways into both faces.
struct Spot { p: Vec3, t: Vec3, speed: f64, into: [Vec3; 2] }

impl Part {
    fn own(&self, p: f64) -> f64 { if self.rev { self.c.b - p / self.unit } else { self.c.a + p / self.unit } }

    fn straight(&self) -> bool { matches!(self.c.kind, CurveKind::Line { .. }) }

    fn spot(&self, p: f64) -> Option<Spot> {
        let t = self.own(p);
        let (q, d) = self.c.d1(t);
        let d = if self.rev { -d } else { d } / self.unit;
        let dir = d.normalized()?;
        let t = if self.straight() { self.own(0.5 * (self.p[0] + self.p[1])) } else { t };
        let mut into = [Vec3::ZERO; 2];
        for (k, s) in self.sides.iter().enumerate() {
            let uv = s.uv(t)?;
            let w = s.skin.normal(uv.x, uv.y)?.cross(if s.reversed != self.rev { -dir } else { dir });
            into[k] = w.normalized()?;
        }
        Some(Spot { p: q, t: dir, speed: d.norm(), into })
    }

    /// The length from the start of the run, as a part of the whole of it.
    fn place(&self, p: f64) -> f64 {
        if self.long.is_empty() { return (self.before + p) / self.whole; }
        let (q, l) = *self.long.iter().rev().find(|x| x.0 <= p).unwrap_or(&self.long[0]);
        (self.before + l + self.length(q, p)) / self.whole
    }

    fn length(&self, a: f64, b: f64) -> f64 { let h = 0.5 * (b - a); gauss(16).iter().map(|(x, w)| w * h * self.c.d1(self.own(a + h * (1.0 + x))).1.norm() / self.unit).sum() }

    /// The parameter at a place of the run.
    fn find(&self, x: f64) -> f64 {
        if self.long.is_empty() { return x * self.whole - self.before; }
        let (mut a, mut b) = (self.p[0], self.p[1]);
        for _ in 0..60 { let m = 0.5 * (a + b); if self.place(m) < x { a = m } else { b = m } }
        0.5 * (a + b)
    }
}

impl Side {
    fn uv(&self, t: f64) -> Option<Vec2> { self.skin.uv_at(&self.edge, self.reversed, t) }
}

/// A place of the run between two parts, or an end.
struct Post { on: [Vertex; 2], section: Edge }

/// What is new, by the places of old faces and edges.
#[derive(Default)]
struct New {
    /// What an edge of the run is on each of its faces, along the edge.
    rims: HashMap<(usize, usize), Vec<Edge>>,
    /// How far edges are cut short, by the edge and its end.
    cut: HashMap<(usize, bool), Vertex>,
    /// The section that takes the place of a vertex on a face.
    closing: Vec<(usize, Vertex, Edge)>,
    rounds: Vec<Shape>,
}

struct Whole<'a> { b: &'a Body, edges: Vec<Edge>, map: IndexedMapOfShape, skins: Vec<Arc<Skin>> }

impl<'a> Whole<'a> {
    fn of(b: &'a Body) -> Res<Self> {
        let edges: Vec<Edge> = all(&b.shape, ShapeEnum::Edge).into_iter().map(|e| Edge::from_shape_unchecked(e).oriented(Orientation::Forward)).collect();
        let mut map = IndexedMapOfShape::new();
        for e in &edges { map.add(e.as_shape()); }
        Ok(Self { b, edges, map, skins: b.parts.faces.iter().map(|f| Skin::of(f).map(Arc::new)).collect::<Res<_>>()? })
    }
    fn index(&self, e: &Shape) -> Option<usize> { self.map.find_index(e).checked_sub(1) }
    fn ends(&self, e: usize) -> [Vertex; 2] { let (a, b) = top_exp::vertices(&self.edges[e], false); [a, b] }
    fn at(&self, v: &Vertex) -> Vec<usize> { (0..self.edges.len()).filter(|e| self.ends(*e).iter().any(|w| w.as_shape().is_same(v.as_shape()))).collect() }
    fn faces_at(&self, e: usize) -> Vec<usize> { (0..self.b.parts.faces.len()).filter(|f| children(self.b.parts.faces[*f].as_shape()).iter().any(|w| children(w).iter().any(|x| x.is_same(self.edges[e].as_shape())))).collect() }
    fn near(&self, v: &Vertex) -> String { crate::grow::say(at(&bt::pnt(v))) }
}

/// A smooth run of edges as a radius that changes sees it: where it starts, which way it goes, and how long it is.
pub struct Course { pub closed: bool, /// In their order along the run.
    pub edges: Vec<usize>, pub len: f64, parts: Vec<Part>, inner: bool }

/// A place of a run.
pub struct Stand { pub at: Vec3, pub along: Vec3, /// Into both faces, square to the edge.
    pub into: [Vec3; 2], /// Halfway between the faces, on the side without material.
    pub out: Vec3 }

impl Course {
    /// The place at a part of the length, from 0 to 1.
    pub fn at(&self, x: f64) -> Option<Stand> {
        let p = self.parts.iter().find(|p| x <= p.place(p.p[1])).or(self.parts.last())?;
        let s = p.spot(p.find(x).clamp(p.p[0], p.p[1]))?;
        let open = (s.into[0] + s.into[1]).normalized().unwrap_or(s.into[0]);
        Some(Stand { at: s.p, along: s.t, into: s.into, out: if self.inner { open } else { -open } })
    }

    /// The part of the length that comes closest to a point.
    pub fn near(&self, q: Vec3) -> f64 {
        let mut best = (f64::INFINITY, 0.0);
        for p in &self.parts {
            let t = |p: &Part, t: f64| if p.rev { (p.c.b - t) * p.unit } else { (t - p.c.a) * p.unit };
            let x = foot(&p.c, q).clamp(p.c.a, p.c.b);
            let d = p.c.d0(x).dist(q);
            if d < best.0 { best = (d, p.place(t(p, x))); }
        }
        best.1.clamp(0.0, 1.0)
    }
}

/// The smooth runs that edges belong to.
pub fn courses(b: &Body, edges: &[usize]) -> Res<Vec<Course>> {
    crate::tri::plain(b)?;
    let (w, info) = (Whole::of(b)?, b.edges()?);
    let plain = Radius { x: vec![0.0, 1.0], r: vec![1.0; 2], d: vec![0.0; 2], smooth: true };
    runs(b, edges)?.into_iter().map(|r| {
        let parts = parts(&w, &r, &plain).map_err(|e| match e { Stop::Other(e) => e, Stop::Big(m) | Stop::Never(m) => KernelError::failed(m) })?;
        Ok(Course { inner: info[r.links[0].edge].bend == Bend::Concave, closed: r.closed, edges: r.links.iter().map(|l| l.edge).collect(), len: parts.first().map_or(0.0, |p| p.whole), parts })
    }).collect()
}

/// Rounds the runs that the edges belong to. The law may be another one for a run that comes back to its start.
pub fn swell(b: &Body, edges: &[usize], law: &(dyn Fn(bool) -> Law + Sync), feature: u32) -> Out<Body> {
    let w = Whole::of(b)?;
    let (info, runs) = (b.edges()?, runs(b, edges)?);
    let mut met: Vec<Vertex> = vec![];
    for r in runs.iter().filter(|r| !r.closed) {
        let (a, z) = (&r.links[0], &r.links[r.links.len() - 1]);
        let ends = |l: &Link| -> Res<[Vertex; 2]> { let (p, q) = top_exp::vertices(b.edge(l.edge)?, false); Ok(if l.rev { [q, p] } else { [p, q] }) };
        for v in [&ends(a)?[0], &ends(z)?[1]] {
            if met.iter().any(|m| m.as_shape().is_same(v.as_shape())) { return never(format!("two of these rounds meet at the corner near {}", w.near(v))); }
            met.push(v.clone());
        }
    }
    let mut new = New::default();
    for r in &runs {
        if r.links.iter().any(|l| info[l.edge].bend != info[r.links[0].edge].bend) { return never("these edges go over from an outer corner into an inner one"); }
        around(&w, r, &law(r.closed), info[r.links[0].edge].bend == Bend::Concave, &mut new)?;
    }
    Ok(assemble(&w, &runs, new, feature)?)
}

/// The parts of a run in order.
fn parts(w: &Whole, run: &Run, radius: &Radius) -> Out<Vec<Part>> {
    let mut out: Vec<Part> = vec![];
    let mut before = 0.0;
    for (k, l) in run.links.iter().enumerate() {
        let e = w.b.edge(l.edge)?;
        let c = Curve::of(e).because(WHAT)?;
        let unit = match c.kind { CurveKind::Line { d, .. } => d.norm(), CurveKind::Circle { r, .. } => r, _ => 1.0 };
        let sides = l.faces.map(|f| {
            let s = w.b.parts.edges[l.edge].sides.iter().find(|s| s.face == f)?;
            Some(Side { face: f, skin: w.skins[f].clone(), edge: e.clone(), reversed: s.reversed, way: 0.0 })
        });
        let [Some(x), Some(y)] = sides else { return never("the same face lies on both sides of an edge") };
        if x.face == y.face { return never("the same face lies on both sides of an edge"); }
        let end = (c.b - c.a) * unit;
        let mut p = Part { link: k, rev: l.rev, sides: [x, y], p: [0.0, end], long: vec![], before, unit, whole: 1.0, breaks: vec![], c };
        let own: Vec<f64> = { let mut v: Vec<f64> = p.c.breaks().iter().map(|t| if p.rev { (p.c.b - t) * unit } else { (t - p.c.a) * unit }).collect(); v.sort_by(f64::total_cmp); v };
        if !matches!(p.c.kind, CurveKind::Line { .. } | CurveKind::Circle { .. }) {
            let mut l = 0.0;
            for q in own.windows(2) { for i in 0..4 { let (a, b) = (q[0] + (q[1] - q[0]) * f64::from(i) / 4.0, q[0] + (q[1] - q[0]) * f64::from(i + 1) / 4.0); p.long.push((a, l)); l += p.length(a, b); } }
            before += l;
        } else { before += end; }
        p.breaks = own;
        out.push(p);
    }
    for p in &mut out { p.whole = before; }
    // Where the radius has a kink a new face begins, and an edge that closes on itself has two.
    let mut cut = vec![];
    for p in out {
        let e = 1e-6 * (p.p[1] - p.p[0]);
        let inner: Vec<f64> = radius.inner().iter().filter(|x| p.place(p.p[0]) < **x && **x < p.place(p.p[1])).map(|x| p.find(*x)).filter(|q| *q > p.p[0] + e && *q < p.p[1] - e).collect();
        let mut at = if radius.smooth { vec![] } else { inner.clone() };
        if at.is_empty() && run.links.len() == 1 && run.closed { at.push(0.5 * (p.p[0] + p.p[1])); }
        let ends: Vec<f64> = [p.p[0]].into_iter().chain(at).chain([p.p[1]]).collect();
        for q in ends.windows(2) {
            let mut breaks: Vec<f64> = p.breaks.iter().chain(&inner).copied().filter(|x| *x > q[0] + e && *x < q[1] - e).chain([q[0], q[1]]).collect();
            breaks.sort_by(f64::total_cmp);
            breaks.dedup_by(|a, b| (*a - *b).abs() < e);
            cut.push(Part { p: [q[0], q[1]], breaks, c: p.c.clone(), sides: p.sides.clone(), long: p.long.clone(), ..p });
        }
    }
    Ok(cut)
}

/// The angle between the faces as `k` for the setback and the weight in the middle; also finds which way the faces go on.
fn lean(p: &mut Part, most: f64) -> Out<(f64, f64)> {
    let mut found: Option<(f64, f64)> = None;
    for i in 0..=16 {
        let q = p.p[0] + (p.p[1] - p.p[0]) * f64::from(i) / 16.0;
        let s = p.spot(q).because(WHAT)?;
        let half = 0.5 * s.into[0].dot(s.into[1]).clamp(-1.0, 1.0).acos();
        let now = (1.0 / half.tan(), half.sin());
        match found { None => found = Some(now), Some(f) if (f.1 - now.1).abs() > 1e-9 || (f.0 - now.0).abs() > 1e-8 * (1.0 + f.0) => return never("the angle between the faces changes along the edge"), _ => {} }
        let t = p.own(q);
        for (k, side) in p.sides.iter_mut().enumerate() {
            if matches!(side.skin.surf.kind, SurfKind::Plane) { continue; }
            let uv = side.uv(t).because(WHAT)?;
            let off = |way: f64, d: f64| side.skin.surf.d0(uv.x, uv.y + way * d).dist(s.p + s.into[k] * d);
            if side.way == 0.0 { side.way = if off(1.0, 1.0) < off(-1.0, 1.0) { 1.0 } else { -1.0 }; }
            if off(side.way, now.0 * most).max(off(side.way, 0.5 * now.0 * most)) > 1e-6 { return never("a face beside the edge is bent away from it"); }
        }
    }
    found.ok_or(Stop::Other(KernelError::failed(WHAT)))
}

/// What a part of the round needs to be drawn.
struct Strip<'a> { part: &'a Part, radius: &'a Radius, k: f64, mid: f64 }

impl Strip<'_> {
    fn r(&self, p: f64) -> f64 { self.radius.at(self.part.place(p)) }
    /// The poles of the arc.
    fn row(&self, p: f64) -> Option<[Vec3; 3]> { let s = self.part.spot(p)?; let d = self.k * self.r(p); Some([s.p + s.into[0] * d, s.p, s.p + s.into[1] * d]) }
    fn at(&self, p: f64, s: f64) -> Option<Vec3> {
        let [a, m, b] = self.row(p)?;
        let (x, y, z) = ((1.0 - s) * (1.0 - s), 2.0 * s * (1.0 - s) * self.mid, s * s);
        Some((a * x + m * y + b * z) / (x + y + z))
    }
}

/// The end of an open run on a flat face.
struct End { post: Post, /// Where the contacts end, and the section on the round if it is not square.
    at: [f64; 2], leans: Option<HCurve2d>, reach: [f64; 2] }

fn curve2(s: fit::Spline) -> Res<HCurve2d> { Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(s.poles.iter().map(|p| Pnt2d::new(p.x, p.y)).collect(), s.knots.at, s.knots.times, fit::DEGREE as i32, false).because(WHAT)?))) }

fn arc(row: [Vec3; 3], mid: f64, on: &[Vertex; 2]) -> Res<Edge> {
    let c = BezierCurve::new_rational(row.map(pnt).to_vec(), vec![1.0, mid, 1.0]).because(WHAT)?;
    profile::edge(OCurve::Bezier(c), &on[0], &on[1], 0.0, 1.0)
}

/// Where the round at an end of the run meets the flat face there.
fn finish(w: &Whole, s: &Strip, last: bool, v: &Vertex, new: &mut New) -> Out<End> {
    let part = s.part;
    let p = part.p[usize::from(last)];
    let here = w.at(v);
    let mine = w.index(part.sides[0].edge.as_shape()).because(WHAT)?;
    let rest: Vec<usize> = here.into_iter().filter(|e| *e != mine).collect();
    let near = w.near(v);
    let [x, y] = rest[..] else { return never(format!("more than three edges meet where the round ends, near {near}")) };
    let f = [part.sides[0].face, part.sides[1].face];
    let (fx, fy) = (w.faces_at(x), w.faces_at(y));
    let (rest, ends) = if fx.contains(&f[0]) && fy.contains(&f[1]) { ([x, y], [fx, fy]) } else if fx.contains(&f[1]) && fy.contains(&f[0]) { ([y, x], [fy, fx]) } else { return never(format!("the round ends at another corner near {near}")) };
    let beyond = |k: usize| ends[k].iter().copied().find(|i| *i != f[k]);
    let (Some(face), Some(other)) = (beyond(0), beyond(1)) else { return never(format!("the round ends at a seam near {near}")) };
    if face != other || !matches!(w.skins[face].surf.kind, SurfKind::Plane) { return never(format!("the round would end on a face that is not flat, near {near}")); }
    let (o, n) = (w.skins[face].surf.at.o, w.skins[face].surf.at.z);
    let spot = part.spot(p).because(WHAT)?;
    let square = n.cross(spot.t).norm() < 1e-9;
    if n.dot(spot.t).abs() < 1e-3 { return never(format!("the round would end on a face that runs along it, near {near}")); }
    // Along the edge, to where an arc that starts there reaches the face at a place of the arc.
    let find = |x: f64| -> Option<f64> {
        if square { return Some(p); }
        let off = |q: f64| Some((s.at(q, x)? - o).dot(n));
        let (mut q, mut d) = (p, off(p)?);
        for _ in 0..60 {
            let h = 1e-6 * (1.0 + s.r(p));
            let slope = (off(q + h)? - off(q - h)?) / (2.0 * h);
            if slope * n.dot(spot.t) <= 1e-6 * n.dot(spot.t).powi(2) { return None; }
            q -= d / slope;
            d = off(q)?;
            if d.abs() < 1e-13 * (1.0 + q.abs()) { break; }
        }
        (d.abs() < 1e-9).then_some(q)
    };
    let mut reach = [p, p];
    for i in 0..=32 {
        let Some(q) = find(f64::from(i) / 32.0) else { return big(format!("the radius grows too quickly where the round ends, near {near}")) };
        if s.r(q) <= SHORT { return big(format!("the radius goes down to nothing before the round ends, near {near}")); }
        reach = [reach[0].min(q), reach[1].max(q)];
    }
    let to = [find(0.0).because(WHAT)?, find(1.0).because(WHAT)?];
    let q = [s.at(to[0], 0.0).because(WHAT)?, s.at(to[1], 1.0).because(WHAT)?];
    let on = q.map(profile::vertex);
    for k in 0..2 { shorten(w, rest[k], v, &on[k], q[k], new)?; }
    let (section, leans) = if square { (arc(s.row(p).because(WHAT)?, s.mid, &on)?, None) } else {
        let c = fit::curve(&[0.0, 1.0], CLOSE, |x| s.at(find(x)?, x), |x, c| find(x).and_then(|q| s.at(q, x)).map_or(f64::INFINITY, |p| p.dist(c))).because(WHAT)?;
        let c = OCurve::BSpline(BSplineCurve::new(c.poles.iter().map(|p| pnt(*p)).collect(), c.knots.at, c.knots.times, fit::DEGREE as i32, false).because(WHAT)?);
        let c2 = fit::curve(&[0.0, 1.0], CLOSE, |x| Some(Vec3::new(find(x)?, x, 0.0)), |x, c| find(x).map_or(f64::INFINITY, |q| (q - c.x).abs().max((x - c.y).abs()))).because(WHAT)?;
        (profile::edge(c, &on[0], &on[1], 0.0, 1.0)?, Some(curve2(c2)?))
    };
    new.closing.push((face, v.clone(), section.clone()));
    Ok(End { post: Post { on, section }, at: to, leans, reach })
}

/// Where a curve comes closest to a point; beyond its ends only on a line.
fn foot(c: &Curve, q: Vec3) -> f64 {
    if let CurveKind::Line { o, d } = c.kind { return (q - o).dot(d) / d.norm2(); }
    let at = |i: usize| c.a + (c.b - c.a) * i as f64 / 64.0;
    let mut t = (0..=64).map(at).min_by(|x, y| c.d0(*x).dist(q).total_cmp(&c.d0(*y).dist(q))).unwrap_or(c.a);
    for _ in 0..20 { let (p, d) = c.d1(t); t = (t + (q - p).dot(d) / d.norm2().max(1e-300)).clamp(c.a, c.b); }
    t
}

/// Lets an edge that came from `v` start at `to` instead.
fn shorten(w: &Whole, e: usize, v: &Vertex, to: &Vertex, q: Vec3, new: &mut New) -> Out<()> {
    let c = Curve::of(&w.edges[e]).because(WHAT)?;
    let t = foot(&c, q);
    let off = c.d0(t).dist(q);
    let tol = TOL.max(bt::tolerance_edge(&w.edges[e]));
    if off <= tol { if off > TOL { Builder.update_vertex_tol(to, 1.5 * off).because(WHAT)?; } } else if t <= c.a + SHORT || t >= c.b - SHORT { return big(format!("the round does not fit the faces near {}", w.near(v))); } else { return never(format!("an edge leaves the corner near {} at an angle", w.near(v))); }
    let last = !w.ends(e)[0].as_shape().is_same(v.as_shape());
    if t < c.a - TOL || t > c.b + TOL { return big(format!("the round does not fit the faces near {}", w.near(v))); }
    if new.cut.insert((e, last), to.clone()).is_some() { return never(format!("two rounds meet at the corner near {}", w.near(v))); }
    Ok(())
}

fn around(w: &Whole, run: &Run, law: &Law, concave: bool, new: &mut New) -> Out<()> {
    if run.closed && (law.at[0][1] - law.at[law.at.len() - 1][1]).abs() > 1e-9 { return never("the edge comes back to its start, so the radius there has to be the one at the end"); }
    let radius = Radius::of(law, run.closed);
    let most = law.at.iter().map(|p| p[1]).fold(0.0, f64::max);
    let mut parts = parts(w, run, &radius)?;
    let n = parts.len();
    let shape = parts.iter_mut().map(|p| lean(p, most)).collect::<Out<Vec<_>>>()?;
    let (k, mid) = shape[0];
    let strips: Vec<Strip> = parts.iter().map(|part| Strip { part, radius: &radius, k, mid }).collect();
    let vertex = |i: usize, last: bool| -> Res<Option<Vertex>> {
        let (s, l) = (&strips[i].part, &run.links[strips[i].part.link]);
        let e = w.b.edge(l.edge)?;
        let (c, q) = (Curve::of(e).because(WHAT)?, s.p[usize::from(last)]);
        let whole = (c.b - c.a) * s.unit;
        if if last { q < whole - TOL } else { q > TOL } { return Ok(None); }
        let (a, b) = top_exp::vertices(e, false);
        Ok(Some(if last != s.rev { b } else { a }))
    };

    let mut posts: Vec<Post> = vec![];
    // How far each part's face reaches, and where its contacts begin and end.
    let mut reach: Vec<[f64; 2]> = parts.iter().map(|p| p.p).collect();
    let mut stops: Vec<[[f64; 2]; 2]> = parts.iter().map(|p| [[p.p[0]; 2], [p.p[1]; 2]]).collect();
    let mut leans: [Option<HCurve2d>; 2] = [None, None];
    let joints = if run.closed { n } else { n + 1 };
    for j in 0..joints {
        if !run.closed && (j == 0 || j == n) {
            let last = j == n;
            let i = if last { n - 1 } else { 0 };
            let v = vertex(i, last)?.because(WHAT)?;
            let end = finish(w, &strips[i], last, &v, new)?;
            let side = usize::from(last);
            reach[i] = [reach[i][0].min(end.reach[0]), reach[i][1].max(end.reach[1])];
            stops[i][side] = end.at;
            leans[side] = end.leans;
            posts.push(end.post);
            continue;
        }
        let (s, before) = (&strips[j], &strips[(j + n - 1) % n]);
        let (a, b) = (before.row(before.part.p[1]).because(WHAT)?, s.row(s.part.p[0]).because(WHAT)?);
        if (shape[j].0 - k).abs() > 1e-8 * (1.0 + k) || (shape[j].1 - mid).abs() > 1e-9 { return never("the angle between the faces changes along the edges"); }
        if (0..3).any(|i| a[i].dist(b[i]) > TOL) { return never("the edges do not go over into each other smoothly enough"); }
        let on = [0, 2].map(|i| profile::vertex((a[i] + b[i]) * 0.5));
        if let Some(v) = vertex(j, false)? {
            let own: Vec<usize> = [&s.part.sides[0].edge, &before.part.sides[0].edge].into_iter().filter_map(|e| w.index(e.as_shape())).collect();
            for e in w.at(&v).into_iter().filter(|e| !own.contains(e)) {
                // A line between two walls, or the seam of one.
                let f = w.faces_at(e);
                let side = (0..2).find(|k| f.iter().all(|f| *f == s.part.sides[*k].face || *f == before.part.sides[*k].face));
                let Some(side) = side else { return never(format!("another edge starts from the run near {}", w.near(&v))) };
                shorten(w, e, &v, &on[side], b[2 * side], new)?;
            }
        }
        posts.push(Post { section: arc(b, mid, &on)?, on });
    }

    clear(w, run, &strips, concave, new)?;
    for (i, s) in strips.iter().enumerate() {
        let (a, b) = (&posts[i], &posts[(i + 1) % posts.len()]);
        let ends = [if i == 0 && !run.closed { leans[0].take() } else { None }, if i == n - 1 && !run.closed { leans[1].take() } else { None }];
        strip(w, s, &run.links[s.part.link], [a, b], reach[i], stops[i], ends, concave, new)?;
    }
    Ok(())
}

/// Knots, degree and poles of a part's face, a row at a time.
fn rows(s: &Strip, reach: [f64; 2]) -> Out<(fit::Knots, usize, Vec<[Vec3; 3]>)> {
    let part = s.part;
    let mut breaks = part.breaks.clone();
    // Beyond the ends a smooth radius does not change, so there it is another polynomial.
    if reach[0] < breaks[0] - TOL { breaks.insert(0, reach[0]); }
    if reach[1] > breaks[breaks.len() - 1] + TOL { breaks.push(reach[1]); }
    if part.straight() {
        // The polynomials themselves.
        let deg = if s.radius.smooth { 3 } else { 1 };
        if deg == 1 { breaks = vec![reach[0], reach[1]]; }
        let mut poles: Vec<[Vec3; 3]> = vec![];
        for q in breaks.windows(2) {
            let h = q[1] - q[0];
            let v: Vec<[Vec3; 3]> = (0..=deg).map(|i| s.row(q[0] + h * i as f64 / deg as f64)).collect::<Option<_>>().because(WHAT)?;
            // From values at thirds to poles.
            let p: Vec<[Vec3; 3]> = if deg == 1 { v } else {
                let col = |f: &dyn Fn(&[Vec3; 4]) -> Vec3| -> [Vec3; 3] { std::array::from_fn(|c| f(&std::array::from_fn(|i| v[i][c]))) };
                vec![v[0], col(&|v| (v[0] * -5.0 + v[1] * 18.0 - v[2] * 9.0 + v[3] * 2.0) / 6.0), col(&|v| (v[0] * 2.0 - v[1] * 9.0 + v[2] * 18.0 - v[3] * 5.0) / 6.0), v[3]]
            };
            // It is smooth at the joints, so the common pole lies between its neighbours and is not needed.
            if !poles.is_empty() { poles.pop(); }
            poles.extend(if poles.is_empty() { &p[..] } else { &p[1..] });
        }
        let mut times = vec![2; breaks.len()];
        (times[0], times[breaks.len() - 1]) = (deg + 1, deg + 1);
        return Ok((fit::Knots { at: breaks, times }, deg as usize, poles));
    }
    let f = |p: f64| s.row(p);
    let (knots, poles) = fit::rows(&breaks, CLOSE, f).because(WHAT)?;
    Ok((knots, fit::DEGREE, poles))
}

/// Builds the round along one part, and its contacts with both faces.
#[allow(clippy::too_many_arguments)]
fn strip(w: &Whole, s: &Strip, link: &Link, posts: [&Post; 2], reach: [f64; 2], stops: [[f64; 2]; 2], leans: [Option<HCurve2d>; 2], concave: bool, new: &mut New) -> Out<()> {
    let part = s.part;
    for i in 0..=64 {
        // Where an edge bends more tightly than the round is wide the contact would run back.
        let (h, p) = ((part.p[1] - part.p[0]) / 64.0, part.p[0] + (part.p[1] - part.p[0]) * f64::from(i) / 64.0);
        let e = 1e-3 * h;
        let (Some(a), Some(b), Some(c)) = (s.row(p - e), s.row(p + e), part.spot(p)) else { continue };
        if [0, 2].iter().any(|k| (b[*k] - a[*k]).dot(c.t) < 1e-4 * 2.0 * e * c.speed) { return big("the edge bends more tightly than the round is wide"); }
    }
    let (knots, deg, poles) = rows(s, reach)?;
    let (at, times) = (knots.at, knots.times);
    let flat: Vec<_> = poles.iter().flat_map(|r| r.map(pnt)).collect();
    let weights: Vec<f64> = poles.iter().flat_map(|_| [1.0, s.mid, 1.0]).collect();
    let surf = BSplineSurface::new_rational(&flat, &weights, 3, &at, &[0.0, 1.0], &times, &[3, 3], deg as i32, 2, false, false).because(WHAT)?;
    let face = Builder.make_face(Some(Arc::new(Surface::BSpline(surf))), TOL);
    let line = |p: Vec2, d: Vec2| -> Res<HCurve2d> { Ok(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(p.x, p.y), Dir2d::new(d.x, d.y).because(WHAT)?)))) };
    let mut rims = vec![];
    for (k, x) in [(0, 0.0), (1, 1.0)] {
        let c = OCurve::BSpline(BSplineCurve::new(poles.iter().map(|r| pnt(r[2 * k])).collect(), at.clone(), times.clone(), deg as i32, false).because(WHAT)?);
        let (from, to) = (stops[0][k], stops[1][k]);
        if to - from < SHORT { return big("the ends of the round run into each other"); }
        let e = profile::edge(c, &posts[0].on[k], &posts[1].on[k], from, to)?;
        Builder.update_edge_pcurve_face(&e, Some(line(Vec2::new(0.0, x), Vec2::new(1.0, 0.0))?), &face, TOL).because(WHAT)?;
        let side = &part.sides[k];
        if !matches!(side.skin.surf.kind, SurfKind::Plane) {
            // As the edge lies on it, but further from it.
            let on = |p: f64| { let uv = side.uv(part.own(p))?; Some(Vec3::new(uv.x, uv.y + side.way * s.k * s.r(p), 0.0)) };
            let breaks: Vec<f64> = part.breaks.iter().copied().filter(|b| *b > from + SHORT && *b < to - SHORT).collect();
            let breaks: Vec<f64> = [from].into_iter().chain(breaks).chain([to]).collect();
            let off = |p: f64, c: Vec3| on(p).map_or(f64::INFINITY, |q| side.skin.surf.d0(q.x, q.y).dist(side.skin.surf.d0(c.x, c.y)));
            let c2 = curve2(fit::curve(&breaks, CLOSE, on, off).because(WHAT)?)?;
            let old = &w.b.parts.faces[side.face];
            Builder.update_edge_pcurve_face(&e, Some(c2), old, TOL).because(WHAT)?;
        }
        Builder.range(&e, from, to, false).because(WHAT)?;
        rims.push(e);
    }
    for (i, lean) in leans.into_iter().enumerate() {
        let c = match lean { Some(c) => c, None => line(Vec2::new(part.p[i], 0.0), Vec2::new(0.0, 1.0))? };
        Builder.update_edge_pcurve_face(&posts[i].section, Some(c), &face, TOL).because(WHAT)?;
        Builder.range(&posts[i].section, 0.0, 1.0, false).because(WHAT)?;
    }
    let to = |e: &Edge, fwd: bool| e.oriented(if fwd { Orientation::Forward } else { Orientation::Reversed });
    let wire = profile::close(&[to(&rims[0], true), to(&posts[1].section, true), to(&rims[1], false), to(&posts[0].section, false)])?;
    Builder.add(face.as_shape(), wire.as_shape()).because(WHAT)?;
    // The outer side of an outer corner looks towards the edge, that of an inner one away from it.
    let m = part.spot(0.5 * (part.p[0] + part.p[1])).because(WHAT)?;
    let out = (m.into[0] + m.into[1]) * if concave { 1.0 } else { -1.0 };
    let forward = m.t.cross(m.into[1] - m.into[0]).dot(out) > 0.0;
    new.rounds.push(face.as_shape().oriented(if forward { Orientation::Forward } else { Orientation::Reversed }));
    for (k, e) in rims.into_iter().enumerate() {
        let v = new.rims.entry((link.edge, part.sides[k].face)).or_default();
        // Kept along the edge, not along the run.
        if link.rev { v.insert(0, e.oriented(Orientation::Reversed)); } else { v.push(e.oriented(Orientation::Forward)); }
    }
    Ok(())
}

/// Nothing else of the part may reach into the corner between the edge and its round.
fn clear(w: &Whole, run: &Run, strips: &[Strip], concave: bool, new: &New) -> Out<()> {
    const N: usize = 48;
    let mut trail: Vec<(Vec3, usize, f64)> = vec![];
    for (i, s) in strips.iter().enumerate() { for k in 0..=N { let p = s.part.p[0] + (s.part.p[1] - s.part.p[0]) * k as f64 / N as f64; trail.push((s.part.c.d0(s.part.own(p)), i, p)); } }
    let most = strips.iter().flat_map(|s| (0..=N).map(move |k| s.r(s.part.p[0] + (s.part.p[1] - s.part.p[0]) * k as f64 / N as f64))).fold(0.0, f64::max);
    let far = most * strips[0].k.max(1.0) * 1.5 + trail.windows(2).filter(|t| t[0].1 == t[1].1).map(|t| t[0].0.dist(t[1].0)).fold(0.0, f64::max);
    let hit = |q: Vec3| -> bool {
        let Some(near) = trail.iter().min_by(|a, b| a.0.dist(q).total_cmp(&b.0.dist(q))) else { return false };
        if near.0.dist(q) > far { return false; }
        let s = &strips[near.1];
        let (lo, hi) = (s.part.p[0], s.part.p[1]);
        let mut p = near.2;
        for _ in 0..8 { let Some(x) = s.part.spot(p) else { return false }; p = (p + (q - x.p).dot(x.t) / x.speed).clamp(lo, hi); }
        let Some(x) = s.part.spot(p) else { return false };
        let (d, r) = (q - x.p, s.r(p));
        let e = 1e-6 * (1.0 + r);
        if d.dot(x.t).abs() > e { return false; }
        // Beyond the end of the run lies the face that it ends on.
        if !run.closed && (near.1 == 0 && p < lo + e || near.1 == strips.len() - 1 && p > hi - e) { return false; }
        let (a, b) = (d.dot(x.into[0]), d.dot(x.into[1]));
        let c = x.into[0].dot(x.into[1]);
        // How far along both ways, which need not be square to each other.
        let det = 1.0 - c * c;
        let (u, v) = ((a - c * b) / det, (b - c * a) / det);
        let center = (x.into[0] + x.into[1]) * (r / det.sqrt());
        let t = s.k * r;
        u > -e && v > -e && u.max(v) > e && a < t - e && b < t - e && d.dist(center) > r + e
    };
    let mut own: HashSet<usize> = new.cut.keys().map(|k| k.0).collect();
    own.extend(run.links.iter().filter_map(|l| w.index(w.b.parts.edges[l.edge].edge.as_shape())));
    let mut pts: Vec<Vec3> = vec![];
    for (i, e) in w.edges.iter().enumerate() {
        if own.contains(&i) || bt::degenerated(e) { continue; }
        if let Some(c) = Curve::of(e) { pts.extend((0..=N).map(|k| c.d0(c.a + (c.b - c.a) * k as f64 / N as f64))); }
    }
    for (i, s) in w.skins.iter().enumerate() {
        if matches!(s.surf.kind, SurfKind::Plane) || run.links.iter().any(|l| l.faces.contains(&i)) { continue; }
        if matches!(s.surf.kind, SurfKind::Other) { let inside = s.sieve(); pts.extend(s.spots().into_iter().filter(|x| inside(x.0)).map(|x| x.1)); } else { pts.extend(s.grid(7)); }
    }
    match pts.into_iter().find(|p| hit(*p)) { Some(p) => { note("swell", &(p, concave)); big(format!("something is in the way near {}", crate::grow::say(p))) } None => Ok(()) }
}

/// The part with its new faces.
fn assemble(w: &Whole, runs: &[Run], new: New, feature: u32) -> Out<Body> {
    let b = w.b;
    let turned = |e: &Edge, back: bool| e.oriented(if back { if e.orientation() == Orientation::Reversed { Orientation::Forward } else { Orientation::Reversed } } else { e.orientation() });
    // Edges that are cut short, at one end or both.
    let mut short_of: HashMap<usize, Edge> = HashMap::new();
    for i in new.cut.keys().map(|k| k.0).collect::<HashSet<_>>() {
        let e = &w.edges[i];
        let c = Curve::of(e).because(WHAT)?;
        let old = w.ends(i);
        let v = [false, true].map(|last| new.cut.get(&(i, last)).unwrap_or(&old[usize::from(last)]).clone());
        let t = [false, true].map(|last| if new.cut.contains_key(&(i, last)) { foot(&c, at(&bt::pnt(&v[usize::from(last)]))) } else if last { c.b } else { c.a });
        if t[1] - t[0] < SHORT { return big(format!("the round does not fit the faces near {}", w.near(&old[0]))); }
        let made = Edge::from_shape_unchecked(e.as_shape().empty_copied());
        for (v, o) in v.iter().zip([Orientation::Forward, Orientation::Reversed]) { Builder.add(made.as_shape(), v.oriented(o).as_shape()).because(WHAT)?; }
        Builder.range(&made, t[0], t[1], false).because(WHAT)?;
        short_of.insert(i, made);
    }
    let rounded: HashMap<usize, usize> = runs.iter().flat_map(|r| &r.links).filter_map(|l| Some((w.index(b.parts.edges[l.edge].edge.as_shape())?, l.edge))).collect();
    let mut faces: Vec<(Shape, Tags)> = vec![];
    for (i, f) in b.parts.faces.iter().enumerate() {
        let touched = |e: &Shape| w.index(e).is_some_and(|k| rounded.contains_key(&k) || short_of.contains_key(&k));
        let base = f.as_shape().oriented(Orientation::Forward);
        let wires = children(&base);
        let made = if !wires.iter().any(|x| children(x).iter().any(touched)) { f.as_shape().clone() } else {
            let out = base.empty_copied();
            for x in wires {
                if x.shape_type() != ShapeEnum::Wire { Builder.add(&out, &x).because(WHAT)?; continue; }
                let mut run: Vec<Edge> = vec![];
                for e in children(&x.oriented(Orientation::Forward)) {
                    let e = Edge::from_shape_unchecked(e);
                    let back = e.orientation() == Orientation::Reversed;
                    let k = w.index(e.as_shape()).because(WHAT)?;
                    if let Some(j) = rounded.get(&k) {
                        let v = new.rims.get(&(*j, i)).because(WHAT)?;
                        if back { run.extend(v.iter().rev().map(|e| turned(e, true))) } else { run.extend(v.iter().cloned()) }
                    } else if let Some(m) = short_of.get(&k) { run.push(m.oriented(e.orientation())) } else { run.push(e.clone()) }
                    // Where it came to a corner that is gone the section goes on.
                    let to = top_exp::last_vertex(&e, true);
                    for (_, _, c) in new.closing.iter().filter(|c| c.0 == i && c.1.as_shape().is_same(to.as_shape())) {
                        let end = run.last().map(|e| top_exp::last_vertex(e, true)).because(WHAT)?;
                        run.push(turned(&c.oriented(Orientation::Forward), !top_exp::first_vertex(c, true).as_shape().is_same(end.as_shape())));
                    }
                }
                Builder.add(&out, &profile::close(&run)?.as_shape().oriented(x.orientation())).because(WHAT)?;
            }
            out.oriented(f.orientation())
        };
        faces.push((made, b.face_tags[i].clone()));
    }
    faces.extend(new.rounds.into_iter().map(|f| (f, smallvec![feature])));
    let mut edges: Vec<(Edge, Tags)> = vec![];
    for (e, t) in b.parts.edges.iter().zip(&b.edge_tags) {
        let k = w.index(e.edge.as_shape()).because(WHAT)?;
        if !rounded.contains_key(&k) { edges.push((short_of.get(&k).unwrap_or(&e.edge).clone(), t.clone())); }
    }
    let known: HashSet<usize> = edges.iter().map(|e| e.0.as_shape().tshape_addr()).collect();
    let mut seen = known;
    for (f, _) in &faces { for e in all(f, ShapeEnum::Edge) { if seen.insert(e.tshape_addr()) { edges.push((Edge::from_shape_unchecked(e), smallvec![feature])); } } }
    Ok(solid(faces, edges)?)
}
