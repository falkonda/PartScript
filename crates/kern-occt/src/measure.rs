//! Size, position and kind of a body and its faces and edges.
//!
//! Volume, area and centroid are integrals over the boundary of every face (Green's
//! theorem), so they cost one line integral per edge and are exact for elementary faces.
use crate::body::{Body, Parts, Side, all, moved_box};
use crate::fail::{Explain, Res, note};
use crate::geom::{Curve, CurveKind, Surf, SurfKind, at, coord, gauss};
use crate::spline::{Base, Fast};
use crate::worked::Worked;
use kern_math::{Aabb3, Point2, Transform, Vec2, Vec3};
use kern_script::kernel::{Bend, EdgeInfo, EdgeKind, FaceInfo, FaceKind, KernelError, Mass, Origin};
use occt_classify::brep_class::FaceClassifier;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_gp::Pnt2d;
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face, Orientation, ShapeEnum, State, Vertex};
use rayon::prelude::*;
use std::cell::RefCell;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::rc::Rc;
use std::sync::{Arc, OnceLock};

pub struct Info {
    pub faces: Vec<FaceInfo>,
    pub edges: Vec<EdgeInfo>,
    pub mass: Mass,
    pub bounds: Aabb3,
}

impl Info {
    /// The same for `b`, which stands `t` from here and is turned by quarters only.
    pub fn moved(&self, t: &Transform, b: &Body) -> Self {
        let (p, d) = (|v: Vec3| t.point(v), |v: Vec3| t.direction(v));
        let of = |t: &[u32]| (Origin { feature: t[0], role: 0 }, t[1..].iter().copied().filter(|f| *f != crate::score::KEPT).collect::<Vec<_>>());
        let faces = self.faces.iter().zip(&b.face_tags).map(|(f, tags)| {
            let kind = match f.kind { FaceKind::Flat { normal } => FaceKind::Flat { normal: d(normal) }, FaceKind::Cylinder { axis, r } => FaceKind::Cylinder { axis: d(axis), r }, FaceKind::Cone { axis, half_angle } => FaceKind::Cone { axis: d(axis), half_angle }, k => k };
            let (origin, also) = of(tags);
            FaceInfo { kind, bounds: moved_box(f.bounds, t), mid: p(f.mid), area: f.area, convex: f.convex, origin, also }
        }).collect();
        let edges = self.edges.iter().zip(&b.edge_tags).map(|(e, tags)| {
            let kind = match e.kind { EdgeKind::Line { dir } => EdgeKind::Line { dir: d(dir) }, EdgeKind::Circle { center, axis, r } => EdgeKind::Circle { center: p(center), axis: d(axis), r }, k => k };
            let (origin, also) = of(tags);
            EdgeInfo { kind, bounds: moved_box(e.bounds, t), mid: p(e.mid), origin, also, ..e.clone() }
        }).collect();
        Self { faces, edges, mass: Mass { center: p(self.mass.center), ..self.mass }, bounds: moved_box(self.bounds, t) }
    }
}

/// Coordinates that only rounding keeps from zero, next to a body of this size.
fn tidy(p: Vec3, size: f64) -> Vec3 { let f = |x: f64| if x.abs() < 1e-12 * (1.0 + size) { 0.0 } else { x }; Vec3::new(f(p.x), f(p.y), f(p.z)) }
fn tidy_box(b: Aabb3, size: f64) -> Aabb3 { if b.is_empty() { b } else { Aabb3 { min: tidy(b.min, size), max: tidy(b.max, size) } } }

/// Area, and position times normal integrated over a face: once, and times the position.
#[derive(Clone, Copy, Default)]
struct Sum { area: f64, flux: f64, moment: Vec3 }

/// An integral in parts so small that half the points say the same: where a free line almost turns back, its length runs through a root
/// that no polynomial follows.
fn settled(part: &impl Fn(f64, f64, usize) -> Sum, a: f64, b: f64, n: usize, deep: u32) -> Sum {
    let s = part(a, b, n);
    if deep == 0 || (s.area - part(a, b, n / 2).area).abs() <= 1e-9 * s.area.abs() { return s; }
    let m = 0.5 * (a + b);
    let mut s = settled(part, a, m, n, deep - 1);
    s.add(settled(part, m, b, n, deep - 1), 1.0);
    s
}

impl Sum {
    fn add(&mut self, o: Sum, w: f64) { self.area += w * o.area; self.flux += w * o.flux; self.moment += o.moment * w; }
}

/// One pass of a boundary in the parameters of a face.
struct Pass { pc: HCurve2d, a: f64, b: f64, reversed: bool }

impl Pass {
    fn at(&self, t: f64) -> Point2 { self.pc.d0(t).map_or(Point2::new(f64::NAN, f64::NAN), |p| Point2::new(p.x(), p.y())) }
    fn line(&self) -> bool { crate::geom::straight(&self.pc) }
    fn basis(&self) -> &Curve2d { let mut c: &Curve2d = &self.pc; while let Curve2d::Trimmed(t) = c { c = t.basis_curve(); } c }
    /// That of a spline whose places are polynomials. With weights they are not, and no few points are enough.
    fn degree(&self) -> Option<usize> { if let Curve2d::BSpline(s) = self.basis() && s.weights_opt().is_none() { Some(s.degree() as usize) } else { None } }
    fn breaks(&self) -> Vec<f64> {
        let c = self.basis();
        let mut v = vec![self.a];
        match c {
            Curve2d::BSpline(s) => v.extend(s.knots().iter().copied().filter(|k| *k > self.a + 1e-12 && *k < self.b - 1e-12)),
            Curve2d::Line(_) | Curve2d::Bezier(_) => {}
            _ => { let n = ((self.b - self.a) / FRAC_PI_2).ceil().max(1.0) as usize; v.extend((1..n).map(|i| self.a + (self.b - self.a) * i as f64 / n as f64)); }
        }
        v.push(self.b);
        v
    }
}

/// Integrals along `v` over a surface of many pieces. A curve that runs across it asks for them at thousands of places, and
/// each time nearly all of it goes over whole pieces. Those are smooth in `u` from one knot to the next, so they are worked
/// out once at a few places of each such strip, and a polynomial gives them everywhere else.
struct Strips<'a> { surf: &'a Surf, fast: &'a Fast, us: Vec<f64>, vs: Vec<f64>, zero: usize, n: usize, /** From -1 to 1 in each strip, and the weights in the polynomial. */ places: Vec<(f64, f64)>, made: RefCell<HashMap<usize, Strip>> }

/// How often it was asked for, and then the integrals from `v0` to every knot, for each of its places.
#[derive(Default)]
struct Strip { asked: usize, sums: Vec<Vec<Sum>> }

impl<'a> Strips<'a> {
    fn new(s: &'a Skin, fast: &'a Fast, v0: f64, nu: usize) -> Option<Self> {
        let [u0, u1, lo, hi] = s.uv;
        let mut vs = s.surf.v_breaks(lo.min(v0), hi.max(v0));
        if !vs.contains(&v0) { vs.push(v0); vs.sort_by(f64::total_cmp); }
        let zero = vs.iter().position(|v| *v == v0)?;
        let n = (2 * nu + 2).clamp(16, 34);
        let places = (0..n).map(|j| { let (s, c) = ((2 * j + 1) as f64 * std::f64::consts::PI / (2 * n) as f64).sin_cos(); (c, if j % 2 == 0 { s } else { -s }) }).collect();
        Some(Self { surf: &s.surf, fast, us: s.surf.u_breaks(u0, u1), vs, zero, n, places, made: RefCell::default() })
    }

    /// Nothing for whole pieces of a strip that is seldom asked for: there going over them is quicker.
    fn inner(&self, u: f64, v: f64, nv: usize, f: &impl Fn((Vec3, Vec3, Vec3)) -> Sum) -> Option<Sum> {
        let i = self.us.partition_point(|x| *x <= u).clamp(1, self.us.len() - 1) - 1;
        let (a, b) = (self.us[i], self.us[i + 1]);
        if !(a..=b).contains(&u) { return None; }
        // The last knot on the way. What is left from there is done for itself.
        let k = if v >= self.vs[self.zero] { self.vs.partition_point(|x| *x <= v) - 1 } else { self.vs.partition_point(|x| *x < v) };
        let mut s = Sum::default();
        if k != self.zero { s = self.whole(i, k, u, nv, f)?; }
        let (from, sign) = (self.vs[k], if v < self.vs[k] { -1.0 } else { 1.0 });
        if (v - from).abs() > 1e-15 {
            // (between two knots there is no other one; only beyond the ends there may be)
            let inside = v >= self.vs[0] && v <= self.vs[self.vs.len() - 1];
            let mut line = self.fast.short(u);
            let mut part = |a: f64, b: f64| { let (m, h) = (0.5 * (a + b), 0.5 * (b - a)); for (x, g) in gauss(nv) { s.add(f(line.at(m + h * x)), g * h * sign); } };
            if inside { part(from.min(v), from.max(v)); } else { for w in self.surf.v_breaks(from.min(v), from.max(v)).windows(2) { part(w[0], w[1]); } }
        }
        Some(s)
    }

    /// From the start to the knot `k` in the strip `i`.
    fn whole(&self, i: usize, k: usize, u: f64, nv: usize, f: &impl Fn((Vec3, Vec3, Vec3)) -> Sum) -> Option<Sum> {
        let (a, b) = (self.us[i], self.us[i + 1]);
        let mut made = self.made.borrow_mut();
        let strip = made.entry(i).or_default();
        strip.asked += 1;
        if strip.asked <= self.n { return None; }
        let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
        if strip.sums.is_empty() {
            let bases: Vec<Vec<(Base, f64)>> = self.vs.windows(2).map(|w| gauss(nv).iter().map(|(x, g)| (self.fast.base(0.5 * (w[0] + w[1]) + 0.5 * (w[1] - w[0]) * x), g * 0.5 * (w[1] - w[0]))).collect()).collect();
            strip.sums = (0..self.n).map(|j| {
                let row = self.fast.row(m + h * self.places[j].0);
                let mut all = vec![Sum::default()];
                for l in &bases { let mut s = all[all.len() - 1]; for (b, g) in l { s.add(f(row.at(b)), *g); } all.push(s); }
                let from = all[self.zero];
                for s in &mut all { s.add(from, -1.0); }
                all
            }).collect();
        }
        let (mut s, x) = (Sum::default(), (u - m) / h);
        let near = (0..self.n).find(|j| (x - self.places[*j].0).abs() < 1e-14);
        if let Some(j) = near { s = strip.sums[j][k]; } else {
            let mut all = 0.0;
            for (j, l) in strip.sums.iter().enumerate() { let (at, w) = self.places[j]; let w = w / (x - at); all += w; s.add(l[k], w); }
            s = Sum { area: s.area / all, flux: s.flux / all, moment: s.moment / all };
        }
        Some(s)
    }
}

/// A face with everything needed to measure it.
pub struct Skin { pub surf: Surf, pub turned: bool, face: Face, passes: Vec<Pass>, uv: [f64; 4], rect: bool, seeds: OnceLock<Vec<(Point2, Vec3)>> }

impl Skin {
    pub fn of(face: &Face) -> Res<Self> {
        let surf = Surf::of(face)?;
        let turned = face.orientation() == Orientation::Reversed;
        let mut s = Self { surf, turned, face: face.oriented(Orientation::Forward), passes: vec![], uv: [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], rect: true, seeds: OnceLock::new() };
        if matches!(s.surf.kind, SurfKind::Plane) { return Ok(s); }
        let mut ex = occt_topo::Explorer::find(s.face.as_shape(), ShapeEnum::Edge);
        while ex.more() {
            let e = Edge::from_shape_unchecked(ex.current().clone());
            ex.next();
            let o = e.orientation();
            if !matches!(o, Orientation::Forward | Orientation::Reversed) { continue; }
            let (pc, a, b, _) = bt::curve_on_surface(&e, &s.face);
            let p = Pass { pc: pc.because("an edge does not lie on its face")?, a, b, reversed: o == Orientation::Reversed };
            let ts: Vec<f64> = if p.line() { vec![a, b] } else { p.breaks().windows(2).flat_map(|w| [w[0], w[0] + (w[1] - w[0]) / 4.0, 0.5 * (w[0] + w[1]), w[1] - (w[1] - w[0]) / 4.0]).chain([b]).collect() };
            for t in ts { let q = p.at(t); s.uv = [s.uv[0].min(q.x), s.uv[1].max(q.x), s.uv[2].min(q.y), s.uv[3].max(q.y)]; }
            s.passes.push(p);
        }
        // A face bounded by lines of its own grid needs no point tests.
        let [u0, u1, v0, v1] = s.uv;
        let (eu, ev) = (1e-9 * (u1 - u0).max(1e-9), 1e-9 * (v1 - v0).max(1e-9));
        s.rect = s.passes.iter().all(|p| p.line() && {
            let (q, r) = (p.at(p.a), p.at(p.b));
            (q.x - r.x).abs() <= eu && ((q.x - u0).abs() <= eu || (q.x - u1).abs() <= eu) || (q.y - r.y).abs() <= ev && ((q.y - v0).abs() <= ev || (q.y - v1).abs() <= ev)
        });
        Ok(s)
    }

    /// Outward normal.
    pub fn normal(&self, u: f64, v: f64) -> Option<Vec3> { let n = self.surf.normal(u, v)?; Some(if self.turned { -n } else { n }) }

    pub fn face(&self) -> &Face { &self.face }

    /// Parameters of a point given by its position on an edge.
    pub fn uv_at(&self, e: &Edge, reversed: bool, t: f64) -> Option<Point2> {
        if matches!(self.surf.kind, SurfKind::Plane) { return Some(Point2::new(0.0, 0.0)); }
        // `reversed` is as seen from outside, the port counts from the surface's own side.
        let e = e.oriented(if reversed != self.turned { Orientation::Reversed } else { Orientation::Forward });
        let p = bt::curve_on_surface(&e, &self.face).0?.d0(t).ok()?;
        Some(Point2::new(p.x(), p.y()))
    }

    /// Moves parameters by whole periods into the range that the face uses.
    fn shifted(&self, mut q: Point2) -> Point2 {
        let into = |x: f64, lo: f64, hi: f64| { let y = x + ((lo - x) / TAU).ceil() * TAU; if y > hi + 1e-9 && hi - (y - TAU) < y - hi { y - TAU } else { y } };
        if !matches!(self.surf.kind, SurfKind::Other) { q.x = into(q.x, self.uv[0] - 1e-9, self.uv[1]); }
        if matches!(self.surf.kind, SurfKind::Torus { .. }) { q.y = into(q.y, self.uv[2] - 1e-9, self.uv[3]); }
        q
    }

    /// Middle of the parameters of a curved face.
    pub fn uv(&self) -> [f64; 4] { self.uv }
    pub fn middle(&self) -> Point2 { let [a, b, c, d] = self.uv; Point2::new(0.5 * (a + b), 0.5 * (c + d)) }

    /// Parameters of the point of the face's surface that is nearest to `p`. A free-form one may have several that a search could end at,
    /// so it begins at the nearest ones of many.
    pub fn foot(&self, p: Vec3) -> Vec2 {
        if !matches!(self.surf.kind, SurfKind::Other) { return crate::grow::place(&self.surf, p, Vec2::ZERO); }
        let mut near: [(f64, Point2); 3] = [(f64::INFINITY, self.middle()); 3];
        for (q, x) in self.seeds.get_or_init(|| self.spots()) {
            let d = x.dist(p);
            if d < near[2].0 { near[2] = (d, *q); near.sort_by(|a, b| a.0.total_cmp(&b.0)); }
        }
        let feet = near.map(|(_, q)| { let w = crate::grow::place(&self.surf, p, Vec2::new(q.x, q.y)); (self.surf.d0(w.x, w.y).dist(p), w) });
        feet.into_iter().filter(|f| f.0.is_finite()).min_by(|a, b| a.0.total_cmp(&b.0)).map_or(Vec2::new(near[0].1.x, near[0].1.y), |f| f.1)
    }

    /// Points all over a free-form face, a few in every piece.
    pub fn spots(&self) -> Vec<(Point2, Vec3)> {
        let [u0, u1, v0, v1] = self.uv;
        let cut = |k: Vec<f64>| -> Vec<f64> { let n = if k.len() > 12 { 2 } else { 6 }; let last = k[k.len() - 1]; k.windows(2).flat_map(|w| (0..n).map(move |i| w[0] + (w[1] - w[0]) * i as f64 / n as f64)).chain([last]).collect() };
        let (us, vs) = (cut(self.surf.u_breaks(u0, u1)), cut(self.surf.v_breaks(v0, v1)));
        let at = |u: f64, v: f64| (Point2::new(u, v), self.surf.d0(u, v));
        match self.surf.fast() {
            Some(f) => { let b: Vec<_> = vs.iter().map(|v| (*v, f.base(*v))).collect(); us.iter().flat_map(|u| { let r = f.row(*u); b.iter().map(move |(v, b)| (Point2::new(*u, *v), r.at(b).0)) }).collect() }
            None => us.iter().flat_map(|u| vs.iter().map(move |v| at(*u, *v))).filter(|p| p.1.is_finite()).collect(),
        }
    }

    /// A quick test for places well inside the face. Next to its border the answer is no.
    pub fn sieve(&self) -> impl Fn(Point2) -> bool {
        let [u0, u1, v0, v1] = self.uv;
        let (su, sv) = (1.0 / (u1 - u0).max(1e-300), 1.0 / (v1 - v0).max(1e-300));
        let unit = move |q: Point2| Point2::new((q.x - u0) * su, (q.y - v0) * sv);
        // The border in straight parts, each with how far the real one may be from it.
        let mut parts: Vec<(Point2, Point2, f64)> = vec![];
        for p in &self.passes {
            for w in p.breaks().windows(2) {
                let n = if p.line() { 1 } else { 8 };
                let at = |k: f64| unit(p.at(w[0] + (w[1] - w[0]) * k / n as f64));
                for k in 0..n { let (a, b) = (at(k as f64), at((k + 1) as f64)); parts.push((a, b, 1e-6 + if n > 1 { 2.0 * at(k as f64 + 0.5).dist(a.lerp(b, 0.5)) } else { 0.0 })); }
            }
        }
        move |q| {
            let q = unit(q);
            let mut odd = false;
            for (a, b, off) in &parts {
                let (d, e) = (*b - *a, q - *a);
                let t = (e.dot(d) / d.norm2().max(1e-300)).clamp(0.0, 1.0);
                if (e - d * t).norm() <= *off { return false; }
                if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) { odd = !odd; }
            }
            odd
        }
    }

    /// Points spread over a curved face.
    pub fn grid(&self, n: usize) -> Vec<Vec3> {
        let [a, b, c, d] = self.uv;
        let t = |k: usize| (k as f64 + 0.5) / n as f64;
        (0..n * n).map(|k| Point2::new(a + (b - a) * t(k % n), c + (d - c) * t(k / n))).filter(|q| self.holds(*q)).map(|q| self.surf.d0(q.x, q.y)).collect()
    }

    pub fn holds(&self, q: Point2) -> bool { self.holds_by(q, 1e-9, &mut FaceClassifier::new()) }

    /// The same for many places on one face: `c` remembers its border.
    pub fn holds_by(&self, q: Point2, tol: f64, c: &mut FaceClassifier) -> bool {
        let mut q = q;
        // the reach of a flat face is not known
        if !matches!(self.surf.kind, SurfKind::Plane) {
            q = self.shifted(q);
            let [u0, u1, v0, v1] = self.uv;
            if q.x < u0 - tol || q.x > u1 + tol || q.y < v0 - tol || q.y > v1 + tol { return false; }
            if self.rect { return true; }
        }
        c.perform(&self.face, &Pnt2d::new(q.x, q.y), tol, false, 0.1).is_ok() && matches!(c.state(), State::In | State::On)
    }

    /// Integral over the face, positions relative to `o`. For a surface the moment is that of its area.
    fn sum(&self, o: Vec3, sheet: bool) -> Sum { self.sum_of(o, sheet, false, |p| p) }

    /// The six products of two coordinates, xx, yy, zz, yz, zx, xy, integrated in the same way.
    fn squares(&self, o: Vec3, sheet: bool) -> [f64; 6] {
        let (a, b) = (self.sum_of(o, sheet, true, |p| Vec3::new(p.x * p.x, p.y * p.y, p.z * p.z)).moment, self.sum_of(o, sheet, true, |p| Vec3::new(p.y * p.z, p.z * p.x, p.x * p.y)).moment);
        [a.x, a.y, a.z, b.x, b.y, b.z]
    }

    /// `what` of the position is what the moment is made of. If it bends more than the position itself, `more` places are needed.
    fn sum_of(&self, o: Vec3, sheet: bool, more: bool, what: impl Fn(Vec3) -> Vec3) -> Sum {
        let f = |(p, a, b): (Vec3, Vec3, Vec3)| {
            let (p, n) = (p - o, a.cross(b));
            let h = p.dot(n);
            let a = n.norm();
            Sum { area: a, flux: h, moment: what(p) * if sheet { a } else { h } }
        };
        let (nu, nv) = self.surf.points();
        let (nu, nv) = if more { ((nu + nu.div_ceil(4)).min(24), (nv + nv.div_ceil(4)).min(24)) } else { (nu, nv) };
        // The area of a free form has a root in it.
        let fine = sheet && matches!(self.surf.kind, SurfKind::Other);
        let (nu, nv) = if fine { (24, 24) } else { (nu, nv) };
        let v0 = self.passes.iter().map(|p| (p.at(p.a), p.at(p.b))).find(|(a, b)| (a.y - b.y).abs() < 1e-12 && (a.x - b.x).abs() > 1e-9).map_or(self.uv[2], |p| p.0.y);
        // The points of whole pieces along v serve every u.
        let known: RefCell<HashMap<(u64, u64), Rc<Vec<(Base, f64)>>>> = RefCell::default();
        let bases = |fast: &Fast, a: f64, b: f64| -> Rc<Vec<(Base, f64)>> {
            let key = (a.to_bits(), b.to_bits());
            if let Some(k) = known.borrow().get(&key) { return k.clone(); }
            let made = Rc::new(gauss(nv).iter().map(|(x, g)| (fast.base(0.5 * (a + b) + 0.5 * (b - a) * x), g * 0.5 * (b - a))).collect::<Vec<_>>());
            if known.borrow().len() < 1024 { known.borrow_mut().insert(key, made.clone()); }
            made
        };
        let strips = self.surf.fast().and_then(|fast| Strips::new(self, fast, v0, nu));
        // Integral along v from v0.
        let inner = |u: f64, v: f64| {
            let mut s = Sum::default();
            if (v - v0).abs() < 1e-15 { return s; }
            if let Some(s) = strips.as_ref().and_then(|s| s.inner(u, v, nv, &f)) { return s; }
            let k = self.surf.v_breaks(v0.min(v), v0.max(v));
            let sign = if v < v0 { -1.0 } else { 1.0 };
            if let Some(fast) = self.surf.fast() {
                let row = fast.row(u);
                for w in k.windows(2) { for (b, g) in bases(fast, w[0], w[1]).iter() { s.add(f(row.at(b)), g * sign); } }
                return s;
            }
            for w in k.windows(2) {
                let part = |a: f64, b: f64, n: usize| { let (m, h) = (0.5 * (a + b), 0.5 * (b - a)); let mut s = Sum::default(); for (x, g) in gauss(n) { s.add(f(self.surf.d1(u, m + h * x)), g * h); } s };
                s.add(if fine { settled(&part, w[0], w[1], nv, 10) } else { part(w[0], w[1], nv) }, sign);
            }
            s
        };
        let mut out = Sum::default();
        let (us, vs) = (self.surf.u_breaks(self.uv[0], self.uv[1]), self.surf.v_breaks(self.uv[2], self.uv[3]));
        // How much of a piece of the surface lies between two places.
        let share = |k: &[f64], a: f64, b: f64| { let i = k.partition_point(|x| *x <= 0.5 * (a + b)).clamp(1, k.len() - 1); (a - b).abs() / (k[i] - k[i - 1]).max(1e-300) };
        for p in &self.passes {
            let line = p.line();
            let sign = if p.reversed { 1.0 } else { -1.0 };
            let mut k = p.breaks();
            let (qa, qb) = (p.at(p.a), p.at(p.b));
            if line {
                if (qa.x - qb.x).abs() < 1e-14 || (qa.y - v0).abs() < 1e-14 && (qb.y - v0).abs() < 1e-14 { continue; }
                let (lo, hi) = (qa.x.min(qb.x), qa.x.max(qb.x));
                k = self.surf.u_breaks(lo, hi).into_iter().map(|u| p.a + (p.b - p.a) * (u - qa.x) / (qb.x - qa.x)).collect();
                k.sort_by(f64::total_cmp);
            } else {
                // Also where the curve crosses a grid line of the surface.
                let mut more = vec![];
                let mut a = p.at(k[0]);
                for w in k.windows(2) {
                    let mut b = p.at(w[1]);
                    let n = if share(&us, a.x, b.x).max(share(&vs, a.y, b.y)) < 0.05 { 1 } else { 4 };
                    let mut l0 = w[0];
                    for i in 1..=n {
                        let r0 = if i == n { w[1] } else { w[0] + (w[1] - w[0]) * i as f64 / n as f64 };
                        if i < n { b = p.at(r0); } else if n > 1 { b = p.at(w[1]); }
                        let (lo, hi) = (a.x.min(b.x), a.x.max(b.x));
                        let e = 1e-9 * (hi - lo);
                        if hi - lo >= 1e-12 {
                            for u in us.iter().skip(us.partition_point(|x| *x <= lo + e)).take_while(|x| **x < hi - e) {
                                let (mut l, mut r) = (l0, r0);
                                for _ in 0..50 { let m = 0.5 * (l + r); if (p.at(m).x < *u) == (a.x < b.x) { l = m } else { r = m } }
                                more.push(0.5 * (l + r));
                            }
                        }
                        // Where it was cut just at a grid line, neither side has it inside.
                        if i < n && { let j = us.partition_point(|x| *x < b.x); us[j.saturating_sub(1)..].iter().take(2).any(|x| (*x - b.x).abs() <= e.max(1e-12)) } { more.push(r0); }
                        (l0, a) = (r0, b);
                    }
                }
                k.extend(more);
                k.sort_by(f64::total_cmp);
            }
            let full = if line { nu } else { nu.max(10) };
            let least = p.degree().map(|p| p / 2 + 1);
            for w in k.windows(2) {
                let (m, h) = (0.5 * (w[0] + w[1]), 0.5 * (w[1] - w[0]));
                if h <= 0.0 { continue; }
                if line && fine {
                    let part = |a: f64, b: f64, n: usize| {
                        let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
                        let mut s = Sum::default();
                        for (x, g) in gauss(n) { if let Ok(r) = p.pc.d1(m + h * x) && r.d1.x() != 0.0 { s.add(inner(r.p.x(), r.p.y()), g * h * r.d1.x()); } }
                        s
                    };
                    out.add(settled(&part, w[0], w[1], full, 10), sign);
                    continue;
                }
                // The curves of a file come in hundreds of short pieces. The shorter, the straighter is all that lies along them.
                let n = match least {
                    Some(least) if !line => {
                        // (the ends alone say little: a bow may come back to where it began)
                        let at = [-1.0, -0.5, 0.0, 0.5, 1.0].map(|x| p.at(m + h * x));
                        let reach = |k: &[f64], x: [f64; 5]| share(k, x.iter().copied().fold(f64::MAX, f64::min), x.iter().copied().fold(f64::MIN, f64::max));
                        let r = reach(&us, at.map(|p| p.x)).max(reach(&vs, at.map(|p| p.y)));
                        (if r < 0.005 { 2 } else if r < 0.03 { 3 } else if r < 0.1 { 4 } else if r < 0.25 { 6 } else { full }).max(least).min(full)
                    }
                    _ => full,
                };
                for (x, g) in gauss(n) {
                    let Ok(r) = p.pc.d1(m + h * x) else { continue };
                    if r.d1.x() == 0.0 { continue; }
                    out.add(inner(r.p.x(), r.p.y()), sign * g * h * r.d1.x());
                }
            }
        }
        if self.turned { out.flux = -out.flux; }
        if if sheet { out.area < 0.0 } else { self.turned } { out.moment = -out.moment; }
        out.area = out.area.abs();
        out
    }

    /// Widens the box of the face's edges to that of the face.
    fn bounds(&self, mut b: Aabb3) -> Aabb3 {
        if matches!(self.surf.kind, SurfKind::Plane) { return b; }
        for v in all(self.face.as_shape(), ShapeEnum::Vertex) { b = b.include(at(&bt::pnt(&Vertex::from_shape_unchecked(v)))); }
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        let wider = |b: &Aabb3, p: Vec3, i: usize, up: bool| if up { coord(p, i) > coord(b.max, i) + 1e-10 } else { coord(p, i) < coord(b.min, i) - 1e-10 };
        let f = &self.surf.at;
        match self.surf.kind {
            // Every extreme of a straight-sided surface is on its edges.
            SurfKind::Plane | SurfKind::Cylinder { .. } | SurfKind::Cone { .. } => {}
            SurfKind::Sphere { .. } | SurfKind::Torus { .. } => for (i, e) in axes.iter().enumerate() { for up in [false, true] {
                let d = if up { *e } else { -*e };
                let (h, side) = (d.dot(f.z), (d - f.z * d.dot(f.z)).norm());
                let u = d.dot(f.y).atan2(d.dot(f.x));
                let spots: Vec<Point2> = match self.surf.kind {
                    SurfKind::Torus { .. } if side < 1e-9 => (0..8).map(|k| Point2::new(self.uv[0] + (self.uv[1] - self.uv[0]) * (k as f64 + 0.5) / 8.0, h.atan2(0.0))).collect(),
                    SurfKind::Torus { .. } => vec![Point2::new(u, h.atan2(side)), Point2::new(u + TAU / 2.0, h.atan2(-side))],
                    _ => vec![Point2::new(u, h.atan2(side))],
                };
                for q in spots { let p = self.surf.d0(q.x, q.y); if wider(&b, p, i, up) && self.holds(q) { b = b.include(p); } }
            } },
            SurfKind::Other => {
                let [u0, u1, v0, v1] = self.uv;
                let pts = self.spots();
                let step = |a: f64, b: f64, k: Vec<f64>| (b - a) / (if k.len() > 12 { 2 } else { 6 } * k.len()) as f64;
                let (du, dv) = (step(u0, u1, self.surf.u_breaks(u0, u1)), step(v0, v1, self.surf.v_breaks(v0, v1)));
                for i in 0..3 { for up in [false, true] {
                    let key = |p: &Vec3| if up { coord(*p, i) } else { -coord(*p, i) };
                    let mut far: Vec<&(Point2, Vec3)> = pts.iter().filter(|(_, p)| wider(&b, *p, i, up)).collect();
                    far.sort_by(|a, b| key(&b.1).total_cmp(&key(&a.1)));
                    let Some((q, p)) = far.into_iter().take(64).find(|(q, _)| self.holds(*q)) else { continue };
                    b = b.include(*p);
                    // Climb from there; steps shrink when they stop helping.
                    let (mut q, mut best, mut hu, mut hv) = (*q, key(p), du, dv);
                    for _ in 0..60 {
                        let mut moved = false;
                        for (su, sv) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                            let r = Point2::new((q.x + su * hu).clamp(u0, u1), (q.y + sv * hv).clamp(v0, v1));
                            let p = self.surf.d0(r.x, r.y);
                            if key(&p) > best + 1e-13 && self.holds(r) { best = key(&p); q = r; b = b.include(p); moved = true; }
                        }
                        if !moved { hu *= 0.5; hv *= 0.5; if hu < 1e-7 * du { break; } }
                    }
                } }
            }
        }
        b
    }

    fn kind(&self) -> FaceKind {
        match self.surf.kind {
            SurfKind::Plane => self.normal(0.0, 0.0).map_or(FaceKind::Other, |normal| FaceKind::Flat { normal }),
            SurfKind::Cylinder { r } => FaceKind::Cylinder { axis: self.surf.at.z, r },
            SurfKind::Cone { sin, cos, .. } => FaceKind::Cone { axis: self.surf.at.z, half_angle: sin.atan2(cos).abs() },
            SurfKind::Sphere { r } => FaceKind::Sphere { r },
            SurfKind::Torus { major, minor } => FaceKind::Torus { major, minor },
            SurfKind::Other => self.surf.flat().map_or(FaceKind::Other, |n| FaceKind::Flat { normal: if self.turned { -n } else { n } }),
        }
    }

    /// Whether the material is on the inside of the curve.
    fn convex(&self) -> Option<bool> {
        let [u0, u1, v0, v1] = self.uv;
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let f = &self.surf.at;
        let e = f.x * u.cos() + f.y * u.sin();
        match self.surf.kind {
            SurfKind::Plane => None,
            SurfKind::Cylinder { .. } => Some(self.normal(u, v)?.dot(e) > 0.0),
            SurfKind::Cone { r, sin, .. } => Some(self.normal(u, v)?.dot(e) * (r + v * sin).signum() > 0.0),
            SurfKind::Sphere { .. } | SurfKind::Torus { .. } => Some(self.normal(u, v)?.dot(e * v.cos() + f.z * v.sin()) > 0.0),
            SurfKind::Other => {
                let mut all: Option<bool> = None;
                for i in 0..3 { for j in 0..3 {
                    let q = |k: usize, a: f64, b: f64| a + (b - a) * (0.2 + 0.3 * k as f64);
                    let (u, v) = (q(i, u0, u1), q(j, v0, v1));
                    let h = self.bulge(u, v)?;
                    if h.abs() < 1e-9 { continue; }
                    if all.is_some_and(|a| a != (h > 0.0)) { return None; }
                    all = Some(h > 0.0);
                } }
                all
            }
        }
    }

    /// Mean curvature, positive where the surface bulges outwards.
    fn bulge(&self, u: f64, v: f64) -> Option<f64> {
        let n = self.normal(u, v)?;
        let (hu, hv) = (1e-4 * (self.uv[1] - self.uv[0]), 1e-4 * (self.uv[3] - self.uv[2]));
        let (p, a, b) = self.surf.d1(u, v);
        let second = |x: Vec3, y: Vec3, h: f64| (x + y - p * 2.0) / (h * h);
        let (uu, vv) = (second(self.surf.d0(u + hu, v), self.surf.d0(u - hu, v), hu), second(self.surf.d0(u, v + hv), self.surf.d0(u, v - hv), hv));
        let uv = (self.surf.d0(u + hu, v + hv) - self.surf.d0(u + hu, v - hv) - self.surf.d0(u - hu, v + hv) + self.surf.d0(u - hu, v - hv)) / (4.0 * hu * hv);
        let (e, f, g) = (a.norm2(), a.dot(b), b.norm2());
        let d = e * g - f * f;
        if d <= 0.0 { return None; }
        let h = -(uu.dot(n) * g - 2.0 * uv.dot(n) * f + vv.dot(n) * e) / (2.0 * d);
        h.is_finite().then_some(h)
    }
}

#[allow(clippy::too_many_arguments)]
fn flat_pass(c: &Curve, back: bool, o: Vec3, ex: Vec3, ey: Vec3, a: &mut f64, mx: &mut f64, my: &mut f64) {
    let n = match c.kind { CurveKind::Line { .. } => 2, CurveKind::Other => 12, _ => 10 };
    let sign = if back { -1.0 } else { 1.0 };
    for w in c.breaks().windows(2) {
        let (m, h) = (0.5 * (w[0] + w[1]), 0.5 * (w[1] - w[0]));
        for (x, g) in gauss(n) {
            let (p, d) = c.d1(m + h * x);
            let (x, y, dx, dy) = ((p - o).dot(ex), (p - o).dot(ey), d.dot(ex), d.dot(ey));
            let k = sign * g * h;
            *a += k * 0.5 * (x * dy - y * dx);
            *mx += k * 0.5 * x * x * dy;
            *my -= k * 0.5 * y * y * dx;
        }
    }
}

/// The squares of a flat face along its own two directions, xx, yy and xy.
fn flat_squares(c: &Curve, s: &Side, o: Vec3, ex: Vec3, ey: Vec3, sum: &mut [f64; 3]) {
    let n = match c.kind { CurveKind::Line { .. } => 2, CurveKind::Other => 16, _ => 12 };
    let sign = if s.reversed { -1.0 } else { 1.0 };
    for w in c.breaks().windows(2) {
        let (m, h) = (0.5 * (w[0] + w[1]), 0.5 * (w[1] - w[0]));
        for (x, g) in gauss(n) {
            let (p, d) = c.d1(m + h * x);
            let (x, y, dx, dy) = ((p - o).dot(ex), (p - o).dot(ey), d.dot(ex), d.dot(ey));
            let k = sign * g * h;
            sum[0] += k * x * x * x * dy / 3.0;
            sum[1] -= k * y * y * y * dx / 3.0;
            sum[2] += k * 0.5 * x * x * y * dy;
        }
    }
}

/// How the volume of a body lies around its centre: the products of two coordinates measured from there, xx, yy, zz, yz, zx and xy,
/// integrated over it. For a sheet, such as a section, its area takes the place of the volume.
pub fn squares(body: &Body) -> Res<[f64; 6]> {
    if let Some(m) = body.mesh() { return Ok(m.squares(m.center(body.sheet), body.sheet)); }
    let c = body.mass()?.center;
    let ready = Ready::new(body, None);
    let of_face = &ready.of_face;
    let skins: Vec<&Skin> = (0..body.parts.faces.len()).map(|i| ready.skin(i)).collect::<Res<_>>()?;
    let one = |i: usize| -> [f64; 6] {
        let s = skins[i];
        let (SurfKind::Plane, Some(n)) = (s.surf.kind, s.normal(0.0, 0.0)) else { return s.squares(c, body.sheet) };
        // from the foot of the centre, so that nothing large is taken away from something large
        let on = of_face[i].first().and_then(|(e, _)| ready.curve(*e)).map_or(s.surf.at.o, |c| c.d0(c.a));
        let (ex, h) = (s.surf.at.x, (on - c).dot(n));
        let (o, ey) = (c + n * h, n.cross(ex));
        let (mut a, mut mx, mut my, mut q) = (0.0, 0.0, 0.0, [0.0; 3]);
        for (e, k) in &of_face[i] {
            let Some(l) = ready.curve(*e) else { continue };
            let side = &body.parts.edges[*e].sides[*k];
            flat_pass(l, side.reversed, o, ex, ey, &mut a, &mut mx, &mut my);
            flat_squares(l, side, o, ex, ey, &mut q);
        }
        let g = n * h;
        let two = |i: usize, j: usize| {
            let (g, x, y) = ((coord(g, i), coord(g, j)), (coord(ex, i), coord(ex, j)), (coord(ey, i), coord(ey, j)));
            g.0 * g.1 * a + (g.0 * x.1 + g.1 * x.0) * mx + (g.0 * y.1 + g.1 * y.0) * my + x.0 * x.1 * q[0] + y.0 * y.1 * q[1] + (x.0 * y.1 + x.1 * y.0) * q[2]
        };
        [two(0, 0), two(1, 1), two(2, 2), two(1, 2), two(2, 0), two(0, 1)].map(|v| if body.sheet { v } else { v * h })
    };
    let all: Vec<[f64; 6]> = if skins.len() > MANY { crate::fail::shared(|| (0..skins.len()).into_par_iter().map(one).collect()) } else { (0..skins.len()).map(one).collect() };
    let sum: [f64; 6] = std::array::from_fn(|k| all.iter().map(|s| s[k]).sum::<f64>() / if body.sheet { 1.0 } else { 5.0 });
    if sum.iter().all(|v| v.is_finite()) { Ok(sum) } else { None.because("the body cannot be weighed") }
}

/// What is known of a face wherever it is used: nothing in it depends on the body around it.
#[derive(Clone)]
struct FaceRaw { sum: Sum, holes: Vec<usize>, bounds: Aabb3, mid: Vec3, kind: FaceKind, convex: Option<bool> }
#[derive(Clone)]
struct EdgeRaw { bounds: Aabb3, len: f64, mid: Vec3, kind: EdgeKind, bend: Bend }
/// All of a body, and the place its integrals are measured from.
pub struct Raw { o: Vec3, /** Bodies that are made from each other have most of them in common. */ faces: Vec<Arc<FaceRaw>>, edges: Vec<Arc<EdgeRaw>> }

/// A face as far as it matters where two of them are held against each other.
pub struct Look { pub kind: FaceKind, pub convex: Option<bool>, pub bounds: Aabb3, pub mid: Vec3 }

impl Raw {
    pub fn rooms(&self) -> impl Iterator<Item = Aabb3> { self.faces.iter().map(|f| f.bounds) }
    pub fn looks(&self) -> impl Iterator<Item = Look> { self.faces.iter().map(|f| Look { kind: f.kind, convex: f.convex, bounds: f.bounds, mid: f.mid }) }
    /// The box around it and how large that is.
    pub fn bounds(&self) -> (Aabb3, f64) {
        let b = self.rooms().fold(Aabb3::EMPTY, |a, b| a.union(b));
        let size = if b.is_empty() { 0.0 } else { b.size().norm() };
        (tidy_box(b, size), size)
    }
}

/// Where the faces and edges of a body were in the one it was made from, if they are the very same ones. They need not be measured again,
/// so a hole in a part of a thousand faces costs what its own faces cost.
pub struct Carried { pub from: Body, pub faces: Vec<Option<usize>>, pub edges: Vec<Option<usize>> }
/// The same without the body, which must not be held on to: it would hold the one before it, and so on.
pub struct Carry { raw: Arc<Raw>, faces: Vec<Option<usize>>, edges: Vec<Option<usize>>, /** How its two sides lie there is still right. */ bends: Vec<bool> }
impl Carry {
    /** Faces and edges that were not there before. */ pub fn news(&self) -> [usize; 2] { [&self.faces, &self.edges].map(|v| v.iter().filter(|x| x.is_none()).count()) }
    /// With what another body tells of the faces and edges that are still missing. Both have to be measured from the same place.
    pub fn and(mut self, o: Self) -> Self {
        if self.raw.o != o.raw.o { return self; }
        let (f, e) = (self.raw.faces.len(), self.raw.edges.len());
        let all = |a: &[Arc<FaceRaw>], b: &[Arc<FaceRaw>]| a.iter().chain(b).cloned().collect();
        self.raw = Arc::new(Raw { o: o.raw.o, faces: all(&self.raw.faces, &o.raw.faces), edges: self.raw.edges.iter().chain(&o.raw.edges).cloned().collect() });
        for (a, b) in self.faces.iter_mut().zip(&o.faces) { *a = a.or(b.map(|i| i + f)); }
        for (i, (a, b)) in self.edges.iter_mut().zip(&o.edges).enumerate() { if a.is_none() && let Some(b) = b { *a = Some(b + e); self.bends[i] = o.bends[i]; } }
        self
    }
}

impl Carried {
    pub fn of(self, body: &Parts) -> Option<Carry> {
        let raw = self.from.known_raw()?.clone();
        let old = &self.from.parts;
        // a flat face that was cut elsewhere still looks the same way
        let like = |i: usize, j: usize| {
            if self.faces[i] == Some(j) { return true; }
            let (f, g) = (&body.faces[i], &old.faces[j]);
            let ((Some(s), l), (Some(t), m)) = (bt::surface(f), bt::surface(g)) else { return false };
            matches!(raw.faces[j].kind, FaceKind::Flat { .. }) && Arc::ptr_eq(&s, &t) && l == m && f.orientation() == g.orientation()
        };
        let bends = self.edges.iter().zip(&body.edges).map(|(j, e)| j.is_some_and(|j| {
            let o = &old.edges[j];
            // (a face that was worked on stands at another place now, and so its edges may have their sides the other way round)
            let as_before = |a: &Side, b: &Side| a.reversed == b.reversed && like(a.face, b.face);
            match (&e.sides[..], &o.sides[..]) { ([a], [b]) => as_before(a, b), ([a, b], [c, d]) => as_before(a, c) && as_before(b, d) || as_before(a, d) && as_before(b, c), _ => false }
        })).collect();
        Some(Carry { raw, faces: self.faces, edges: self.edges, bends })
    }
}

/// What a body needs to be measured, each worked out when it is asked for.
struct Ready<'a> { body: &'a Body, known: Option<Arc<Carry>>, curves: Vec<OnceLock<Option<Box<Curve>>>>, skins: Vec<OnceLock<Res<Box<Skin>>>>, /** The edges of every face that has to be measured and which of their sides, so that a face does not search the whole list. */ of_face: Vec<Vec<(usize, usize)>> }

impl<'a> Ready<'a> {
    fn new(body: &'a Body, known: Option<Arc<Carry>>) -> Self {
        let parts = &body.parts;
        let new = |f: usize| known.as_ref().is_none_or(|k| k.faces[f].is_none());
        let mut of_face: Vec<Vec<(usize, usize)>> = vec![vec![]; parts.faces.len()];
        for (i, e) in parts.edges.iter().enumerate() { for (k, s) in e.sides.iter().enumerate().filter(|s| new(s.1.face)) { of_face[s.face].push((i, k)); } }
        Self { body, known, curves: std::iter::repeat_with(OnceLock::new).take(parts.edges.len()).collect(), skins: std::iter::repeat_with(OnceLock::new).take(parts.faces.len()).collect(), of_face }
    }
    fn curve(&self, e: usize) -> Option<&Curve> { self.curves[e].get_or_init(|| { let c = Curve::of(&self.body.parts.edges[e].edge); if c.is_none() { note("measure", &"an edge has no curve"); } c.map(Box::new) }).as_deref() }
    fn skin(&self, f: usize) -> Res<&Skin> { self.skins[f].get_or_init(|| Skin::of(&self.body.parts.faces[f]).map(Box::new)).as_deref().map_err(KernelError::clone) }
    fn old_face(&self, i: usize) -> Option<&Arc<FaceRaw>> { let k = self.known.as_ref()?; k.faces[i].map(|j| &k.raw.faces[j]) }
    fn old_edge(&self, i: usize) -> Option<&Arc<EdgeRaw>> { let k = self.known.as_ref()?; k.edges[i].map(|j| &k.raw.edges[j]) }
    fn edge_box(&self, e: usize) -> Aabb3 { self.old_edge(e).map_or_else(|| self.curve(e).map_or(Aabb3::EMPTY, Curve::bounds), |r| r.bounds) }
    /// For every face or edge, on all cores if there is much to do.
    fn each<T: Send>(&self, n: usize, new: usize, f: impl Fn(usize) -> T + Sync + Send) -> Vec<T> { if new > MANY { (0..n).into_par_iter().map(f).collect() } else { (0..n).map(f).collect() } }
    fn news(&self) -> usize { self.known.as_ref().map_or(self.skins.len(), |k| k.faces.iter().filter(|f| f.is_none()).count()) }

    /// The integrals over all faces.
    fn weigh(&self) -> Res<Weight> {
        let (body, parts) = (self.body, &self.body.parts);
        let boxes: Vec<Aabb3> = (0..parts.edges.len()).map(|e| self.edge_box(e)).collect();
        // (any place near the body will do to measure from, but it has to be the same one each time)
        let around = boxes.iter().fold(Aabb3::EMPTY, |a, b| a.union(*b));
        let (o, size) = if around.is_empty() { (Vec3::ZERO, 0.0) } else { (self.known.as_ref().map_or(around.center(), |k| k.raw.o), around.size().norm()) };

        // For a flat face also which of its loops are holes.
        let summed = |i: usize| -> Res<(Sum, Vec<usize>)> {
            if let Some(r) = self.old_face(i) { return Ok((r.sum, r.holes.clone())); }
            let s = self.skin(i)?;
            let (SurfKind::Plane, Some(n)) = (s.surf.kind, s.normal(0.0, 0.0)) else { return Ok((s.sum(o, body.sheet), vec![])) };
            let (ex, rings) = (s.surf.at.x, &parts.rows[i].rings);
            let base = rings.iter().flat_map(|r| &r.passes).find_map(|p| Curve::of(&p.edge)).map_or(s.surf.at.o, |c| c.d0(c.a));
            let ey = n.cross(ex);
            let turned = parts.faces[i].as_shape().orientation() == Orientation::Reversed;
            // (a loop that was there before, seen from the same place, is not gone along again)
            let wires: Vec<(usize, f64, f64, f64)> = rings.iter().enumerate().filter(|r| !r.1.passes.is_empty()).map(|(w, r)| {
                let from = [base, ex, ey];
                if let Ok(l) = r.sum.lock() && let Some((at, t, [a, x, y])) = *l && at == from && t == turned { return (w, a, x, y); }
                let mut sum = [0.0; 3];
                let [a, x, y] = &mut sum;
                for p in &r.passes { if let Some(back) = p.reversed && let Some(c) = Curve::of(&p.edge) { flat_pass(&c, back != turned, base, ex, ey, a, x, y); } }
                if let Ok(mut l) = r.sum.lock() { *l = Some((from, turned, sum)); }
                (w, sum[0], sum[1], sum[2])
            }).collect();
            let (a, mx, my) = wires.iter().fold((0.0, 0.0, 0.0), |s, w| (s.0 + w.1, s.1 + w.2, s.2 + w.3));
            let h = (base - o).dot(n);
            // Position relative to `o`, integrated over the face.
            let first = (base - o) * a + ex * mx + ey * my;
            let sum = if body.sheet { Sum { area: a, flux: 0.0, moment: first } } else { Sum { area: a, flux: h * a, moment: first * h } };
            Ok((sum, wires.iter().filter(|w| w.1 < 0.0).map(|w| w.0).collect()))
        };
        let n = self.skins.len();
        let faces: Vec<(Sum, Vec<usize>)> = if self.news() > MANY { (0..n).into_par_iter().with_max_len(1).map(summed).collect::<Res<_>>()? } else { (0..n).map(summed).collect::<Res<_>>()? };

        let mut total = Sum::default();
        faces.iter().for_each(|s| total.add(s.0, 1.0));
        let volume = if body.sheet { 0.0 } else { total.flux / 3.0 };
        let center = if body.sheet { o + total.moment / total.area } else { o + total.moment / (4.0 * volume) };
        let mass = Mass { volume, area: total.area, center: if center.is_finite() { tidy(center, size) } else { o } };
        Ok(Weight { mass, o, faces })
    }
}

/// From so many faces on, a body is measured on all cores.
const MANY: usize = 48;

/// Volume, area and centre of a body, and of every face its integrals and which of its loops are holes.
pub struct Weight { pub mass: Mass, o: Vec3, faces: Vec<(Sum, Vec<usize>)> }
impl Weight { pub fn only(mass: Mass) -> Self { Self { mass, o: Vec3::ZERO, faces: vec![] } } }

/// Volume, area and centre alone. Boxes, curvatures and how faces meet take about as long again.
pub fn weigh(body: &Body, known: Option<Arc<Carry>>) -> Res<Weight> { Ready::new(body, known).weigh() }

/// Everything. `weight` may be known already.
pub fn measure(body: &Body, weight: &Worked<Res<Weight>>, known: Option<Arc<Carry>>) -> Res<(Arc<Raw>, Mass)> {
    let parts = &body.parts;
    let ready = Ready::new(body, known);
    let weight = weight.get_or(|| ready.weigh()).as_ref().map_err(KernelError::clone)?;
    let new = ready.news();
    let faces: Vec<Arc<FaceRaw>> = ready.each(parts.faces.len(), new, |i| {
        if let Some(r) = ready.old_face(i) { return Ok(r.clone()); }
        let s = ready.skin(i)?;
        let bounds = s.bounds(ready.of_face[i].iter().fold(Aabb3::EMPTY, |b, (e, _)| b.union(ready.edge_box(*e))));
        let (kind, mut mid) = (s.kind(), bounds.center());
        if let FaceKind::Flat { normal } = kind {
            let on = ready.of_face[i].first().and_then(|(e, _)| ready.curve(*e)).map_or(mid, |c| c.d0(c.a));
            mid = mid - normal * (mid - on).dot(normal);
        }
        Ok(Arc::new(FaceRaw { sum: weight.faces[i].0, holes: weight.faces[i].1.clone(), bounds, mid, kind, convex: if matches!(kind, FaceKind::Flat { .. }) { None } else { s.convex() } }))
    }).into_iter().collect::<Res<_>>()?;
    let edges: Vec<Arc<EdgeRaw>> = ready.each(parts.edges.len(), new, |i| {
        let old = ready.old_edge(i);
        if let Some(r) = old && ready.known.as_ref().is_some_and(|k| k.bends[i]) { return Ok(r.clone()); }
        let bounds = ready.edge_box(i);
        let Some(c) = ready.curve(i) else { return Ok(Arc::new(EdgeRaw { kind: EdgeKind::Other, bounds, len: 0.0, mid: bounds.center(), bend: Bend::Smooth })) };
        let bend = bend(&parts.edges[i], c, &|f| ready.skin(f))?;
        if let Some(r) = old { return Ok(if r.bend == bend { r.clone() } else { Arc::new(EdgeRaw { bend, ..EdgeRaw::clone(r) }) }); }
        let kind = match c.seen() {
            CurveKind::Line { d, .. } => EdgeKind::Line { dir: d },
            CurveKind::Circle { at, r } => EdgeKind::Circle { center: at.o, axis: at.z, r },
            _ => EdgeKind::Other,
        };
        let mid = match c.kind { CurveKind::Circle { at, .. } if c.is_full() => at.o, _ => c.d0(c.half()) };
        Ok(Arc::new(EdgeRaw { kind, bounds, len: c.length(), mid, bend }))
    }).into_iter().collect::<Res<_>>()?;
    Ok((Arc::new(Raw { o: weight.o, faces, edges }), weight.mass))
}

/// What is said of a body by what was measured.
pub fn told(body: &Body, raw: &Raw, mass: Mass) -> Info {
    let (faces, edges, parts) = (&raw.faces, &raw.edges, &body.parts);
    let (bounds, size) = raw.bounds();

    let origin = |t: &[u32]| (Origin { feature: t[0], role: 0 }, t[1..].iter().copied().filter(|f| *f != crate::score::KEPT).collect::<Vec<_>>());
    let of_faces = faces.iter().zip(&body.face_tags).map(|(r, t)| { let (origin, also) = origin(t); FaceInfo { kind: r.kind, bounds: tidy_box(r.bounds, size), mid: tidy(r.mid, size), area: r.sum.area, convex: r.convex, origin, also } }).collect();
    let of_edges = edges.iter().zip(&body.edge_tags).zip(&parts.edges).map(|((r, t), e)| {
        let (origin, also) = origin(t);
        let sides = [e.sides.first().map_or(0, |s| s.face), e.sides.get(1).or(e.sides.first()).map_or(0, |s| s.face)];
        let inner = e.sides.iter().any(|s| faces[s.face].holes.contains(&s.wire));
        EdgeInfo { kind: r.kind, bounds: tidy_box(r.bounds, size), len: r.len, mid: tidy(r.mid, size), bend: r.bend, inner, faces: sides, origin, also }
    }).collect();
    Info { faces: of_faces, edges: of_edges, mass, bounds }
}

fn bend<'a>(e: &crate::body::RealEdge, c: &Curve, skin: &dyn Fn(usize) -> Res<&'a Skin>) -> Res<Bend> {
    let [s, r] = &e.sides[..] else { return Ok(Bend::Convex) };
    let (a, b) = (skin(s.face)?, skin(r.face)?);
    // A free-form neighbour meets the other face only to within its own accuracy.
    let loose = [a, b].iter().any(|s| matches!(s.surf.kind, SurfKind::Other));
    let limit = if loose { 1e-2 } else { 1e-3 };
    let mut most = 0.0f64;
    for k in [0.5, 0.15, 0.85] {
        let t = c.a + (c.b - c.a) * k;
        let normal = |k: &Skin, s: &Side| { let q = k.uv_at(&e.edge, s.reversed, t)?; k.normal(q.x, q.y) };
        let (Some(n1), Some(n2), Some(d)) = (normal(a, s), normal(b, r), c.d1(t).1.normalized()) else { continue };
        // Into the first face, square to the edge.
        let into = n1.cross(if s.reversed { -d } else { d });
        let x = into.dot(n2);
        // Two faces back to back: a knife edge.
        let x = if x.abs() < limit && n1.dot(n2) < 0.0 { -1.0 } else { x };
        if x.abs() > most.abs() { most = x; }
    }
    Ok(if most.abs() < limit { Bend::Smooth } else if most < 0.0 { Bend::Convex } else { Bend::Concave })
}

/// By how much the two faces of an edge turn there, from no corner at all (0) to a knife (pi), at nine places along it. An edge that sticks
/// out and one that goes in count the same. Nothing for the rim of a surface.
pub fn turns(body: &Body, edge: usize) -> Option<Vec<f64>> {
    let e = body.parts.edges.get(edge)?;
    let [s, r] = &e.sides[..] else { return None };
    let (c, a, b) = (Curve::of(&e.edge)?, Skin::of(&body.parts.faces[s.face]).ok()?, Skin::of(&body.parts.faces[r.face]).ok()?);
    let all: Vec<f64> = (0..9).filter_map(|i| {
        // not at its ends, where a cone can have its tip
        let t = c.a + (c.b - c.a) * (0.02 + 0.12 * i as f64);
        let normal = |k: &Skin, s: &Side| { let q = k.uv_at(&e.edge, s.reversed, t)?; k.normal(q.x, q.y) };
        let (n, m) = (normal(&a, s)?, normal(&b, r)?);
        Some(n.cross(m).norm().atan2(n.dot(m)))
    }).collect();
    (!all.is_empty()).then_some(all)
}

/// Which edges are smooth, without measuring anything else.
pub fn smooth(body: &Body) -> Res<Vec<bool>> {
    if let Some(i) = body.known() { return Ok(i.edges.iter().map(|e| e.bend == Bend::Smooth).collect()); }
    crate::fail::shared(|| {
        let skins: Vec<Skin> = body.parts.faces.par_iter().map(Skin::of).collect::<Res<_>>()?;
        Ok(body.parts.edges.par_iter().map(|e| Curve::of(&e.edge).is_none_or(|c| bend(e, &c, &|f| Ok(&skins[f])).is_ok_and(|b| b == Bend::Smooth))).collect())
    })
}

/// A box about as large as the body, found from its edges and the round faces between them.
pub fn rough_box(body: &Body) -> Aabb3 {
    let mut b = Aabb3::EMPTY;
    for e in &body.parts.edges { if let Some(c) = Curve::of(&e.edge) { for i in 0..=8 { let p = c.d0(c.a + (c.b - c.a) * i as f64 / 8.0); if p.is_finite() { b = b.include(p); } } } }
    for f in &body.parts.faces {
        let Ok(s) = Surf::of(f) else { continue };
        let r = match s.kind { SurfKind::Sphere { r } => r, SurfKind::Torus { major, minor } => major.abs() + minor, _ => continue };
        // a small piece of a large ball says little about it
        if b.is_empty() || r < 0.5 * b.size().norm() { let r = Vec3::new(r, r, r); b = b.include(s.at.o - r).include(s.at.o + r); }
    }
    b
}

/// Edges that go on smoothly from the chosen ones, between the same faces or faces that go over
/// into those smoothly. Gives each new edge, the one it goes on from, and which face goes on as which.
pub fn onwards(body: &Body, chosen: &[usize]) -> Res<Vec<(usize, usize, [(usize, usize); 2])>> {
    const SAME: f64 = 5e-3;
    let (info, parts) = (body.edges()?, &body.parts);
    let mut corners = occt_topo::IndexedMapOfShape::new();
    let mut at: Vec<Vec<(usize, bool)>> = vec![];
    let ends: Vec<[usize; 2]> = parts.edges.iter().enumerate().map(|(i, e)| {
        let (a, b) = occt_topo::top_exp::vertices(&e.edge.oriented(Orientation::Forward), false);
        [(a, false), (b, true)].map(|(v, end)| {
            let k = corners.add(v.as_shape()) - 1;
            if k >= at.len() { at.resize(k + 1, vec![]); }
            at[k].push((i, end));
            k
        })
    }).collect();
    // The way into an edge from one of its ends, and the normals of its two faces there.
    let look = |i: usize, end: bool| -> Option<(Vec3, [(usize, Vec3); 2])> {
        let e = &parts.edges[i];
        let (c, [s, r]) = (Curve::of(&e.edge)?, &e.sides[..]) else { return None };
        let t = if end { c.b } else { c.a };
        let normal = |s: &Side| { let k = Skin::of(&parts.faces[s.face]).ok()?; let q = k.uv_at(&e.edge, s.reversed, t)?; Some((s.face, k.normal(q.x, q.y)?)) };
        Some((c.d1(t).1.normalized()? * if end { -1.0 } else { 1.0 }, [normal(s)?, normal(r)?]))
    };
    let mut done: std::collections::HashSet<usize> = chosen.iter().copied().collect();
    let (mut out, mut todo) = (vec![], chosen.to_vec());
    while let Some(i) = todo.pop() {
        if ends[i][0] == ends[i][1] { continue; }
        for end in [false, true] {
            let near: Vec<(usize, bool)> = at[ends[i][end as usize]].iter().copied().filter(|(j, _)| *j != i && info[*j].bend == info[i].bend && ends[*j][0] != ends[*j][1]).collect();
            if near.is_empty() { continue; }
            let Some((d, n)) = look(i, end) else { continue };
            let next: Vec<(usize, [(usize, usize); 2])> = near.iter().filter_map(|(j, end)| {
                let (e, m) = look(*j, *end)?;
                let like = |a: Vec3, b: Vec3| a.dist(b) < SAME;
                if !like(d, -e) { return None; }
                [[0, 1], [1, 0]].iter().find(|o| (0..2).all(|k| like(n[k].1, m[o[k]].1))).map(|o| (*j, [0, 1].map(|k| (n[k].0, m[o[k]].0))))
            }).collect();
            let [(j, faces)] = next[..] else { continue };
            if done.insert(j) { out.push((j, i, faces)); todo.push(j); }
        }
    }
    Ok(out)
}

/// True if the port sees the surface as one of its elementary kinds.
pub fn elementary(f: &Face) -> bool { Surf::of(f).is_ok_and(|s| !matches!(s.kind, SurfKind::Other)) }

#[cfg(test)]
mod tests {
    use super::*;
    use occt_geom::{BSplineSurface, Surface as OSurface, geom2d::Circle2d};
    use occt_gp::{Ax2d, Dir2d, Pnt};

    /// The surface z = u v in many pieces, inside of a circle, has integrals that can be written down.
    #[test]
    fn a_round_piece_of_a_surface_with_many_knots() {
        for (p, q, n) in [(3, 3, 30), (2, 5, 12), (1, 3, 40)] {
            let knots = |n: usize| -> Vec<f64> { (0..=n).map(|i| { let x = i as f64 / n as f64; 10.0 * x + 0.1 * (9.0 * x).sin() * x * (1.0 - x) }).collect() };
            let (ku, kv) = (knots(n), knots(n + 3));
            let times = |p: i32, n: usize| -> Vec<i32> { (0..=n).map(|i| if i == 0 || i == n { p + 1 } else { 1 }).collect() };
            // where a pole stands that makes the surface follow its own parameters
            let places = |p: usize, k: &[f64]| -> Vec<f64> { let all: Vec<f64> = std::iter::repeat_n(k[0], p).chain(k.iter().copied()).chain(std::iter::repeat_n(k[k.len() - 1], p)).collect(); (0..k.len() + p - 1).map(|i| all[i + 1..=i + p].iter().sum::<f64>() / p as f64).collect() };
            let (gu, gv) = (places(p, &ku), places(q, &kv));
            let poles: Vec<Pnt> = gu.iter().flat_map(|u| gv.iter().map(move |v| Pnt::new(*u, *v, u * v))).collect();
            let s = BSplineSurface::new(&poles, gv.len(), &ku, &kv, &times(p as i32, n), &times(q as i32, n + 3), p as i32, q as i32, false, false).unwrap();
            let face = occt_topo::Builder.make_face(Some(std::sync::Arc::new(OSurface::BSpline(s))), 1e-7);
            let (c, d, r) = (4.3, 5.1, 3.7);
            let ring = Circle2d::new(&Ax2d::new(Pnt2d::new(c, d), Dir2d::new(1.0, 0.0).unwrap()), r, true).unwrap();
            let skin = Skin { surf: Surf::of(&face).unwrap(), turned: false, face, passes: vec![Pass { pc: std::sync::Arc::new(Curve2d::Circle(ring)), a: 0.0, b: TAU, reversed: false }], uv: [c - r, c + r, d - r, d + r], rect: false, seeds: OnceLock::new() };
            assert!(Strips::new(&skin, skin.surf.fast().unwrap(), d - r, 2 * p + 1).is_some());
            let (got, a) = (skin.sum(Vec3::ZERO, false), r * r * std::f64::consts::PI);
            let flux = -c * d * a;
            let moment = Vec3::new(-d * (c * c + r * r / 4.0) * a, -c * (d * d + r * r / 4.0) * a, 0.0);
            assert!((got.flux - flux).abs() < 1e-7 * flux.abs(), "{p} {q}: {} {flux}", got.flux);
            assert!((got.moment.x - moment.x).abs() < 1e-7 * moment.x.abs() && (got.moment.y - moment.y).abs() < 1e-7 * moment.y.abs(), "{p} {q}: {:?} {moment:?}", got.moment);
        }
    }
}
