//! Makes a body longer or shorter by a factor of its own along X, Y and Z, exactly.
//!
//! What can keep its kind does: planes and lines always, cylinders, cones and everything turned where their axis allows it.
//! A circle becomes an ellipse, a round wall one that stands on an ellipse. What has no such form, a ball or a ring that is
//! pressed from the side, becomes a rational spline, which is exact as well. Only its parameters run differently then, and
//! the lines of the edges on it follow that.
use crate::body::{Body, Parts, all};
use crate::fail::{Explain, Res};
use crate::fit;
use crate::geom::{Curve, CurveKind, Surf, basis_surface, dir, pnt};
use crate::measure::Skin;
use crate::patch::curve2;
use kern_math::{Vec2, Vec3};

use kern_script::kernel::{KernelError, Nurbs};
use occt_bop::ShapeKey;
use occt_brepbuilder2::modifier::{Modification, Modifier, NewSurface, Unplaced};
use occt_brepbuilder2::{Error, Result};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, BezierCurve, BezierSurface, Circle, ConicalSurface, Curve as OCurve, CylindricalSurface, Ellipse, GeomCurve, GeomSurface, HCurve, HSurface, Line, Plane, Surface as OSurface,
    SurfaceOfLinearExtrusion, SurfaceOfRevolution, TrimmedCurve,
};
use occt_gp::{Ax1, Ax2, Ax3, Dir2d, Pnt, Pnt2d};
use occt_topo::brep::{Continuity, tool as bt};
use occt_topo::{Edge, Face, Location, Orientation, ShapeEnum, Vertex};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

const WHAT: &str = "the body cannot be scaled";
/// How near the lines of edges on splines come, in parameters.
const CLOSE: f64 = 1e-9;

/// Every place moves away from `at` by the factors `k`.
#[derive(Clone, Copy)]
pub(crate) struct Warp { pub at: Vec3, pub k: Vec3 }

impl Warp {
    fn dir(&self, v: Vec3) -> Vec3 { Vec3::new(v.x * self.k.x, v.y * self.k.y, v.z * self.k.z) }
    pub(crate) fn point(&self, p: Vec3) -> Vec3 { self.at + self.dir(p - self.at) }
    fn pnt(&self, p: &Pnt) -> Pnt { pnt(self.point(crate::geom::at(p))) }
    fn most(&self) -> f64 { self.k.x.max(self.k.y).max(self.k.z) }
}

/// How a parameter runs on after the change.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Way {
    /// `t` becomes `t * by + from`.
    Even { by: f64, from: f64 },
    /// An angle becomes the parameter of a rational spline that runs through equal arcs, the first one from `start`.
    Arcs { start: f64, step: f64, n: usize },
}
pub(crate) const SAME: Way = Way::Even { by: 1.0, from: 0.0 };

impl Way {
    pub(crate) fn at(&self, t: f64) -> f64 {
        match *self {
            Way::Even { by, from } => t * by + from,
            Way::Arcs { start, step, n } => {
                let i = ((t - start) / step).floor().clamp(0.0, n as f64 - 1.0);
                let (lo, half) = (start + i * step, 0.5 * step);
                lo + half * (1.0 + (0.5 * (t - lo - half)).tan() / (0.5 * half).tan())
            }
        }
    }
    /// Where it is not smooth.
    fn joints(&self) -> Vec<f64> { match *self { Way::Even { .. } => vec![], Way::Arcs { start, step, n } => (0..=n).map(|i| start + step * i as f64).collect() } }
    fn even(&self) -> bool { matches!(self, Way::Even { .. }) }
}

fn close(a: f64, b: f64) -> bool { (a - b).abs() <= 1e-13 * a.abs().max(b.abs()) }
fn square(a: Vec3, b: Vec3) -> bool { a.dot(b).abs() <= 1e-13 * a.norm() * b.norm() }

/// An ellipse from any two of its half diameters that belong together, and by how much its angle runs behind theirs.
fn oval(o: Vec3, p: Vec3, q: Vec3) -> Option<(OCurve, f64)> {
    let ax = |p: Vec3, q: Vec3| Some(Ax2::new(pnt(o), dir(p.cross(q)).ok()?, dir(p).ok()?).ok()?);
    let (a, b) = (p.norm(), q.norm());
    if close(a, b) && square(p, q) { return Some((OCurve::Circle(Circle::new(ax(p, q)?, a).ok()?), 0.0)); }
    let turn = if square(p, q) { if a > b { 0.0 } else { -FRAC_PI_2 } } else { 0.5 * (2.0 * p.dot(q)).atan2(p.norm2() - q.norm2()) };
    // of the two ends of the long diameter the one that lets a full turn begin at no less than 0
    let turn = if turn > 0.0 { turn - PI } else { turn };
    let (s, c) = if turn == -FRAC_PI_2 { (-1.0, 0.0) } else { turn.sin_cos() };
    let (p, q) = (p * c + q * s, q * c - p * s);
    Some((OCurve::Ellipse(Ellipse::new(ax(p, q)?, p.norm(), q.norm()).ok()?), -turn))
}

/// The curve afterwards, without its ends, if it keeps a form of its own.
fn curve(w: &Warp, c: &OCurve) -> Option<(OCurve, Way)> {
    let v = |d: &occt_gp::Dir| Vec3::new(d.x(), d.y(), d.z());
    let round = |p: &Ax2, a: f64, b: f64| { let (c, from) = oval(w.point(crate::geom::at(p.location())), w.dir(v(p.x_direction()) * a), w.dir(v(p.y_direction()) * b))?; Some((c, Way::Even { by: 1.0, from })) };
    Some(match c {
        OCurve::Line(l) => {
            let p = l.position();
            let d = w.dir(v(p.direction()));
            (OCurve::Line(Line::new(Ax1::new(w.pnt(p.location()), dir(d).ok()?))), Way::Even { by: d.norm(), from: 0.0 })
        }
        OCurve::Circle(c) => round(c.position(), c.radius(), c.radius())?,
        OCurve::Ellipse(c) => round(c.position(), c.major_radius(), c.minor_radius())?,
        OCurve::BSpline(s) => {
            let poles = s.poles().iter().map(|p| w.pnt(p)).collect();
            let (k, m, d, p) = (s.knots().to_vec(), s.multiplicities().to_vec(), s.degree(), s.is_periodic());
            (OCurve::BSpline(match s.weights_opt() { Some(g) => BSplineCurve::new_rational(poles, g.to_vec(), k, m, d, p, false), None => BSplineCurve::new(poles, k, m, d, p) }.ok()?), SAME)
        }
        OCurve::Bezier(s) => {
            let poles = s.poles().iter().map(|p| w.pnt(p)).collect();
            (OCurve::Bezier(match s.weights_opt() { Some(g) => BezierCurve::new_rational(poles, g.to_vec()), None => BezierCurve::new(poles) }.ok()?), SAME)
        }
        OCurve::Trimmed(t) => curve(w, t.basis_curve())?,
        _ => return None,
    })
}

/// A curve of any kind between two parameters. What has no form of its own is followed by a spline.
pub(crate) fn along(w: &Warp, c: &HCurve, a: f64, b: f64) -> Res<(HCurve, Way)> {
    if let Some((c, way)) = curve(w, c) { return Ok((Arc::new(c), way)); }
    let c = Curve::new(c.clone(), None, a, b);
    let s = fit::curve(&c.breaks(), 1e-9, |t| Some(w.point(c.d0(t))), |t, p| p.dist(w.point(c.d0(t)))).because(WHAT)?;
    let s = BSplineCurve::new(s.poles.iter().map(|p| pnt(*p)).collect(), s.knots.at, s.knots.times, fit::DEGREE as i32, false).because(WHAT)?;
    Ok((Arc::new(OCurve::BSpline(s)), SAME))
}

/// Axes that may be left-handed, as those of a mirrored body are.
pub(crate) fn stand(o: Vec3, x: Vec3, y: Vec3, z: Vec3) -> Res<Ax3> {
    let mut a = Ax3::from_ax2(&Ax2::new(pnt(o), dir(z)?, dir(x)?).because(WHAT)?);
    if z.cross(x).dot(y) < 0.0 { a.y_reverse(); }
    Ok(a)
}

/// A line of a surface as poles with weights, and how its parameter runs there.
pub(crate) struct Strand { pub degree: usize, pub knots: Vec<f64>, pub poles: Vec<(Vec3, f64)>, pub way: Way }

impl Strand {
    fn new(n: Nurbs<Vec3>, way: Way) -> Self { Self { degree: n.degree, poles: n.poles.iter().enumerate().map(|(i, p)| (*p, n.weights.get(i).copied().unwrap_or(1.0))).collect(), knots: n.knots, way } }
    /// Arcs of an ellipse from `lo` to `hi`, a quarter at most each.
    fn arcs(o: Vec3, p: Vec3, q: Vec3, lo: f64, hi: f64) -> Self {
        let mut n = Nurbs::oval(o, p, q, lo, hi - lo);
        let parts = (n.poles.len() - 1) / 2;
        let step = (hi - lo) / parts as f64;
        for k in &mut n.knots { *k = lo + *k * step; }
        Self::new(n, Way::Arcs { start: lo, step, n: parts })
    }
    pub(crate) fn of(c: &HCurve, lo: f64, hi: f64) -> Option<Self> {
        let c = Curve::new(c.clone(), None, lo, hi);
        Some(match c.kind {
            crate::geom::CurveKind::Circle { at, r } => Self::arcs(at.o, at.x * r, at.y * r, lo, hi),
            crate::geom::CurveKind::Ellipse { o, p, q } => Self::arcs(o, p, q, lo, hi),
            crate::geom::CurveKind::Other if !matches!(crate::geom::basis_curve(c.raw()), OCurve::BSpline(_)) => return None,
            _ => Self::new(c.spline()?, SAME),
        })
    }
    /// Knots without repeats, and how often each is there.
    pub(crate) fn steps(&self) -> (Vec<f64>, Vec<i32>) {
        let (mut k, mut n): (Vec<f64>, Vec<i32>) = (vec![], vec![]);
        for x in &self.knots { if k.last() == Some(x) { if let Some(n) = n.last_mut() { *n += 1; } } else { k.push(*x); n.push(1); } }
        (k, n)
    }
}

/// The surface of a face afterwards.
pub(crate) struct Onto { pub surface: HSurface, pub goes: Goes }

type Anyhow = Arc<dyn Fn(f64, f64) -> (f64, f64) + Send + Sync>;
/// Where the two parameters of a surface go.
#[derive(Clone)]
pub(crate) enum Goes {
    /// Each by itself.
    Apart(Way, Way),
    /// `u` becomes the first row times `u`, `v` and 1, and `v` the second one.
    Even([[f64; 3]; 2]),
    Any(Anyhow),
}
impl Goes {
    pub(crate) fn at(&self, u: f64, v: f64) -> Vec3 {
        match self {
            Goes::Apart(a, b) => Vec3::new(a.at(u), b.at(v), 0.0),
            Goes::Even([a, b]) => Vec3::new(a[0] * u + a[1] * v + a[2], b[0] * u + b[1] * v + b[2], 0.0),
            Goes::Any(f) => { let (u, v) = f(u, v); Vec3::new(u, v, 0.0) }
        }
    }
    /// Whether straight lines stay straight, and how fast they run does not change along them.
    fn even(&self) -> bool { match self { Goes::Apart(u, v) => u.even() && v.even(), Goes::Even(_) => true, Goes::Any(_) => false } }
    /// The same for one line in this direction.
    fn even_along(&self, x: f64, y: f64) -> bool { match self { Goes::Apart(u, v) => (u.even() || x.abs() < 1e-14) && (v.even() || y.abs() < 1e-14), g => g.even() } }
}

/// A full turn with the middle of a face in its middle, so that the seam is as far away as it can be.
pub(crate) fn turn(lo: f64, hi: f64) -> [f64; 2] { let m = 0.5 * (lo + hi); if (hi - lo - TAU).abs() < 1e-9 { [lo, lo + TAU] } else { [m - PI, m + PI] } }

/// A line turned about an axis, all of it scaled.
fn turned(w: &Warp, o: Vec3, a: Vec3, line: &Strand, u: [f64; 2]) -> Res<Onto> {
    let ring = Strand::arcs(Vec3::ZERO, Vec3::X, Vec3::Y, u[0], u[1]);
    let (mut poles, mut weights) = (vec![], vec![]);
    for (c, g) in &ring.poles {
        for (p, h) in &line.poles {
            let foot = o + a * (*p - o).dot(a);
            let e = *p - foot;
            poles.push(pnt(w.point(foot + e * c.x + a.cross(e) * c.y)));
            weights.push(g * h);
        }
    }
    let ((uk, um), (vk, vm)) = (ring.steps(), line.steps());
    let s = BSplineSurface::new_rational(&poles, &weights, line.poles.len(), &uk, &vk, &um, &vm, 2, line.degree as i32, false, false).because(WHAT)?;
    Ok(Onto { surface: Arc::new(OSurface::BSpline(s)), goes: Goes::Apart(ring.way, line.way) })
}

/// A straight wall along `d` through a curve.
fn wall(w: &Warp, c: &HCurve, d: Vec3, uv: &[f64; 4]) -> Res<Onto> {
    let (c, u) = along(w, c, uv[0], uv[1])?;
    let d = w.dir(d);
    let v = Way::Even { by: d.norm(), from: 0.0 };
    if let OCurve::Circle(r) = c.as_ref() {
        let p = r.position();
        let f = |d: &occt_gp::Dir| Vec3::new(d.x(), d.y(), d.z());
        let (x, y) = (f(p.x_direction()), f(p.y_direction()));
        if square(x, d) && square(y, d) { return Ok(Onto { surface: Arc::new(OSurface::Cylinder(CylindricalSurface::new(stand(crate::geom::at(p.location()), x, y, d)?, r.radius()).because(WHAT)?)), goes: Goes::Apart(u, v) }); }
    }
    Ok(Onto { surface: Arc::new(OSurface::LinearExtrusion(SurfaceOfLinearExtrusion::new(c, dir(d)?))), goes: Goes::Apart(u, v) })
}

pub(crate) fn onto(w: &Warp, f: &Face) -> Res<Onto> {
    let surf = Surf::of(f)?;
    let raw = bt::surface(f).0.because(WHAT)?;
    let (o, x, y, z) = (surf.at.o, surf.at.x, surf.at.y, surf.at.z);
    if let OSurface::Plane(_) = basis_surface(&raw) {
        let (p, q) = (w.dir(x), w.dir(y));
        let n = p.cross(q);
        // the new axes look the way of the old ones
        let n = if z.dot(x.cross(y)) < 0.0 { -n } else { n };
        return Ok(Onto { surface: Arc::new(OSurface::Plane(Plane::new(stand(w.point(o), p, q, n)?))), goes: Goes::Apart(SAME, SAME) });
    }
    let uv = Skin::of(f)?.uv();
    // whether all that is turned about this axis still is afterwards
    let still = |x: Vec3, y: Vec3, z: Vec3| { let (p, q, r) = (w.dir(x), w.dir(y), w.dir(z)); close(p.norm(), q.norm()) && square(p, q) && square(p, r) && square(q, r) };
    let v3 = |d: &occt_gp::Dir| Vec3::new(d.x(), d.y(), d.z());
    let ring = |m: Vec3, a: f64| -> Res<HCurve> { Ok(Arc::new(OCurve::Circle(Circle::new(Ax2::new(pnt(m), dir(x.cross(z))?, dir(x)?).because(WHAT)?, a).because(WHAT)?))) };
    // `line` turned about `a`, which begins at `x`
    let spin = |line: &HCurve, o: Vec3, a: Vec3, ends: [f64; 2]| -> Res<Onto> {
        let e = a.any_perp().because(WHAT)?;
        if still(e, a.cross(e), a) {
            let (c, v) = along(w, line, ends[0], ends[1])?;
            let c = if ends[1] - ends[0] < TAU - 1e-9 && matches!(c.as_ref(), OCurve::Ellipse(_) | OCurve::Circle(_)) { Arc::new(OCurve::Trimmed(TrimmedCurve::new(c, v.at(ends[0]), v.at(ends[1]), true, false).because(WHAT)?)) } else { c };
            return Ok(Onto { surface: Arc::new(OSurface::Revolution(SurfaceOfRevolution::new(c, &Ax1::new(pnt(w.point(o)), dir(w.dir(a))?)))), goes: Goes::Apart(SAME, v) });
        }
        match Strand::of(line, ends[0], ends[1]) { Some(s) => turned(w, o, a, &s, turn(uv[0], uv[1])), None => followed(w, &surf, &uv) }
    };
    let made = match basis_surface(&raw) {
        OSurface::Cylinder(c) => {
            let r = c.radius();
            // the way in which the angle runs is that of the circle, whichever side the axis shows
            let c: HCurve = Arc::new(OCurve::Circle(Circle::new(Ax2::new(pnt(o), dir(x.cross(y))?, dir(x)?).because(WHAT)?, r).because(WHAT)?));
            wall(w, &c, z, &uv)?
        }
        OSurface::Cone(c) => {
            let (r, (sin, cos)) = (c.ref_radius(), c.semi_angle().sin_cos());
            if still(x, y, z) {
                let (a, h) = (w.dir(x).norm(), w.dir(z).norm());
                let by = (a * sin).hypot(h * cos);
                Onto { surface: Arc::new(OSurface::Cone(ConicalSurface::new(stand(w.point(o), w.dir(x), w.dir(y), w.dir(z))?, (a * sin).atan2(h * cos), r * a).because(WHAT)?)), goes: Goes::Apart(SAME, Way::Even { by, from: 0.0 }) }
            } else {
                // somewhat longer than the face, but not beyond the tip
                let (m, tip) = (0.5 * (uv[3] - uv[2]), -r / sin);
                let (mut lo, mut hi) = (uv[2] - m, uv[3] + m);
                if tip <= uv[2] + 1e-9 { lo = lo.max(tip); } else { hi = hi.min(tip); }
                let at = |v: f64| o + x * (r + v * sin) + z * (v * cos);
                turned(w, o, x.cross(y), &Strand::new(Nurbs { degree: 1, knots: vec![lo, lo, hi, hi], poles: vec![at(lo), at(hi)], weights: vec![] }, SAME), turn(uv[0], uv[1]))?
            }
        }
        OSurface::Sphere(c) => spin(&ring(o, c.radius())?, o, x.cross(y), [-FRAC_PI_2, FRAC_PI_2])?,
        OSurface::Torus(c) => spin(&ring(o + x * c.major_radius(), c.minor_radius())?, o, x.cross(y), turn(uv[2], uv[3]))?,
        OSurface::LinearExtrusion(e) => wall(w, e.basis_curve(), v3(e.direction()), &uv)?,
        OSurface::Revolution(r) => {
            let c = r.basis_curve();
            let (a, b) = (c.first_parameter(), c.last_parameter());
            let round = matches!(crate::geom::basis_curve(c), OCurve::Circle(_) | OCurve::Ellipse(_));
            let ends = if b - a > TAU - 1e-9 && round { turn(uv[2], uv[3]) } else if a.abs() < 1e50 && b.abs() < 1e50 && a <= uv[2] + 1e-9 && b >= uv[3] - 1e-9 { [a, b] } else { [uv[2], uv[3]] };
            spin(c, crate::geom::at(r.axis().location()), v3(r.axis().direction()), ends)?
        }
        OSurface::BSpline(s) => {
            let poles: Vec<Pnt> = s.poles().iter().map(|p| w.pnt(p)).collect();
            let (uk, vk, um, vm) = (s.u_knots(), s.v_knots(), s.u_multiplicities(), s.v_multiplicities());
            let (n, ud, vd, up, vp) = (s.nb_v_poles() as usize, s.u_degree(), s.v_degree(), s.is_u_periodic(), s.is_v_periodic());
            let s = match s.weights_opt() { Some(g) => BSplineSurface::new_rational(&poles, g, n, uk, vk, um, vm, ud, vd, up, vp), None => BSplineSurface::new(&poles, n, uk, vk, um, vm, ud, vd, up, vp) };
            Onto { surface: Arc::new(OSurface::BSpline(s.because(WHAT)?)), goes: Goes::Apart(SAME, SAME) }
        }
        OSurface::Bezier(s) => {
            let poles: Vec<Pnt> = s.poles().iter().map(|p| w.pnt(p)).collect();
            let n = s.nb_v_poles() as usize;
            let s = if s.is_u_rational() || s.is_v_rational() { BezierSurface::new_rational(&poles, s.weights(), n) } else { BezierSurface::new(&poles, n) };
            Onto { surface: Arc::new(OSurface::Bezier(s.because(WHAT)?)), goes: Goes::Apart(SAME, SAME) }
        }
        _ => followed(w, &surf, &uv)?,
    };
    // nothing goes on that is not where it should be
    let far = 1e-9 * (1.0 + w.point(surf.d0(uv[0], uv[2])).norm() + w.point(surf.d0(uv[1], uv[3])).norm());
    for i in 0..=6 {
        for j in 0..=6 {
            let (u, v) = (uv[0] + (uv[1] - uv[0]) * i as f64 / 6.0, uv[2] + (uv[3] - uv[2]) * j as f64 / 6.0);
            let p = { let q = made.goes.at(u, v); made.surface.d0(q.x, q.y).because(WHAT)? };
            if crate::geom::at(&p).dist(w.point(surf.d0(u, v))) > 10.0 * far { return Err(KernelError::failed("internal error: a scaled face is not in its place")); }
        }
    }
    Ok(made)
}

/// A surface without a form that can be scaled, such as one at a distance from a spline, is followed by a spline.
fn followed(w: &Warp, s: &Surf, uv: &[f64; 4]) -> Res<Onto> {
    let grid = |us: &[f64], vs: &[f64]| Some(us.iter().flat_map(|u| vs.iter().map(move |v| (*u, *v))).map(|(u, v)| w.point(s.d0(u, v))).collect());
    let f = fit::surface(&s.u_breaks(uv[0], uv[1]), &s.v_breaks(uv[2], uv[3]), 1e-9, grid).because(WHAT)?;
    let poles: Vec<Pnt> = f.poles.iter().map(|p| pnt(*p)).collect();
    let d = fit::DEGREE as i32;
    Ok(Onto { surface: Arc::new(OSurface::BSpline(BSplineSurface::new(&poles, f.across, &f.u.at, &f.v.at, &f.u.times, &f.v.times, d, d, false, false).because(WHAT)?)), goes: Goes::Apart(SAME, SAME) })
}

/// All parts of a body where they go, for the port's own way of changing a shape part by part.
pub(crate) struct Moving { /** How much longer a small piece can get. */ pub most: f64, pub to: Box<dyn Fn(Vec3) -> Vec3 + Send + Sync>, pub faces: HashMap<ShapeKey, Onto>, pub edges: HashMap<ShapeKey, (Option<HCurve>, Way)> }

fn stop(e: &KernelError) -> Error { crate::fail::note("scale", &e.message); Error::Construction("scale") }

impl Moving {
    fn way(&self, e: &Edge) -> Way { self.edges.get(&ShapeKey(e.as_shape().clone())).map_or(SAME, |e| e.1) }

    /// The line of an edge in the parameters of its new face.
    fn line(&self, old: &Trace, a: f64, b: f64, on: &Onto, t: Way) -> Res<HCurve2d> {
        let Way::Even { by, from } = t else { return Err(KernelError::failed(WHAT)) };
        let mut c: Option<&Curve2d> = if let Trace::On(c) = old { Some(c) } else { None };
        while let Some(Curve2d::Trimmed(t)) = c { c = Some(t.basis_curve()); }
        let raw = |t: f64| match old { Trace::On(c) => c.d0(t).ok().map(|p| Vec2::new(p.x(), p.y())), Trace::Flat(c, at) => { let d = c.d0(t) - at.o; Some(Vec2::new(d.dot(at.x), d.dot(at.y))) } };
        let new = |t: f64| raw(t).map(|p| on.goes.at(p.x, p.y));
        let direction = match (c, old) { (Some(Curve2d::Line(l)), _) => { let d = l.position().direction(); Some((d.x(), d.y())) } (_, Trace::Flat(c, at)) if let CurveKind::Line { d, .. } = c.kind => Some((d.dot(at.x), d.dot(at.y))), _ => None };
        if let Some((x, y)) = direction && on.goes.even_along(x, y) {
            let (p, q, a, b) = (new(a).because(WHAT)?, new(b).because(WHAT)?, a * by + from, b * by + from);
            let way = (q - p) * (1.0 / (b - a));
            if (way.norm() - 1.0).abs() < 1e-14 {
                let o = p - way * a;
                return Ok(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(o.x, o.y), Dir2d::new(way.x, way.y).because(WHAT)?))));
            }
            return Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(vec![Pnt2d::new(p.x, p.y), Pnt2d::new(q.x, q.y)], vec![a, b], vec![2, 2], 1, false).because(WHAT)?)));
        }
        if let (Some(Curve2d::BSpline(s)), true) = (c, on.goes.even()) {
            let poles = s.poles().iter().map(|p| { let p = on.goes.at(p.x(), p.y()); Pnt2d::new(p.x, p.y) }).collect();
            let knots = s.knots().iter().map(|k| k * by + from).collect();
            let m = s.multiplicities().to_vec();
            return Ok(Arc::new(Curve2d::BSpline(match s.weights_opt() { Some(g) => BSplineCurve2d::new_rational(poles, g.to_vec(), knots, m, s.degree(), s.is_periodic()), None => BSplineCurve2d::new(poles, knots, m, s.degree(), s.is_periodic()) }.because(WHAT)?)));
        }
        // It bends where it goes from one arc of the surface to the next.
        let mut at = vec![a, b];
        match (c, old) { (Some(Curve2d::BSpline(s)), _) => at.extend(s.knots().iter().copied().filter(|k| *k > a && *k < b)), (_, Trace::Flat(c, _)) => at.extend(c.breaks().into_iter().filter(|k| *k > a && *k < b)), _ => {} }
        at.sort_by(f64::total_cmp);
        let fine: Vec<f64> = at.windows(2).flat_map(|w| (0..16).map(move |i| w[0] + (w[1] - w[0]) * f64::from(i) / 16.0)).chain([b]).collect();
        for (way, part) in if let Goes::Apart(u, v) = &on.goes { vec![(*u, 0), (*v, 1)] } else { vec![] } {
            let x = |t: f64| raw(t).map_or(f64::NAN, |p| if part == 0 { p.x } else { p.y });
            for j in way.joints() {
                for s in fine.windows(2) {
                    let (mut lo, mut hi) = (s[0], s[1]);
                    let up = x(lo) - j;
                    if up * (x(hi) - j) >= 0.0 { if up.abs() < 1e-12 { at.push(lo); } continue; }
                    for _ in 0..60 { let m = 0.5 * (lo + hi); if (x(m) - j) * up > 0.0 { lo = m; } else { hi = m; } }
                    at.push(0.5 * (lo + hi));
                }
            }
        }
        at.sort_by(f64::total_cmp);
        at.dedup_by(|x, y| *x - *y < 1e-9 * (b - a));
        if let Some(l) = at.last_mut() { *l = b; }
        let mut s = fit::curve(&at, CLOSE, new, |t, p| new(t).map_or(f64::INFINITY, |q| p.dist(q))).because(WHAT)?;
        for k in &mut s.knots.at { *k = *k * by + from; }
        curve2(s)
    }
}

/// An edge in the parameters of its face.
enum Trace { On(HCurve2d), /** On a plane, where nothing is kept of it. */ Flat(Curve, crate::geom::Axes) }

impl Modification for Moving {
    fn new_surface(&self, f: &Face) -> Result<Option<NewSurface>> {
        let on = self.faces.get(&ShapeKey(f.as_shape().clone())).ok_or(Error::Construction("scale: a face without a surface"))?;
        Ok(Some(NewSurface { surface: Some(on.surface.clone()), loc: Location::default(), tol: bt::tolerance_face(f) * self.most.max(1.0), rev_wires: false, rev_face: false }))
    }
    fn new_curve(&self, e: &Edge) -> Result<Option<(Option<HCurve>, Location, f64)>> {
        let c = self.edges.get(&ShapeKey(e.as_shape().clone())).and_then(|e| e.0.clone());
        Ok(Some((c, Location::default(), bt::tolerance_edge(e) * self.most.max(1.0))))
    }
    fn new_point(&self, v: &Vertex) -> Result<Option<(Pnt, f64)>> { Ok(Some((pnt((self.to)(crate::geom::at(&bt::pnt(v)))), bt::tolerance_vertex(v) * self.most.max(1.0)))) }
    fn new_curve2d(&self, e: &Edge, f: &Face, _: &Edge, _: Option<&Face>) -> Result<Option<(Option<HCurve2d>, f64)>> {
        let on = self.faces.get(&ShapeKey(f.as_shape().clone())).ok_or(Error::Construction("scale: a face without a surface"))?;
        if matches!(on.surface.as_ref(), OSurface::Plane(_)) { return Ok(None); }
        let flat = match Surf::of(f) { Ok(s) if s.is_plane() => Curve::of(e).map(|c| (c, s.at)), _ => None };
        let (c, a, b) = match flat { Some((c, at)) => { let (a, b) = (c.a, c.b); (Trace::Flat(c, at), a, b) } None => { let (Some(c), a, b, _) = bt::curve_on_surface(e, f) else { return Ok(None) }; (Trace::On(c), a, b) } };
        let c = self.line(&c, a, b, on, self.way(e)).map_err(|e| stop(&e))?;
        Ok(Some((Some(c), bt::tolerance_edge(e))))
    }
    fn new_parameter(&self, v: &Vertex, e: &Edge) -> Result<Option<(f64, f64)>> {
        if v.is_null() { return Ok(None); }
        Ok(Some((self.way(e).at(bt::parameter(v, e)?), bt::tolerance_vertex(v) * self.most.max(1.0))))
    }
    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> Result<Continuity> { Ok(bt::continuity_faces(e, f1, f2)) }
}

/// The body as many times as large along X, Y and Z as `k` says, seen from `at`.
pub fn scale(b: &Body, at: Vec3, k: Vec3) -> Res<Body> {
    if !(k.x > 0.0 && k.y > 0.0 && k.z > 0.0 && k.is_finite()) { return Err(KernelError::failed("a factor has to be more than 0").hint("use b.mirror(X) to mirror")); }
    let w = Warp { at, k };
    let plain = Unplaced::new(&b.shape).because(WHAT)?;
    let s = plain.shape();
    let key = |s: &occt_topo::Shape| ShapeKey(s.oriented(Orientation::Forward));
    let mut m = Moving { most: w.most(), to: Box::new(move |p| w.point(p)), faces: HashMap::new(), edges: HashMap::new() };
    for f in all(s, ShapeEnum::Face) { m.faces.insert(key(&f), onto(&w, &Face::from_shape_unchecked(f.oriented(Orientation::Forward)))?); }
    for e in all(s, ShapeEnum::Edge) {
        let (c, _, a, b) = bt::curve(&Edge::from_shape_unchecked(e.clone()));
        let new = match c { Some(c) => { let (c, way) = along(&w, &c, a, b)?; (Some(c), way) } None => (None, SAME) };
        m.edges.insert(key(&e), new);
    }
    let mut made = Modifier::new(s);
    made.perform(&m).because(WHAT)?;
    let s = made.modified_shape(s).because(WHAT)?.clone();
    // The copy has its parts in the same order.
    let parts = Parts::of(&s);
    if parts.faces.len() != b.face_tags.len() || parts.edges.len() != b.edge_tags.len() { return Err(KernelError::failed(WHAT)); }
    Ok(Body::new(s, parts, b.face_tags.clone(), b.edge_tags.clone()))
}
