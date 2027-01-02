//! Bends, twists, tapers and stretches a finished body between two planes. What lies outside of them goes along as it is, only that a
//! taper keeps the width there that it has at the plane.
//!
//! All of it is worked out in a frame whose z runs along the body, from the first plane at 0 to the second one at `len`. The faces
//! are divided at the planes, and then each of them, each edge and each corner is put where it belongs. Nothing is joined again, so
//! the body keeps its faces, its edges and their names. A form that is known stays one: a flat side becomes a cylinder and a round
//! bar a ring when they are bent, a cylinder becomes a cone when it is tapered, and what is round about the axis stays so when it is
//! twisted. Everything else becomes a smooth spline within [`FINE`].
use crate::body::{Body, Parts, all};
use crate::fail::{Explain, Res, note};
use crate::geom::{Curve, CurveKind, Surf, SurfKind, basis_surface, dir, pnt};
use crate::change::trsf;
use crate::scale::{Goes, Moving, Onto, SAME, Strand, Warp, Way, along, onto, stand, turn};
use crate::{change, fit, score, tri};
use kern_math::{Aabb3, Transform, Vec3};
use kern_mesh::Mesh;
use kern_script::kernel::{Bow, Ctx, Flex, Hold, KernelError};
use occt_bop::ShapeKey;
use occt_brepbuilder2::modifier::{Modifier, Unplaced};
use occt_geom::{
    BSplineCurve, BSplineSurface, Circle, ConicalSurface, Curve as OCurve, CylindricalSurface, GeomCurve, HCurve, HSurface, Line, Surface as OSurface, SurfaceOfLinearExtrusion, SurfaceOfRevolution,
    ToroidalSurface,
};
use occt_gp::{Ax1, Ax2};
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face, Orientation, Shape, ShapeEnum};
use rayon::prelude::*;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

const WHAT: &str = "the body cannot be bent so";
/// How near the splines come to the exact form, in millimetres.
pub const FINE: f64 = 1e-8;
/// Further away than this is not the form that was asked for.
const WORST: f64 = 1e-5;
/// Directions closer than this are one.
const ALIKE: f64 = 1e-11;
/// Places closer to a plane than this lie in it.
const ON: f64 = 1e-7;

/// Before the first plane, between the two, or behind the second one.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Zone { Before, Within, After }

/// Where every place goes.
#[derive(Clone, Copy, Debug)]
struct Bent { len: f64, how: Bow, /** How wide a taper is at the first plane and at the second one. */ ends: [[f64; 2]; 2] }

impl Bent {
    fn new(f: &Flex) -> Self {
        let ends = match f.how {
            Bow::Taper { x, y } => { let e = |k: f64| match f.hold { Hold::Start => [1.0, k], Hold::End => [k, 1.0], Hold::Middle => [2.0 / (1.0 + k), 2.0 * k / (1.0 + k)] }; let (x, y) = (e(x), e(y)); [[x[0], y[0]], [x[1], y[1]]] }
            _ => [[1.0; 2]; 2],
        };
        Self { len: f.len, how: f.how, ends }
    }
    /// How far the middle of the bend is away. It lies on the side of x.
    fn radius(&self) -> f64 { match self.how { Bow::Bend { angle } => self.len / angle, _ => f64::INFINITY } }
    /// How wide everything is at the height `z`.
    fn wide(&self, z: f64) -> [f64; 2] { let t = z / self.len; [0, 1].map(|i| self.ends[0][i] + (self.ends[1][i] - self.ends[0][i]) * t) }
    /// Takes what lies around the height 0 to where the height `z` has gone.
    fn rigid(&self, z: f64) -> Transform {
        let up = Transform::translation(Vec3::Z * z);
        match self.how {
            Bow::Bend { .. } => { let r = self.radius(); Transform::rotation(Vec3::X * r, Vec3::Y, z / r).unwrap_or(up) }
            Bow::Twist { angle } => Transform::rotation(Vec3::ZERO, Vec3::Z, angle * z / self.len).unwrap_or(Transform::IDENTITY).then(&up),
            Bow::Taper { .. } => up,
            Bow::Stretch { by } => Transform::translation(Vec3::Z * (z * by)),
        }
    }
    fn zone(&self, z: f64) -> Zone { if z < 0.0 { Zone::Before } else if z > self.len { Zone::After } else { Zone::Within } }
    fn point(&self, p: Vec3) -> Vec3 { let z = p.z.clamp(0.0, self.len); self.beside(p, z) }
    /// Where a place goes that belongs to the height `z`.
    fn beside(&self, p: Vec3, z: f64) -> Vec3 { let k = self.wide(z); self.rigid(z).point(Vec3::new(p.x * k[0], p.y * k[1], p.z - z)) }
    /// The same as if the part between the planes, or one outside of them, went on everywhere.
    fn on(&self, zone: Zone, p: Vec3) -> Vec3 { match zone { Zone::Before => self.beside(p, 0.0), Zone::Within => self.beside(p, p.z), Zone::After => self.beside(p, self.len) } }
    fn within(&self, p: Vec3) -> Vec3 { self.beside(p, p.z) }
    /// Everything at one height, or outside of the planes: wider by a factor, and then somewhere else.
    fn level(&self, z: f64) -> (Warp, Transform) { let k = self.wide(z); (Warp { at: Vec3::ZERO, k: Vec3::new(k[0], k[1], 1.0) }, Transform::translation(Vec3::Z * -z).then(&self.rigid(z))) }
    /// The whole of it turned back, so that the part that is to stay does.
    fn stay(&self, hold: Hold) -> Transform {
        let at = match hold { _ if matches!(self.how, Bow::Taper { .. }) => return Transform::IDENTITY, Hold::Start => return Transform::IDENTITY, Hold::End => self.len, Hold::Middle => 0.5 * self.len };
        self.rigid(at).inverse().then(&Transform::translation(Vec3::Z * at))
    }
}

fn put(c: HCurve, t: &Transform) -> Res<HCurve> { if *t == Transform::IDENTITY { Ok(c) } else { Ok(Arc::new(c.transformed(&trsf(t)?).because(WHAT)?)) } }
fn level(v: Vec3) -> bool { v.z.abs() <= ALIKE }
fn upright(v: Vec3) -> bool { v.x.hypot(v.y) <= ALIKE }

/// The height of a curve that stays at one.
fn height(c: &Curve) -> Option<f64> {
    let flat = match c.kind {
        CurveKind::Line { d, .. } => level(d),
        CurveKind::Circle { at, .. } => upright(at.z),
        CurveKind::Ellipse { p, q, .. } => level(p * (1.0 / p.norm())) && level(q * (1.0 / q.norm())),
        CurveKind::Other => {
            let (k, z) = (c.breaks(), c.d0(c.a).z);
            k.windows(2).all(|w| (0..=12).all(|i| (c.d0(w[0] + (w[1] - w[0]) * f64::from(i) / 12.0).z - z).abs() < 1e-11 * (1.0 + z.abs())))
        }
    };
    flat.then(|| c.d0(0.5 * (c.a + c.b)).z)
}

fn spline(c: &Curve, f: impl Fn(Vec3) -> Vec3) -> Res<HCurve> {
    let s = fit::curve(&c.breaks(), FINE, |t| Some(f(c.d0(t))), |t, p| p.dist(f(c.d0(t)))).because(WHAT)?;
    Ok(Arc::new(OCurve::BSpline(BSplineCurve::new(s.poles.iter().map(|p| pnt(*p)).collect(), s.knots.at, s.knots.times, fit::DEGREE as i32, false).because(WHAT)?)))
}

/// The way from one place to another one in a straight line, for a parameter that ran from `a` to `b`.
fn straight(p: Vec3, q: Vec3, a: f64, b: f64) -> Res<(HCurve, Way)> {
    let by = p.dist(q) / (b - a);
    Ok((Arc::new(OCurve::Line(Line::new(Ax1::new(pnt(p), dir(q - p)?)))), Way::Even { by, from: -a * by }))
}

impl Bent {
    fn edge(&self, raw: &HCurve, a: f64, b: f64) -> Res<(HCurve, Way)> {
        let c = Curve::new(raw.clone(), None, a, b);
        let mid = c.d0(0.5 * (a + b)).z;
        let near = |z: f64| if z.abs() < ON { 0.0 } else if (z - self.len).abs() < ON { self.len } else { z };
        if let Some(z) = height(&c).map(near) {
            let (w, t) = self.level(z.clamp(0.0, self.len));
            let (c, way) = along(&w, raw, a, b)?;
            return Ok((put(c, &t)?, way));
        }
        match self.zone(mid) {
            Zone::Before => { let (w, t) = self.level(0.0); let (c, way) = along(&w, raw, a, b)?; return Ok((put(c, &t)?, way)); }
            Zone::After => { let (w, t) = self.level(self.len); let (c, way) = along(&w, raw, a, b)?; return Ok((put(c, &t)?, way)); }
            Zone::Within => {}
        }
        if let Bow::Stretch { by } = self.how { return along(&Warp { at: Vec3::ZERO, k: Vec3::new(1.0, 1.0, by) }, raw, a, b); }
        if let CurveKind::Line { o, d } = c.kind && upright(d) {
            let (p, q) = (c.d0(a), c.d0(b));
            match self.how {
                Bow::Bend { .. } => {
                    let r = self.radius();
                    // the angle begins where the edge does
                    let m = Vec3::new(r, o.y, 0.0);
                    let x = self.within(p) - m;
                    let y = Vec3::Y.cross(x) * d.z.signum();
                    let by = d.z.abs() / r;
                    return Ok((Arc::new(OCurve::Circle(Circle::new(Ax2::new(pnt(m), dir(x.cross(y))?, dir(x)?).because(WHAT)?, r - o.x).because(WHAT)?)), Way::Even { by, from: -a * by }));
                }
                Bow::Twist { .. } if p.x.hypot(p.y) < 1e-10 => return Ok((raw.clone(), SAME)),
                Bow::Taper { .. } => return straight(self.within(p), self.within(q), a, b),
                _ => {}
            }
        }
        Ok((spline(&c, |p| self.within(p))?, SAME))
    }

    fn face(&self, f: &Face, zone: Zone) -> Res<Onto> {
        let outside = |z: f64| -> Res<Onto> {
            let (w, t) = self.level(z);
            let mut on = if w.k == Vec3::new(1.0, 1.0, 1.0) { Onto { surface: bt::surface(f).0.because(WHAT)?, goes: Goes::Apart(SAME, SAME) } } else { onto(&w, f)? };
            if t != Transform::IDENTITY { on.surface = Arc::new(on.surface.transformed(&trsf(&t)?).because(WHAT)?); }
            Ok(on)
        };
        match (zone, self.how) {
            (Zone::Before, _) => return outside(0.0),
            (Zone::After, _) => return outside(self.len),
            (Zone::Within, Bow::Stretch { by }) => return onto(&Warp { at: Vec3::ZERO, k: Vec3::new(1.0, 1.0, by) }, f),
            _ => {}
        }
        let s = Surf::of(f)?;
        if matches!(s.kind, SurfKind::Plane) && upright(s.at.z) { return outside(s.at.o.z); }
        let uv = reach(f, &s)?;
        let known = match self.how { Bow::Bend { .. } => self.bend(f, &s, &uv)?, Bow::Twist { angle } => self.twist(f, &s, angle)?, _ => self.taper(f, &s, &uv)? };
        if let Some(on) = known { return Ok(on); }
        let grid = |us: &[f64], vs: &[f64]| Some(us.iter().flat_map(|u| vs.iter().map(move |v| (*u, *v))).map(|(u, v)| self.within(s.d0(u, v))).collect());
        let f = fit::surface(&s.u_breaks(uv[0], uv[1]), &s.v_breaks(uv[2], uv[3]), FINE, grid).because(WHAT)?;
        let poles: Vec<_> = f.poles.iter().map(|p| pnt(*p)).collect();
        let d = fit::DEGREE as i32;
        same(OSurface::BSpline(BSplineSurface::new(&poles, f.across, &f.u.at, &f.v.at, &f.u.times, &f.v.times, d, d, false, false).because(WHAT)?))
    }

    fn bend(&self, f: &Face, s: &Surf, uv: &[f64; 4]) -> Res<Option<Onto>> {
        let r = self.radius();
        let (o, x, y, z) = (s.at.o, s.at.x, s.at.y, s.at.z);
        let raw = bt::surface(f).0.because(WHAT)?;
        // Angles count from the first plane, and the axis lies along y.
        let axis = Vec3::new(r, 0.0, 0.0);
        let (out, up) = (-Vec3::X, Vec3::Z);
        Ok(Some(match s.kind {
            // (within its plane everything moves, but the plane stays)
            SurfKind::Plane if z.cross(Vec3::Y).norm() <= ALIKE => Onto { surface: raw, goes: Goes::Apart(SAME, SAME) },
            SurfKind::Plane if z.cross(Vec3::X).norm() <= ALIKE => {
                // angle and height out of the two parameters of the plane
                let way = [[x.z / r, y.z / r, o.z / r], [x.y, y.y, o.y]];
                let turned = if way[0][0] * way[1][1] - way[0][1] * way[1][0] < 0.0 { -1.0 } else { 1.0 };
                let c = CylindricalSurface::new(stand(axis, out, up, Vec3::Y * turned)?, r - o.x).because(WHAT)?;
                Onto { surface: Arc::new(OSurface::Cylinder(c)), goes: Goes::Even([way[0], way[1].map(|k| k * turned)]) }
            }
            SurfKind::Cylinder { r: thin } if upright(z) && r - o.x > thin * (1.0 + 1e-9) => {
                // around the tube: 0 is furthest away from the middle of the bend, so away from x
                let round = -x.cross(y).z.signum();
                // (x' = thin cos a, y' = thin sin a; seen from the ring the angle is pi - a)
                let tube = [round, 0.0, PI - x.y.atan2(x.x)];
                let way = [[0.0, z.z / r, o.z / r], tube];
                let det = way[0][0] * way[1][1] - way[0][1] * way[1][0];
                let turned = if det < 0.0 { -1.0 } else { 1.0 };
                let mut way = [way[0], way[1].map(|k| k * turned)];
                // within the first turn, or as near to it as it goes
                let low = (way[1][0] * uv[0]).min(way[1][0] * uv[1]) + way[1][2];
                way[1][2] -= ((low + 1e-9) / TAU).floor() * TAU;
                let t = ToroidalSurface::new(stand(axis + Vec3::Y * o.y, out, up, Vec3::Y * turned)?, r - o.x, thin).because(WHAT)?;
                Onto { surface: Arc::new(OSurface::Torus(t)), goes: Goes::Even(way) }
            }
            _ => {
                if let Some((c, d, a, b)) = pulled(s, &raw, uv) {
                    if upright(d) && let Some(h) = height(&Curve::new(c.clone(), None, a, b)) {
                        // a wall that stands on a line becomes that line turned about the axis
                        let c = put(c, &Transform::translation(Vec3::Z * -h))?;
                        let mut way = [[0.0, d.z / r, h / r], [1.0, 0.0, 0.0]];
                        // the other way round if the surface would look to the other side
                        let turned = if way[0][1] > 0.0 { -1.0 } else { 1.0 };
                        way[0] = way[0].map(|k| k * turned);
                        let c = if c.is_closed() && !matches!(crate::geom::basis_curve(&c), OCurve::BSpline(_)) { Arc::new(OCurve::Trimmed(occt_geom::TrimmedCurve::new(c, a, b, true, false).because(WHAT)?)) } else { c };
                        return Ok(Some(Onto { surface: Arc::new(OSurface::Revolution(SurfaceOfRevolution::new(c, &Ax1::new(pnt(axis), dir(Vec3::Y * turned)?)))), goes: Goes::Even(way) }));
                    }
                    if d.cross(Vec3::Y).norm() <= ALIKE {
                        // one that runs across the bend stays straight that way
                        let c = spline(&Curve::new(c, None, a, b), |p| self.within(p))?;
                        return Ok(Some(Onto { surface: Arc::new(OSurface::LinearExtrusion(SurfaceOfLinearExtrusion::new(c, dir(d)?))), goes: Goes::Apart(SAME, SAME) }));
                    }
                }
                return Ok(None);
            }
        }))
    }

    /// What is round about the axis stays as it is, only its angle runs on with the height.
    fn twist(&self, f: &Face, s: &Surf, angle: f64) -> Res<Option<Onto>> {
        let Some((axis, high)) = about(f, s)? else { return Ok(None) };
        let k = angle / self.len * axis;
        let surface = bt::surface(f).0.because(WHAT)?;
        let goes = match s.kind {
            SurfKind::Cylinder { .. } => Goes::Even([[1.0, k * s.at.z.z, k * s.at.o.z], [0.0, 1.0, 0.0]]),
            SurfKind::Cone { cos, .. } => Goes::Even([[1.0, k * cos * s.at.z.z, k * s.at.o.z], [0.0, 1.0, 0.0]]),
            _ => Goes::Any(Arc::new(move |u, v| (u + k * high(v), v))),
        };
        Ok(Some(Onto { surface, goes }))
    }

    fn taper(&self, f: &Face, s: &Surf, uv: &[f64; 4]) -> Res<Option<Onto>> {
        let (lo, hi) = (self.ends[0], self.ends[1]);
        let even = lo[0] == lo[1] && hi[0] == hi[1];
        let raw = bt::surface(f).0.because(WHAT)?;
        let (o, x, y, z) = (s.at.o, s.at.x, s.at.y, s.at.z);
        let apart = |surface: OSurface, u: Way, v: Way| Ok(Some(Onto { surface: Arc::new(surface), goes: Goes::Apart(u, v) }));
        if matches!(s.kind, SurfKind::Plane) {
            // a flat side leans, if it runs along the axis and is narrowed evenly
            let i = if even || z.y.abs() <= ALIKE { 0 } else if z.x.abs() <= ALIKE { 1 } else { return Ok(None) };
            if !level(z) { return Ok(None); }
            let (k, c) = ((hi[i] - lo[i]) / self.len, o.dot(z));
            let n = (z - Vec3::Z * (c * k)).normalized().because(WHAT)?;
            // the place on the axis of the side, at the first plane
            let p = z * (c * lo[i]);
            let side = Vec3::Z.cross(n).normalized().because(WHAT)?;
            let hand = if z.dot(x.cross(y)) < 0.0 { -1.0 } else { 1.0 };
            return Ok(Some(Onto { surface: Arc::new(OSurface::Plane(occt_geom::Plane::new(stand(p, side, n.cross(side) * hand, n)?))), goes: Goes::Apart(SAME, SAME) }));
        }
        if even && about(f, s)?.is_some() {
            let (k, big) = ((hi[0] - lo[0]) / self.len, lo[0]);
            if let SurfKind::Cylinder { r } = s.kind {
                let lean = (r * k * z.z).atan();
                let c = ConicalSurface::new(stand(o, x, y, z)?, lean, r * (big + k * o.z)).because(WHAT)?;
                return apart(OSurface::Cone(c), SAME, Way::Even { by: 1.0 / lean.cos(), from: 0.0 });
            }
            // the line that is turned, in the half plane where the angle is 0
            let line = |v: f64| self.within(s.d0(0.0, v));
            let c = fit::curve(&s.v_breaks(uv[2], uv[3]), FINE, |v| Some(line(v)), |v, p| p.dist(line(v))).because(WHAT)?;
            let c = BSplineCurve::new(c.poles.iter().map(|p| pnt(*p)).collect(), c.knots.at, c.knots.times, fit::DEGREE as i32, false).because(WHAT)?;
            let way = if x.cross(y).z > 0.0 { Vec3::Z } else { -Vec3::Z };
            if matches!(basis_surface(&raw), OSurface::Revolution(_)) { return Ok(None); }
            return apart(OSurface::Revolution(SurfaceOfRevolution::new(Arc::new(OCurve::BSpline(c)), &Ax1::new(pnt(Vec3::ZERO), dir(way)?))), SAME, SAME);
        }
        // a wall that stands on a line: straight lines between two sizes of it
        if let Some((c, d, a, b)) = pulled(s, &raw, uv) && upright(d) && let Some(h) = height(&Curve::new(c.clone(), None, a, b)) && let Some(line) = Strand::of(&c, a, b) {
            let (v0, v1) = (uv[2], uv[3]);
            let at = |v: f64| { let (w, t) = self.level(h + d.z * v); move |p: Vec3| t.point(w.point(Vec3::new(p.x, p.y, h + d.z * v))) };
            let (f0, f1) = (at(v0), at(v1));
            let (mut poles, mut weights) = (vec![], vec![]);
            for (p, g) in &line.poles { poles.extend([pnt(f0(*p)), pnt(f1(*p))]); weights.extend([*g, *g]); }
            let (uk, um) = line.steps();
            let s = BSplineSurface::new_rational(&poles, &weights, 2, &uk, &[v0, v1], &um, &[2, 2], line.degree as i32, 1, false, false).because(WHAT)?;
            return apart(OSurface::BSpline(s), line.way, SAME);
        }
        Ok(None)
    }
}

fn same(s: OSurface) -> Res<Onto> { Ok(Onto { surface: Arc::new(s), goes: Goes::Apart(SAME, SAME) }) }

/// The range of a face in the parameters of its surface.
fn reach(f: &Face, s: &Surf) -> Res<[f64; 4]> {
    if !s.is_plane() { return Ok(crate::measure::Skin::of(f)?.uv()); }
    let mut r = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
    for e in all(f.as_shape(), ShapeEnum::Edge) {
        let Some(c) = Curve::of(&Edge::from_shape_unchecked(e)) else { continue };
        for w in c.breaks().windows(2) { for i in 0..=16 {
            let p = c.d0(w[0] + (w[1] - w[0]) * f64::from(i) / 16.0) - s.at.o;
            let (u, v) = (p.dot(s.at.x), p.dot(s.at.y));
            r = [r[0].min(u), r[1].max(u), r[2].min(v), r[3].max(v)];
        } }
    }
    let m = 0.01 * (r[1] - r[0]).max(r[3] - r[2]);
    if !m.is_finite() { return Err(KernelError::failed(WHAT)); }
    Ok([r[0] - m, r[1] + m, r[2] - m, r[3] + m])
}

/// A surface that a line leaves behind on a straight way: the line, the way, and the ends of the line.
fn pulled(s: &Surf, raw: &HSurface, uv: &[f64; 4]) -> Option<(HCurve, Vec3, f64, f64)> {
    let (o, x, y, z) = (s.at.o, s.at.x, s.at.y, s.at.z);
    match s.kind {
        SurfKind::Cylinder { r } => { let c = Circle::new(Ax2::new(pnt(o), dir(x.cross(y)).ok()?, dir(x).ok()?).ok()?, r).ok()?; let [a, b] = turn(uv[0], uv[1]); Some((Arc::new(OCurve::Circle(c)), z, a, b)) }
        // (only one that runs across the bend comes here: y along it, whichever way its own axes look)
        SurfKind::Plane if x.cross(Vec3::Y).norm() <= ALIKE || y.cross(Vec3::Y).norm() <= ALIKE => {
            if x.cross(Vec3::Y).norm() <= ALIKE { return None; }
            Some((Arc::new(OCurve::Line(Line::new(Ax1::new(pnt(o), dir(x).ok()?)))), y, uv[0], uv[1]))
        }
        SurfKind::Other => { let OSurface::LinearExtrusion(e) = basis_surface(raw) else { return None }; let d = e.direction(); Some((e.basis_curve().clone(), Vec3::new(d.x(), d.y(), d.z()), uv[0], uv[1])) }
        _ => None,
    }
}

type High = Arc<dyn Fn(f64) -> f64 + Send + Sync>;
/// Whether a surface is round about the axis: the sense in which its first parameter turns about it, and the height for its second one.
fn about(f: &Face, s: &Surf) -> Res<Option<(f64, High)>> {
    let near = |o: Vec3| o.x.hypot(o.y) <= 1e-9;
    let (o, x, y, z) = (s.at.o, s.at.x, s.at.y, s.at.z);
    if let SurfKind::Other = s.kind {
        let raw = bt::surface(f).0.because(WHAT)?;
        let OSurface::Revolution(r) = basis_surface(&raw) else { return Ok(None) };
        let axis = r.axis();
        let (d, o) = (axis.direction(), crate::geom::at(axis.location()));
        if !upright(Vec3::new(d.x(), d.y(), d.z())) || !near(o) { return Ok(None); }
        let s = s.clone();
        return Ok(Some((d.z().signum(), Arc::new(move |v| s.d0(0.0, v).z))));
    }
    if matches!(s.kind, SurfKind::Plane) || !near(o) { return Ok(None); }
    // a ball is round about every axis, but its parameters only about one
    if !upright(z) { return Ok(None); }
    let s = s.clone();
    Ok(Some((x.cross(y).z.signum(), Arc::new(move |v| s.d0(0.0, v).z))))
}

/// How far a body lies to the side of x between the planes, and how far outside of them too.
fn inner(b: &Body, len: f64) -> Res<[f64; 2]> {
    let (mut within, mut all) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for f in b.faces()? { all = all.max(f.bounds.max.x); if zone(&f.bounds, len) == Zone::Within { within = within.max(f.bounds.max.x); } }
    Ok([within, all])
}
/// A face in one of the planes counts as outside, which comes to the same.
fn zone(b: &Aabb3, len: f64) -> Zone { if b.max.z <= ON { Zone::Before } else if b.min.z >= len - ON { Zone::After } else { Zone::Within } }

/// The triangles of a body where they go, each side so short that it lies within `tol` of where it should, and the part that each of
/// them belongs to. None of them goes through one of the planes.
fn moved(m: &Mesh, w: &Bent, tol: f64) -> (Mesh, Vec<Zone>) {
    let (mut p, mut t) = (m.p.clone(), m.t.clone());
    for h in [0.0, w.len] { split(&mut p, &mut t, |a, b| ((a.z - h).abs() > ON && (b.z - h).abs() > ON && (a.z < h) != (b.z < h)).then(|| (h - a.z) / (b.z - a.z))); }
    for _ in 0..14 {
        let far = split(&mut p, &mut t, |a, b| {
            let (x, y) = (w.point(a), w.point(b));
            (1..8).any(|i| { let s = f64::from(i) / 8.0; w.point(a.lerp(b, s)).dist(x.lerp(y, s)) > tol }).then_some(0.5)
        });
        if far == 0 || p.len() > 3_000_000 { break; }
    }
    let zones = t.iter().map(|c| w.zone(c.iter().map(|i| p[*i as usize].z).sum::<f64>() / 3.0)).collect();
    (Mesh::new(p.into_iter().map(|p| w.point(p)).collect(), t), zones)
}
/// Divides the sides of triangles where `at` says so, and gives how many they were.
fn split(p: &mut Vec<Vec3>, t: &mut Vec<[u32; 3]>, at: impl Fn(Vec3, Vec3) -> Option<f64> + Sync) -> usize {
    let mut mids: HashMap<(u32, u32), Option<u32>> = HashMap::new();
    for c in &*t { for i in 0..3 { let (a, b) = (c[i], c[(i + 1) % 3]); mids.entry((a.min(b), a.max(b))).or_insert(None); } }
    let mut far: Vec<((u32, u32), f64)> = mids.par_iter().filter_map(|(k, _)| at(p[k.0 as usize], p[k.1 as usize]).map(|s| (*k, s))).collect();
    if far.is_empty() { return 0; }
    far.sort_unstable_by_key(|f| f.0);
    for (k, s) in &far { let n = p.len() as u32; p.push(p[k.0 as usize].lerp(p[k.1 as usize], *s)); mids.insert(*k, Some(n)); }
    let mut out = Vec::with_capacity(2 * t.len());
    for c in &*t {
        let m = [0, 1, 2].map(|i| { let (a, b) = (c[i], c[(i + 1) % 3]); mids[&(a.min(b), a.max(b))] });
        match m {
            [None, None, None] => out.push(*c),
            [Some(x), Some(y), Some(z)] => out.extend([[c[0], x, z], [x, c[1], y], [z, y, c[2]], [x, y, z]]),
            _ => {
                // the side after which the others follow
                let i = (0..3).find(|i| m[*i].is_some() && m[(i + 2) % 3].is_none()).unwrap_or(0);
                let (a, b, d) = (c[i], c[(i + 1) % 3], c[(i + 2) % 3]);
                let Some(x) = m[i] else { continue };
                match m[(i + 1) % 3] { Some(y) => out.extend([[x, b, y], [a, x, y], [a, y, d]]), None => out.extend([[a, x, d], [x, b, d]]) }
            }
        }
    }
    *t = out;
    far.len()
}

/// The angle from which on the body would run into itself, if that is less than the one that is asked for.
fn crash(cx: &Ctx, b: &Body, f: &Flex) -> Res<Option<f64>> {
    let Bow::Bend { angle } = f.how else { return Ok(None) };
    let [near, all] = if b.net.is_some() { [b.bounds()?.max.x; 2] } else { inner(b, f.len)? };
    // where the inside has no length left
    let fold = if near > 0.0 { f.len / near } else { f64::INFINITY };
    let r = f.len / angle;
    // a body that lies between the planes, or whose ends do not turn towards each other, has nothing else to run into
    let z = b.bounds()?;
    let inside = z.min.z >= -ON && z.max.z <= f.len + ON;
    if angle < fold * (1.0 - 1e-9) && (inside && angle < TAU - 1e-9 || angle <= PI && all < r) { return Ok(None); }
    let tol = (1e-3 * z.size().norm()).clamp(1e-3, 0.1);
    let m = tri::triangles_of(b, tol)?;
    let hits = |a: f64| -> bool {
        if a >= fold * (1.0 - 1e-9) { return true; }
        let w = Bent::new(&Flex { how: Bow::Bend { angle: a }, ..f.clone() });
        let (m, zones) = moved(&m, &w, tol);
        // within one part nothing can meet, as long as the inside has a length and the bend is no full turn
        let counts = |(x, y): &(u32, u32)| { let (x, y) = (zones[*x as usize], zones[*y as usize]); x != y || x == Zone::Within && a > TAU };
        kern_mesh::crossings(&m, &|| cx.cancel.is_cancelled()).is_ok_and(|l| l.iter().any(counts))
    };
    if !hits(angle) { return Ok(None); }
    // from small angles on, and then closer
    const N: usize = 24;
    let first = (1..=N).map(|i| angle * i as f64 / N as f64).find(|a| hits(*a)).unwrap_or(angle);
    let (mut lo, mut hi) = (first - angle / N as f64, first);
    while hi - lo > 2e-4 { let m = 0.5 * (lo + hi); if hits(m) { hi = m } else { lo = m } }
    Ok(Some(hi))
}

/// A body that was bent, and what came of its faces.
pub struct Flexed {
    pub body: Body,
    /// How far its faces and edges are from the exact form at most, in millimetres.
    pub off: f64,
    /// Every face is exactly what it has to be, and not a spline close to it.
    pub exact: bool,
    /// For each face the one that it was, by its place in the list.
    pub from: Vec<(usize, Zone)>,
}

pub fn flex(cx: &Ctx, b: &Body, f: &Flex) -> Res<Flexed> {
    let sizes = [f.len].into_iter().chain(match f.how { Bow::Taper { x, y } => [x, y], Bow::Stretch { by } => [by, 1.0], _ => [1.0; 2] });
    if !sizes.into_iter().all(|k| k > 0.0 && k.is_finite()) { return Err(KernelError::failed("the length and the sizes have to be more than 0")); }
    let f = bends_to_x(f)?;
    match f.how { Bow::Bend { angle } | Bow::Twist { angle } if angle.abs() < 1e-9 => return Ok(Flexed { body: b.clone(), off: 0.0, exact: true, from: (0..b.parts.faces.len()).map(|i| (i, Zone::Within)).collect() }), Bow::Bend { angle } | Bow::Twist { angle } if !angle.is_finite() => return Err(KernelError::failed("the angle is not a number")), _ => {} }
    let w = Bent::new(&f);
    let there = Transform::from_frame(&f.at);
    let local = change::transform(b, &there.inverse(), &names(b))?;
    if let Some(a) = crash(cx, &local, &f)? {
        let d = (a.to_degrees() * 10.0).floor() / 10.0;
        return Err(KernelError::failed(format!("the body would run into itself from {d}° on")).hint("bend it less, or along a longer piece"));
    }
    let back = w.stay(f.hold).then(&there);
    if let Some(m) = local.mesh() {
        let tol = (1e-4 * m.size()).clamp(1e-4, 0.01);
        return Ok(Flexed { body: tri::of(Arc::new(moved(m, &w, tol).0.moved(&back)), b.face_tags.first().cloned().unwrap_or_default())?, off: tol, exact: false, from: vec![(0, Zone::Within)] });
    }
    // its faces are called by where they come from while it is bent: three numbers for each
    let named = |b: &Body, name: &dyn Fn(usize) -> u32| -> Body { Body::new(b.shape.clone(), Parts::of(&b.shape), (0..b.face_tags.len()).map(|i| smallvec![name(i)]).collect(), b.edge_tags.clone()) };
    let local = named(&local, &|i| 3 * i as u32);
    let z = local.bounds()?;
    let cuts: Vec<f64> = [0.0, f.len].into_iter().filter(|c| z.min.z < c - ON && z.max.z > c + ON).collect();
    let pieces = if cuts.is_empty() { local.clone() } else { score::divided(cx, &local, &cuts)? };
    let lie: Vec<Zone> = pieces.faces()?.iter().map(|i| zone(&i.bounds, w.len)).collect();
    let was: Vec<u32> = pieces.face_tags.iter().map(|t| t.iter().copied().find(|t| *t < 3 * b.face_tags.len() as u32).because(WHAT)).collect::<Res<_>>()?;
    let pieces = named(&pieces, &|i| was[i] + lie[i] as u32);
    let plain = Unplaced::new(&pieces.shape).because(WHAT)?;
    let s = plain.shape();
    let key = |s: &Shape| ShapeKey(s.oriented(Orientation::Forward));
    let zones: HashMap<ShapeKey, Zone> = { let p = Parts::of(s); if p.faces.len() != pieces.parts.faces.len() { return Err(KernelError::failed(WHAT)); } p.faces.iter().zip(&lie).map(|(f, z)| (key(f.as_shape()), *z)).collect() };
    let faces = all(s, ShapeEnum::Face);
    let made: Vec<(ShapeKey, Onto, f64)> = crate::fail::shared(|| faces.par_iter().map(|f| {
        if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
        let f = Face::from_shape_unchecked(f.oriented(Orientation::Forward));
        let zone = zones.get(&key(f.as_shape())).copied().unwrap_or(Zone::Within);
        let on = w.face(&f, zone)?;
        let off = w.off(&f, zone, &on)?;
        Ok((key(f.as_shape()), on, off))
    }).collect::<Res<_>>())?;
    let mut off = made.iter().map(|m| m.2).fold(0.0, f64::max);
    // a bend or a twist is never a polynomial, a taper always is one
    let exact = match f.how {
        Bow::Bend { .. } | Bow::Twist { .. } => known(&made, &zones),
        _ => off < 1e-10 * 1f64.max(1e-2 * z.size().norm()),
    };
    let mut m = Moving { most: 1.0f64.max(w.ends.iter().flatten().copied().fold(0.0, f64::max)).max(if let Bow::Stretch { by } = w.how { by } else { 1.0 }), to: Box::new(move |p| w.point(p)), faces: made.into_iter().map(|m| (m.0, m.1)).collect(), edges: HashMap::new() };
    for e in all(s, ShapeEnum::Edge) {
        let (c, _, a, b) = bt::curve(&Edge::from_shape_unchecked(e.clone()));
        let new = match c {
            Some(c) => {
                let (n, way) = w.edge(&c, a, b)?;
                let old = Curve::new(c, None, a, b);
                for i in 0..=23 { let t = a + (b - a) * f64::from(i) / 23.0; off = off.max(crate::geom::at(&n.d0(way.at(t)).because(WHAT)?).dist(w.point(old.d0(t)))); }
                (Some(n), way)
            }
            None => (None, SAME),
        };
        m.edges.insert(key(&e), new);
    }
    if !(off < WORST) { note("flex: off by", &off); return Err(KernelError::failed("the form becomes too crumpled to be exact").hint("use a smaller angle, or a longer piece")); }
    let mut made = Modifier::new(s);
    made.perform(&m).because(WHAT)?;
    let s = made.modified_shape(s).because(WHAT)?.clone();
    // The copy has its parts in the same order.
    let parts = Parts::of(&s);
    if parts.faces.len() != pieces.face_tags.len() || parts.edges.len() != pieces.edge_tags.len() { return Err(KernelError::failed(WHAT)); }
    let r = Body::new(s, parts, pieces.face_tags.clone(), pieces.edge_tags.clone());
    let r = crate::merge::merge(crate::merge::upright(r));
    let bad = crate::ask::check(&r)?;
    if !bad.is_empty() { note("flex", &bad); return Err(KernelError::failed(WHAT)); }
    // what the sum by hand says, where there is one
    if !b.sheet && cuts.is_empty() {
        let (x, y) = (local.mass()?, r.mass()?);
        let want = match w.how { Bow::Bend { .. } => x.volume * (1.0 - x.center.x / w.radius()), Bow::Twist { .. } => x.volume, Bow::Stretch { by } => x.volume * by, Bow::Taper { .. } => y.volume };
        if (y.volume - want).abs() > 1e-6 * y.area * 1f64.max(1e-2 * z.size().norm()) { note("flex: volume", &(y.volume, want)); return Err(KernelError::failed(WHAT)); }
    }
    let mut from = vec![];
    for t in &r.face_tags {
        let own = t.iter().filter(|t| **t < 3 * b.face_tags.len() as u32).map(|t| (t / 3, t % 3)).min_by_key(|(_, z)| [1, 0, 2][*z as usize]).because(WHAT)?;
        from.push((own.0 as usize, [Zone::Before, Zone::Within, Zone::After][own.1 as usize]));
    }
    let tags = from.iter().map(|(i, _)| b.face_tags[*i].clone()).collect();
    let r = Body::new(r.shape.clone(), Parts::of(&r.shape), tags, r.edge_tags.clone());
    Ok(Flexed { body: change::transform(&r, &back, &names(&r))?, off, exact, from })
}
/// Every step that its parts are named after, by the same name.
fn names(b: &Body) -> Vec<(u32, u32)> { let mut v: Vec<u32> = b.face_tags.iter().chain(&b.edge_tags).flatten().copied().filter(|t| *t != score::KEPT).collect(); v.sort(); v.dedup(); v.into_iter().map(|t| (t, t)).collect() }

impl Bent {
    /// How far the new surface of a face is from where it should be at most.
    fn off(&self, f: &Face, zone: Zone, on: &Onto) -> Res<f64> {
        let s = Surf::of(f)?;
        let new = Surf::bare(on.surface.clone());
        let uv = reach(f, &s)?;
        let mut off = 0.0f64;
        const N: usize = 17;
        for i in 0..=N { for j in 0..=N {
            let (u, v) = (uv[0] + (uv[1] - uv[0]) * i as f64 / N as f64, uv[2] + (uv[3] - uv[2]) * j as f64 / N as f64);
            let p = self.on(zone, s.d0(u, v));
            let q = if matches!(new.kind, SurfKind::Plane) { p - new.at.z * (p - new.at.o).dot(new.at.z) } else { let w = on.goes.at(u, v); new.d0(w.x, w.y) };
            let d = p.dist(q);
            if d.is_nan() { return Err(KernelError::failed(WHAT)); }
            off = off.max(d);
        } }
        Ok(off)
    }
}

/// Where places go, and where they came from.
#[derive(Clone, Copy, Debug)]
pub struct Went { w: Bent, at: Transform, back: Transform }

impl Went {
    pub fn new(f: &Flex) -> Res<Self> {
        let f = bends_to_x(f)?;
        let w = Bent::new(&f);
        let at = Transform::from_frame(&f.at);
        Ok(Self { w, at, back: w.stay(f.hold).then(&at) })
    }
    pub fn there(&self, p: Vec3) -> Vec3 {
        if self.nothing() { return p; }
        self.back.point(self.w.point(self.at.inverse().point(p)))
    }
    fn nothing(&self) -> bool { matches!(self.w.how, Bow::Bend { angle } | Bow::Twist { angle } if angle.abs() < 1e-9) }
    /// The place that went here. Where two parts could have come to the same place it is the one closer to the middle line.
    pub fn back(&self, p: Vec3) -> Vec3 {
        if self.nothing() { return p; }
        let (w, q) = (&self.w, self.back.inverse().point(p));
        let slim = |p: Vec3, z: f64| { let k = w.wide(z.clamp(0.0, w.len)); Vec3::new(p.x / k[0], p.y / k[1], p.z) };
        let after = w.rigid(w.len).inverse().point(q) + Vec3::Z * w.len;
        let within = match w.how {
            Bow::Bend { .. } => { let r = w.radius(); let turn = q.z.atan2(r - q.x); let turn = if turn < -1e-9 { turn + TAU } else { turn }; Vec3::new(r - q.z.hypot(r - q.x), q.y, turn * r) }
            Bow::Twist { .. } => w.rigid(q.z).inverse().point(q) + Vec3::Z * q.z,
            Bow::Taper { .. } => slim(q, q.z),
            Bow::Stretch { by } => Vec3::new(q.x, q.y, q.z / by),
        };
        let found = [(within, within.z >= -ON && within.z <= w.len + ON), (slim(q, 0.0), q.z <= ON), (slim(after, w.len), after.z >= w.len - ON)];
        let best = found.iter().filter(|f| f.1).min_by(|a, b| a.0.x.hypot(a.0.y).total_cmp(&b.0.x.hypot(b.0.y))).map_or(within, |f| f.0);
        self.at.point(best)
    }
}
/// It bends towards x, so the other way is the same with everything seen from behind.
fn bends_to_x(f: &Flex) -> Res<Flex> {
    let mut f = f.clone();
    if let Bow::Bend { angle } = f.how && angle < 0.0 { f.at = kern_math::Frame::new(f.at.origin(), f.at.z(), -f.at.x()).because(WHAT)?; f.how = Bow::Bend { angle: -angle }; }
    Ok(f)
}
/// No face between the planes had to become a spline.
fn known(made: &[(ShapeKey, Onto, f64)], zones: &HashMap<ShapeKey, Zone>) -> bool {
    made.iter().all(|(k, on, _)| zones.get(k) != Some(&Zone::Within) || !matches!(basis_surface(&on.surface), OSurface::BSpline(_) | OSurface::LinearExtrusion(_)))
}
/// The angle from which on a body would run into itself when it is bent, in radians, if that is less than what is asked for.
pub fn too_far(cx: &Ctx, b: &Body, f: &Flex) -> Res<Option<f64>> {
    let f = bends_to_x(f)?;
    crash(cx, &change::transform(b, &Transform::from_frame(&f.at).inverse(), &names(b))?, &f)
}
