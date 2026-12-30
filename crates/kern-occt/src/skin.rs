//! Surfaces: open lines that are pulled, turned or carried along, and skins through several lines. They have an area and no
//! inside; `thicken` gives them one.
use crate::body::{Body, all, compound};
use crate::fail::{Explain, Res, guard, note};
use crate::geom::{Curve, ax1, gauss, ovec};
use crate::merge::merge;
use crate::sweep::{Piece, pieces, say, spine, strung};
use kern_math::Vec3;
use kern_script::kernel::{Ctx, KernelError, Path};
use occt_brepfill::api::{MakePipeShell, ThruSections};
use occt_prim::MakeRevol;
use occt_prim::prism::MakePrism;
use occt_topo::{Edge, Shape, ShapeEnum, Wire};
use std::f64::consts::TAU;

/// A line as the kernel has it.
struct Thread { wire: Wire, edges: Vec<Curve> }

fn thread(p: &Path) -> Res<Thread> {
    let v = pieces(p)?;
    let ring = v.len() > 1 && v[0].point(false).0.dist(v[v.len() - 1].point(true).0) < 1e-7;
    let (wire, _) = strung(&v, ring)?;
    let edges = all(wire.as_shape(), ShapeEnum::Edge).into_iter().map(|e| Curve::of(&Edge::from_shape_unchecked(e)).because("the line cannot be built")).collect::<Res<_>>()?;
    Ok(Thread { wire, edges })
}

impl Thread {
    /// The sum of something along the line, given its places and their derivatives.
    fn sum(&self, f: impl Fn(Vec3, Vec3) -> f64) -> f64 {
        self.edges.iter().flat_map(|c| { let b = c.breaks(); b.windows(2).map(|w| (c, w[0], (w[1] - w[0]) / 8.0)).collect::<Vec<_>>() })
            .flat_map(|(c, a, h)| (0..8).map(move |i| (c, a + h * i as f64, h)))
            .map(|(c, a, h)| gauss(16).iter().map(|(x, w)| { let (p, d) = c.d1(a + h * 0.5 * (1.0 + x)); 0.5 * h * w * f(p, d) }).sum::<f64>()).sum()
    }
    fn len(&self) -> f64 { self.sum(|_, d| d.norm()) }
    fn trail(&self) -> impl Iterator<Item = (Vec3, Vec3)> + '_ { self.edges.iter().flat_map(|c| (0..=64).map(move |i| c.d1(c.a + (c.b - c.a) * i as f64 / 64.0))) }
}

/// One surface out of what the port built, with the area that it must have.
fn surface(cx: &Ctx, s: &Shape, what: &str, area: Option<f64>) -> Res<Body> {
    let faces = all(s, ShapeEnum::Face);
    if faces.is_empty() { return Err(KernelError::failed(what)); }
    let v = crate::boolean::sheets(faces)?;
    let [one] = &v[..] else { note(what, &format!("{} separate pieces", v.len())); return Err(KernelError::failed(what)) };
    let b = merge(Body::made(one.clone(), cx.feature));
    let is = b.mass()?.area;
    if is <= 0.0 || area.is_some_and(|a| (is - a).abs() > 1e-5 * a) { note(what, &(is, area)); return Err(KernelError::failed(what)); }
    Ok(b)
}

pub fn extrude(cx: &Ctx, p: &Path, d: Vec3) -> Res<Body> {
    let what = "the surface cannot be pulled up";
    guard(what, || {
        let t = thread(p)?;
        let k = d.normalized().because("the direction has no length")?;
        if t.trail().any(|(_, v)| v.cross(k).norm() < 1e-6 * v.norm()) && t.sum(|_, v| v.cross(k).norm()) < 1e-6 * t.len() { return Err(KernelError::failed("the line runs along the direction it is pulled in").hint("pull it another way")); }
        let s = MakePrism::new(t.wire.as_shape(), &ovec(d), false, true).because(what)?.shape.clone();
        surface(cx, &s, what, Some(t.sum(|_, v| v.cross(d).norm())))
    })
}

pub fn revolve(cx: &Ctx, p: &Path, origin: Vec3, axis: Vec3, angle: f64) -> Res<Body> {
    let what = "the surface cannot be turned";
    guard(what, || {
        let t = thread(p)?;
        let k = axis.normalized().because("the axis has no direction")?;
        let arm = |p: Vec3| k.cross(p - origin);
        let size = t.trail().map(|(p, _)| arm(p).norm()).fold(0.0, f64::max);
        if size < 1e-7 { return Err(KernelError::failed("the line lies on the axis it turns about").hint("draw it beside the axis")); }
        let q: Vec<Vec3> = t.trail().map(|x| arm(x.0)).filter(|a| a.norm() > 1e-6 * size).collect();
        if q.windows(2).any(|w| w[0].dot(w[1]) < 0.0 && w[0].cross(w[1]).norm() < 1e-9 * size * size) { return Err(KernelError::failed("the line crosses the axis it turns about").hint("keep it on one side; it may end on the axis")); }
        let full = angle > TAU - 1e-9;
        let s = MakeRevol::new(t.wire.as_shape(), &ax1(origin, k)?, if full { TAU } else { angle }, false).because(what)?.shape().clone();
        surface(cx, &s, what, Some(t.sum(|p, v| v.cross(arm(p)).norm()) * if full { TAU } else { angle }))
    })
}

/// Carries a line along another one. It stands where it was drawn, at the start of the way.
pub fn sweep(cx: &Ctx, p: &Path, way: &Path) -> Res<Body> {
    let what = "the surface cannot be carried along";
    guard(what, || {
        let t = thread(p)?;
        let list = pieces(way)?;
        for w in list.windows(2) {
            let (a, b) = (w[0].point(true), w[1].point(false));
            if a.1.angle(b.1) > 1e-3 { return Err(KernelError::failed(format!("the way has a corner at {}", say(a.0))).hint("round the corners of the way with r=")); }
        }
        if let [Piece::Line { a, b }] = &list[..] { let s = MakePrism::new(t.wire.as_shape(), &ovec(*b - *a), false, true).because(what)?.shape.clone(); return surface(cx, &s, what, Some(t.sum(|_, v| v.cross(*b - *a).norm()))); }
        if let [Piece::Arc { c, n, turn, .. }] = &list[..] { let s = MakeRevol::new(t.wire.as_shape(), &ax1(*c, *n)?, *turn, false).because(what)?.shape().clone(); return surface(cx, &s, what, Some(t.sum(|p, v| v.cross(n.cross(p - *c)).norm()) * turn)); }
        let (path, first) = spine(&list)?;
        let mut m = MakePipeShell::new(&path);
        m.set_tolerance(1e-6, 1e-6, 1e-4);
        if list.iter().any(|p| matches!(p, Piece::Helix { .. })) { m.set_mode_frenet(true).because(what)?; } else { m.set_rotation_minimizing_twist(0.0).because(what)?; }
        m.add_at(t.wire.as_shape(), &first, false, false).because(what)?;
        m.build().because(what)?;
        if !m.is_done() || m.error_on_surface() > 1e-3 { note(what, &(m.get_status(), m.error_on_surface())); return Err(KernelError::failed(what).hint("make the bends of the way wider")); }
        surface(cx, m.shape(), what, None)
    })
}

/// A skin through lines, one after the other.
pub fn loft(cx: &Ctx, p: &[Path], ruled: bool) -> Res<Body> {
    let what = "no surface runs through these lines";
    guard(what, || {
        if p.len() < 2 { return Err(KernelError::failed("a surface through lines needs at least two of them")); }
        let t: Vec<Thread> = p.iter().map(thread).collect::<Res<_>>()?;
        let mut m = ThruSections::new(false, ruled || p.len() == 2, 1e-6);
        m.check_compatibility(true);
        // every line runs the way of the one before it
        let ends = |t: &Thread| { let (a, b) = (&t.edges[0], &t.edges[t.edges.len() - 1]); (a.d0(a.a), b.d0(b.b)) };
        let mut last: Option<(Vec3, Vec3)> = None;
        for t in &t {
            let (a, b) = ends(t);
            let back = last.is_some_and(|(p, q)| p.dist(b) + q.dist(a) < p.dist(a) + q.dist(b) - 1e-9);
            last = Some(if back { (b, a) } else { (a, b) });
            m.add_wire(&if back { turned(t)? } else { t.wire.clone() });
        }
        m.build().because(what)?;
        if !m.is_done() { note(what, &m.get_status()); return Err(KernelError::failed(what)); }
        let s = compound(all(m.shape(), ShapeEnum::Face))?;
        if !ruled && p.len() > 2 { occt_brepbuilder2::brep_lib::same_parameter_shape(&s, 1e-6, false).because(what)?; }
        surface(cx, &s, what, None)
    })
}

/// The same line from its other end.
fn turned(t: &Thread) -> Res<Wire> {
    use occt_topo::Orientation::{Forward, Reversed};
    let e: Vec<Edge> = all(t.wire.as_shape(), ShapeEnum::Edge).into_iter().rev().map(|e| Edge::from_shape_unchecked(e.oriented(if e.orientation() == Reversed { Forward } else { Reversed }))).collect();
    let w = crate::profile::close(&e)?;
    w.as_shape().set_closed(false);
    Ok(w)
}
