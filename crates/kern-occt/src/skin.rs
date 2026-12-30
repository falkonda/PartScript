//! Surfaces: open lines that are pulled, turned or carried along, and skins through several lines. They have an area and no
//! inside; `thicken` gives them one.
use crate::body::{Body, Parts, all, compound};
use crate::boolean::{History, sheets, trace};
use crate::fail::{Explain, Res, guard, note, short};
use crate::grow::{Moved, Net, stopped};
use crate::geom::{Curve, ax1, gauss, ovec};
use crate::merge::merge;
use crate::profile::Outline;
use crate::sweep::{Piece, pieces, say, spine, strung};
use kern_math::Vec3;
use kern_script::kernel::{Bend, Ctx, KernelError, Path, Profile};
use occt_brepfill::api::{MakePipeShell, ThruSections};
use occt_prim::MakeRevol;
use occt_prim::prism::MakePrism;
use occt_offset::{MakeOffsetShape, MakeThickSolid};
use occt_sewing::Sewing;
use occt_topo::{Builder, Edge, Orientation, Shape, ShapeEnum, Wire};
use std::f64::consts::TAU;

/// A line as the kernel has it.
struct Thread { wire: Wire, edges: Vec<Curve> }

fn thread(p: &Path) -> Res<Thread> {
    let v = pieces(p)?;
    let ring = !matches!(&v[..], [Piece::Line { .. } | Piece::Helix { .. }]) && v[0].point(false).0.dist(v[v.len() - 1].point(true).0) < 1e-7;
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
    /// Whether it closes up and runs clockwise for one who looks against `up`.
    fn clockwise(&self, up: Vec3) -> bool {
        let (a, b) = (&self.edges[0], &self.edges[self.edges.len() - 1]);
        let o = a.d0(a.a);
        o.dist(b.d0(b.b)) < 1e-7 && up.dot(Vec3::new(self.sum(|p, d| (p - o).cross(d).x), self.sum(|p, d| (p - o).cross(d).y), self.sum(|p, d| (p - o).cross(d).z))) < 0.0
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

/// Its front is the outside of a closed line. For an open one it is to the right, for one who looks ahead with `d` as up.
pub fn extrude(cx: &Ctx, p: &Path, d: Vec3) -> Res<Body> {
    let what = "the surface cannot be pulled up";
    guard(what, || {
        let t = thread(p)?;
        let k = d.normalized().because("the direction has no length")?;
        if t.trail().any(|(_, v)| v.cross(k).norm() < 1e-6 * v.norm()) && t.sum(|_, v| v.cross(k).norm()) < 1e-6 * t.len() { return Err(KernelError::failed("the line runs along the direction it is pulled in").hint("pull it another way")); }
        let s = MakePrism::new(t.wire.as_shape(), &ovec(d), false, true).because(what)?.shape.clone();
        let s = if t.clockwise(d) { s } else { s.reversed() };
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
        let s = if t.clockwise(mean(&q) * -1.0) { s.reversed() } else { s };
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
        if let [Piece::Line { a, b }] = &list[..] { let s = MakePrism::new(t.wire.as_shape(), &ovec(*b - *a), false, true).because(what)?.shape.clone(); let s = if t.clockwise(*b - *a) { s } else { s.reversed() }; return surface(cx, &s, what, Some(t.sum(|_, v| v.cross(*b - *a).norm()))); }
        if let [Piece::Arc { c, n, turn, .. }] = &list[..] { let s = MakeRevol::new(t.wire.as_shape(), &ax1(*c, *n)?, *turn, false).because(what)?.shape().clone(); let s = if t.clockwise(list[0].point(false).1) { s } else { s.reversed() }; return surface(cx, &s, what, Some(t.sum(|p, v| v.cross(n.cross(p - *c)).norm()) * turn)); }
        let (path, first) = spine(&list)?;
        let mut m = MakePipeShell::new(&path);
        m.set_tolerance(1e-6, 1e-6, 1e-4);
        if list.iter().any(|p| matches!(p, Piece::Helix { .. })) { m.set_mode_frenet(true).because(what)?; } else { m.set_rotation_minimizing_twist(0.0).because(what)?; }
        m.add_at(t.wire.as_shape(), &first, false, false).because(what)?;
        m.build().because(what)?;
        if !m.is_done() || m.error_on_surface() > 1e-3 { note(what, &(m.get_status(), m.error_on_surface())); return Err(KernelError::failed(what).hint("make the bends of the way wider")); }
        let s = if t.clockwise(list[0].point(false).1) { m.shape().reversed() } else { m.shape().clone() };
        surface(cx, &s, what, None)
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
        let mid = |t: &Thread| Vec3::new(t.sum(|p, d| p.x * d.norm()), t.sum(|p, d| p.y * d.norm()), t.sum(|p, d| p.z * d.norm())) / t.len();
        let s = if t[0].clockwise(mid(&t[1]) - mid(&t[0])) { s.reversed() } else { s };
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

fn mean(v: &[Vec3]) -> Vec3 { v.iter().fold(Vec3::ZERO, |s, x| s + *x) }

/// The faces as one shell, all looking to the same side: that of the first one.
fn shell(faces: &[Shape], what: &str) -> Res<Shape> {
    let p = Parts::of(&compound(faces.iter().cloned())?);
    let mut turned: Vec<Option<bool>> = vec![None; p.faces.len()];
    turned[0] = Some(false);
    let mut todo = vec![0];
    while let Some(k) = todo.pop() {
        for e in &p.edges {
            let [x, y] = &e.sides[..] else { if e.sides.len() > 2 { return Err(KernelError::failed("more than two faces meet in one edge")); } continue };
            for (x, y) in [(x, y), (y, x)] {
                if x.face != k || y.face == k { continue; }
                // as they stand each edge is walked once in either direction
                let want = turned[k] == Some(x.reversed != y.reversed);
                match turned[y.face] { None => { turned[y.face] = Some(want); todo.push(y.face); } Some(t) if t != want => return Err(KernelError::failed("the surface has only one side")), _ => {} }
            }
        }
    }
    if turned.contains(&None) { return Err(KernelError::failed("the surface is in several pieces")); }
    let s = Builder.make_shell();
    for (f, t) in p.faces.iter().zip(&turned) { let f = f.as_shape(); Builder.add(s.as_shape(), &if *t == Some(true) { f.reversed() } else { f.clone() }).because(what)?; }
    s.as_shape().set_closed(p.edges.iter().all(|e| e.sides.len() == 2));
    Ok(s.into_shape())
}

/// Fills the room between a surface and its likeness `front` before and `back` behind it, both as its first face looks.
pub fn thicken(cx: &Ctx, b: &Body, front: f64, back: f64) -> Res<Body> {
    let what = "the surface cannot get this thickness";
    if !b.sheet { return Err(KernelError::failed("only a surface can get a thickness").hint("a solid is hollowed with .shell()")); }
    let t = front + back;
    if t.abs() < 1e-6 { return Err(KernelError::failed("the thickness has to be more than zero")); }
    let sharp = b.edges()?.iter().any(|e| e.faces[0] != e.faces[1] && e.bend != Bend::Smooth);
    guard(what, || {
        let mut s = shell(&b.parts.faces.iter().map(|f| f.as_shape().clone()).collect::<Vec<_>>(), what)?;
        if back != 0.0 {
            let mut m = MakeOffsetShape::new();
            m.perform_by_simple(&s, -back);
            if !m.is_done() { return Err(KernelError::failed(what)); }
            s = shell(&all(m.shape(), ShapeEnum::Face), what)?;
        }
        let thick = |s: &Shape| -> Res<Body> {
            let mut m = MakeThickSolid::new();
            m.make_thick_solid_by_simple(s, t);
            if !m.is_done() { return Err(KernelError::failed(what)); }
            let made = match &all(m.shape(), ShapeEnum::Solid)[..] { [one] => one.clone(), _ => crate::sweep::glue(&all(m.shape(), ShapeEnum::Face), what)? };
            let made = Body::made(made, cx.feature);
            if made.mass()?.volume < 0.0 { Ok(Body::made(made.shape.reversed(), cx.feature)) } else { Ok(made) }
        };
        let mut made = thick(&s)?;
        if sharp {
            // Each corner has moved along the mean of its faces. Find them anew, where the moved faces really meet.
            let mut net = Net::of(&made, &vec![0.0; made.parts.faces.len()], &[])?;
            for f in &mut net.f { f.tilted = true; }
            // The walls along the rims have moved with the corners. Those of each face alone are right.
            let rims = Parts::of(&s);
            let own = |b: &Body, e: &Edge| { let i = b.parts.edge_index().get(e.as_shape())?; b.parts.edges[i].sides.iter().map(|x| x.face).find(|f| !rims.faces.iter().any(|r| r.as_shape().is_same(b.parts.faces[*f].as_shape()))) };
            for (k, f) in rims.faces.iter().enumerate() {
                let on: Vec<&Edge> = rims.edges.iter().filter(|e| e.sides.len() == 1 && e.sides[0].face == k).map(|e| &e.edge).collect();
                if on.is_empty() { continue; }
                let alone = thick(&shell(&[f.as_shape().clone()], what)?)?;
                for e in on {
                    let (Some(i), Some(j)) = (own(&made, e), own(&alone, e)) else { return Err(KernelError::failed("a rim has no wall")) };
                    if !net.f[i].becomes(&alone.parts.faces[j])? { return Err(KernelError::failed("a rim looks the wrong way")); }
                }
            }
            // Where the rims of two faces that meet in an edge run different ways, a corner becomes two.
            let one = |other: bool| { let mut net = net.clone(); net.part_corners(other)?; let m = Moved::of(&made, net).map_err(stopped)?.body(&made, None)?; filled(b, &m, front, back)?; Ok(merge(m)) };
            return one(false).or_else(|e| one(true).map_err(|_| e));
        }
        filled(b, &made, front, back)?;
        Ok(merge(made))
    })
}

/// Whether the room on both sides of each face, and nothing beyond it, is filled.
fn filled(b: &Body, made: &Body, front: f64, back: f64) -> Res<()> {
    let thin = || KernelError::failed("the surface is bent too tightly for this thickness, or would run into itself").hint("make it thinner, or thicken it to the other side");
    let bad = crate::ask::check(made)?;
    if made.parts.open_edges() > 0 || !bad.is_empty() { note("thicken", &bad); return Err(thin()); }
    let faces = shell(&b.parts.faces.iter().map(|f| f.as_shape().clone()).collect::<Vec<_>>(), "the surface is broken")?;
    let (mut p, mut want) = (vec![], vec![]);
    for f in Parts::of(&faces).faces {
        let Some((o, _, n)) = crate::heal::middle(&f) else { continue };
        let n = if f.as_shape().orientation() == Orientation::Reversed { -n } else { n };
        let e = 0.02 * (front + back);
        for (d, inside) in [(front - e, true), (e - back, true), (front + e, false), (-back - e, false)] { p.push(o + n * d); want.push(inside); }
    }
    let is = crate::ask::inside(made, &p)?;
    note("filled", &(is.iter().zip(&want).filter(|(a, b)| a != b).count(), p.len()));
    if is != want { return Err(thin()); }
    Ok(())
}

impl History for Sewing {
    fn modified(&mut self, s: &Shape) -> Vec<Shape> { let m = if s.shape_type() == ShapeEnum::Face { Sewing::modified(self, s) } else { self.modified_sub_shape(s).unwrap_or_else(|_| s.clone()) }; if m.is_null() || m.is_same(s) { vec![] } else { vec![m] } }
    fn deleted(&mut self, _: &Shape) -> bool { false }
}

/// Joins surfaces along edges that lie closer than `gap`. The first one says where the front is. What is closed then is solid.
pub fn sew(cx: &Ctx, b: &[&Body], gap: f64) -> Res<Vec<Body>> {
    let what = "the surfaces cannot be sewn";
    if let Some(i) = b.iter().position(|b| !b.sheet) { return Err(KernelError::failed(if b.len() == 1 { "it is solid already".into() } else { format!("number {} is solid, only surfaces can be sewn", i + 1) }).hint("solids are joined with +")); }
    if !(gap > 0.0) { return Err(KernelError::failed("the gap has to be more than zero")); }
    guard(what, || {
        let mut s = Sewing::new(gap, true, true, true, false);
        for b in b { for f in &b.parts.faces { s.add(f.as_shape()).because(what)?; } }
        s.perform().because(what)?;
        if let Some(g) = s.gap() { note("sew", &g); return Err(KernelError::failed(what)); }
        note("sew", &(s.nb_free_edges(), s.nb_multiple_edges(), s.nb_contigous_edges(), s.nb_deleted_faces(), s.nb_degenerated_shapes()));
        let faces = all(s.sewed_shape(), ShapeEnum::Face);
        if s.nb_deleted_faces() > 0 { return Err(KernelError::failed("a face is smaller than the gap").hint("choose a smaller gap")); }
        let groups = sheets(faces)?;
        if groups.len() == b.len() && b.len() > 1 { return Err(KernelError::failed("no two of the surfaces meet in an edge").hint(format!("their edges are further apart than the gap of {} mm", short(gap)))); }
        // The very first face, as it came out of this.
        let lead = Sewing::modified(&s, b[0].parts.faces[0].as_shape());
        groups.into_iter().map(|g| {
            let p = Parts::of(&g);
            let shut = p.edges.iter().all(|e| e.sides.len() == 2);
            let g = if shut { crate::sweep::glue(&all(&g, ShapeEnum::Face), what)? } else { {
                let v = all(&shell(&all(&g, ShapeEnum::Face), what)?, ShapeEnum::Face);
                let back = v.iter().any(|f| f.is_same(&lead) && f.orientation() != lead.orientation());
                compound(v.into_iter().map(|f| if back { f.reversed() } else { f }))?
            } };
            Ok(merge(trace(g, b, &mut s, cx.feature)))
        }).collect()
    })
}

/// The region itself as a flat surface.
pub fn flat(cx: &Ctx, p: &Profile) -> Res<Body> { guard("the shape cannot become a surface", || Ok(Body::made(Outline::new(p)?.face()?.into_shape(), cx.feature))) }

/// Some faces of a body as surfaces of their own. Those that share an edge stay together.
pub fn take(_: &Ctx, b: &Body, faces: &[usize]) -> Res<Vec<Body>> {
    if faces.is_empty() { return Err(KernelError::failed("no face is left")); }
    let what = "the faces cannot become a surface";
    guard(what, || {
        let v = faces.iter().map(|i| Ok(b.face(*i)?.as_shape().clone())).collect::<Res<Vec<_>>>()?;
        let (known, edges) = (b.parts.face_index(), b.parts.edge_index());
        sheets(v)?.into_iter().map(|s| {
            let p = Parts::of(&s);
            let f = p.faces.iter().map(|f| known.get(f.as_shape()).map(|i| b.face_tags[i].clone()).unwrap_or_default()).collect();
            let e = p.edges.iter().map(|e| edges.get(e.edge.as_shape()).map(|i| b.edge_tags[i].clone()).unwrap_or_default()).collect();
            Ok(Body::new(s, p, f, e))
        }).collect()
    })
}
