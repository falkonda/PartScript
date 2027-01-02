//! Rounds and chamfers that run over the end of the wall they stand on, such as one of radius 3 against a wall that is only 1.5 high.
//!
//! The port builds a strip that has to end on the faces beside the edge. Here the whole wedge between those faces and the
//! strip is made as a body of its own, longer than the edge. Where a face beside the edge ends sooner than the wedge does,
//! the face behind it goes on and cuts the wedge. What is left of it is added to the body, or taken away from it. Where the
//! wall ends all along at the same height, the ball rolls on its rim instead.
use crate::body::{Body, all};
use crate::boolean::boolean;
use crate::cleave::split;
use crate::fail::{Explain, Res, note};
use crate::geom::{Curve, CurveKind, Surf, SurfKind, at};
use crate::make;
use crate::measure::{Skin, onwards};
use kern_math::{Aabb3, Frame, Vec2, Vec3};
use kern_script::kernel::{Bend, BoolOp, By, Ctx, KernelError, Profile, Seg2};
use occt_classify::brep_class::FaceClassifier;
use occt_extrema2::brep_extrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_topo::brep::tool as bt;
use occt_topo::{Face, Orientation, ShapeEnum, Vertex, top_exp};
use std::collections::HashMap;
use std::f64::consts::TAU;

const WHAT: &str = "the strip cannot go on over the end of the wall";
/// Stands for a face of the wedge that lies on one of the body and becomes part of it.
const NOBODY: u32 = u32::MAX - 1;
fn no<T>(why: &str) -> Res<T> { note("over", &why); Err(KernelError::failed(WHAT)) }

/// What stands at an edge: a round of this radius, or a bevel with these distances on the first and the second face of the edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cut { Round(f64), Bevel([f64; 2]) }

/// Edges one after the other on one line or circle, between the same surfaces.
#[derive(Clone)]
struct Run { edges: Vec<usize>, faces: [Vec<usize>; 2], cut: Cut, concave: bool, line: Way, /// Along the line, or the angle.
    from: f64, to: f64, /// The strip stops square at this end, because it goes on along the next edge.
    stops: [bool; 2], ends: [Vertex; 2] }

impl Run {
    /// Whether a line that runs the same way lies beside the edges somewhere, and not only before or behind them.
    fn beside(&self, c: &Curve) -> bool {
        (0..=64).any(|i| {
            let t = self.line.along(c.d0(c.a + (c.b - c.a) * f64::from(i) / 64.0)) - self.from;
            let t = if let Way::Ring { .. } = self.line { t.rem_euclid(TAU) } else { t };
            t > 1e-6 && t < self.to - self.from - 1e-6
        })
    }
}

impl Run {
    /// This one and another on the same line as a single one, with the gap between them.
    fn bridged(&self, b: &Body, o: &Self) -> Option<Self> {
        if !self.line.same(&o.line) || self.concave != o.concave { return None; }
        // the same walls on both sides, which the gap may have parted, and as much of each
        let alike = |x: usize, y: usize| x == y || b.face(x).and_then(Surf::of).is_ok_and(|s| b.face(y).and_then(Surf::of).is_ok_and(|t| s.same(&t)));
        let turned = [false, true].into_iter().find(|t| (0..2).all(|k| o.faces[if *t { 1 - k } else { k }].iter().any(|f| alike(*f, self.faces[k][0]))) && self.cut == match o.cut { Cut::Bevel([x, y]) if *t => Cut::Bevel([y, x]), c => c })?;
        let at = [0, 1].map(|k| self.line.along(at(&bt::pnt(&o.ends[k]))));
        let (lo, hi) = if at[0] < at[1] { (0, 1) } else { (1, 0) };
        let mut n = self.clone();
        n.edges.extend(&o.edges);
        for k in 0..2 { for f in &o.faces[if turned { 1 - k } else { k }] { if !n.faces[k].contains(f) { n.faces[k].push(*f); } } }
        if let (Way::Ring { axis, .. }, Way::Ring { axis: a, .. }) = (&self.line, &o.line) {
            // the shorter way around to the other one
            let (lo, hi) = if axis.dot(*a) > 0.0 { (0, 1) } else { (1, 0) };
            let long = o.to - o.from;
            let (after, before) = ((at[lo] - self.to).rem_euclid(TAU), (self.from - at[hi]).rem_euclid(TAU));
            if self.to - self.from + long + after.min(before) > TAU { return None; }
            if after < before { (n.to, n.ends[1], n.stops[1]) = (self.to + after + long, o.ends[hi].clone(), o.stops[hi]); } else { (n.from, n.ends[0], n.stops[0]) = (self.from - before - long, o.ends[lo].clone(), o.stops[lo]); }
            return Some(n);
        }
        if at[lo] >= self.to { (n.to, n.ends[1], n.stops[1]) = (at[hi], o.ends[hi].clone(), o.stops[hi]); } else if at[hi] <= self.from { (n.from, n.ends[0], n.stops[0]) = (at[lo], o.ends[lo].clone(), o.stops[lo]); } else { return None; }
        Some(n)
    }
}

#[derive(Clone, Copy)]
enum Way { Line { p: Vec3, d: Vec3 }, Ring { c: Vec3, axis: Vec3, x: Vec3, r: f64 } }

impl Way {
    fn of(c: &Curve) -> Option<(Self, f64)> {
        let (p, d) = c.d1(c.a);
        match &c.kind {
            CurveKind::Line { .. } => Some((Self::Line { p, d: d.normalized()? }, c.length())),
            CurveKind::Circle { at, r } => { let x = (p - at.o).normalized()?; Some((Self::Ring { c: at.o, axis: x.cross(d).normalized()?, x, r: *r }, c.b - c.a)) }
            _ => None,
        }
    }
    /// Where a place lies along it.
    fn along(&self, q: Vec3) -> f64 {
        match *self { Self::Line { p, d } => (q - p).dot(d), Self::Ring { c, axis, x, .. } => (q - c).dot(axis.cross(x)).atan2((q - c).dot(x)).rem_euclid(TAU) }
    }
    fn same(&self, o: &Self) -> bool {
        match (self, o) {
            (Self::Line { p, d }, Self::Line { p: q, d: e }) => d.cross(*e).norm() < 1e-9 && (*q - *p).cross(*d).norm() < 1e-6,
            (Self::Ring { c, axis, r, .. }, Self::Ring { c: m, axis: a, r: s, .. }) => c.dist(*m) < 1e-6 && (r - s).abs() < 1e-6 && axis.cross(*a).norm() < 1e-9,
            _ => false,
        }
    }
    /// The plane across it, whose second axis is that of the ring.
    fn frame(&self, t: f64) -> Option<Frame> {
        match *self {
            Self::Line { p, d } => Frame::from_z(p + d * t, d),
            Self::Ring { c, axis, x, .. } => { let x = x * t.cos() + axis.cross(x) * t.sin(); Frame::new(c, x.cross(axis), x) }
        }
    }
    /// Where a line that runs along beside it goes through the plane across it.
    fn beside(&self, c: &Curve) -> Option<Vec2> {
        let (o, _) = Self::of(c)?;
        let fits = match (self, &o) {
            (Self::Line { d, .. }, Self::Line { d: e, .. }) => d.cross(*e).norm() < 1e-7,
            (Self::Ring { c, axis, .. }, Self::Ring { c: m, axis: a, .. }) => axis.cross(*a).norm() < 1e-7 && (*m - *c).cross(*axis).norm() < 1e-6,
            _ => false,
        };
        let l = self.frame(self.along(c.d0(c.a)))?.to_local(c.d0(c.a));
        fits.then_some(Vec2::new(l.x, l.y))
    }
    fn at(&self, t: f64) -> Vec3 { match *self { Self::Line { p, d } => p + d * t, Self::Ring { c, axis, x, r } => c + (x * t.cos() + axis.cross(x) * t.sin()) * r } }
}

/// A face as it looks in the plane across the edge. `n` points out of the material, at the edge.
#[derive(Clone, Copy, Debug)]
enum Trace { Line { n: Vec2 }, Ring { q: Vec2, r: f64, n: Vec2 } }

impl Trace {
    fn of(s: &Surf, way: &Way, f: &Frame, n: Vec2) -> Option<Self> {
        let flat = |v: Vec3| { let v = f.to_local(v); Vec2::new(v.x, v.y) };
        let a = &s.at;
        let par = |u: Vec3, v: Vec3| u.cross(v).norm() < 1e-7;
        match (*way, s.kind) {
            (Way::Line { .. }, SurfKind::Plane) => Some(Self::Line { n }),
            (Way::Line { d, .. }, SurfKind::Cylinder { r }) if par(d, a.z) => Some(Self::Ring { q: flat(a.o), r, n }),
            (Way::Ring { axis, .. }, SurfKind::Plane) if par(axis, a.z) => Some(Self::Line { n }),
            (Way::Ring { axis, c, .. }, SurfKind::Cylinder { .. } | SurfKind::Cone { .. }) if par(axis, a.z) && (a.o - c).cross(axis).norm() < 1e-6 => Some(Self::Line { n }),
            (Way::Ring { axis, c, .. }, SurfKind::Sphere { r }) if (a.o - c).cross(axis).norm() < 1e-6 => Some(Self::Ring { q: flat(a.o), r, n }),
            (Way::Ring { axis, c, .. }, SurfKind::Torus { major, minor }) if par(axis, a.z) && (a.o - c).cross(axis).norm() < 1e-6 => Some(Self::Ring { q: Vec2::new(major, flat(a.o).y), r: minor, n }),
            _ => None,
        }
    }
    fn n(&self) -> Vec2 { match self { Self::Line { n } | Self::Ring { n, .. } => *n } }
    /// The foot of a place on it.
    fn foot(&self, p: Vec2, c: Vec2) -> Vec2 { match *self { Self::Line { n } => c - n * (c - p).dot(n), Self::Ring { q, r, .. } => q + (c - q) * (r / c.dist(q)) } }
    /// All that lies `d` out of the material: a line as a place and a direction, or a circle.
    fn moved(&self, p: Vec2, d: f64) -> (Vec2, Result<Vec2, f64>) {
        match *self { Self::Line { n } => (p + n * d, Ok(Vec2::new(-n.y, n.x))), Self::Ring { q, r, n } => (q, Err(if n.dot(p - q) > 0.0 { r + d } else { r - d })) }
    }
    fn piece(&self, a: Vec2, b: Vec2) -> Seg2 { match *self { Self::Line { .. } => Seg2::Line { a, b }, Self::Ring { q, .. } => Seg2::Arc { a, b, center: q, ccw: (a - q).cross(b - q) > 0.0 } } }
}

fn meet(a: (Vec2, Result<Vec2, f64>), b: (Vec2, Result<Vec2, f64>)) -> Vec<Vec2> {
    match (a, b) {
        ((p, Ok(d)), (q, Ok(e))) => { let k = d.cross(e); if k.abs() < 1e-9 { vec![] } else { vec![p + d * ((q - p).cross(e) / k)] } }
        ((p, Ok(d)), (q, Err(r))) | ((q, Err(r)), (p, Ok(d))) => {
            let m = p + d * (q - p).dot(d);
            let h = r * r - m.dist(q).powi(2);
            if r <= 0.0 || h < 0.0 { vec![] } else { vec![m + d * h.sqrt(), m - d * h.sqrt()] }
        }
        ((p, Err(r)), (q, Err(s))) => {
            let l = p.dist(q);
            if r <= 0.0 || s <= 0.0 || l < 1e-9 { return vec![]; }
            let x = (l * l + r * r - s * s) / (2.0 * l);
            let h = r * r - x * x;
            if h < 0.0 { return vec![]; }
            let u = (q - p) * (1.0 / l);
            let (m, w) = (p + u * x, Vec2::new(-u.y, u.x) * h.sqrt());
            vec![m + w, m - w]
        }
    }
}

/// One side of the wedge: the face its strip ends on, from where that begins, and the way there from the edge over smooth neighbours.
#[derive(Clone)]
struct Side { from: Vec2, on: Trace, into: Vec2, lead: Vec<Seg2> }

/// The wedge in the plane across the edge at `p`: where it ends on both faces, the middle of the strip, and its outline. The
/// ball stands on a face, or on its rim.
fn wedge(p: Vec2, s: &[Side; 2], cut: Cut, concave: bool, rims: [Option<Vec2>; 2]) -> Res<([Vec2; 2], Vec2, Vec<Seg2>)> {
    let sign = if concave { 1.0 } else { -1.0 };
    let n = [0, 1].map(|i| s[i].on.n());
    let (ends, on, last) = match cut {
        Cut::Round(r) => {
            let on = [0, 1].map(|i| rims[i].map_or_else(|| s[i].on.moved(s[i].from, sign * r), |w| (w, Err(r))));
            let before = |c: Vec2| (0..2).all(|i| rims[i].is_none_or(|w| (c - w).dot(n[i]) * sign > 0.0));
            let c = meet(on[0], on[1]).into_iter().filter(|c| before(*c)).min_by(|a, b| a.dist(p).total_cmp(&b.dist(p)));
            let Some(c) = c else { return no("no ball fits between the faces") };
            let e = [0, 1].map(|i| rims[i].unwrap_or_else(|| s[i].on.foot(s[i].from, c)));
            let mid = c + ((e[0] + e[1]) * 0.5 - c).normalized().because(WHAT)? * r;
            (e, mid, Seg2::Arc { a: e[0], b: e[1], center: c, ccw: (e[0] - c).cross(e[1] - c) > 0.0 })
        }
        Cut::Bevel(d) => {
            if !s.iter().all(|t| matches!(t.on, Trace::Line { .. }) && t.lead.is_empty()) { return no("a bevel beside a bent face"); }
            let e = [0, 1].map(|i| p + s[i].into * d[i]);
            (e, (e[0] + e[1]) * 0.5, Seg2::Line { a: e[0], b: e[1] })
        }
    };
    if (0..2).any(|i| (ends[i] - s[i].from).dot(s[i].into) < 1e-6) { return no("the ball stands on the wrong side"); }
    let back = |v: &mut Vec<Seg2>| {
        v.reverse();
        for s in v { match s { Seg2::Line { a, b } => std::mem::swap(a, b), Seg2::Arc { a, b, ccw, .. } => { std::mem::swap(a, b); *ccw = !*ccw; } _ => {} } }
    };
    let [mut v, mut w] = [0, 1].map(|i| { let mut v = s[i].lead.clone(); v.push(s[i].on.piece(s[i].from, ends[i])); v });
    back(&mut w);
    v.push(last);
    v.extend(w);
    if (ends[0] - p).cross(ends[1] - p) < 0.0 { back(&mut v); }
    Ok((ends, on, v))
}

fn ends(b: &Body, e: usize) -> Res<[Vertex; 2]> { let (p, q) = top_exp::vertices(&b.edge(e)?.oriented(Orientation::Forward), false); Ok([p, q]) }
fn is(a: &Vertex, b: &Vertex) -> bool { a.as_shape().is_same(b.as_shape()) }

fn runs(b: &Body, edges: &[(usize, Cut)]) -> Res<Vec<Run>> {
    let info = b.edges()?;
    let surf: Vec<Option<Surf>> = b.parts.faces.iter().map(|f| Surf::of(f).ok()).collect();
    let alike = |x: usize, y: usize| x == y || matches!((&surf[x], &surf[y]), (Some(a), Some(b)) if a.same(b));
    let mut out: Vec<Run> = vec![];
    for (i, cut) in edges {
        let (Some(c), e) = (Curve::of(b.edge(*i)?), &info[*i]) else { return no("an edge without a curve") };
        let Some((line, len)) = Way::of(&c) else { return no("neither a line nor a circle") };
        // `Way::of` starts at the edge's own start and runs along with it
        let closed = matches!(line, Way::Ring { .. }) && len > TAU - 1e-9;
        let mut stops = [false; 2];
        let v = ends(b, *i)?;
        if !closed { for (next, last, _) in onwards(b, &[*i])? { if last == *i && edges.iter().any(|e| e.0 == next) { let w = ends(b, next)?; for k in 0..2 { stops[k] |= w.iter().any(|w| is(w, &v[k])); } } } }
        out.push(Run { edges: vec![*i], faces: e.faces.map(|f| vec![f]), cut: *cut, concave: e.bend == Bend::Concave, line, from: 0.0, to: len, stops, ends: v });
    }
    // those that go on along the same line become one
    let mut k = 0;
    while k < out.len() {
        let Some(j) = (k + 1..out.len()).find(|j| {
            let (x, y) = (&out[k], &out[*j]);
            x.concave == y.concave && x.line.same(&y.line) && x.ends.iter().any(|p| y.ends.iter().any(|q| is(p, q))) && {
                let turned = !alike(x.faces[0][0], y.faces[0][0]);
                alike(x.faces[0][0], y.faces[usize::from(turned)][0]) && alike(x.faces[1][0], y.faces[usize::from(!turned)][0]) && match (x.cut, y.cut) { (Cut::Bevel(p), Cut::Bevel([q, r])) => p == if turned { [r, q] } else { [q, r] }, (p, q) => p == q }
            }
        }) else { k += 1; continue };
        let o = out.remove(j);
        let x = &mut out[k];
        let len = o.to - o.from;
        let turned = !alike(x.faces[0][0], o.faces[0][0]);
        for (s, f) in o.faces.into_iter().enumerate() { x.faces[if turned { 1 - s } else { s }].extend(f); }
        x.edges.extend(o.edges);
        // which end they share, and which one of the other is free
        let (a, c) = (0..2).flat_map(|a| (0..2).map(move |c| (a, c))).find(|(a, c)| is(&x.ends[*a], &o.ends[*c])).because(WHAT)?;
        if a == 0 { x.from -= len; } else { x.to += len; }
        (x.ends[a], x.stops[a]) = (o.ends[1 - c].clone(), o.stops[1 - c]);
        if matches!(x.line, Way::Ring { .. }) && x.to - x.from > TAU - 1e-6 { (x.to, x.stops) = (x.from + TAU, [false; 2]); }
    }
    // a wall may be divided into several faces
    for r in &mut out { for l in &mut r.faces {
        let mut k = 0;
        while k < l.len() {
            for e in info { for s in 0..2 { if e.faces[s] == l[k] && !l.contains(&e.faces[1 - s]) && alike(e.faces[s], e.faces[1 - s]) { l.push(e.faces[1 - s]); } } }
            k += 1;
        }
    } }
    Ok(out)
}

/// Whether a face goes away from the surface of the one it joins smoothly at an edge, into the material, or out of it.
fn falls(b: &Body, edge: usize, from: usize, to: usize, inwards: bool) -> Res<bool> {
    let c = Curve::of(b.edge(edge)?).because(WHAT)?;
    let (p, way) = c.d1(0.5 * (c.a + c.b));
    let f = b.face(from)?;
    let (s, o) = (Skin::of(f)?, Skin::of(b.face(to)?)?);
    let normal = |p: Vec3| -> Option<(Vec3, Vec3)> { let q = s.foot(p); Some((s.surf.d0(q.x, q.y), s.normal(q.x, q.y)?)) };
    let aside = way.cross(normal(p).because(WHAT)?.1).normalized().because(WHAT)?;
    for h in [0.01, 0.001] { for d in [aside * h, aside * -h] {
        let q = o.foot(p + d);
        if !o.holds(q) { continue; }
        let m = o.surf.d0(q.x, q.y);
        let (foot, n) = normal(m).because(WHAT)?;
        return Ok((m - foot).dot(n) * if inwards { -1.0 } else { 1.0 } > 1e-9);
    } }
    Ok(false)
}

/// A face that is asked about many places.
struct Seat { skin: Skin, class: FaceClassifier }

impl Seat {
    fn of(f: &Face) -> Res<Self> { Ok(Self { skin: Skin::of(f)?, class: FaceClassifier::new() }) }
    fn holds(&mut self, q: Vec3) -> bool {
        let uv = self.skin.foot(q);
        self.skin.surf.d0(uv.x, uv.y).dist(q) < 1e-4 && self.skin.holds_by(uv, 1e-9, &mut self.class)
    }
}

/// How far a place is from a body.
fn far(b: &Body, p: Vec3) -> Res<f64> {
    let v = crate::profile::vertex(p);
    let mut d = DistShapeShape::new(v.as_shape(), &b.shape, ExtFlag::Min, ExtAlgo::Grad, 1).because(WHAT)?;
    if !d.is_done() { d.perform().because(WHAT)?; }
    d.value().because(WHAT)
}

/// Both faces in the plane across the edge, and where the edge is there.
fn sides(b: &Body, r: &Run) -> Res<(Vec2, [Side; 2])> {
    let f = r.line.frame(r.from).because(WHAT)?;
    let here = r.line.at(r.from);
    let p = { let v = f.to_local(here); Vec2::new(v.x, v.y) };
    let mut side = [None; 2];
    for k in 0..2 {
        let face = b.face(r.faces[k][0])?;
        let s = Skin::of(face)?;
        let q = s.foot(here);
        let n = f.dir_to_local(s.normal(q.x, q.y).because(WHAT)?);
        side[k] = Trace::of(&s.surf, &r.line, &f, Vec2::new(n.x, n.y).normalized().because(WHAT)?);
    }
    let [Some(s0), Some(s1)] = side else { return no("the strip is no part of a cylinder or a ring") };
    let (s, sign) = ([s0, s1], if r.concave { 1.0 } else { -1.0 });
    Ok((p, [0, 1].map(|i| {
        let t = Vec2::new(-s[i].n().y, s[i].n().x);
        Side { from: p, on: s[i], into: if t.dot(s[1 - i].n()) * sign > 0.0 { t } else { -t }, lead: vec![] }
    })))
}

/// Where a side goes on: over these faces, past the smooth edges that lie at `at`.
struct Next { side: Side, faces: Vec<usize>, at: Vec2, joints: Vec<usize> }

/// The same side, where the strip runs on over a face that joins smoothly along a line beside the edge and all along it.
fn onto(b: &Body, r: &Run, s: &Side, k: usize, tip: Vec2) -> Res<Option<Next>> {
    let mut found: Option<(Vec2, Vec<usize>, f64)> = None;
    let mut joints = vec![];
    for (i, e) in b.edges()?.iter().enumerate() {
        if e.bend != Bend::Smooth { continue; }
        let Some(j) = (0..2).find(|j| r.faces[k].contains(&e.faces[*j]) && !r.faces[k].contains(&e.faces[1 - j])) else { continue };
        let Some((w, long)) = Curve::of(b.edge(i)?).and_then(|c| Some((r.line.beside(&c)?, Way::of(&c)?.1))) else { continue };
        let l = w.dist(s.from);
        if l < 1e-6 || l > tip.dist(s.from) - 1e-6 || (w - s.from).dot(tip - s.from) <= 0.0 { continue; }
        joints.push((w, i));
        match &mut found { Some(o) if o.0.dist(w) < 1e-6 => { o.1.push(e.faces[1 - j]); o.2 += long; } Some(o) if o.0.dist(s.from) < l => {} o => *o = Some((w, vec![e.faces[1 - j]], long)) }
    }
    let Some((w, faces, long)) = found else { return Ok(None) };
    if long < (r.to - r.from) * 0.999 { return Ok(None); }
    let f = r.line.frame(r.from).because(WHAT)?;
    // the normal goes on over a smooth edge
    let n = match s.on { Trace::Line { n } => n, Trace::Ring { q, n, .. } => { let m = (w - q).normalized().because(WHAT)?; if n.dot(s.from - q) > 0.0 { m } else { -m } } };
    let ahead = match s.on { Trace::Line { .. } => s.into, Trace::Ring { q, .. } => { let turn = (s.from - q).cross(s.into); let t = (w - q).perp().normalized().because(WHAT)?; if turn > 0.0 { t } else { -t } } };
    let joints = joints.into_iter().filter(|j| j.0.dist(w) < 1e-6).map(|j| j.1).collect();
    let Some(on) = Trace::of(&Surf::of(b.face(faces[0])?)?, &r.line, &f, n) else { return Ok(None) };
    let mut lead = s.lead.clone();
    lead.push(s.on.piece(s.from, w));
    Ok(Some(Next { side: Side { from: w, on, into: ahead, lead }, faces, at: w, joints }))
}

/// Whether a round of this size ends beyond a face that it stands on, somewhere along these edges. The port may give a wrong
/// body there instead of none.
pub fn overruns(b: &Body, edges: &[(usize, Cut)]) -> bool {
    let mut seats: HashMap<usize, Seat> = HashMap::new();
    let mut one = |r: &Run| -> Res<bool> {
        let (p, s) = sides(b, r)?;
        let (tips, ..) = wedge(p, &s, r.cut, r.concave, [None; 2])?;
        if widens(b, r, p, tips)? { return Ok(true); }
        for k in 0..2 {
            for f in &r.faces[k] { if !seats.contains_key(f) { seats.insert(*f, Seat::of(b.face(*f)?)?); } }
            for t in [0.01, 0.25, 0.5, 0.75, 0.99] {
                let q = r.line.frame(r.from + (r.to - r.from) * t).because(WHAT)?.to_world(Vec3::new(tips[k].x, tips[k].y, 0.0));
                if r.faces[k].iter().any(|f| seats.get_mut(f).is_some_and(|s| s.holds(q))) { continue; }
                if r.faces[k].iter().map(|f| far(&Body::made(b.face(*f)?.as_shape().clone(), 0), q)).collect::<Res<Vec<_>>>()?.into_iter().all(|l| l > 1e-5) { return Ok(true); }
            }
        }
        Ok(false)
    };
    match runs(b, edges) { Ok(r) => r.iter().any(|r| one(r).unwrap_or_else(|e| { note("overruns", &e.message); false })), Err(e) => { note("overruns", &e.message); false } }
}

/// Whether a face beside the edge gets wider behind the end of the edge, before the strip ends. The strip gets wider with it.
fn widens(b: &Body, r: &Run, p: Vec2, tips: [Vec2; 2]) -> Res<bool> {
    let info = b.edges()?;
    let (bend, other) = if r.concave { (Bend::Concave, Bend::Convex) } else { (Bend::Convex, Bend::Concave) };
    let ours = |f: usize| r.faces.iter().any(|v| v.contains(&f));
    let between = |x: usize, y: usize| info.iter().enumerate().filter(move |(_, e)| e.faces == [x, y] || e.faces == [y, x]);
    for (v, stop) in r.ends.iter().zip(r.stops) {
        if stop { continue; }
        for k in 0..2 { for floor in &r.faces[k] {
            // the face that ends it there
            for (i, e) in info.iter().enumerate() {
                if e.bend != other || !e.faces.contains(floor) || !ends(b, i)?.iter().any(|w| is(v, w)) { continue; }
                let f = if e.faces[0] == *floor { e.faces[1] } else { e.faces[0] };
                if ours(f) { continue; }
                for (j, h) in info.iter().enumerate() {
                    if h.bend != bend || !h.faces.contains(&f) { continue; }
                    let g = if h.faces[0] == f { h.faces[1] } else { h.faces[0] };
                    if ours(g) || !between(g, *floor).any(|(_, e)| e.bend == other) { continue; }
                    for w in ends(b, j)? {
                        let q = at(&bt::pnt(&w));
                        let Some(c) = r.line.frame(r.line.along(q)) else { continue };
                        let l = c.to_local(q);
                        let l = Vec2::new(l.x, l.y);
                        if (l - p).dot(tips[k] - p) > 0.0 && l.dist(p) < tips[k].dist(p) - 1e-6 && far(&Body::made(b.face(*floor)?.as_shape().clone(), 0), q)? < 1e-6 { return Ok(true); }
                    }
                }
            }
        } }
    }
    Ok(false)
}
/// Whether a strip ends with a flat face straight across it. The port does that where a wall leans or bends away from the end of the edge.
pub fn squared(b: &Body, n: &Body, edges: &[(usize, Cut)], feature: u32) -> bool {
    let Ok(runs) = runs(b, edges) else { return false };
    let across = |o: Vec3, z: Vec3| runs.iter().any(|r| match r.line {
        Way::Line { d, .. } => d.cross(z).norm() < 1e-6,
        Way::Ring { c, axis, .. } => axis.dot(z).abs() < 1e-6 && (c - o).dot(z).abs() < 1e-5,
    });
    n.parts.faces.iter().zip(&n.face_tags).filter(|x| x.1[..] == [feature]).any(|(f, _)| Surf::of(f).is_ok_and(|s| matches!(s.kind, SurfKind::Plane) && across(s.at.o, s.at.z)))
}

/// Whether a body `n` that has these strips lacks a part of one. The port may let a strip end at a notch beside the edge.
pub fn strays(b: &Body, n: &Body, edges: &[(usize, Cut)], feature: u32) -> bool {
    let one = |r: &Run, new: &mut [Seat]| -> Res<bool> {
        let (p, s) = sides(b, r)?;
        let (tips, on, _) = wedge(p, &s, r.cut, r.concave, [None; 2])?;
        // near its ends another strip may meet it
        let rim = 1.5 * tips[0].dist(p).max(tips[1].dist(p)) / if let Way::Ring { r, .. } = r.line { r } else { 1.0 };
        let (lo, hi) = if r.to - r.from > 2.0 * rim { (r.from + rim, r.to - rim) } else { let m = 0.5 * (r.from + r.to); (m, m) };
        for t in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let f = r.line.frame(lo + (hi - lo) * t).because(WHAT)?;
            for k in [0.06, 0.5, 0.94] {
                let q = match r.cut {
                    Cut::Bevel(_) => tips[0] + (tips[1] - tips[0]) * k,
                    Cut::Round(size) => {
                        // the middle of the ball lies on the far side of the strip
                        let side = tips[1] - tips[0];
                        let deep = (size * size - 0.25 * side.norm2()).max(0.0).sqrt();
                        let m = (tips[0] + tips[1]) * 0.5;
                        let c = m + (m - on).normalized().because(WHAT)? * deep;
                        let (a, z) = (tips[0] - c, tips[1] - c);
                        let turn = a.cross(z).atan2(a.dot(z)) * k;
                        c + a * turn.cos() + a.perp() * turn.sin()
                    }
                };
                let q = f.to_world(Vec3::new(q.x, q.y, 0.0));
                if new.iter_mut().any(|s| s.holds(q)) { continue; }
                if crate::ask::contains(b, q)? != r.concave { note("over", &format!("a strip is missing at {q:?}")); return Ok(true); }
            }
        }
        Ok(false)
    };
    let mut new: Vec<Seat> = n.parts.faces.iter().zip(&n.face_tags).filter(|x| x.1.contains(&feature)).filter_map(|x| Seat::of(x.0).ok()).collect();
    runs(b, edges).is_ok_and(|r| r.iter().any(|r| one(r, &mut new).unwrap_or(false)))
}

fn say(v: &[Body]) -> String { format!("{} ({:.4})", v.len(), v.iter().filter_map(|b| b.mass().ok()).map(|m| m.volume).sum::<f64>()) }

/// Whether two faces meet in a corner that is of the same kind as a round between them would need, or go over into each other that way.
fn joined(b: &Body, x: usize, y: usize, concave: bool) -> Res<bool> {
    for (i, e) in b.edges()?.iter().enumerate() {
        if e.faces != [x, y] && e.faces != [y, x] { continue; }
        if e.bend == if concave { Bend::Concave } else { Bend::Convex } || e.bend == Bend::Smooth && !falls(b, i, x, y, concave)? { return Ok(true); }
    }
    Ok(false)
}

/// What of some bodies lies on the side of a face where the strip stays, and what lies beyond it, with the face as wide as it takes.
/// All that lies outside of a rounded corner of the body, where the faces beside it go on smoothly. The cylinder as a whole
/// would cut away far more than the corner does.
fn corner(cx: &Ctx, b: &Body, face: usize, reach: &Aabb3) -> Res<Option<Body>> {
    let skin = Skin::of(&b.face(face)?.oriented(Orientation::Forward))?;
    let SurfKind::Cylinder { r } = skin.surf.kind else { return Ok(None) };
    let [u0, u1, v0, v1] = skin.uv();
    if u1 - u0 > 0.45 * TAU || !b.edges()?.iter().any(|e| e.bend == Bend::Smooth && e.faces.contains(&face)) { return Ok(None); }
    let (p, q, m) = (skin.surf.d0(u0, v0), skin.surf.d0(u1, v0), skin.surf.d0(0.5 * (u0 + u1), v0));
    let up = (skin.surf.d0(u0, v1) - p).normalized().because(WHAT)?;
    let far = reach.size().norm() + 2.0 * r;
    // the middle of the circle: the chord, and its height over the arc
    let half = 0.5 * (u1 - u0);
    let out = (m - (p + q) * 0.5).normalized().because(WHAT)?;
    let c = m - out * r;
    // the body has to be inside
    let n = skin.surf.normal(0.5 * (u0 + u1), v0).because(WHAT)? * if b.face(face)?.as_shape().orientation() == Orientation::Reversed { -1.0 } else { 1.0 };
    if n.dot(out) < 0.0 { return Ok(None); }
    let f = Frame::new(c + up * ((reach.center() - c).dot(up) - far), up, out).because(WHAT)?;
    let at = |a: f64, l: f64| Vec2::new(a.cos(), a.sin()) * l;
    let (s, e, x) = (at(-half, r), at(half, r), (r + far) / half.cos());
    let outer = vec![Seg2::Arc { a: s, b: e, center: Vec2::ZERO, ccw: true }, Seg2::Line { a: e, b: at(half, r + far) }, Seg2::Line { a: at(half, r + far), b: at(0.0, x) }, Seg2::Line { a: at(0.0, x), b: at(-half, r + far) }, Seg2::Line { a: at(-half, r + far), b: s }];
    let outer = outer.into_iter().rev().map(|s| match s { Seg2::Arc { a, b, center, ccw } => Seg2::Arc { a: b, b: a, center, ccw: !ccw }, Seg2::Line { a, b } => Seg2::Line { a: b, b: a }, s => s }).collect();
    make::extrude(cx, &Profile { frame: f, outer, holes: vec![] }, up * (2.0 * far)).map(Some)
}

fn parted(cx: &Ctx, b: &Body, face: usize, parts: &[Body], reach: &Aabb3, concave: bool) -> Res<(Vec<Body>, Vec<Body>)> {
    if concave && !parts.is_empty() { if let Some(t) = corner(cx, b, face, reach)? {
        let (mut keep, mut gone) = (vec![], vec![]);
        for x in parts { keep.extend(boolean(cx, BoolOp::Difference, &[x], &[&t])?); gone.extend(boolean(cx, BoolOp::Intersection, &[x], &[&t])?); }
        return Ok((keep, gone));
    } }
    let f = b.face(face)?;
    let turned = f.as_shape().orientation() == Orientation::Reversed;
    let mut why = "it cannot go on".to_string();
    for sheet in crate::reach::ahead(f, reach) {
        let sheet = Body::made(sheet.as_shape().oriented(if (sheet.as_shape().orientation() == Orientation::Reversed) != turned { Orientation::Reversed } else { Orientation::Forward }), 0);
        match parts.iter().map(|x| split(cx, x, &By::Faces(&sheet, &[0]))).collect::<Res<Vec<_>>>() {
            Ok(v) => { let (inner, outer): (Vec<_>, Vec<_>) = v.into_iter().map(|[a, b]| (a, b)).unzip(); let (a, b) = (inner.concat(), outer.concat()); return Ok(if concave { (a, b) } else { (b, a) }); }
            Err(e) => why = e.message,
        }
    }
    no(&format!("face {face}: {why}"))
}

/// Where two strips on one face go around a corner that sticks out between them, such as at the foot of a box: which runs, and the corner.
fn turns(b: &Body, runs: &[Run]) -> Res<Vec<([usize; 2], Vertex)>> {
    let info = b.edges()?;
    let mut out = vec![];
    for (i, x) in runs.iter().enumerate() { for (j, y) in runs.iter().enumerate().skip(i + 1) {
        if x.concave != y.concave { continue; }
        for v in &x.ends {
            if !y.ends.iter().any(|w| is(v, w)) { continue; }
            // the face both stand on, and the edge between their other ones
            let turn = (0..2).any(|s| (0..2).any(|t| x.faces[s].iter().any(|f| y.faces[t].contains(f)) && info.iter().enumerate().any(|(k, e)| {
                e.bend == (if x.concave { Bend::Convex } else { Bend::Concave }) && (0..2).any(|m| x.faces[1 - s].contains(&e.faces[m]) && y.faces[1 - t].contains(&e.faces[1 - m])) && ends(b, k).is_ok_and(|w| w.iter().any(|w| is(w, v)))
            })));
            if turn { out.push(([i, j], v.clone())); }
        }
    } }
    Ok(out)
}

/// Whether some of these strips go around a corner that sticks out. The port ends both there instead of letting them meet.
pub fn turning(b: &Body, edges: &[(usize, Cut)]) -> bool { runs(b, edges).and_then(|r| turns(b, &r)).is_ok_and(|t| !t.is_empty()) }

/// Whether two of the strips lie on one circle with a gap between them, which may be so narrow that they meet behind it.
pub fn gapped(b: &Body, edges: &[(usize, Cut)]) -> bool {
    runs(b, edges).is_ok_and(|v| (0..v.len()).any(|i| (0..i).any(|j| matches!(v[i].line, Way::Ring { .. }) && v[i].bridged(b, &v[j]).is_some())))
}

/// Faces on the strips are new, all else belongs to the faces it lies on.
fn tagged(cx: &Ctx, x: &Body, strips: &[&Surf]) -> Body {
    let tags = x.parts.faces.iter().map(|f| if Surf::of(f).is_ok_and(|s| strips.iter().any(|t| s.same(t))) { smallvec![cx.feature] } else { smallvec![NOBODY] }).collect();
    let lines = vec![smallvec![cx.feature]; x.parts.edges.len()];
    Body::new(x.shape.clone(), crate::body::Parts::of(&x.shape), tags, lines)
}

/// What has to be added at a run of edges, or taken away there, with the whole wedge that it was cut from and its strip.
const OPEN: &str = "nothing stops the strip";
/// Walls stop a strip that goes around further than `LONG`: made wide, such a wall would cut it once more on the other side.
const AROUND: &str = "walls stop a strip that goes around";
const LONG: f64 = 1.6;

/// Whether a strip ends beside its faces on both sides, all along the edge. Such a ball is larger than the whole place: it touches
/// nothing, and would eat what lies around.
fn adrift(b: &Body, r: &Run, tips: [Vec2; 2]) -> Res<bool> {
    let mut seats = [0, 1].map(|k| r.faces[k].iter().map(|f| Seat::of(b.face(*f)?)).collect::<Res<Vec<_>>>());
    for t in [0.5, 0.25, 0.75, 0.05, 0.95] {
        let g = r.line.frame(r.from + (r.to - r.from) * t).because(WHAT)?;
        for k in 0..2 {
            let q = g.to_world(Vec3::new(tips[k].x, tips[k].y, 0.0));
            match &mut seats[k] { Ok(l) => if l.iter_mut().any(|s| s.holds(q)) { return Ok(false); }, Err(e) => return Err(e.clone()) }
        }
    }
    Ok(true)
}

/// The strip a little longer than its edge.
fn first(cx: &Ctx, b: &Body, r: &Run, alone: bool) -> Res<(Vec<Body>, Body, Surf)> {
    match tool_of(cx, b, r, None) { Err(e) if e.message == AROUND => {} t => return t }
    // one piece after the other, each only as far as its own walls
    let long = r.to - r.from;
    let all_around = long > TAU - 1e-3;
    let n = long.ceil();
    let spans = |from: f64, to: f64, n: f64| (0..n as usize).map(move |k| [from + (to - from) * k as f64 / n, from + (to - from) * (k + 1) as f64 / n]);
    let t = pieces(cx, b, r, spans(r.from, r.to, n).enumerate().map(|(k, [from, to])| ([from, to], [k > 0 || all_around || r.stops[0], k + 1 < n as usize || all_around || r.stops[1]])).collect());
    // Where the gap is so small that both ends run into each other behind it, the strip goes on as one.
    if alone && !all_around && r.stops == [false; 2] && TAU - long < 2.0 && t.as_ref().is_err_and(|e| e.message == OPEN) {
        note("over", &"once around past a gap");
        let gap = TAU - long;
        let half = 0.5 * gap + 0.4;
        let mid = r.to + 0.5 * gap;
        let rest = TAU - 2.0 * half;
        return pieces(cx, b, r, std::iter::once([mid - half, mid + half]).chain(spans(mid + half, mid + half + rest, rest.ceil())).map(|s| (s, [true; 2])).collect());
    }
    t
}

fn pieces(cx: &Ctx, b: &Body, r: &Run, spans: Vec<([f64; 2], [bool; 2])>) -> Res<(Vec<Body>, Body, Surf)> {
    let (mut parts, mut whole, mut strip) = (vec![], vec![], None);
    for ([from, to], stops) in spans {
        let t = tool_of(cx, b, &Run { from, to, stops, ..r.clone() }, None)?;
        parts.extend(t.0);
        whole.push(t.1);
        strip = Some(t.2);
    }
    let mut whole = boolean(cx, BoolOp::Union, &whole.iter().collect::<Vec<_>>(), &[])?;
    Ok((parts, whole.pop().because(WHAT)?, strip.because(WHAT)?))
}

/// The strip as it came out, or as long as the body where nothing stops it before.
fn tool(cx: &Ctx, b: &Body, r: &Run, first: Res<(Vec<Body>, Body, Surf)>) -> Res<(Vec<Body>, Body, Surf)> {
    match first {
        Err(e) if e.message == OPEN && matches!(r.line, Way::Line { .. }) => { let l = b.bounds()?.size().norm(); note("over", &"as long as the body"); tool_of(cx, b, r, Some(l)).map_err(|_| KernelError::failed(WHAT)) }
        Err(e) if e.message == OPEN => no(OPEN),
        r => r,
    }
}

fn tool_of(cx: &Ctx, b: &Body, r: &Run, long: Option<f64>) -> Res<(Vec<Body>, Body, Surf)> {
    let (p, mut s) = sides(b, r)?;
    let mut r = r.clone();
    let info = b.edges()?;
    let other_bend = if r.concave { Bend::Convex } else { Bend::Concave };
    let (mut tips, mut on, mut outline) = wedge(p, &s, r.cut, r.concave, [None; 2])?;
    let mut rims: [Option<(Vec2, Vec<usize>)>; 2] = [None, None];
    // on over smooth neighbours, as far as the ball reaches
    if matches!(r.cut, Cut::Round(_)) { for _ in 0..8 {
        let mut went = false;
        for k in 0..2 {
            if rims[k].is_some() { continue; }
            let Some(Next { side, faces, at, joints }) = onto(b, &r, &s[k], k, tips[k])? else { continue };
            let stood = |rims: &[Option<(Vec2, Vec<usize>)>; 2]| [0, 1].map(|k| rims[k].as_ref().map(|w| w.0));
            let mut t = s.clone();
            t[k] = side;
            let Ok(w) = wedge(p, &t, r.cut, r.concave, stood(&rims)) else {
                // it cannot stand there, so it rolls on the edge between the two
                let mut on_edge = rims.clone();
                on_edge[k] = Some((at, joints));
                if let Ok(w) = wedge(p, &s, r.cut, r.concave, stood(&on_edge)) { (tips, on, outline) = w; rims = on_edge; went = true; }
                continue;
            };
            note("over", &format!("goes on over {faces:?}"));
            (tips, on, outline) = w;
            s = t;
            r.faces[k].extend(faces);
            went = true;
        }
        if !went { break; }
    } }
    let r = &r;
    if matches!(r.cut, Cut::Round(_)) { for _ in 0..2 {
        for k in 0..2 {
            if rims[k].is_some() { continue; }
            let mut found: Option<(Vec2, Vec<usize>)> = None;
            for (i, e) in info.iter().enumerate() {
                if e.bend != other_bend || !e.faces.iter().any(|f| r.faces[k].contains(f)) { continue; }
                let Some((w, c)) = Curve::of(b.edge(i)?).and_then(|c| Some((r.line.beside(&c)?, c))) else { continue };
                // a face that gets wider behind the end of the edge has edges there that run the same way
                if !r.beside(&c) { continue; }
                let l = w.dist(p);
                if l < 1e-6 || l > tips[k].dist(p) - 1e-6 || (w - s[k].from).dot(tips[k] - s[k].from) <= 0.0 { continue; }
                match &mut found { Some(o) if o.0.dist(w) < 1e-6 => o.1.push(i), Some(o) if o.0.dist(p) < l => {} o => *o = Some((w, vec![i])) }
            }
            rims[k] = found;
        }
        if rims.iter().all(Option::is_none) { break; }
        (tips, on, outline) = wedge(p, &s, r.cut, r.concave, [0, 1].map(|k| rims[k].as_ref().map(|w| w.0)))?;
    } }
    if matches!(r.cut, Cut::Round(_)) && rims.iter().all(Option::is_none) && adrift(b, r, tips)? { return no("the ball stands beside the body on both sides"); }
    let size = tips[0].dist(p).max(tips[1].dist(p));
    // as long as the edge, and longer where it may run on
    let ring = if let Way::Ring { r, .. } = r.line { Some(r) } else { None };
    let more = long.unwrap_or(4.0 * size / ring.unwrap_or(1.0));
    let (mut from, mut to) = (if r.stops[0] { r.from } else { r.from - more }, if r.stops[1] { r.to } else { r.to + more });
    let full = ring.is_some() && to - from >= TAU - 1e-3;
    if full { if r.stops.contains(&true) { if r.stops[0] { to = r.from + TAU - 1e-2; } else { from = r.to - TAU + 1e-2; } } else { (from, to) = (r.from, r.from + TAU); } }
    let profile = Profile { frame: r.line.frame(from).because(WHAT)?, outer: outline, holes: vec![] };
    let whole = match r.line {
        Way::Line { d, .. } => {
            make::extrude(cx, &profile, d * (to - from))?
        }
        Way::Ring { c, axis, .. } => make::revolve(cx, &profile, c, axis, to - from)?,
    };
    // the strip itself is new, all else belongs to the faces it lies on
    let strip = {
        let mid = 0.5 * (from + to);
        let g = r.line.frame(mid).because(WHAT)?;
        let on = g.to_world(Vec3::new(on.x, on.y, 0.0));
        let mut best: Option<(f64, Surf)> = None;
        for f in &whole.parts.faces { let l = far(&Body::made(f.as_shape().clone(), 0), on)?; if best.as_ref().is_none_or(|b| l < b.0) { best = Some((l, Surf::of(f)?)); } }
        best.because(WHAT)?.1
    };
    // faces behind those beside the edge, where these end before the wedge does
    let room = long.unwrap_or(size / ring.unwrap_or(1.0));
    let ours = |f: usize| r.faces.iter().any(|v| v.contains(&f));
    let mut behind: Vec<usize> = vec![];
    for (i, e) in info.iter().enumerate() {
        if e.bend != other_bend && e.bend != Bend::Smooth || r.edges.contains(&i) { continue; }
        for k in 0..2 {
            let (own, other) = (e.faces[k], e.faces[1 - k]);
            let Some(s) = r.faces.iter().position(|v| v.contains(&own)) else { continue };
            if ours(other) || behind.contains(&other) || rims[s].as_ref().is_some_and(|w| w.1.contains(&i)) { continue; }
            let Some(c) = Curve::of(b.edge(i)?) else { continue };
            let reach = tips[s].dist(p) - 1e-6;
            // where the edge goes on, but not the strip, the face may bend away from it
            if e.bend == Bend::Smooth && !falls(b, i, own, other, r.concave)? { continue; }
            let within = (0..=64).any(|j| {
                let q = c.d0(c.a + (c.b - c.a) * f64::from(j) / 64.0);
                let t = r.line.along(q);
                let t = if ring.is_some() { let t = (t - r.from).rem_euclid(TAU); r.from + if t > 0.5 * (r.to - r.from) + 0.5 * TAU { t - TAU } else { t } } else { t };
                let Some(g) = r.line.frame(t) else { return false };
                let l = g.to_local(q);
                t > r.from + if r.stops[0] { 1e-6 } else { -room } && t < r.to + if r.stops[1] { -1e-6 } else { room } && Vec2::new(l.x, l.y).dist(p) < reach
            });
            if within { behind.push(other); }
        }
    }
    if ring.is_some() && r.to - r.from > LONG && !behind.is_empty() { return Err(KernelError::failed(AROUND)); }
    note("over", &format!("{} edges, wedge {size:.4}, {} faces behind: {behind:?}", r.edges.len(), behind.len()));
    let reach = whole.bounds()?.inflate(0.1 * size + 1e-3);
    // Rows of these faces stop the wedge, one row after the other. In a row, what lies within all faces between two corners of the
    // other kind stays, beginning where the edge ends.
    let mut rows: Vec<Vec<Vec<usize>>> = vec![];
    let mut left = behind;
    let first = |f: &usize| -> Res<bool> { for (i, e) in info.iter().enumerate() { if e.faces.contains(f) && !r.edges.contains(&i) && e.faces.iter().any(|f| ours(*f)) { let v = ends(b, i)?; if v.iter().any(|v| r.ends.iter().any(|w| is(v, w))) { return Ok(true); } } } Ok(false) };
    while !left.is_empty() {
        let mut start = 0;
        for (k, f) in left.iter().enumerate() { if first(f)? { start = k; break; } }
        let mut row = vec![vec![left.remove(start)]];
        let (mut k, mut j) = (0, 0);
        // faces next to the ones that are in it already
        while k < row.len() {
            if j == row[k].len() { (k, j) = (k + 1, 0); continue; }
            let at = row[k][j];
            let mut i = 0;
            while i < left.len() {
                let f = left[i];
                if joined(b, at, f, r.concave)? { row.push(vec![left.remove(i)]); }
                else if info.iter().any(|e| e.faces == [at, f] || e.faces == [f, at]) { row[k].push(left.remove(i)); }
                else { i += 1; }
            }
            j += 1;
        }
        // where the face beside the edge goes on around the end of the other one, the strip ends flush with it
        let mut around = false;
        for (i, e) in info.iter().enumerate() { if e.faces.contains(&row[0][0]) && e.faces.iter().any(|f| ours(*f)) && e.bend == if r.concave { Bend::Concave } else { Bend::Convex } { let v = ends(b, i)?; around |= v.iter().any(|v| r.ends.iter().any(|w| is(v, w))); } }
        if around { row.truncate(1); }
        rows.push(row);
    }
    let mut parts = vec![whole.clone()];
    for g in rows {
        let (mut kept, mut left) = (vec![], parts);
        for l in &g {
            let (mut now, mut gone) = (left, vec![]);
            // rounded corners first, before the flat faces that touch them cut there
            let (mut l, flat): (Vec<usize>, Vec<usize>) = l.iter().partition(|i| b.face(**i).and_then(|f| Surf::of(f)).is_ok_and(|s| matches!(s.kind, SurfKind::Cylinder { .. })));
            l.extend(flat);
            for i in &l { let (keep, rest) = parted(cx, b, *i, &now, &reach, r.concave)?; note("over", &format!("face {i} of {g:?}: {} stay, {} go", say(&keep), say(&rest))); now = keep; gone.extend(rest); }
            kept.extend(now);
            left = gone;
        }
        parts = if g.len() > 1 && kept.len() > 1 { boolean(cx, BoolOp::Union, &kept.iter().collect::<Vec<_>>(), &[])? } else { kept };
    }
    if parts.is_empty() { return no("nothing is left of the wedge"); }
    // only what touches the edge counts
    let mut left = vec![];
    let parts = boolean(cx, if r.concave { BoolOp::Difference } else { BoolOp::Intersection }, &parts.iter().collect::<Vec<_>>(), &[b])?;
    note("over", &format!("{} parts", parts.len()));
    for x in parts {
        let mut touches = false;
        for t in [0.5, 0.07, 0.93] { touches |= far(&x, r.line.at(r.from + (r.to - r.from) * t))? < 1e-5; }
        for i in &r.edges { let Some(c) = Curve::of(b.edge(*i)?) else { continue }; for t in [0.5, 0.07, 0.93] { touches |= far(&x, c.d0(c.a + (c.b - c.a) * t))? < 1e-5; } }
        if !touches { continue; }
        // it has to end by itself
        if !full { for v in all(&x.shape, ShapeEnum::Vertex) {
            let q = at(&bt::pnt(&Vertex::from_shape_unchecked(v)));
            let t = r.line.along(q);
            let near = |x: f64| if ring.is_some() { ((t - x + 0.5 * TAU).rem_euclid(TAU) - 0.5 * TAU).abs() < 1e-6 } else { (t - x).abs() < 1e-6 };
            if !r.stops[0] && near(from) || !r.stops[1] && near(to) { return Err(KernelError::failed(OPEN)); }
        } }
        left.push(tagged(cx, &x, &[&strip]));
    }
    if left.is_empty() { return no("no part of the wedge touches the edge"); }
    Ok((left, whole, strip))
}

/// The body with these strips. `on` is the one they are put on; `b` is that same body as it was when the edges were counted.
pub fn over(cx: &Ctx, b: &Body, on: &Body, edges: &[(usize, Cut)]) -> Res<Body> {
    let mut runs = runs(b, edges)?;
    // where three of them meet, or an outside edge and an inside one, there is a corner of its own
    for (i, r) in runs.iter().enumerate() { for v in &r.ends {
        if matches!(r.line, Way::Ring { .. }) && r.to - r.from > TAU - 1e-6 { continue; }
        let others: Vec<&Run> = runs.iter().enumerate().filter(|(j, o)| *j != i && o.ends.iter().any(|w| is(v, w))).map(|x| x.1).collect();
        if others.iter().any(|o| o.concave != r.concave) || others.len() > 1 { return no("the strips meet in a corner"); }
    } }
    let quiet = Ctx::new(cx.feature, cx.cancel.clone());
    let (mut add, mut take, mut tools) = (vec![], vec![], vec![]);
    let mut done: Vec<(usize, Body, Aabb3)> = vec![];
    let mut i = 0;
    while i < runs.len() {
        let r = &runs[i];
        // A hole that breaks through an edge parts it, but behind the hole the strip goes on as one.
        let other = |i: usize| (0..runs.len()).filter(|j| *j != i).find_map(|j| Some((i, j, runs[i].bridged(b, &runs[j])?)));
        let first = first(&quiet, b, r, other(i).is_none());
        let mut gap = if first.as_ref().is_err_and(|e| e.message == OPEN) { other(i) } else { None };
        if gap.is_none() {
            let (t, whole, strip) = tool(&quiet, b, r, first)?;
            // two strips that do not begin at the same corner must leave something between them
            'all: for x in &t {
                let room = x.bounds()?;
                for (j, y, box_) in &done {
                    if *j == i || runs[*j].concave != r.concave || runs[*j].ends.iter().any(|v| r.ends.iter().any(|w| is(v, w))) || !room.intersects(box_) { continue; }
                    let both = boolean(&quiet, BoolOp::Intersection, &[x], &[y])?;
                    if both.iter().map(|b| b.mass().map(|m| m.volume)).sum::<Result<f64, _>>()? > 1e-7 * x.mass()?.volume {
                        gap = other(i).or_else(|| other(*j));
                        if gap.is_none() { return no("two strips run into each other"); }
                        break 'all;
                    }
                }
                done.push((i, x.clone(), room));
            }
            if gap.is_none() {
                if r.concave { add.extend(t); } else { take.extend(t); }
                tools.push((whole, strip));
                i += 1;
                continue;
            }
        }
        let Some((x, y, one)) = gap else { continue };
        note("over", &"one strip past a gap");
        runs[x.min(y)] = one;
        runs.remove(x.max(y));
        (add, take, tools, i) = (vec![], vec![], vec![], 0);
        done.clear();
    }
    // around a corner that sticks out both go on until they meet
    for ([i, j], v) in turns(b, &runs)? {
        let both = boolean(&quiet, BoolOp::Intersection, &[&tools[i].0], &[&tools[j].0])?;
        if both.is_empty() { continue; }
        let concave = runs[i].concave;
        for x in boolean(&quiet, if concave { BoolOp::Difference } else { BoolOp::Intersection }, &both.iter().collect::<Vec<_>>(), &[b])? {
            if far(&x, at(&bt::pnt(&v)))? > 1e-5 { continue; }
            let x = tagged(cx, &x, &[&tools[i].1, &tools[j].1]);
            if concave { add.push(x); } else { take.push(x); }
        }
    }
    let mut now = on.clone();
    for (op, l) in [(BoolOp::Difference, take), (BoolOp::Union, add)] {
        if l.is_empty() { continue; }
        let v = boolean(&quiet, op, &[&now], &l.iter().collect::<Vec<_>>())?;
        let [one] = &v[..] else { return no("the body falls apart") };
        now = one.clone();
    }
    let own = |t: &crate::body::Tags| { let t: crate::body::Tags = t.iter().copied().filter(|t| *t != NOBODY).collect(); if t.is_empty() { smallvec![cx.feature] } else { t } };
    let (f, e) = (now.face_tags.iter().map(own).collect(), now.edge_tags.iter().map(own).collect());
    Ok(Body::new(now.shape.clone(), crate::body::Parts::of(&now.shape), f, e))
}
