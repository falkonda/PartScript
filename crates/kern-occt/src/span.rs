//! Rounds from one face to another that it does not touch: a full round over the face between them, whose radius follows from the three
//! faces, or one of a given radius that covers whatever lies between.
//!
//! The ball that rolls along both faces leaves a strip that is known exactly wherever the faces are straight along one direction, go
//! round one axis, or are three flat ones. [`heal`](crate::heal::strips) then puts the strips into the body.
use crate::body::Body;
use crate::fail::{Explain, Res, note, short};
use crate::geom::{Axes, SurfKind};
use crate::grow::{elementary, say};
use crate::heal::{Strip, strips};
use crate::measure::Skin;
use kern_math::{Vec2, Vec3};
use kern_script::kernel::{Ball as Size, Bend, Ctx, KernelError};
use occt_brepbuilder::MakeFace;
use occt_geom::HSurface;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

const TINY: f64 = 1e-9;
/// A strip that ends this close to a corner of its faces ends there.
const SNAP: f64 = 1e-5;

/// A surface cut across the way the ball goes. `n` and `out` point out of the material.
#[derive(Clone, Copy, Debug)]
enum Trace { Line { p: Vec2, n: Vec2 }, Ring { c: Vec2, r: f64, out: f64 } }

impl Trace {
    /// How far outside a place is, and the way there.
    fn off(&self, q: Vec2) -> (f64, Vec2) {
        match *self {
            Self::Line { p, n } => ((q - p).dot(n), n),
            Self::Ring { c, r, out } => { let d = q - c; let l = d.norm(); (out * (l - r), if l > 1e-300 { d * (out / l) } else { Vec2::new(out, 0.0) }) }
        }
    }
}

/// Places where two traces are `t` away, outside for a positive one.
fn both(a: &Trace, b: &Trace, t: f64) -> Vec<Vec2> {
    let turn = |v: Vec2| Vec2::new(-v.y, v.x);
    let moved = |x: &Trace| match *x { Trace::Line { p, n } => Trace::Line { p: p + n * t, n }, Trace::Ring { c, r, out } => Trace::Ring { c, r: r + out * t, out } };
    let on = |p: Vec2, d: Vec2, c: Vec2, r: f64| -> Vec<Vec2> { let m = p + d * (c - p).dot(d); let h = r * r - m.dist(c).powi(2); if r <= 0.0 || h < 0.0 { vec![] } else { vec![m - d * h.sqrt(), m + d * h.sqrt()] } };
    match (moved(a), moved(b)) {
        (Trace::Line { p, n }, Trace::Line { p: q, n: m }) => { let d = turn(n); let k = d.dot(m); if k.abs() < 1e-9 { vec![] } else { vec![p + d * ((q - p).dot(m) / k)] } }
        (Trace::Line { p, n }, Trace::Ring { c, r, .. }) | (Trace::Ring { c, r, .. }, Trace::Line { p, n }) => on(p, turn(n), c, r),
        (Trace::Ring { c, r, .. }, Trace::Ring { c: e, r: s, .. }) => {
            let l = c.dist(e);
            if l < TINY || r <= 0.0 || s <= 0.0 { return vec![]; }
            let u = (e - c) * (1.0 / l);
            on(c + u * ((l * l + r * r - s * s) / (2.0 * l)), turn(u), c, r)
        }
    }
}

/// The place that is equally far from all three, and how far.
fn middle(t: [Option<&Trace>; 3], mut q: Vec2) -> Option<(Vec2, f64)> {
    let mut d = 0.0;
    for _ in 0..60 {
        // a missing one is the axis
        let rows = t.map(|t| t.map_or(([1.0, 0.0, 0.0], -q.x), |t| { let (f, n) = t.off(q); ([n.x, n.y, -1.0], d - f) }));
        let m = rows.map(|r| Vec3::new(r.0[0], r.0[1], r.0[2]));
        let det = m[0].dot(m[1].cross(m[2]));
        if det.abs() < 1e-12 { return None; }
        let s = (m[1].cross(m[2]) * rows[0].1 + m[2].cross(m[0]) * rows[1].1 + m[0].cross(m[1]) * rows[2].1) * (1.0 / det);
        (q, d) = (q + Vec2::new(s.x, s.y), d + s.z);
        if !(q.x.is_finite() && q.y.is_finite()) { return None; }
        if s.norm() < 1e-13 * (1.0 + q.norm()) { return Some((q, d)); }
    }
    None
}

/// What all faces have in common: they run along `z`, or turn round it.
#[derive(Clone, Copy, Debug)]
struct Way { o: Vec3, x: Vec3, y: Vec3, z: Vec3, round: bool }

impl Way {
    fn new(o: Vec3, z: Vec3, round: bool) -> Option<Self> {
        let z = z.normalized()?;
        let e = if z.x.abs() < 0.6 { Vec3::X } else { Vec3::Y };
        let x = (e - z * e.dot(z)).normalized()?;
        Some(Self { o, x, y: z.cross(x), z, round })
    }

    fn flat(&self, p: Vec3) -> Vec2 { let d = p - self.o; if self.round { let h = d.dot(self.z); Vec2::new((d - self.z * h).norm(), h) } else { Vec2::new(d.dot(self.x), d.dot(self.y)) } }

    fn trace(&self, s: &Skin) -> Option<Trace> {
        let (a, flip) = (&s.surf.at, if s.turned { -1.0 } else { 1.0 });
        let same = |d: Vec3| d.cross(self.z).norm() < TINY;
        let on = |p: Vec3| (p - self.o).cross(self.z).norm() < 1e-7;
        let line = |p: Vec3, n: Vec3| { let n = if self.round { let r = ((p - self.o) - self.z * (p - self.o).dot(self.z)).normalized().unwrap_or(self.x); Vec2::new(n.dot(r), n.dot(self.z)) } else { Vec2::new(n.dot(self.x), n.dot(self.y)) }; Trace::Line { p: self.flat(p), n } };
        Some(match s.surf.kind {
            SurfKind::Plane => { let n = s.normal(0.0, 0.0)?; if if self.round { !same(n) } else { n.dot(self.z).abs() > TINY } { return None; } line(a.o, n) }
            SurfKind::Cylinder { r } if same(a.z) => if self.round { if !on(a.o) { return None; } line(s.surf.d0(0.0, 0.0), s.normal(0.0, 0.0)?) } else { Trace::Ring { c: self.flat(a.o), r, out: flip } },
            SurfKind::Cone { .. } if self.round && same(a.z) && on(a.o) => { let p = s.surf.d0(0.0, 0.0); if (p - a.o).norm() < 1e-6 { return None; } line(p, s.normal(0.0, 0.0)?) }
            SurfKind::Sphere { r } if self.round && on(a.o) => Trace::Ring { c: Vec2::new(0.0, self.flat(a.o).y), r, out: flip },
            SurfKind::Torus { major, minor } if self.round && same(a.z) && on(a.o) => Trace::Ring { c: Vec2::new(major, self.flat(a.o).y), r: minor, out: flip },
            _ => return None,
        })
    }

    /// The ways on which a ball could touch all these.
    fn of(s: &[&Skin]) -> Vec<Self> {
        let mut out: Vec<Self> = vec![];
        let axis = |s: &&Skin| match s.surf.kind { SurfKind::Cylinder { .. } | SurfKind::Cone { .. } | SurfKind::Torus { .. } => Some(s.surf.at), _ => None };
        let n: Vec<Vec3> = s.iter().filter(|s| matches!(s.surf.kind, SurfKind::Plane)).filter_map(|s| s.normal(0.0, 0.0)).collect();
        // the seams of round faces and of the new one lie in one place
        if let Some(a) = s.iter().find_map(axis) { out.extend([false, true].map(|round| Self { o: a.o, x: a.x, y: a.z.cross(a.x), z: a.z, round })); }
        for i in 0..n.len() { for j in 0..i { let d = n[i].cross(n[j]); if d.norm() > 1e-7 { out.extend(Self::new(s[0].surf.at.o, d, false)); } } }
        // two balls have an axis too
        let c: Vec<Vec3> = s.iter().filter(|s| matches!(s.surf.kind, SurfKind::Sphere { .. })).map(|s| s.surf.at.o).collect();
        if let [a, rest @ ..] = &c[..] { let z = rest.iter().find(|b| b.dist(*a) > 1e-7).map(|b| *b - *a).or(n.first().copied()); if let Some(z) = z { out.extend(Self::new(*a, z, true)); } }
        out.retain(|w| s.iter().all(|s| w.trace(s).is_some()));
        out
    }
}

/// The surface that a ball leaves, and where on it the faces are touched. `along_u`: it goes on with the first parameter.
struct Tube { kind: SurfKind, at: Axes, raw: HSurface, along_u: bool, arc: [f64; 2], touch: [f64; 2], r: f64, cuts: bool, faces: [usize; 2], /// From where to where it has both its faces beside it.
    span: [f64; 2], /// With this face as the one that is covered.
    over: Option<usize>, /// Where across it that one is touched, if an edge has to lie there: round faces that only touch are not seen to meet.
    rib: Option<f64> }

impl Tube {
    fn uv(&self, s: f64, a: f64) -> Vec2 { if self.along_u { Vec2::new(s, a) } else { Vec2::new(a, s) } }
    fn at(&self, s: f64, a: f64) -> Vec3 { crate::geom::Surf::bare(self.raw.clone()).d0(self.uv(s, a).x, self.uv(s, a).y) }
    /// How far along a place is.
    fn along(&self, p: Vec3) -> f64 { let d = p - self.at.o; if self.along_u { d.dot(self.at.y).atan2(d.dot(self.at.x)) } else { d.dot(self.at.z) / if let SurfKind::Cone { cos, .. } = self.kind { cos } else { 1.0 } } }
    fn ends(&self, k: usize) -> [Vec3; 2] { self.touch.map(|a| self.at(self.span[k], a)) }
    /// The same strip, which may run the other way.
    fn like(&self, o: &Self) -> bool {
        let same = |x: [Vec3; 2], y: [Vec3; 2]| x[0].dist(y[0]) < 1e-6 && x[1].dist(y[1]) < 1e-6 || x[0].dist(y[1]) < 1e-6 && x[1].dist(y[0]) < 1e-6;
        let (a, b, c, d) = (self.ends(0), self.ends(1), o.ends(0), o.ends(1));
        self.cuts == o.cuts && (self.r - o.r).abs() < 1e-6 && self.faces.iter().all(|f| o.faces.contains(f)) && (same(a, c) && same(b, d) || same(a, d) && same(b, c))
    }
}

fn tube(w: &Way, c: Vec2, t: f64, dirs: [Vec2; 2], via: Option<Vec2>, faces: [usize; 2], over: Option<usize>) -> Option<Tube> {
    let (r, cuts) = (t.abs(), t < 0.0);
    if r < 1e-7 { return None; }
    let angle = |d: Vec2| d.y.atan2(d.x);
    let up = |x: f64| x.rem_euclid(TAU);
    let (a, b) = (angle(dirs[0]), angle(dirs[1]));
    // from one to the other, over the third or else the short way
    let turned = match via { Some(v) => up(angle(v) - a) > up(b - a), None => up(b - a) > PI };
    let (from, len) = if turned { (b, up(a - b)) } else { (a, up(b - a)) };
    if len < 1e-6 || len > TAU - 1e-6 { return None; }
    let touch = if turned { [from + len, from] } else { [from, from + len] };
    let (kind, at) = if w.round {
        if c.x < -TINY { return None; }
        let o = w.o + w.z * c.y;
        (if c.x < 1e-7 { SurfKind::Sphere { r } } else { SurfKind::Torus { major: c.x, minor: r } }, Axes { o, x: w.x, y: w.y, z: w.z })
    } else { (SurfKind::Cylinder { r }, Axes { o: w.o + w.x * c.x + w.y * c.y, x: w.x, y: w.y, z: w.z }) };
    // none of it may come through the axis
    if w.round && c.x > 1e-7 && r > c.x && (0..=32).any(|i| c.x + r * (from + len * i as f64 / 32.0).cos() < 0.0) { return None; }
    Some(Tube { raw: elementary(kind, &at).ok()?, kind, at, along_u: w.round, arc: [from, from + len], touch, r, cuts, faces, span: [0.0; 2], over, rib: via.map(|v| from + up(angle(v) - from)).filter(|x| *x > from + 1e-6 && *x < from + len - 1e-6) })
}

/// Three flat faces that all lean against each other: the ball gets larger on its way.
fn cone(s: [&Skin; 3], faces: [usize; 2], over: usize) -> Option<Tube> {
    let n = [s[0].normal(0.0, 0.0)?, s[1].normal(0.0, 0.0)?, s[2].normal(0.0, 0.0)?];
    let d: [f64; 3] = std::array::from_fn(|i| n[i].dot(s[i].surf.at.o));
    let det = n[0].dot(n[1].cross(n[2]));
    if det.abs() < 1e-9 { return None; }
    let solve = |r: [f64; 3]| (n[1].cross(n[2]) * r[0] + n[2].cross(n[0]) * r[1] + n[0].cross(n[1]) * r[2]) * (1.0 / det);
    let (tip, way) = (solve(d), solve([1.0; 3]));
    if way.norm() < 1.0 + 1e-9 { return None; }
    // inside of the material on the side where all three are outside of the ball
    let here = (s[2].surf.d0(s[2].middle().x, s[2].middle().y) - tip).dot(way);
    let mid = crate::heal::middle(s[2].face()).map_or(here, |m| (m.0 - tip).dot(way));
    let (cuts, z) = (mid < 0.0, way * (mid.signum() / way.norm()));
    let (sin, cos) = { let s: f64 = 1.0 / way.norm(); (s, (1.0 - s * s).sqrt()) };
    let h = mid.abs() / way.norm();
    let side = |k: usize| { let m = n[k] * if cuts { 1.0 } else { -1.0 }; (m - z * m.dot(z)).normalized() };
    let (a, b, c) = (side(0)?, side(1)?, side(2)?);
    let at = Axes { o: tip + z * h, x: a, y: z.cross(a), z };
    let angle = |v: Vec3| v.dot(at.y).atan2(v.dot(at.x)).rem_euclid(TAU);
    let (b, c) = (angle(b), angle(c));
    let (arc, touch) = if c < b { ([0.0, b], [0.0, b]) } else { ([b, TAU], [TAU, b]) };
    let r = h * sin / cos;
    let kind = SurfKind::Cone { r, sin, cos };
    Some(Tube { raw: elementary(kind, &at).ok()?, kind, at, along_u: false, arc, touch, r, cuts, faces, span: [0.0; 2], over: Some(over), rib: None })
}

/// The stretches where both faces are really touched, each as a tube of its own.
fn spans(b: &Body, t: Tube, skins: &[Skin]) -> Vec<Tube> {
    let [f, g] = t.faces.map(|i| &skins[i]);
    let on = |s: f64| [(f, 0), (g, 1)].iter().all(|(k, i)| { let p = t.at(s, t.touch[*i]); let w = k.foot(p); k.surf.d0(w.x, w.y).dist(p) < 1e-6 && k.holds_by(w, 1e-7, &mut occt_classify::brep_class::FaceClassifier::new()) });
    let corners: Vec<f64> = t.faces.iter().filter_map(|i| b.face(*i).ok()).flat_map(|f| crate::body::all(f.as_shape(), occt_topo::ShapeEnum::Vertex)).map(|v| t.along(crate::geom::at(&occt_topo::brep::tool::pnt(&occt_topo::Vertex::from_shape_unchecked(v))))).collect();
    let Some((lo, hi)) = (if t.along_u { Some((-PI, PI)) } else { corners.iter().copied().fold(None, |a: Option<(f64, f64)>, s| Some(a.map_or((s, s), |a| (a.0.min(s), a.1.max(s))))) }) else { return vec![] };
    let n = 180;
    let s = |i: usize| lo + (hi - lo) * i as f64 / n as f64;
    let edge = |mut a: f64, mut z: f64| -> f64 {
        let w = on(a);
        for _ in 0..50 { let m = 0.5 * (a + z); if on(m) == w { a = m } else { z = m } }
        let e = 0.5 * (a + z);
        let size = if t.along_u { t.at(e, t.touch[0]).dist(t.at.o) } else { 1.0 };
        corners.iter().copied().flat_map(|c| if t.along_u { vec![c, c - TAU, c + TAU] } else { vec![c] }).filter(|c| (c - e).abs() * size < SNAP).min_by(|x, y| (x - e).abs().total_cmp(&(y - e).abs())).unwrap_or(e)
    };
    // (a step off the ends, where a corner may count as outside)
    let hair = 1e-4 * (hi - lo);
    let at = |i: usize| if t.along_u { s(i) } else { s(i).clamp(lo + hair, hi - hair) };
    let is: Vec<bool> = (0..=n).map(|i| on(at(i))).collect();
    let mut v: Vec<[f64; 2]> = vec![];
    let mut from = if is[0] { Some(lo) } else { None };
    for i in 0..n {
        match (is[i], is[i + 1]) { (false, true) => from = Some(edge(at(i), at(i + 1))), (true, false) => if let Some(a) = from.take() { v.push([a, edge(at(i), at(i + 1))]); }, _ => {} }
    }
    if let Some(a) = from { v.push([a, hi]); }
    if t.along_u && v.len() > 1 && is[0] && is[n] { let last = v.pop().unwrap_or_default(); v[0][0] = last[0] - TAU; }
    v.into_iter().filter(|x| x[1] - x[0] > 1e-7).map(|span| Tube { raw: t.raw.clone(), span, ..t }).collect()
}

/// The face of a strip. Ends where no other one goes on reach further.
fn strip(t: &Tube, open: [bool; 2], arc: [f64; 2]) -> Res<Strip> {
    let [mut a, mut b] = t.span;
    let whole = t.along_u && b - a > TAU - 1e-7;
    if whole { (a, b) = (0.0, TAU); } else {
        let more = if t.along_u { f64::min(0.15, 0.45 * (TAU - (b - a))) } else { t.r + 0.05 * (b - a) };
        if open[0] { a -= more; if let SurfKind::Cone { r, sin, .. } = t.kind { a = a.max(-0.999 * r / sin).min(t.span[0]); } }
        if open[1] { b += more; }
    }
    let (p, q) = (t.uv(a, arc[0]), t.uv(b, arc[1]));
    let face = MakeFace::surface_bounds(&t.raw, p.x, q.x, p.y, q.y, 1e-7).ok().and_then(|f| f.face_result().ok().cloned()).because("the round has no surface")?;
    let face = if t.cuts { face } else { occt_topo::Face::from_shape_unchecked(face.as_shape().reversed()) };
    let (at, along_u, cos, span) = (t.at, t.along_u, if let SurfKind::Cone { cos, .. } = t.kind { cos } else { 1.0 }, t.span);
    let here = move |p: Vec3| {
        let d = p - at.o;
        if !along_u { let s = d.dot(at.z) / cos; return s > span[0] && s < span[1]; }
        let s = d.dot(at.y).atan2(d.dot(at.x));
        whole || [s - TAU, s, s + TAU].iter().any(|s| *s > span[0] && *s < span[1])
    };
    let (kind, touch) = (t.kind, t.touch);
    let across = move |p: Vec3| {
        let d = p - at.o;
        let a = if along_u {
            let flat = (d - at.z * d.dot(at.z)).norm();
            d.dot(at.z).atan2(flat - if let SurfKind::Torus { major, .. } = kind { major } else { 0.0 })
        } else { d.dot(at.y).atan2(d.dot(at.x)) };
        let (lo, len) = (touch[0].min(touch[1]), (touch[1] - touch[0]).abs());
        // a cap has one border only
        if len < 1e-9 { return if (a - lo).abs() < 1e-6 { 0.0 } else { 1.0 }; }
        let x = (a - lo + 1e-6).rem_euclid(TAU) - 1e-6;
        x / len
    };
    Ok(Strip { face, cuts: t.cuts, here: Arc::new(here), across: Arc::new(across) })
}

/// The faces and all that go on smoothly from them, except `not`.
fn spread(b: &Body, from: &[usize], not: &[usize]) -> Res<Vec<usize>> {
    let (mut v, edges) = (from.to_vec(), b.edges()?);
    let mut k = 0;
    while let Some(f) = v.get(k).copied() {
        k += 1;
        for e in edges.iter().filter(|e| e.bend == Bend::Smooth && e.faces.contains(&f)) { for g in e.faces { if !v.contains(&g) && !not.contains(&g) { v.push(g); } } }
    }
    Ok(v)
}

/// All faces that share an edge with one of these.
fn beside(b: &Body, of: &[usize]) -> Res<Vec<usize>> {
    let mut v: Vec<usize> = b.edges()?.iter().filter(|e| e.faces.iter().any(|f| of.contains(f))).flat_map(|e| e.faces).filter(|f| !of.contains(f)).collect();
    v.sort_unstable();
    v.dedup();
    Ok(v)
}

/// The tubes between these faces.
fn tubes(b: &Body, skins: &[Skin], a: &[usize], z: &[usize], size: Size<'_>) -> Vec<Tube> {
    let mut out: Vec<Tube> = vec![];
    for f in a { for g in z {
        if f == g && (matches!(size, Size::Radius(_)) || !matches!(skins[*f].surf.kind, SurfKind::Cylinder { .. } | SurfKind::Cone { .. })) { continue; }
        // one pair is enough in one order
        if f > g && a.contains(g) && z.contains(f) { continue; }
        let (x, y) = (&skins[*f], &skins[*g]);
        let over: Vec<Option<usize>> = match size { Size::Over(c) => c.iter().map(|c| Some(*c)).collect(), _ => vec![None] };
        for c in over {
            let all: Vec<&Skin> = [Some(x), (f != g).then_some(y), c.map(|c| &skins[c])].into_iter().flatten().collect();
            let mut found = vec![];
            for w in Way::of(&all) {
                let (Some(p), Some(q)) = (w.trace(x), w.trace(y)) else { continue };
                match (size, c.map(|c| (c, w.trace(&skins[c])))) {
                    (Size::Radius(r), _) => for t in [-r, r] { for m in both(&p, &q, t) {
                        let dirs = [&p, &q].map(|x| x.off(m).1 * -t.signum());
                        found.extend(tube(&w, m, t, dirs, None, [*f, *g], None));
                    } },
                    (_, Some((c, Some(o)))) => {
                        let Some(mid) = crate::heal::middle(skins[c].face()).map(|m| w.flat(m.0)) else { continue };
                        let foot = |x: &Trace| { let (d, n) = x.off(mid); mid - n * d };
                        let start = if f == g { Vec2::new(0.0, mid.y) } else { (foot(&p) + foot(&q)) * 0.5 };
                        for start in [start, start - o.off(start).1, start + o.off(start).1] {
                            let Some((m, t)) = middle([Some(&p), if f == g { None } else { Some(&q) }, Some(&o)], start) else { continue };
                            let via = o.off(m).1 * -t.signum();
                            let mut dirs = [&p, &q].map(|x| x.off(m).1 * -t.signum());
                            // over the end of a pin the strip ends at its axis
                            if f == g { dirs[1] = Vec2::new(0.0, via.y); }
                            let Some(mut t) = tube(&w, m, t, dirs, if f == g { None } else { Some(via) }, [*f, *g], Some(c)) else { continue };
                            if f == g { t.touch[1] = t.touch[0]; if t.arc[0] > PI { t.arc = t.arc.map(|a| a - TAU); } if t.arc[1] > FRAC_PI_2 + 1e-9 { continue; } }
                            if matches!(skins[c].surf.kind, SurfKind::Plane) { t.rib = None; }
                            found.push(t);
                            break;
                        }
                    }
                    _ => {}
                }
            }
            if let (true, Some(c)) = (found.is_empty() && f != g, c) && [x, y, &skins[c]].iter().all(|s| matches!(s.surf.kind, SurfKind::Plane)) { found.extend(cone([x, y, &skins[c]], [*f, *g], c)); }
            for t in found { for t in spans(b, t, skins) { if !out.iter().any(|o| o.like(&t)) { out.push(t); } } }
        }
    } }
    out
}

/// The two sides of a face that is to be covered: the neighbours that look away from each other and have the longest edges with it.
fn sides(b: &Body, skins: &[Skin], over: &[usize]) -> Res<([usize; 2], bool)> {
    let info = b.edges()?;
    let mut near: Vec<(usize, f64, Vec3)> = vec![];
    for (i, e) in info.iter().enumerate() {
        let [f, g] = e.faces;
        let o = match (over.contains(&f), over.contains(&g)) { (true, false) => g, (false, true) => f, _ => continue };
        let c = crate::geom::Curve::of(b.edge(i)?).because("an edge has no curve")?;
        let p = c.d0(0.5 * (c.a + c.b));
        let w = skins[o].foot(p);
        let n = skins[o].normal(w.x, w.y).unwrap_or(Vec3::ZERO);
        match near.iter_mut().find(|x| x.0 == o) { Some(x) => x.1 += e.len, None => near.push((o, e.len, n)) }
    }
    if let [(f, ..)] = near[..] { return Ok(([f, f], false)); }
    let mut pairs: Vec<(f64, [usize; 2])> = vec![];
    for i in 0..near.len() { for j in 0..i { if near[i].2.dot(near[j].2) < -0.5 { pairs.push((near[i].1.min(near[j].1), [near[j].0, near[i].0])); } } }
    pairs.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    let best = pairs.first().because("the face has no two sides that look away from each other").map_err(|e| e.hint("choose the two faces that the round should go over to"))?;
    Ok((best.1, pairs.get(1).is_some_and(|p| p.0 > 0.999 * best.0)))
}

/// Which radii would do.
fn offer(b: &Body, skins: &[Skin], a: &[usize], z: &[usize]) -> Res<String> {
    let size = b.bounds()?.size().norm();
    let n = 60;
    let r = |i: usize| size * 10f64.powf(3.5 * i as f64 / n as f64 - 3.0);
    let good: Vec<usize> = (0..=n).filter(|i| !tubes(b, skins, a, z, Size::Radius(r(*i))).is_empty()).collect();
    Ok(match good[..] {
        [] => "choose two faces that look at the same gap".into(),
        [x, .., y] => format!("radii from about {} to {} do", short2(r(x)), short2(r(y))),
        [x] => format!("a radius of about {} does", short2(r(x))),
    })
}
fn short2(x: f64) -> String { let p = 10f64.powf(x.log10().floor() - 1.0); short((x / p).round() * p) }

/// The body with a round from the faces `a` to the faces `z`, and what there is to say about it. For a full round they may be left out.
pub fn span(cx: &Ctx, b: &Body, a: &[usize], z: &[usize], size: Size<'_>) -> Res<(Vec<Body>, Option<String>)> {
    let skins: Vec<Skin> = b.parts.faces.iter().map(Skin::of).collect::<Res<_>>()?;
    for i in a.iter().chain(z).chain(if let Size::Over(c) = size { c } else { &[] }) { if *i >= skins.len() { return Err(KernelError::failed("internal error: no such face")); } }
    let over: Vec<usize> = match size { Size::Over(c) => spread(b, c, &[a, z].concat())?, _ => vec![] };
    let size = match size { Size::Over(_) => Size::Over(&over), s => s };
    let mut said = None;
    let (a, z) = if a.is_empty() || z.is_empty() {
        let ([f, g], unsure) = sides(b, &skins, &over)?;
        if unsure { said = Some("the face is as long as it is wide, so two of its sides were chosen".to_string()); }
        (vec![f], vec![g])
    } else { (a.to_vec(), z.to_vec()) };
    // a bend in a rib goes on smoothly on both sides
    let (near_a, near_z) = (spread(b, &a, &[&over[..], &z].concat())?, spread(b, &z, &[&over[..], &a].concat())?);
    let mut t = tubes(b, &skins, &near_a, &near_z, size);
    let name = |f: &[usize]| b.faces().map(|i| say(i[f[0]].mid)).unwrap_or_default();
    if t.is_empty() {
        let plain = |f: &[usize]| f.iter().all(|i| !matches!(skins[*i].surf.kind, SurfKind::Other));
        return Err(match size {
            _ if !plain(&a) || !plain(&z) || !plain(&over) => KernelError::unsupported("a round from face to face goes over flat and round faces only, and one of these has a free form"),
            Size::Radius(r) => KernelError::failed(format!("a ball of radius {} cannot touch the face at {} and the one at {} at the same time", short(r), name(&a), name(&z))).hint(offer(b, &skins, &near_a, &near_z)?),
            Size::Over(_) => KernelError::failed(format!("no ball touches the face at {} and both its sides where they are", name(&over))).hint("the sides have to run along the face; for other shapes use a fillet with a radius"),
        });
    }
    // either it cuts or it fills: what goes further comes first
    let length = |t: &[Tube], cuts: bool| t.iter().filter(|t| t.cuts == cuts).map(|t| t.ends(0)[0].dist(t.at(0.5 * (t.span[0] + t.span[1]), t.touch[0]))).sum::<f64>();
    let first = length(&t, true) >= length(&t, false);
    let mut why = None;
    for cuts in [first, !first] {
        let v: Vec<Tube> = { let (x, y) = t.into_iter().partition(|t| t.cuts == cuts); t = y; x };
        if v.is_empty() { continue; }
        let open = |i: usize, k: usize| !v.iter().enumerate().any(|(j, o)| j != i && (0..2).any(|l| { let (p, q) = (v[i].ends(k), o.ends(l)); p[0].dist(q[0]) < SNAP && p[1].dist(q[1]) < SNAP || p[0].dist(q[1]) < SNAP && p[1].dist(q[0]) < SNAP }));
        let s: Vec<Strip> = v.iter().enumerate().flat_map(|(i, t)| { let o = [open(i, 0), open(i, 1)]; match t.rib { Some(m) => vec![strip(t, o, [t.arc[0], m]), strip(t, o, [m, t.arc[1]])], None => vec![strip(t, o, t.arc)] } }).collect|(i, t)| strip(t, [open(i, 0), open(i, 1)])).collect::<Res<_>>()?;
        note("span", &v.iter().map(|t| (t.kind, t.cuts, t.faces, t.span, t.arc, t.over)).collect::<Vec<_>>());
        let used: Vec<usize> = v.iter().flat_map(|t| t.faces).collect();
        let more = if over.is_empty() { beside(b, &used)? } else { vec![] };
        match strips(cx, b, &over, &s, &more) {
            Ok(r) => return Ok((r, said)),
            Err(e) if e.kind == kern_script::kernel::ErrorKind::Cancelled => return Err(e),
            Err(e) => { note("span", &e.message); why.get_or_insert(e); }
        }
    }
    Err(why.unwrap_or_else(|| KernelError::failed("the round does not fit")))
}
