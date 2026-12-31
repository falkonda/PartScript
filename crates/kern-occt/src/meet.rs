//! The lines in which faces meet others: where two surfaces go through each other, where a plane cuts them, and the edges they share.
use crate::body::{Body, compound, all};
use crate::fail::{Explain, Res, guard, note};
use crate::geom::{Curve, SurfKind};
use crate::measure::Skin;
use crate::show::Way;
use kern_math::Vec3;
use kern_script::kernel::{By, KernelError, Nurbs, Path, Seg3};
use occt_bop::bopalgo::Section;
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face, ShapeEnum};
use std::f64::consts::TAU;

const WHAT: &str = "the lines where they meet cannot be found";
/// How far a free curve may be from both surfaces.
const CLOSE: f64 = 1e-7;
/// Ends that are nearer than this are one place.
const TOUCH: f64 = 1e-5;

/// The faces of one side, and how large they are together with the other one.
fn faces(all: &[By<'_, Body>], far: (Vec3, f64)) -> Res<Vec<Face>> {
    let mut out = vec![];
    for q in all {
        match q {
            By::Plane(f) => out.push(crate::heal::plate(f.origin(), f.z(), far.1 + (far.0 - f.origin()).norm() + 1.0)?),
            By::Faces(o, i) => for i in *i { out.push(o.face(*i)?.clone()); },
        }
    }
    if out.is_empty() { return Err(KernelError::failed("no faces are given to meet")); }
    Ok(out)
}

/// All lines in which the faces of `a` meet those of `b`, the longest first. Each runs on as far as its pieces do without a branch.
/// Straight lines, circles and ellipses are exact, all others lie within 1e-7 of both sides.
pub fn meet(a: &[By<'_, Body>], b: &[By<'_, Body>]) -> Res<Vec<Path>> {
    for q in a.iter().chain(b) { if let By::Faces(o, _) = q { crate::net::plain(o)?; } }
    guard(WHAT, || {
        let mut far = kern_math::Aabb3::EMPTY;
        for q in a.iter().chain(b) { if let By::Faces(o, _) = q { let r = o.bounds()?; far = far.include(r.min).include(r.max); } }
        if far.is_empty() { return Err(KernelError::failed("two planes meet in a line without an end").hint("take a face for one of them")); }
        let far = (far.center(), far.size().norm());
        let (a, b) = (faces(a, far)?, faces(b, far)?);
        let mut s = Section::new();
        s.set_non_destructive(true);
        for f in [&a, &b] { s.add_argument(compound(f.iter().map(|f| f.as_shape().clone()))?); }
        s.perform();
        if s.has_errors() || s.shape().is_null() { note("meet", s.report()); return Err(KernelError::failed(WHAT)); }
        let mut segs = vec![];
        for e in all(s.shape(), ShapeEnum::Edge) {
            let e = Edge::from_shape_unchecked(e);
            if bt::degenerated(&e) { continue; }
            segs.extend(piece(&e, &a, &b)?);
        }
        if segs.is_empty() { return Err(KernelError::failed("they do not meet")); }
        let mut out = chained(segs);
        let long: Vec<f64> = out.iter().map(length).collect();
        let mut order: Vec<usize> = (0..out.len()).collect();
        order.sort_by(|x, y| long[*y].total_cmp(&long[*x]));
        let mut out: Vec<Option<Path>> = out.drain(..).map(Some).collect();
        Ok(order.into_iter().filter_map(|i| out[i].take()).collect())
    })
}

/// One edge as a piece of a way. A full circle comes in two halves, since a piece has two ends.
fn piece(e: &Edge, a: &[Face], b: &[Face]) -> Res<Vec<Seg3>> {
    let c = Curve::of(e).because(WHAT)?;
    Ok(match crate::show::form(&c, CLOSE).because(WHAT)? {
        Way::Straight { a, b } => vec![Seg3::Line { a, b }],
        Way::Round { c: o, u, v, sweep } if u.dot(v).abs() < 1e-12 * u.norm2() && (u.norm() - v.norm()).abs() < 1e-9 * u.norm() => {
            let at = |t: f64| o + u * t.cos() + v * t.sin();
            let n = if sweep > 0.75 * TAU { 2 } else { 1 };
            let k = sweep / n as f64;
            (0..n).map(|i| { let t = k * i as f64; Seg3::Arc { a: at(t), mid: at(t + 0.5 * k), b: at(t + k) } }).collect()
        }
        Way::Round { c: o, u, v, sweep } => {
            let n = if sweep > 0.75 * TAU { 2 } else { 1 };
            let k = sweep / n as f64;
            (0..n).map(|i| { let (s, q) = (k * i as f64).sin_cos(); Seg3::Nurbs(Nurbs::oval(o, u * q + v * s, v * q - u * s, 0.0, k)) }).collect()
        }
        Way::Free { curve, .. } => halves(finer(e, &c, a, b).unwrap_or(curve)).into_iter().map(Seg3::Nurbs).collect(),
    })
}

/// A curve that comes back to its start in two parts.
fn halves(c: Nurbs<Vec3>) -> Vec<Nurbs<Vec3>> {
    let (a, b) = c.ends();
    if a.dist(b) > TOUCH { return vec![c]; }
    let (lo, hi) = c.domain();
    let (x, y) = c.split(0.5 * (lo + hi));
    vec![x, y]
}

/// How far a place is from a surface, and the way out of it there. Free surfaces are searched from the place where the edge lies on them.
fn off(k: &Skin, uv: Option<(f64, f64)>, p: Vec3) -> Option<(f64, Vec3)> {
    let (s, q) = (&k.surf, p - k.surf.at.o);
    let h = q.dot(s.at.z);
    let e = q - s.at.z * h;
    match s.kind {
        SurfKind::Plane => Some((h, s.at.z)),
        SurfKind::Cylinder { r } => Some((e.norm() - r, e.normalized()?)),
        SurfKind::Cone { r, sin, cos } => Some(((e.norm() - r) * cos - h * sin, e.normalized()? * cos - s.at.z * sin)),
        SurfKind::Sphere { r } => Some((q.norm() - r, q.normalized()?)),
        SurfKind::Torus { major, minor } => { let d = q - e.normalized()? * major; Some((d.norm() - minor, d.normalized()?)) }
        SurfKind::Other => {
            let (mut u, mut v) = uv?;
            for _ in 0..12 {
                let (at, x, y) = s.d1(u, v);
                let (a, b, c, d) = (x.dot(x), x.dot(y), y.dot(y), p - at);
                let det = a * c - b * b;
                if det.abs() < 1e-14 * a * c { return None; }
                let (f, g) = (d.dot(x), d.dot(y));
                let (du, dv) = ((f * c - g * b) / det, (g * a - f * b) / det);
                (u, v) = (u + du, v + dv);
                if (x * du + y * dv).norm() < 1e-12 { break; }
            }
            let (at, x, y) = s.d1(u, v);
            let n = x.cross(y).normalized()?;
            Some(((p - at).dot(n), n))
        }
    }
}

/// The line again, led back onto both surfaces at every place. What the kernel gives runs a little beside them.
fn finer(e: &Edge, c: &Curve, a: &[Face], b: &[Face]) -> Option<Nurbs<Vec3>> {
    let uv = |k: &Skin, t: f64| k.uv_at(e, false, t).map(|q| (q.x, q.y));
    let mid = 0.5 * (c.a + c.b);
    let near = |l: &[Face]| -> Option<Skin> {
        let far = |k: &Skin| [c.a, mid, c.b].iter().map(|t| off(k, uv(k, *t), c.d0(*t)).map_or(f64::INFINITY, |d| d.0.abs())).fold(0.0, f64::max);
        l.iter().filter_map(|f| Skin::of(f).ok()).map(|k| (far(&k), k)).min_by(|x, y| x.0.total_cmp(&y.0)).filter(|k| k.0 < 1e-3).map(|k| k.1)
    };
    let (a, b) = (near(a)?, near(b)?);
    c.fitted(CLOSE, &[], |t| {
        let (o, d) = c.d1(t);
        let (d, qa, qb) = (d.normalized()?, uv(&a, t), uv(&b, t));
        let mut p = o;
        for _ in 0..10 {
            let ((x, n), (y, m)) = (off(&a, qa, p)?, off(&b, qb, p)?);
            let (z, det) = ((p - o).dot(d), n.cross(m).dot(d));
            // where they only touch, nothing says where the line is
            if det.abs() < 1e-3 { return None; }
            let step = (m.cross(d) * x + d.cross(n) * y + n.cross(m) * z) / det;
            p = p - step;
            if step.norm() < 1e-12 * (1.0 + p.norm()) { break; }
        }
        (p.dist(o) < 1e-2).then_some(p)
    })
}

fn ends(s: &Seg3) -> (Vec3, Vec3) { match s { Seg3::Line { a, b } | Seg3::Arc { a, b, .. } => (*a, *b), Seg3::Nurbs(c) => c.ends(), _ => (Vec3::ZERO, Vec3::ZERO) } }
fn turned(s: Seg3) -> Seg3 { match s { Seg3::Line { a, b } => Seg3::Line { a: b, b: a }, Seg3::Arc { a, mid, b } => Seg3::Arc { a: b, mid, b: a }, Seg3::Nurbs(c) => Seg3::Nurbs(c.reversed()), s => s } }
/// The direction at both ends, along the way.
fn ways(s: &Seg3) -> (Vec3, Vec3) {
    let unit = |v: Vec3| v.normalized().unwrap_or(Vec3::ZERO);
    match s {
        Seg3::Line { a, b } => (unit(*b - *a), unit(*b - *a)),
        Seg3::Arc { a, mid, b } => { let n = unit((*mid - *a).cross(*b - *mid)); let t = |p: Vec3, q: Vec3, r: Vec3| { let c = center(p, q, r); n.cross(p - c) }; (unit(t(*a, *mid, *b)), unit(t(*b, *a, *mid))) }
        Seg3::Nurbs(c) => { let r = c.reversed(); (unit(c.ahead() - c.poles[0]), unit(r.poles[0] - r.ahead())) }
        _ => (Vec3::ZERO, Vec3::ZERO),
    }
}
/// The centre of the circle through three places.
fn center(a: Vec3, b: Vec3, c: Vec3) -> Vec3 { let (u, v) = (b - a, c - a); let n = u.cross(v); a + (n.cross(u) * v.norm2() + v.cross(n) * u.norm2()) / (2.0 * n.norm2()) }

fn length(p: &Path) -> f64 {
    p.segs.iter().map(|s| match s {
        Seg3::Line { a, b } => a.dist(*b),
        Seg3::Arc { a, mid, b } => { let c = center(*a, *mid, *b); let (x, y, z) = (*a - c, *mid - c, *b - c); x.norm() * (x.angle(y) + y.angle(z)) }
        Seg3::Nurbs(c) => c.points(8).windows(2).map(|w| w[0].dist(w[1])).sum(),
        _ => 0.0,
    }).sum()
}

/// Pieces that go on from each other in rows. Where more than two meet, the straightest go together.
fn chained(segs: Vec<Seg3>) -> Vec<Path> {
    let mut left: Vec<Option<Seg3>> = segs.into_iter().map(Some).collect();
    let mut out = vec![];
    // the next one at the end of a row, turned so that it goes on; `last` leaves a branch to those that go through it more straight
    let next = |left: &mut Vec<Option<Seg3>>, at: Vec3, d: Vec3| -> Option<Seg3> {
        let mut best: Option<(f64, usize, bool)> = None;
        for (i, s) in left.iter().enumerate() {
            let Some(s) = s else { continue };
            let ((a, b), (x, y)) = (ends(s), ways(s));
            for (p, w, back) in [(a, x, false), (b, -y, true)] { if p.dist(at) < TOUCH && best.is_none_or(|k| w.dot(d) > k.0) { best = Some((w.dot(d), i, back)); } }
        }
        let (_, i, back) = best?;
        let s = left[i].take()?;
        Some(if back { turned(s) } else { s })
    };
    for i in 0..left.len() {
        let Some(s) = left[i].take() else { continue };
        let mut row = std::collections::VecDeque::from([s]);
        while ends(&row[row.len() - 1]).1.dist(ends(&row[0]).0) > TOUCH || row.len() == 1 && matches!(row[0], Seg3::Nurbs(_)) && ends(&row[0]).0.dist(ends(&row[0]).1) > TOUCH {
            let (at, d) = (ends(&row[row.len() - 1]).1, ways(&row[row.len() - 1]).1);
            let Some(s) = next(&mut left, at, d) else { break };
            row.push_back(s);
        }
        while ends(&row[row.len() - 1]).1.dist(ends(&row[0]).0) > TOUCH {
            let (at, d) = (ends(&row[0]).0, -ways(&row[0]).0);
            let Some(s) = next(&mut left, at, d) else { break };
            row.push_front(turned(s));
        }
        out.push(Path { segs: joined(row.into()) });
    }
    out
}

/// Neighbours on one line or circle as one piece, and ends that lie at one place to the last digit.
fn joined(row: Vec<Seg3>) -> Vec<Seg3> {
    let mut out: Vec<Seg3> = vec![];
    for s in row {
        let one = match (out.last(), &s) {
            (Some(Seg3::Line { a, b }), Seg3::Line { b: c, .. }) if (*b - *a).cross(*c - *b).norm() < 1e-9 * (*b - *a).norm() * (*c - *b).norm() => Some(Seg3::Line { a: *a, b: *c }),
            (Some(Seg3::Arc { a, mid, b }), Seg3::Arc { a: p, mid: m, b: c }) => {
                let (x, y) = (center(*a, *mid, *b), center(*p, *m, *c));
                let turn = |p: Vec3, q: Vec3, r: Vec3, o: Vec3| (p - o).angle(q - o) + (q - o).angle(r - o);
                let same = x.dist(y) < 1e-7 && ((*a - x).norm() - (*c - y).norm()).abs() < 1e-7 && (*mid - *a).cross(*b - *mid).normalized().zip((*m - *p).cross(*c - *m).normalized()).is_some_and(|(n, k)| n.dist(k) < 1e-7);
                (same && turn(*a, *mid, *b, x) + turn(*p, *m, *c, y) < 0.76 * TAU).then_some(Seg3::Arc { a: *a, mid: *b, b: *c })
            }
            _ => None,
        };
        if let Some(q) = one { if let Some(l) = out.last_mut() { *l = q; } } else { out.push(s); }
    }
    let n = out.len();
    let closed = n > 1 && ends(&out[n - 1]).1.dist(ends(&out[0]).0) < TOUCH;
    for i in 0..n - usize::from(!closed) {
        let p = ends(&out[i]).1;
        match &mut out[(i + 1) % n] { Seg3::Line { a, .. } | Seg3::Arc { a, .. } => *a = p, Seg3::Nurbs(c) => c.poles[0] = p, _ => {} }
    }
    out
}
