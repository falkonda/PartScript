//! A surface over a closed run of edges or lines. Where the run lies in a plane the patch is flat, and where it is the rim of a
//! hole in one surface that surface goes on. Everything else becomes the surface that bends least between its edges, see `plate.rs`.
use crate::body::{Body, compound};
use crate::fail::{Explain, Res, guard, note};
use crate::fit;
use crate::join::bends;
use crate::geom::{Curve, SurfKind, gauss, pnt};
use crate::grow::{place, say};
use crate::measure::Skin;
use crate::plate::{self, Lean, Pin, Plate};
use crate::profile;
use kern_math::{Frame, Vec2, Vec3};
use kern_script::kernel::{Ctx, Join, KernelError, Path};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, HCurve2d};
use occt_geom::{BSplineSurface, HSurface, Surface};
use occt_gp::Pnt2d;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Face, Location, Orientation, Vertex};
use std::cell::RefCell;
use std::sync::Arc;

const WHAT: &str = "the edges cannot be filled";
/// Ends of edges closer than this meet.
pub(crate) const GAP: f64 = 1e-3;
const CLOSE: f64 = 1e-8;
/// How far the patch may be off its edges, as a part of its size, and at most.
const FINE: f64 = 4e-7;
const MOST: f64 = 1e-3;
/// How far it may be turned away from a face beside it.
const TURN: f64 = 1e-3;
/// How far its bend may be off that of the face beside it, as a part of it.
const JUMP: f64 = 2e-3;
/// How often its cells are made finer, and how many there may be in a row.
const STEPS: usize = 20;
const CELLS: usize = 90;
/// How many places of each line inside are held.
const PINS: usize = 400;

/// The face beside an edge.
pub(crate) struct Beside { pub skin: Arc<Skin>, pub edge: Edge, pub reversed: bool }

/// An edge of the run, walked backwards if `rev`.
pub(crate) struct Rim { pub c: Curve, pub rev: bool, pub side: Option<Beside>, /// How it goes over into that face.
    pub join: Join, /// Lengths from its start to the breaks of the curve.
    long: Vec<(f64, f64)> }

impl Rim {
    pub fn new(c: Curve, side: Option<Beside>) -> Self { Self { c, rev: false, side, join: Join::Touch, long: vec![] } }
    fn measured(mut self) -> Self {
        let mut l = 0.0;
        let b = self.c.breaks();
        self.long = vec![(b[0], 0.0)];
        for w in b.windows(2) { l += self.piece(w[0], w[1]); self.long.push((w[1], l)); }
        self
    }
    fn piece(&self, a: f64, b: f64) -> f64 { let h = 0.5 * (b - a); gauss(16).iter().map(|(x, w)| w * h * self.c.d1(a + h * (1.0 + x)).1.norm()).sum() }
    fn len(&self) -> f64 { self.long[self.long.len() - 1].1 }
    /// Length from the start of the walk to a parameter of the curve.
    fn way(&self, t: f64) -> f64 {
        let (a, l) = *self.long.iter().rev().find(|x| x.0 <= t).unwrap_or(&self.long[0]);
        let l = l + self.piece(a, t);
        if self.rev { self.len() - l } else { l }
    }
    /// The parameter of the curve at a part of the walk.
    pub fn own(&self, s: f64) -> f64 { let s = if self.rev { 1.0 - s } else { s }; self.c.a + (self.c.b - self.c.a) * s }
    pub fn at(&self, s: f64) -> Vec3 { self.c.d0(self.own(s)) }
    /// The place and the direction of the walk.
    fn walk(&self, t: f64) -> Option<(Vec3, Vec3)> { let (p, d) = self.c.d1(t); Some((p, if self.rev { -d } else { d }.normalized()?)) }
    /// How the face beside it bends there: along the way out of it and `d`, for the square of the first, for twice both, and for the square of the second.
    fn bends(&self, t: f64) -> Option<([Vec3; 2], [f64; 3])> {
        if self.join < Join::Curved { return None; }
        let (out, n) = self.beyond(t)?;
        let s = self.side.as_ref()?;
        let d = self.c.d1(t).1.normalized()?;
        if s.skin.surf.is_plane() { return Some(([out, d], [0.0; 3])); }
        let uv = s.skin.uv_at(&s.edge, s.reversed, t)?;
        let form = s.skin.surf.bent(uv.x, uv.y);
        let k = |x: Vec3| bends(&form, n, x);
        let (a, b) = (k(out)?, k(d)?);
        Some(([out, d], [a, 0.5 * (k(out + d)? - a - b), b]))
    }
    /// How the face beside it goes on beyond the edge, and which way it looks there. Only for one that the patch goes over into.
    fn beyond(&self, t: f64) -> Option<(Vec3, Vec3)> {
        if self.join == Join::Touch { return None; }
        let s = self.side.as_ref()?;
        let uv = s.skin.uv_at(&s.edge, s.reversed, t)?;
        let n = s.skin.normal(uv.x, uv.y)?;
        let d = self.c.d1(t).1.normalized()?;
        Some((if s.reversed { -d } else { d }.cross(n).normalized()?, n))
    }
}

/// Closed runs out of loose edges.
fn runs(rims: Vec<Rim>) -> Res<Vec<Vec<Rim>>> {
    let mut left: Vec<Option<Rim>> = rims.into_iter().map(Some).collect();
    let mut out = vec![];
    while let Some(i) = left.iter().position(Option::is_some) {
        let first = left[i].take().because(WHAT)?;
        let (start, mut end) = (first.at(0.0), first.at(1.0));
        let mut run = vec![first];
        while start.dist(end) > GAP || run.len() == 1 && run[0].c.length() < 2.0 * GAP {
            let near = left.iter().enumerate().filter_map(|(i, r)| r.as_ref().map(|r| (i, r))).flat_map(|(i, r)| [(i, false, r.at(0.0).dist(end)), (i, true, r.at(1.0).dist(end))]).min_by(|a, b| a.2.total_cmp(&b.2));
            let Some((i, rev, _)) = near.filter(|n| n.2 <= GAP) else { return Err(KernelError::failed(format!("the edges do not close up, there is a gap at {}", say(end))).hint("choose all edges around the opening")) };
            let mut r = left[i].take().because(WHAT)?;
            r.rev = rev;
            end = r.at(1.0);
            run.push(r);
        }
        out.push(run);
    }
    Ok(out)
}

pub(crate) fn turn_back(run: &mut [Rim]) { run.reverse(); for r in run { r.rev = !r.rev; } }

/// Twice the area that a run goes around, square to it.
fn around(run: &[Rim]) -> Vec3 {
    let o = run[0].at(0.0);
    run.iter().flat_map(|r| (0..64).map(move |i| (r.at(f64::from(i) / 64.0), r.at(f64::from(i + 1) / 64.0)))).fold(Vec3::ZERO, |s, (p, q)| s + (p - o).cross(q - o))
}

fn crosses(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool { let side = |a: Vec2, b: Vec2, p: Vec2| (b - a).cross(p - a) > 0.0; side(a, b, c) != side(a, b, d) && side(c, d, a) != side(c, d, b) }

/// Whether a closed trail nowhere meets itself.
fn simple(p: &[Vec2]) -> bool {
    let n = p.len();
    (0..n).all(|i| (i + 2..n).all(|j| i == 0 && j == n - 1 || !crosses(p[i], p[i + 1], p[j], p[(j + 1) % n])))
}

fn encloses(p: &[Vec2], q: Vec2) -> bool { (0..p.len()).filter(|i| { let (a, b) = (p[*i], p[(i + 1) % p.len()]); (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) }).count() % 2 == 1 }

/// Where the run lies in the plane over which the patch stands.
enum Chart { /// As seen from above.
    Seen(Frame, f64), /// Its edges in order are the sides of a polygon in a circle.
    Sides(Vec<(Vec2, Vec2)>) }

impl Chart {
    fn of(run: &[Rim], o: Vec3, up: Vec3, size: f64) -> Res<Self> {
        let f = Frame::from_z(o, up).because(WHAT)?;
        let seen = Self::Seen(f, size);
        const N: usize = 48;
        let trail: Vec<Vec2> = run.iter().enumerate().flat_map(|(k, r)| { let seen = &seen; (0..N).map(move |i| seen.at(run, k, r.own(i as f64 / N as f64))) }).collect();
        // Where an edge stands upright nothing is seen of it.
        let steep = run.iter().any(|r| (0..=N).any(|i| r.c.d1(r.own(i as f64 / N as f64)).1.normalized().is_none_or(|d| d.cross(up).norm() < 0.2)));
        // Nor may a corner in space look like none.
        let hidden = (0..run.len()).any(|k| {
            let (a, b) = (&run[(k + run.len() - 1) % run.len()], &run[k]);
            let turn = a.walk(a.own(1.0)).zip(b.walk(b.own(0.0))).map(|(x, y)| x.1.cross(y.1).norm());
            let flat = seen.along(run, (k + run.len() - 1) % run.len(), a.own(1.0)).zip(seen.along(run, k, b.own(0.0))).map(|(x, y)| x.cross(y).abs());
            turn.zip(flat).is_none_or(|(t, f)| t > 0.1 && f < 0.4 * t)
        });
        if !steep && !hidden && simple(&trail) { return Ok(seen); }
        // The runs between real corners: only there may the polygon have some.
        let n = run.len();
        let bent = |k: usize| -> Res<bool> { let (a, b) = (&run[(k + n - 1) % n], &run[k]); let (x, y) = (a.walk(a.own(1.0)).because(WHAT)?.1, b.walk(b.own(0.0)).because(WHAT)?.1); Ok(x.angle(y) > 0.25) };
        let first = (0..n).map(|k| Ok(bent(k)?.then_some(k))).collect::<Res<Vec<_>>>()?.into_iter().flatten().collect::<Vec<_>>();
        if first.len() < 3 { return Err(KernelError::failed("the opening is wound too far for one patch").hint("split it with a line or a surface first")); }
        let mut sides: Vec<Vec<usize>> = vec![];
        for i in 0..n { let k = (first[0] + i) % n; if first.contains(&k) { sides.push(vec![k]); } else if let Some(s) = sides.last_mut() { s.push(k); } }
        let long: Vec<f64> = sides.iter().map(|s| s.iter().map(|k| run[*k].len()).sum()).collect();
        // The circle in which chords of these lengths close up; none may be longer than all others together.
        let all: f64 = long.iter().sum();
        let long: Vec<f64> = long.iter().map(|l| l.min(0.4 * all)).collect();
        let most = long.iter().copied().fold(0.0, f64::max);
        let turn = |r: f64| long.iter().map(|l| 2.0 * (0.5 * l / r).min(1.0).asin()).sum::<f64>();
        let (mut a, mut b) = (0.5 * most, all);
        if turn(a) < std::f64::consts::TAU { a = 0.5 * most; b = a; }
        for _ in 0..80 { let m = 0.5 * (a + b); if turn(m) > std::f64::consts::TAU { a = m } else { b = m } }
        let (r, full) = (b, turn(b));
        let mut angle = 0.0f64;
        let mut out = vec![(Vec2::ZERO, Vec2::ZERO); n];
        for (s, l) in sides.iter().zip(&long) {
            let p = Vec2::new(angle.cos(), angle.sin()) * (r / size);
            angle += 2.0 * (0.5 * l / r).min(1.0).asin() * std::f64::consts::TAU / full;
            let q = Vec2::new(angle.cos(), angle.sin()) * (r / size);
            let all: f64 = s.iter().map(|k| run[*k].len()).sum();
            let mut x = 0.0;
            for k in s { let y = x + run[*k].len() / all; out[*k] = (p.lerp(q, x), p.lerp(q, y)); x = y; }
        }
        Ok(Self::Sides(out))
    }

    fn at(&self, run: &[Rim], k: usize, t: f64) -> Vec2 {
        match self {
            Self::Seen(f, size) => { let q = f.dir_to_local(run[k].c.d0(t) - f.origin()); Vec2::new(q.x, q.y) / *size }
            Self::Sides(s) => s[k].0.lerp(s[k].1, run[k].way(t) / run[k].len()),
        }
    }

    /// The direction of the walk there.
    fn along(&self, run: &[Rim], k: usize, t: f64) -> Option<Vec2> {
        match self {
            Self::Seen(f, _) => { let d = f.dir_to_local(run[k].walk(t)?.1); Vec2::new(d.x, d.y).normalized() }
            Self::Sides(s) => (s[k].1 - s[k].0).normalized(),
        }
    }
}

pub(crate) fn curve2(s: fit::Spline) -> Res<HCurve2d> { Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(s.poles.iter().map(|p| Pnt2d::new(p.x, p.y)).collect(), s.knots.at, s.knots.times, fit::DEGREE as i32, false).because(WHAT)?))) }

/// The face on a surface inside the run. `flat` lays edge by edge into it.
pub(crate) fn bounded(run: &[Rim], s: Option<(HSurface, Location)>, on: &Surface2<'_>, tol: f64) -> Res<Face> {
    let (s, l) = s.because(WHAT)?;
    let face = Builder.make_face_loc(Some(s.clone()), &l, 1e-7);
    let n = run.len();
    // Edges that nearly meet do so in the middle.
    let corners: Vec<Vertex> = (0..n).map(|k| {
        let (p, q) = (run[(k + n - 1) % n].at(1.0), run[k].at(0.0));
        let v = profile::vertex(p.lerp(q, 0.5));
        Builder.update_vertex_tol(&v, (0.6 * p.dist(q)).max(tol).max(1e-7)).because(WHAT)?;
        Ok(v)
    }).collect::<Res<_>>()?;
    let mut edges = vec![];
    for (k, r) in run.iter().enumerate() {
        let (v, w) = (&corners[k], &corners[(k + 1) % n]);
        let (v, w) = if r.rev { (w, v) } else { (v, w) };
        let c = r.c.standing().because(WHAT)?;
        let e = Builder.make_edge(Some(c), tol.max(1e-7));
        Builder.add(e.as_shape(), v.oriented(Orientation::Forward).as_shape()).because(WHAT)?;
        Builder.add(e.as_shape(), w.oriented(Orientation::Reversed).as_shape()).because(WHAT)?;
        if let Some(on) = on {
            Builder.update_edge_pcurve(&e, Some(on(k)?), Some(&s), &l, tol.max(1e-7)).because(WHAT)?;
        }
        Builder.range(&e, r.c.a, r.c.b, false).because(WHAT)?;
        edges.push(e.oriented(if r.rev { Orientation::Reversed } else { Orientation::Forward }));
    }
    Builder.add(face.as_shape(), profile::close(&edges)?.as_shape()).because(WHAT)?;
    Ok(face)
}
pub(crate) type Surface2<'a> = Option<&'a dyn Fn(usize) -> Res<HCurve2d>>;

/// The surface around a hole in it, going on over the hole.
fn healed(run: &[Rim]) -> Option<Face> {
    let first = run[0].side.as_ref()?;
    let surf = &first.skin.surf;
    let free = matches!(surf.kind, SurfKind::Other);
    if !run.iter().all(|r| r.side.as_ref().is_some_and(|s| Arc::ptr_eq(&s.skin, &first.skin) || !free && surf.same(&s.skin.surf))) { return None; }
    const N: usize = 64;
    // The places along the run, each near to the one before.
    let mut near = first.skin.uv_at(&first.edge, first.reversed, run[0].own(0.0))?;
    let mut trail: Vec<Vec<Vec2>> = vec![];
    for r in run {
        let s = r.side.as_ref()?;
        trail.push((0..=N).map(|i| { let t = r.own(i as f64 / N as f64); near = if free { s.skin.uv_at(&s.edge, s.reversed, t)? } else { place(surf, r.c.d0(t), near) }; Some(near) }).collect::<Option<_>>()?);
    }
    let line: Vec<Vec2> = trail.iter().flat_map(|t| t[..N].iter().copied()).collect();
    let size = (0..line.len()).map(|i| line[i].dist(line[0])).fold(0.0, f64::max);
    if (0..run.len()).any(|k| trail[k][N].dist(trail[(k + 1) % run.len()][0]) > 1e-5 * size) || !simple(&line) { return None; }
    let area: f64 = (0..line.len()).map(|i| (line[i] - line[0]).cross(line[(i + 1) % line.len()] - line[0])).sum();
    let mid = line[0];
    let own = surf.normal(mid.x, mid.y)?;
    let (_, a, b) = surf.d1(mid.x, mid.y);
    let look = first.skin.normal(mid.x, mid.y)?;
    // Walked against the clock, for one who looks at the front.
    if area * a.cross(b).dot(own) * own.dot(look) <= 0.0 { return None; }
    let on = |k: usize| -> Res<HCurve2d> {
        let r = &run[k];
        let s = r.side.as_ref().because(WHAT)?;
        let foot = |t: f64| -> Option<Vec3> {
            let x = (t - r.c.a) / (r.c.b - r.c.a);
            let i = (((if r.rev { 1.0 - x } else { x }) * N as f64).round() as usize).min(N);
            let p = if free { s.skin.uv_at(&s.edge, s.reversed, t)? } else { place(surf, r.c.d0(t), trail[k][i]) };
            Some(Vec3::new(p.x, p.y, 0.0))
        };
        curve2(fit::curve(&r.c.breaks(), CLOSE, foot, |t, x| foot(t).map_or(f64::INFINITY, |p| surf.d0(p.x, p.y).dist(surf.d0(x.x, x.y)))).because(WHAT)?)
    };
    let (s, l) = bt::surface(first.skin.face());
    let worst = run.iter().zip(&trail).flat_map(|(r, t)| t.iter().enumerate().map(|(i, p)| r.at(i as f64 / N as f64).dist(surf.d0(p.x, p.y)))).fold(0.0, f64::max);
    if worst > 1e-5 { return None; }
    let face = bounded(run, Some((s?, l)), &Some(&on), 1.5 * worst).ok()?;
    let look = first.skin.turned;
    Some(face.oriented(if look { Orientation::Reversed } else { Orientation::Forward }))
}

/// One patch. `full` says how far a smooth one bulges.
fn patch(cx: &Ctx, run: &[Rim], inner: &[Curve], full: f64) -> Res<Face> {
    let smooth = run.iter().all(|r| r.join > Join::Touch);
    let up = around(run).normalized().because("the edges enclose nothing")?;
    let pts: Vec<Vec3> = run.iter().flat_map(|r| (0..32).map(move |i| r.at(f64::from(i) / 32.0))).collect();
    let o = pts.iter().fold(Vec3::ZERO, |s, p| s + *p) / pts.len() as f64;
    let size = pts.iter().map(|p| p.dist(o)).fold(0.0, f64::max);
    let level = |t: f64, r: &Rim| r.beyond(t).is_none_or(|b| b.0.dot(up).abs() < 1e-6) && r.bends(t).is_none_or(|b| b.1[0].abs() * size < 1e-6);
    // Lines inside of it count only where they leave the surface that would be there without them.
    let extra: Vec<Vec3> = inner.iter().flat_map(|c| (0..=32).map(|i| c.d0(c.a + (c.b - c.a) * f64::from(i) / 32.0))).collect();
    if pts.iter().chain(&extra).all(|p| (*p - o).dot(up).abs() < 1e-7 * (1.0 + size)) && run.iter().all(|r| (0..=32).all(|i| level(r.own(f64::from(i) / 32.0), r))) {
        return profile_face(run, o, up);
    }
    if smooth && inner.is_empty() && let Some(f) = healed(run) { note("patch", &"the surface around it"); return Ok(f); }
    let chart = Chart::of(run, o, up, size)?;
    const N: usize = 96;
    let line: Vec<Vec2> = run.iter().enumerate().flat_map(|(k, r)| { let chart = &chart; (0..N).map(move |i| chart.at(run, k, r.own(i as f64 / N as f64))) }).collect();
    let (mut lo, mut hi) = line.iter().fold((line[0], line[0]), |(a, b), p| (a.min(*p), b.max(*p)));
    let room = (hi - lo) * 0.02;
    (lo, hi) = (lo - room, hi + room);
    let inside = |q: Vec2| encloses(&line, q);
    let n = run.len();
    // Two edges ask for different things in their corner where the faces beside them do not go over into each other.
    let torn: Vec<bool> = (0..n).map(|k| {
        let (a, b) = (&run[(k + n - 1) % n], &run[k]);
        let (s, t) = (a.own(1.0), b.own(0.0));
        let look = |r: &Rim, t: f64| r.beyond(t).map(|x| x.1);
        let way = |r: &Rim, t: f64| r.walk(t).map_or(Vec3::ZERO, |w| w.1);
        look(a, s).is_some_and(|n| n.dot(way(b, t)).abs() > 0.01) || look(b, t).is_some_and(|n| n.dot(way(a, s)).abs() > 0.01) || look(a, s).zip(look(b, t)).is_some_and(|(n, m)| n.cross(m).norm() > 0.01)
    }).collect();
    let long = (hi.x - lo.x).max(hi.y - lo.y);
    let even = |a: f64, b: f64| -> Vec<f64> { let n = ((10.0 * (b - a) / long).round() as usize).max(4); (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect() };
    let mut knots = [even(lo.x, hi.x), even(lo.y, hi.y)];
    let cell = |k: &[f64], x: f64| k[1..k.len() - 1].partition_point(|y| *y <= x);
    let mut best: Option<(f64, f64, Plate)> = None;
    let mut first: Option<Plate> = None;
    let (mut stuck, mut left) = (0, (0.0f64, 0.0f64));
    let mut feet: Vec<Vec<Vec2>> = vec![vec![]; inner.len()];
    for step in 0..STEPS {
        let mut pins = vec![];
        for (k, r) in run.iter().enumerate() {
            // Several pins in every cell that the edge goes through.
            let mut at: Vec<f64> = (0..=12).map(|i| f64::from(i) / 12.0).collect();
            let mut i = 0;
            while i + 1 < at.len() && at.len() < 4000 {
                let (p, q) = (chart.at(run, k, r.own(at[i])), chart.at(run, k, r.own(at[i + 1])));
                let wide = |k: &[f64], a: f64, b: f64| { let (i, j) = (cell(k, a.min(b)), cell(k, a.max(b))); (a - b).abs() > 0.3 * (i..=j).map(|i| k[i + 1] - k[i]).fold(f64::INFINITY, f64::min) };
                if wide(&knots[0], p.x, q.x) || wide(&knots[1], p.y, q.y) { let m = 0.5 * (at[i] + at[i + 1]); at.insert(i + 1, m); } else { i += 1; }
            }
            let m = at.len() - 1;
            for i in 0..=m {
                let s = at[i];
                let t = r.own(s);
                let len = r.c.d1(t).1.norm() * (r.c.b - r.c.a) / size * 0.5 * (at[(i + 1).min(m)] - at[i.max(1) - 1]);
                let at = chart.at(run, k, t);
                let (p, d) = r.walk(t).because(WHAT)?;
                let lean = r.beyond(t).and_then(|(to, look)| {
                    let a = chart.along(run, k, t)?;
                    let into = a.perp();
                    // Straight ahead in the plane of the chart, and what that is in space.
                    let ahead = match &chart { Chart::Seen(f, _) => f.dir_to_world(Vec3::new(into.x, into.y, 0.0)), Chart::Sides(_) => { let x = o - p; (x - d * x.dot(d)).normalized()? } };
                    let c = to.dot(ahead).max(-0.5);
                    let ease = |x: f64| { let x = (x / 0.15).min(1.0); x * x };
                    let firm = if torn[k] { ease(s) } else { 1.0 } * if torn[(k + 1) % n] { ease(1.0 - s) } else { 1.0 };
                    let wish = if n == 1 { 1.0 } else { ease(s) * ease(1.0 - s) };
                    Some(Lean { to: into, n: look, want: to * (2.0 * full / (1.0 + c)) + d * ahead.dot(d), firm, wish, bend: r.bends(t).map(|(x, k)| (x, k.map(|k| k * size))) })
                });
                pins.push(Pin { at, p: (p - o) / size, len, lean });
            }
        }
        // Lines inside: from above they lie where they are seen, else where the last patch comes nearest to them.
        if let Some(b) = best.as_ref().map(|b| &b.2).or(first.as_ref()) { for (c, at) in inner.iter().zip(&mut feet) {
            if at.is_empty() {
                let grid: Vec<(Vec2, Vec3)> = (0..=24).flat_map(|i| (0..=24).map(move |j| Vec2::new(f64::from(i) / 24.0, f64::from(j) / 24.0))).map(|q| Vec2::new(lo.x + (hi.x - lo.x) * q.x, lo.y + (hi.y - lo.y) * q.y)).filter(|q| inside(*q)).map(|q| (q, b.d1(q)[0])).collect();
                *at = (0..=PINS).map(|i| { let x = (c.d0(c.a + (c.b - c.a) * i as f64 / PINS as f64) - o) / size; grid.iter().min_by(|a, b| a.1.dist(x).total_cmp(&b.1.dist(x))).map_or(Vec2::ZERO, |g| g.0) }).collect();
            }
            for (i, q) in at.iter_mut().enumerate() {
                let x = c.d0(c.a + (c.b - c.a) * i as f64 / PINS as f64);
                *q = if let Chart::Seen(f, size) = &chart { let q = f.dir_to_local(x - f.origin()); Vec2::new(q.x, q.y) / *size } else { b.nearest((x - o) / size, *q, lo, hi) };
            }
        } }
        for (c, at) in inner.iter().zip(&feet) { for (i, q) in at.iter().enumerate() {
            let x = c.d0(c.a + (c.b - c.a) * i as f64 / PINS as f64);
            pins.push(Pin { at: *q, p: (x - o) / size, len: c.length() / size / PINS as f64, lean: None });
        } }
        let Some(p) = Plate::new(&pins, &inside, knots[0].clone(), knots[1].clone()) else { break };
        // The first one knows nothing of the lines inside.
        if step == 0 && !inner.is_empty() { first = Some(p); continue; }
        let (mut off, mut turned, mut jump) = (0.0f64, 0.0f64, 0.0f64);
        // Where it is off, as parts of what is allowed.
        let mut bad: Vec<(Vec2, f64)> = vec![];
        for (k, r) in run.iter().enumerate() {
            let m = (60.0 * r.len() / size).ceil().clamp(100.0, 1000.0) as usize;
            for i in 0..m {
                let s = (i as f64 + 0.37) / m as f64;
                // Closer together towards the corners.
                let s = s * s * (3.0 - 2.0 * s);
                let t = r.own(s);
                let q = chart.at(run, k, t);
                let [x, u, v] = p.d1(q);
                let d = (x * size + o).dist(r.c.d0(t));
                off = off.max(d);
                let (mut a, mut k2) = (0.0, 0.0);
                if let Some((_, look)) = r.beyond(t) && (!torn[k] || s > 0.2) && (!torn[(k + 1) % n] || s < 0.8) { a = u.cross(v).normalized().map_or(1.0, |n| if n.dot(look) < 0.0 { 1.0 } else { n.cross(look).norm() }); turned = turned.max(a);
                    if let Some(([out, _], [is, ..])) = r.bends(t) && let Some(k) = bends(&p.d2(q), look, out) {
                        let is = is * size;
                        k2 = (k - is).abs() / k.abs().max(is.abs()).max(0.05);
                        jump = jump.max(k2);
                    }
                }
                bad.push((q, (d / (FINE * size)).max(a / TURN).max(k2 / JUMP)));
            }
        }
        for (c, at) in inner.iter().zip(&feet) { for (i, w) in at.windows(2).enumerate() {
            let x = (c.d0(c.a + (c.b - c.a) * (i as f64 + 0.5) / PINS as f64) - o) / size;
            let q = p.nearest(x, w[0].lerp(w[1], 0.5), lo, hi);
            let d = p.d1(q)[0].dist(x) * size;
            off = off.max(d);
            bad.push((q, d / (FINE * size)));
        } }
        note("plate", &(step, p.ku.len(), p.kv.len(), off, turned, jump));
        let worst = bad.iter().map(|b| b.1).fold(0.0, f64::max);
        // Finer cells that hardly help will not help later either.
        stuck = if best.as_ref().is_none_or(|b| worst < 0.85 * b.0) { 0 } else { stuck + 1 };
        if best.as_ref().is_none_or(|b| worst < b.0) { best = Some((worst, off, p)); left = (turned, jump); }
        if stuck > 3 { break; }
        // Finer cells where it matters.
        let mut done = worst <= 1.0;
        for (k, x) in knots.iter_mut().zip([|q: Vec2| q.x, |q: Vec2| q.y]) {
            let mut split: Vec<usize> = bad.iter().filter(|b| b.1 > (0.3 * worst).max(1.0)).map(|b| cell(k, x(b.0))).collect();
            split.sort_unstable();
            split.dedup();
            if k.len() + split.len() > CELLS { done = true; continue; }
            for i in split.into_iter().rev() { let m = 0.5 * (k[i] + k[i + 1]); k.insert(i + 1, m); }
        }
        if done { break; }
    }
    let (_, off, p) = best.because(WHAT)?;
    if off > MOST.min(1e-4 * size).max(1e-6) { return Err(KernelError::failed("no smooth surface runs through all of these edges").hint("split the opening with a line or a surface, or patch it without smooth")); }
    if left.0 > 1e-3 || left.1 > 0.01 {
        cx.remark(if left.0 > 1e-3 { format!("the patch still leaves a face beside it at an angle of up to {}°", crate::fail::short(left.0.min(1.0).asin().to_degrees())) } else { format!("the bend of the patch still differs from that of a face beside it by up to {} %", crate::fail::short(100.0 * left.1)) }, "split the opening with a line or a surface, or ask for less at that edge");
    }
    // It must not fold over.
    const G: usize = 40;
    let look = |i: usize, j: usize| { let q = Vec2::new(lo.x + (hi.x - lo.x) * i as f64 / G as f64, lo.y + (hi.y - lo.y) * j as f64 / G as f64); inside(q).then(|| { let [_, u, v] = p.d1(q); (u.cross(v).normalized(), u.cross(v).norm()) }) };
    for i in 0..G { for j in 0..G {
        let Some((a, size)) = look(i, j) else { continue };
        for b in [look(i + 1, j), look(i, j + 1)].into_iter().flatten() {
            if size < 1e-4 || a.zip(b.0).is_none_or(|(a, b)| a.dot(b) < 0.0) { return Err(KernelError::failed("the patch would fold over").hint("split the opening with a line or a surface, or patch it without smooth")); }
        }
    } }
    let [tu, tv] = p.times();
    let poles: Vec<_> = p.poles.iter().map(|q| pnt(*q * size + o)).collect();
    let s = BSplineSurface::new(&poles, p.across, &p.ku, &p.kv, &tu, &tv, plate::DEGREE, plate::DEGREE, false, false).because(WHAT)?;
    let on = |k: usize| -> Res<HCurve2d> {
        let r = &run[k];
        let known = RefCell::new(std::collections::HashMap::new());
        let foot = |t: f64| { let q: Vec2 = *known.borrow_mut().entry(t.to_bits()).or_insert_with(|| chart.at(run, k, t)); Vec3::new(q.x, q.y, 0.0) };
        curve2(fit::curve(&r.c.breaks(), CLOSE / size.max(1.0), |t| Some(foot(t)), |t, x| foot(t).dist(x)).because(WHAT)?)
    };
    bounded(run, Some((Arc::new(Surface::BSpline(s)), Location::default())), &Some(&on), 3.0 * off)
}

fn profile_face(run: &[Rim], o: Vec3, up: Vec3) -> Res<Face> {
    let s = Surface::Plane(occt_geom::Plane::new(crate::geom::ax3(&Frame::from_z(o, up).because(WHAT)?)?));
    bounded(run, Some((Arc::new(s), Location::default())), &None, 1e-7)
}

/// Surfaces over closed runs of `edges` of bodies and of `lines`, a body for each run. A `smooth` one goes over into the faces beside
/// its edges without a kink; `full` says how far it bulges then, 1 being round.
pub fn over(cx: &Ctx, edges: &[(&Body, &[usize], Join)], lines: &[Path], inner: &[Path], full: f64) -> Res<Vec<Body>> {
    if !(full > 0.0) { return Err(KernelError::failed("the bulge has to be more than zero")); }
    guard(WHAT, || {
        let mut rims = vec![];
        for (b, edges, join) in edges {
            let mut skins: Vec<Option<Arc<Skin>>> = vec![None; b.parts.faces.len()];
            for e in *edges {
                let x = b.parts.edges.get(*e).because("internal error: no such edge")?;
                let c = Curve::of(&x.edge).because(WHAT)?;
                let mut side = None;
                if let [s] = &x.sides[..] {
                    let skin = match &skins[s.face] { Some(s) => s.clone(), None => { let k = Arc::new(Skin::of(&b.parts.faces[s.face])?); skins[s.face] = Some(k.clone()); k } };
                    side = Some(Beside { skin, edge: x.edge.clone(), reversed: s.reversed });
                } else if *join > Join::Touch { return Err(KernelError::failed(format!("two faces meet in the edge at {}, so it is not clear which one the patch should follow", say(c.d0(c.half())))).hint("choose open edges of a surface, or patch without smooth")); }
                let mut r = Rim::new(c, side);
                r.join = if r.side.is_some() { *join } else { Join::Touch };
                rims.push(r);
            }
        }
        for l in lines { rims.extend(crate::skin::curves(l)?.into_iter().map(|c| Rim::new(c, None))); }
        if rims.is_empty() { return Err(KernelError::failed("there is no open edge to fill")); }
        let within = inner.iter().map(crate::skin::curves).collect::<Res<Vec<_>>>()?.concat();
        let runs = runs(rims)?;
        if !within.is_empty() && runs.len() > 1 { return Err(KernelError::failed("it is not clear through which of the openings the lines inside run").hint("fill one opening at a time")); }
        let out = runs.into_iter().map(|run| {
            let mut run: Vec<Rim> = run.into_iter().map(Rim::measured).collect();
            // The patch looks the way the faces beside it do: they walk along the edge the other way.
            let back: i32 = run.iter().filter_map(|r| r.side.as_ref().map(|s| if r.rev == s.reversed { 1 } else { -1 })).sum();
            let up = around(&run);
            let down = [up.z, -up.y, up.x].into_iter().find(|x| x.abs() > 1e-6 * up.norm()).is_some_and(|x| x < 0.0);
            if back > 0 || back == 0 && down { turn_back(&mut run); }
            let f = patch(cx, &run, &within, full)?;
            let b = Body::made(compound([f.into_shape()])?, cx.feature);
            let bad = crate::ask::check(&b)?;
            if !bad.is_empty() || b.mass()?.area <= 0.0 { note("patch", &bad); return Err(KernelError::failed(WHAT)); }
            Ok(b)
        }).collect();
        out
    })
}
