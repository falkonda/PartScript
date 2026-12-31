//! Changes a surface beside one of its edges, so that it goes over into another surface there. The edge moves to where it has to be, the
//! direction and the bend follow, and all of it fades out towards the opposite edge, which stays as it is.
use crate::body::{Body, children, compound};
use crate::cross::bump;
use crate::fail::{Explain, Res, guard, note, short};
use crate::fit;
use crate::geom::Surf;
use crate::grow::{place, say};
use crate::measure::Skin;
use crate::patch::GAP;
use crate::rail::Track;
use crate::spline::Fast;
use kern_math::{Aabb3, Vec2, Vec3};
use kern_script::kernel::{Ctx, Join, KernelError, Line, Rail};
use occt_geom::geom2d::GeomCurve2d;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Orientation, Shape};
use rayon::prelude::*;

const WHAT: &str = "the surface cannot be matched to this edge";
const CLOSE: f64 = 1e-8;

/// One edge on the way around a face, in the parameters of its surface.
struct Pass { edge: Edge, uv: Box<dyn Fn(f64) -> Vec2 + Sync> }

/// The way around a face, with the face on the left.
fn around(s: &Skin) -> Res<Vec<Pass>> {
    let wires = children(s.face().as_shape());
    if wires.len() != 1 { return Err(KernelError::failed("the surface has holes").hint("take them away first with untrim")); }
    let mut left: Vec<Pass> = children(&wires[0]).into_iter().map(|e| {
        let back = e.orientation() == Orientation::Reversed;
        let e = Edge::from_shape_unchecked(e);
        let surf = s.surf.clone();
        let uv: Box<dyn Fn(f64) -> Vec2 + Sync> = if surf.is_plane() {
            let c = crate::geom::Curve::of(&e).because(WHAT)?;
            Box::new(move |t| place(&surf, c.d0(c.a + (c.b - c.a) * if back { 1.0 - t } else { t }), Vec2::ZERO))
        } else {
            let (c, a, b, _) = bt::curve_on_surface(&e, s.face());
            let c = c.because(WHAT)?;
            Box::new(move |t| c.d0(a + (b - a) * if back { 1.0 - t } else { t }).map_or(Vec2::new(f64::NAN, f64::NAN), |p| Vec2::new(p.x(), p.y())))
        };
        Ok(Pass { edge: e, uv })
    }).collect::<Res<_>>()?;
    let mut out = vec![left.remove(0)];
    while !left.is_empty() {
        let end = (out[out.len() - 1].uv)(1.0);
        let i = (0..left.len()).min_by(|a, b| (left[*a].uv)(0.0).dist(end).total_cmp(&(left[*b].uv)(0.0).dist(end))).unwrap_or(0);
        out.push(left.remove(i));
    }
    Ok(out)
}

/// Some passes one after the other, each with its part of the way.
struct Chain<'a> { of: Vec<(&'a Pass, f64)>, back: bool }

impl<'a> Chain<'a> {
    fn new(p: Vec<&'a Pass>, surf: &Surf, back: bool) -> Self {
        let long: Vec<f64> = p.iter().map(|p| (0..32).map(|i| { let q = |i: i32| { let x = (p.uv)(f64::from(i) / 32.0); surf.d0(x.x, x.y) }; q(i).dist(q(i + 1)) }).sum::<f64>().max(1e-12)).collect();
        let all: f64 = long.iter().sum();
        let mut x = 0.0;
        let of = p.into_iter().zip(long).map(|(p, l)| { x += l / all; (p, x) }).collect();
        Self { of, back }
    }
    fn uv(&self, t: f64) -> Vec2 {
        let t = if self.back { 1.0 - t } else { t };
        let i = self.of[..self.of.len() - 1].partition_point(|x| x.1 <= t);
        let a = if i == 0 { 0.0 } else { self.of[i - 1].1 };
        let b = if i + 1 == self.of.len() { 1.0 } else { self.of[i].1 };
        (self.of[i].0.uv)(((t - a) / (b - a)).clamp(0.0, 1.0))
    }
    fn joints(&self) -> impl Iterator<Item = f64> + '_ { self.of[..self.of.len() - 1].iter().map(|x| if self.back { 1.0 - x.1 } else { x.1 }) }
    /// The first and second derivatives at the start, which count for all curves across alike.
    fn start(&self) -> [Vec2; 2] {
        let h = 1e-3;
        let p: Vec<Vec2> = (0..6).map(|i| self.uv(h * f64::from(i))).collect();
        let sum = |w: [f64; 6], k: f64| w.iter().zip(&p).fold(Vec2::ZERO, |s, (w, q)| s + (*q - p[0]) * *w) / k;
        [sum([-25.0, 48.0, -36.0, 16.0, -3.0, 0.0], 12.0 * h), sum([45.0, -154.0, 214.0, -156.0, 61.0, -10.0], 12.0 * h * h)]
    }
}

/// The place on a line that is nearest to `p`: the part of its walk, and how much `p` lies beyond its ends.
fn foot(t: &Track, grid: &[Vec3], p: Vec3) -> (f64, f64) {
    let n = grid.len() - 1;
    let i = (0..=n).min_by(|a, b| grid[*a].dist(p).total_cmp(&grid[*b].dist(p))).unwrap_or(0);
    let mut s = i as f64 / n as f64;
    let mut miss = 0.0;
    for _ in 0..40 {
        let a = t.at(s, 0.5);
        let d = p - a.p;
        let step = d.dot(a.t) / (t.len() * (1.0 - a.k.dot(d)).max(0.2));
        let next = if t.ring { s + step } else { (s + step).clamp(0.0, 1.0) };
        miss = d.dot(a.t).abs();
        let far = (next - s).abs();
        s = next;
        if far < 1e-15 { break; }
    }
    (s, if t.ring { 0.0 } else { miss })
}

/// The surface of the face at `edges` becomes one that meets `to` there as it asks. `reach` is the part of the surface, seen from the edge,
/// that changes.
pub fn onto(cx: &Ctx, b: &Body, edges: &[usize], to: &Rail<'_, Body>, reach: f64) -> Res<Body> {
    if !b.sheet { return Err(KernelError::failed("only a surface can be matched").hint("take the face of a solid with .surface() first")); }
    if !(reach > 0.01 && reach <= 1.0) { return Err(KernelError::failed("the reach has to be a part of the surface, from 0.01 to 1")); }
    guard(WHAT, || matched(cx, b, edges, to, reach))
}

fn matched(cx: &Ctx, b: &Body, edges: &[usize], to: &Rail<'_, Body>, reach: f64) -> Res<Body> {
    if edges.is_empty() { return Err(KernelError::failed("no edge is left")); }
    let real = edges.iter().map(|e| b.parts.edges.get(*e).because("internal error: no such edge")).collect::<Res<Vec<_>>>()?;
    let face = real[0].sides[0].face;
    if let Some(e) = real.iter().find(|e| e.sides.len() != 1) { let c = crate::geom::Curve::of(&e.edge).because(WHAT)?; return Err(KernelError::failed(format!("the edge at {} is not open, two faces meet there", say(c.d0(c.half())))).hint("choose open edges of the surface")); }
    if real.iter().any(|e| e.sides[0].face != face) { return Err(KernelError::failed("the edges belong to several faces").hint("match one face at a time")); }
    let skin = Skin::of(&b.parts.faces[face])?;
    let surf = &skin.surf;
    let ways = around(&skin)?;
    let n = ways.len();
    let mine: Vec<bool> = ways.iter().map(|p| real.iter().any(|e| e.edge.is_same(&p.edge))).collect();
    let count = mine.iter().filter(|m| **m).count();
    let sides = || KernelError::failed("the surface has no four sides").hint("match works from one side of a surface to the opposite one; blend or patch makes a new one of any form");
    let first = (0..n).find(|i| mine[*i] && !mine[(i + n - 1) % n]).ok_or_else(sides)?;
    if count != real.len() || (0..count).any(|i| !mine[(first + i) % n]) { return Err(KernelError::failed("the edges are not in one row").hint("choose edges that go on into each other")); }
    let rest: Vec<&Pass> = (count..n).map(|i| &ways[(first + i) % n]).collect();
    if rest.len() < 3 { return Err(sides()); }
    // The two sharpest corners in between part the sides from the opposite edge.
    let bent = |i: usize| { let (p, q) = (rest[i - 1], rest[i]); let e = 1e-4; let at = |x: Vec2| surf.d0(x.x, x.y); let o = at((q.uv)(0.0)); let (x, y) = (o - at((p.uv)(1.0 - e)), at((q.uv)(e)) - o); if x.norm() < 1e-12 || y.norm() < 1e-12 { 4.0 } else { x.angle(y) } };
    let mut order: Vec<usize> = (1..rest.len()).collect();
    order.sort_by(|x, y| bent(*y).total_cmp(&bent(*x)));
    let (p, q) = (order[0].min(order[1]), order[0].max(order[1]));
    let near = Chain::new((0..count).map(|i| &ways[(first + i) % n]).collect(), surf, false);
    let right = Chain::new(rest[..p].to_vec(), surf, false);
    let far = Chain::new(rest[p..q].to_vec(), surf, true);
    let left = Chain::new(rest[q..].to_vec(), surf, true);
    let ring = { let (x, y) = (near.uv(0.0), near.uv(1.0)); surf.d0(x.x, x.y).dist(surf.d0(y.x, y.y)) < 1e-6 && rest[..p].len() == 1 && rest[q..].len() == 1 && rest[0].edge.is_same(&rest[rest.len() - 1].edge) };

    // The face as a square: along our edge, and away from it.
    let c = [near.uv(0.0), near.uv(1.0), far.uv(0.0), far.uv(1.0)];
    let uv = |s: f64, t: f64| near.uv(s) * (1.0 - t) + far.uv(s) * t + left.uv(t) * (1.0 - s) + right.uv(t) * s - (c[0] * ((1.0 - s) * (1.0 - t)) + c[1] * (s * (1.0 - t)) + c[2] * ((1.0 - s) * t) + c[3] * (s * t));
    let folds = (0..20).any(|i| (0..20).any(|j| { let (s, t, h) = ((f64::from(i) + 0.5) / 20.0, (f64::from(j) + 0.5) / 20.0, 1e-4); (uv(s + h, t) - uv(s - h, t)).cross(uv(s, t + h) - uv(s, t - h)) <= 0.0 }));
    if folds { return Err(KernelError::failed("the outline of the surface is too bent to match it").hint("untrim it first, or use blend for a new surface")); }

    let mut goal = Track::new(to)?;
    let at = |s: f64| { let q = near.uv(s); surf.d0(q.x, q.y) };
    let size = b.reach().size().norm().max(goal.len());
    if goal.ring != ring { return Err(KernelError::failed("one of the edges is closed and the other is not")); }
    if ring {
        let quarter = |t: &Track| (1..4).map(|i| t.d0(f64::from(i) / 4.0).dist(at(f64::from(i) / 4.0))).sum::<f64>();
        for k in 0..2 {
            let grid: Vec<Vec3> = (0..=256).map(|i| goal.d0(f64::from(i) / 256.0)).collect();
            let s = foot(&goal, &grid, at(0.0)).0;
            goal.begin(goal.start() + s);
            let here = quarter(&goal);
            if k == 0 { goal.turn(); let grid: Vec<Vec3> = (0..=256).map(|i| goal.d0(f64::from(i) / 256.0)).collect(); let s = foot(&goal, &grid, at(0.0)).0; goal.begin(goal.start() + s); if quarter(&goal) <= here { break; } goal.turn(); }
        }
    } else if at(0.0).dist(goal.d0(1.0)) + at(1.0).dist(goal.d0(0.0)) < at(0.0).dist(goal.d0(0.0)) + at(1.0).dist(goal.d0(1.0)) { goal.turn(); }
    let inner = |s: f64| { let q = uv(s, 0.3); surf.d0(q.x, q.y) };
    goal.choose(inner);
    if goal.join != Join::Touch && !goal.sided() { return Err(KernelError::failed(format!("there is no face beside the edge at {}", say(goal.d0(0.5))))); }
    let grid: Vec<Vec3> = (0..=256).map(|i| goal.d0(f64::from(i) / 256.0)).collect();
    // Each place goes to the nearest one, if all of them have one; else the whole edge goes to the whole other one.
    let tried: Vec<(f64, f64)> = (0..=64).map(|i| foot(&goal, &grid, at(f64::from(i) / 64.0))).collect();
    let nearest = !ring && tried.iter().all(|f| f.1 < 1e-6 * size) && tried.windows(2).all(|w| w[1].0 - w[0].0 > 0.2 / 64.0 * (tried[64].0 - tried[0].0)) && tried[64].0 - tried[0].0 > 0.01;
    // Our own edge by its length.
    let own = Track::new(&Rail { line: Line::Edges(b, edges), join: Join::Touch, full: 1.0 })?;
    let mut own = own;
    if !ring && own.d0(0.0).dist(at(0.0)) > own.d0(1.0).dist(at(0.0)) { own.turn(); }
    let mine: Vec<Vec3> = (0..=256).map(|i| own.d0(f64::from(i) / 256.0)).collect();
    let map = |s: f64| if nearest { foot(&goal, &grid, at(s)).0 } else if ring { s } else { foot(&own, &mine, at(s)).0 };
    note("match", &(nearest, ring, tried[0].0, tried[64].0));

    let ([l1, l2], [r1, r2]) = (left.start(), right.start());
    let r = reach;
    // What is added at the edge: a place, a direction and a bend.
    let ask = |s: f64| -> Option<[Vec3; 3]> {
        let q = near.uv(s);
        let [p, su, sv, uu, uw, vv] = surf.bent(q.x, q.y);
        let g = goal.at(map(s), map(0.5));
        let mut out = [g.p - p, Vec3::ZERO, Vec3::ZERO];
        if goal.join == Join::Touch { return Some(out); }
        let e = g.beside?;
        let q1 = far.uv(s) - near.uv(s) + l1 * (1.0 - s) + r1 * s - (c[2] * (1.0 - s) + c[3] * s - c[0] * (1.0 - s) - c[1] * s);
        let q2 = l2 * (1.0 - s) + r2 * s;
        let d = su * q1.x + sv * q1.y;
        let dd = uu * (q1.x * q1.x) + uw * (2.0 * q1.x * q1.y) + vv * (q1.y * q1.y) + su * q2.x + sv * q2.y;
        // As fast as before, as far to the side as before, and out of the face there.
        let side = d.dot(g.t);
        let new = e.out * (goal.full * (d.norm2() - side * side).max(1e-6 * d.norm2()).sqrt()) + g.t * side;
        out[1] = new - d;
        if goal.join == Join::Curved { out[2] = e.n * (e.bends(new) - e.n.dot(dd)); }
        Some(out)
    };
    let own_at = |s: f64, t: f64| { let q = uv(s, t); surf.d0(q.x, q.y) };
    let fine = CLOSE.max(1e-10 * size);
    let f = |us: &[f64], vs: &[f64]| -> Option<Vec<Vec3>> {
        let v = us.par_iter().map(|s| {
            let a = ask(*s)?;
            Some(vs.iter().map(|t| { let x = t / r; own_at(*s, *t) + a[0] * bump(x, 0) + a[1] * (r * bump(x, 1)) + a[2] * (r * r * bump(x, 2)) }).collect::<Vec<_>>())
        }).collect::<Option<Vec<_>>>()?.concat();
        v.iter().all(|p| p.is_finite()).then_some(v)
    };
    let mut bs: Vec<f64> = [0.0, 1.0].into_iter().chain(near.joints()).chain(far.joints()).collect();
    bs.extend(goal.joints().iter().map(|j| j.0).chain(goal.breaks()).filter_map(|x| { // the part of our edge for a part of the other one
        let (mut a, mut b) = (0.0, 1.0);
        if !(map(0.0) < x && x < map(1.0)) || ring && !(1e-6..1.0 - 1e-6).contains(&x) { return None; }
        for _ in 0..50 { let m = 0.5 * (a + b); if map(m) < x { a = m } else { b = m } }
        Some(0.5 * (a + b))
    }));
    let mut bt: Vec<f64> = [0.0, 1.0].into_iter().chain(left.joints()).chain(right.joints()).chain((r < 1.0).then_some(r)).collect();
    if ring { bs.retain(|s| (s - 0.5).abs() > 1e-5); bs.push(0.5); }
    for v in [&mut bs, &mut bt] { v.sort_by(f64::total_cmp); v.dedup_by(|a, b| (*a - *b).abs() < 1e-6); }

    // The other faces keep their edges, or nothing is changed.
    for (sides, s) in [(&left, 0.0), (&right, 1.0)] {
        for (p, _) in &sides.of {
            if ring || !b.parts.edges.iter().any(|e| e.sides.len() > 1 && e.edge.is_same(&p.edge)) { continue; }
            let a = ask(s).because(WHAT)?;
            let off = (0..=32).map(|i| { let x = f64::from(i) / 32.0 / r; (a[0] * bump(x, 0) + a[1] * (r * bump(x, 1)) + a[2] * (r * r * bump(x, 2))).norm() }).fold(0.0, f64::max);
            if off > GAP { return Err(KernelError::failed(format!("the surface would tear off the face beside it by {} mm near {}", short(off), say(own_at(s, 0.0)))).hint("match before the surfaces are sewn, or match that face too")); }
        }
    }

    let mut made = vec![];
    for w in if ring { vec![[0.0, 0.5], [0.5, 1.0]] } else { vec![[0.0, 1.0]] } {
        let part: Vec<f64> = bs.iter().copied().filter(|s| *s >= w[0] && *s <= w[1]).collect();
        let sheet = fit::surface(&part, &bt, fine, f).because(WHAT)?;
        note("matched", &(sheet.u.at.len(), sheet.v.at.len()));
        let s = crate::net::spline(&sheet)?;
        let fast = Fast::of(&s, crate::geom::at).because(WHAT)?;
        made.push(crate::net::framed(s, &fast, &sheet, w)?.oriented(b.parts.faces[face].as_shape().orientation()));
    }
    let mut parts: Vec<Shape> = b.parts.faces.iter().enumerate().filter(|(i, _)| *i != face).map(|(_, f)| f.as_shape().clone()).collect();
    let alone = parts.is_empty() && made.len() == 1;
    let new: Vec<Body> = made.into_iter().map(|f| Ok(Body::made(compound([f.into_shape()])?, cx.feature))).collect::<Res<_>>()?;
    let out = if alone { new.into_iter().next().because(WHAT)? } else {
        let others = if parts.is_empty() { None } else { Some(Body::made(compound(parts.drain(..))?, cx.feature)) };
        let all: Vec<&Body> = new.iter().chain(&others).collect();
        let mut v = crate::skin::sew(cx, &all, if others.is_some() { GAP } else { 1e-4 })?;
        if v.len() != 1 { return Err(KernelError::failed("the surface would tear off the faces beside it").hint("match before the surfaces are sewn")); }
        v.remove(0)
    };
    let bad = crate::ask::check(&out)?;
    if !bad.is_empty() || out.mass()?.area <= 0.0 { note("match", &bad); return Err(KernelError::failed("the surface would run into itself").hint("move it nearer to the other edge first")); }
    Ok(out)
}

/// Takes the outline of a surface away, so that it is as large as it was made. With `edges` only the holes they belong to are closed; an
/// edge of the outline itself stands for all of it.
pub fn untrim(cx: &Ctx, b: &Body, edges: Option<&[usize]>) -> Res<Body> {
    const WHAT: &str = "the surface cannot get its own outline back";
    if !b.sheet { return Err(KernelError::failed("only a surface can be untrimmed").hint("take the face of a solid with .surface() first")); }
    guard(WHAT, || {
        let chosen = |f: usize, w: usize| edges.is_none_or(|e| e.iter().any(|e| b.parts.edges[*e].sides.iter().any(|s| s.face == f && s.wire == w)));
        let mut did = false;
        let faces = b.parts.faces.iter().enumerate().map(|(i, f)| {
            let plain = f.oriented(Orientation::Forward);
            let wires = children(plain.as_shape());
            let outer = outermost(b, i, &wires)?;
            // An edge that another face shares stays.
            let shared = |w: usize| b.parts.edges.iter().any(|e| e.sides.len() > 1 && e.sides.iter().any(|s| s.face == i && s.wire == w));
            let gone: Vec<bool> = (0..wires.len()).map(|w| chosen(i, w)).collect();
            if let Some(w) = (0..wires.len()).find(|w| gone[*w] && shared(*w) && edges.is_some()) { let e = b.parts.edges.iter().find(|e| e.sides.iter().any(|s| s.face == i && s.wire == w)).and_then(|e| crate::geom::Curve::of(&e.edge)); return Err(KernelError::failed(format!("another face ends at this outline, at {}", e.map_or_else(String::new, |c| say(c.d0(c.half()))))).hint("untrim the surface before it is sewn")); }
            let gone: Vec<bool> = gone.iter().enumerate().map(|(w, g)| *g && !shared(w)).collect();
            if !gone.contains(&true) { return Ok(f.as_shape().clone()); }
            did = true;
            let (s, l) = bt::surface(&plain);
            let s = s.because(WHAT)?;
            let new = if gone[outer] {
                let room = Body::made(compound([f.as_shape().clone()])?, 0).bounds()?;
                let e = 1e-9 * (1.0 + room.size().norm());
                crate::heal::wide(&plain, &Aabb3::from_points([room.min - Vec3::new(e, e, e), room.max + Vec3::new(e, e, e)])).because(WHAT)?
            } else { Builder.make_face_loc(Some(s), &l, 1e-7) };
            for (w, wire) in wires.iter().enumerate() { if !gone[w] && (w != outer || !gone[outer]) { Builder.add(new.as_shape(), wire).because(WHAT)?; } }
            Ok(new.oriented(f.as_shape().orientation()).into_shape())
        }).collect::<Res<Vec<_>>>()?;
        if !did { return Err(KernelError::failed("there is no outline that could go").hint("other faces end at all of its edges; untrim a surface before it is sewn")); }
        let out = Body::made(compound(faces)?, cx.feature);
        let bad = crate::ask::check(&out)?;
        if !bad.is_empty() { note("untrim", &bad); return Err(KernelError::failed(WHAT)); }
        if (out.mass()?.area - b.mass()?.area).abs() < 1e-9 * b.mass()?.area { cx.remark("the surface has its own outline already, nothing changed", "leave untrim out"); }
        Ok(out)
    })
}

/// The wire that goes around all others.
fn outermost(b: &Body, face: usize, wires: &[Shape]) -> Res<usize> {
    if wires.len() == 1 { return Ok(0); }
    let far = |w: usize| b.parts.edges.iter().filter(move |e| e.sides.iter().any(|s| s.face == face && s.wire == w)).filter_map(|e| crate::geom::Curve::of(&e.edge)).flat_map(|c| (0..=16).map(move |i| c.d0(c.a + (c.b - c.a) * f64::from(i) / 16.0)));
    (0..wires.len()).max_by(|x, y| { let s = |w: usize| Aabb3::from_points(far(w)).size().norm(); s(*x).total_cmp(&s(*y)) }).because("a face has no outline")
}
