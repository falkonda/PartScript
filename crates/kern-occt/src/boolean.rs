//! Joining, cutting and intersecting, with the origin of every face and edge.
use crate::body::{Body, Parts, Tags, all, children, compound};
use crate::fail::{self, Explain, Res, guard, note, short, stoppable};
use crate::geom::{Curve, Surf, ax3};
use crate::merge::merge;
use crate::near::near;
use crate::score::KEPT;
use crate::miss::{HINT, miss, slip};
use kern_math::{Aabb3, Frame, Vec3};
use kern_script::kernel::{BoolOp, Ctx, ErrorKind, KernelError};
use occt_bop::bopalgo::Operation;
use occt_bop::{BooleanOperation, BopAlertKind, ShapeKey};
use occt_topo::{Builder, Edge, Face, Orientation, Shape, ShapeEnum};
use rayon::prelude::*;
use std::collections::HashMap;

/// For faces or edges of a result: the operands they came from and their features.
#[derive(Default)]
struct From<'a> { map: HashMap<ShapeKey, Vec<(usize, &'a Tags)>> }

impl<'a> From<'a> {
    fn add(&mut self, s: &Shape, who: usize, tags: &'a Tags) { self.map.entry(ShapeKey(s.clone())).or_default().push((who, tags)); }
    fn get(&self, s: &Shape) -> Option<&Vec<(usize, &'a Tags)>> { self.map.get(&ShapeKey(s.clone())) }
}

pub fn joined<'a>(v: impl IntoIterator<Item = &'a Tags>) -> Tags {
    let mut out: Tags = smallvec![];
    for t in v { for f in t { if !out.contains(f) { out.push(*f); } } }
    out
}

/// Faces and edges that the history does not mention, but that lie where an old one was.
fn recognise<'a>(parts: &Parts, from: &[&'a Body], faces: &mut From<'a>, edges: &mut From<'a>) {
    let lost: Vec<&Face> = parts.faces.iter().filter(|f| faces.get(f.as_shape()).is_none()).collect();
    if !lost.is_empty() {
        let turned = |f: &Face| f.as_shape().orientation() == Orientation::Reversed;
        let old: Vec<(usize, &'a Tags, Surf, bool, Aabb3)> = from.iter().enumerate().flat_map(|(who, b)| {
            let b: &'a Body = b;
            b.parts.faces.iter().zip(&b.face_tags).filter_map(move |(f, t)| { let s = Surf::of(f).ok()?; let x = around(f.as_shape()); Some((who, t, s, turned(f), x)) })
        }).collect();
        for f in lost {
            let (Ok(s), x) = (Surf::of(f), around(f.as_shape())) else { continue };
            let best = old.iter().filter(|o| o.2.same(&s) && s.faces_like(&o.2, turned(f) != o.3)).map(|o| (shared(&x, &o.4), o)).filter(|b| b.0 >= 0.0).max_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, o)) = best { faces.add(f.as_shape(), o.0, o.1); }
        }
    }
    let lost: Vec<&Edge> = parts.edges.iter().map(|e| &e.edge).filter(|e| edges.get(e.as_shape()).is_none()).collect();
    if lost.is_empty() { return; }
    let old: Vec<(usize, &'a Tags, Curve, Aabb3)> = from.iter().enumerate().flat_map(|(who, b)| {
        let b: &'a Body = b;
        b.parts.edges.iter().zip(&b.edge_tags).filter_map(move |(e, t)| { let c = Curve::of(&e.edge)?; let x = c.bounds(); Some((who, t, c, x)) })
    }).collect();
    for e in lost {
        let Some(c) = Curve::of(e) else { continue };
        let x = c.bounds();
        let best = old.iter().filter(|o| x.intersects(&o.3.inflate(1e-6)) && c.same(&o.2)).max_by(|a, b| shared(&x, &a.3).total_cmp(&shared(&x, &b.3)));
        if let Some(o) = best && shared(&x, &o.3) > 1e-6 { edges.add(e.as_shape(), o.0, o.1); }
    }
}

/// Box around the edges of a face.
fn around(f: &Shape) -> Aabb3 { all(f, ShapeEnum::Edge).into_iter().filter_map(|e| Curve::of(&Edge::from_shape_unchecked(e))).fold(Aabb3::EMPTY, |b, c| b.union(c.bounds())) }

/// Longest diagonal that two boxes have in common, or -1.
fn shared(a: &Aabb3, b: &Aabb3) -> f64 {
    let b = b.inflate(1e-6);
    if !a.intersects(&b) { return -1.0; }
    (a.max.min(b.max) - a.min.max(b.min)).norm()
}

/// What an operation says about the fate of its inputs.
pub trait History {
    /// Empty if it is unchanged or gone.
    fn modified(&mut self, s: &Shape) -> Vec<Shape>;
    fn deleted(&mut self, s: &Shape) -> bool;
}

impl History for BooleanOperation {
    fn modified(&mut self, s: &Shape) -> Vec<Shape> { BooleanOperation::modified(self, s).to_vec() }
    fn deleted(&mut self, s: &Shape) -> bool { self.is_deleted(s) }
}

/// Names the parts of `shape`, a result made from `from`. New parts belong to `feature`, and
/// so do edges where faces of different operands meet.
pub fn trace(shape: Shape, from: &[&Body], h: &mut dyn History, feature: u32) -> Body {
    let (mut faces, mut edges) = (From::default(), From::default());
    for (who, b) in from.iter().enumerate() {
        let list = b.parts.faces.iter().map(|f| f.as_shape()).zip(&b.face_tags).map(|x| (true, x)).chain(b.parts.edges.iter().map(|e| e.edge.as_shape()).zip(&b.edge_tags).map(|x| (false, x)));
        for (is_face, (s, tags)) in list {
            let m = h.modified(s);
            let to = if is_face { &mut faces } else { &mut edges };
            if !m.is_empty() { m.iter().for_each(|m| to.add(m, who, tags)); } else if !h.deleted(s) { to.add(s, who, tags); }
        }
    }
    let parts = Parts::of(&shape);
    recognise(&parts, from, &mut faces, &mut edges);
    let own: Tags = smallvec![feature];
    let who: Vec<Vec<usize>> = parts.faces.iter().map(|f| faces.get(f.as_shape()).map(|v| v.iter().map(|x| x.0).collect()).unwrap_or_default()).collect();
    let face_tags = parts.faces.iter().map(|f| faces.get(f.as_shape()).map_or_else(|| own.clone(), |v| joined(v.iter().map(|x| x.1)))).collect();
    let edge_tags = parts.edges.iter().map(|e| {
        let apart = matches!(&e.sides[..], [a, b] if !who[a.face].is_empty() && !who[b.face].is_empty() && who[a.face].iter().all(|w| !who[b.face].contains(w)));
        match edges.get(e.edge.as_shape()) {
            Some(v) if !apart => joined(v.iter().map(|x| x.1)),
            // a line that both of them bring along stays
            Some(v) if v.iter().all(|x| x.1.contains(&KEPT)) => smallvec![feature, KEPT],
            _ => own.clone(),
        }
    }).collect();
    Body::new(shape, parts, face_tags, edge_tags)
}

/// Where an edge of one body runs across a flat face of the other, and the face beside it is swallowed, the port leaves
/// the edge behind in the middle of the face. It bounds nothing, so it goes. The faces are new ones, no operand has them.
pub fn swept(shape: &Shape) -> Res<()> {
    for f in all(shape, ShapeEnum::Face) {
        let f = f.oriented(Orientation::Forward);
        let stray: Vec<Shape> = children(&f).into_iter().filter(|w| { let e = children(w); !e.is_empty() && e.iter().all(|e| e.orientation() == Orientation::Internal) }).collect();
        if stray.is_empty() { continue; }
        f.set_free(true);
        for w in &stray { Builder.remove(&f, w).because("the edges inside a face cannot be taken away")?; }
        f.set_free(false);
    }
    Ok(())
}

/// It may stand on another thread than the one that asked for it, so it looks for itself whether it is still wanted.
fn run(cx: &Ctx, op: Operation, a: &[&Body], b: &[&Body]) -> Res<Vec<Body>> {
    stoppable(cx, || run_all(cx, op, a, b, true).or_else(|e| {
        // With free-form faces it can work the other way round, where the order says nothing anyway.
        let free = |l: &[&Body]| l.iter().any(|b| !b.parts.faces.iter().all(crate::measure::elementary));
        if e.kind != ErrorKind::Failed || matches!(op, Operation::Cut) || a.len() != 1 || b.len() != 1 || !(free(a) || free(b)) { return Err(e); }
        run_all(cx, op, b, a, true).map_err(|n| if n.kind == ErrorKind::Cancelled { n } else { e })
    }))
}

pub fn run_all(cx: &Ctx, op: Operation, a: &[&Body], b: &[&Body], alone: bool) -> Res<Vec<Body>> {
    if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
    let (name, what) = match op { Operation::Fuse => ("join", "the bodies cannot be joined"), Operation::Cut => ("cut", "the cut failed"), _ => ("intersection", "the intersection failed") };
    let shapes = |v: &[&Body]| v.iter().map(|b| b.shape.clone()).collect::<Vec<_>>();
    let from: Vec<&Body> = a.iter().chain(b).copied().collect();
    // On a large body only the faces near the tools. The outcome is held against the same limits.
    if alone && let [big] = a {
        let air = 1.5 * from.iter().map(|b| coarse(b)).fold(3e-7, f64::max);
        match guard(what, || near(cx, op, big, b)) {
            Ok(Some(r)) if coarse(&r) <= air && !flawed(&r) => match possible(op, a, b, std::slice::from_ref(&r), 0.0).and_then(|()| proven(op, a, b, std::slice::from_ref(&r), false)) { Ok(()) => return Ok(vec![r]), Err(e) => note("only near faces", &e) },
            Ok(_) => {}
            Err(e) if e.kind == ErrorKind::Cancelled => return Err(e),
            Err(e) => note("only near faces", &e.message),
        }
    }
    guard(what, || {
        let mut o = BooleanOperation::with_multi(shapes(a), shapes(b), op);
        o.set_non_destructive(true);
        o.build();
        if !o.is_done() || o.has_errors() { note(name, o.report()); return Err(KernelError::failed(what)); }
        let result = o.shape().clone();
        swept(&result)?;
        let sheet = a.iter().any(|b| b.sheet);
        let mut out = vec![];
        for s in if sheet { sheets(all(&result, ShapeEnum::Face))? } else { all(&result, ShapeEnum::Solid) } {
            let r = trace(s, &from, &mut o, cx.feature);
            if !sheet && r.parts.open_edges() > 0 { note(name, &"the result has open edges"); return Err(KernelError::failed(what)); }
            out.push(merge(r));
        }
        // Where faces nearly coincide the port joins them all the same, and gives the edges
        // between them the tolerance this takes. Such a body is sound, but there is a hair of air or
        // of doubled material between its parts.
        let gap = out.iter().map(coarse).fold(0.0, f64::max);
        let new = gap > 5e-7 && gap > 1.5 * from.iter().map(|b| coarse(b)).fold(0.0, f64::max);
        let exact = possible(op, a, b, &out, 0.0);
        if let Err(e) = &exact {
            note(name, &(e, gap));
            if !new || possible(op, a, b, &out, gap).is_err() || !out.iter().all(|b| crate::ask::check(b).is_ok_and(|v| v.is_empty())) { return Err(KernelError::failed(what)); }
        }
        if let Err(e) = proven(op, a, b, &out, o.report().has_warning(BopAlertKind::IntersectionOfPairOfShapesFailed)) { note(name, &e); return Err(KernelError::failed(what)); }
        match if new { miss(&from) } else { None } {
            Some(d) => cx.remark(format!("faces miss each other by {d}, so the result is slightly off"), HINT),
            None if exact.is_err() => cx.remark(format!("faces nearly touch, so the edges between them are off by up to {} mm", short(gap.max(1e-4))), HINT),
            None => {}
        }
        if !sheet && out.iter().any(flawed) && !from.iter().any(|b| flawed(b)) { cx.remark("the solid has a flaw where faces only just touch, and other programs may not take it", "let the bodies overlap a little more, or a little less"); }
        Ok(out)
    }).map_err(|e| match miss_of(&e, &from) { Some(d) => KernelError::failed(format!("{}: faces miss each other by {d}", e.message)).hint(HINT), None => e })
}

/// Whether a solid with free-form faces has a flaw that its volume does not tell. Others had none in all tests, and the look at a plate with
/// a thousand holes takes longer than to drill them.
fn flawed(b: &Body) -> bool { !b.parts.faces.iter().all(crate::measure::elementary) && !crate::ask::check(b).is_ok_and(|v| v.is_empty()) }

/// Faces that miss each other by a hair are the likely reason for a failure without another one.
fn miss_of(e: &KernelError, from: &[&Body]) -> Option<String> { if e.kind == ErrorKind::Failed && e.hint.is_none() { miss(from) } else { None } }

/// How far the faces of a body may lie from its edges.
pub fn coarse(b: &Body) -> f64 { b.parts.edges.iter().map(|e| occt_topo::brep::tool::tolerance_edge(&e.edge)).fold(0.0, f64::max) }

/// Faces that share an edge belong to one sheet: a cut through the level of a step gives several.
pub fn sheets(faces: Vec<Shape>) -> Res<Vec<Shape>> {
    let mut groups: Vec<(Vec<Shape>, Vec<Shape>)> = vec![];
    for f in faces {
        let (mut faces, mut edges) = (vec![f.clone()], all(&f, ShapeEnum::Edge));
        while let Some(i) = groups.iter().position(|g| g.1.iter().any(|e| edges.iter().any(|x| x.is_same(e)))) {
            let g = groups.remove(i);
            faces = g.0.into_iter().chain(faces).collect();
            edges.extend(g.1);
        }
        groups.push((faces, edges));
    }
    groups.into_iter().map(|(mut f, _)| if f.len() == 1 { Ok(f.remove(0)) } else { compound(f) }).collect()
}

/// The volume of a result has limits that follow from its operands. A gap between faces that
/// were joined adds a layer of that thickness to what is allowed.
fn possible(op: Operation, a: &[&Body], b: &[&Body], out: &[Body], gap: f64) -> Result<(), String> {
    let sum = |v: &mut dyn Iterator<Item = &Body>| v.map(|b| b.mass().map(|m| if b.sheet { m.area } else { m.volume })).sum::<Res<f64>>().map_err(|e| e.message);
    let one = |b: &Body| b.mass().map(|m| m.volume).map_err(|e| e.message);
    for r in out { if !r.sheet && one(r)? <= 0.0 { return Err("a solid is inside out".into()); } }
    if out.iter().any(|b| b.sheet) { return Ok(()); }
    let (va, vb, v) = (sum(&mut a.iter().copied())?, sum(&mut b.iter().copied())?, sum(&mut out.iter())?);
    let skin = if gap > 0.0 { a.iter().chain(b).map(|b| b.mass().map(|m| m.area)).sum::<Res<f64>>().map_err(|e| e.message)? } else { 0.0 };
    let e = 1e-6 * (va + vb) + gap * skin;
    let (lo, hi) = match op {
        Operation::Fuse => (a.iter().chain(b).map(|b| one(b)).collect::<Result<Vec<_>, _>>()?.into_iter().fold(0.0, f64::max), va + vb),
        Operation::Cut => (va - vb, va),
        _ => (0.0, va.min(vb)),
    };
    if v < lo - e || v > hi + e { return Err(format!("volume {v} is not in {lo}..{hi}")); }
    // A part that got lost can leave a volume that is still possible, but hardly ever the same box.
    if op == Operation::Fuse {
        let whole = out.iter().try_fold(Aabb3::EMPTY, |x, b| b.bounds().map(|b| x.union(b))).map_err(|e| e.message)?;
        for b in a.iter().chain(b) {
            let x = b.bounds().map_err(|e| e.message)?;
            let room = 1e-6 + gap + 1e-3 * if (0..b.parts.faces.len()).all(|i| b.parts.elementary(i)) { 0.0 } else { x.size().norm() };
            let y = whole.inflate(room);
            if !(y.contains(x.min) && y.contains(x.max)) { return Err(format!("{x:?} has got lost from {whole:?}")); }
        }
    }
    Ok(())
}

/// Holds places in space against a result with free-form faces. Where a line between two such faces is missed, whole pieces stay that should
/// have gone, or go that should have stayed, and neither the volume nor the look at the solid tells it. The same with any faces where
/// the port is `unsure`, because it could not intersect two of them: it goes on as if they did not meet.
fn proven(op: Operation, a: &[&Body], b: &[&Body], out: &[Body], unsure: bool) -> Result<(), String> {
    let all = || a.iter().chain(b).copied();
    if all().any(|b| b.sheet || b.net.is_some()) || !unsure && all().all(|b| b.parts.faces.iter().all(crate::measure::elementary)) { return Ok(()); }
    let word = |e: KernelError| e.message;
    let whole = |l: &[&Body]| l.iter().try_fold(Aabb3::EMPTY, |x, b| b.bounds().map(|b| x.union(b))).map_err(word);
    let (x, y) = (whole(a)?, whole(b)?);
    let room = match op { Operation::Fuse => x.union(y), Operation::Cut => x, _ => Aabb3 { min: Vec3::new(x.min.x.max(y.min.x), x.min.y.max(y.min.y), x.min.z.max(y.min.z)), max: Vec3::new(x.max.x.min(y.max.x), x.max.y.min(y.max.y), x.max.z.min(y.max.z)) } };
    // places that are spread evenly, the same ones each time
    let part = |mut i: usize, n: usize| { let (mut f, mut r) = (1.0, 0.0); while i > 0 { f /= n as f64; r += f * (i % n) as f64; i /= n; } r };
    let spread = |b: &Aabb3, n: usize| -> Vec<Vec3> { let s = b.max - b.min; (1..=n).map(|i| b.min + Vec3::new(s.x * part(i, 2), s.y * part(i, 3), s.z * part(i, 5))).collect() };
    let mut at = spread(&room, 48);
    // most of what can go wrong lies where both are
    if unsure { let m = Aabb3 { min: Vec3::new(x.min.x.max(y.min.x), x.min.y.max(y.min.y), x.min.z.max(y.min.z)), max: Vec3::new(x.max.x.min(y.max.x), x.max.y.min(y.max.y), x.max.z.min(y.max.z)) }; if !m.is_empty() { at.extend(spread(&m, 200)); } }
    for r in out.iter().take(12) { at.extend(spread(&r.bounds().map_err(word)?, 4)); }
    let odd = |at: &[Vec3]| -> Result<Vec<bool>, String> {
        let within = |l: &[&Body]| -> Result<Vec<bool>, String> {
            l.iter().try_fold(vec![false; at.len()], |v, b| crate::ask::inside(b, at).map(|w| v.into_iter().zip(w).map(|(a, b)| a || b).collect())).map_err(word)
        };
        let (p, q, r) = (within(a)?, within(b)?, within(&out.iter().collect::<Vec<_>>())?);
        Ok((0..at.len()).map(|i| r[i] != match op { Operation::Fuse => p[i] || q[i], Operation::Cut => p[i] && !q[i], _ => p[i] && q[i] }).collect())
    };
    // One place can be told wrongly, or lie on a wall. With all its neighbours it cannot.
    let d = 1e-3 * (room.max - room.min).norm();
    for (p, _) in at.iter().zip(odd(&at)?).filter(|(_, o)| *o) {
        let near = [Vec3::new(d, 0.3 * d, -0.2 * d), Vec3::new(-d, 0.2 * d, 0.3 * d), Vec3::new(0.3 * d, d, 0.2 * d), Vec3::new(-0.2 * d, -d, 0.3 * d), Vec3::new(0.2 * d, -0.3 * d, d), Vec3::new(0.3 * d, 0.2 * d, -d)].map(|v| *p + v);
        if odd(&near)?.iter().all(|o| *o) { return Err(format!("the place {:.3} {:.3} {:.3} is on the wrong side", p.x, p.y, p.z)); }
    }
    Ok(())
}

/// Free-form faces are boxed by sampling, so leave room.
pub fn reach(b: &Body) -> Res<Aabb3> { let x = b.bounds()?; Ok(x.inflate(1e-6 + 1e-3 * if (0..b.parts.faces.len()).all(|i| b.parts.elementary(i)) { 0.0 } else { x.size().norm() })) }

/// Groups of bodies whose boxes touch, in order of their first member.
fn groups(all: &[&Body]) -> Res<Vec<Vec<usize>>> {
    let boxes: Vec<Aabb3> = all.iter().map(|b| reach(b)).collect::<Res<_>>()?;
    let mut root: Vec<usize> = (0..all.len()).collect();
    fn top(r: &mut [usize], mut i: usize) -> usize { while r[i] != i { r[i] = r[r[i]]; i = r[i]; } i }
    // Sorted along x, so that far apart bodies are never compared.
    let mut order: Vec<usize> = (0..all.len()).collect();
    order.sort_by(|a, b| boxes[*a].min.x.total_cmp(&boxes[*b].min.x));
    for (k, i) in order.iter().enumerate() {
        for j in &order[k + 1..] {
            if boxes[*j].min.x > boxes[*i].max.x { break; }
            if boxes[*i].intersects(&boxes[*j]) { let (a, b) = (top(&mut root, *i), top(&mut root, *j)); root[a.max(b)] = a.min(b); }
        }
    }
    let mut out: Vec<Vec<usize>> = vec![];
    let mut place: HashMap<usize, usize> = HashMap::new();
    for i in 0..all.len() {
        let r = top(&mut root, i);
        let p = *place.entry(r).or_insert_with(|| { out.push(vec![]); out.len() - 1 });
        out[p].push(i);
    }
    Ok(out)
}

fn unite(cx: &Ctx, all: &[&Body]) -> Res<Vec<Body>> {
    if all.iter().any(|b| b.sheet) { return Err(KernelError::failed("surfaces are not joined with solids").hint("sew(a,b) joins surfaces that meet in an edge; or make them solid first with .thicken(t)")); }
    let parts: Vec<Vec<Body>> = { let g = groups(all)?; fail::shared(|| g.into_par_iter().map(|g| {
        let v: Vec<&Body> = g.iter().map(|i| all[*i]).collect();
        if v.len() == 1 { return Ok(vec![v[0].clone()]); }
        run(cx, Operation::Fuse, &v[..1], &v[1..])
    }).collect::<Res<_>>())? };
    let out: Vec<Body> = parts.into_iter().flatten().collect();
    // What stayed apart by no more than a hair was surely meant to touch.
    if let Some(d) = slip(&out.iter().collect::<Vec<_>>()) { cx.remark(format!("faces miss each other by {d}, so the bodies do not touch"), HINT); }
    Ok(out)
}

pub fn boolean(cx: &Ctx, op: BoolOp, targets: &[&Body], tools: &[&Body]) -> Res<Vec<Body>> {
    if tools.iter().any(|b| b.sheet) { return Err(KernelError::failed("a surface cannot cut or be joined").hint("b.split(s) splits a body with it; .thicken(t) makes it solid; surfaces that meet in an edge are joined by sew(a,b)")); }
    let near = |t: &Body| -> Res<Vec<&Body>> {
        let b = reach(t)?;
        tools.iter().filter_map(|x| match reach(x) { Ok(y) => y.intersects(&b).then_some(Ok(*x)), Err(e) => Some(Err(e)) }).collect()
    };
    match op {
        BoolOp::Union => unite(cx, &targets.iter().chain(tools).copied().collect::<Vec<_>>()),
        BoolOp::Difference => {
            let v: Vec<Vec<Body>> = fail::shared(|| targets.par_iter().map(|t| { let k = near(t)?; if k.is_empty() { Ok(vec![(*t).clone()]) } else { run(cx, Operation::Cut, &[t], &k) } }).collect::<Res<_>>())?;
            Ok(v.into_iter().flatten().collect())
        }
        BoolOp::Intersection => {
            // The common part with several tools is the common part with their union.
            let one = if tools.len() > 1 { unite(cx, tools)? } else { tools.iter().map(|b| (*b).clone()).collect() };
            let pairs: Vec<(&Body, &Body)> = targets.iter().flat_map(|t| one.iter().map(move |o| (*t, o))).collect();
            let v: Vec<Vec<Body>> = fail::shared(|| pairs.par_iter().map(|(t, o)| if reach(t)?.intersects(&reach(o)?) { run(cx, Operation::Common, &[t], &[o]) } else { Ok(vec![]) }).collect::<Res<_>>())?;
            Ok(v.into_iter().flatten().collect())
        }
    }
}

/// Flat faces where the body meets a plane.
pub fn section(cx: &Ctx, body: &Body, plane: &Frame) -> Res<Vec<Body>> {
    if body.sheet { return Err(KernelError::failed("a surface has no flat section")); }
    let b = body.bounds()?;
    let corners = (0..8).map(|i| plane.to_local(Vec3::new(if i & 1 == 0 { b.min.x } else { b.max.x }, if i & 2 == 0 { b.min.y } else { b.max.y }, if i & 4 == 0 { b.min.z } else { b.max.z })));
    let l = Aabb3::from_points(corners);
    if l.min.z > 1e-7 || l.max.z < -1e-7 { return Ok(vec![]); }
    let what = "the section failed";
    let cut = guard(what, || {
        let l = l.inflate(1.0 + 0.1 * l.size().norm());
        let s = std::sync::Arc::new(occt_geom::Surface::Plane(occt_geom::Plane::new(ax3(plane)?)));
        let f = occt_brepbuilder::MakeFace::surface_bounds(&s, l.min.x, l.max.x, l.min.y, l.max.y, 1e-7).because(what)?.face_result().because(what)?.clone();
        Ok(Body::made(f.into_shape(), cx.feature))
    })?;
    let mut v = run(cx, Operation::Common, &[&cut], &[body])?;
    // Where the plane only touches along an edge nothing is left.
    v.retain(|b| b.mass().is_ok_and(|m| m.area > 1e-12));
    Ok(v)
}
