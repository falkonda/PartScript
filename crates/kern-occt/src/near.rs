//! Joining a small body to a large one, or cutting it out: only the faces near the small one are worked on, all others
//! stay the very same ones. So the hundredth step on a part takes as long as the first.
//!
//! It takes the plain cases, and gives `None` wherever anything is unusual. Then the whole bodies go through the port.
use crate::body::{Body, Parts, Ring, Row, Tags, all, children, compound};
use crate::boolean::{History, coarse, reach, swept, trace};
use crate::fail::{Explain, Res, note};
use crate::geom::{Curve, Surf, SurfKind};
use crate::again::{Key, again};
use crate::chord::{self, Chord};
use crate::measure::{Carried, Skin};
use crate::merge::merge_near;
use kern_math::{Aabb3, Point2};
use kern_script::kernel::Ctx;
use occt_bop::bopalgo::Operation;
use occt_classify::brep_class::FaceClassifier;
use occt_bop::{IndexedSet, ShapeKey, tools};
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Face, Orientation, Shape, ShapeEnum, State, top_exp};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

const WHAT: &str = "the faces near the tool cannot be worked on alone";
/// With fewer faces than this nothing is gained.
const FEW: usize = 24;
/// So many tools at once that do not touch each other.
const TOOLS: usize = 32;

fn key(s: &Shape) -> ShapeKey { ShapeKey(s.clone()) }

/// The edges of a face and whether they run against it, seen from outside. `None` if an edge lies inside the face.
fn around(f: &Shape) -> Option<Vec<(Shape, bool)>> {
    let turned = f.orientation() == Orientation::Reversed;
    let mut v = vec![];
    for w in children(&f.oriented(Orientation::Forward)) {
        for e in children(&w) {
            if e.shape_type() != ShapeEnum::Edge { return None; }
            if bt::degenerated(&Edge::from_shape_unchecked(e.clone())) { continue; }
            match e.orientation() { Orientation::Forward => v.push((e, turned)), Orientation::Reversed => v.push((e, !turned)), _ => return None }
        }
    }
    Some(v)
}

/// What became of the faces and edges of the two sides.
struct Fate(HashMap<ShapeKey, Vec<Shape>>);

impl History for Fate {
    fn modified(&mut self, s: &Shape) -> Vec<Shape> { self.0.get(&key(s)).cloned().unwrap_or_default() }
    fn deleted(&mut self, _: &Shape) -> bool { false }
}

/// Parts of faces that hang together over edges for which `cut` does not hold.
fn groups(v: &[(Shape, Vec<(Shape, bool)>)], cut: impl Fn(&ShapeKey) -> bool) -> Vec<Vec<usize>> {
    let mut at: HashMap<ShapeKey, Vec<usize>> = HashMap::new();
    for (i, (_, e)) in v.iter().enumerate() { for (e, _) in e { let k = key(e); if !cut(&k) { at.entry(k).or_default().push(i); } } }
    let mut done = vec![false; v.len()];
    let mut out = vec![];
    for i in 0..v.len() {
        if std::mem::replace(&mut done[i], true) { continue; }
        let (mut g, mut k) = (vec![i], 0);
        while k < g.len() {
            for (e, _) in &v[g[k]].1 { for j in at.get(&key(e)).into_iter().flatten() { if !std::mem::replace(&mut done[*j], true) { g.push(*j); } } }
            k += 1;
        }
        out.push(g);
    }
    out
}

/// Two flat faces at a tiny angle need the care of the whole way.
fn grazing(a: &[&Face], b: &[&Body]) -> bool {
    let flat = |f: &Face| Surf::of(f).ok().filter(|s| matches!(s.kind, SurfKind::Plane)).map(|s| s.at.z);
    let n: Vec<_> = a.iter().filter_map(|f| flat(f)).collect();
    b.iter().flat_map(|b| &b.parts.faces).filter_map(flat).any(|m| n.iter().any(|n| { let s = n.cross(m).norm(); s > 1e-9 && s < 1e-2 }))
}

/// A flat face without its holes that lie apart from all tools: nothing happens to them, but looking at hundreds of them is most of the
/// work on a large face. They are put back into the piece that they lie in.
struct Slim { face: Face, holes: Vec<(Shape, Arc<Ring>)>, /** Its long outline is cut short too. */ chords: Vec<Chord> }

/// Fewer holes than this are not worth it.
const HOLES: usize = 6;

/// `hair` is how far apart they have to be. `held` tells which edges have to stay, if the outline may be cut short.
fn slim(f: &Face, row: &Row, boxes: &[Aabb3], hair: f64, held: Option<&dyn Fn(&Shape) -> bool>) -> Res<Option<Slim>> {
    let s = f.as_shape().oriented(Orientation::Forward);
    let wires = children(&s);
    let surf = Surf::of(f)?;
    if !matches!(surf.kind, SurfKind::Plane) { return Ok(None); }
    let (far, near) = if wires.len() <= HOLES { (vec![], (0..wires.len()).collect()) } else { apart(&row.rings, boxes, hair) };
    let holes = far.len() >= HOLES;
    let near: Vec<Shape> = if holes { near.into_iter().map(|i| wires[i].clone()).collect() } else { wires.clone() };
    let short = match held { Some(h) => chord::short(&surf, &near, boxes, hair, h)?, None => None };
    if short.is_none() && !holes { return Ok(None); }
    let (near, chords) = short.unwrap_or((near, vec![]));
    let (surface, at) = bt::surface(f);
    let face = Builder.make_face_loc(Some(surface.because("a face has no surface")?), &at, bt::tolerance_face(f));
    for w in &near { Builder.add(face.as_shape(), w).because(WHAT)?; }
    Ok(Some(Slim { face: face.oriented(f.as_shape().orientation()), holes: if holes { far.into_iter().map(|i| (wires[i].clone(), row.rings[i].clone())).collect() } else { vec![] }, chords }))
}

/// The holes that lie apart from all tools, and the other loops.
fn apart(wires: &[Arc<Ring>], boxes: &[Aabb3], hair: f64) -> (Vec<usize>, Vec<usize>) {
    let all: Vec<Option<Aabb3>> = wires.iter().map(|w| w.room()).collect();
    // The outline is around all others.
    let outline = (0..all.len()).max_by(|a, b| { let d = |i: &usize| all[*i].map_or(f64::INFINITY, |b| b.size().norm()); d(a).total_cmp(&d(b)) });
    (0..wires.len()).partition(|i| Some(*i) != outline && all[*i].is_some_and(|w| { let w = w.inflate(hair); !boxes.iter().any(|b| b.intersects(&w)) }))
}

pub fn near(cx: &Ctx, op: Operation, a: &Body, b: &[&Body]) -> Res<Option<Body>> {
    // (with outlines cut short first, if there are any)
    let mut cut = true;
    let r = near_with(cx, op, a, b, &mut cut);
    if cut && !matches!(r, Ok(Some(_))) { cut = false; return near_with(cx, op, a, b, &mut cut); }
    r
}

/// `cut` says whether long outlines may be cut short, and then whether one was.
fn near_with(cx: &Ctx, op: Operation, a: &Body, b: &[&Body], cut: &mut bool) -> Res<Option<Body>> {
    let may_cut = std::mem::replace(cut, false);
    let fuse = match op { Operation::Fuse => true, Operation::Cut => false, _ => return Ok(None) };
    let whole = |b: &Body| !b.sheet && b.parts.open_edges() == 0 && all(&b.shape, ShapeEnum::Shell).len() == 1;
    if a.parts.faces.len() < FEW || b.is_empty() || b.len() > TOOLS || !whole(a) || !b.iter().all(|b| whole(b)) || !a.tidy() { note("near not for this", &(a.parts.faces.len(), b.len(), whole(a), b.iter().all(|b| whole(b)), a.tidy())); return Ok(None); }
    let boxes: Vec<Aabb3> = b.iter().map(|b| reach(b)).collect::<Res<_>>()?;
    if boxes.iter().enumerate().any(|(i, x)| boxes[..i].iter().any(|y| y.intersects(x))) { return Ok(None); }
    let hair = 1e-6 + b.iter().map(|b| coarse(b)).fold(coarse(a), f64::max);
    let info = a.rooms()?;
    let touched: Vec<usize> = (0..info.len()).filter(|i| {
        let x = info[*i];
        let x = x.inflate(hair + if a.parts.elementary(*i) { 0.0 } else { 1e-3 * x.size().norm() });
        boxes.iter().any(|b| b.intersects(&x))
    }).collect();
    if touched.is_empty() || touched.len() * 2 > info.len() || grazing(&touched.iter().map(|i| &a.parts.faces[*i]).collect::<Vec<_>>(), b) { note("near refuses", &(touched.len(), info.len())); return Ok(None); }
    let no = |why: &str| { note("only near faces", &why); Ok(None) };

    // The faces near the tools as a small body of their own.
    let mut is_near = vec![false; info.len()];
    touched.iter().for_each(|i| is_near[*i] = true);
    let of_a = a.index();
    // (an edge stays where the face behind it takes part as well)
    let held = |e: &Shape| of_a.get(e).is_none_or(|i| a.parts.edges[i].sides.iter().filter(|s| is_near[s.face]).count() != 1);
    let slims: Vec<Option<Slim>> = touched.iter().map(|i| slim(&a.parts.faces[*i], &a.parts.rows[*i], &boxes, hair, may_cut.then_some(&held))).collect::<Res<_>>()?;
    let chords: Vec<&Chord> = slims.iter().flatten().flat_map(|s| &s.chords).collect();
    *cut = !chords.is_empty();
    let stands_in = |e: &Shape| chords.iter().any(|c| c.edge.as_shape().is_same(e));
    let small = {
        let shape = compound(touched.iter().zip(&slims).map(|(i, s)| s.as_ref().map_or(&a.parts.faces[*i], |s| &s.face).as_shape().clone()))?;
        let parts = Parts::of(&shape);
        if parts.faces.len() != touched.len() { return no("a face is there twice"); }
        let tags = touched.iter().map(|i| a.face_tags[*i].clone()).collect();
        let Some(edges) = parts.edges.iter().map(|e| of_a.get(e.edge.as_shape()).map(|i| a.edge_tags[i].clone()).or_else(|| stands_in(e.edge.as_shape()).then(|| smallvec![0]))).collect::<Option<Vec<_>>>() else { return no("an edge is not known") };
        Body::new(shape, parts, tags, edges)
    };
    // Its edges with an untouched face beside them, those faces numbered as they come.
    let mut beyond: Vec<usize> = vec![];
    let mut rim: Vec<Option<(usize, bool)>> = vec![];
    for e in &small.parts.edges {
        let [s] = &e.sides[..] else { rim.push(None); continue };
        let far = if stands_in(e.edge.as_shape()) { Some(info.len()) } else { of_a.get(e.edge.as_shape()).and_then(|i| a.parts.edges[i].sides.iter().find(|s| !is_near[s.face])).map(|s| s.face) };
        let Some(far) = far else { return no("an edge is open") };
        let k = beyond.iter().position(|f| *f == far).unwrap_or_else(|| { beyond.push(far); beyond.len() - 1 });
        rim.push(Some((k, !s.reversed)));
    }
    // Corners of the untouched faces, which bodies may also have in common where they touch in a point only.
    let fixed: Vec<Shape> = {
        let mut mine: HashMap<ShapeKey, bool> = small.parts.edges.iter().flat_map(|e| children(e.edge.as_shape())).map(|v| (ShapeKey(v), false)).collect();
        // most edges are somewhere else, and their numbers tell that at once
        let mut some = [0u64; 64];
        for e in &small.parts.edges { for n in e.ends { some[(n >> 6) as usize % 64] |= 1 << (n % 64); } }
        let maybe = |ends: &[u32; 2]| ends.iter().any(|n| some[(n >> 6) as usize % 64] >> (n % 64) & 1 == 1);
        let mut meet = |e: &Edge| { let (p, q) = top_exp::vertices(e, false); for v in [p, q] { if let Some(m) = mine.get_mut(&key(v.as_shape())) { *m = true; } } };
        for e in a.parts.edges.iter().chain(&a.parts.left_out).filter(|e| maybe(&e.ends) && !e.sides.iter().any(|s| is_near[s.face])) { meet(&e.edge); }
        // and those of what is left out of the near ones: a round hole may touch the outline
        for p in slims.iter().flatten().flat_map(|s| &s.holes).flat_map(|h| &h.1.passes).filter(|p| maybe(&p.ends)) { meet(&p.edge); }
        for e in chords.iter().flat_map(|c| &c.run) { meet(&Edge::from_shape_unchecked(e.clone())); }
        // and the ends of what stands in for others
        let stands: HashSet<ShapeKey> = chords.iter().flat_map(|c| children(c.edge.as_shape())).map(ShapeKey).collect();
        let mut seen = HashSet::new();
        small.parts.edges.iter().flat_map(|e| children(e.edge.as_shape())).filter(|v| (mine[&key(v)] || stands.contains(&key(v))) && seen.insert(key(v))).collect()
    };

    let mut k = Key::new(if fuse { "join near" } else { "cut near" }, cx.feature);
    k.body(&small).int(b.len());
    b.iter().for_each(|b| { k.body(b); });
    for r in &rim { k.int(r.map_or(0, |r| 2 + 2 * r.0 + usize::from(r.1))); }
    k.int(fixed.len());
    fixed.iter().for_each(|v| k.shape(v));
    let fixed: HashSet<ShapeKey> = fixed.into_iter().map(ShapeKey).collect();
    let far: HashMap<ShapeKey, usize> = small.parts.edges.iter().zip(&rim).filter_map(|(e, r)| r.map(|r| (key(e.edge.as_shape()), r.0))).collect();
    let got = again(k, |g: &Option<Near>| g.as_ref().map_or(0, |g| g.0.parts.faces.len()), || {
        let Some(plain) = joined(cx, fuse, &small, &rim, b)? else { return Ok(None) };
        let n = merge_near(&plain, &far, fixed.clone())?;
        Ok(Some((plain, n)))
    })?;
    let Some((plain, merged)) = got else { return Ok(None) };
    // Merging may need some of the untouched faces after all.
    if *cut && merged.is_err() { return Ok(None); }
    let mut want = match merged { Ok(n) => return finish(a, &is_near, &slims, &n), Err(w) => w.into_iter().map(|k| beyond[k]).collect::<Vec<_>>() };
    let mut more: Vec<usize> = vec![];
    for _ in 0..3 {
        let old = more.len();
        for i in want { if !std::mem::replace(&mut is_near[i], true) { more.push(i); } }
        if more.len() == old { return no("the faces cannot be merged alone"); }
        let part = with(&plain, a, &more)?;
        let far = a.parts.edges.iter().filter_map(|e| match &e.sides[..] { [x, y] if is_near[x.face] != is_near[y.face] => Some((key(e.edge.as_shape()), if is_near[x.face] { y.face } else { x.face })), _ => None }).collect();
        let fixed = a.parts.edges.iter().chain(&a.parts.left_out).filter(|e| !e.sides.iter().any(|s| is_near[s.face])).flat_map(|e| children(e.edge.as_shape())).map(ShapeKey).collect();
        match merge_near(&part, &far, fixed)? { Ok(n) => return finish(a, &is_near, &slims, &n), Err(w) => want = w }
    }
    no("too many faces take part")
}

/// What became of the small body before its faces were merged, and after it, or the faces beside it that are needed for that.
type Near = (Body, Result<Body, Vec<usize>>);

/// The faces of `small` with the tools joined to them or cut out. `rim` tells for each of its edges whether the face on the other side of it takes
/// no part, and how that one runs along it.
fn joined(cx: &Ctx, fuse: bool, small: &Body, rim: &[Option<(usize, bool)>], b: &[&Body]) -> Res<Option<Body>> {
    let no = |why: &str| { note("only near faces", &why); Ok(None) };
    let mut o = occt_bop::bopalgo::Builder::new();
    let list = |v: &mut dyn Iterator<Item = &Face>| compound(v.map(|f| f.as_shape().clone()));
    o.set_arguments(vec![list(&mut small.parts.faces.iter())?, list(&mut b.iter().flat_map(|b| &b.parts.faces))?]);
    o.set_non_destructive(true);
    o.perform();
    if o.has_errors() { return no("the port cannot split the faces"); }
    if o.report().has_warning(occt_bop::BopAlertKind::IntersectionOfPairOfShapesFailed) { return no("the port could not intersect two faces"); }
    let mut context = occt_inttools::Context::new();

    // What each face became, turned the way it was.
    let mut fate = HashMap::new();
    let mut split = |f: &Face| -> Option<Vec<Shape>> {
        let s = f.as_shape();
        let Some(im) = o.images().get(&key(s)) else { return Some(vec![s.clone()]) };
        let mut v = vec![];
        for p in im {
            let p = o.shapes_sd().get(&key(p)).unwrap_or(p);
            let (turn, bad) = tools::is_split_to_reverse_face(&Face::from_shape_unchecked(p.clone()), f, &mut context);
            if bad != 0 { return None; }
            v.push(if turn { p.oriented(p.orientation().reverse()) } else { p.clone() });
        }
        fate.insert(key(s), v.clone());
        Some(v)
    };
    let mut pieces = |v: &mut dyn Iterator<Item = &Face>| -> Res<Option<Vec<(Shape, Vec<(Shape, bool)>)>>> {
        let mut out = vec![];
        for f in v {
            let Some(p) = split(f) else { return Ok(None) };
            for p in p { if !p.is_same(f.as_shape()) { swept(&p)?; } let Some(e) = around(&p) else { return Ok(None) }; out.push((p, e)); }
        }
        Ok(Some(out))
    };
    let (Some(ours), Some(theirs)) = (pieces(&mut small.parts.faces.iter())?, pieces(&mut b.iter().flat_map(|b| &b.parts.faces))?) else { return no("a piece of a face has no clear side") };
    for e in small.parts.edges.iter().map(|e| &e.edge).chain(b.iter().flat_map(|b| b.parts.edges.iter().map(|e| &e.edge))) {
        let Some(im) = o.images().get(&key(e.as_shape())) else { continue };
        fate.insert(key(e.as_shape()), im.iter().map(|p| o.shapes_sd().get(&key(p)).unwrap_or(p).clone()).collect());
    }

    // Edges with an untouched face beside them.
    let outer: HashMap<ShapeKey, bool> = small.parts.edges.iter().zip(rim).filter_map(|(e, r)| r.map(|r| (key(e.edge.as_shape()), r.1))).collect();

    // Pieces that both have.
    let both: HashMap<ShapeKey, bool> = { let m: HashMap<ShapeKey, Orientation> = theirs.iter().map(|p| (key(&p.0), p.0.orientation())).collect(); ours.iter().filter_map(|p| m.get(&key(&p.0)).map(|o| (key(&p.0), *o == p.0.orientation()))).collect() };
    let edges = |v: &[(Shape, Vec<(Shape, bool)>)]| -> HashSet<ShapeKey> { v.iter().flat_map(|p| &p.1).map(|e| key(&e.0)).collect() };
    let contact: HashSet<ShapeKey> = edges(&ours).intersection(&edges(&theirs)).cloned().collect();
    if contact.is_empty() { return no("the bodies do not meet"); }
    let (ours_both, ours): (Vec<_>, Vec<_>) = ours.into_iter().partition(|p| both.contains_key(&key(&p.0)));
    let theirs: Vec<_> = theirs.into_iter().filter(|p| !both.contains_key(&key(&p.0))).collect();

    // Of the large body stays what is not in a tool,
    let mut bounds = IndexedSet::new();
    contact.iter().for_each(|k| { bounds.add(k.clone()); });
    let mut kept: Vec<(Shape, Vec<(Shape, bool)>)> = vec![];
    for g in groups(&ours, |k| contact.contains(k)) {
        let far = g.iter().any(|i| ours[*i].1.iter().any(|e| outer.contains_key(&key(&e.0))));
        let mut inside = false;
        if !far {
            for b in b {
                let solid = occt_topo::Solid::from_shape_unchecked(b.shape.clone());
                match tools::compute_state_face(&Face::from_shape_unchecked(ours[g[0]].0.clone()), &solid, 1e-7, &bounds, &mut context) { State::Out => {} State::In => inside = true, _ => return no("a piece lies neither inside nor outside") }
            }
        }
        if !inside { kept.extend(g.iter().map(|i| ours[*i].clone())); }
    }
    // of the tool what goes on from that,
    let mut uses: HashMap<ShapeKey, Vec<bool>> = HashMap::new();
    for (e, t) in kept.iter().flat_map(|p| &p.1) { uses.entry(key(e)).or_default().push(*t); }
    for g in groups(&theirs, |k| contact.contains(k)) {
        let mut out: Option<bool> = None;
        for (e, t) in g.iter().flat_map(|i| &theirs[*i].1) {
            let k = key(e);
            if !contact.contains(&k) { continue; }
            if let Some([u]) = uses.get(&k).map(|u| &u[..]) { let o = u != t; if out.is_some_and(|x| x != o) { return no("a piece lies inside and outside"); } out = Some(o); }
        }
        let Some(out) = out else { return no("nothing tells where a piece lies") };
        if out != fuse { continue; }
        for i in g { let (s, e) = &theirs[i]; kept.push(if fuse { (s.clone(), e.clone()) } else { (s.oriented(s.orientation().reverse()), e.iter().map(|(e, t)| (e.clone(), !t)).collect()) }); }
    }
    // and what both have where the material is on one side only.
    kept.extend(ours_both.into_iter().filter(|p| both[&key(&p.0)] == fuse));

    // Each edge has to have two faces.
    let mut uses: HashMap<ShapeKey, (usize, usize)> = HashMap::new();
    for (e, t) in kept.iter().flat_map(|p| &p.1) { let u = uses.entry(key(e)).or_default(); if *t { u.1 += 1 } else { u.0 += 1 } }
    if outer.keys().any(|k| !uses.contains_key(k)) { return no("an edge of an untouched face is gone"); }
    for (k, u) in &uses {
        let u = match outer.get(k) { Some(true) => (u.0, u.1 + 1), Some(_) => (u.0 + 1, u.1), None => *u };
        if u != (1, 1) { return no("the pieces do not close"); }
    }

    let from: Vec<&Body> = std::iter::once(small).chain(b.iter().copied()).collect();
    let mut fate = Fate(fate);
    Ok(Some(trace(compound(kept.into_iter().map(|p| p.0))?, &from, &mut fate, cx.feature)))
}

/// The features of parts that come from one of two bodies.
fn tags<'a>(parts: &Parts, from: [&'a Body; 2]) -> Res<(Vec<Tags>, Vec<Tags>)> {
    let faces: HashMap<ShapeKey, &'a Tags> = from.iter().rev().flat_map(|b| b.parts.faces.iter().map(|f| key(f.as_shape())).zip(&b.face_tags)).collect();
    let edges: HashMap<ShapeKey, &'a Tags> = from.iter().rev().flat_map(|b| b.parts.edges.iter().map(|e| key(e.edge.as_shape())).zip(&b.edge_tags)).collect();
    let f = parts.faces.iter().map(|f| faces.get(&key(f.as_shape())).map(|t| (*t).clone()).because("internal error: an unknown face")).collect::<Res<_>>()?;
    let e = parts.edges.iter().map(|e| edges.get(&key(e.edge.as_shape())).map(|t| (*t).clone()).because("internal error: an unknown edge")).collect::<Res<_>>()?;
    Ok((f, e))
}

/// The new faces and some of the untouched ones.
fn with(new: &Body, a: &Body, more: &[usize]) -> Res<Body> {
    let shape = compound(new.parts.faces.iter().chain(more.iter().map(|i| &a.parts.faces[*i])).map(|f| f.as_shape().clone()))?;
    let parts = Parts::of(&shape);
    let (f, e) = tags(&parts, [new, a])?;
    Ok(Body::new(shape, parts, f, e))
}

/// The faces of `n` with the holes of the slim ones in them again. None if the place of a hole is not plain.
fn back(slims: &[Option<Slim>], n: &Body) -> Res<Option<Vec<(Shape, Arc<Row>)>>> {
    let chords: Vec<&Chord> = slims.iter().flatten().flat_map(|s| &s.chords).collect();
    let mut more: Vec<Vec<(Shape, Arc<Ring>)>> = vec![vec![]; n.parts.faces.len()];
    let turned = |f: &Face| f.as_shape().orientation() == Orientation::Reversed;
    for s in slims.iter().flatten() {
        let mine = Surf::of(&s.face)?;
        let own: Vec<usize> = (0..more.len()).filter(|i| { let f = &n.parts.faces[*i]; Surf::of(f).is_ok_and(|o| matches!(o.kind, SurfKind::Plane) && o.same(&mine) && (o.at.z.dot(mine.at.z) > 0.0) == (turned(f) == turned(&s.face))) }).collect();
        if s.holes.is_empty() { continue; }
        // (a hole may lie behind what stands in for a part of the outline)
        if own.len() > 1 && !s.chords.is_empty() { return Ok(None); }
        let skins: Vec<Skin> = if own.len() > 1 { own.iter().map(|i| Skin::of(&n.parts.faces[*i])).collect::<Res<_>>()? } else { vec![] };
        // the piece that fell into the tool is mostly too small for any
        let room: Vec<Aabb3> = if own.len() > 1 { own.iter().map(|i| all(n.parts.faces[*i].as_shape(), ShapeEnum::Edge).into_iter().filter_map(|e| Curve::of(&Edge::from_shape_unchecked(e))).fold(Aabb3::EMPTY, |b, c| b.union(c.bounds())).inflate(1e-6)).collect() } else { vec![] };
        let mut ask: Vec<FaceClassifier> = skins.iter().map(|_| FaceClassifier::new()).collect();
        for (w, ring) in &s.holes {
            let into = if own.len() == 1 { 0 } else {
                let Some(c) = children(w).into_iter().next().and_then(|e| Curve::of(&Edge::from_shape_unchecked(e))) else { return Ok(None) };
                let p = c.d0(0.5 * (c.a + c.b));
                let mut hit = None;
                for (i, s) in skins.iter().enumerate() {
                    if !room[i].contains(p) { continue; }
                    let l = p - s.surf.at.o;
                    if s.holds_by(Point2::new(l.dot(s.surf.at.x), l.dot(s.surf.at.y)), 1e-7, &mut ask[i]) { if hit.is_some() { return Ok(None); } hit = Some(i); }
                }
                let Some(i) = hit else { return Ok(None) };
                i
            };
            more[own[into]].push(if turned(&n.parts.faces[own[into]]) == turned(&s.face) { (w.clone(), ring.clone()) } else { let w = w.reversed(); let r = Ring::of(&w); (w, Arc::new(r)) });
        }
    }
    n.parts.faces.iter().zip(&n.parts.rows).zip(more).map(|((f, row), more)| {
        let f = f.as_shape();
        let base = f.oriented(Orientation::Forward);
        let cut = !chords.is_empty() && children(&base).iter().flat_map(children).any(|e| chords.iter().any(|c| c.edge.as_shape().is_same(&e)));
        if more.is_empty() && !cut { return Ok((f.clone(), row.clone())); }
        let mut rings = vec![];
        let out = base.empty_copied();
        for (w, ring) in children(&base).into_iter().zip(&row.rings) {
            let w = if !cut { rings.push(ring.clone()); w } else { let l = chord::long(&w, &chords)?; rings.push(if l.is_same(&w) { ring.clone() } else { Arc::new(Ring::of(&l)) }); l };
            Builder.add(&out, &w).because(WHAT)?;
        }
        for (w, ring) in more { Builder.add(&out, &w).because(WHAT)?; rings.push(ring); }
        Ok((out.oriented(f.orientation()), Arc::new(Row::with(rings))))
    }).collect::<Res<Vec<_>>>().map(Some)
}

/// The untouched faces and the new ones as one solid.
fn finish(a: &Body, near: &[bool], slims: &[Option<Slim>], new: &Body) -> Res<Option<Body>> {
    let Some((news, rows)) = back(slims, new)?.map(|l| l.into_iter().unzip::<_, _, Vec<Shape>, Vec<Arc<Row>>>()) else { note("only near faces", &"a hole has no clear place"); return Ok(None) };
    let old: Vec<usize> = (0..near.len()).filter(|i| !near[*i]).collect();
    let shell = Builder.make_shell();
    for f in old.iter().map(|i| a.parts.faces[*i].as_shape()).chain(&news) { Builder.add(shell.as_shape(), f).because(WHAT)?; }
    shell.as_shape().set_closed(true);
    let solid = Builder.make_solid();
    Builder.add(solid.as_shape(), shell.as_shape()).because(WHAT)?;
    let shape = solid.into_shape();
    if news.iter().enumerate().any(|(i, f)| news[..i].iter().any(|g| g.is_same(f)) || old.iter().any(|i| a.parts.faces[*i].as_shape().is_same(f))) { note("only near faces", &"a face is there twice"); return Ok(None); }
    // (the faces are in the order in which they were put in)
    let parts = Parts::with(old.iter().map(|i| a.parts.faces[*i].clone()).chain(news.iter().map(|f| Face::from_shape_unchecked(f.clone()))).collect(), old.iter().map(|i| a.parts.rows[*i].clone()).chain(rows).collect());
    if parts.open_edges() > 0 { note("only near faces", &"the result has open edges"); return Ok(None); }
    // It may have come apart, or hold a hollow now.
    let mut root: Vec<u32> = (0..parts.faces.len() as u32).collect();
    fn top(r: &mut [u32], mut i: u32) -> u32 { while r[i as usize] != i { r[i as usize] = r[r[i as usize] as usize]; i = r[i as usize]; } i }
    let mut n = root.len();
    for e in &parts.edges { let (x, y) = (top(&mut root, e.sides[0].face as u32), top(&mut root, e.sides[1].face as u32)); if x != y { root[x as usize] = y; n -= 1; } }
    if n > 1 { note("only near faces", &"the result is not in one piece"); return Ok(None); }
    let (of_new, of_a) = (new.index(), a.index());
    let was: Vec<Option<usize>> = parts.edges.iter().map(|e| of_a.get(e.edge.as_shape())).collect();
    let e = parts.edges.iter().zip(&was).map(|(e, was)| of_new.get(e.edge.as_shape()).map(|i| &new.edge_tags[i]).or(was.map(|i| &a.edge_tags[i])).cloned()).collect::<Option<Vec<_>>>().because("internal error: an unknown edge")?;
    let f = old.iter().map(|i| a.face_tags[*i].clone()).chain(new.face_tags.iter().cloned()).collect();
    let same = |s: &Shape| (0..near.len()).filter(|i| near[*i]).find(|i| a.parts.faces[*i].as_shape().is_equal(s));
    let carry = Carried { from: a.clone(), faces: old.iter().map(|i| Some(*i)).chain(news.iter().map(same)).collect(), edges: was }.of(&parts);
    Ok(Some(Body::new(shape, parts, f, e).carrying(carry).settled()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Occt, boolean::run_all};
    use kern_math::{Frame, Transform, Vec3};
    use kern_script::kernel::{Cancel, Kernel};

    struct Dice(u64);
    impl Dice {
        fn below(&mut self, n: u64) -> f64 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 % n) as f64 }
    }

    /// Features of all faces and edges, in any order, with what they measure.
    fn sorted(b: &Body) -> (Vec<String>, Vec<String>) {
        let short = |x: f64| (x * 1e4).round() / 1e4 + 0.0;
        let tags = |t: &Tags| { let mut t = t.clone(); t.sort(); t };
        let mut f: Vec<String> = b.faces().unwrap().iter().zip(&b.face_tags).map(|(f, t)| format!("{:?} {} {:?}", tags(t), short(f.area), f.convex)).collect();
        let mut e: Vec<String> = b.edges().unwrap().iter().zip(&b.edge_tags).map(|(e, t)| format!("{:?} {} {:?} {}", tags(t), short(e.len), e.bend, e.inner)).collect();
        f.sort(); e.sort();
        (f, e)
    }

    /// Blocks and pins on places that often lie flush with each other, joined and cut: the same as on the whole way.
    #[test]
    fn near_faces_alone_give_the_same_body() {
        let up = |x: f64, y: f64, z: f64| Transform::translation(Vec3::new(x, y, z));
        let (mut alone, mut steps) = (0, 0);
        for seed in 1..=16u64 {
            let mut d = Dice(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let cx = |f: usize| Ctx::new(f as u32, Cancel::default());
            let mut b = Occt.cuboid(&cx(1), &Frame::WORLD, Vec3::new(80.0, 60.0, 6.0)).unwrap();
            for i in 2..34 {
                let (x, y, z) = (d.below(17) * 5.0 - 2.0 * d.below(2), d.below(13) * 5.0, d.below(5) * 3.0 - 3.0);
                let t = match d.below(4) as u32 {
                    0 | 1 => Occt.cylinder(&cx(i), &Frame::WORLD, 2.0 + d.below(2), 3.0 * (1.0 + d.below(4))).unwrap(),
                    _ => Occt.cuboid(&cx(i), &Frame::WORLD, Vec3::new(4.0 + d.below(3) * 3.0, 5.0 + d.below(3) * 2.5, 3.0 * (1.0 + d.below(4)))).unwrap(),
                };
                let mut way = up(x, y, z);
                if d.below(5) == 0.0 { way = Transform::rotation(Vec3::ZERO, Vec3::Z, 0.1 + d.below(10) * 0.1).unwrap().then(&way); }
                let t = Occt.transform(&cx(i), &t, &way, &[(i as u32, i as u32)]).unwrap();
                let op = if d.below(3) == 0.0 { Operation::Cut } else { Operation::Fuse };
                let Ok(all) = run_all(&cx(i), op, &[&b], &[&t], false) else { continue };
                steps += 1;
                if let Some(n) = near(&cx(i), op, &b, &[&t]).unwrap() {
                    alone += 1;
                    assert_eq!(all.len(), 1, "seed {seed} step {i}");
                    let (m, w) = (n.mass().unwrap(), all[0].mass().unwrap());
                    assert!((m.volume - w.volume).abs() < 1e-9 * w.volume && m.center.dist(w.center) < 1e-9, "seed {seed} step {i}: {m:?} {w:?}");
                    assert_eq!(sorted(&n), sorted(&all[0]), "seed {seed} step {i}");
                    let bad = crate::ask::check(&n).unwrap();
                    assert!(bad.is_empty() || bad == crate::ask::check(&all[0]).unwrap(), "seed {seed} step {i}: {bad:?}");
                    // the next step builds on it
                    if d.below(2) == 0.0 { b = n; continue; }
                }
                let Some(large) = all.into_iter().max_by(|a, b| a.mass().unwrap().volume.total_cmp(&b.mass().unwrap().volume)) else { continue };
                b = large;
            }
        }
        eprintln!("{alone} of {steps} steps");
        assert!(alone * 6 > steps, "{alone} of {steps} steps");
    }

    /// Combs with teeth of all sizes, holes through their sides and pins on them: long outlines are cut short meanwhile.
    #[test]
    fn long_outlines_come_back_whole() {
        let (mut alone, mut steps) = (0, 0);
        for seed in 1..=6u64 {
            let mut d = Dice(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let cx = |f: usize| Ctx::new(f as u32, Cancel::default());
            let mut b = Occt.cuboid(&cx(1), &Frame::WORLD, Vec3::new(240.0, 20.0, 30.0)).unwrap();
            let round = seed % 2 == 0;
            for i in 2..60 {
                let (x, z) = (d.below(58) * 4.0 - 114.0, 6.0 + d.below(6) * 3.0);
                let i = i as u32;
                let up = |t: Body, at: Transform| Occt.transform(&cx(i as usize), &t, &at, &[(i, i)]).unwrap();
                let side = Transform::rotation(Vec3::ZERO, Vec3::X, std::f64::consts::FRAC_PI_2).unwrap();
                let (t, op) = match if i < 30 { 0 } else { d.below(5) as u32 } {
                    0 | 1 if round && d.below(2) == 0.0 => (up(Occt.cylinder(&cx(i as usize), &Frame::WORLD, 1.5, 60.0).unwrap(), side.then(&Transform::translation(Vec3::new(x, 30.0, 30.0)))), Operation::Cut),
                    0 | 1 => (up(Occt.cuboid(&cx(i as usize), &Frame::WORLD, Vec3::new(2.0 + d.below(3), 60.0, 40.0)).unwrap(), Transform::translation(Vec3::new(x, 0.0, z))), Operation::Cut),
                    2 => (up(Occt.cylinder(&cx(i as usize), &Frame::WORLD, 1.2, 60.0).unwrap(), side.then(&Transform::translation(Vec3::new(x, 30.0, 3.0)))), Operation::Cut),
                    3 => (up(Occt.cylinder(&cx(i as usize), &Frame::WORLD, 1.0, 14.0).unwrap(), side.then(&Transform::translation(Vec3::new(x, 20.0, 3.0)))), Operation::Fuse),
                    _ => (up(Occt.cuboid(&cx(i as usize), &Frame::WORLD, Vec3::new(3.0, 20.0, 5.0)).unwrap(), Transform::translation(Vec3::new(x, 0.0, 28.0))), Operation::Fuse),
                };
                let Ok(all) = run_all(&cx(i as usize), op, &[&b], &[&t], false) else { continue };
                steps += 1;
                let mut cut = true;
                if let Some(n) = near_with(&cx(i as usize), op, &b, &[&t], &mut cut).unwrap() {
                    if cut { alone += 1; }
                    assert_eq!(all.len(), 1, "seed {seed} step {i}");
                    let (m, w) = (n.mass().unwrap(), all[0].mass().unwrap());
                    assert!((m.volume - w.volume).abs() < 1e-9 * w.volume && m.center.dist(w.center) < 1e-9, "seed {seed} step {i}: {m:?} {w:?}");
                    assert_eq!(sorted(&n), sorted(&all[0]), "seed {seed} step {i}");
                    assert!(crate::ask::check(&n).unwrap().is_empty(), "seed {seed} step {i}");
                    if d.below(2) == 0.0 { b = n; continue; }
                }
                let Some(large) = all.into_iter().max_by(|a, b| a.mass().unwrap().volume.total_cmp(&b.mass().unwrap().volume)) else { continue };
                b = large;
            }
        }
        eprintln!("{alone} of {steps} steps with a shorter outline");
        assert!(alone * 4 > steps, "{alone} of {steps}");
    }
}
