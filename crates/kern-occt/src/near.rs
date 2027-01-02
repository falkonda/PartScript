//! Joining a small body to a large one, or cutting it out: only the faces near the small one are worked on, all others
//! stay the very same ones. So the hundredth step on a part takes as long as the first.
//!
//! It takes the plain cases, and gives `None` wherever anything is unusual. Then the whole bodies go through the port.
use crate::body::{Body, Parts, Tags, all, children, compound};
use crate::boolean::{History, coarse, reach, swept, trace};
use crate::fail::{Explain, Res, note};
use crate::geom::{Curve, CurveKind, Surf, SurfKind};
use crate::measure::{Carried, Skin};
use crate::merge::merge_near;
use kern_math::{Aabb3, Point2};
use kern_script::kernel::Ctx;
use occt_bop::bopalgo::Operation;
use occt_classify::brep_class::FaceClassifier;
use occt_bop::{IndexedSet, ShapeKey, tools};
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Face, Orientation, Shape, ShapeEnum, State};
use std::collections::{HashMap, HashSet};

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
struct Slim { face: Face, holes: Vec<Shape> }

/// Fewer holes than this are not worth it.
const HOLES: usize = 6;

/// `hair` is how far apart they have to be.
fn slim(f: &Face, boxes: &[Aabb3], hair: f64) -> Res<Option<Slim>> {
    let s = f.as_shape().oriented(Orientation::Forward);
    let wires = children(&s);
    if wires.len() <= HOLES || !matches!(Surf::of(f)?.kind, SurfKind::Plane) { return Ok(None); }
    // the box of each, if it is known exactly
    let reach = |w: &Shape| -> Option<Aabb3> {
        children(w).into_iter().try_fold(Aabb3::EMPTY, |b, e| { let c = Curve::of(&Edge::from_shape_unchecked(e))?; (!matches!(c.kind, CurveKind::Other)).then(|| b.union(c.bounds())) })
    };
    let all: Vec<Option<Aabb3>> = wires.iter().map(reach).collect();
    // The outline is around all others.
    let Some(outline) = (0..all.len()).max_by(|a, b| { let d = |i: &usize| all[*i].map_or(f64::INFINITY, |b| b.size().norm()); d(a).total_cmp(&d(b)) }) else { return Ok(None) };
    let apart = |i: usize| i != outline && all[i].is_some_and(|w| { let w = w.inflate(hair); !boxes.iter().any(|b| b.intersects(&w)) });
    let (far, near): (Vec<usize>, Vec<usize>) = (0..wires.len()).partition(|i| apart(*i));
    if far.len() < HOLES { return Ok(None); }
    let (surface, at) = bt::surface(f);
    let face = Builder.make_face_loc(Some(surface.because("a face has no surface")?), &at, bt::tolerance_face(f));
    for i in near { Builder.add(face.as_shape(), &wires[i]).because(WHAT)?; }
    Ok(Some(Slim { face: face.oriented(f.as_shape().orientation()), holes: far.into_iter().map(|i| wires[i].clone()).collect() }))
}

impl Slim {
    /// `pieces` are what became of the face. `false` if the place of a hole is not plain.
    fn back(&self, pieces: &[Shape]) -> Res<bool> {
        let Some(mine) = bt::surface(&self.face).0 else { return Ok(false) };
        let own: Vec<Face> = pieces.iter().map(|p| Face::from_shape_unchecked(p.oriented(Orientation::Forward))).filter(|p| bt::surface(p).0.is_some_and(|s| std::sync::Arc::ptr_eq(&s, &mine))).collect();
        let skins: Vec<Skin> = if own.len() > 1 { own.iter().map(Skin::of).collect::<Res<_>>()? } else { vec![] };
        // the piece that fell into the tool is mostly too small for any
        let room: Vec<Aabb3> = if own.len() > 1 { own.iter().map(|f| all(f.as_shape(), ShapeEnum::Edge).into_iter().filter_map(|e| Curve::of(&Edge::from_shape_unchecked(e))).fold(Aabb3::EMPTY, |b, c| b.union(c.bounds())).inflate(1e-6)).collect() } else { vec![] };
        let mut ask: Vec<FaceClassifier> = skins.iter().map(|_| FaceClassifier::new()).collect();
        for w in &self.holes {
            let into = if own.len() == 1 { 0 } else {
                let Some(c) = children(w).into_iter().next().and_then(|e| Curve::of(&Edge::from_shape_unchecked(e))) else { return Ok(false) };
                let p = c.d0(0.5 * (c.a + c.b));
                let mut hit = None;
                for (i, s) in skins.iter().enumerate() {
                    if !room[i].contains(p) { continue; }
                    let l = p - s.surf.at.o;
                    if s.holds_by(Point2::new(l.dot(s.surf.at.x), l.dot(s.surf.at.y)), 1e-7, &mut ask[i]) { if hit.is_some() { return Ok(false); } hit = Some(i); }
                }
                let Some(i) = hit else { return Ok(false) };
                i
            };
            let f = own[into].as_shape();
            f.set_free(true);
            Builder.add(f, w).because(WHAT)?;
            f.set_free(false);
        }
        Ok(true)
    }
}

pub fn near(cx: &Ctx, op: Operation, a: &Body, b: &[&Body]) -> Res<Option<Body>> {
    let fuse = match op { Operation::Fuse => true, Operation::Cut => false, _ => return Ok(None) };
    let whole = |b: &Body| !b.sheet && b.parts.open_edges() == 0 && all(&b.shape, ShapeEnum::Shell).len() == 1;
    if a.parts.faces.len() < FEW || b.is_empty() || b.len() > TOOLS || !whole(a) || !b.iter().all(|b| whole(b)) || !a.tidy() { return Ok(None); }
    let boxes: Vec<Aabb3> = b.iter().map(|b| reach(b)).collect::<Res<_>>()?;
    if boxes.iter().enumerate().any(|(i, x)| boxes[..i].iter().any(|y| y.intersects(x))) { return Ok(None); }
    let hair = 1e-6 + b.iter().map(|b| coarse(b)).fold(coarse(a), f64::max);
    let info = a.faces()?;
    let touched: Vec<usize> = (0..info.len()).filter(|i| {
        let x = info[*i].bounds;
        let x = x.inflate(hair + if crate::measure::elementary(&a.parts.faces[*i]) { 0.0 } else { 1e-3 * x.size().norm() });
        boxes.iter().any(|b| b.intersects(&x))
    }).collect();
    if touched.is_empty() || touched.len() * 2 > info.len() || grazing(&touched.iter().map(|i| &a.parts.faces[*i]).collect::<Vec<_>>(), b) { return Ok(None); }
    let no = |why: &str| { note("only near faces", &why); Ok(None) };

    let slims: HashMap<ShapeKey, Slim> = touched.iter().filter_map(|i| { let f = &a.parts.faces[*i]; slim(f, &boxes, hair).map(|s| s.map(|s| (key(f.as_shape()), s))).transpose() }).collect::<Res<_>>()?;
    let mut o = occt_bop::bopalgo::Builder::new();
    let list = |v: &mut dyn Iterator<Item = &Face>| compound(v.map(|f| f.as_shape().clone()));
    o.set_arguments(vec![list(&mut touched.iter().map(|i| { let f = &a.parts.faces[*i]; slims.get(&key(f.as_shape())).map_or(f, |s| &s.face) }))?, list(&mut b.iter().flat_map(|b| &b.parts.faces))?]);
    o.set_non_destructive(true);
    o.perform();
    if o.has_errors() { return no("the port cannot split the faces"); }
    let mut context = occt_inttools::Context::new();

    // What each face became, turned the way it was.
    let mut fate = HashMap::new();
    let mut split = |f: &Face| -> Res<Option<Vec<Shape>>> {
        let s = f.as_shape();
        let slim = slims.get(&key(s));
        let f = slim.map_or(f, |s| &s.face);
        let Some(im) = o.images().get(&key(f.as_shape())) else { return Ok(Some(vec![s.clone()])) };
        let mut v = vec![];
        for p in im {
            let p = o.shapes_sd().get(&key(p)).unwrap_or(p);
            let (turn, bad) = tools::is_split_to_reverse_face(&Face::from_shape_unchecked(p.clone()), f, &mut context);
            if bad != 0 { return Ok(None); }
            v.push(if turn { p.oriented(p.orientation().reverse()) } else { p.clone() });
        }
        if let Some(s) = slim && !s.back(&v)? { return Ok(None); }
        fate.insert(key(s), v.clone());
        Ok(Some(v))
    };
    let mut pieces = |v: &mut dyn Iterator<Item = &Face>| -> Res<Option<Vec<(Shape, Vec<(Shape, bool)>)>>> {
        let mut out = vec![];
        for f in v {
            let Some(p) = split(f)? else { return Ok(None) };
            for p in p { if !p.is_same(f.as_shape()) { swept(&p)?; } let Some(e) = around(&p) else { return Ok(None) }; out.push((p, e)); }
        }
        Ok(Some(out))
    };
    let (Some(ours), Some(theirs)) = (pieces(&mut touched.iter().map(|i| &a.parts.faces[*i]))?, pieces(&mut b.iter().flat_map(|b| &b.parts.faces))?) else { return no("a piece of a face has no clear side") };
    for e in a.parts.edges.iter().map(|e| &e.edge).filter(|e| o.images().contains_key(&key(e.as_shape()))).chain(b.iter().flat_map(|b| b.parts.edges.iter().map(|e| &e.edge))) {
        let Some(im) = o.images().get(&key(e.as_shape())) else { continue };
        fate.insert(key(e.as_shape()), im.iter().map(|p| o.shapes_sd().get(&key(p)).unwrap_or(p).clone()).collect());
    }

    // Edges of the large body with one of its untouched faces beside them.
    let mut is_near = vec![false; info.len()];
    touched.iter().for_each(|i| is_near[*i] = true);
    let rim = |near: &[bool]| -> HashMap<ShapeKey, (usize, bool)> {
        a.parts.edges.iter().filter_map(|e| match &e.sides[..] { [x, y] if near[x.face] != near[y.face] => { let far = if near[x.face] { y } else { x }; Some((key(e.edge.as_shape()), (far.face, far.reversed))) } _ => None }).collect()
    };
    let outer = rim(&is_near);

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
        let u = match outer.get(k) { Some((_, true)) => (u.0, u.1 + 1), Some(_) => (u.0 + 1, u.1), None => *u };
        if u != (1, 1) { return no("the pieces do not close"); }
    }

    let from: Vec<&Body> = std::iter::once(a).chain(b.iter().copied()).collect();
    let mut fate = Fate(fate);
    let plain = trace(compound(kept.into_iter().map(|p| p.0))?, &from, &mut fate, cx.feature);
    // Merging may need some of the untouched faces after all.
    let mut more: Vec<usize> = vec![];
    for _ in 0..4 {
        let part = if more.is_empty() { plain.clone() } else { with(&plain, a, &more)? };
        let far = rim(&is_near).into_iter().map(|(k, f)| (k, f.0)).collect();
        // Corners of the untouched faces, which bodies may also have in common where they touch in a point only.
        let fixed = a.parts.edges.iter().filter(|e| !e.sides.iter().any(|s| is_near[s.face])).flat_map(|e| children(e.edge.as_shape())).map(ShapeKey).collect();
        match merge_near(&part, &far, fixed)? {
            Ok(n) => return finish(a, &is_near, &n),
            Err(want) => {
                let old = more.len();
                for i in want { if !std::mem::replace(&mut is_near[i], true) { more.push(i); } }
                if more.len() == old { return no("the faces cannot be merged alone"); }
            }
        }
    }
    no("too many faces take part")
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

/// The untouched faces and the new ones as one solid.
fn finish(a: &Body, near: &[bool], new: &Body) -> Res<Option<Body>> {
    let shell = Builder.make_shell();
    for f in a.parts.faces.iter().zip(near).filter(|f| !f.1).map(|f| f.0).chain(&new.parts.faces) { Builder.add(shell.as_shape(), f.as_shape()).because(WHAT)?; }
    shell.as_shape().set_closed(true);
    let solid = Builder.make_solid();
    Builder.add(solid.as_shape(), shell.as_shape()).because(WHAT)?;
    let shape = solid.into_shape();
    let parts = Parts::of(&shape);
    if parts.open_edges() > 0 { note("only near faces", &"the result has open edges"); return Ok(None); }
    // It may have come apart, or hold a hollow now.
    let mut beside = vec![vec![]; parts.faces.len()];
    for e in &parts.edges { let (x, y) = (e.sides[0].face, e.sides[1].face); beside[x].push(y); beside[y].push(x); }
    let (mut seen, mut todo, mut n) = (vec![false; beside.len()], vec![0], 0);
    seen[0] = true;
    while let Some(i) = todo.pop() { n += 1; for j in &beside[i] { if !std::mem::replace(&mut seen[*j], true) { todo.push(*j); } } }
    if n < beside.len() { note("only near faces", &"the result is not in one piece"); return Ok(None); }
    let (f, e) = tags(&parts, [new, a])?;
    let faces: HashMap<ShapeKey, usize> = a.parts.faces.iter().enumerate().map(|(i, f)| (key(f.as_shape()), i)).collect();
    let edges: HashMap<ShapeKey, usize> = a.parts.edges.iter().enumerate().map(|(i, e)| (key(e.edge.as_shape()), i)).collect();
    let was = Carried { from: a.clone(), faces: parts.faces.iter().map(|f| faces.get(&key(f.as_shape())).copied().filter(|i| a.parts.faces[*i].orientation() == f.orientation())).collect(), edges: parts.edges.iter().map(|e| edges.get(&key(e.edge.as_shape())).copied()).collect() };
    let carry = was.of(&parts);
    Ok(Some(Body::new(shape, parts, f, e).carrying(carry)))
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
                    assert!(crate::ask::check(&n).unwrap().is_empty(), "seed {seed} step {i}");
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
}
