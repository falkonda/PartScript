//! Holes, pockets and blocks that a round or a chamfer has nothing to do with are set aside while it is made, and put back
//! afterwards. The port builds a corner where three rounds meet only between faces without holes, and it is quicker so.
use crate::body::{Body, Parts, Tags, children};
use crate::fail::{Explain, Res};
use crate::geom::{Curve, Surf, SurfKind, at};
use crate::measure::Skin;
use kern_math::{Aabb3, Vec2, Vec3};
use kern_script::kernel::{BoolOp, Chamfer, Ctx, KernelError};
use occt_classify::brep_class::FaceClassifier;
use occt_extrema2::brep_extrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::GeomCurve2d;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Orientation, Shape, top_exp};

const WHAT: &str = "what was set aside cannot be put back";

/// Names of lids, counted down from here.
const LID: u32 = u32::MAX - 100;

/// A loop of a face that was taken out of it.
struct Loop { face: usize, wire: usize, edges: Vec<usize> }

pub struct Aside<'a> {
    from: &'a Body,
    /// The body without them.
    pub plain: Body,
    /// Its edges as those of the whole body.
    edges: Vec<usize>,
    /// The same for its faces. A lid has a number that no face has.
    faces: Vec<usize>,
    loops: Vec<Loop>,
    /// Where the plain body stands on another part of the whole one, or opens into it. Lids close it there.
    lids: Vec<Loop>,
    /// It is a pocket, and the plain body is the block that fills it: what adds to one takes away from the other.
    pub turned: bool,
    /// The faces that were set aside, together with those they hang on to.
    off: Vec<Vec<usize>>,
}

/// Loops of a face that lie inside another one.
fn holes(b: &Body, f: usize) -> Res<Vec<usize>> {
    let face = b.face(f)?.oriented(Orientation::Forward);
    let wires = children(&face);
    if wires.len() < 2 { return Ok(vec![]); }
    let reach = |w: &Shape| -> Option<f64> {
        let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for e in children(w) {
            let (c, a, z, _) = bt::curve_on_surface(&Edge::from_shape_unchecked(e), &face);
            let c = c?;
            for k in 0..=8 { let p = c.d0(a + (z - a) * f64::from(k) / 8.0).ok()?; (lo, hi) = (Vec2::new(lo.x.min(p.x()), lo.y.min(p.y())), Vec2::new(hi.x.max(p.x()), hi.y.max(p.y()))); }
        }
        Some((hi.x - lo.x) * (hi.y - lo.y))
    };
    let all = wires.iter().map(reach).collect::<Option<Vec<_>>>().because(WHAT)?;
    let most = (0..all.len()).max_by(|a, b| all[*a].total_cmp(&all[*b])).because(WHAT)?;
    Ok((0..all.len()).filter(|k| *k != most).collect())
}

/// The other side of a hole in a face: what closes the thing that stands there, or the pocket.
fn lid(b: &Body, l: &Loop) -> Res<Shape> {
    let face = b.face(l.face)?;
    let base = face.oriented(Orientation::Forward);
    let out = base.as_shape().empty_copied();
    Builder.add(&out, &children(&base).swap_remove(l.wire).reversed()).because(WHAT)?;
    Ok(out.oriented(face.as_shape().orientation()).reversed())
}

/// A solid of all these faces, one shell for those that hang together.
fn solid(faces: &[Shape]) -> Res<Shape> {
    let parts = Parts::of(&crate::body::compound(faces.iter().cloned())?);
    let (mut group, mut k) = ((0..parts.faces.len()).collect::<Vec<_>>(), 0);
    fn root(g: &mut [usize], mut i: usize) -> usize { while g[i] != i { g[i] = g[g[i]]; i = g[i]; } i }
    for e in &parts.edges { if let [a, b] = &e.sides[..] { let (a, b) = (root(&mut group, a.face), root(&mut group, b.face)); group[a] = b; } }
    let out = Builder.make_solid();
    let mut done = vec![false; group.len()];
    while k < group.len() {
        let r = root(&mut group, k);
        k += 1;
        if done[r] { continue; }
        done[r] = true;
        let shell = Builder.make_shell();
        for i in 0..group.len() { if root(&mut group, i) == r { Builder.add(shell.as_shape(), parts.faces[i].as_shape()).because(WHAT)?; } }
        shell.as_shape().set_closed(true);
        Builder.add(out.as_shape(), shell.as_shape()).because(WHAT)?;
    }
    Ok(out.into_shape())
}

fn apart(a: &Shape, b: &Shape) -> Res<bool> {
    let mut d = DistShapeShape::new(a, b, ExtFlag::Min, ExtAlgo::Grad, 1).because(WHAT)?;
    if !d.is_done() { d.perform().because(WHAT)?; }
    Ok(d.value().because(WHAT)? > 1e-6)
}

fn start(e: &Edge) -> Vec3 { at(&bt::pnt(&top_exp::vertices(e, false).0)) }

impl<'a> Aside<'a> {
    /// Sets aside what these edges have nothing to do with; none if there is no such thing.
    pub fn of(b: &'a Body, edges: &[usize]) -> Res<Option<Self>> {
        if b.sheet { return Ok(None); }
        let (parts, n) = (&b.parts, b.parts.faces.len());
        let holes = (0..n).map(|f| holes(b, f)).collect::<Res<Vec<_>>>()?;
        let inner = |e: usize| parts.edges[e].sides.iter().any(|s| holes[s.face].contains(&s.wire));
        // the faces that hang together without going through a hole
        let mut next = vec![vec![]; n];
        for (i, e) in parts.edges.iter().enumerate() { if let [x, y] = &e.sides[..] && !inner(i) { next[x.face].push(y.face); next[y.face].push(x.face); } }
        let grow = |from: Vec<usize>, on: &mut Vec<bool>, next: &[Vec<usize>]| { let (mut todo, mut out) = (from, vec![]); while let Some(f) = todo.pop() { if !on[f] { on[f] = true; out.push(f); todo.extend(&next[f]); } } out };
        let mut stay = vec![false; n];
        grow(edges.iter().filter_map(|e| parts.edges.get(*e)).flat_map(|e| e.sides.iter().map(|s| s.face)).collect(), &mut stay, &next);
        if stay.iter().all(|s| *s) { return Ok(None); }
        // the loops that lead to the others
        let (mut loops, mut lids): (Vec<Loop>, Vec<Loop>) = (vec![], vec![]);
        for (i, e) in parts.edges.iter().enumerate() {
            let [x, y] = &e.sides[..] else { return Ok(None) };
            let (s, o) = match (stay[x.face], stay[y.face]) { (true, false) => (x, y), (false, true) => (y, x), _ => continue };
            let (list, s) = if holes[s.face].contains(&s.wire) { (&mut loops, s) } else { (&mut lids, o) };
            if !holes[s.face].contains(&s.wire) { return Ok(None); }
            match list.iter_mut().find(|l| (l.face, l.wire) == (s.face, s.wire)) { Some(l) => l.edges.push(i), None => list.push(Loop { face: s.face, wire: s.wire, edges: vec![i] }) }
        }
        // a loop goes as a whole or not at all
        for (i, e) in parts.edges.iter().enumerate() { for s in &e.sides { if loops.iter().chain(&lids).any(|l| (l.face, l.wire) == (s.face, s.wire) && !l.edges.contains(&i)) { return Ok(None); } } }
        let mut seen = stay.clone();
        // (a block may stand on another one)
        for e in &parts.edges { if let [x, y] = &e.sides[..] && !stay[x.face] && !stay[y.face] { next[x.face].push(y.face); next[y.face].push(x.face); } }
        let off: Vec<Vec<usize>> = (0..n).filter_map(|f| { let v = grow(vec![f], &mut seen, &next); (!v.is_empty()).then_some(v) }).collect();

        let faces: Vec<usize> = (0..n).filter(|f| stay[*f]).collect();
        for l in &lids { if !matches!(Surf::of(b.face(l.face)?)?.kind, SurfKind::Plane) { return Ok(None); } }
        let mut made = faces.iter().map(|f| {
            let face = b.face(*f)?;
            let gone: Vec<usize> = loops.iter().filter(|l| l.face == *f).map(|l| l.wire).collect();
            if gone.is_empty() { return Ok(face.as_shape().clone()); }
            let base = face.oriented(Orientation::Forward);
            let out = base.as_shape().empty_copied();
            for (k, w) in children(&base).iter().enumerate() { if !gone.contains(&k) { Builder.add(&out, w).because(WHAT)?; } }
            Ok(out.oriented(face.as_shape().orientation()))
        }).collect::<Res<Vec<_>>>()?;
        for l in &lids { made.push(lid(b, l)?); }
        let mut shape = solid(&made)?;
        let turned = !lids.is_empty() && Body::made(shape.clone(), 0).mass()?.volume < 0.0;
        if turned { shape = solid(&made.iter().map(Shape::reversed).collect::<Vec<_>>())?; }
        let parts = Parts::of(&shape);
        // the shells may have put them into another order
        let whole = b.parts.edge_index();
        let edges = parts.edges.iter().map(|e| whole.get(e.edge.as_shape())).collect::<Option<Vec<_>>>().because(WHAT)?;
        let order = parts.faces.iter().map(|f| made.iter().position(|m| m.is_same(f.as_shape())).map(|k| faces.get(k).copied().unwrap_or(n + k - faces.len()))).collect::<Option<Vec<_>>>().because(WHAT)?;
        let (f, e) = (order.iter().map(|f| b.face_tags.get(*f).cloned().unwrap_or_else(|| vec![LID - (*f - n) as u32])).collect(), edges.iter().map(|e| b.edge_tags[*e].clone()).collect());
        let plain = Body::new(shape, parts, f, e);
        let carry = plain.same_as(b).of(&plain.parts);
        let plain = plain.carrying(carry);
        if plain.parts.open_edges() > 0 { return Ok(None); }
        Ok(Some(Self { from: b, plain, edges, faces: order, loops, lids, turned, off }))
    }

    /// A chamfer of the whole body for the plain one.
    pub fn bevel(&self, c: &Chamfer) -> Option<Chamfer> { Some(Chamfer { face: match c.face { Some(f) => Some(self.faces.iter().position(|g| *g == f)?), None => None }, ..*c }) }
    pub fn tell(&self, k: &mut crate::again::Key, c: &Chamfer) { k.num(c.d1).num(c.d2).int(self.bevel(c).and_then(|c| c.face).map_or(0, |f| f + 1)); }
    pub fn edge(&self, i: usize) -> Option<usize> { self.edges.iter().position(|e| *e == i) }

    /// What fills a hole or a pocket that was set aside. None for a block, or for a hollow without a way out.
    fn plug(&self, v: &[usize]) -> Res<Option<Body>> {
        let b = self.from;
        let mut faces: Vec<(Shape, Tags)> = v.iter().map(|f| Ok((b.face(*f)?.as_shape().reversed(), b.face_tags[*f].clone()))).collect::<Res<_>>()?;
        for l in self.loops.iter().filter(|l| self.leads(l, v)) {
            if !matches!(Surf::of(b.face(l.face)?)?.kind, SurfKind::Plane) { return Ok(None); }
            faces.push((lid(b, l)?.reversed(), b.face_tags[l.face].clone()));
        }
        if faces.len() == v.len() { return Ok(None); }
        let p = whole(&faces, &[b], &Tags::clone)?;
        Ok((p.parts.open_edges() == 0 && p.mass()?.volume > 0.0).then_some(p))
    }

    /// Whether a loop leads to one of these faces.
    fn leads(&self, l: &Loop, v: &[usize]) -> bool { self.from.parts.edges[l.edges[0]].sides.iter().any(|s| v.contains(&s.face)) }

    /// Where a loop belongs now.
    fn home(&self, n: &Body, l: &Loop) -> Res<Option<usize>> {
        let b = self.from;
        let was = Surf::of(b.face(l.face)?)?;
        let p = start(b.edge(l.edges[0])?);
        let info = n.faces()?;
        for (i, f) in n.parts.faces.iter().enumerate() {
            // (the box of a free surface goes by places on it)
            let x = info[i].bounds;
            if !x.inflate(1e-5 + 1e-2 * x.size().norm()).contains(p) { continue; }
            let s = Skin::of(f)?;
            if !s.surf.same(&was) && !matches!(was.kind, SurfKind::Other) { continue; }
            let uv = s.foot(p);
            if s.surf.d0(uv.x, uv.y).dist(p) < 1e-6 && s.holds_by(uv, 1e-7, &mut FaceClassifier::new()) { return Ok(Some(i)); }
        }
        Ok(None)
    }

    /// Whether nothing of these faces is in the way of the new ones of the body.
    fn clear(&self, n: &Body, v: &[usize], feature: u32) -> Res<bool> {
        let b = self.from;
        let (old, new) = (b.faces()?, n.faces()?);
        let mut hangs = !self.lids.is_empty() && self.lids.iter().any(|l| v.contains(&l.face));
        for l in self.loops.iter().filter(|l| self.leads(l, v)) {
            hangs = true;
            let Some(to) = self.home(n, l)? else { return Ok(false) };
            // the border of its face must not come near
            let around = n.parts.edges.iter().filter(|e| e.sides.iter().any(|s| s.face == to)).map(|e| &e.edge);
            if !free(around, l.edges.iter().map(|i| &b.parts.edges[*i].edge))? { return Ok(false); }
        }
        for f in v {
            // (the plain body stands on this one)
            if self.lids.iter().any(|l| l.face == *f) { continue; }
            let x = old[*f].bounds.inflate(1e-5);
            for (i, g) in new.iter().enumerate() { if n.face_tags[i].contains(&feature) && g.bounds.intersects(&x) && !apart(n.face(i)?.as_shape(), b.face(*f)?.as_shape())? { return Ok(false); } }
        }
        if hangs { return Ok(true); }
        // a hollow without a way out
        let e = b.parts.edges.iter().find(|e| e.sides.iter().any(|s| v.contains(&s.face))).because(WHAT)?;
        crate::ask::contains(n, start(&e.edge))
    }

    /// Puts everything back into what became of the plain body, whose new faces belong to `feature`. Holes that the new faces run
    /// into are cut once more. `true` if so. An error if something else is in the way.
    pub fn back(&self, cx: &Ctx, n: &Body, feature: u32) -> Res<(Body, bool)> {
        let mut plugs = vec![];
        let mut off: Vec<&Vec<usize>> = vec![];
        for v in &self.off { if self.clear(n, v, feature)? { off.push(v); } else { plugs.push(self.plug(v)?.filter(|_| self.lids.is_empty()).because("a round reaches something that is not a hole")?); } }
        let n = self.put(n, &off)?;
        if plugs.is_empty() {
            // nothing else may have changed
            let v = |b: &Body| Ok::<_, KernelError>(b.mass()?.volume);
            let (x, y) = (v(&n.1)? - v(self.from)?, (v(&n.0)? - v(&self.plain)?) * if self.turned { -1.0 } else { 1.0 });
            return if (x - y).abs() > 1e-9 * v(&self.plain)?.max(v(self.from)?) { Err(KernelError::failed(WHAT)) } else { Ok((n.1, false)) };
        }
        let mut v = crate::boolean::boolean(cx, BoolOp::Difference, &[&n.1], &plugs.iter().collect::<Vec<_>>())?;
        if v.len() == 1 { Ok((v.remove(0), true)) } else { Err(KernelError::failed("a round takes the body apart")) }
    }

    fn put<'b>(&self, n: &'b Body, off: &[&Vec<usize>]) -> Res<(&'b Body, Body)> {
        let b = self.from;
        let mut more: Vec<Vec<Shape>> = vec![vec![]; n.parts.faces.len()];
        for l in self.loops.iter().filter(|l| off.iter().any(|v| self.leads(l, v))) {
            let (face, to) = (b.face(l.face)?, self.home(n, l)?.because(WHAT)?);
            let on = n.face(to)?;
            if !matches!(Surf::of(face)?.kind, SurfKind::Plane) { for i in &l.edges { bt::curve_on_surface(b.edge(*i)?, on).0.because(WHAT)?; } }
            let wire = children(&face.oriented(Orientation::Forward)).swap_remove(l.wire);
            more[to].push(if (on.as_shape().orientation() == face.as_shape().orientation()) != self.turned { wire } else { wire.reversed() });
        }
        // the holes that the lids closed have the form of the lids now
        let mut open: Vec<(usize, usize, Shape)> = vec![];
        let is_lid = |i: usize| (0..self.lids.len()).find(|k| n.face_tags[i].first() == Some(&(LID - *k as u32)));
        // what touched a lid touched the face that it stands for
        let real = |t: &Tags| -> Tags { let mut v: Tags = vec![]; for t in t { let k = (LID - self.lids.len().min(100) as u32..=LID).contains(t).then(|| (LID - t) as usize).filter(|k| *k < self.lids.len()); for t in k.map_or(std::slice::from_ref(t), |k| &b.face_tags[self.lids[k].face][..]) { if !v.contains(t) { v.push(*t); } } } v };
        for i in 0..n.parts.faces.len() {
            let Some(k) = is_lid(i) else { continue };
            let (l, f) = (&self.lids[k], n.face(i)?);
            let face = b.face(l.face)?;
            let [wire] = &children(&f.oriented(Orientation::Forward))[..] else { return Err(KernelError::failed(WHAT)) };
            if open.iter().any(|o| (o.0, o.1) == (l.face, l.wire)) || !Surf::of(f)?.same(&Surf::of(face)?) { return Err(KernelError::failed(WHAT)); }
            let whole = b.parts.edge_index();
            let new: Vec<&Edge> = n.parts.edges.iter().filter(|e| e.sides.iter().any(|s| s.face == i) && whole.get(e.edge.as_shape()).is_none()).map(|e| &e.edge).collect();
            let others = b.parts.edges.iter().filter(|e| e.sides.iter().any(|s| s.face == l.face && s.wire != l.wire)).map(|e| &e.edge);
            if !new.is_empty() && !free(new.into_iter(), others)? { return Err(KernelError::failed("a round reaches the next edge")); }
            open.push((l.face, l.wire, if (f.as_shape().orientation() == face.as_shape().orientation()) != self.turned { wire.clone() } else { wire.reversed() }));
        }
        if open.len() != self.lids.len() { return Err(KernelError::failed(WHAT)); }
        let with = |f: &Shape, wires: &[Shape]| -> Res<Shape> {
            let out = f.oriented(Orientation::Forward).empty_copied();
            for w in wires { Builder.add(&out, w).because(WHAT)?; }
            Ok(out.oriented(f.orientation()))
        };
        let mut faces: Vec<(Shape, Tags)> = vec![];
        for (i, f) in n.parts.faces.iter().enumerate() {
            if is_lid(i).is_some() { continue; }
            let f = f.as_shape();
            let f = if more[i].is_empty() { f.clone() } else { with(f, &[children(&f.oriented(Orientation::Forward)), more[i].clone()].concat())? };
            faces.push((if self.turned { f.reversed() } else { f }, real(&n.face_tags[i])));
        }
        for f in off.iter().flat_map(|v| v.iter()) {
            let face = b.face(*f)?.as_shape();
            let mut wires = children(&face.oriented(Orientation::Forward));
            let mut same = true;
            for (_, k, w) in open.iter().filter(|o| o.0 == *f) { (wires[*k], same) = (w.clone(), false); }
            faces.push((if same { face.clone() } else { with(face, &wires)? }, b.face_tags[*f].clone()));
        }
        let all = whole(&faces, &[n, b], &real)?;
        let carry = all.same_as(b).of(&all.parts);
        Ok((n, all.carrying(carry)))
    }
}

/// The body of all these faces. Its edges come from the others, and `real` tells whose they are.
fn whole(faces: &[(Shape, Tags)], from: &[&Body], real: &dyn Fn(&Tags) -> Tags) -> Res<Body> {
    let shape = solid(&faces.iter().map(|f| f.0.clone()).collect::<Vec<_>>())?;
    let parts = Parts::of(&shape);
    let list = crate::body::Index::new(faces.iter().map(|f| &f.0));
    let known: Vec<_> = from.iter().map(|b| (b, b.parts.edge_index())).collect();
    let f = parts.faces.iter().map(|f| list.get(f.as_shape()).map(|k| faces[k].1.clone())).collect::<Option<Vec<_>>>().because(WHAT)?;
    let e = parts.edges.iter().map(|e| known.iter().find_map(|(b, k)| k.get(e.edge.as_shape()).map(|k| real(&b.edge_tags[k])))).collect::<Option<Vec<_>>>().because(WHAT)?;
    Ok(Body::new(shape, parts, f, e))
}

/// Whether two sets of edges keep away from each other.
fn free<'e>(a: impl Iterator<Item = &'e Edge>, b: impl Iterator<Item = &'e Edge>) -> Res<bool> {
    let with = |e: &'e Edge| (e, Curve::of(e).map(|c| c.bounds().inflate(1e-5)));
    let b: Vec<_> = b.map(with).collect();
    let all = b.iter().fold(Aabb3::EMPTY, |x, e| e.1.map_or(x, |b| x.union(b)));
    for (e, x) in a.map(with) {
        if x.is_some_and(|x| !x.intersects(&all)) { continue; }
        for (o, y) in &b { if let (Some(x), Some(y)) = (x, y) && !x.intersects(y) { continue; } if !apart(e.as_shape(), o.as_shape())? { return Ok(false); } }
    }
    Ok(true)
}
