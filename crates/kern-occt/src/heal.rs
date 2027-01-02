//! Takes faces away and lets the ones around them grow until the body is closed again, or puts another surface in their
//! place.
//!
//! The faces around the gap go on as sheets, and all sheets and faces together cut space into cells. A cell is full or
//! empty. Where a full cell meets an empty one there is a face of the new body, and that is only allowed on a face that
//! stays or on a sheet, each with the material on its own side, never on a face that is taken away. Of all ways to fill the
//! cells that keep to this, the one is taken that changes the least volume. That is a smallest cut through a network, so it
//! is found for sure, and rounds, bosses, holes and whole groups of them need no rules of their own.
use crate::body::{Body, all, children};
use crate::boolean::{History, trace};
use crate::fail::{Explain, Res, note};
use crate::geom::{Curve, Surf, SurfKind, dir, pnt};
use crate::grow::place;
use crate::measure::Skin;
use kern_math::{Aabb3, Vec2, Vec3};
use kern_script::kernel::{Ctx, KernelError};
use occt_bop::ShapeKey;
use occt_bop::bopalgo::{Builder as Splitter, BuilderSolid};
use occt_brepbuilder::MakeFace;
use occt_classify::brep_class::FaceClassifier;
use occt_geom::{GeomSurface, HSurface, Surface};
use occt_gp::Pnt2d;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Face, Orientation, Shape, ShapeEnum, State};
use std::collections::{HashMap, VecDeque};
use std::f64::consts::{FRAC_PI_2, TAU};

pub const WHAT: &str = "the faces around cannot close the gap";

/// A surface that goes on beyond a face, with the side the material is on: `turned` as for a face.
struct Sheet { surf: Surf, turned: bool, raw: HSurface, /// The face it goes on from; none for a new one.
    of: Option<usize>, /// The old face a new one stands for.
    like: Option<usize>, /// It is a strip that is used as it is.
    strip: Option<Strip> }

impl Sheet {
    fn of(f: &Face, of: Option<usize>) -> Res<Self> {
        let raw = bt::surface_transformed(f).ok().flatten().because("a face has no surface")?;
        Ok(Self { surf: Surf::of(f)?, turned: f.as_shape().orientation() == Orientation::Reversed, raw, of, like: None, strip: None })
    }

    /// As far as it goes, or as far as the box needs.
    fn face(&self, b: &Aabb3) -> Option<Face> {
        if let Some(s) = &self.strip { return Some(s.face.clone()); }
        let a = &self.surf.at;
        let corners = (0..8).map(|i| Vec3::new(if i & 1 == 0 { b.min.x } else { b.max.x }, if i & 2 == 0 { b.min.y } else { b.max.y }, if i & 4 == 0 { b.min.z } else { b.max.z }));
        let span = |d: Vec3| corners.clone().map(|p| (p - a.o).dot(d)).fold((f64::INFINITY, f64::NEG_INFINITY), |s, x| (s.0.min(x), s.1.max(x)));
        let [u0, u1, v0, v1] = match self.surf.kind {
            SurfKind::Plane => { let (u, v) = (span(a.x), span(a.y)); [u.0, u.1, v.0, v.1] }
            SurfKind::Cylinder { .. } => { let v = span(a.z); [0.0, TAU, v.0, v.1] }
            SurfKind::Cone { r, sin, cos } => {
                let (v, tip) = (span(a.z), -r / sin);
                let (lo, hi) = (v.0 / cos, v.1 / cos);
                let (lo, hi) = if tip < 0.0 { (lo.max(tip), hi.max(tip + 1e-3)) } else { (lo.min(tip - 1e-3), hi.min(tip)) };
                [0.0, TAU, lo, hi]
            }
            SurfKind::Sphere { .. } => [0.0, TAU, -FRAC_PI_2, FRAC_PI_2],
            SurfKind::Torus { .. } => [0.0, TAU, 0.0, TAU],
            SurfKind::Other => {
                let (u0, u1, v0, v1) = self.raw.bounds();
                // An upright wall of any form goes on along its lines.
                let far = |x: f64| x.abs() > 1e50;
                let v = if far(v0) || far(v1) { let d = self.surf.d1(if far(u0) { 0.0 } else { u0 }, 0.0); let s = corners.clone().map(|p| (p - d.0).dot(d.2) / d.2.norm2()).fold((f64::INFINITY, f64::NEG_INFINITY), |s, x| (s.0.min(x), s.1.max(x))); [s.0, s.1] } else { [v0, v1] };
                if far(u0) || far(u1) { return None; }
                [u0, u1, v[0], v[1]]
            }
        };
        if !(u1 - u0 > 1e-9 && v1 - v0 > 1e-9) { return None; }
        MakeFace::surface_bounds(&self.raw, u0, u1, v0, v1, 1e-7).ok()?.face_result().ok().cloned()
    }

    /// The way out of the material beside a place on it.
    fn out(&self, p: Vec3, near: Vec2) -> Option<Vec3> { let w = place(&self.surf, p, near); self.surf.normal(w.x, w.y).map(|n| if self.turned { -n } else { n }) }
}

/// A place inside a face, with its parameters and the normal of the surface there.
pub fn middle(f: &Face) -> Option<(Vec3, Vec2, Vec3)> {
    let f = f.oriented(Orientation::Forward);
    let s = Skin::of(&f).ok()?;
    let [u0, u1, v0, v1] = if matches!(s.surf.kind, SurfKind::Plane) {
        // From the plane itself, because a flat face keeps no parameters of its edges.
        all(f.as_shape(), ShapeEnum::Edge).into_iter().filter_map(|e| Curve::of(&Edge::from_shape_unchecked(e))).flat_map(|c| (0..=16).map(move |i| c.d0(c.a + (c.b - c.a) * i as f64 / 16.0)))
            .map(|p| place(&s.surf, p, Vec2::ZERO)).fold([f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY], |b, q| [b[0].min(q.x), b[1].max(q.x), b[2].min(q.y), b[3].max(q.y)])
    } else { s.uv() };
    let mut c = FaceClassifier::new();
    let tries = [2usize, 5, 9, 17, 41];
    for n in tries {
        for i in 1..n { for j in 1..n {
            let q = Vec2::new(u0 + (u1 - u0) * i as f64 / n as f64, v0 + (v1 - v0) * j as f64 / n as f64);
            if c.perform(&f, &Pnt2d::new(q.x, q.y), 1e-7, false, 0.1).is_ok() && matches!(c.state(), State::In) && let Some(normal) = s.surf.normal(q.x, q.y) { return Some((s.surf.d0(q.x, q.y), q, normal)); }
        } }
    }
    None
}

/// Which side may be full where this piece is a face of the new body: behind it, seen along its normal, or before it.
#[derive(Clone, Copy, Default, Debug)]
struct May { behind: bool, before: bool }

/// A piece of a face between two cells.
struct Piece { face: Shape, behind: usize, before: usize, may: May, /// It is on the skin of the old body.
    skin: bool, area_of: Vec<usize>, sheets: Vec<usize> }

/// Flow from the full side to the empty one, as large as it can be. What can still be reached from the full side is full.
struct Net { to: Vec<usize>, left: Vec<f64>, at: Vec<Vec<usize>> }
impl Net {
    fn new(n: usize) -> Self { Self { to: vec![], left: vec![], at: vec![vec![]; n] } }
    fn add(&mut self, a: usize, b: usize, c: f64) {
        if a == b { return; }
        for (x, y, c) in [(a, b, c), (b, a, 0.0)] { self.at[x].push(self.to.len()); self.to.push(y); self.left.push(c); }
    }
    fn full(&mut self, s: usize, t: usize) -> Vec<bool> {
        loop {
            let mut from = vec![usize::MAX; self.at.len()];
            let mut seen = vec![false; self.at.len()];
            seen[s] = true;
            let mut open = VecDeque::from([s]);
            while let Some(x) = open.pop_front() {
                for e in &self.at[x] { let y = self.to[*e]; if !seen[y] && self.left[*e] > 1e-12 { (seen[y], from[y]) = (true, *e); open.push_back(y); } }
            }
            if !seen[t] { return seen; }
            let (mut x, mut most) = (t, f64::INFINITY);
            while x != s { let e = from[x]; most = most.min(self.left[e]); x = self.to[e ^ 1]; }
            // Only what must not be crossed is without limit, and then there is no way at all.
            if most > 1e100 { return seen; }
            x = t;
            while x != s { let e = from[x]; self.left[e] -= most; self.left[e ^ 1] += most; x = self.to[e ^ 1]; }
        }
    }
}

const NEVER: f64 = 1e200;

struct Split<'a> { gf: &'a Splitter, /// Pieces that are in the result, and how they stand there.
    on: HashMap<ShapeKey, Shape>, /// Pieces of sheets, for the faces they go on from.
    more: Vec<(Shape, Vec<Shape>)> }
impl History for Split<'_> {
    fn modified(&mut self, s: &Shape) -> Vec<Shape> {
        let mut v: Vec<Shape> = self.gf.modified(s).iter().filter_map(|x| if x.shape_type() == ShapeEnum::Face { self.on.get(&ShapeKey(x.clone())).cloned() } else { Some(x.clone()) }).collect();
        if let Some(m) = self.more.iter().find(|m| m.0.is_same(s)) { for x in &m.1 { if !v.iter().any(|y| y.is_same(x)) { v.push(x.clone()); } } }
        v
    }
    fn deleted(&mut self, s: &Shape) -> bool { self.gf.is_deleted(s) }
}

/// A surface that takes the place of faces. It looks the way they did, or as the one that it is `like`, whose name it takes over.
pub struct New { pub face: Face, pub like: Option<usize> }

/// A new face that is as large as it has to be, and turned so that it looks out of the material.
#[derive(Clone)]
pub struct Strip { pub face: Face, /// It takes away what is before it, or else fills up what is behind it.
    pub cuts: bool, /// Where it has to become a face of the body.
    pub here: std::sync::Arc<dyn Fn(Vec3) -> bool + Send + Sync>, /// How far across it a place lies, from 0 to 1.
    pub across: std::sync::Arc<dyn Fn(Vec3) -> f64 + Send + Sync> }

/// The body without the faces `gone`. `new` are surfaces that may take their place. With `grows` nothing that was full becomes empty, or
/// the other way round.
pub fn heal(cx: &Ctx, b: &Body, gone: &[usize], new: &[New], grows: Option<bool>) -> Res<Vec<Body>> { healed(cx, b, gone, new, &[], &[], grows) }

/// The body with `strips` in the place of the faces `gone`, or of all that they cover if none are given. The faces `beside` may go on.
pub fn strips(cx: &Ctx, b: &Body, gone: &[usize], strips: &[Strip], beside: &[usize]) -> Res<Vec<Body>> { healed(cx, b, gone, &[], strips, beside, strips.first().map(|s| !s.cuts)) }

fn healed(cx: &Ctx, b: &Body, gone: &[usize], new: &[New], strips: &[Strip], beside: &[usize], grows: Option<bool>) -> Res<Vec<Body>> {
    let n = b.parts.faces.len();
    let mut off = vec![false; n];
    for i in gone { *off.get_mut(*i).because("internal error: no such face")? = true; }
    if off.iter().all(|x| *x) { return Err(KernelError::failed("no face would be left")); }
    let mut around: Vec<usize> = vec![];
    for e in &b.parts.edges {
        let [x, y] = &e.sides[..] else { continue };
        for (x, y) in [(x.face, y.face), (y.face, x.face)] { if off[x] && !off[y] && !around.contains(&y) { around.push(y); } }
    }
    let (room, mut more) = (b.bounds()?, beside.to_vec());
    // what cannot go on is only needed beside a gap
    more.retain(|i| b.face(*i).ok().and_then(|f| Sheet::of(f, None).ok()).is_some_and(|s| s.face(&room).is_some()));
    for i in &more { if !off[*i] && !around.contains(i) { around.push(*i); } }
    around.sort_unstable();
    let mut sheets: Vec<Sheet> = vec![];
    for i in &around {
        let s = Sheet::of(b.face(*i)?, Some(*i))?;
        if !sheets.iter().any(|t| t.surf.same(&s.surf) && t.surf.faces_like(&s.surf, t.turned != s.turned)) { sheets.push(s); }
    }
    // a new face looks the way the old ones did
    let old: Vec<(Vec3, Vec3)> = if new.is_empty() { vec![] } else { gone.iter().filter_map(|i| { let f = b.face(*i).ok()?; let (p, _, n) = middle(f)?; Some((p, if f.as_shape().orientation() == Orientation::Reversed { -n } else { n })) }).collect() };
    for f in new {
        let mut s = Sheet::of(&f.face, None)?;
        if let Some(i) = f.like {
            (s.like, s.turned) = (Some(i), b.face(i)?.as_shape().orientation() == Orientation::Reversed);
            if !sheets.iter().any(|t| t.of.is_none() && t.surf.same(&s.surf) && t.surf.faces_like(&s.surf, t.turned != s.turned)) { sheets.push(s); }
            continue;
        }
        let along: f64 = old.iter().filter_map(|(p, n)| Some(s.out(*p, Vec2::ZERO)?.dot(*n))).sum();
        if along.abs() < 1e-6 { return Err(KernelError::failed("the new face stands upright on the old one").hint("choose a face that looks roughly the same way")); }
        if along < 0.0 { s.turned = !s.turned; }
        sheets.push(s);
    }
    for s in strips { sheets.push(Sheet { strip: Some(s.clone()), ..Sheet::of(&s.face, None)? }); }
    let whole = b.bounds()?;
    let near = gone.iter().filter_map(|i| b.faces().ok()?.get(*i).map(|f| f.bounds)).fold(Aabb3::EMPTY, |a, b| a.union(b));
    let near = strips.iter().filter_map(|s| Skin::of(&s.face).ok()).flat_map(|s| s.spots()).fold(near, |a, p| a.union(Aabb3 { min: p.1, max: p.1 }));
    let (small, large) = (near.size().norm(), whole.size().norm());
    let mut last: Option<KernelError> = None;
    // Every face that stays has to be seen in the end. Only a new face may swallow one, such as the wall of a step that
    // goes level, and only where it cannot be helped.
    for keep in if new.is_empty() && (strips.is_empty() || !gone.is_empty()) { &[true][..] } else { &[true, false] } {
        for room in [0.1 * small + 1e-3 * large, 2.0 * small + 1e-3 * large, 1.5 * large, 8.0 * large] {
            if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
            // where faces only moved, nothing but what lies beside them may be swallowed
            let keep: Vec<bool> = (0..n).map(|i| *keep || new.iter().any(|s| s.like.is_some()) && !around.contains(&i)).collect();
            match within(cx, b, &off, &sheets, &near.inflate(room), &keep, grows) { Ok(v) => return Ok(v), Err(e) => { note("heal", &(all_kept(&keep), room, &e.message)); if all_kept(&keep) { last = Some(e); } } }
        }
    }
    Err(last.unwrap_or_else(|| KernelError::failed(WHAT)))
}

fn all_kept(keep: &[bool]) -> bool { keep.iter().all(|k| *k) }

fn within(cx: &Ctx, b: &Body, off: &[bool], sheets: &[Sheet], room: &Aabb3, keep: &[bool], grows: Option<bool>) -> Res<Vec<Body>> {
    let n = b.parts.faces.len();
    let wide: Vec<Face> = sheets.iter().map(|s| s.face(room).because("a face around the gap cannot go on")).collect::<Res<_>>()?;
    let mut gf = Splitter::new();
    gf.set_non_destructive(true);
    gf.add_argument(b.shape.clone());
    for f in &wide { gf.add_argument(f.as_shape().clone()); }
    gf.perform();
    if gf.has_errors() || gf.shape().is_null() { note("heal split", gf.report()); return Err(KernelError::failed(WHAT)); }
    // which pieces came from where
    let mut from: HashMap<ShapeKey, (Vec<usize>, Vec<usize>)> = HashMap::new();
    let into = |s: &Shape| -> Vec<Shape> { let m = gf.modified(s); if m.is_empty() { vec![s.clone()] } else { m.to_vec() } };
    for (i, f) in b.parts.faces.iter().enumerate() { for x in into(f.as_shape()) { from.entry(ShapeKey(x)).or_default().0.push(i); } }
    for (k, f) in wide.iter().enumerate() { for x in into(f.as_shape()) { from.entry(ShapeKey(x)).or_default().1.push(k); } }
    let pieces = all(gf.shape(), ShapeEnum::Face);
    let mut bs = BuilderSolid::new();
    bs.set_shapes(pieces.iter().flat_map(|f| [f.oriented(Orientation::Forward), f.oriented(Orientation::Reversed)]).collect());
    bs.set_avoid_internal_shapes(true);
    bs.perform();
    if bs.has_errors() { note("heal cells", bs.report()); return Err(KernelError::failed(WHAT)); }
    // cell 0 is everything outside
    let mut cells: Vec<f64> = vec![0.0];
    let mut sides: HashMap<ShapeKey, [usize; 2]> = HashMap::new();
    for c in bs.areas() {
        let m = Body::made(c.clone(), 0).mass().map_or(0.0, |m| m.volume);
        if m <= 0.0 { continue; }
        let k = cells.len();
        cells.push(m);
        for sh in children(c) { for f in children(&sh) {
            // seen in the cell the normal of a forward face points out of it
            let back = (f.orientation() == Orientation::Reversed) != (sh.orientation() == Orientation::Reversed);
            sides.entry(ShapeKey(f)).or_default()[usize::from(back)] = k;
        } }
    }
    let mut list: Vec<Piece> = vec![];
    for f in &pieces {
        let Some([behind, before]) = sides.get(&ShapeKey(f.clone())).copied() else { continue };
        if behind == before { continue; }
        let (faces, on) = from.get(&ShapeKey(f.clone())).cloned().unwrap_or_default();
        let face = Face::from_shape_unchecked(f.oriented(Orientation::Forward));
        let (p, uv, normal) = middle(&face).because(WHAT)?;
        let mut may = May::default();
        let own: Vec<Sheet> = faces.iter().filter(|i| !off[**i]).map(|i| Sheet::of(&b.parts.faces[*i], None)).collect::<Res<_>>()?;
        for s in own.iter().chain(on.iter().map(|k| &sheets[*k])) { match s.out(p, uv).map(|o| o.dot(normal)) { Some(d) if d > 0.0 => may.behind = true, Some(_) => may.before = true, None => return Err(KernelError::failed(WHAT)) } }
        list.push(Piece { face: f.clone(), behind, before, may, skin: !faces.is_empty(), area_of: faces, sheets: on });
    }
    // what was full before: the skin lies between full and empty
    let mut was: Vec<Option<bool>> = vec![None; cells.len()];
    was[0] = Some(false);
    let mut open = vec![0];
    while let Some(c) = open.pop() {
        for p in list.iter().filter(|p| p.behind == c || p.before == c) {
            let o = if p.behind == c { p.before } else { p.behind };
            let v = was[c].is_some_and(|x| x != p.skin);
            match was[o] { None => { was[o] = Some(v); open.push(o); } Some(w) if w != v => { note("heal", &"a cell is both full and empty"); return Err(KernelError::failed(WHAT)); } _ => {} }
        }
    }
    let was: Vec<bool> = was.into_iter().map(|w| w.unwrap_or(false)).collect();
    // where a strip has to lie there is material behind it and none before it
    let mut forced: Vec<(usize, usize)> = vec![];
    let (mut whole, mut gaps) = (false, vec![]);
    for p in &list {
        let Some(s) = p.sheets.iter().find_map(|k| sheets[*k].strip.as_ref()) else { continue };
        if p.skin || was[p.behind] != was[p.before] { continue; }
        let Some((at, ..)) = middle(&Face::from_shape_unchecked(p.face.oriented(Orientation::Forward))) else { continue };
        if !(s.here)(at) { continue; }
        let way = if p.may.behind { (p.behind, p.before) } else { (p.before, p.behind) };
        if was[p.behind] != s.cuts { gaps.push(way); continue; }
        forced.push(way);
        let to: Vec<f64> = all(&p.face, ShapeEnum::Edge).into_iter().filter_map(|e| Curve::of(&Edge::from_shape_unchecked(e))).map(|c| (s.across)(c.d0(0.5 * (c.a + c.b)))).collect();
        whole |= to.iter().any(|x| *x < 1e-4) && to.iter().any(|x| *x > 1.0 - 1e-4);
    }
    // what is never whole has gaps to fill everywhere, such as a step that is deeper than the round
    let grows = if !whole && !gaps.is_empty() { forced.extend(gaps); None } else { grows };
    // faces that stay have to stay somewhere; where one would vanish, its largest piece is held
    let mut held: Vec<usize> = vec![];
    for _ in 0..12 {
        let (s, t) = (cells.len(), cells.len() + 1);
        let mut net = Net::new(cells.len() + 2);
        net.add(0, t, NEVER);
        for (c, m) in cells.iter().enumerate().skip(1) { if was[c] { net.add(s, c, if grows == Some(true) { NEVER } else { *m }); } else { net.add(c, t, if grows == Some(false) { NEVER } else { *m }); } }
        for p in &list {
            if !p.may.behind { net.add(p.behind, p.before, NEVER); }
            if !p.may.before { net.add(p.before, p.behind, NEVER); }
        }
        for h in &held { let p = &list[*h]; let (x, y) = if was[p.behind] { (p.behind, p.before) } else { (p.before, p.behind) }; net.add(s, x, NEVER); net.add(y, t, NEVER); }
        for (x, y) in &forced { net.add(s, *x, NEVER); net.add(*y, t, NEVER); }
        let full = net.full(s, t);
        if full[t] || full[0] { return Err(KernelError::failed(WHAT)); }
        let on: Vec<&Piece> = list.iter().filter(|p| full[p.behind] != full[p.before]).collect();
        let lost: Vec<usize> = (0..n).filter(|i| keep[*i] && !off[*i] && !on.iter().any(|p| p.area_of.contains(i))).collect();
        if !lost.is_empty() {
            let more: Vec<usize> = lost.iter().filter_map(|i| (0..list.len()).filter(|k| list[*k].area_of.contains(i) && !held.contains(k)).max_by(|x, y| { let a = |k: &usize| Body::made(list[*k].face.clone(), 0).mass().map_or(0.0, |m| m.area); a(x).total_cmp(&a(y)) })).collect();
            if more.is_empty() { return Err(KernelError::failed("a face beside the gap would vanish").hint("take it away as well, or choose other faces")); }
            held.extend(more);
            continue;
        }
        if let Some(k) = (0..sheets.len()).find(|k| sheets[*k].of.is_none() && !on.iter().any(|p| p.sheets.contains(k))) { note("heal", &("unused", k)); return Err(KernelError::failed("the new face does not meet the faces around the gap")); }
        return build(cx, b, &gf, &wide, sheets, &on, &full);
    }
    Err(KernelError::failed(WHAT))
}

/// A piece without the cuts that end inside it: a sheet that stops at the edge of the room leaves them behind.
fn clean(f: &Shape) -> Res<Shape> {
    let base = f.oriented(Orientation::Forward);
    let loose = |e: &Shape| matches!(e.orientation(), Orientation::Internal | Orientation::External);
    let wires = children(&base);
    if !wires.iter().any(|w| loose(w) || children(&w.oriented(Orientation::Forward)).iter().any(loose)) { return Ok(f.clone()); }
    let out = base.empty_copied();
    for w in wires.iter().filter(|w| !loose(w)) {
        let run: Vec<Shape> = children(&w.oriented(Orientation::Forward)).into_iter().filter(|e| !loose(e)).collect();
        if run.is_empty() { continue; }
        let made = w.oriented(Orientation::Forward).empty_copied();
        for e in &run { Builder.add(&made, e).because(WHAT)?; }
        made.set_closed(true);
        Builder.add(&out, &made.oriented(w.orientation())).because(WHAT)?;
    }
    Ok(out.oriented(f.orientation()))
}

fn build(cx: &Ctx, b: &Body, gf: &Splitter, wide: &[Face], sheets: &[Sheet], on: &[&Piece], full: &[bool]) -> Res<Vec<Body>> {
    let keys: HashMap<ShapeKey, Shape> = on.iter().map(|p| Ok((ShapeKey(p.face.clone()), clean(&p.face)?))).collect::<Res<_>>()?;
    let face = |p: &Piece| keys[&ShapeKey(p.face.clone())].clone();
    let mut bs = BuilderSolid::new();
    bs.set_shapes(on.iter().map(|p| face(p).oriented(if full[p.behind] { Orientation::Forward } else { Orientation::Reversed })).collect());
    bs.perform();
    if bs.has_errors() { note("heal build", bs.report()); return Err(KernelError::failed(WHAT)); }
    let mut more: Vec<(Shape, Vec<Shape>)> = vec![];
    for (k, s) in sheets.iter().enumerate() {
        let Some(i) = s.of.or(s.like) else { continue };
        let _ = &wide[k];
        more.push((b.parts.faces[i].as_shape().clone(), on.iter().filter(|p| p.sheets.contains(&k) && p.area_of.is_empty()).map(|p| face(p)).collect()));
    }
    let mut h = Split { gf, on: keys, more };
    let out: Vec<Body> = bs.areas().iter().map(|s| trace(s.clone(), &[b], &mut h, cx.feature)).collect();
    if out.is_empty() { return Err(KernelError::failed(WHAT)); }
    Ok(out)
}

/// A flat face through a frame, as wide as it needs to be.
pub fn flat(o: Vec3, z: Vec3) -> Res<Face> { plate(o, z, 1.0) }
pub fn plate(o: Vec3, z: Vec3, far: f64) -> Res<Face> {
    let s: HSurface = std::sync::Arc::new(Surface::Plane(occt_geom::Plane::new(occt_gp::Ax3::from_pnt_dir(pnt(o), dir(z)?))));
    MakeFace::surface_bounds(&s, -far, far, -far, far, 1e-7).ok().and_then(|f| f.face_result().ok().cloned()).because("a plane cannot be made")
}

/// A face that goes on as far as its surface does, or as far as the box needs. It has no side yet.
pub fn wide(f: &Face, room: &Aabb3) -> Option<Face> { Sheet::of(f, None).ok()?.face(room) }
