//! Cuts a body in two with a surface: a solid gets faces where it was cut, a surface gets edges. Both parts are kept, and told apart by
//! the side of the surface they lie on.
use crate::body::{Body, all};
use crate::boolean::{History, sheets, trace};
use crate::fail::{Explain, Res, guard, note};
use crate::geom::{Curve, Surf, at};
use crate::grow::place;
use crate::heal::middle;
use crate::merge::merge;
use crate::sweep::say;
use kern_math::{Vec2, Vec3};
use kern_script::kernel::{By, Ctx, KernelError};
use occt_bop::ShapeKey;
use occt_bop::bopalgo::{Builder as Splitter, BuilderSolid};
use occt_extrema2::brep_extrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_topo::{Edge, Face, Orientation, Shape, ShapeEnum};
use std::collections::{HashMap, HashSet};

const WHAT: &str = "the body cannot be split";

/// A face of the cutting surface, and the way it looks.
struct Blade { face: Face, surf: Surf, turned: bool }

impl Blade {
    fn of(f: &Face) -> Res<Self> { Ok(Self { surf: Surf::of(f)?, turned: f.as_shape().orientation() == Orientation::Reversed, face: f.clone() }) }
    fn normal(&self, p: Vec3) -> Option<Vec3> { let q = place(&self.surf, p, Vec2::ZERO); self.surf.normal(q.x, q.y).map(|n| if self.turned { -n } else { n }) }
}

struct Cut<'a>(&'a Splitter);
impl History for Cut<'_> {
    fn modified(&mut self, s: &Shape) -> Vec<Shape> { self.0.modified(s).to_vec() }
    fn deleted(&mut self, s: &Shape) -> bool { self.0.is_deleted(s) }
}

/// The parts behind a surface and those before it. What it does not touch is whole and lies on one of its sides.
pub fn split(cx: &Ctx, b: &Body, by: &By<'_, Body>) -> Res<[Vec<Body>; 2]> {
    guard(WHAT, || {
        let blades: Vec<Blade> = match by {
            By::Plane(f) => { let r = b.bounds()?; let far = r.size().norm() + (r.center() - f.origin()).norm() + 1.0; vec![Blade::of(&crate::heal::plate(f.origin(), f.z(), far)?)?] }
            By::Faces(o, i) => i.iter().map(|i| Blade::of(o.face(*i)?)).collect::<Res<_>>()?,
        };
        if blades.is_empty() { return Err(KernelError::failed("no surface is given to split with")); }
        let mut gf = Splitter::new();
        gf.set_non_destructive(true);
        gf.add_argument(b.shape.clone());
        for f in &blades { gf.add_argument(f.face.as_shape().clone()); }
        gf.perform();
        if gf.has_errors() || gf.shape().is_null() { note("split", gf.report()); return Err(KernelError::failed(WHAT)); }
        let into = |s: &Shape| -> Vec<Shape> { let m = gf.modified(s); if m.is_empty() { vec![s.clone()] } else { m.to_vec() } };
        let own: Vec<Shape> = b.parts.faces.iter().flat_map(|f| into(f.as_shape()).into_iter().map(|x| x.oriented(f.as_shape().orientation()))).collect();
        let skin: HashSet<ShapeKey> = own.iter().map(|f| ShapeKey(f.clone())).collect();
        // pieces of the surface, and whose they are
        let mut knife: HashMap<ShapeKey, usize> = HashMap::new();
        for (k, f) in blades.iter().enumerate() { for x in into(f.face.as_shape()) { if !skin.contains(&ShapeKey(x.clone())) { knife.insert(ShapeKey(x), k); } } }
        let parts = if b.sheet { flat(&own, &knife, &blades)? } else { solid(b, own, &knife, &blades)? };
        let mut out = [vec![], vec![]];
        let whole = parts.len() == 1;
        for (s, side) in parts {
            let r = if whole { b.clone() } else { merge(trace(s, &[b], &mut Cut(&gf), cx.feature)) };
            let side = match side { Some(x) => x, None => beside(&r, &blades)? };
            out[usize::from(side)].push(r);
        }
        // nothing is lost and nothing comes to it
        let size = |v: &Body| v.mass().map(|m| if v.sheet { m.area } else { m.volume });
        let (was, is) = (size(b)?, out.iter().flatten().map(size).sum::<Res<f64>>()?);
        if (was - is).abs() > 1e-6 * was { note("split", &(was, is)); return Err(KernelError::failed(WHAT)); }
        for x in out.iter().flatten() { let bad = crate::ask::check(x)?; if !bad.is_empty() { note("split", &bad); return Err(KernelError::failed(WHAT)); } }
        Ok(out)
    })
}

fn ends(p: Vec3) -> KernelError { KernelError::failed(format!("the surface ends inside the body near {}", say(p))).hint("make it larger, such as with .extend(d)") }
fn both(p: Vec3) -> KernelError { KernelError::failed(format!("a part near {} lies on both sides of the surface", say(p))).hint("all faces of the surface have to look to one side") }

/// The parts of a solid, and whether each lies before the surface.
fn solid(b: &Body, own: Vec<Shape>, knife: &HashMap<ShapeKey, usize>, blades: &[Blade]) -> Res<Vec<(Shape, Option<bool>)>> {
    let list: Vec<(&ShapeKey, Vec3)> = knife.keys().map(|k| Ok((k, middle(&Face::from_shape_unchecked(k.0.clone())).because(WHAT)?.0))).collect::<Res<_>>()?;
    let within = crate::ask::inside(b, &list.iter().map(|x| x.1).collect::<Vec<_>>())?;
    let inner: Vec<(&ShapeKey, Vec3)> = list.into_iter().zip(within).filter(|x| x.1).map(|x| x.0).collect();
    if inner.is_empty() { return Ok(vec![(b.shape.clone(), None)]); }
    // a piece that stops inside has an edge that nothing else shares
    let mut uses: HashMap<ShapeKey, usize> = HashMap::new();
    for f in own.iter().chain(inner.iter().map(|x| &x.0.0)) { for e in all(f, ShapeEnum::Edge) { *uses.entry(ShapeKey(e)).or_default() += 1; } }
    for (f, _) in &inner { for e in all(&f.0, ShapeEnum::Edge) { if uses[&ShapeKey(e.clone())] < 2 && !occt_topo::brep::tool::degenerated(&Edge::from_shape_unchecked(e.clone())) && !seam(&f.0, &e) { return Err(ends(Curve::of(&Edge::from_shape_unchecked(e)).map_or(Vec3::ZERO, |c| c.d0(0.5 * (c.a + c.b))))); } } }
    let mut bs = BuilderSolid::new();
    bs.set_shapes(own.into_iter().chain(inner.iter().flat_map(|(f, _)| [f.0.oriented(Orientation::Forward), f.0.oriented(Orientation::Reversed)])).collect());
    bs.perform();
    if bs.has_errors() || bs.areas().is_empty() { note("split", bs.report()); return Err(KernelError::failed(WHAT)); }
    bs.areas().iter().map(|s| {
        let mut side = None;
        for f in all(s, ShapeEnum::Face) {
            let Some(k) = knife.get(&ShapeKey(f.clone())) else { continue };
            // its normal points out of the part
            let (p, _, n) = middle(&Face::from_shape_unchecked(f.clone())).because(WHAT)?;
            let n = if f.orientation() == Orientation::Reversed { -n } else { n };
            let before = n.dot(blades[*k].normal(p).because(WHAT)?) < 0.0;
            if side.is_some_and(|x| x != before) { return Err(both(p)); }
            side = Some(before);
        }
        Ok((s.clone(), side))
    }).collect()
}

fn seam(f: &Shape, e: &Shape) -> bool { all(f, ShapeEnum::Wire).iter().flat_map(crate::body::children).filter(|x| x.is_same(e)).count() > 1 }

/// The parts of a surface. They come apart where a piece of the cutting one meets them.
fn flat(own: &[Shape], knife: &HashMap<ShapeKey, usize>, blades: &[Blade]) -> Res<Vec<(Shape, Option<bool>)>> {
    let mut cuts: HashMap<ShapeKey, usize> = HashMap::new();
    for (f, k) in knife { for e in all(&f.0, ShapeEnum::Edge) { cuts.insert(ShapeKey(e), *k); } }
    let edges: Vec<Vec<Shape>> = own.iter().map(|f| all(f, ShapeEnum::Edge)).collect();
    let mut group: Vec<usize> = (0..own.len()).collect();
    let mut first: HashMap<ShapeKey, usize> = HashMap::new();
    fn top(g: &mut [usize], mut i: usize) -> usize { while g[i] != i { g[i] = g[g[i]]; i = g[i]; } i }
    for (i, l) in edges.iter().enumerate() { for e in l {
        let key = ShapeKey(e.clone());
        if cuts.contains_key(&key) { continue; }
        match first.get(&key) { None => { first.insert(key, i); } Some(j) => { let (x, y) = (top(&mut group, *j), top(&mut group, i)); group[x.max(y)] = x.min(y); } }
    } }
    let mut parts: Vec<(usize, Vec<Shape>, Option<bool>)> = vec![];
    for i in 0..own.len() {
        let g = top(&mut group, i);
        let k = match parts.iter().position(|p| p.0 == g) { Some(k) => k, None => { parts.push((g, vec![], None)); parts.len() - 1 } };
        parts[k].1.push(own[i].clone());
        let face = Face::from_shape_unchecked(own[i].oriented(Orientation::Forward));
        let surf = Surf::of(&face)?;
        for e in &edges[i] {
            let Some(b) = cuts.get(&ShapeKey(e.clone())) else { continue };
            let Some(c) = Curve::of(&Edge::from_shape_unchecked(e.clone())) else { continue };
            // the way into the face, seen along its surface: the inside is to the left of its edges
            let (p, d) = c.d1(c.a + 0.47 * (c.b - c.a));
            let d = if e.orientation() == Orientation::Reversed { -d } else { d };
            let q = place(&surf, p, Vec2::ZERO);
            let (Some(n), Some(m)) = (surf.normal(q.x, q.y), blades[*b].normal(p)) else { continue };
            // a cut that stops within the face leaves it whole
            if crate::body::children(&own[i]).iter().flat_map(crate::body::children).any(|x| x.is_same(e) && x.orientation() == Orientation::Internal) { return Err(ends(p)); }
            let s = n.cross(d).normalized().map_or(0.0, |w| w.dot(m));
            if s.abs() < 1e-6 { continue; }
            if parts[k].2.is_some_and(|x| x != (s > 0.0)) { return Err(both(p)); }
            parts[k].2 = Some(s > 0.0);
        }
    }
    parts.into_iter().map(|p| Ok((sheets(p.1)?.into_iter().next().because(WHAT)?, p.2))).collect()
}

/// For what the surface does not touch: whether it lies before the nearest place of it.
fn beside(b: &Body, blades: &[Blade]) -> Res<bool> {
    let p = b.mass()?.center;
    let mut best: Option<(f64, Vec3, usize)> = None;
    let v = crate::profile::vertex(p);
    for (k, f) in blades.iter().enumerate() {
        let mut d = DistShapeShape::new(v.as_shape(), f.face.as_shape(), ExtFlag::Min, ExtAlgo::Grad, 1).because(WHAT)?;
        if !d.is_done() { d.perform().because(WHAT)?; }
        let l = d.value().because(WHAT)?;
        if best.is_none_or(|b| l < b.0) { best = Some((l, at(&d.point_on_shape2(1).because(WHAT)?), k)); }
    }
    let (_, q, k) = best.because(WHAT)?;
    Ok((p - q).dot(blades[k].normal(q).because(WHAT)?) > 0.0)
}
