//! Draws lines on a body that divide its faces, where a plane or a surface goes through them. The body stays as it is: its
//! faces only come in more pieces. An edge made here says so with [`KEPT`], and no later step makes one face of its two
//! sides again.
use crate::body::{Body, Parts, all, children};
use crate::boolean::{History, trace};
use crate::fail::{Explain, Res, guard, note};
use crate::geom::Curve;
use crate::sweep::say;
use kern_script::kernel::{By, Ctx, KernelError};
use occt_bop::ShapeKey;
use occt_bop::bopalgo::Builder as Splitter;
use occt_topo::{Edge, Face, Orientation, Shape, ShapeEnum};
use std::collections::HashSet;

const WHAT: &str = "the faces cannot be divided";
/// The mark of an edge that divides one surface on purpose. It stands behind the features of the edge and is none itself.
pub const KEPT: u32 = u32::MAX;

struct Said<'a>(&'a Splitter);
impl History for Said<'_> {
    fn modified(&mut self, s: &Shape) -> Vec<Shape> { self.0.modified(s).to_vec() }
    fn deleted(&mut self, s: &Shape) -> bool { self.0.is_deleted(s) }
}

fn cut(all: impl IntoIterator<Item = Shape>) -> Res<Splitter> {
    let mut gf = Splitter::new();
    gf.set_non_destructive(true);
    for s in all { gf.add_argument(s); }
    gf.perform();
    if gf.has_errors() || gf.shape().is_null() { note("score", gf.report()); return Err(KernelError::failed(WHAT)); }
    Ok(gf)
}
fn into(gf: &Splitter, s: &Shape) -> Vec<Shape> { let m = gf.modified(s); if m.is_empty() { vec![s.clone()] } else { m.to_vec() } }

/// Divides these faces along the lines where `by` meets them. All others stay whole.
pub fn score(cx: &Ctx, b: &Body, faces: &[usize], by: &[By<'_, Body>]) -> Res<Body> {
    guard(WHAT, || {
        let mut blades: Vec<Face> = vec![];
        for q in by {
            match q {
                By::Plane(f) => { let r = b.bounds()?; blades.push(crate::heal::plate(f.origin(), f.z(), r.size().norm() + (r.center() - f.origin()).norm() + 1.0)?); }
                By::Faces(o, i) => for i in *i { blades.push(o.face(*i)?.clone()); },
            }
        }
        let on: Vec<&Face> = faces.iter().map(|i| b.face(*i)).collect::<Res<_>>()?;
        if on.is_empty() || blades.is_empty() { return Err(KernelError::failed("no faces are given to divide")); }
        // the lines on the faces alone, so that those behind them are left out
        let gf = cut(on.iter().map(|f| f.as_shape().clone()).chain(blades.iter().map(|f| f.as_shape().clone())))?;
        let mut lines: Vec<Shape> = vec![];
        let mut seen = HashSet::new();
        for f in &on {
            let rim: HashSet<ShapeKey> = all(f.as_shape(), ShapeEnum::Edge).iter().flat_map(|e| into(&gf, e)).map(ShapeKey).collect();
            for p in into(&gf, f.as_shape()) {
                for e in children(&p).iter().flat_map(children) {
                    let k = ShapeKey(e.clone());
                    if rim.contains(&k) || occt_topo::brep::tool::degenerated(&Edge::from_shape_unchecked(e.clone())) { continue; }
                    if !matches!(e.orientation(), Orientation::Forward | Orientation::Reversed) { return Err(ends(&e)); }
                    if seen.insert(k) { lines.push(e.oriented(Orientation::Forward)); }
                }
            }
        }
        if lines.is_empty() { return Err(KernelError::failed("nothing divides the faces: the surface does not go through them")); }
        let gf = cut(std::iter::once(b.shape.clone()).chain(lines.iter().cloned()))?;
        let [shape] = &into(&gf, &b.shape)[..] else { return Err(KernelError::failed(WHAT)) };
        let new: HashSet<ShapeKey> = lines.iter().flat_map(|e| into(&gf, e)).map(ShapeKey).collect();
        let shape = shape.oriented(b.shape.orientation());
        for f in all(&shape, ShapeEnum::Face) { for e in children(&f).iter().flat_map(children) { if e.orientation() == Orientation::Internal { return Err(ends(&e)); } } }
        let r = trace(shape, &[b], &mut Said(&gf), cx.feature);
        let tags = r.parts.edges.iter().zip(&r.edge_tags).map(|(e, t)| if new.contains(&ShapeKey(e.edge.as_shape().clone())) && !t.contains(&KEPT) { t.iter().copied().chain([KEPT]).collect() } else { t.clone() }).collect();
        let r = Body::new(r.shape.clone(), Parts::of(&r.shape), r.face_tags.clone(), tags);
        // it is still the same body, in more pieces
        let (x, y, size) = (b.mass()?, r.mass()?, b.bounds()?.size().norm());
        if r.parts.faces.len() <= b.parts.faces.len() { return Err(KernelError::failed("nothing divides the faces: the surface does not go through them")); }
        if (x.area - y.area).abs() > 1e-5 * x.area || (x.volume - y.volume).abs() > 1e-7 * x.area * size { note("score", &(x, y)); return Err(KernelError::failed(WHAT)); }
        let bad = crate::ask::check(&r)?;
        if !bad.is_empty() { note("score", &bad); return Err(KernelError::failed(WHAT)); }
        Ok(r)
    })
}

/// All faces divided at these heights, until something joins them again. Without a line that divides, it is the body itself.
pub(crate) fn divided(cx: &Ctx, b: &Body, heights: &[f64]) -> Res<Body> {
    let planes: Vec<By<'_, Body>> = heights.iter().map(|z| kern_math::Frame::from_z(kern_math::Vec3::Z * *z, kern_math::Vec3::Z).map(By::Plane).because(WHAT)).collect::<Res<_>>()?;
    let all: Vec<usize> = (0..b.parts.faces.len()).collect();
    let r = score(cx, b, &all, &planes)?;
    // (an edge that was marked before keeps the steps that it had then)
    let old = |t: &crate::body::Tags| b.edge_tags.iter().any(|o| o.contains(&KEPT) && o == t);
    let tags = r.edge_tags.iter().map(|t| if t.contains(&KEPT) && !old(t) { t.iter().copied().filter(|f| *f != KEPT).collect() } else { t.clone() }).collect();
    Ok(Body::new(r.shape.clone(), Parts::of(&r.shape), r.face_tags.clone(), tags))
}

fn ends(e: &Shape) -> KernelError {
    let near = Curve::of(&Edge::from_shape_unchecked(e.clone())).map(|c| format!(" near {}", say(c.d0(c.b)))).unwrap_or_default();
    KernelError::failed(format!("the line ends inside a face{near}")).hint("lead it over the edge of the face, or close it")
}
