//! Bodies that are only triangles: a scan, or a file for a printer. They stand among the solids like any other body, and what works on
//! triangles works on them: moving, sizes, joining and cutting, also with solids, splitting, flat sections, files and pictures. Everything that
//! needs faces and edges says that it does.
//!
//! Such a body has one face, which stands for all of its skin, and no edges. Its `shape` is a small square in its middle that carries the place
//! alone, so that nothing in the port finds an empty shape; [`plain`] keeps it away from every tool of the port.
use crate::body::{Body, Parts, Tags};
use crate::fail::{Explain, Res};
use crate::show::{Shown, ShownFace, Sits};
use crate::worked::Worked;
use kern_math::{Aabb3, Frame, Transform, Vec3};
use kern_mesh::{Goal, How, Mesh, No, Tree, Ways};
use kern_script::kernel::{BoolOp, By, Ctx, FaceInfo, FaceKind, KernelError, Mass, MeshOp, Origin, Profile, Seg2};
use std::sync::Arc;

/// The triangles of a body. Copies in other places share them.
pub struct Net { own: Arc<Mesh>, at: Transform, here: Worked<Arc<Mesh>>, closed: bool }
impl Net {
    /// Where the body stands.
    pub fn mesh(&self) -> &Arc<Mesh> { if self.at == Transform::IDENTITY { &self.own } else { self.here.get_or(|| Arc::new(self.own.moved(&self.at))) } }
    /// The triangles as they were made, and the way from there.
    pub fn source(&self) -> (&Arc<Mesh>, &Transform) { (&self.own, &self.at) }
    pub(crate) fn moved(&self, t: &Transform) -> Self { Self { own: self.own.clone(), at: self.at.then(t), here: Worked::new(), closed: self.closed } }
    pub(crate) fn again(&self) -> Self { self.moved(&Transform::IDENTITY) }
    pub(crate) fn closed(&self) -> bool { self.closed }
    /// The way from one to the other, if they are the same triangles.
    pub(crate) fn apart(&self, o: &Self) -> Option<Transform> { Arc::ptr_eq(&self.own, &o.own).then(|| self.at.inverse().then(&o.at)) }
}

pub const ONLY: &str = "a mesh has no faces and edges, only triangles";
pub fn only() -> KernelError { KernelError::unsupported(ONLY).hint("a mesh can be moved, sized, joined, cut, split, repaired, made lighter and smoothed") }
/// For everything that needs faces or edges.
pub fn plain(b: &Body) -> Res<()> { if b.net.is_some() { Err(only()) } else { Ok(()) } }

fn said(e: No) -> KernelError { match e { No::Stopped => KernelError::cancelled(), No::Because(s) => { let (a, b) = s.split_once(". ").map_or((s.as_str(), None), |(a, b)| (a, Some(b))); let e = KernelError::failed(a); match b { Some(b) => { let mut c = b.chars(); e.hint(c.next().map_or(String::new(), |f| f.to_lowercase().chain(c).collect())) } None => e } } } }

impl Body {
    /// A body of triangles. An open one counts as a surface.
    pub fn of_mesh(m: Mesh, feature: u32) -> Res<Self> { of(Arc::new(m), smallvec![feature]) }
    /// The triangles, if that is all it is.
    pub fn mesh(&self) -> Option<&Arc<Mesh>> { self.net.as_ref().map(Net::mesh) }
}
pub(crate) fn of(m: Arc<Mesh>, tags: Tags) -> Res<Body> {
    if m.is_empty() { return Err(KernelError::failed("there are no triangles in it")); }
    let b = m.bounds();
    let shape = crate::heal::plate(b.center(), Vec3::Z, (0.01 * b.size().norm()).max(1e-3))?.into_shape();
    let closed = m.is_closed();
    Ok(with(shape, Net { own: m, at: Transform::IDENTITY, here: Worked::new(), closed }, tags))
}
/// `shape` is the small square.
pub(crate) fn with(shape: occt_topo::Shape, net: Net, tags: Tags) -> Body {
    let parts = Parts::bare(Parts::faces_of(&shape));
    Body::netted(shape, parts, vec![tags], net)
}

pub fn mass(m: &Mesh, open: bool) -> Mass { Mass { volume: if open { 0.0 } else { m.volume() }, area: m.area(), center: m.center(open) } }
pub fn face(m: &Mesh, bounds: Aabb3, area: f64, tags: &Tags) -> FaceInfo {
    let _ = m;
    FaceInfo { kind: FaceKind::Other, bounds, mid: bounds.center(), area, convex: None, origin: Origin { feature: tags.first().copied().unwrap_or(0), role: 0 }, also: tags.iter().skip(1).copied().collect() }
}

/// How far the triangles of a solid lie from it, when it meets a mesh.
fn chord(b: &Body) -> Res<f64> { Ok((2e-4 * b.bounds()?.size().norm()).clamp(1e-3, 0.02)) }
/// The triangles of any body, closed if it is a solid.
pub fn triangles(b: &Body) -> Res<Arc<Mesh>> { triangles_of(b, chord(b)?) }
pub fn triangles_of(b: &Body, chord: f64) -> Res<Arc<Mesh>> {
    if let Some(m) = b.mesh() { return Ok(m.clone()); }
    // straight from the drawing they have all digits; the way through the file repairs more
    if let Ok(s) = crate::show::show(b, crate::show::Fine { chord, turn: 0.17, small: 0.0 }) && s.blank == 0 {
        let m = Mesh::new(s.at, s.tri).joined();
        let w = b.mass()?;
        if (b.sheet || m.is_closed() && (m.volume() - w.volume).abs() <= 1.5 * chord * w.area + 1e-6 * w.volume) && (m.area() - w.area).abs() <= 0.02 * w.area { return Ok(Arc::new(m)); }
    }
    let m = crate::ask::mesh::Mesh::of(b, chord, 0.17)?;
    Ok(Arc::new(Mesh::new(m.points, m.triangles)))
}

/// If a mesh is among them, all of it is worked out with triangles.
pub fn boolean(cx: &Ctx, op: BoolOp, targets: &[&Body], tools: &[&Body]) -> Res<Vec<Body>> {
    let stop = || cx.cancel.is_cancelled();
    if let Some(b) = targets.iter().chain(tools).find(|b| b.sheet) {
        return Err(if b.net.is_some() { KernelError::failed("the mesh has holes, so it has no inside").hint("repair it first, with b.repair()") } else { KernelError::failed("a surface cannot cut or be joined").hint(".thicken(t) makes it solid") });
    }
    let own = |b: &Body| { let mut t: Tags = b.face_tags.first().cloned().unwrap_or_default(); if !t.contains(&cx.feature) { t.push(cx.feature); } t };
    let run = |how: How, a: &[&Body], b: &[&Body]| -> Res<Option<Body>> {
        let list = |l: &[&Body]| l.iter().map(|b| triangles(b)).collect::<Res<Vec<_>>>();
        let (x, y) = (list(a)?, list(b)?);
        let r = kern_mesh::boolean(how, &x.iter().map(|m| &**m).collect::<Vec<_>>(), &y.iter().map(|m| &**m).collect::<Vec<_>>(), &stop).map_err(said)?;
        if r.is_empty() { Ok(None) } else { of(Arc::new(r), own(a[0])).map(Some) }
    };
    Ok(match op {
        BoolOp::Union => { let all: Vec<&Body> = targets.iter().chain(tools).copied().collect(); let Some((first, rest)) = all.split_first() else { return Ok(vec![]) }; run(How::Join, &[first], rest)?.into_iter().collect() }
        BoolOp::Difference | BoolOp::Intersection => {
            let how = if op == BoolOp::Difference { How::Cut } else { How::Common };
            let mut out = vec![];
            for t in targets {
                let near: Vec<&Body> = tools.iter().copied().filter(|x| x.reach().intersects(&t.reach()) || x.net.is_none()).collect();
                if near.is_empty() { if how == How::Cut { out.push((*t).clone()); } continue; }
                if t.net.is_none() && near.iter().all(|x| x.net.is_none()) { out.extend(crate::boolean::boolean(cx, op, &[t], &near)?); continue; }
                out.extend(run(how, &[t], &near)?);
            }
            out
        }
    })
}

/// Behind the plane, and in front of it.
pub fn split(cx: &Ctx, b: &Body, by: &By<'_, Body>) -> Res<[Vec<Body>; 2]> {
    let plane = match by {
        By::Plane(f) => *f,
        By::Faces(o, i) => {
            let faces = o.faces()?;
            let mut l = i.iter().filter_map(|i| faces.get(*i));
            let one = l.next().and_then(|f| if let FaceKind::Flat { normal } = f.kind { Some((f.mid, normal)) } else { None });
            let Some((p, n)) = one.filter(|(p, n)| l.all(|f| matches!(f.kind, FaceKind::Flat { normal } if normal.dot(*n) > 1.0 - 1e-9 && (f.mid - *p).dot(*n).abs() < 1e-7))) else { return Err(KernelError::unsupported("a mesh can only be split with something flat").hint("cut it with a solid instead, or split it with a plane")) };
            Frame::from_z(p, n).because("the plane has no direction")?
        }
    };
    let Some(m) = b.mesh() else { return Err(only()) };
    let [front, behind] = kern_mesh::slice(m, plane.origin(), plane.z(), &|| cx.cancel.is_cancelled()).map_err(said)?;
    let tags = b.face_tags.first().cloned().unwrap_or_default();
    let make = |m: Mesh| if m.is_empty() { Ok(vec![]) } else { of(Arc::new(m), tags.clone()).map(|b| vec![b]) };
    Ok([make(behind)?, make(front)?])
}

/// The flat faces where it meets the xy plane of a frame, with straight sides.
pub fn section(cx: &Ctx, b: &Body, plane: &Frame) -> Res<Vec<Body>> {
    let Some(m) = b.mesh() else { return Err(only()) };
    if b.sheet { return Err(KernelError::failed("the mesh has holes, so it has no inside").hint("repair it first, with b.repair()")); }
    let stop = || cx.cancel.is_cancelled();
    // a face with many thousand sides is of no use to anybody
    let mut near = 1e-5 * m.size();
    let mut rings = loop {
        let r = kern_mesh::rings(m, plane.origin(), plane.z(), near, &stop).map_err(said)?;
        if r.iter().map(Vec::len).sum::<usize>() <= 4000 || near > 0.01 * m.size() { break r; }
        near *= 2.0;
    };
    type P = kern_math::Vec2;
    let area = |l: &[P]| l.iter().zip(l.iter().cycle().skip(1)).map(|(a, b)| a.cross(*b)).sum::<f64>() / 2.0;
    let least = 1e-12 * m.size() * m.size();
    let mut flat: Vec<(Vec<P>, f64)> = rings.drain(..).map(|r| { let l: Vec<P> = r.iter().map(|p| { let q = plane.to_local(*p); P::new(q.x, q.y) }).collect(); let a = area(&l); (l, a) }).filter(|x| x.1.abs() > least).collect();
    flat.sort_by(|a, b| b.1.abs().total_cmp(&a.1.abs()));
    let inside = |l: &[P], p: P| l.iter().zip(l.iter().cycle().skip(1)).filter(|(a, b)| (a.y > p.y) != (b.y > p.y) && a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y) > p.x).count() % 2 == 1;
    let sides = |l: &[P]| l.iter().zip(l.iter().cycle().skip(1)).map(|(a, b)| Seg2::Line { a: *a, b: *b }).collect::<Vec<_>>();
    // the smallest ring around a hole is the outline that it belongs to
    let outer: Vec<usize> = (0..flat.len()).filter(|i| flat[*i].1 > 0.0).collect();
    let mut faces: Vec<Profile> = outer.iter().map(|i| Profile { frame: *plane, outer: sides(&flat[*i].0), holes: vec![] }).collect();
    for (l, a) in &flat { if *a < 0.0 && let Some(k) = outer.iter().rposition(|i| flat[*i].1 > -a && inside(&flat[*i].0, l[0])) { faces[k].holes.push(sides(l)); } }
    faces.iter().map(|p| crate::skin::flat(cx, p)).collect()
}

pub fn scale(b: &Body, at: Vec3, k: Vec3) -> Res<Body> {
    if !(k.x > 0.0 && k.y > 0.0 && k.z > 0.0 && k.is_finite()) { return Err(KernelError::failed("a factor has to be more than 0").hint("use b.mirror(X) to mirror")); }
    of(Arc::new(b.mesh().ok_or_else(only)?.scaled(at, k)), b.face_tags.first().cloned().unwrap_or_default())
}

pub fn work(cx: &Ctx, b: &Body, op: &MeshOp) -> Res<Body> {
    let stop = || cx.cancel.is_cancelled();
    let mine = |m: Mesh| of(Arc::new(m), { let mut t: Tags = if b.net.is_some() { b.face_tags.first().cloned().unwrap_or_default() } else { crate::show::faced(b).into() }; if !t.contains(&cx.feature) { t.push(cx.feature); } t });
    if let MeshOp::Make { off } = op { if b.net.is_some() { return Ok(b.clone()); } return mine((*triangles_of(b, off.map_or_else(|| chord(b), Ok)?)?).clone()); }
    let Some(m) = b.mesh() else { return Err(KernelError::failed("this body is no mesh").hint("b.mesh() makes one of it")) };
    match *op {
        MeshOp::Make { .. } => Ok(b.clone()),
        MeshOp::Repair { holes, loose } => {
            let r = kern_mesh::repair(m, &Ways { holes, loose }, &stop).map_err(said)?;
            let left = r.after.words();
            if !left.is_empty() && !(holes.is_some() && r.after.holes > 0 && left.len() == 1) { cx.remark(format!("not all of the mesh can be repaired: {}", left.join(", ")), "look at these places, or make it lighter first"); }
            mine(r.mesh)
        }
        MeshOp::Reduce { count, off } => {
            let r = kern_mesh::reduce(m, match (count, off) { (Some(n), _) => Goal::Count(n), (None, Some(d)) => Goal::Off(d), _ => return Err(KernelError::failed("it is not said how light the mesh should get")) }, &stop).map_err(said)?;
            mine(r.mesh)
        }
        MeshOp::Calm { much, keep, most } => mine(kern_mesh::smooth(m, much, keep, most.unwrap_or(f64::INFINITY), &stop).map_err(said)?.mesh),
    }
}

/// From a point to the skin, 0 inside.
pub fn distance(a: &Body, b: &Body) -> Res<f64> {
    let (a, b) = (triangles(a)?, triangles(b)?);
    Ok(kern_mesh::distance(&a, &b))
}
pub fn inside(b: &Body, all: &[Vec3]) -> Res<Vec<bool>> {
    let Some(m) = b.mesh() else { return Err(only()) };
    let r = m.bounds().inflate(1e-7);
    if b.sheet || !all.iter().any(|p| r.contains(*p)) { return Ok(vec![false; all.len()]); }
    let t = Tree::new(m);
    Ok(all.iter().map(|p| r.contains(*p) && (t.inside(*p) || t.nearest(*p, 1e-14).is_some())).collect())
}
pub fn check(b: &Body) -> Res<Vec<String>> {
    let Some(m) = b.mesh() else { return Err(only()) };
    Ok(kern_mesh::check(m, &kern_mesh::never).map_err(said)?.words())
}

/// What STL, OBJ, PLY and 3MF hold. Each thing that the file names is a body.
pub fn read(cx: &Ctx, bytes: &[u8]) -> Option<Res<Vec<Body>>> {
    let kind = kern_mesh::Kind::guess(bytes)?;
    Some(kern_mesh::read(kind, bytes).map_err(KernelError::failed).and_then(|r| {
        let (k, l) = (r.unit.unwrap_or(1.0), r.things.into_iter().filter(|t| !t.mesh.is_empty()).collect::<Vec<_>>());
        if l.is_empty() { return Err(KernelError::failed("there are no triangles in it")); }
        l.into_iter().map(|t| { let m = t.mesh.read_in(); Body::of_mesh(if k == 1.0 { m } else { m.scaled(Vec3::ZERO, Vec3::new(k, k, k)) }, cx.feature) }).collect()
    }))
}

/// Its skin looks round where it bends a little and has an edge where it bends more than this.
const CREASE: f64 = 0.8;
pub fn show(b: &Body) -> Res<Shown> {
    let Some(m) = b.mesh() else { return Err(only()) };
    let (at, out, tri) = kern_mesh::looks(m, CREASE);
    let big = (0..m.t.len()).max_by(|a, b| m.across(*a).norm2().total_cmp(&m.across(*b).norm2())).unwrap_or(0);
    let c = m.corners(big);
    let face = ShownFace { sits: Sits::Other, spot: (c[0] + c[1] + c[2]) / 3.0, out: m.across(big).normalized().unwrap_or(Vec3::Z), hollow: false, from: b.face_tags.first().map(|t| t.to_vec()).unwrap_or_default() };
    Ok(Shown { face: vec![0; at.len()], at, out, tri, faces: vec![face], edges: vec![], blank: 0 })
}
