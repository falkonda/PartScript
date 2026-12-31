//! Cutting, joining, and what is solid where triangles cross. All of it on `manifold-rust`: quick where both meshes are fine, and with exact numbers
//! where triangles run through each other.
use crate::{Mesh, No, Res, Stop, go};
use kern_math::{Aabb3, Vec3};
use manifold_rust::cancel::CancelToken;

use manifold_rust::edge_op;
use manifold_rust::face_op::calculate_vert_normals;
use manifold_rust::impl_mesh::ManifoldImpl;
use manifold_rust::linalg::{IVec3, Mat3x4, Vec3 as V};
use manifold_rust::manifold::Manifold;
use manifold_rust::robust::soup::soupify;
use manifold_rust::types::{BooleanEngine, Error, OpType, Relation, TriRef, WindingRule};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum How { Join, Cut, Common }

/// Brings a mesh into the library. Its own way in also swaps the edges of thin triangles, and that can move the skin by a hundredth of the
/// whole on a mesh with noise. So the same steps are taken here without that one. With `soup` edges of more than two triangles are fine too.
pub(crate) fn there(m: &Mesh, soup: bool) -> Manifold {
    let no = |e: Error| { let mut i = ManifoldImpl::new(); i.make_empty(e); Manifold::from_impl(i) };
    if m.is_empty() { return Manifold::empty(); }
    if m.p.len() < 4 || m.t.len() < 4 { return no(Error::NotClosed); }
    if m.p.len() > i32::MAX as usize / 3 || m.t.len() > i32::MAX as usize / 3 { return no(Error::ResultTooLarge); }
    if !m.p.iter().all(|p| p.is_finite()) { return no(Error::NonFiniteVertex); }
    let mut i = ManifoldImpl::new();
    i.vert_pos = m.p.iter().map(|p| V::new(p.x, p.y, p.z)).collect();
    let t: Vec<IVec3> = m.t.iter().map(|t| IVec3::new(t[0] as i32, t[1] as i32, t[2] as i32)).collect();
    let id = Manifold::reserve_ids(1) as i32;
    i.mesh_relation.tri_ref = (0..t.len()).map(|k| TriRef { mesh_id: id, original_id: id, face_id: -1, coplanar_id: k as i32 }).collect();
    i.mesh_relation.mesh_id_transform.insert(id, Relation { original_id: id, transform: Mat3x4::identity(), back_side: false, has_normals: false });
    i.create_halfedges(&t, &[]);
    if !i.is_manifold() {
        if !soup { return no(Error::NotManifold); }
        if let Err(e) = soupify(&mut i, &t, &[]) { return no(e); }
        i.mesh_relation.original_id = -1;
        i.calculate_bbox();
        i.set_epsilon(-1.0, false);
        return Manifold::from_impl(i);
    }
    i.mesh_relation.original_id = -1;
    i.calculate_bbox();
    i.set_epsilon(-1.0, false);
    i.set_normals_and_coplanar();
    edge_op::cleanup_topology(&mut i);
    edge_op::collapse_short_edges(&mut i, 0);
    calculate_vert_normals(&mut i);
    i.remove_unreferenced_verts();
    i.sort_geometry();
    Manifold::from_impl(i)
}
pub(crate) fn back(m: &Manifold) -> Mesh {
    let g = m.get_mesh_gl64(-1);
    let n = (g.num_prop as usize).max(3);
    let mut to: Vec<u32> = (0..(g.vert_properties.len() / n) as u32).collect();
    for (a, b) in g.merge_from_vert.iter().zip(&g.merge_to_vert) { to[*a as usize] = *b as u32; }
    let p = g.vert_properties.chunks_exact(n).map(|c| Vec3::new(c[0], c[1], c[2])).collect();
    let t = g.tri_verts.chunks_exact(3).map(|c| [c[0], c[1], c[2]].map(|c| to[c as usize])).filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]).collect();
    Mesh { p, t }.packed()
}
/// Ends the work of the library soon after it is not wanted any more.
pub(crate) fn watched<T: Send>(stop: Stop<'_>, f: impl FnOnce(&CancelToken) -> T + Send) -> T {
    let token = CancelToken::new();
    let done = std::sync::atomic::AtomicBool::new(false);
    std::thread::scope(|s| {
        let (t, d) = (&token, &done);
        let watcher = s.spawn(move || while !d.load(std::sync::atomic::Ordering::Relaxed) { if stop() { t.cancel(); return; } std::thread::park_timeout(std::time::Duration::from_millis(20)); });
        let r = f(&token);
        done.store(true, std::sync::atomic::Ordering::Relaxed);
        watcher.thread().unpark();
        r
    })
}
fn said(m: &Manifold) -> Res<()> {
    match m.status() { Error::NoError => Ok(()), Error::Cancelled => Err(No::Stopped), Error::NotClosed | Error::NotManifold => Err(No::why("the mesh has holes, so it has no inside. Repair it first")), e => Err(No::why(format!("the mesh cannot be worked on ({e:?})"))) }
}
/// Whatever has something on both of its sides goes, and what is left is one closed skin.
pub(crate) fn rebuilt(m: &Mesh, any: bool, stop: Stop<'_>) -> Res<Mesh> {
    let r = watched(stop, |t| { let x = there(m, true); if x.status() != Error::NoError { return x; } x.rebuild_solid_with_token(if any { WindingRule::Nonzero } else { WindingRule::Positive }, Some(t)) });
    said(&r)?;
    Ok(back(&r))
}

/// Joins, cuts or keeps what both have. All of the first list are joined before, as are all of the second one.
pub fn boolean(how: How, of: &[&Mesh], by: &[&Mesh], stop: Stop<'_>) -> Res<Mesh> {
    let op = match how { How::Join => OpType::Add, How::Cut => OpType::Subtract, How::Common => OpType::Intersect };
    let r = watched(stop, |t| {
        let one = |l: &[&Mesh]| -> Res<Manifold> {
            let mut l: Vec<Manifold> = l.iter().map(|m| there(m, true)).collect();
            for m in &l { said(m)?; }
            // two by two, so that no large one is worked on again and again
            while l.len() > 1 { l = l.chunks(2).map(|c| if let [a, b] = c { a.boolean_with_engine_and_token(b, OpType::Add, BooleanEngine::Auto, Some(t)) } else { c[0].clone() }).collect(); }
            let m = l.pop().unwrap_or_else(Manifold::empty);
            said(&m).map(|()| m)
        };
        Ok(one(of)?.boolean_with_engine_and_token(&one(by)?, op, BooleanEngine::Auto, Some(t)))
    })?;
    said(&r)?;
    Ok(back(&r))
}

/// The part in front of a plane, where `n` points, and the one behind it. If the mesh is closed so are both. An open one is only cut.
pub fn slice(m: &Mesh, o: Vec3, n: Vec3, stop: Stop<'_>) -> Res<[Mesh; 2]> {
    let n = n.normalized().ok_or_else(|| No::why("the cut has no direction"))?;
    go(stop)?;
    let d: Vec<f64> = m.p.iter().map(|p| (*p - o).dot(n)).collect();
    let near = 1e-9 * m.size();
    let on = |t: &[u32; 3], f: &dyn Fn(f64) -> bool| t.iter().all(|c| f(d[*c as usize]));
    if m.t.iter().all(|t| on(t, &|v| v >= -near)) { return Ok([m.clone(), Mesh::default()]); }
    if m.t.iter().all(|t| on(t, &|v| v <= near)) { return Ok([Mesh::default(), m.clone()]); }
    if !m.is_closed() { return Ok(parted(m, &d)); }
    let block = block(&m.bounds(), o, n);
    let (a, b) = rayon::join(|| boolean(How::Common, &[m], &[&block], stop), || boolean(How::Cut, &[m], &[&block], stop));
    Ok([a?, b?])
}
/// A block that has all of a box that lies in front of a plane.
fn block(b: &Aabb3, o: Vec3, n: Vec3) -> Mesh {
    let far = b.size().norm() * 2.0 + (b.center() - o).norm() * 2.0;
    let o = b.center() - n * (b.center() - o).dot(n);
    let x = n.any_perp().unwrap_or(Vec3::X);
    let y = n.cross(x);
    let p = (0..8).map(|i| o + x * if i & 1 == 0 { -far } else { far } + y * if i & 2 == 0 { -far } else { far } + n * if i & 4 == 0 { 0.0 } else { far }).collect();
    Mesh { p, t: vec![[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]] }
}
/// Cuts triangles in two along the plane, and closes nothing.
fn parted(m: &Mesh, d: &[f64]) -> [Mesh; 2] {
    let mut p = m.p.clone();
    let mut mid = std::collections::HashMap::new();
    let (mut front, mut behind) = (vec![], vec![]);
    for t in &m.t {
        let s = t.map(|c| d[c as usize]);
        if s.iter().all(|v| *v >= 0.0) { front.push(*t); continue; }
        if s.iter().all(|v| *v <= 0.0) { behind.push(*t); continue; }
        let (mut f, mut b) = (vec![], vec![]);
        for k in 0..3 {
            let (i, j) = (t[k], t[(k + 1) % 3]);
            let (x, y) = (s[k], s[(k + 1) % 3]);
            if x >= 0.0 { f.push(i); }
            if x <= 0.0 { b.push(i); }
            if x * y < 0.0 {
                let c = *mid.entry((i.min(j), i.max(j))).or_insert_with(|| { let (lo, hi) = (i.min(j), i.max(j)); let (u, v) = (d[lo as usize], d[hi as usize]); p.push(m.at(lo).lerp(m.at(hi), u / (u - v))); p.len() as u32 - 1 });
                f.push(c); b.push(c);
            }
        }
        for (l, to) in [(f, &mut front), (b, &mut behind)] { for k in 1..l.len().max(1) - 1 { to.push([l[0], l[k], l[k + 1]]); } }
    }
    let all = Mesh { p, t: vec![] };
    [all.only(front.into_iter()), all.only(behind.into_iter())]
}
/// Whether the strict reader of the library takes it: every edge has two triangles, and the skin is nowhere pinched in between.
pub(crate) fn strict(m: &Mesh) -> bool { there(m, false).status() == Error::NoError }

/// The lines along which a plane meets the skin of a closed mesh, as closed rings: with the material on their left when `n` looks at the
/// one who sees them. Corners that lie nearer than `d` to a straight line between others are left out.
pub fn rings(m: &Mesh, o: Vec3, n: Vec3, d: f64, stop: Stop<'_>) -> Res<Vec<Vec<Vec3>>> {
    let n = n.normalized().ok_or_else(|| No::why("the cut has no direction"))?;
    go(stop)?;
    let far: Vec<f64> = m.p.iter().map(|p| (*p - o).dot(n)).collect();
    // a corner on the plane counts as in front of it, so each triangle is met in one piece or not at all
    let front = |c: u32| far[c as usize] >= 0.0;
    let key = |a: u32, b: u32| (a.min(b), a.max(b));
    let mut next: std::collections::HashMap<(u32, u32), Vec<(u32, u32)>> = std::collections::HashMap::new();
    let mut order = vec![];
    for t in &m.t {
        let f = t.map(front);
        if f[0] == f[1] && f[1] == f[2] { continue; }
        // in at the edge that comes to the front, out at the one that leaves it
        let (mut a, mut b) = (None, None);
        for k in 0..3 { let j = (k + 1) % 3; if !f[k] && f[j] { a = Some(key(t[k], t[j])); } if f[k] && !f[j] { b = Some(key(t[k], t[j])); } }
        if let (Some(a), Some(b)) = (a, b) { next.entry(b).or_default().push(a); order.push(b); }
    }
    let at = |(a, b): (u32, u32)| { let (x, y) = (far[a as usize], far[b as usize]); m.at(a).lerp(m.at(b), x / (x - y)) };
    let mut all = vec![];
    for s in order {
        while next.get(&s).is_some_and(|l| !l.is_empty()) {
            let mut ring = vec![];
            let mut c = s;
            while let Some(n) = next.get_mut(&c).and_then(Vec::pop) { ring.push(at(c)); c = n; if c == s { break; } }
            if c != s { return Err(No::why("the mesh has holes, so it has no inside. Repair it first")); }
            let ring = straight(ring, d);
            if ring.len() > 2 { all.push(ring); }
        }
    }
    Ok(all)
}
/// Leaves out what lies on the way between two others.
fn straight(mut l: Vec<Vec3>, d: f64) -> Vec<Vec3> {
    l.dedup_by(|a, b| a.dist(*b) <= d * 1e-3);
    while l.len() > 1 && l[0].dist(l[l.len() - 1]) <= d * 1e-3 { l.pop(); }
    if l.len() < 4 { return l; }
    let k = (0..l.len()).max_by(|a, b| l[0].dist(l[*a]).total_cmp(&l[0].dist(l[*b]))).unwrap_or(0);
    let mut keep = vec![false; l.len() + 1];
    l.push(l[0]);
    for i in [0, k, l.len() - 1] { keep[i] = true; }
    let mut open = vec![(0, k), (k, l.len() - 1)];
    while let Some((a, b)) = open.pop() {
        if b < a + 2 { continue; }
        let w = l[b] - l[a];
        let off = |p: Vec3| { let v = p - l[a]; let t = (v.dot(w) / w.norm2().max(1e-300)).clamp(0.0, 1.0); (v - w * t).norm() };
        let (i, x) = (a + 1..b).map(|i| (i, off(l[i]))).fold((a, 0.0), |m, x| if x.1 > m.1 { x } else { m });
        if x > d { keep[i] = true; open.push((a, i)); open.push((i, b)); }
    }
    let mut out: Vec<Vec3> = l.iter().zip(&keep).filter(|x| *x.1).map(|x| *x.0).collect();
    out.pop();
    out
}
