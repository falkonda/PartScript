//! What a screen needs of a body: triangles with smooth directions, the lines of its edges, and where every face lies.
use crate::body::Body;
use crate::fail::{Explain, Res, guard, note};
use crate::geom::{Curve, CurveKind, Surf, SurfKind, at, motion};
use kern_math::{Transform, Vec3};
use kern_script::kernel::Nurbs;
use occt_mesh::{IncrementalMesh, Parameters, PolygonOnTriangulation, Triangulation};
use occt_topo::Face;
use rayon::prelude::*;
use std::collections::HashMap;

/// The surface that a face lies on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Sits {
    /// Through `o`, looking along `n` out of the material.
    Plane { o: Vec3, n: Vec3 },
    Cylinder { o: Vec3, axis: Vec3, r: f64 },
    /// `tip` is where the cone would end, `axis` leads from it into the cone, `half` is the angle between axis and side.
    Cone { tip: Vec3, axis: Vec3, half: f64 },
    Sphere { o: Vec3, r: f64 },
    Torus { o: Vec3, axis: Vec3, major: f64, minor: f64 },
    Other,
}

impl Sits {
    /// `t` turns and shifts only.
    fn moved(self, t: &Transform) -> Self {
        let (p, d) = (|v: Vec3| t.point(v), |v: Vec3| t.direction(v));
        match self {
            Sits::Plane { o, n } => Sits::Plane { o: p(o), n: d(n) },
            Sits::Cylinder { o, axis, r } => Sits::Cylinder { o: p(o), axis: d(axis), r },
            Sits::Cone { tip, axis, half } => Sits::Cone { tip: p(tip), axis: d(axis), half },
            Sits::Sphere { o, r } => Sits::Sphere { o: p(o), r },
            Sits::Torus { o, axis, major, minor } => Sits::Torus { o: p(o), axis: d(axis), major, minor },
            Sits::Other => Sits::Other,
        }
    }
}

#[derive(Clone, Debug)]
pub struct ShownFace {
    pub sits: Sits,
    /// A place that is certainly on the face, and the direction out of the material there.
    pub spot: Vec3,
    pub out: Vec3,
    /// The face bends towards the outside, as the wall of a hole does.
    pub hollow: bool,
    /// Features that own it, the first one first.
    pub from: Vec<u32>,
}

#[derive(Clone, Debug)]
pub struct ShownEdge {
    pub pts: Vec<Vec3>,
    /// The two faces meet at an angle.
    pub sharp: bool,
    /// The same one twice at the rim of a sheet.
    pub faces: [usize; 2],
}

#[derive(Clone, Debug, Default)]
pub struct Shown {
    pub at: Vec<Vec3>,
    /// Out of the material.
    pub out: Vec<Vec3>,
    /// Number of the face, for every corner.
    pub face: Vec<u32>,
    /// Counter-clockwise as seen from outside.
    pub tri: Vec<[u32; 3]>,
    /// In the order of [`Body::faces`].
    pub faces: Vec<ShownFace>,
    /// In the order of [`Body::edges`].
    pub edges: Vec<ShownEdge>,
    /// So many faces have no triangles, because they cannot be divided. Their places in the lists are kept.
    pub blank: usize,
}

/// How close the triangles follow the shape: the longest distance of a chord, and the largest turn from one to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fine {
    pub chord: f64,
    pub turn: f64,
    /// Lines are not divided into shorter parts than this for the sake of `turn`. 0 for a tenth of `chord`.
    pub small: f64,
}

/// One face in triangles.
struct Patch { at: Vec<Vec3>, out: Vec<Vec3>, tri: Vec<[u32; 3]>, face: ShownFace, /** Where on its surface every corner lies; none at a tip that was divided. */ uv: Vec<Option<(f64, f64)>> }

/// Where a face lies, known without any triangles.
#[derive(Clone, Debug)]
pub struct Lie {
    pub sits: Sits,
    /// The face bends towards the outside, as the wall of a hole does.
    pub hollow: bool,
    /// The middle of every edge around it.
    pub rim: Vec<Vec3>,
    /// Features that own it, the first one first.
    pub from: Vec<u32>,
}

/// In the order of [`Body::faces`]. Worked out once for each body.
pub fn lies(b: &Body) -> Res<&[Lie]> {
    b.lies.get_or(|| guard("the faces cannot be told apart", || {
        if let Some((k, t)) = b.kin() {
            return Ok(lies(k)?.iter().zip(&b.face_tags).map(|(l, from)| Lie { sits: l.sits.moved(t), hollow: l.hollow, rim: l.rim.iter().map(|p| t.point(*p)).collect(), from: from.to_vec() }).collect());
        }
        if let Some(m) = b.mesh() { return Ok(vec![Lie { sits: Sits::Other, hollow: false, rim: vec![m.at(m.t[0][0])], from: b.face_tags[0].to_vec() }]); }
        let mut many = vec![0; b.parts.faces.len()];
        for s in b.parts.edges.iter().flat_map(|e| &e.sides) { many[s.face] += 1; }
        let mut rims: Vec<Vec<Vec3>> = many.into_iter().map(Vec::with_capacity).collect();
        for (i, e) in b.parts.edges.iter().enumerate() {
            let Some(mid) = b.parts.mid(i) else { continue };
            for s in &e.sides { rims[s.face].push(mid); }
        }
        b.parts.faces.iter().zip(rims).zip(&b.face_tags).zip(&b.parts.rows).map(|(((f, rim), from), row)| {
            if let Some((sits, hollow)) = row.sits.get().copied() { return Ok(Lie { sits, hollow, rim, from: from.to_vec() }); }
            let s = Surf::of(f)?;
            let (sits, hollow) = sits(&s, f.orientation() == occt_topo::Orientation::Reversed, rim.first().copied().unwrap_or(s.at.o));
            // (how some others lie is told by the first of their edges, and that may be another one in the next body)
            if !matches!(s.kind, SurfKind::Other) { let _ = row.sits.set((sits, hollow)); }
            Ok(Lie { sits, hollow, rim, from: from.to_vec() })
        }).collect()
    })).as_deref().map_err(Clone::clone)
}

/// `p` is some point of the face or its border.
fn sits(s: &Surf, turned: bool, p: Vec3) -> (Sits, bool) {
    let (o, z) = (s.at.o, s.at.z);
    let out = |u: f64, v: f64| { let n = s.normal(u, v).unwrap_or(z); if turned { -n } else { n } };
    match s.kind {
        SurfKind::Plane => (Sits::Plane { o, n: out(0.0, 0.0) }, false),
        SurfKind::Cylinder { r } => (Sits::Cylinder { o, axis: z, r }, out(0.0, 0.0).dot(s.at.x) < 0.0),
        SurfKind::Cone { r, sin, cos } => {
            let tip = o - z * (r * cos / sin);
            // The axis leads to the side that the face is on.
            let axis = if (p - tip).dot(z) < 0.0 { -z } else { z };
            (Sits::Cone { tip, axis, half: sin.abs().atan2(cos.abs()) }, out(0.0, (r.max(1.0) - r) / sin).dot(s.at.x) < 0.0)
        }
        SurfKind::Sphere { r } => (Sits::Sphere { o, r }, out(0.0, 0.0).dot(s.at.x) < 0.0),
        SurfKind::Torus { major, minor } => (Sits::Torus { o, axis: z, major, minor }, out(0.0, 0.0).dot(s.at.x) < 0.0),
        SurfKind::Other => match (s.flat(), s.round()) {
            (Some(n), _) => (Sits::Plane { o: p, n: if turned { -n } else { n } }, false),
            (None, Some((o, axis, r, away))) => (Sits::Cylinder { o, axis, r }, away == turned),
            _ => (Sits::Other, false),
        },
    }
}

/// `was` is the face that was divided: the same one, or the same shape in another place.
fn patch(face: &Face, was: &Face, t: &Triangulation, from: &[u32]) -> Res<Patch> {
    let surf = Surf::of(face)?;
    let turned = face.orientation() == occt_topo::Orientation::Reversed;
    let l = face.location().multiplied(&was.location().inverted());
    let trsf = (!l.is_identity()).then(|| *l.transformation());
    let mut pts: Vec<Vec3> = t.nodes.iter().map(|p| at(&trsf.as_ref().map_or(*p, |t| p.transformed(t)))).collect();
    let mut tri: Vec<[u32; 3]> = t.triangles.iter().map(|t| t.map(|i| i as u32 - 1)).collect();
    if tri.is_empty() { return None.because("a face has no triangles"); }
    let square = |pts: &[Vec3], t: &[u32; 3]| { let [a, b, c] = t.map(|i| pts[i as usize]); (b - a).cross(c - a) };
    let uv = |i: usize| t.uv_nodes.get(i).map(|q| (q.x(), q.y()));
    let mut out: Vec<Option<Vec3>> = (0..pts.len()).map(|i| {
        let (u, v) = uv(i)?;
        // A ring that is narrower than its tube has two tips, and only the triangles tell from which side one is seen.
        if let SurfKind::Torus { major, minor } = surf.kind && (major + minor * v.cos()).abs() < 1e-9 * minor { return None; }
        let n = surf.normal(u, v).filter(|n| n.is_finite())?;
        Some(if turned { -n } else { n })
    }).collect();
    // The port may list the corners either way round; the surface knows which side is out.
    let side: f64 = tri.iter().map(|t| { let n = square(&pts, t); t.iter().filter_map(|i| out[*i as usize]).map(|m| m.dot(n)).sum::<f64>() }).sum();
    if side < 0.0 { tri.iter_mut().for_each(|t| t.swap(1, 2)); }
    // At the tip of a cone or the pole of a sphere the surface has no direction: the triangles around it have.
    if out.iter().any(Option::is_none) {
        let mut sum = vec![Vec3::ZERO; pts.len()];
        for t in &tri { let n = square(&pts, t); for i in t { sum[*i as usize] += n; } }
        for (o, s) in out.iter_mut().zip(sum) { if o.is_none() { *o = s.normalized(); } }
    }
    let mut out: Vec<Vec3> = out.into_iter().map(|n| n.unwrap_or(Vec3::Z)).collect();
    let mut place: Vec<Option<(f64, f64)>> = (0..pts.len()).map(uv).collect();
    // Around a tip every triangle needs a direction of its own there.
    for t in &mut tri {
        let Some(n) = square(&pts, t).normalized() else { continue };
        for k in 0..3 {
            if out[t[k] as usize].dot(n) > 0.6 { continue; }
            let (p, q) = (out[t[(k + 1) % 3] as usize], out[t[(k + 2) % 3] as usize]);
            let Some(m) = (p + q).normalized().filter(|m| p.dot(n) > 0.6 && q.dot(n) > 0.6 && m.is_finite()) else { continue };
            pts.push(pts[t[k] as usize]);
            out.push(m);
            place.push(None);
            t[k] = pts.len() as u32 - 1;
        }
    }
    // The middle of the largest triangle, moved onto the surface.
    let big = tri.iter().max_by(|a, b| square(&pts, a).norm2().total_cmp(&square(&pts, b).norm2())).because("a face has no triangles")?;
    let mid = |v: [Vec3; 3]| (v[0] + v[1] + v[2]) / 3.0;
    let (mut spot, mut dir) = (mid(big.map(|i| pts[i as usize])), mid(big.map(|i| out[i as usize])).normalized().unwrap_or(out[big[0] as usize]));
    if let [Some(a), Some(b), Some(c)] = big.map(|i| uv(i as usize)) {
        let (u, v) = ((a.0 + b.0 + c.0) / 3.0, (a.1 + b.1 + c.1) / 3.0);
        let (p, n) = (surf.d0(u, v), surf.normal(u, v));
        // A surface that closes in itself may have its triangle across the seam: then the flat middle is nearer.
        let long = big.iter().map(|i| pts[*i as usize].dist(spot)).fold(0.0, f64::max);
        if let Some(n) = n.filter(|_| p.is_finite() && p.dist(spot) <= long) { (spot, dir) = (p, if turned { -n } else { n }); }
    }
    let (sits, hollow) = sits(&surf, turned, spot);
    Ok(Patch { at: pts, out, tri, face: ShownFace { sits, spot, out: dir, hollow, from: from.to_vec() }, uv: place })
}

fn divided(b: &Body, fine: Fine) -> occt_mesh::MeshResult { IncrementalMesh::with_parameters(&b.shape, Parameters { deflection: fine.chord, angle: fine.turn, min_size: if fine.small > 0.0 { fine.small } else { -1.0 }, ..Parameters::default() }).into_result() }

/// How much the body bends at every corner of what [`show`] makes of it with the same `fine`: the most and the least of all
/// directions, as 1 / radius. More than zero where it bulges outwards, less where it is hollow. Taken from the surfaces, not from the triangles.
/// At the tip of a cone, where there is no such number, it is that of the corners beside it.
pub fn bows(b: &Body, fine: Fine) -> Res<Vec<[f64; 2]>> {
    let what = "the bending of the body cannot be measured";
    guard(what, || {
        let mesh = divided(b, fine);
        let known: HashMap<usize, usize> = mesh.faces.iter().enumerate().map(|(k, (f, _))| (f.as_shape().tshape_addr(), k)).collect();
        let all: Vec<Vec<[f64; 2]>> = b.parts.faces.par_iter().enumerate().map(|(i, f)| {
            // what `show` leaves out has no corners here either
            let Some(p) = known.get(&f.as_shape().tshape_addr()).and_then(|k| Some((&mesh.faces[*k].0, mesh.faces[*k].1.as_ref()?))).and_then(|(was, t)| patch(f, was, t, &b.face_tags[i]).ok()) else { return vec![] };
            let Ok(s) = Surf::of(f) else { return vec![[0.0; 2]; p.at.len()] };
            let v: Vec<Option<[f64; 2]>> = p.uv.iter().zip(&p.out).map(|(uv, n)| { let (u, v) = (*uv)?; crate::join::most(&s.bent(u, v), *n).map(|k| [-k[1], -k[0]]) }).collect();
            if v.iter().all(Option::is_some) { return v.into_iter().flatten().collect(); }
            let mut near = vec![None; v.len()];
            for t in &p.tri { for (i, j) in [(0, 1), (1, 2), (2, 0), (1, 0), (2, 1), (0, 2)] { if let (None, Some(k)) = (near[t[i] as usize], v[t[j] as usize]) { near[t[i] as usize] = Some(k); } } }
            v.into_iter().zip(near).map(|(a, b)| a.or(b).unwrap_or([0.0; 2])).collect()
        }).collect();
        Ok(all.concat())
    })
}

/// Triangles and lines of a body. Neighbouring faces meet in the same points, so nothing shows through.
pub fn show(b: &Body, fine: Fine) -> Res<Shown> {
    if b.net.is_some() { return crate::tri::show(b); }
    let what = "the body cannot be drawn";
    guard(what, || {
        let mesh = divided(b, fine);
        // Equal faces in different places, such as both ends of an extrusion, have their triangles only once.
        let mut known: HashMap<usize, usize> = HashMap::new();
        for (k, (f, _)) in mesh.faces.iter().enumerate() { known.insert(f.as_shape().tshape_addr(), k); }
        let mut of: Vec<Option<usize>> = b.parts.faces.iter().map(|f| known.get(&f.as_shape().tshape_addr()).copied()).collect();
        let patches: Vec<Res<Patch>> = b.parts.faces.par_iter().enumerate().map(|(i, f)| {
            let Some((was, t)) = of[i].and_then(|k| Some((&mesh.faces[k].0, mesh.faces[k].1.as_ref()?))) else { note("show", &format!("face {i} {:?} has no triangles, state {}", Surf::of(f).map(|s| s.kind), mesh.status)); return None.because(what) };
            patch(f, was, t, &b.face_tags[i])
        }).collect();
        // one face that cannot be divided leaves a gap; the others are there all the same
        let mut blank = 0;
        let patches = patches.into_iter().enumerate().map(|(i, p)| p.or_else(|e| {
            note("show", &e.message);
            (of[i], blank) = (None, blank + 1);
            let l = lies(b)?.get(i).because(what)?;
            Ok(Patch { at: vec![], out: vec![], tri: vec![], face: ShownFace { sits: l.sits, spot: l.rim.first().copied().unwrap_or(Vec3::ZERO), out: Vec3::Z, hollow: l.hollow, from: l.from.clone() }, uv: vec![] })
        })).collect::<Res<Vec<Patch>>>()?;
        if blank == patches.len() { return None.because(what); }
        let mut first = Vec::with_capacity(patches.len());
        let mut s = Shown { blank, ..Shown::default() };
        let n: usize = patches.iter().map(|p| p.at.len()).sum();
        (s.at.reserve(n), s.out.reserve(n), s.face.reserve(n));
        for (i, p) in patches.into_iter().enumerate() {
            let from = s.at.len() as u32;
            first.push(from);
            s.at.extend(p.at);
            s.out.extend(p.out);
            s.face.resize(s.at.len(), i as u32);
            s.tri.extend(p.tri.into_iter().map(|t| t.map(|i| i + from)));
            s.faces.push(p.face);
        }
        // The lines run through the same points as the triangles.
        let mut mine: Vec<Vec<usize>> = vec![vec![]; b.parts.faces.len()];
        for (i, e) in b.parts.edges.iter().enumerate() { for q in &e.sides { if !mine[q.face].contains(&i) { mine[q.face].push(i); } } }
        let mut runs: Vec<Vec<(usize, &PolygonOnTriangulation)>> = vec![vec![]; b.parts.edges.len()];
        for (i, k) in of.iter().enumerate() {
            let Some(k) = k else { continue };
            for (e, p) in &mesh.edge_polys_by_face[*k] {
                // (a face that could not be divided has edges without points)
                let Some(p) = p.first().filter(|p| !p.nodes.contains(&0)) else { continue };
                let alike = || mine[i].iter().copied().filter(|m| b.parts.edges[*m].edge.as_shape().tshape_addr() == e.as_shape().tshape_addr());
                // Opposite edges of a face may be one and the same in two places as well.
                let end = |n: Option<&usize>| n.map_or(Vec3::ZERO, |n| s.at[n - 1 + first[i] as usize]);
                let (p0, p1) = (end(p.nodes.first()), end(p.nodes.last()));
                let off = |m: usize| Curve::of(&b.parts.edges[m].edge).map_or(f64::INFINITY, |c| { let (a, b) = (c.d0(c.a), c.d0(c.b)); (a.dist(p0) + b.dist(p1)).min(a.dist(p1) + b.dist(p0)) });
                let hit = if alike().nth(1).is_none() { alike().next() } else { alike().min_by(|a, b| off(*a).total_cmp(&off(*b))) };
                if let Some(e) = hit { runs[e].push((i, p)); }
            }
        }
        for (e, runs) in b.parts.edges.iter().zip(&runs) {
            let nodes = |(i, p): &(usize, &PolygonOnTriangulation)| -> Vec<usize> { p.nodes.iter().map(|n| n - 1 + first[*i] as usize).collect() };
            let mut it = runs.iter().map(nodes);
            let (a, b) = (it.next().unwrap_or_default(), it.next());
            let pts: Vec<Vec3> = a.iter().map(|i| s.at[*i]).collect();
            let sharp = b.is_none_or(|mut b| {
                if let (Some(p), Some(q), Some(r)) = (pts.first(), b.first(), b.last()) { if p.dist(s.at[*q]) > p.dist(s.at[*r]) { b.reverse(); } }
                a.iter().zip(&b).any(|(i, j)| s.out[*i].dot(s.out[*j]) < 0.9998)
            });
            let f = |k: usize| e.sides.get(k).or(e.sides.first()).map_or(0, |s| s.face);
            s.edges.push(ShownEdge { pts, sharp, faces: [f(0), f(1)] });
        }
        Ok(s)
    })
}

/// How `b` stands from `a` if both are the same shape in two places, as equal screws of an assembly are.
/// Then what [`show`] made of `a` only has to be moved.
pub fn apart(a: &Body, b: &Body) -> Option<Transform> {
    if let (Some(p), Some(q)) = (&a.net, &b.net) { return p.apart(q); }
    let (p, q) = (&a.shape, &b.shape);
    if p.tshape_addr() != q.tshape_addr() || p.orientation() != q.orientation() || a.parts.faces.len() != b.parts.faces.len() { return None; }
    motion(&q.location().multiplied(&p.location().inverted()))
}

/// The faces of a shown body where `b` has them, which stands `t` from it.
pub fn moved(faces: &[ShownFace], b: &Body, t: &Transform) -> Vec<ShownFace> {
    faces.iter().zip(&b.face_tags).map(|(f, from)| ShownFace {
        sits: f.sits.moved(t), spot: t.point(f.spot), out: t.direction(f.out), hollow: f.hollow, from: from.to_vec(),
    }).collect()
}

/// Places along an edge: both ends of a straight one, more of the others.
pub fn trace(b: &Body, edge: usize) -> Vec<Vec3> {
    let Some(c) = b.parts.edges.get(edge).and_then(|e| Curve::of(&e.edge)) else { return vec![] };
    let n = if matches!(c.kind, CurveKind::Line { .. }) { 1 } else { 24 };
    (0..=n).map(|i| c.d0(c.a + (c.b - c.a) * i as f64 / n as f64)).collect()
}

/// What an edge is exactly, from its first end to its last, the same way as [`trace`] goes.
#[derive(Clone, Debug, PartialEq)]
pub enum Way {
    Straight { a: Vec3, b: Vec3 },
    /// `c + u cos t + v sin t` from 0 on to `sweep`, which is more than zero. `u` and `v` are square to each other only at the ends of the axes.
    /// A circle or a part of one if they are square and equally long, else an ellipse.
    Round { c: Vec3, u: Vec3, v: Vec3, sweep: f64 },
    /// `exact` tells that it is the curve itself, and not one that is nowhere farther from it than asked for.
    Free { curve: Nurbs<Vec3>, exact: bool },
}
/// The exact form of an edge. What has none, like a line at a distance from a free curve, comes as a spline that stays within `tol`.
pub fn way(b: &Body, edge: usize, tol: f64) -> Option<Way> {
    form(&Curve::of(&b.parts.edges.get(edge)?.edge)?, tol)
}
pub(crate) fn form(c: &Curve, tol: f64) -> Option<Way> {
    let round = |o: Vec3, p: Vec3, q: Vec3| { let (s, k) = c.a.sin_cos(); Way::Round { c: o, u: p * k + q * s, v: q * k - p * s, sweep: (c.b - c.a).min(std::f64::consts::TAU) } };
    Some(match c.kind {
        CurveKind::Line { .. } => Way::Straight { a: c.d0(c.a), b: c.d0(c.b) },
        CurveKind::Circle { at, r } => round(at.o, at.x * r, at.y * r),
        CurveKind::Ellipse { o, p, q } => round(o, p, q),
        CurveKind::Other => {
            let (curve, exact) = c.nurbs(tol)?;
            // where walls meet even a straight line comes as a spline
            let (a, b) = (curve.poles[0], curve.poles[curve.poles.len() - 1]);
            let d = (b - a).normalized().unwrap_or(Vec3::ZERO);
            let straight = curve.poles.windows(2).all(|p| (p[1] - p[0]).dot(d) >= 0.0) && curve.poles.iter().all(|p| (*p - a).cross(d).norm() < 1e-8);
            if straight && a != b { Way::Straight { a, b } } else { Way::Free { curve, exact } }
        }
    })
}

fn sorted<'a>(tags: impl Iterator<Item = &'a crate::body::Tags>) -> Vec<u32> {
    let mut v: Vec<u32> = tags.flatten().copied().collect();
    v.sort_unstable();
    v.dedup();
    v
}
/// All features that something on a body belongs to, the smallest number first.
pub fn features(b: &Body) -> Vec<u32> { let mut v = sorted(b.face_tags.iter().chain(&b.edge_tags)); v.retain(|f| *f != crate::score::KEPT); v }
/// Those that a face on it is called after.
pub fn faced(b: &Body) -> Vec<u32> { let mut v: Vec<u32> = b.face_tags.iter().filter_map(|t| t.first().copied()).collect(); v.sort_unstable(); v.dedup(); v }

/// By how much the two faces of an edge turn there, at places along it: 0 without a corner, pi for a knife. A right angle is half of that.
pub fn turns(b: &Body, edge: usize) -> Option<Vec<f64>> { crate::measure::turns(b, edge) }

/// Edges that run on into each other without a corner. Equal numbers belong together.
pub fn chains(b: &Body) -> Vec<u32> {
    if let Some((k, _)) = b.kin() { return chains(k); }
    let edges = &b.parts.edges;
    let smooth: Vec<bool> = crate::measure::smooth(b).unwrap_or_else(|_| vec![false; edges.len()]);
    let mut set: Vec<u32> = (0..edges.len() as u32).collect();
    fn root(set: &mut [u32], mut i: u32) -> u32 { while set[i as usize] != i { set[i as usize] = set[set[i as usize] as usize]; i = set[i as usize]; } i }
    // the way each edge leaves its two ends; the small shift keeps round sizes away from where the grid divides
    let mut ends: HashMap<[i64; 3], Vec<(usize, Vec3)>> = HashMap::new();
    for (i, e) in edges.iter().enumerate() {
        let Some(c) = Curve::of(&e.edge) else { continue };
        let ((p, d), (q, g)) = (c.d1(c.a), c.d1(c.b));
        if p.dist(q) < 1e-6 { continue; }
        for (p, d) in [(p, d), (q, -g)] { if let Some(d) = d.normalized() { ends.entry([p.x, p.y, p.z].map(|v| ((v + 0.00037) * 1e3).round() as i64)).or_default().push((i, d)); } }
    }
    for l in ends.values() {
        for (n, (i, d)) in l.iter().enumerate() {
            for (j, g) in &l[n + 1..] { if smooth[*i] == smooth[*j] && d.dot(*g) < -0.9997 { let (a, b) = (root(&mut set, *i as u32), root(&mut set, *j as u32)); set[a.max(b) as usize] = a.min(b); } }
        }
    }
    (0..set.len() as u32).map(|i| root(&mut set, i)).collect()
}

/// A line that divides one surface on purpose: a place on it, and the two faces beside it, each with the way that leads into it there.
#[derive(Clone, Debug)]
pub struct Border { pub edge: usize, pub at: Vec3, pub sides: [(usize, Vec3); 2] }

pub fn borders(b: &Body) -> Vec<Border> {
    b.parts.edges.iter().zip(&b.edge_tags).enumerate().filter(|(_, (_, t))| t.contains(&crate::score::KEPT)).filter_map(|(edge, (e, _))| {
        let [x, y] = &e.sides[..] else { return None };
        let c = Curve::of(&e.edge)?;
        let t = 0.5 * (c.a + c.b);
        let (at, d) = c.d1(t);
        let side = |s: &crate::body::Side| -> Option<(usize, Vec3)> {
            let k = crate::measure::Skin::of(&b.parts.faces[s.face]).ok()?;
            let q = k.uv_at(&e.edge, s.reversed, t)?;
            Some((s.face, k.normal(q.x, q.y)?.cross(if s.reversed { -d } else { d }).normalized()?))
        };
        Some(Border { edge, at, sides: [side(x)?, side(y)?] })
    }).collect()
}

/// The same body, where these faces belong to these features first. What they belonged to before comes after it.
pub fn called(b: &Body, all: &[(usize, u32)]) -> Body {
    let mut tags = b.face_tags.clone();
    for (i, f) in all { if let Some(t) = tags.get_mut(*i) { t.retain(|x| x != f); t.insert(0, *f); } }
    if let Some(n) = &b.net { return crate::tri::with(b.shape.clone(), n.again(), tags.swap_remove(0)); }
    Body::new(b.shape.clone(), crate::body::Parts::of(&b.shape), tags, b.edge_tags.clone())
}
