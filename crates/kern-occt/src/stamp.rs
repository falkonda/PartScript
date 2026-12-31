//! Moves a part of a flat face that was divided on purpose: it rises like a boss or sinks like a pocket, with walls of its own
//! along the line. Where it ends at the face's own edges, the walls beside it go on.
use crate::body::{Body, Tags};
use crate::boolean::boolean;
use crate::fail::{Explain, Res, guard};
use crate::geom::{Curve, Surf, SurfKind, ovec};
use crate::score::KEPT;
use kern_math::Vec3;
use kern_script::kernel::{BoolOp, Ctx, FaceKind, KernelError};
use occt_prim::prism::MakePrism;

/// Those of the faces that have a neighbour in the same plane that stays where it is.
pub fn stamped(b: &Body, faces: &[usize]) -> Res<Vec<usize>> {
    if !b.edge_tags.iter().any(|t| t.contains(&KEPT)) { return Ok(vec![]); }
    let (info, surf) = (b.faces()?, |i: usize| Surf::of(b.face(i)?));
    let mut out = vec![];
    for (e, t) in b.parts.edges.iter().zip(&b.edge_tags) {
        let [x, y] = &e.sides[..] else { continue };
        if !t.contains(&KEPT) || faces.contains(&x.face) == faces.contains(&y.face) { continue; }
        let f = if faces.contains(&x.face) { x.face } else { y.face };
        if !matches!(info[f].kind, FaceKind::Flat { .. }) || !surf(x.face)?.same(&surf(y.face)?) || out.contains(&f) { continue; }
        out.push(f);
    }
    // pieces beside them that are chosen as well go along in the same way
    loop {
        let more: Vec<usize> = b.parts.edges.iter().zip(&b.edge_tags).filter_map(|(e, t)| match &e.sides[..] {
            [x, y] if t.contains(&KEPT) && faces.contains(&x.face) && faces.contains(&y.face) && out.contains(&x.face) != out.contains(&y.face) => Some(if out.contains(&x.face) { y.face } else { x.face }),
            _ => None,
        }).filter(|f| matches!(info[*f].kind, FaceKind::Flat { .. })).collect();
        if more.is_empty() { return Ok(out); }
        for f in more { if !out.contains(&f) { out.push(f); } }
    }
}

pub fn stamp(cx: &Ctx, b: &Body, faces: &[usize], d: f64) -> Res<Vec<Body>> {
    let info = b.faces()?;
    let mut tools = vec![];
    for &i in faces {
        let FaceKind::Flat { normal: n } = info[i].kind else { return Err(KernelError::failed("only a flat part can move alone").hint("choose the whole face")) };
        for e in b.parts.edges.iter().filter(|e| e.sides.iter().any(|s| s.face == i)) {
            for s in e.sides.iter().filter(|s| s.face != i) {
                let o = Surf::of(b.face(s.face)?)?;
                let along = match o.kind { SurfKind::Plane => o.at.z.dot(n).abs() < 1e-9 || o.at.z.cross(n).norm() < 1e-9 && faces.contains(&s.face), SurfKind::Cylinder { .. } => o.at.z.cross(n).norm() < 1e-9, _ => false };
                let same = o.same(&Surf::of(b.face(i)?)?);
                if !along && !same { return Err(KernelError::failed("a part of a face can only move alone where the walls beside it are square to it").hint("choose the whole face, or cut and join a shape instead")); }
            }
        }
        tools.push(guard("the part of the face cannot be moved", || lifted(cx, b, i, n * d))?);
    }
    boolean(cx, if d > 0.0 { BoolOp::Union } else { BoolOp::Difference }, &[b], &tools.iter().collect::<Vec<_>>())
}

/// The room between a face and where it goes. Its far end is still called what the face is.
fn lifted(cx: &Ctx, b: &Body, i: usize, by: Vec3) -> Res<Body> {
    let what = "the part of the face cannot be moved";
    let s = MakePrism::new(b.face(i)?.as_shape(), &ovec(by), true, true).because(what)?.shape.clone();
    let p = crate::make::solid(s, cx, what, b.faces()?[i].area * by.norm())?;
    let at = b.faces()?[i].mid + by;
    let n = by.normalized().because(what)?;
    let faces: Vec<Tags> = p.faces()?.iter().zip(&p.face_tags).map(|(f, t)| match f.kind { FaceKind::Flat { normal } if normal.cross(n).norm() < 1e-9 && (f.mid - at).dot(n).abs() < 1e-7 => b.face_tags[i].clone(), _ => t.clone() }).collect();
    let mid = |c: &Curve| c.d0((c.a + c.b) / 2.0);
    let was: Vec<(Vec3, &Tags)> = b.parts.edges.iter().zip(&b.edge_tags).filter(|(e, _)| e.sides.iter().any(|s| s.face == i)).filter_map(|(e, t)| Some((mid(&Curve::of(&e.edge)?) + by, t))).collect();
    let edges = p.parts.edges.iter().zip(&p.edge_tags).map(|(e, t)| Curve::of(&e.edge).map(|c| mid(&c)).and_then(|m| was.iter().find(|w| w.0.dist(m) < 1e-6)).map_or_else(|| t.clone(), |w| w.1.clone())).collect();
    Ok(Body::new(p.shape.clone(), crate::body::Parts::of(&p.shape), faces, edges))
}
