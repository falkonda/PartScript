//! A solid out of the skin of a cage: every patch becomes a face, those in one plane together one flat face.
use crate::body::{Body, Tags};
use crate::fail::{Explain, Res};
use crate::geom::{ax3, pnt};
use crate::grow;
use crate::profile;
use kern_form::Cage;
use kern_form::skin::{Border, Patch, Skin, skin};
use kern_math::{Frame, Vec2, Vec3};
use kern_script::kernel::{Ctx, KernelError};
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{BSplineCurve, BSplineSurface, Curve as OCurve, Plane, Surface};
use occt_gp::{Dir2d, Pnt2d};
use occt_topo::{Builder, Edge, Orientation, Shape, Vertex};
use std::sync::Arc;

const WHAT: &str = "the form cannot be built";
const TOL: f64 = 1e-7;
/// How far off its plane a flat patch may be, as a part of its size.
const FLAT: f64 = 1e-11;

/// Knots without repeats, and how often each stands there.
fn knots(k: &[f64]) -> (Vec<f64>, Vec<i32>) {
    let mut out: (Vec<f64>, Vec<i32>) = (vec![], vec![]);
    for t in k { if out.0.last() == Some(t) { if let Some(n) = out.1.last_mut() { *n += 1; } } else { out.0.push(*t); out.1.push(1); } }
    out
}

fn plane(q: &[Vec3], across: usize) -> Option<(Vec3, Vec3)> {
    let (a, b, c, d) = (q[0], q[q.len() - across], q[q.len() - 1], q[across - 1]);
    let n = (c - a).cross(d - b).normalized()?;
    let o = (a + b + c + d) * 0.25;
    let size = a.dist(c).max(b.dist(d));
    q.iter().all(|p| (*p - o).dot(n).abs() <= FLAT * size.max(o.norm())).then_some((o, n))
}

/// The poles along a side of a patch, and its knots.
fn rim<'a>(p: &'a Patch, q: &[Vec3], side: u8) -> (Vec<Vec3>, &'a [f64]) {
    let at = |i: usize, j: usize| q[p.first + i * p.nv + j];
    match side { 0 => ((0..p.nu).map(|i| at(i, 0)).collect(), &p.ku), 2 => ((0..p.nu).map(|i| at(i, p.nv - 1)).collect(), &p.ku), 1 => ((0..p.nv).map(|j| at(p.nu - 1, j)).collect(), &p.kv), _ => ((0..p.nv).map(|j| at(0, j)).collect(), &p.kv) }
}

fn top(r: &mut [usize], mut i: usize) -> usize { while r[i] != i { r[i] = r[r[i]]; i = r[i]; } i }

/// How far the solid may be off the endless soft surface, in mm.
pub const NEAR: f64 = 0.005;

/// Every part of a cage as a body.
pub fn cage(cx: &Ctx, c: &Cage) -> Res<Vec<Body>> {
    let bad = |t: kern_form::cage::Trouble| KernelError::failed(t.why).hint(t.hint);
    c.clear().map_err(bad)?;
    c.islands().into_iter().map(|(mut c, _)| {
        let mut n = c.net().map_err(bad)?;
        // Pushed through itself it looks inward: turned around it is the same shape.
        if n.closed() && c.volume() < 0.0 { c.flip(); n = c.net().map_err(bad)?; }
        if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
        let s = skin(&n, &c.points, NEAR).map_err(|s| bad(c.stuck(&s)))?;
        form(cx, &s, &c.points)
    }).collect()
}

pub fn form(cx: &Ctx, s: &Skin, points: &[Vec3]) -> Res<Body> {
    let q = s.poles.apply(points);
    let ends = s.ends.apply(points);
    if q.iter().chain(&ends).any(|p| !p.is_finite()) { return Err(KernelError::failed("a point of the cage is not a number")); }
    let poles = |p: &Patch| &q[p.first..p.first + p.nu * p.nv];
    // What lies in one plane is one face.
    let flat: Vec<Option<(Vec3, Vec3)>> = s.patches.iter().map(|p| plane(poles(p), p.nv)).collect();
    let mut root: Vec<usize> = (0..flat.len()).collect();
    for b in &s.borders { if let [Some(x), Some(y)] = b.sides { let (x, y) = (x.patch as usize, y.patch as usize); if let (Some(a), Some(c)) = (flat[x], flat[y]) {
        let size = (a.0 - c.0).norm();
        if a.1.cross(c.1).norm() < 1e-10 && a.1.dot(c.1) > 0.0 && ((c.0 - a.0).dot(a.1)).abs() <= 1e-10 * size.max(1.0) { let (i, j) = (top(&mut root, x), top(&mut root, y)); root[i.max(j)] = i.min(j); }
    } } }
    let group: Vec<usize> = (0..root.len()).map(|i| top(&mut root, i)).collect();
    let inner = |b: &Border| matches!(b.sides, [Some(x), Some(y)] if group[x.patch as usize] == group[y.patch as usize] && flat[x.patch as usize].is_some());

    let mut faces: Vec<Option<occt_topo::Face>> = vec![None; s.patches.len()];
    for (i, p) in s.patches.iter().enumerate() {
        if group[i] != i { continue; }
        let surface = match flat[i] {
            Some((o, n)) => Surface::Plane(Plane::new(ax3(&Frame::from_z(o, n).because(WHAT)?)?)),
            None => {
                let ((ku, mu), (kv, mv)) = (knots(&p.ku), knots(&p.kv));
                let pts: Vec<_> = poles(p).iter().map(|p| pnt(*p)).collect();
                Surface::BSpline(BSplineSurface::new(&pts, p.nv, &ku, &kv, &mu, &mv, p.degree as i32, p.degree as i32, false, false).because(WHAT)?)
            }
        };
        faces[i] = Some(Builder.make_face(Some(Arc::new(surface)), TOL));
    }
    let tips: Vec<Vertex> = ends.iter().map(|p| profile::vertex(*p)).collect();
    // For every face what goes around it, with where it begins and ends.
    let mut around: Vec<Vec<(Edge, u32, u32)>> = vec![vec![]; faces.len()];
    let mut edges: Vec<(Edge, Tags)> = vec![];
    let line = |p: Vec2, d: Vec2| -> Res<HCurve2d> { Ok(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(p.x, p.y), Dir2d::new(d.x, d.y).because(WHAT)?)))) };
    for b in &s.borders {
        if inner(b) { continue; }
        // The curve comes from the simpler of the two patches.
        let own = b.sides.iter().flatten().min_by_key(|d| s.patches[d.patch as usize].degree).because(WHAT)?;
        let (row, k) = rim(&s.patches[own.patch as usize], &q, own.side);
        let ahead = own.from < own.to;
        let (from, to) = (own.from.min(own.to), own.from.max(own.to));
        let [a, z] = if ahead { b.ends } else { [b.ends[1], b.ends[0]] };
        let (p0, p1) = (ends[a as usize], ends[z as usize]);
        let level = b.sides.iter().flatten().all(|d| flat[d.patch as usize].is_some());
        let straight = a != z && { let d = (p1 - p0).normalized().because(WHAT)?; row.iter().all(|p| (*p - p0).cross(d).norm() <= FLAT * p0.dist(p1).max(p0.norm())) };
        let e = if level && straight { profile::edge(profile::line(p0, p1)?, &tips[a as usize], &tips[z as usize], 0.0, p0.dist(p1))? } else {
            let (k, m) = knots(k);
            let c = OCurve::BSpline(BSplineCurve::new(row.iter().map(|p| pnt(*p)).collect(), k, m, s.patches[own.patch as usize].degree as i32, false).because(WHAT)?);
            let e = profile::edge(c, &tips[a as usize], &tips[z as usize], from, to)?;
            for d in b.sides.iter().flatten() {
                if flat[d.patch as usize].is_some() { continue; }
                let face = faces[d.patch as usize].as_ref().because(WHAT)?;
                let p = &s.patches[d.patch as usize];
                // Along the same way, as far in for as far along: both patches count in the same steps.
                let (x, y) = if ahead { (d.from, d.to) } else { (d.to, d.from) };
                let way = (y - x).signum();
                let x = x - way * from;
                let c = match d.side { 0 => line(Vec2::new(x, 0.0), Vec2::new(way, 0.0)), 2 => line(Vec2::new(x, p.kv[p.kv.len() - 1]), Vec2::new(way, 0.0)), 1 => line(Vec2::new(p.ku[p.ku.len() - 1], x), Vec2::new(0.0, way)), _ => line(Vec2::new(0.0, x), Vec2::new(0.0, way)) }?;
                Builder.update_edge_pcurve_face(&e, Some(c), face, TOL).because(WHAT)?;
            }
            Builder.range(&e, from, to, false).because(WHAT)?;
            e
        };
        for (i, d) in b.sides.iter().enumerate() { if let Some(d) = d {
            // The first side walks the border forward, the other one back.
            let fwd = (i == 0) == ahead;
            let (x, y) = if i == 0 { (b.ends[0], b.ends[1]) } else { (b.ends[1], b.ends[0]) };
            around[group[d.patch as usize]].push((e.oriented(if fwd { Orientation::Forward } else { Orientation::Reversed }), x, y));
        } }
        edges.push((e, smallvec![cx.feature]));
    }
    let mut out: Vec<(Shape, Tags)> = vec![];
    for (f, mut rest) in faces.into_iter().zip(around) {
        let Some(f) = f else { continue };
        while let Some((e, start, mut at)) = rest.pop() {
            let mut run = vec![e];
            while at != start { let i = rest.iter().position(|r| r.1 == at).because(WHAT)?; let (e, _, z) = rest.swap_remove(i); run.push(e); at = z; }
            Builder.add(f.as_shape(), profile::close(&run)?.as_shape()).because(WHAT)?;
        }
        out.push((f.into_shape(), smallvec![cx.feature]));
    }
    if s.borders.iter().any(|b| b.sides[1].is_none() || b.sides[0].is_none()) {
        let shell = Builder.make_shell();
        for f in &out { Builder.add(shell.as_shape(), &f.0).because(WHAT)?; }
        let c = crate::body::compound([shell.into_shape()])?;
        occt_brepbuilder2::brep_lib::encode_regularity(&c, 1e-6).because(WHAT)?;
        return Ok(Body::made(c, cx.feature));
    }
    grow::solid(out, edges)
}
