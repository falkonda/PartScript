//! Questions about bodies, and files.
pub(crate) mod mesh;
mod pack;
mod picture;
mod print;
mod scene;

use crate::body::{Body, all, children, compound};
use crate::fail::{Explain, Res, guard, note};
use crate::geom::pnt;
use kern_math::{Aabb3, Vec2, Vec3};
use kern_script::kernel::{Ctx, Format, KernelError, Part};
use occt_geom::geom2d::GeomCurve2d;
use occt_extrema2::brep_extrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use rayon::prelude::*;
use occt_topo::{Edge, Orientation, Shape, ShapeEnum, State, Vertex};

pub fn contains(b: &Body, p: Vec3) -> Res<bool> { Ok(inside(b, &[p])?[0]) }

/// Which of these places are inside. Quicker than to ask for one after the other.
pub fn inside(b: &Body, all: &[Vec3]) -> Res<Vec<bool>> {
    if b.net.is_some() { return crate::tri::inside(b, all); }
    let what = "it cannot be told whether the point is inside";
    let x = b.bounds()?.inflate(1e-3 * b.bounds()?.size().norm());
    if b.sheet || !all.iter().any(|p| x.contains(*p)) { return Ok(vec![false; all.len()]); }
    // Where nothing is in the way to one of six sides, a place is outside. Looking for that is a hundred times as quick.
    let rooms: Vec<Aabb3> = b.rooms()?.into_iter().map(|r| r.inflate(1e-6 + 1e-3 * r.size().norm())).collect();
    let free: Vec<bool> = all.iter().map(|p| !x.contains(*p) || in_the_open(&rooms, *p)).collect();
    if free.iter().all(|f| *f) { return Ok(vec![false; all.len()]); }
    guard(what, || {
        let mut c = occt_classify::brep_class3d::SolidClassifier::new(&b.shape).because(what)?;
        all.iter().zip(&free).map(|(p, free)| {
            if *free { return Ok(false); }
            c.perform(&pnt(*p), 1e-7).because(what)?;
            Ok(matches!(c.state(), State::In | State::On))
        }).collect()
    })
}

fn in_the_open(rooms: &[Aabb3], p: Vec3) -> bool {
    let p = [p.x, p.y, p.z];
    let mut free = [true; 6];
    for r in rooms {
        let (lo, hi) = ([r.min.x, r.min.y, r.min.z], [r.max.x, r.max.y, r.max.z]);
        let over = [0, 1, 2].map(|k| lo[k] <= p[k] && p[k] <= hi[k]);
        for k in 0..3 { if over[(k + 1) % 3] && over[(k + 2) % 3] { free[2 * k] &= hi[k] < p[k]; free[2 * k + 1] &= lo[k] > p[k]; } }
        if free == [false; 6] { return false; }
    }
    true
}

/// A point on the body.
fn corner(b: &Body) -> Option<Vec3> {
    all(&b.shape, ShapeEnum::Vertex).first().map(|v| crate::geom::at(&occt_topo::brep::tool::pnt(&Vertex::from_shape_unchecked(v.clone()))))
}

pub fn distance(a: &Body, b: &Body) -> Res<f64> {
    let what = "the distance cannot be found";
    // One may lie inside the other without touching it.
    for (x, y) in [(a, b), (b, a)] { if let Some(p) = corner(y) && contains(x, p)? { return Ok(0.0); } }
    guard(what, || {
        let mut d = DistShapeShape::new(&a.shape, &b.shape, ExtFlag::Min, ExtAlgo::Grad, 1).because(what)?;
        if !d.is_done() { d.perform().because(what)?; }
        let v = d.value().because(what)?;
        Ok(if v < 1e-9 { 0.0 } else { v })
    })
}

pub fn check(b: &Body) -> Res<Vec<String>> {
    let mut out = vec![];
    if !b.sheet {
        match b.parts.open_edges() { 0 => {} 1 => out.push("1 edge is open".into()), n => out.push(format!("{n} edges are open")) }
        if b.mass()?.volume <= 0.0 { out.push("the solid is inside out".into()); }
    }
    let found = guard("the check failed", || {
        let (a, crossed) = analyzed(b)?;
        if crossed { return Ok(vec!["the outline of a face crosses itself".into()]); }
        if a.is_valid_shape().because("the check failed")? { return Ok(vec![]); }
        let mut v = vec![];
        let mut bad = std::collections::BTreeMap::<(ShapeEnum, &'static str), Vec<usize>>::new();
        for i in 1..=a.extent() {
            let (Some(r), s) = (a.result_at(i), a.find_key(i)) else { continue };
            let mut st: Vec<occt_check::Status> = r.status().to_vec();
            for (_, l) in r.base().contexts() { st.extend(l.iter().copied()); }
            for st in st { if st != occt_check::Status::NoError { let v = bad.entry((s.shape_type(), st.name())).or_default(); if v.last() != Some(&i) { v.push(i); } } }
        }
        for ((kind, st), at) in bad {
            let n = at.len();
            for i in &at { note("invalid", &(kind, st, spot(a.find_key(*i)))); }
            v.push(format!("{n} {}{}: {}", format!("{kind:?}").to_lowercase(), if n == 1 { "" } else { "s" }, words(st)));
        }
        if v.is_empty() { v.push("faces and edges do not fit together".into()); }
        Ok(v)
    });
    match found { Ok(v) => out.extend(v), Err(e) => out.push(e.message) }
    Ok(out)
}

/// Somewhere on a part, to find it again.
fn spot(s: &Shape) -> Option<Vec3> {
    all(s, ShapeEnum::Vertex).first().map(|v| crate::geom::at(&occt_topo::brep::tool::pnt(&Vertex::from_shape_unchecked(v.clone()))))
}

/// The port's checks. One of them does not know free-form outlines; those are looked at here.
pub fn analyzed(b: &Body) -> Res<(occt_check::Analyzer, bool)> {
    match occt_check::Analyzer::new(&b.shape, true) {
        Ok(a) => Ok((a, false)),
        Err(e) => {
            note("check", &e);
            if !format!("{e:?}").contains("NotImplemented") { return Err(KernelError::failed("the check failed")); }
            Ok((occt_check::Analyzer::new(&b.shape, false).because("the check failed")?, crossed(b)?))
        }
    }
}

/// Whether the boundary of some face crosses itself in the parameters of its surface.
fn crossed(b: &Body) -> Res<bool> {
    for f in &b.parts.faces {
        let mut segs: Vec<(Vec2, Vec2)> = vec![];
        // The two sides of a seam are told apart by the direction of the edge in the face turned forward.
        let face = f.oriented(Orientation::Forward);
        for wire in children(face.as_shape()) {
            for e in children(&wire) {
                let e = Edge::from_shape_unchecked(e);
                let (c, a, b, _) = occt_topo::brep::tool::curve_on_surface(&e, &face);
                let c = c.because("an edge has no place on its face")?;
                let n = if crate::geom::straight(&c) { 1 } else { 64 };
                let p: Vec<Vec2> = (0..=n).filter_map(|i| c.d0(a + (b - a) * i as f64 / n as f64).ok()).map(|p| Vec2::new(p.x(), p.y())).collect();
                segs.extend(p.windows(2).map(|q| (q[0], q[1])));
            }
        }
        let mut order: Vec<usize> = (0..segs.len()).collect();
        order.sort_by(|a, b| segs[*a].0.x.min(segs[*a].1.x).total_cmp(&segs[*b].0.x.min(segs[*b].1.x)));
        for (k, i) in order.iter().enumerate() {
            let (a, b) = segs[*i];
            for j in &order[k + 1..] {
                let (c, d) = segs[*j];
                if c.x.min(d.x) > a.x.max(b.x) { break; }
                // Neighbours meet in an end.
                let near = 1e-6 * (1.0 + a.norm());
                if [a, b].iter().any(|p| p.dist(c) < near || p.dist(d) < near) { continue; }
                let side = |p: Vec2, q: Vec2, r: Vec2| (q - p).cross(r - p);
                let e = 1e-9 * (b - a).norm() * (d - c).norm();
                if side(a, b, c) * side(a, b, d) < -e * e && side(c, d, a) * side(c, d, b) < -e * e { return Ok(true); }
            }
        }
    }
    Ok(false)
}

/// `BRepCheck_SelfIntersectingWire` as words.
fn words(s: &str) -> String {
    let s = s.rsplit('_').next().unwrap_or(s);
    let mut out = String::new();
    for c in s.chars() { if c.is_uppercase() && !out.is_empty() { out.push(' '); } out.extend(c.to_lowercase()); }
    out
}

/// Longest distance of a chord from the surface, and largest turn between facets.
const CHORD: f64 = 0.02;
const TURN: f64 = 0.17;

pub fn write(_: &Ctx, format: Format, parts: &[Part<'_, Body>]) -> Res<Vec<u8>> {
    let what = "the file cannot be written";
    if matches!(format, Format::Step | Format::Sheet(_)) && parts.iter().flat_map(|p| p.bodies).any(|b| b.net.is_some()) {
        return Err(KernelError::unsupported(if format == Format::Step { "a STEP file holds exact shapes, and a mesh has none" } else { "a drawing needs edges, and a mesh has none" }).hint("export the mesh as .stl, .3mf or .glb"));
    }
    guard(what, || match format {
        Format::Stl => {
            let all: Vec<&Body> = parts.iter().flat_map(|p| p.bodies).collect();
            Ok(mesh::stl(&all.par_iter().map(|b| guard(what, || mesh::Mesh::of(b, CHORD, TURN))).collect::<Res<Vec<_>>>()?))
        }
        Format::ThreeMf | Format::Glb => {
            let all = parts.par_iter().map(|p| {
                let meshes = p.bodies.par_iter().map(|b| guard(what, || mesh::Mesh::of(b, CHORD, TURN))).collect::<Res<Vec<_>>>()?;
                Ok(print::Thing { name: p.name, open: p.bodies.iter().any(|b| b.sheet), meshes })
            }).collect::<Res<Vec<_>>>()?;
            if format == Format::Glb { scene::glb(&all) } else { print::three_mf(&all) }.because("the file would be larger than 4 GB")
        }
        Format::Png => {
            // Bodies of one part share a colour.
            let all: Vec<(&Body, usize)> = parts.iter().enumerate().flat_map(|(k, p)| p.bodies.iter().map(move |b| (b, k))).collect();
            let size = all.iter().map(|(b, _)| Ok(b.bounds()?.size().norm())).collect::<Res<Vec<f64>>>()?.into_iter().fold(0.0, f64::max);
            Ok(picture::png(&all.par_iter().map(|(b, k)| guard(what, || Ok((mesh::Mesh::of(b, 4e-4 * size, TURN)?, *k)))).collect::<Res<Vec<_>>>()?))
        }
        Format::Sheet(paper) => {
            let named: Vec<(&str, &[Body])> = parts.iter().map(|p| (p.name, p.bodies)).collect();
            Ok(kern_script::sheet::write(paper, &crate::sheet::sheet(&named)?))
        }
        Format::Step => {
            let files: Vec<String> = parts.iter().map(|p| {
                let s = if let [b] = p.bodies { b.shape.clone() } else { compound(p.bodies.iter().map(|b| b.shape.clone()))? };
                occt_io::write_step(&s, p.name).because(what)
            }).collect::<Res<_>>()?;
            Ok(together(files).because(what)?.into_bytes())
        }
    })
}

/// Puts the data of several STEP files into the first one, with new numbers.
fn together(files: Vec<String>) -> Option<String> {
    let mut it = files.into_iter();
    let first = it.next()?;
    let mut rest = it.peekable();
    if rest.peek().is_none() { return Some(first); }
    let split = |f: &str| -> Option<(usize, usize)> { let a = f.find("DATA;")? + 5; Some((a, a + f[a..].rfind("ENDSEC;")?)) };
    let (a, b) = split(&first)?;
    let mut out = first[..b].to_string();
    let mut from = numbers(&first[a..b]).map(|n| n.2).max()?;
    for f in rest {
        let (c, d) = split(&f)?;
        let data = &f[c..d];
        let (mut at, mut top) = (0, 0);
        for (i, j, n) in numbers(data) {
            out.push_str(&data[at..i]);
            out.push_str(&(n + from).to_string());
            top = top.max(n);
            at = j;
        }
        out.push_str(&data[at..]);
        from += top;
    }
    out.push_str(&first[b..]);
    Some(out)
}

/// Place and value of every `#123` outside of text.
fn numbers(s: &str) -> impl Iterator<Item = (usize, usize, u64)> {
    let b = s.as_bytes();
    let (mut i, mut quoted) = (0, false);
    std::iter::from_fn(move || {
        while i < b.len() {
            match b[i] { b'\'' => quoted = !quoted, b'#' if !quoted => {
                let a = i + 1;
                let mut j = a;
                while j < b.len() && b[j].is_ascii_digit() { j += 1; }
                if j > a { i = j; return s[a..j].parse().ok().map(|n| (a, j, n)); }
            } _ => {} }
            i += 1;
        }
        None
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Occt;
    use kern_math::{Frame, Transform};
    use kern_script::kernel::{BoolOp, Cancel, Ctx, Kernel};

    /// What lies in the open is found without the port, and never where the port says something else.
    #[test]
    fn inside_and_in_the_open() {
        let cx = |f| Ctx::new(f, Cancel::default());
        let at = |f, b: &Body, x, y, z| Occt.transform(&cx(f), b, &Transform::translation(Vec3::new(x, y, z)), &[(f, f)]).unwrap();
        let mut b = Occt.cuboid(&cx(1), &Frame::WORLD, Vec3::new(60.0, 40.0, 8.0)).unwrap();
        for i in 0..6 { let t = at(2, &Occt.cylinder(&cx(2), &Frame::WORLD, 3.0, 20.0).unwrap(), 10.0 * f64::from(i) + 4.0, 9.0 + 4.0 * f64::from(i), -5.0); b = Occt.boolean(&cx(2), BoolOp::Difference, &[&b], &[&t]).unwrap().remove(0); }
        let pin = at(3, &Occt.cylinder(&cx(3), &Frame::WORLD, 5.0, 20.0).unwrap(), 45.0, 10.0, 0.0);
        let b = &Occt.boolean(&cx(3), BoolOp::Union, &[&b], &[&pin]).unwrap().remove(0);
        let x = b.bounds().unwrap().inflate(1.0);
        let mut n = 7u64;
        let mut dice = || { n ^= n << 13; n ^= n >> 7; n ^= n << 17; (n >> 11) as f64 / (1u64 << 53) as f64 };
        let all: Vec<Vec3> = (0..400).map(|_| Vec3::new(x.min.x + dice() * x.size().x, x.min.y + dice() * x.size().y, x.min.z + dice() * x.size().z)).collect();
        let mut c = occt_classify::brep_class3d::SolidClassifier::new(&b.shape).unwrap();
        let want: Vec<bool> = all.iter().map(|p| { c.perform(&pnt(*p), 1e-7).unwrap(); matches!(c.state(), State::In | State::On) }).collect();
        assert_eq!(inside(b, &all).unwrap(), want);
        assert!(want.iter().any(|i| *i) && !want.iter().all(|i| *i));
    }
}
