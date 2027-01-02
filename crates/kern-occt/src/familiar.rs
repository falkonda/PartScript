//! The port gives a body whose parts are all new, even where nothing happened to them. Here the edges and faces that are still what
//! they were are made the very same ones again. Only so can it be seen that later work on them was done before, see [`crate::again`].
use crate::body::{Body, Parts, Side, children};
use crate::fail::{Explain, Res, note};
use crate::geom::{Curve, CurveKind, Surf, SurfKind, at};
use crate::profile::close;
use kern_math::Vec3;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Face, Orientation, Shape, ShapeEnum, Vertex, top_exp};
use std::collections::HashMap;

const WHAT: &str = "the parts that did not change cannot be found again";
/// As good as the same: numbers that were copied, and perhaps moved there and back.
const HAIR: f64 = 1e-10;

/// What tells an edge: its kind, its ends and its middle.
struct Line { kind: std::mem::Discriminant<CurveKind>, at: [Vec3; 3], way: Vec3, tol: f64 }

fn line(e: &Edge) -> Option<Line> {
    let c = Curve::of(e).filter(|c| !matches!(c.kind, CurveKind::Other))?;
    let m = 0.5 * (c.a + c.b);
    Some(Line { kind: std::mem::discriminant(&c.kind), at: [c.d0(c.a), c.d0(c.b), c.d0(m)], way: c.d1(m).1, tol: bt::tolerance_edge(e) })
}

impl Line {
    fn like(&self, o: &Self) -> bool { self.kind == o.kind && self.tol.to_bits() == o.tol.to_bits() && self.at.iter().zip(&o.at).all(|(p, q)| p.dist(*q) < HAIR) && self.way.dist(o.way) < 1e-9 * (1.0 + self.way.norm()) }
}

/// The same surface, drawn the same way.
fn alike(a: &Surf, b: &Surf) -> bool {
    let near = |x: f64, y: f64| (x - y).abs() < HAIR;
    let size = match (&a.kind, &b.kind) {
        (SurfKind::Plane, SurfKind::Plane) => true,
        (SurfKind::Cylinder { r }, SurfKind::Cylinder { r: s }) | (SurfKind::Sphere { r }, SurfKind::Sphere { r: s }) => near(*r, *s),
        (SurfKind::Cone { r, sin, cos }, SurfKind::Cone { r: s, sin: t, cos: c }) => near(*r, *s) && near(*sin, *t) && near(*cos, *c),
        (SurfKind::Torus { major, minor }, SurfKind::Torus { major: m, minor: n }) => near(*major, *m) && near(*minor, *n),
        _ => false,
    };
    size && a.at.o.dist(b.at.o) < HAIR && a.at.x.dist(b.at.x) < HAIR && a.at.y.dist(b.at.y) < HAIR && a.at.z.dist(b.at.z) < HAIR
}

fn turned(f: &Face) -> bool { f.as_shape().orientation() == Orientation::Reversed }

/// `new` with the parts that it has in common with `old`. It stays as it is where that is not plain.
pub fn familiar(new: Body, old: &Body) -> Body {
    match find(&new, old) { Ok(Some(b)) => b, Ok(None) => new, Err(e) => { note("familiar", &e.message); new } }
}

fn find(new: &Body, old: &Body) -> Res<Option<Body>> {
    if new.shape.shape_type() != ShapeEnum::Solid || new.sheet { return Ok(None); }
    let (p, q) = (&new.parts, &old.parts);
    // which old edge each of the new ones is
    let spot = |v: Vec3| [v.x, v.y, v.z].map(|x| ((x + 0.000_37) * 1e3).round() as i64);
    let mut at: HashMap<[i64; 3], Vec<(usize, Line)>> = HashMap::new();
    for (j, e) in q.edges.iter().enumerate() { if let Some(l) = line(&e.edge) { at.entry(spot(l.at[2])).or_default().push((j, l)); } }
    let same: Vec<bool> = p.edges.iter().map(|e| old.index().get(e.edge.as_shape()).is_some()).collect();
    let mut edges: Vec<Option<usize>> = p.edges.iter().enumerate().map(|(i, e)| {
        if same[i] { return old.index().get(e.edge.as_shape()); }
        let l = line(&e.edge)?;
        let hit: Vec<usize> = at.get(&spot(l.at[2]))?.iter().filter(|o| l.like(&o.1)).map(|o| o.0).collect();
        if let [one] = hit[..] { Some(one) } else { None }
    }).collect();
    if edges.iter().zip(&same).all(|(e, s)| e.is_none() || *s) { return Ok(None); }

    // which old face each of the new ones is, or on the surface of which old plane it lies
    let (fs, gs) = (p.faces.iter().map(Surf::of).collect::<Res<Vec<_>>>()?, q.faces.iter().map(Surf::of).collect::<Res<Vec<_>>>()?);
    let around = |parts: &Parts, n: usize| { let mut v: Vec<Vec<(usize, Side)>> = vec![vec![]; n]; for (i, e) in parts.edges.iter().enumerate() { for s in &e.sides { v[s.face].push((i, s.clone())); } } v };
    let (ours, theirs) = (around(p, p.faces.len()), around(q, q.faces.len()));
    let mut faces: Vec<Option<usize>> = (0..p.faces.len()).map(|i| (0..q.faces.len()).find(|j| {
        let (a, b) = (&ours[i], &theirs[*j]);
        a.len() == b.len() && !a.is_empty() && turned(&p.faces[i]) == turned(&q.faces[*j]) && alike(&fs[i], &gs[*j])
            && a.iter().all(|(e, s)| edges[*e].is_some_and(|k| b.iter().any(|(o, t)| *o == k && s.reversed == t.reversed)))
    })).collect();
    // An edge needs its place on the surface beside it, which only a plane does without.
    loop {
        let bad: Vec<usize> = (0..edges.len()).filter(|i| edges[*i].is_some() && !same[*i] && p.edges[*i].sides.iter().any(|s| faces[s.face].is_none() && !matches!(fs[s.face].kind, SurfKind::Plane))).collect();
        if bad.is_empty() { break; }
        for i in bad { edges[i] = None; for s in &p.edges[i].sides { faces[s.face] = None; } }
    }

    // the corners of those edges
    let ends = |e: &Edge| { let (a, b) = top_exp::vertices(&e.oriented(Orientation::Forward), false); [a, b] };
    let mut corners: Vec<(Vertex, Vertex)> = vec![];
    for (i, j) in edges.iter().enumerate() {
        let Some(j) = j else { continue };
        for (v, w) in ends(&p.edges[i].edge).into_iter().zip(ends(&q.edges[*j].edge)) {
            match corners.iter().find(|c| c.0.as_shape().is_same(v.as_shape())) {
                Some(c) => if !c.1.as_shape().is_same(w.as_shape()) { return Ok(None) },
                None => { if at3(&v).dist(at3(&w)) > HAIR || bt::tolerance_vertex(&v) > bt::tolerance_vertex(&w) { return Ok(None); } corners.push((v, w)); }
            }
        }
    }
    let corner = |v: &Shape| corners.iter().find(|c| c.0.as_shape().is_same(v)).map(|c| &c.1);

    // every edge that the faces have, also those that are no real ones
    let mut made: HashMap<usize, Shape> = HashMap::new();
    let index = p.edge_index();
    let mut edge = |e: &Shape| -> Res<Shape> {
        if let Some(i) = index.get(e) && let Some(j) = edges[i] { return Ok(q.edges[j].edge.oriented(e.orientation()).into_shape()); }
        if let Some(n) = made.get(&e.tshape_addr()) { return Ok(n.oriented(e.orientation())); }
        let base = e.oriented(Orientation::Forward);
        let v = children(&base);
        let n = if v.iter().any(|v| corner(v).is_some_and(|w| !w.as_shape().is_same(v))) {
            let n = base.empty_copied();
            for v in &v { Builder.add(&n, &corner(v).map_or_else(|| v.clone(), |w| w.as_shape().oriented(v.orientation()))).because(WHAT)?; }
            n
        } else { base };
        made.insert(e.tshape_addr(), n.clone());
        Ok(n.oriented(e.orientation()))
    };
    let mut moved = vec![];
    let mut all: Vec<Shape> = vec![];
    for (i, f) in p.faces.iter().enumerate() {
        if let Some(j) = faces[i] { all.push(q.faces[j].as_shape().clone()); continue; }
        let base = f.as_shape().oriented(Orientation::Forward);
        let wires = children(&base).iter().map(|w| children(w).iter().map(|e| Ok((edge(e)?, e.clone()))).collect::<Res<Vec<_>>>()).collect::<Res<Vec<_>>>()?;
        let plane = matches!(fs[i].kind, SurfKind::Plane).then(|| gs.iter().position(|g| alike(&fs[i], g))).flatten();
        // what was measured of it stays right, and it need not be built again
        if plane.is_none() && wires.iter().flatten().all(|(n, e)| n.is_same(e)) { all.push(f.as_shape().clone()); continue; }
        let out = match plane { Some(j) => { moved.push(i); let (s, l) = bt::surface(&q.faces[j]); Builder.make_face_loc(s, &l, bt::tolerance_face(f)).into_shape() } None => base.empty_copied() };
        for w in wires {
            let e: Vec<Edge> = w.into_iter().map(|e| Edge::from_shape_unchecked(e.0)).collect();
            Builder.add(&out, close(&e)?.as_shape()).because(WHAT)?;
        }
        all.push(out.oriented(f.as_shape().orientation()));
    }

    let solid = Builder.make_solid();
    let place = p.face_index();
    for s in children(&new.shape) {
        if s.shape_type() != ShapeEnum::Shell { return Ok(None); }
        let shell = Builder.make_shell();
        for f in crate::body::all(&s, ShapeEnum::Face) { Builder.add(shell.as_shape(), &all[place.get(&f).because(WHAT)?]).because(WHAT)?; }
        shell.as_shape().set_closed(true);
        Builder.add(solid.as_shape(), shell.as_shape()).because(WHAT)?;
    }
    let shape = solid.into_shape();
    let parts = Parts::of(&shape);
    let fits = parts.faces.len() == all.len() && parts.faces.iter().zip(&all).all(|(f, a)| f.as_shape().is_same(a)) && parts.edges.len() == p.edges.len() && parts.open_edges() == 0;
    if !fits { note("familiar", &"the parts are in another order"); return Ok(None); }
    // what the port keeps about edges where faces go over into each other smoothly, it keeps by surface
    for e in &parts.edges {
        let [x, y] = &e.sides[..] else { continue };
        if moved.contains(&x.face) || moved.contains(&y.face) { occt_brepbuilder2::brep_lib::encode_regularity_edge(&e.edge, &parts.faces[x.face], &parts.faces[y.face], 1e-6).because(WHAT)?; }
    }
    // a matched face brings its edges in an order of its own
    let back: HashMap<usize, usize> = edges.iter().enumerate().filter_map(|(i, j)| j.map(|j| (q.edges[j].edge.as_shape().tshape_addr(), i))).chain(made.iter().filter_map(|(a, n)| p.edges.iter().position(|e| e.edge.as_shape().tshape_addr() == *a).map(|i| (n.tshape_addr(), i)))).collect();
    let Some(tags) = parts.edges.iter().map(|e| back.get(&e.edge.as_shape().tshape_addr()).map(|i| new.edge_tags[*i].clone())).collect::<Option<Vec<_>>>() else { return Ok(None) };
    let b = Body::new(shape, parts, new.face_tags.clone(), tags);
    let carry = match (b.same_as(old).of(&b.parts), b.same_as(new).of(&b.parts)) { (Some(c), Some(n)) => Some(c.and(n)), (c, _) => c };
    let b = b.carrying(carry);
    let (x, y) = (new.mass()?, b.mass()?);
    if (x.volume - y.volume).abs() > 1e-9 * x.volume.abs() || (x.area - y.area).abs() > 1e-9 * x.area { note("familiar", &(x, y)); return Ok(None); }
    Ok(Some(b))
}

fn at3(v: &Vertex) -> Vec3 { at(&bt::pnt(v)) }
