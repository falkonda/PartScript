//! Makes one face of touching faces in one surface, and one edge of edges that continue each
//! other, so that a part has the faces and edges a person would count.
//!
//! The port has `UnifySameDomain` for this, but it loses the hole of a ring of flat faces and
//! guesses pcurves. Here pcurves are carried over exactly.
use crate::body::{Body, Parts, Tags, all, children, compound};
use crate::boolean::joined;
use crate::fail::{Explain, Res, guard, note};
use crate::geom::{Curve, CurveKind, Surf, SurfKind, dir, pnt};
use crate::profile;
use crate::score::KEPT;
use occt_bop::ShapeKey;
use kern_math::{Aabb3, Frame, Vec2, Vec3};
use kern_script::kernel::KernelError;
use occt_brepbuilder2::modifier::Copy;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{ConicalSurface, CylindricalSurface, HSurface, SphericalSurface, Surface, ToroidalSurface};
use occt_gp::{Ax3, Dir2d, Pnt2d, Trsf2d};
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Face, IndexedMapOfShape, Location, Orientation, Shape, ShapeEnum, Vertex, top_exp};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::TAU;
use std::sync::Arc;

const WHAT: &str = "faces cannot be merged";
fn give_up<T>(why: &str) -> Res<T> { Err(KernelError::failed(why)) }

/// An edge and whether it runs against its curve.
type Turned = (usize, bool);

struct E { edge: Edge, /// Not a seam and not a point.
    real: bool, tags: Tags,
    /// Also belongs to bodies made before, so it must not be changed.
    old: bool,
    /// A face beside it that takes no part.
    far: Option<usize> }

impl E { fn new(edge: Edge, real: bool, tags: Tags) -> Self { Self { edge, real, tags, old: false, far: None } } }

struct F {
    face: Face,
    surf: Surf,
    /// Loops as they lie in the face turned forward.
    wires: Vec<Vec<Turned>>,
    turned: bool,
    shell: usize,
    tags: Tags,
    /// A surface of its own once it has been merged.
    fresh: Option<(HSurface, f64)>,
    dirty: bool,
}

struct Model { faces: Vec<Option<F>>, edges: Vec<E>, shells: usize, sheet: bool,
    /// Only some faces of a body, see [`merge_near`]: those of the others that are needed as well.
    want: Option<Vec<usize>>,
    /// Corners where an edge has to end.
    fixed: HashSet<ShapeKey>,
    /// Two corners, one above the other, between which a region that goes around can be opened, and their place around it.
    open: Option<(Vertex, Vertex, f64)> }

impl Model {
    /// `far`: only some faces of a body, with the faces beside them that take no part.
    fn new(b: &Body, far: Option<&HashMap<ShapeKey, usize>>) -> Res<Self> {
        // Edges get new pcurves below, so work on a copy; curves and surfaces stay shared.
        let shape = if far.is_some() { b.shape.clone() } else { Copy::new(&b.shape, false).because(WHAT)?.shape().because(WHAT)?.clone() };
        let parts = Parts::of(&shape);
        if parts.faces.len() != b.parts.faces.len() || parts.edges.len() != b.parts.edges.len() { return give_up("the copy has other parts"); }
        let known = parts.edge_index();
        let mut map = IndexedMapOfShape::new();
        let mut edges: Vec<E> = vec![];
        let shells = all(&shape, ShapeEnum::Shell);
        let mut home = HashMap::new();
        for (i, s) in shells.iter().enumerate() { for f in all(s, ShapeEnum::Face) { home.insert(ShapeKey(f), i); } }
        let mut faces = vec![];
        for (i, f) in parts.faces.iter().enumerate() {
            let mut wires = vec![];
            for w in children(&f.oriented(Orientation::Forward).into_shape()) {
                let mut run = vec![];
                for e in children(&w) {
                    if e.shape_type() != ShapeEnum::Edge { return give_up("a wire holds something else than edges"); }
                    let turned = match e.orientation() { Orientation::Forward => false, Orientation::Reversed => true, _ => return give_up("an edge lies inside a face") };
                    let n = map.extent();
                    let k = map.add(&e) - 1;
                    if k == n {
                        let real = known.get(&e);
                        let beside = far.and_then(|f| f.get(&ShapeKey(e.clone())).copied());
                        edges.push(E { edge: Edge::from_shape_unchecked(e).oriented(Orientation::Forward), real: real.is_some(), tags: real.map(|r| b.edge_tags[r].clone()).unwrap_or_default(), old: far.is_some(), far: beside });
                    }
                    run.push((k, turned));
                }
                wires.push(run);
            }
            let shell = home.get(&ShapeKey(f.as_shape().clone())).copied().unwrap_or(0);
            faces.push(Some(F { surf: Surf::of(f)?, face: f.oriented(Orientation::Forward), wires, turned: f.as_shape().orientation() == Orientation::Reversed, shell, tags: b.face_tags[i].clone(), fresh: None, dirty: false }));
        }
        Ok(Self { faces, edges, shells: shells.len(), sheet: b.sheet, want: far.map(|_| vec![]), fixed: HashSet::new(), open: None })
    }

    /// Puts one face in the place of a group. The uses are brought up to date where an edge had to be divided for that.
    fn merge_group(&mut self, g: &[usize], uses: &mut Vec<Vec<(usize, bool)>>) -> Res<()> {
        if matches!(self.face(g[0])?.surf.kind, SurfKind::Plane) { return self.merge_flat(g, uses); }
        self.open = None;
        let first = self.merge_round(g, uses);
        if first.is_ok() || self.open.is_none() { return first; }
        *uses = self.uses();
        self.merge_round(g, uses)
    }

    /// Divides an edge, and gives the corner between the two parts.
    fn divide(&mut self, e: usize, t: f64) -> Res<Vertex> {
        if let (Some(f), Some(want)) = (self.edges[e].far, &mut self.want) { want.push(f); return give_up("a face beside it takes no part"); }
        let old = self.edges[e].edge.clone();
        let c = Curve::of(&old).because("an edge has no curve")?;
        let (v, w) = self.ends((e, false));
        let mid = profile::vertex(c.d0(t));
        Builder.update_vertex_tol(&mid, bt::tolerance_edge(&old)).because(WHAT)?;
        let n = self.edges.len();
        for (from, to, a, b) in [(&v, &mid, c.a, t), (&mid, &w, t, c.b)] {
            let part = Edge::from_shape_unchecked(old.as_shape().empty_copied());
            Builder.add(part.as_shape(), from.oriented(Orientation::Forward).as_shape()).because(WHAT)?;
            Builder.add(part.as_shape(), to.oriented(Orientation::Reversed).as_shape()).because(WHAT)?;
            Builder.range(&part, a, b, false).because(WHAT)?;
            let tags = self.edges[e].tags.clone();
            self.edges.push(E::new(part, true, tags));
        }
        for f in self.faces.iter_mut().flatten() {
            if !f.wires.iter().flatten().any(|(k, _)| *k == e) { continue; }
            for w in &mut f.wires { *w = w.iter().flat_map(|(k, t)| if *k != e { vec![(*k, *t)] } else if *t { vec![(n + 1, true), (n, true)] } else { vec![(n, false), (n + 1, false)] }).collect(); }
            f.dirty = true;
        }
        Ok(mid)
    }

    /// Looks for a line up a region that goes around, with nothing between its two ends, and makes corners at the ends where there are
    /// none. Lines at a corner that is there already come first.
    fn corners_above(&mut self, lo: &[Half], hi: &[Half], holes: &[Vec<Vec2>]) -> Res<bool> {
        if lo.iter().chain(hi).any(|h| h.curve.is_none() || bt::degenerated(&self.edges[h.e].edge)) { return Ok(false); }
        let off = |x: f64, u: f64| { let d = (x - u).rem_euclid(TAU); d.min(TAU - d) };
        let ends: Vec<(f64, f64)> = holes.iter().map(|p| p.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |x, p| (x.0.min(p.x), x.1.max(p.x)))).collect();
        // How far it is to the next hole.
        let room = |u: f64| ends.iter().map(|(a, b)| if (u - a).rem_euclid(TAU) <= b - a { 0.0 } else { off(*a, u).min(off(*b, u)) }).fold(TAU, f64::min);
        let once = |u: f64| [lo, hi].iter().all(|l| [-1e-5, 1e-5].iter().all(|d| passes(l, u + d).len() == 1));
        let there = lo.iter().chain(hi).map(|h| h.trail[0].x).find(|u| room(*u) > 1e-6 && once(*u));
        let Some(u) = there.or_else(|| (0..64).map(|k| k as f64 * TAU / 64.0 + 0.0137).filter(|u| room(*u) > 1e-3 && once(*u)).max_by(|a, b| room(*a).total_cmp(&room(*b)))) else { return Ok(false) };
        let mut at = vec![];
        for l in [lo, hi] {
            // Where the border itself runs up the surface there, its end on the side of the other border.
            let far = |h: &&Half| if at.is_empty() { h.trail[0].y } else { -h.trail[0].y };
            if let Some(h) = l.iter().filter(|h| off(h.trail[0].x, u) < 1e-7).max_by(|a, b| far(a).total_cmp(&far(b))) { at.push(Ok(h.from.clone())); continue; }
            let [(i, x, k)] = passes(l, u)[..] else { return Ok(false) };
            let h = &l[i];
            let Some((c, a, b)) = &h.curve else { return Ok(false) };
            if [h.trail[0], h.trail[h.trail.len() - 1]].iter().any(|p| (p.x - x).abs() < 1e-5) { return Ok(false); }
            let n = (h.trail.len() - 1) as f64;
            let place = |k: usize| { let s = k as f64 / n; a + (b - a) * if h.turned { 1.0 - s } else { s } };
            let (mut s, mut t) = (place(k), place(k + 1));
            let side = |t: f64| c.d0(t).map(|p| p.x() - x).because(WHAT);
            let below = side(s)? < 0.0;
            for _ in 0..60 { let m = 0.5 * (s + t); if (side(m)? < 0.0) == below { s = m; } else { t = m; } }
            at.push(Err((h.e, 0.5 * (s + t))));
        }
        let mut made = vec![];
        for a in at { made.push(match a { Ok(v) => v, Err((e, t)) => self.divide(e, t)? }); }
        self.open = made.pop().zip(made.pop()).map(|(b, a)| (a, b, u));
        Ok(true)
    }

    /// Makes sure that an edge may be changed.
    fn own(&mut self, e: usize) -> Res<()> {
        if !self.edges[e].old { return Ok(()); }
        if let (Some(f), Some(want)) = (self.edges[e].far, &mut self.want) { want.push(f); return give_up("a face beside it takes no part"); }
        let old = self.edges[e].edge.as_shape();
        let new = old.empty_copied();
        for v in children(old) { Builder.add(&new, &v).because(WHAT)?; }
        self.edges[e].edge = Edge::from_shape_unchecked(new);
        self.edges[e].old = false;
        for f in self.faces.iter_mut().flatten() { if f.wires.iter().flatten().any(|(k, _)| *k == e) { f.dirty = true; } }
        Ok(())
    }

    /// Faces and directions in which every edge is used.
    fn uses(&self) -> Vec<Vec<(usize, bool)>> {
        let mut u = vec![vec![]; self.edges.len()];
        for (i, f) in self.faces.iter().enumerate() { if let Some(f) = f { for (e, t) in f.wires.iter().flatten() { u[*e].push((i, *t)); } } }
        u
    }

    fn ends(&self, (e, t): Turned) -> (Vertex, Vertex) {
        let (a, b) = top_exp::vertices(&self.edges[e].edge, false);
        if t { (b, a) } else { (a, b) }
    }

    fn along(&self, e: usize, turned: bool) -> Edge { self.edges[e].edge.oriented(if turned { Orientation::Reversed } else { Orientation::Forward }) }

    fn face(&self, i: usize) -> Res<&F> { self.faces[i].as_ref().because("internal error: the face is gone") }
}

/// Outward normal of a plane, or 1 for a bulging and -1 for a hollow surface.
fn outward(f: &F) -> (Option<Vec3>, f64) {
    let s = if f.turned { -1.0 } else { 1.0 };
    let hand = if f.surf.at.x.cross(f.surf.at.y).dot(f.surf.at.z) < 0.0 { -1.0 } else { 1.0 };
    match f.surf.kind { SurfKind::Plane => (Some(f.surf.at.x.cross(f.surf.at.y) * s), 0.0), _ => (None, hand * s) }
}

/// Both lie in one surface and face the same way.
fn one_surface(a: &F, b: &F) -> bool {
    if !a.surf.same(&b.surf) { return false; }
    match (outward(a), outward(b)) { ((Some(n), _), (Some(m), _)) => n.dot(m) > 0.0, ((None, s), (None, t)) => s == t, _ => false }
}

/// A boundary edge as it runs around the merged face.
#[derive(Clone)]
struct Half { e: usize, turned: bool, from: Vertex, to: Vertex, /// Directions at its start and end.
    leaves: Vec2, arrives: Vec2, trail: Vec<Vec2>, curve: Option<(HCurve2d, f64, f64)> }

fn cycle<T: Clone>(v: &[T], k: usize) -> Vec<T> { v[k..].iter().chain(&v[..k]).cloned().collect() }

fn shifted(t: &[Vec2], d: Vec2) -> Vec<Vec2> { t.iter().map(|p| *p + d).collect() }

fn area(p: &[Vec2]) -> f64 { (0..p.len()).map(|i| p[i].cross(p[(i + 1) % p.len()])).sum::<f64>() * 0.5 }

fn encloses(p: &[Vec2], q: Vec2) -> bool {
    (0..p.len()).filter(|i| { let (a, b) = (p[*i], p[(i + 1) % p.len()]); (a.y > q.y) != (b.y > q.y) && q.x < a.x + (b.x - a.x) * (q.y - a.y) / (b.y - a.y) }).count() % 2 == 1
}

/// Splits boundary edges into loops. Where loops touch in a point they stay apart.
fn loops(mut left: Vec<Half>) -> Res<Vec<Vec<Half>>> {
    let mut out = vec![];
    while let Some(h) = left.pop() {
        let start = h.from.clone();
        let mut run = vec![h];
        loop {
            let last = run.last().unwrap();
            if last.to.as_shape().is_same(start.as_shape()) { break; }
            let back = -last.arrives;
            let turn = |v: Vec2| { let t = back.cross(v).atan2(back.dot(v)); if t <= 1e-6 { t + TAU } else { t } };
            let mut next: Vec<(f64, usize)> = left.iter().enumerate().filter(|(_, h)| h.from.as_shape().is_same(last.to.as_shape())).map(|(i, h)| (turn(h.leaves), i)).collect();
            next.sort_by(|a, b| a.0.total_cmp(&b.0));
            if next.len() > 1 && next[1].0 - next[0].0 < 1e-6 { return give_up("two ways leave a corner in one direction"); }
            let (_, i) = *next.first().because("the boundary is not closed")?;
            run.push(left.swap_remove(i));
        }
        out.push(run);
    }
    Ok(out)
}

/// A move of the parameters from one form of a surface to another one: `u' = s u + a`, `v' = t v + b`.
#[derive(Clone, Copy)]
struct Shift { s: f64, a: f64, t: f64, b: f64 }

impl Shift {
    fn put(&self, p: Vec2) -> Vec2 { Vec2::new(self.s * p.x + self.a, self.t * p.y + self.b) }
    fn curve(&self, c: &HCurve2d) -> Res<HCurve2d> {
        let mut t = Trsf2d::new();
        t.set_values(self.s, 0.0, self.a, 0.0, self.t, self.b).because(WHAT)?;
        let mut c = (**c).clone();
        c.transform(&t).because(WHAT)?;
        Ok(Arc::new(c))
    }
}

fn at2(p: &Pnt2d) -> Vec2 { Vec2::new(p.x(), p.y()) }

/// The common surface of a group of faces, in world coordinates and right-handed.
struct Common { o: Vec3, x: Vec3, y: Vec3, z: Vec3, kind: SurfKind }

impl Common {
    fn of(s: &Surf, turn: f64) -> Self {
        let y = s.at.z.cross(s.at.x);
        let (sin, cos) = turn.sin_cos();
        Self { o: s.at.o, x: s.at.x * cos + y * sin, y: y * cos - s.at.x * sin, z: s.at.z, kind: s.kind }
    }
    fn surface(&self) -> Res<HSurface> {
        let a = Ax3::new(pnt(self.o), dir(self.z)?, dir(self.x)?).because(WHAT)?;
        Ok(Arc::new(match self.kind {
            SurfKind::Cylinder { r } => Surface::Cylinder(CylindricalSurface::new(a, r).because(WHAT)?),
            SurfKind::Cone { r, sin, cos } => Surface::Cone(ConicalSurface::new(a, sin.atan2(cos), r).because(WHAT)?),
            SurfKind::Sphere { r } => Surface::Sphere(SphericalSurface::new(a, r).because(WHAT)?),
            SurfKind::Torus { major, minor } => Surface::Torus(ToroidalSurface::new(a, major, minor).because(WHAT)?),
            _ => return give_up("the surface has no simple form"),
        }))
    }
    fn from(&self, s: &Surf) -> Res<Shift> {
        let (a, k) = (&s.at, s.at.z.dot(self.z));
        if (k.abs() - 1.0).abs() > 1e-12 { return give_up("the axes differ"); }
        let up = (a.o - self.o).dot(self.z);
        let b = match self.kind { SurfKind::Cylinder { .. } => up, SurfKind::Cone { cos, .. } => up / cos, _ => 0.0 };
        Ok(Shift { s: a.x.cross(a.y).dot(self.z).signum(), a: a.x.dot(self.y).atan2(a.x.dot(self.x)), t: k.signum(), b })
    }
    /// Lengths of one unit of u at height v.
    fn scale(&self, v: f64) -> f64 {
        match self.kind {
            SurfKind::Cylinder { r } => r,
            SurfKind::Cone { r, sin, .. } => (r + v * sin).abs().max(1e-6),
            SurfKind::Sphere { r } => (r * v.cos()).abs().max(1e-6),
            SurfKind::Torus { major, minor } => major + minor * v.cos(),
            _ => 1.0,
        }
    }
    /// The line up the surface at `u`, from `v0` to `v1`, and where it is after a way along `v`.
    #[allow(clippy::type_complexity)]
    fn meridian(&self, u: f64, v0: f64, v1: f64) -> Res<(Box<dyn Fn(f64) -> Vec3>, occt_geom::Curve)> {
        let (out, d) = (self.x * u.cos() + self.y * u.sin(), (v1 - v0).signum());
        let round = |c: Vec3, r: f64| -> Res<(Box<dyn Fn(f64) -> Vec3>, occt_geom::Curve)> {
            let (x, y) = (out * v0.cos() + self.z * v0.sin(), (self.z * v0.cos() - out * v0.sin()) * d);
            Ok((Box::new(move |t: f64| c + (x * t.cos() + y * t.sin()) * r), profile::circle(c, x.cross(y), x, r)?))
        };
        let (p, way) = match self.kind {
            SurfKind::Cylinder { r } => (self.o + out * r + self.z * v0, self.z * d),
            SurfKind::Cone { r, sin, cos } => (self.o + out * (r + v0 * sin) + self.z * (v0 * cos), (out * sin + self.z * cos) * d),
            SurfKind::Sphere { r } => return round(self.o, r),
            SurfKind::Torus { major, minor } => return round(self.o + out * major, minor),
            _ => return give_up("the surface has no simple form"),
        };
        Ok((Box::new(move |t| p + way * t), profile::line(p, p + way)?))
    }
    fn scale_v(&self) -> f64 { match self.kind { SurfKind::Sphere { r } => r, SurfKind::Torus { minor, .. } => minor, _ => 1.0 } }
}

impl Model {
    /// Groups of faces in one surface that touch along an edge.
    fn groups(&self) -> Vec<Vec<usize>> {
        let mut root: Vec<usize> = (0..self.faces.len()).collect();
        fn top(r: &mut [usize], mut i: usize) -> usize { while r[i] != i { r[i] = r[r[i]]; i = r[i]; } i }
        let uses = self.uses();
        // these stay two faces, also where a third one lies beside both
        let apart: Vec<(usize, usize)> = uses.iter().zip(&self.edges).filter(|(_, e)| e.tags.contains(&KEPT)).filter_map(|(u, _)| if let [(a, _), (b, _)] = u[..] && a != b { Some((a, b)) } else { None }).collect();
        for u in uses {
            let [(a, _), (b, _)] = u[..] else { continue };
            let (Some(f), Some(g)) = (&self.faces[a], &self.faces[b]) else { continue };
            if a != b && one_surface(f, g) {
                let (x, y) = (top(&mut root, a), top(&mut root, b));
                if x == y || apart.iter().any(|(p, q)| { let (p, q) = (top(&mut root, *p), top(&mut root, *q)); (p, q) == (x, y) || (p, q) == (y, x) }) { continue; }
                root[x.max(y)] = x.min(y);
            }
        }
        let mut out: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for i in 0..self.faces.len() { let r = top(&mut root, i); out.entry(r).or_default().push(i); }
        out.into_values().filter(|g| g.len() > 1).collect()
    }

    /// Edges around a group, with the material on the left as seen along `-outward`.
    fn boundary(&self, g: &[usize], uses: &[Vec<(usize, bool)>]) -> Vec<(usize, bool, usize)> {
        let mut out = vec![];
        for i in g {
            let Some(f) = &self.faces[*i] else { continue };
            for (e, t) in f.wires.iter().flatten() { if uses[*e].iter().filter(|(k, _)| g.contains(k)).count() == 1 { out.push((*e, *t != f.turned, *i)); } }
        }
        out
    }

    fn merge_flat(&mut self, g: &[usize], uses: &[Vec<(usize, bool)>]) -> Res<()> {
        let first = self.face(g[0])?;
        let n = outward(first).0.because("internal error: not flat")?;
        let frame = Frame::new(first.surf.at.o, n, first.surf.at.x).because("a plane has no direction")?;
        let to = |p: Vec3| { let l = frame.to_local(p); Vec2::new(l.x, l.y) };
        let mut half = vec![];
        for (e, turned, _) in self.boundary(g, uses) {
            let c = Curve::of(&self.edges[e].edge).because("an edge has no curve")?;
            let mut t: Vec<f64> = c.breaks().windows(2).flat_map(|w| { let (a, b) = (w[0], w[1]); (0..16).map(move |i| a + (b - a) * i as f64 / 16.0) }).chain([c.b]).collect();
            if turned { t.reverse(); }
            let s = if turned { -1.0 } else { 1.0 };
            let slope = |t: f64| { let d = frame.dir_to_local(c.d1(t).1) * s; Vec2::new(d.x, d.y) };
            let (from, to_) = self.ends((e, turned));
            half.push(Half { e, turned, from, to: to_, leaves: slope(t[0]), arrives: slope(t[t.len() - 1]), trail: t[..t.len() - 1].iter().map(|t| to(c.d0(*t))).collect(), curve: None });
        }
        let mut l = loops(half)?;
        let size: Vec<f64> = l.iter().map(|l| area(&l.iter().flat_map(|h| h.trail.clone()).collect::<Vec<_>>())).collect();
        if size.iter().filter(|a| **a > 0.0).count() != 1 { return give_up("a flat region has no single outline"); }
        let k = size.iter().position(|a| *a > 0.0).unwrap_or(0);
        l.swap(0, k);
        let s: HSurface = Arc::new(Surface::Plane(occt_geom::Plane::new(crate::geom::ax3(&frame)?)));
        self.replace(g, l.into_iter().map(|l| l.into_iter().map(|h| (h.e, h.turned)).collect()).collect(), s, false)
    }

    /// Puts one face in the place of a group.
    fn replace(&mut self, g: &[usize], wires: Vec<Vec<Turned>>, s: HSurface, turned: bool) -> Res<()> {
        let tags = joined(g.iter().filter_map(|i| self.faces[*i].as_ref()).map(|f| &f.tags));
        let tol = g.iter().filter_map(|i| self.faces[*i].as_ref()).map(|f| bt::tolerance_face(&f.face)).fold(1e-7, f64::max);
        let shell = self.face(g[0])?.shell;
        let face = Builder.make_face_loc(Some(s.clone()), &Location::default(), tol);
        let f = F { surf: Surf::of(&face)?, face, wires, turned, shell, tags, fresh: Some((s, tol)), dirty: true };
        for i in &g[1..] { self.faces[*i] = None; }
        self.faces[g[0]] = Some(f);
        Ok(())
    }

    /// Gives a turned circle the form of a torus, which measuring, moving and merging know.
    fn to_torus(&mut self, i: usize) -> Res<bool> {
        let f = self.face(i)?;
        let Some((at, major, minor, further)) = f.surf.ring() else { return Ok(false) };
        for (e, _) in f.wires.iter().flatten().copied().collect::<Vec<_>>() { self.own(e)?; }
        let f = self.face(i)?;
        let s = crate::grow::elementary(SurfKind::Torus { major, minor }, &at)?;
        let mut on: Vec<(usize, Vec<HCurve2d>, f64, f64)> = vec![];
        for (e, _) in f.wires.iter().flatten() {
            if on.iter().any(|o| o.0 == *e) { continue; }
            let edge = &self.edges[*e].edge;
            let (c, a, b, _) = bt::curve_on_surface(edge, &f.face);
            let mut c = vec![c.because("an edge has no place on its face")?];
            if f.wires.iter().flatten().filter(|(k, _)| k == e).count() == 2 { c.push(bt::curve_on_surface(&edge.oriented(Orientation::Reversed), &f.face).0.because("a seam has one side only")?); }
            on.push((*e, c, a, b));
        }
        // `v` starts in the first turn.
        let mut low = f64::INFINITY;
        for (_, c, a, b) in &on { for c in c { for t in [*a, *b] { low = low.min(c.d0(t).because(WHAT)?.y()); } } }
        let shift = Shift { s: 1.0, a: 0.0, t: 1.0, b: further - ((low + further + 1e-9) / TAU).floor() * TAU };
        let zero = Location::default();
        for (e, c, a, b) in on {
            let e = &self.edges[e].edge;
            let tol = bt::tolerance_edge(e);
            match &c[..] {
                [c, d] => Builder.update_edge_pcurves(e, Some(shift.curve(c)?), Some(shift.curve(d)?), Some(&s), &zero, tol),
                [c, ..] => Builder.update_edge_pcurve(e, Some(shift.curve(c)?), Some(&s), &zero, tol),
                [] => continue,
            }.because(WHAT)?;
            Builder.range_on_surface(e, Some(&s), &zero, a, b).because(WHAT)?;
        }
        let (wires, turned) = (f.wires.clone(), f.turned);
        self.replace(&[i], wires, s, turned)?;
        Ok(true)
    }

    fn merge_round(&mut self, g: &[usize], uses: &[Vec<(usize, bool)>]) -> Res<()> {
        let first = self.face(g[0])?;
        let turned = outward(first).1 < 0.0;
        let common = Common::of(&first.surf, 0.0);
        let shifts: HashMap<usize, Shift> = g.iter().map(|i| Ok((*i, common.from(&self.face(*i)?.surf)?))).collect::<Res<_>>()?;
        let mut half = self.poles(g, &shifts)?;
        for (e, t, i) in self.boundary(g, uses) {
            if bt::degenerated(&self.edges[e].edge) { continue; }
            let f = self.face(i)?;
            let (c, a, b, _) = bt::curve_on_surface(&self.along(e, t != f.turned), &f.face);
            // Seen from outside the material is on the left; a hollow face is seen from behind.
            let t = t != turned;
            let c = shifts[&i].curve(&c.because("an edge has no place on its face")?)?;
            let n = if crate::geom::straight(&c) { 1 } else { 32 };
            let mut q: Vec<f64> = (0..=n).map(|k| a + (b - a) * k as f64 / n as f64).collect();
            if t { q.reverse(); }
            let s = if t { -1.0 } else { 1.0 };
            let slope = |t: f64| -> Res<Vec2> { let d = c.d1(t).because(WHAT)?; Ok(Vec2::new(d.d1.x() * common.scale(d.p.y()), d.d1.y() * common.scale_v()) * s) };
            let (from, to) = self.ends((e, t));
            let trail = q.iter().map(|t| c.d0(*t).map(|p| at2(&p)).because(WHAT)).collect::<Res<Vec<_>>>()?;
            half.push(Half { e, turned: t, from, to, leaves: slope(q[0])?, arrives: slope(q[q.len() - 1])?, trail, curve: Some((c, a, b)) });
        }
        // Each edge may be a full turn away from the one before it.
        let mut around: Vec<Vec<Half>> = vec![];
        let mut flat: Vec<Vec<Half>> = vec![];
        for mut l in loops(half)? {
            let mut end: Option<Vec2> = None;
            for h in &mut l {
                if let Some(p) = end { let d = p - h.trail[0]; self.slide(h, Vec2::new((d.x / TAU).round() * TAU, if common.wraps() { (d.y / TAU).round() * TAU } else { 0.0 })); }
                end = h.trail.last().copied();
            }
            let d = end.unwrap_or(Vec2::ZERO) - l[0].trail[0];
            if d.norm() < 1e-6 { flat.push(l) } else if (d.x.abs() - TAU).abs() < 1e-6 && d.y.abs() < 1e-6 { around.push(l) } else { return give_up("the boundary does not close on the surface"); }
        }
        let whole = |l: &[Half]| -> Vec<Vec2> { l.iter().flat_map(|h| h.trail[..h.trail.len() - 1].to_vec()).collect() };
        let up = |l: &[Half]| l[l.len() - 1].trail.last().unwrap().x > l[0].trail[0].x;
        // The two seams of a whole ring.
        let mut both = None;
        let (start, mut order, outline, seam) = match around.len() {
            0 if common.wraps() && !flat.iter().any(|l| area(&whole(l)) > 0.0) => {
                let (e, order) = self.all_around(&common)?;
                both = Some(e);
                (0.0, order, vec![Vec2::ZERO, Vec2::new(TAU, 0.0), Vec2::new(TAU, TAU), Vec2::new(0.0, TAU)], None)
            }
            0 => {
                if flat.iter().filter(|l| area(&whole(l)) > 0.0).count() != 1 { return give_up("a round region has no single outline"); }
                let k = flat.iter().position(|l| area(&whole(l)) > 0.0).unwrap_or(0);
                let l = flat.swap_remove(k);
                let p = whole(&l);
                (p.iter().map(|p| p.x).fold(f64::INFINITY, f64::min), l, p, None)
            }
            2 if up(&around[0]) != up(&around[1]) => {
                let (hi, lo) = { let (a, b) = (around.pop().unwrap(), around.pop().unwrap()); if up(&a) { (b, a) } else { (a, b) } };
                let holes: Vec<Vec<Vec2>> = flat.iter().map(|l| whole(l)).collect();
                self.ring(g, uses, &shifts, &common, lo, hi, &holes)?
            }
            _ => return give_up("the region goes around the surface in an unusual way"),
        };
        // Holes belong into the same turn as the outline.
        let mut wires = vec![];
        for mut l in flat {
            let p = whole(&l);
            let turns = if both.is_some() { -2..=2 } else { 0..=0 };
            let k = turns.flat_map(|j| (-2..=2).map(move |k| Vec2::new(k as f64, j as f64) * TAU)).find(|k| encloses(&outline, p[0] + *k)).because("a hole is outside its outline")?;
            if both.is_some() && !p.iter().all(|p| { let p = *p + k; p.x.min(p.y) > 1e-6 && p.x.max(p.y) < TAU - 1e-6 }) { return give_up("a hole crosses the seam of a ring"); }
            for h in &mut l { self.slide(h, k); }
            wires.push(l);
        }
        wires.insert(0, std::mem::take(&mut order));
        for h in wires.iter().flatten() { if h.curve.is_some() { self.own(h.e)?; } }
        // The parameters start at the outline's first point, or at the seam.
        let own = Common::of(&first_surf(self, g)?, start);
        let s = own.surface()?;
        let zero = Location::default();
        let shift = Shift { s: 1.0, a: -start, t: 1.0, b: 0.0 };
        for h in wires.iter().flatten() {
            let Some((c, a, b)) = &h.curve else { continue };
            let e = &self.edges[h.e].edge;
            Builder.update_edge_pcurve(e, Some(shift.curve(c)?), Some(&s), &zero, bt::tolerance_edge(e)).because(WHAT)?;
            Builder.range_on_surface(e, Some(&s), &zero, *a, *b).because(WHAT)?;
        }
        if let Some([a, b]) = both {
            let side = |p: Vec2, x: f64, y: f64| -> Res<HCurve2d> { Ok(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(p.x, p.y), Dir2d::new(x, y).because(WHAT)?)))) };
            for (e, on, back) in [(a, side(Vec2::ZERO, 1.0, 0.0)?, side(Vec2::new(0.0, TAU), 1.0, 0.0)?), (b, side(Vec2::new(TAU, 0.0), 0.0, 1.0)?, side(Vec2::ZERO, 0.0, 1.0)?)] {
                let e = &self.edges[e].edge;
                Builder.update_edge_pcurves(e, Some(on), Some(back), Some(&s), &zero, 1e-7).because(WHAT)?;
                Builder.range_on_surface(e, Some(&s), &zero, 0.0, TAU).because(WHAT)?;
            }
        }
        if let Some((e, v0, v1)) = seam {
            let d = (v1 - v0).signum();
            let side = |u: f64| -> Res<HCurve2d> { Ok(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(u, v0), Dir2d::new(0.0, d).because(WHAT)?)))) };
            let e = &self.edges[e].edge;
            Builder.update_edge_pcurves(e, Some(side(TAU)?), Some(side(0.0)?), Some(&s), &zero, 1e-7).because(WHAT)?;
            Builder.range_on_surface(e, Some(&s), &zero, 0.0, (v1 - v0).abs()).because(WHAT)?;
        }
        self.replace(g, wires.into_iter().map(|l| l.into_iter().map(|h| (h.e, h.turned)).collect()).collect(), s, turned)
    }

    /// The two seams that open a whole ring, and the way around it.
    fn all_around(&mut self, common: &Common) -> Res<([usize; 2], Vec<Half>)> {
        let SurfKind::Torus { major, minor } = common.kind else { return give_up("internal error: not a ring") };
        let v = profile::vertex(common.o + common.x * (major + minor));
        let k = self.edges.len();
        for c in [profile::circle(common.o, common.z, common.x, major + minor)?, common.meridian(0.0, 0.0, TAU)?.1] {
            self.edges.push(E::new(profile::edge(c, &v, &v, 0.0, TAU)?, false, smallvec![]));
        }
        let half = |e: usize, turned: bool, a: Vec2, b: Vec2| Half { e, turned, from: v.clone(), to: v.clone(), leaves: Vec2::ZERO, arrives: Vec2::ZERO, trail: vec![a * TAU, b * TAU], curve: None };
        let p = |x: f64, y: f64| Vec2::new(x, y);
        Ok(([k, k + 1], vec![half(k, false, p(0.0, 0.0), p(1.0, 0.0)), half(k + 1, false, p(1.0, 0.0), p(1.0, 1.0)), half(k, true, p(1.0, 1.0), p(0.0, 1.0)), half(k + 1, true, p(0.0, 1.0), p(0.0, 0.0))]))
    }

    /// Tips and poles inside a region, each as a loop of its own.
    fn poles(&mut self, g: &[usize], shifts: &HashMap<usize, Shift>) -> Res<Vec<Half>> {
        let mut found: Vec<(Vertex, f64, f64)> = vec![];
        for i in g {
            let f = self.face(*i)?;
            for (e, t) in f.wires.iter().flatten() {
                let e = &self.edges[*e].edge;
                if !bt::degenerated(e) { continue; }
                let (c, a, b, _) = bt::curve_on_surface(e, &f.face);
                let c = c.because("a pole has no place on its face")?;
                let (p, q) = (shifts[i].put(at2(&c.d0(a).because(WHAT)?)), shifts[i].put(at2(&c.d0(b).because(WHAT)?)));
                let v = top_exp::vertices(e, false).0;
                let turn = if *t != f.turned { p.x - q.x } else { q.x - p.x };
                match found.iter_mut().find(|x| x.0.as_shape().is_same(v.as_shape())) { Some(x) => x.2 += turn, None => found.push((v, p.y, turn)) }
            }
        }
        let mut out = vec![];
        let turned = outward(self.face(g[0])?).1 < 0.0;
        for (v, y, turn) in found {
            let turn = if turned { -turn } else { turn };
            if (turn.abs() - TAU).abs() > 1e-6 { return give_up("a boundary runs through a tip or pole"); }
            let edge = Builder.make_edge_empty();
            for o in [Orientation::Forward, Orientation::Reversed] { Builder.add(edge.as_shape(), v.oriented(o).as_shape()).because(WHAT)?; }
            Builder.degenerated(&edge, true).because(WHAT)?;
            let c: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(0.0, y), Dir2d::new(1.0, 0.0).because(WHAT)?)));
            let back = turn < 0.0;
            let ends = [Vec2::new(0.0, y), Vec2::new(TAU, y)];
            let e = self.edges.len();
            self.edges.push(E::new(edge, false, smallvec![]));
            out.push(Half { e, turned: back, from: v.clone(), to: v, leaves: Vec2::ZERO, arrives: Vec2::ZERO, trail: if back { vec![ends[1], ends[0]] } else { ends.to_vec() }, curve: Some((c, 0.0, TAU)) });
        }
        Ok(out)
    }

    fn slide(&self, h: &mut Half, d: Vec2) {
        if d == Vec2::ZERO { return; }
        h.trail = shifted(&h.trail, d);
        if let Some((c, _, _)) = &mut h.curve && let Ok(m) = (Shift { s: 1.0, a: d.x, t: 1.0, b: d.y }).curve(c) { *c = m; }
    }

    /// A region that goes all the way around: opens it along an old straight edge or seam.
    #[allow(clippy::type_complexity, clippy::too_many_arguments)]
    fn ring(&mut self, g: &[usize], uses: &[Vec<(usize, bool)>], shifts: &HashMap<usize, Shift>, common: &Common, lo: Vec<Half>, hi: Vec<Half>, holes: &[Vec<Vec2>]) -> Res<(f64, Vec<Half>, Vec<Vec2>, Option<(usize, f64, f64)>)> {
        // Straight lines up the surface that vanish inside the region.
        let (mut lines, mut seen): (Vec<(Vertex, Vertex, f64)>, _) = (vec![], std::collections::HashSet::new());
        for i in g {
            let f = self.face(*i)?;
            for (e, _) in f.wires.iter().flatten() {
                if !seen.insert(*e) || uses[*e].iter().filter(|(k, _)| g.contains(k)).count() != 2 { continue; }
                let (c, a, b, _) = bt::curve_on_surface(&self.edges[*e].edge, &f.face);
                let Some(c) = c else { continue };
                let (p, q) = (shifts[i].put(at2(&c.d0(a).because(WHAT)?)), shifts[i].put(at2(&c.d0(b).because(WHAT)?)));
                // A round may leave a straight seam as a free curve.
                let level = |c: &Curve2d| (1..8).all(|k| c.d0(a + (b - a) * k as f64 / 8.0).is_ok_and(|r| (shifts[i].put(at2(&r)).x - p.x).abs() < 1e-9));
                if (p.x - q.x).abs() < 1e-9 && (crate::geom::straight(&c) || level(&c)) { let (v, w) = self.ends((*e, false)); lines.push((v, w, p.x)); }
            }
        }
        let same = |a: &Vertex, b: &Vertex| a.as_shape().is_same(b.as_shape());
        let level = |u: f64, w: f64| { let d = (u - w).rem_euclid(TAU); d.min(TAU - d) < 1e-7 };
        if let Some(l) = &self.open { lines.insert(0, l.clone()); }
        for (i, h) in lo.iter().enumerate() {
            // From a pole any line will do.
            let pole = bt::degenerated(&self.edges[h.e].edge);
            let starts: Vec<f64> = if pole { lines.iter().filter(|l| same(&l.0, &h.from) || same(&l.1, &h.from)).map(|l| l.2).collect() } else { vec![h.trail[0].x] };
            for u in starts {
            let (mut at, mut left) = (h.from.clone(), lines.clone());
            loop {
                if let Some(j) = hi.iter().position(|h| same(&h.from, &at)) {
                    let (lo, mut hi) = (cycle(&lo, i), cycle(&hi, j));
                    // One turn on from where the lower loop starts. Sliding within a loop keeps it together.
                    let mut low = lo;
                    for (l, u) in [(&mut low, u), (&mut hi, u + TAU)] {
                        if bt::degenerated(&self.edges[l[0].e].edge) { let d = Vec2::new(u - l[0].trail[0].x, 0.0); self.slide(&mut l[0], d); }
                        settle(self, l, u);
                    }
                    let (v0, v1) = (low[0].trail[0].y, hi[0].trail[0].y);
                    let (a, b) = (low[0].from.clone(), hi[0].from.clone());
                    let (p, q) = (crate::geom::at(&bt::pnt(&a)), crate::geom::at(&bt::pnt(&b)));
                    let (up, m) = common.meridian(u, v0, v1)?;
                    if up(0.0).dist(p) > 1e-6 || up((v1 - v0).abs()).dist(q) > 1e-6 { return give_up("the seam misses its ends"); }
                    let e = self.edges.len();
                    self.edges.push(E::new(profile::edge(m, &a, &b, 0.0, (v1 - v0).abs())?, false, smallvec![]));
                    let half = |turned: bool| { let (from, to) = if turned { (b.clone(), a.clone()) } else { (a.clone(), b.clone()) }; Half { e, turned, from, to, leaves: Vec2::ZERO, arrives: Vec2::ZERO, trail: if turned { vec![Vec2::new(u, v1), Vec2::new(u, v0)] } else { vec![Vec2::new(u + TAU, v0), Vec2::new(u + TAU, v1)] }, curve: None } };
                    let mut order = low;
                    order.push(half(false));
                    order.extend(hi);
                    order.push(half(true));
                    let outline = order.iter().flat_map(|h| h.trail[..h.trail.len() - 1].to_vec()).collect();
                    return Ok((u, order, outline, Some((e, v0, v1))));
                }
                let Some(k) = left.iter().position(|(a, b, w)| level(*w, u) && (same(a, &at) || same(b, &at))) else { break };
                let (a, b, _) = left.swap_remove(k);
                at = if same(&a, &at) { b } else { a };
            }
            }
        }
        // The lines of its parts begin at other corners, as those of a hole do that came from two programs.
        if self.open.is_none() && self.corners_above(&lo, &hi, holes)? { return give_up("an edge was divided for it"); }
        give_up("the region goes around and has no line to open it along")
    }
}

/// Where a loop passes a line up the surface: the edge, the place in its turn, and between which places along the edge.
fn passes(l: &[Half], u: f64) -> Vec<(usize, f64, usize)> {
    let mut out = vec![];
    for (i, h) in l.iter().enumerate() { for (k, w) in h.trail.windows(2).enumerate() {
        let (a, b) = (w[0].x.min(w[1].x), w[0].x.max(w[1].x));
        let mut x = u + ((a - u) / TAU).ceil() * TAU;
        while x < b { out.push((i, x, k)); x += TAU; }
    } }
    out
}

/// Slides a loop so that it starts at `u`, each edge after the one before it.
fn settle(m: &Model, l: &mut [Half], u: f64) {
    let mut end = Vec2::new(u, l[0].trail[0].y);
    for h in l { let d = end.x - h.trail[0].x; m.slide(h, Vec2::new((d / TAU).round() * TAU, 0.0)); end = *h.trail.last().unwrap(); }
}

fn first_surf(m: &Model, g: &[usize]) -> Res<Surf> { Ok(m.face(g[0])?.surf.clone()) }

impl Common { fn wraps(&self) -> bool { matches!(self.kind, SurfKind::Torus { .. }) } }

impl Model {
    /// Joins edges between the same two faces where one goes on as the other.
    fn merge_edges(&mut self) -> Res<bool> {
        let uses = self.uses();
        let kinds: Vec<Option<Curve>> = self.edges.iter().zip(&uses).map(|(e, u)| if e.real && !u.is_empty() { Curve::of(&e.edge) } else { None }).collect();
        // Edge ends at every corner.
        let mut corner = IndexedMapOfShape::new();
        let mut at: Vec<Vec<Turned>> = vec![];
        for (i, u) in uses.iter().enumerate() {
            if u.is_empty() { continue; }
            for t in [false, true] {
                let v = self.ends((i, t)).0;
                if v.is_null() { continue; }
                let k = corner.add(v.as_shape());
                if k > at.len() { at.push(vec![]); }
                at[k - 1].push((i, t));
            }
        }
        let mut want = vec![];
        let sides = |i: usize| { let mut f: Vec<usize> = uses[i].iter().map(|u| u.0).chain(self.edges[i].far.map(|f| self.faces.len() + f)).collect(); f.sort(); f };
        let goes_on = |i: usize, j: usize| match (&kinds[i], &kinds[j]) {
            (Some(a), Some(b)) => match (a.kind, b.kind) {
                (CurveKind::Line { d, .. }, CurveKind::Line { d: e, .. }) => d.cross(e).norm() < 1e-9,
                (CurveKind::Circle { at: p, r }, CurveKind::Circle { at: q, r: s }) => (r - s).abs() < 1e-7 && p.o.dist(q.o) < 1e-7 && p.z.cross(q.z).norm() < 1e-9,
                _ => false,
            },
            _ => false,
        };
        // The edge that takes over at a corner: `(next, turned)` for each edge end.
        let mut next: HashMap<Turned, Turned> = HashMap::new();
        for v in &at {
            let [a, b] = v[..] else { continue };
            if a.0 == b.0 || !self.edges[a.0].real || !self.edges[b.0].real { continue; }
            let s = sides(a.0);
            let two = if self.sheet && self.want.is_none() { s.len() <= 2 } else { s.len() == 2 && s[0] != s[1] };
            if !two || s != sides(b.0) || !goes_on(a.0, b.0) { continue; }
            if !self.fixed.is_empty() && self.fixed.contains(&ShapeKey(self.ends(a).0.as_shape().clone())) { continue; }
            // Two lines may also turn back on each other.
            if let (Some(c), Some(d)) = (&kinds[a.0], &kinds[b.0]) && let (CurveKind::Line { d: u, .. }, CurveKind::Line { d: w, .. }) = (c.kind, d.kind) {
                let (u, w) = (if a.1 { -u } else { u }, if b.1 { -w } else { w });
                if u.dot(w) > 0.0 { continue; }
            }
            if let Some(f) = self.edges[a.0].far { want.push(f); continue; }
            // Leaving along `a` backwards leads into `b`.
            next.insert((a.0, !a.1), b);
            next.insert((b.0, !b.1), a);
        }
        if let Some(w) = &mut self.want { w.append(&mut want); }
        let mut done = vec![false; self.edges.len()];
        let mut changed = false;
        for i in 0..uses.len() {
            if done[i] || !(next.contains_key(&(i, false)) || next.contains_key(&(i, true))) { continue; }
            // Back to the first edge of the run, then forward.
            let mut first = (i, true);
            while let Some(n) = next.get(&first) { if n.0 == i { break; } first = *n; }
            let mut run = vec![(first.0, !first.1)];
            while let Some(n) = next.get(run.last().unwrap()) { if n.0 == run[0].0 { break; } run.push(*n); }
            for r in &run { done[r.0] = true; }
            match self.join(&run, &uses, &kinds) { Ok(()) => changed = true, Err(e) => note("edges stay apart", &e.message) }
        }
        Ok(changed)
    }

    fn join(&mut self, run: &[Turned], uses: &[Vec<(usize, bool)>], kinds: &[Option<Curve>]) -> Res<()> {
        let first = kinds[run[0].0].as_ref().because("internal error: no curve")?;
        let (a, b) = (self.ends(run[0]).0, self.ends(run[run.len() - 1]).1);
        let p = crate::geom::at(&bt::pnt(&a));
        let total: f64 = run.iter().map(|r| kinds[r.0].as_ref().map_or(0.0, |c| c.b - c.a)).sum();
        let curve = match first.kind {
            CurveKind::Line { .. } => profile::line(p, crate::geom::at(&bt::pnt(&b)))?,
            CurveKind::Circle { at, r } => {
                if total > TAU + 1e-7 { return give_up("an arc is longer than its circle"); }
                // The circle's own axis, turned so that the run goes along it.
                let z = if at.x.cross(at.y).dot(at.z) < 0.0 { -at.z } else { at.z };
                profile::circle(at.o, if run[0].1 { -z } else { z }, p - at.o, r)?
            }
            _ => return give_up("internal error: not a line or circle"),
        };
        let total = if (total - TAU).abs() < 1e-7 && matches!(first.kind, CurveKind::Circle { .. }) { TAU } else { total };
        // Straight and even on every curved face.
        let mut on: Vec<(usize, HCurve2d)> = vec![];
        for f in uses[run[0].0].iter().map(|u| u.0) {
            let face = self.face(f)?;
            if matches!(face.surf.kind, SurfKind::Plane) { continue; }
            let (mut start, mut sum) = (None, Vec2::ZERO);
            for (e, t) in run {
                // What was a seam once has two places on the face, one for each direction.
                let edge = self.along(*e, uses[*e].iter().any(|u| *u == (f, true)));
                let (c, x, y, _) = match &face.fresh { Some((s, _)) => bt::curve_on_surface_sl(&edge, Some(s), &Location::default()), None => bt::curve_on_surface(&edge, &face.face) };
                let c = c.because("an edge has no place on its face")?;
                let (p, q) = (at2(&c.d0(x).because(WHAT)?), at2(&c.d0(y).because(WHAT)?));
                if !crate::geom::straight(&c) { return give_up("an edge is not straight on its face"); }
                start.get_or_insert(if *t { q } else { p });
                sum += if *t { p - q } else { q - p };
            }
            let start = start.unwrap_or(Vec2::ZERO);
            if (sum.norm() - total).abs() > 1e-7 * (1.0 + total) || sum.x.abs().min(sum.y.abs()) > 1e-7 { return give_up("an edge does not run evenly on its face"); }
            let d = if sum.x.abs() > sum.y.abs() { Dir2d::new(sum.x.signum(), 0.0) } else { Dir2d::new(0.0, sum.y.signum()) }.because(WHAT)?;
            on.push((f, Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(start.x, start.y), d)))));
        }
        let edge = profile::edge(curve, &a, &b, 0.0, total)?;
        let tol = run.iter().map(|r| bt::tolerance_edge(&self.edges[r.0].edge)).fold(1e-7, f64::max);
        Builder.update_edge_tol(&edge, tol).because(WHAT)?;
        for (f, c) in on {
            let face = self.face(f)?;
            let (s, l) = match &face.fresh { Some((s, _)) => (Some(s.clone()), Location::default()), None => bt::surface(&face.face) };
            Builder.update_edge_pcurve(&edge, Some(c), s.as_ref(), &l, tol).because(WHAT)?;
            Builder.range_on_surface(&edge, s.as_ref(), &l, 0.0, total).because(WHAT)?;
        }
        let k = self.edges.len();
        let tags = joined(run.iter().map(|r| &self.edges[r.0].tags));
        self.edges.push(E::new(edge, true, tags));
        let along: HashMap<usize, bool> = run.iter().copied().collect();
        for f in uses[run[0].0].iter().map(|u| u.0) {
            let Some(f) = &mut self.faces[f] else { continue };
            for w in &mut f.wires {
                let mut put = false;
                let old = std::mem::take(w);
                for (e, t) in old {
                    match along.get(&e) { None => w.push((e, t)), Some(r) if !put => { put = true; w.push((k, t != *r)); } _ => {} }
                }
            }
            f.dirty = true;
        }
        Ok(())
    }

    /// The finished body.
    fn build(&self) -> Res<Body> {
        let mut made: Vec<(Shape, &F)> = vec![];
        for f in self.faces.iter().flatten() {
            let face = if !f.dirty { f.face.clone() } else {
                let (s, l, tol) = match &f.fresh { Some((s, t)) => (Some(s.clone()), Location::default(), *t), None => { let (s, l) = bt::surface(&f.face); (s, l, bt::tolerance_face(&f.face)) } };
                let face = Builder.make_face_loc(s, &l, tol);
                for w in &f.wires {
                    let e: Vec<Edge> = w.iter().map(|(e, t)| self.edges[*e].edge.oriented(if *t { Orientation::Reversed } else { Orientation::Forward })).collect();
                    Builder.add(face.as_shape(), profile::close(&e)?.as_shape()).because(WHAT)?;
                }
                face
            };
            made.push((face.oriented(if f.turned { Orientation::Reversed } else { Orientation::Forward }).into_shape(), f));
        }
        let shape = if self.sheet { if let [(one, _)] = &made[..] { one.clone() } else { compound(made.iter().map(|m| m.0.clone()))? } } else {
            let solid = Builder.make_solid();
            for i in 0..self.shells {
                let shell = Builder.make_shell();
                for (s, f) in &made { if f.shell == i { Builder.add(shell.as_shape(), s).because(WHAT)?; } }
                shell.as_shape().set_closed(true);
                Builder.add(solid.as_shape(), shell.as_shape()).because(WHAT)?;
            }
            occt_brepbuilder2::brep_lib::encode_regularity(solid.as_shape(), 1e-6).because(WHAT)?;
            solid.into_shape()
        };
        let parts = Parts::of(&shape);
        let faces = crate::body::Index::new(made.iter().map(|m| &m.0));
        let edges = crate::body::Index::new(self.edges.iter().map(|e| e.edge.as_shape()));
        let f = parts.faces.iter().map(|f| faces.get(f.as_shape()).map(|i| made[i].1.tags.clone()).because("internal error: an unknown face")).collect::<Res<_>>()?;
        let e = parts.edges.iter().map(|e| edges.get(e.edge.as_shape()).map(|i| self.edges[i].tags.clone()).because("internal error: an unknown edge")).collect::<Res<_>>()?;
        Ok(Body::new(shape, parts, f, e))
    }
}

/// Whether touching faces lie in one surface, two edges continue each other, or a torus has another form.
pub fn wanted(b: &Body) -> bool {
    let Ok(surf) = b.parts.faces.iter().map(Surf::of).collect::<Res<Vec<_>>>() else { return false };
    if surf.iter().any(|s| s.ring().is_some()) { return true; }
    if b.parts.edges.iter().any(|e| matches!(&e.sides[..], [x, y] if x.face != y.face && surf[x.face].same(&surf[y.face]))) { return true; }
    let mut corner = IndexedMapOfShape::new();
    let mut at: Vec<Vec<usize>> = vec![];
    for (i, e) in b.parts.edges.iter().enumerate() {
        let (v, w) = top_exp::vertices(&e.edge, false);
        for v in [v, w] { if !v.is_null() { let k = corner.add(v.as_shape()); if k > at.len() { at.push(vec![]); } at[k - 1].push(i); } }
    }
    at.iter().any(|v| matches!(v[..], [i, j] if i != j && {
        let faces = |k: usize| { let mut f: Vec<usize> = b.parts.edges[k].sides.iter().map(|s| s.face).collect(); f.sort(); f };
        let kind = |k: usize| Curve::of(&b.parts.edges[k].edge).map(|c| c.kind);
        faces(i) == faces(j) && matches!((kind(i), kind(j)), (Some(CurveKind::Line { .. }), Some(CurveKind::Line { .. })) | (Some(CurveKind::Circle { .. }), Some(CurveKind::Circle { .. })))
    }))
}

/// Keeps the body as it is where merging is not possible or would change its shape.
pub fn merge(b: Body) -> Body {
    if b.tidy() { return b; }
    let done = guard(WHAT, || {
        let mut m = Model::new(&b, None)?;
        let mut changed = false;
        for i in 0..m.faces.len() { match m.to_torus(i) { Ok(c) => changed |= c, Err(e) => note("a round stays as it is", &e.message) } }
        let mut uses = m.uses();
        for g in m.groups() { match m.merge_group(&g, &mut uses) { Ok(()) => changed = true, Err(e) => note("faces stay apart", &e.message) } }
        changed |= m.merge_edges()?;
        if !changed { return Ok(None); }
        let n = m.build()?;
        let (x, y) = (b.mass()?, n.mass()?);
        let size = b.bounds()?.union(Aabb3::EMPTY).size().norm();
        if n.parts.open_edges() > if b.sheet { usize::MAX - 1 } else { b.parts.open_edges() } || (x.volume - y.volume).abs() > 1e-9 * x.area * size || (x.area - y.area).abs() > 1e-9 * x.area { note(WHAT, &(x, y, n.parts.open_edges())); return give_up("merging changed the shape"); }
        Ok(Some(n))
    });
    match done { Ok(Some(n)) => n, Ok(None) => b, Err(e) => { note("merge", &e.message); b } }.settled()
}

/// Whether a round face is opened along a line that runs aslant around it.
fn aslant(f: &F, edges: &[E]) -> bool {
    if matches!(f.surf.kind, SurfKind::Plane) { return false; }
    let mut seen = HashSet::new();
    f.wires.iter().flatten().any(|(e, _)| !seen.insert(*e) && {
        let (c, a, b, _) = bt::curve_on_surface(&edges[*e].edge, &f.face);
        c.is_some_and(|c| matches!((c.d0(a), c.d0(b)), (Ok(p), Ok(q)) if (p.x() - q.x()).abs() > 1e-6 && (p.y() - q.y()).abs() > 1e-6))
    })
}

/// Some files leave out where a round face is opened, and reading them takes a line between two corners for that, which may run
/// aslant. A cut across such a line can lose parts of the face, so it gets one straight up the surface. The corner that only the
/// old line had goes away.
pub fn upright(b: Body) -> Body {
    let done = guard(WHAT, || {
        let twice = b.parts.edges.len() < b.parts.faces.iter().map(|f| all(f.as_shape(), ShapeEnum::Edge).len()).sum::<usize>();
        if !twice || b.sheet { return Ok(None); }
        let m = Model::new(&b, None)?;
        let g: Vec<usize> = (0..m.faces.len()).filter(|i| m.faces[*i].as_ref().is_some_and(|f| aslant(f, &m.edges))).collect();
        if g.is_empty() { return Ok(None); }
        let mut m = m;
        let mut corners: HashSet<ShapeKey> = (0..m.edges.len()).filter(|e| m.edges[*e].real).flat_map(|e| { let (v, w) = m.ends((e, false)); [v, w] }).map(|v| ShapeKey(v.as_shape().clone())).collect();
        let mut uses = m.uses();
        let mut changed = false;
        for i in g {
            let old: Vec<Vertex> = uses.iter().enumerate().filter(|(_, u)| u.len() == 2 && u.iter().all(|u| u.0 == i)).flat_map(|(e, _)| { let (v, w) = m.ends((e, false)); [v, w] }).collect();
            match m.merge_group(&[i], &mut uses) {
                Ok(()) => { changed = true; for v in old { corners.remove(&ShapeKey(v.as_shape().clone())); } }
                Err(e) => note("a line stays aslant", &e.message),
            }
        }
        if !changed { return Ok(None); }
        m.fixed = corners;
        m.merge_edges()?;
        let n = m.build()?;
        let (x, y) = (b.mass()?, n.mass()?);
        let size = b.bounds()?.size().norm();
        if n.parts.open_edges() > b.parts.open_edges() || (x.volume - y.volume).abs() > 1e-6 * x.area * size || (x.area - y.area).abs() > 1e-6 * x.area { note(WHAT, &(x, y, n.parts.open_edges())); return give_up("merging changed the shape"); }
        Ok(Some(n))
    });
    match done { Ok(Some(n)) => n, Ok(None) => b, Err(e) => { note("upright", &e.message); b } }
}

/// The same for some faces of a body. `far` are the edges where they meet others that take no part, and which faces those are.
/// They must have been merged before. If some of them are needed after all, it tells which.
/// An edge may not go on past the corners `fixed`.
pub fn merge_near(b: &Body, far: &HashMap<ShapeKey, usize>, fixed: HashSet<ShapeKey>) -> Res<Result<Body, Vec<usize>>> {
    let mut m = Model { fixed, ..Model::new(b, Some(far))? };
    let mut changed = false;
    for i in 0..m.faces.len() { match m.to_torus(i) { Ok(c) => changed |= c, Err(e) => note("a round stays as it is", &e.message) } }
    let mut uses = m.uses();
    for g in m.groups() { match m.merge_group(&g, &mut uses) { Ok(()) => changed = true, Err(e) => note("faces stay apart", &e.message) } }
    changed |= m.merge_edges()?;
    match m.want.take() { Some(w) if !w.is_empty() => return Ok(Err(w)), _ => {} }
    if !changed { return Ok(Ok(b.clone())); }
    let n = m.build()?;
    let (x, y) = (b.mass()?, n.mass()?);
    let size = b.bounds()?.size().norm();
    if (x.area - y.area).abs() > 1e-9 * x.area || x.center.dist(y.center) > 1e-7 * size { note(WHAT, &(x, y)); return give_up("merging changed the shape"); }
    // What the port keeps about edges between faces that go over into each other smoothly.
    let old: HashSet<ShapeKey> = m.edges.iter().filter(|e| e.old).map(|e| ShapeKey(e.edge.as_shape().clone())).collect();
    for e in &n.parts.edges {
        let [x, y] = &e.sides[..] else { continue };
        if !old.contains(&ShapeKey(e.edge.as_shape().clone())) { occt_brepbuilder2::brep_lib::encode_regularity_edge(&e.edge, &n.parts.faces[x.face], &n.parts.faces[y.face], 1e-6).because(WHAT)?; }
    }
    Ok(Ok(n))
}
