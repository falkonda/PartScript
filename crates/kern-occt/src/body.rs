//! A solid or flat sheet with the features its faces and edges came from.
use crate::fail::{Explain, Res};
use crate::geom::{Curve, CurveKind, motion};
use crate::measure::{Carry, Info, Raw, Weight, measure, weigh};
use crate::rest::Home;
use crate::tri::{self, Net};
use crate::worked::Worked;
use kern_math::{Aabb3, Transform, Vec3};
use kern_script::kernel::{EdgeInfo, FaceInfo, KernelError, Mass};
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, top_exp};
use std::sync::{Arc, Mutex, OnceLock};
use std::sync::atomic::{AtomicU64, Ordering};

/// Features that own a face or edge, the first one first; more than one where touching faces
/// in one plane or cylinder became one.
pub type Tags = smallvec::SmallVec<[u32; 2]>;
/// The passes along an edge.
pub type Sides = smallvec::SmallVec<[Side; 2]>;

/// One pass of a face's boundary along an edge.
#[derive(Clone, Debug)]
pub struct Side {
    pub face: usize,
    /// Position of the wire in the face, and of this pass in the wire.
    pub wire: usize,
    pub at: u32,
    /// Runs against the edge, as seen with the material on the left.
    pub reversed: bool,
}

pub struct RealEdge {
    pub edge: Edge,
    /// Two for a closed body, one at the rim of a sheet.
    pub sides: Sides,
    /// Numbers for its two corners. Two corners may have the same one, but one corner has always the same.
    pub ends: [u32; 2],
}

/// The parts of a shape in a fixed order, without seams and points that pose as edges.
pub struct Parts {
    pub faces: Vec<Face>,
    pub edges: Vec<RealEdge>,
    /// Seams, and points that pose as edges.
    pub left_out: Vec<RealEdge>,
    /// What is known of each face by itself. Bodies with the same face share it.
    pub rows: Vec<Arc<Row>>,
    pub index: Index,
}

/// One pass of an edge in a loop.
pub struct Pass { pub edge: Edge, /** Runs against the loop. None if it lies inside of the face. */ pub reversed: Option<bool>, degenerated: bool, pub ends: [u32; 2] }

/// What the loops of a face have been found to enclose, and as seen from where.
pub type Enclosed = ([Vec3; 3], bool, [f64; 3]);

/// A loop of a face. A hole stays the same one when the face is cut somewhere else.
pub struct Ring {
    pub passes: Vec<Pass>,
    mids: OnceLock<Vec<Option<Vec3>>>,
    room: OnceLock<Option<Aabb3>>,
    /// How large a box around it is on the surface.
    pub reach: OnceLock<Option<f64>>,
    /// Its part of the integrals over a flat face.
    pub sum: Mutex<Option<Enclosed>>,
}
impl Ring {
    pub fn of(wire: &Shape) -> Self {
        let number = |v: &Shape| if v.is_null() { 0 } else { let h = v.hash_code(); (h ^ (h >> 32)) as u32 };
        let passes = children(wire).into_iter().filter(|e| e.shape_type() == ShapeEnum::Edge).map(|e| {
            let reversed = match e.orientation() { Orientation::Forward => Some(false), Orientation::Reversed => Some(true), _ => None };
            let edge = Edge::from_shape_unchecked(e).oriented(Orientation::Forward);
            let (v, w) = top_exp::vertices(&edge, false);
            Pass { degenerated: bt::degenerated(&edge), ends: [number(v.as_shape()), number(w.as_shape())], edge, reversed }
        }).collect();
        Self { passes, mids: OnceLock::new(), room: OnceLock::new(), reach: OnceLock::new(), sum: Mutex::new(None) }
    }
    /// Halfway along each edge.
    pub fn mids(&self) -> &[Option<Vec3>] { self.mids.get_or_init(|| self.passes.iter().map(|p| { let c = Curve::of(&p.edge)?; Some(c.d0(0.5 * (c.a + c.b))) }).collect()) }
    /// The box around it, if it is known exactly.
    pub fn room(&self) -> Option<Aabb3> {
        *self.room.get_or_init(|| self.passes.iter().try_fold(Aabb3::EMPTY, |b, p| { let c = Curve::of(&p.edge)?; (!matches!(c.kind, CurveKind::Other)).then(|| b.union(c.bounds())) }))
    }
}

/// The loops of a face, and what is found out about the face.
pub struct Row { pub rings: Vec<Arc<Ring>>, elementary: OnceLock<bool>, /** How it lies, and whether it is hollow. */ pub sits: OnceLock<(crate::show::Sits, bool)> }
impl Row {
    pub fn of(f: &Face) -> Self { Self::with(children(&f.oriented(Orientation::Forward).into_shape()).iter().map(|w| Arc::new(Ring::of(w))).collect()) }
    pub fn with(rings: Vec<Arc<Ring>>) -> Self { Self { rings, elementary: OnceLock::new(), sits: OnceLock::new() } }
}

impl Parts {
    pub fn of(shape: &Shape) -> Self {
        let faces = Self::faces_of(shape);
        let rows = faces.iter().map(|f| Arc::new(Row::of(f))).collect();
        Self::with(faces, rows)
    }
    /// What is known of the faces is known already.
    pub fn again(shape: &Shape, rows: Vec<Arc<Row>>) -> Self { Self::with(Self::faces_of(shape), rows) }
    pub fn faces_of(shape: &Shape) -> Vec<Face> {
        let mut faces: Vec<Face> = vec![];
        let mut seen = IndexedMapOfShape::new();
        let mut ex = Explorer::find(shape, ShapeEnum::Face);
        while ex.more() {
            let f = ex.current();
            if !seen.contains(f) { seen.add(f); faces.push(Face::from_shape_unchecked(f.clone())); }
            ex.next();
        }
        faces
    }
    /// From faces that are all different.
    pub fn with(faces: Vec<Face>, rows: Vec<Arc<Row>>) -> Self {
        let mut map = IndexedMapOfShape::new();
        let mut edges: Vec<RealEdge> = vec![];
        let mut gone: Vec<bool> = vec![];
        for (i, (f, row)) in faces.iter().zip(&rows).enumerate() {
            let turned = f.as_shape().orientation() == Orientation::Reversed;
            for (w, ring) in row.rings.iter().enumerate() {
                for (at, p) in ring.passes.iter().enumerate() {
                    let n = map.extent();
                    let k = map.add(p.edge.as_shape());
                    if k > n { edges.push(RealEdge { edge: p.edge.clone(), sides: Sides::new(), ends: p.ends }); gone.push(p.degenerated); }
                    if let Some(r) = p.reversed { edges[k - 1].sides.push(Side { face: i, wire: w, at: at as u32, reversed: r != turned }); }
                }
            }
        }
        let mut places = Vec::with_capacity(edges.len());
        let mut n = 0;
        for (e, gone) in edges.iter().zip(gone) { if gone || e.sides.len() == 2 && e.sides[0].face == e.sides[1].face { places.push(u32::MAX); } else { places.push(n); n += 1; } }
        let mut left_out = vec![];
        if (n as usize) < edges.len() { let mut i = 0; (edges, left_out) = edges.into_iter().partition(|_| { i += 1; places[i - 1] != u32::MAX }); }
        Self { faces, edges, left_out, rows, index: Index { map, places } }
    }
    /// Faces alone.
    pub fn bare(faces: Vec<Face>) -> Self { let rows = faces.iter().map(|_| Arc::new(Row::with(vec![]))).collect(); Self::with(faces, rows) }
    /// Halfway along an edge.
    pub fn mid(&self, e: usize) -> Option<Vec3> { let s = self.edges[e].sides.first()?; self.rows[s.face].rings[s.wire].mids()[s.at as usize] }
    /// The port sees the surface of a face as one of its simple kinds.
    pub fn elementary(&self, i: usize) -> bool { *self.rows[i].elementary.get_or_init(|| crate::measure::elementary(&self.faces[i])) }

    /// Every edge has material on exactly one side of each of its two faces.
    pub fn open_edges(&self) -> usize { self.edges.iter().filter(|e| e.sides.len() != 2 || e.sides[0].reversed == e.sides[1].reversed).count() }

    pub fn face_index(&self) -> Index { Index::new(self.faces.iter().map(|f| f.as_shape())) }
    /// Finds its edges.
    pub fn edge_index(&self) -> &Index { &self.index }
}

/// Finds a face or edge of the port in a list.
pub struct Index { map: IndexedMapOfShape, /** Where each of them stands in the list, if some were left out. */ places: Vec<u32> }

impl Index {
    pub fn new<'a>(it: impl Iterator<Item = &'a Shape>) -> Self {
        let mut map = IndexedMapOfShape::new();
        it.for_each(|s| { map.add(s); });
        Self { map, places: vec![] }
    }
    /// How many different ones it holds.
    pub fn len(&self) -> usize { self.map.extent() }
    pub fn get(&self, s: &Shape) -> Option<usize> { { let i = self.map.find_index(s).checked_sub(1)?; match self.places.get(i) { None => Some(i), Some(n) => (*n != u32::MAX).then_some(*n as usize) } } }
}

pub fn children(s: &Shape) -> Vec<Shape> {
    let mut v = vec![];
    let mut it = occt_topo::topods::Iterator::of(s);
    while it.more() { v.push(it.value().clone()); it.next(); }
    v
}

pub fn all(s: &Shape, kind: ShapeEnum) -> Vec<Shape> {
    let mut m = IndexedMapOfShape::new();
    let mut ex = Explorer::find(s, kind);
    let mut v = vec![];
    while ex.more() {
        if !m.contains(ex.current()) { m.add(ex.current()); v.push(ex.current().clone()); }
        ex.next();
    }
    v
}

pub fn compound(v: impl IntoIterator<Item = Shape>) -> Res<Shape> {
    let c = Builder.make_compound();
    for s in v { Builder.add(c.as_shape(), &s).because("the solids cannot be put together")?; }
    Ok(c.into_shape())
}

/// Turns by quarters only, so that a tight box stays one.
fn square(t: &Transform) -> bool { [Vec3::X, Vec3::Y, Vec3::Z].into_iter().all(|v| { let d = t.direction(v); [d.x, d.y, d.z].into_iter().all(|x| x.abs() < 1e-12 || (x.abs() - 1.0).abs() < 1e-12) }) }

/// The box around a box that was moved.
pub fn moved_box(b: Aabb3, t: &Transform) -> Aabb3 {
    if b.is_empty() { return b; }
    Aabb3::from_points((0..8).map(|i| t.point(Vec3::new(if i & 1 == 0 { b.min.x } else { b.max.x }, if i & 2 == 0 { b.min.y } else { b.max.y }, if i & 4 == 0 { b.min.z } else { b.max.z }))))
}

pub struct Inner {
    pub shape: Shape,
    /// Faces without thickness, such as a section.
    pub sheet: bool,
    pub parts: Parts,
    /// The triangles, if there is nothing else.
    pub net: Option<Net>,
    pub face_tags: Vec<Tags>,
    pub edge_tags: Vec<Tags>,
    pub(crate) id: u64,
    /// The same shape in another place, which knows its sizes already, and the way from there.
    kin: OnceLock<(Body, Transform)>,
    /// What is known of its faces from the body it was made from, until it has been measured.
    carry: Mutex<Option<Arc<Carry>>>,
    info: Worked<Res<Info>>,
    /// What was measured, before it is told. That of a copy is with the body it is a copy of.
    raw: Worked<Res<(Arc<Raw>, Mass)>>,
    weight: Worked<Res<Weight>>,
    reach: Worked<Aabb3>,
    tidy: Worked<bool>,
    pub lies: Worked<Res<Vec<crate::show::Lie>>>,
}

/// One connected solid or sheet.
pub struct Body { /** Only who works with it holds all of it. */ full: OnceLock<Arc<Inner>>, home: Arc<Home> }
impl Clone for Body { fn clone(&self) -> Self { Self { full: OnceLock::new(), home: self.home.clone() } } }

impl std::ops::Deref for Body {
    type Target = Inner;
    fn deref(&self) -> &Inner { self.full.get_or_init(|| self.home.wake()) }
}

impl From<Inner> for Body { fn from(b: Inner) -> Self { Self { full: OnceLock::new(), home: Home::new(b) } } }

impl Inner {
    /// As it was before it rested.
    pub(crate) fn again(id: u64, shape: Shape, sheet: bool, parts: Parts, face_tags: Vec<Tags>, edge_tags: Vec<Tags>, was: Option<(Arc<Raw>, Mass)>, carry: Option<Arc<Carry>>, tidy: Option<bool>) -> Self {
        let t = Worked::new();
        if let Some(v) = tidy { t.get_or(|| v); }
        let raw = Worked::new();
        if let Some(w) = was { raw.get_or(|| Ok(w)); }
        Self { id, shape, sheet, parts, net: None, face_tags, edge_tags, kin: OnceLock::new(), carry: Mutex::new(carry), info: Worked::new(), raw, weight: Worked::new(), reach: Worked::new(), tidy: t, lies: Worked::new() }
    }
    pub(crate) fn kin(&self) -> Option<&(Body, Transform)> { self.kin.get() }
    pub(crate) fn tidied(&self) -> Option<bool> { self.tidy.get().copied() }
    /// What was measured, and what is known of its faces if nothing was.
    pub(crate) fn measured(&self) -> (Option<(Arc<Raw>, Mass)>, Option<Arc<Carry>>) {
        (self.raw.get().and_then(|r| r.as_ref().ok()).cloned(), self.carry.lock().ok().and_then(|c| c.clone()))
    }
}

impl Body {
    pub fn new(shape: Shape, parts: Parts, face_tags: Vec<Tags>, edge_tags: Vec<Tags>) -> Self { let sheet = shape.shape_type() != ShapeEnum::Solid; Self::with(shape, parts, face_tags, edge_tags, sheet, None) }
    pub(crate) fn netted(shape: Shape, parts: Parts, face_tags: Vec<Tags>, net: Net) -> Self { let sheet = !net.closed(); Self::with(shape, parts, face_tags, vec![], sheet, Some(net)) }
    fn with(shape: Shape, parts: Parts, face_tags: Vec<Tags>, edge_tags: Vec<Tags>, sheet: bool, net: Option<Net>) -> Self {
        debug_assert!(parts.faces.len() == face_tags.len() && parts.edges.len() == edge_tags.len());
        static NEXT: AtomicU64 = AtomicU64::new(1);
        Self::from(Inner { id: NEXT.fetch_add(1, Ordering::Relaxed), shape, sheet, parts, net, face_tags, edge_tags, kin: OnceLock::new(), carry: Mutex::new(None), info: Worked::new(), raw: Worked::new(), weight: Worked::new(), reach: Worked::new(), tidy: Worked::new(), lies: Worked::new() })
    }

    /// Everything in it belongs to one feature.
    pub fn made(shape: Shape, feature: u32) -> Self {
        let parts = Parts::of(&shape);
        let (f, e) = (vec![smallvec![feature]; parts.faces.len()], vec![smallvec![feature]; parts.edges.len()]);
        Self::new(shape, parts, f, e)
    }

    /// The same shape as `kin`, put somewhere else, as [`crate::show::apart`] tells. It costs next to nothing: everything
    /// that is known of `kin` holds here as well.
    pub fn like(kin: &Self, shape: Shape, feature: u32) -> Self {
        if let Some(n) = &kin.net {
            let t = motion(&shape.location().multiplied(&kin.shape.location().inverted())).unwrap_or(Transform::IDENTITY);
            return crate::tri::with(shape, n.moved(&t), smallvec![feature]);
        }
        let b = Self::made(shape, feature);
        let kin = kin.kin().map_or(kin, |k| k.0);
        if let Some(t) = crate::show::apart(kin, &b) {
            let _ = b.kin.set((kin.clone(), t));
            // it has little of its own
            let [f, e] = b.count();
            let _ = b.home.news.set([f / 4, e / 2]);
        }
        b
    }
    /// The body that this one is a copy of, and the way from there to here.
    pub fn kin(&self) -> Option<(&Self, &Transform)> { self.kin.get().map(|k| (&k.0, &k.1)) }
    /// A number for this very body, which no other one ever gets while the program runs.
    pub fn id(&self) -> u64 { self.home.id }
    /// Puts it to rest at once, for those who do not hold all of it already.
    #[cfg(test)]
    pub(crate) fn rested(&self) -> Self { let b = self.clone(); self.home.sleep(); assert!(!self.home.is_awake()); b }
    /// How many faces and edges it has. That does not wake it.
    pub fn count(&self) -> [usize; 2] { [self.home.faces, self.home.edges] }

    pub fn info(&self) -> Res<&Info> {
        self.info.get_or(|| {
            // (a box that is turned some other way is no longer tight)
            if let Some((k, t)) = self.kin() && square(t) && let Ok(i) = k.info() { return Ok(i.moved(t, self)); }
            if let Some(m) = self.mesh() { let (mass, bounds) = (self.mass()?, m.bounds()); return Ok(Info { faces: vec![tri::face(m, bounds, mass.area, &self.face_tags[0])], edges: vec![], mass, bounds }); }
            let (r, m) = self.raw()?;
            Ok(crate::measure::told(self, r, *m))
        }).as_ref().map_err(KernelError::clone)
    }
    /// What was measured alone, for a body that is neither a copy nor made of triangles.
    fn raw(&self) -> Res<&(Arc<Raw>, Mass)> {
        self.raw.get_or(|| {
            let r = measure(self, &self.weight, self.carry());
            if let Ok(mut c) = self.carry.lock() { *c = None; }
            r
        }).as_ref().map_err(KernelError::clone)
    }
    fn plain(&self) -> bool { self.kin().is_none() && self.net.is_none() }
    /// What was measured, if it was.
    pub(crate) fn known_raw(&self) -> Option<&Arc<Raw>> { Some(&self.raw.get()?.as_ref().ok()?.0) }
    /// The boxes of its faces, without putting everything else into words.
    pub(crate) fn rooms(&self) -> Res<Vec<Aabb3>> { Ok(if self.plain() { self.raw()?.0.rooms().collect() } else { self.faces()?.iter().map(|f| f.bounds).collect() }) }
    /// What matters of its faces where they are held against each other.
    pub(crate) fn looks(&self) -> Res<Vec<crate::measure::Look>> { Ok(if self.plain() { self.raw()?.0.looks().collect() } else { self.faces()?.iter().map(|f| crate::measure::Look { kind: f.kind, convex: f.convex, bounds: f.bounds, mid: f.mid }).collect() }) }
    fn carry(&self) -> Option<Arc<Carry>> { self.carry.lock().ok()?.clone() }
    /// What this body and another one have in common.
    pub(crate) fn same_as(&self, from: &Body) -> crate::measure::Carried {
        let (faces, edges) = (Index::new(from.parts.faces.iter().map(|f| f.as_shape())), from.index());
        crate::measure::Carried {
            faces: self.parts.faces.iter().map(|f| faces.get(f.as_shape()).filter(|i| from.parts.faces[*i].orientation() == f.orientation())).collect(),
            edges: self.parts.edges.iter().map(|e| edges.get(e.edge.as_shape())).collect(), from: from.clone(),
        }
    }
    /// Finds its edges.
    pub(crate) fn index(&self) -> &Index { self.parts.edge_index() }
    pub(crate) fn carrying(self, c: Option<Carry>) -> Self {
        if let Some(c) = &c { let _ = self.home.news.set(c.news()); }
        if let Ok(mut l) = self.carry.lock() { *l = c.map(Arc::new); }
        self
    }
    /// How many faces and edges it does not share with the body that it was made from.
    pub fn news(&self) -> [usize; 2] { *self.home.news.get().unwrap_or(&self.count()) }
    /// What was measured before, if anything.
    pub fn known(&self) -> Option<&Info> { if self.known_raw().is_some() { return self.info().ok(); } self.info.get()?.as_ref().ok() }
    /// A box about as large as the body, always the same one for it. It comes much sooner than [`Body::bounds`].
    pub fn reach(&self) -> Aabb3 {
        match self.kin() { Some((k, t)) => moved_box(k.reach(), t), None => *self.reach.get_or(|| if let Some(m) = self.mesh() { m.bounds() } else { crate::measure::rough_box(self) }) }
    }
    pub fn faces(&self) -> Res<&[FaceInfo]> { Ok(&self.info()?.faces) }
    pub fn edges(&self) -> Res<&[EdgeInfo]> { Ok(&self.info()?.edges) }
    /// That of a copy is the same, however it is turned.
    pub fn mass(&self) -> Res<Mass> {
        if let Some(Ok((_, m))) = self.raw.get() { return Ok(*m); }
        if let Some(i) = self.known() { return Ok(i.mass); }
        if let Some((k, t)) = self.kin() { let m = k.mass()?; return Ok(Mass { center: t.point(m.center), ..m }); }
        self.weight.get_or(|| if let Some(m) = self.mesh() { Ok(Weight::only(tri::mass(m, self.sheet))) } else { weigh(self, self.carry()) }).as_ref().map(|w| w.mass).map_err(KernelError::clone)
    }
    /// It went through [`crate::merge::merge`]. What still stands apart after that cannot be merged, and is not tried again and again.
    pub(crate) fn settled(self) -> Self { let _ = self.home.settled.set(()); self }
    /// Whether [`crate::merge::merge`] has nothing to do.
    pub fn tidy(&self) -> bool { self.home.settled.get().is_some() || *self.tidy.get_or(|| !crate::merge::wanted(self)) }
    /// Whether [`Body::mass`] answers at once. For free-form faces it may take seconds.
    pub fn is_weighed(&self) -> bool { self.raw.get().is_some() || self.info.get().is_some() || self.weight.get().is_some() || self.kin().is_some_and(|k| k.0.is_weighed()) }
    pub fn bounds(&self) -> Res<Aabb3> { if self.plain() && self.info.get().is_none() { Ok(self.raw()?.0.bounds().0) } else { Ok(self.info()?.bounds) } }

    pub fn face(&self, i: usize) -> Res<&Face> { self.parts.faces.get(i).because("internal error: no such face") }
    pub fn edge(&self, i: usize) -> Res<&Edge> { Ok(&self.parts.edges.get(i).because("internal error: no such edge")?.edge) }
}
