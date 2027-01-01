//! Everything a STEP file of another program holds: solids and surfaces, large assemblies too, and what of it could not be read.
use crate::body::{Body, all, compound};
use crate::fail::{Explain, Res, guard, note};
use crate::geom::motion;
use crate::merge::upright;
use kern_math::{Aabb3, Transform};
use kern_script::kernel::{Ctx, KernelError};
use occt_topo::{Orientation, Shape, ShapeEnum};
use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap};
use std::sync::{Mutex, OnceLock};

/// A solid or a surface, where it stands in the file's assembly.
pub struct Piece {
    pub body: Body,
    /// Its place in the file: all solids first, then all surfaces. Those that were lost are counted too.
    pub nth: usize,
}

/// What is missing from the file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lost {
    /// As in [`Piece::nth`].
    pub nth: usize,
    /// It should have been a solid; else a surface.
    pub solid: bool,
    /// So many of its faces, or none where all of it is missing.
    pub faces: Option<usize>,
}

#[derive(Default)]
pub struct Brought { pub pieces: Vec<Piece>, pub lost: Vec<Lost> }

/// Looks on while a file is read, from any thread.
pub trait Eyes: Sync {
    /// So many shapes are ready, of so many.
    fn heard(&self, _done: usize, _of: usize) {}
    /// Comes once, before anything is there: about where all of it will be, and how many faces it will have.
    fn begins(&self, _reach: Aabb3, _faces: usize) {}
    /// A body is there, the very one that comes in [`Brought`] later. The places are those it stands in, each with its
    /// [`Piece::nth`] and the way from this body to it. What is done here is done on many cores at once.
    fn ready(&self, _body: &Body, _places: &[(usize, Transform)]) {}
}
impl<F: Fn(usize, usize) + Sync> Eyes for F { fn heard(&self, done: usize, of: usize) { self(done, of); } }

/// Makes a body of every shape as soon as it is there.
struct Early<'a> {
    cx: &'a Ctx, eyes: &'a dyn Eyes,
    /// The number of each solid and surface, solids first.
    no: OnceLock<Vec<usize>>,
    /// The bodies by the place in the file where each stands first, and the shapes they were made of.
    made: Mutex<HashMap<usize, (Shape, Body)>>,
}
impl occt_io::StepEyes for Early<'_> {
    fn heard(&self, done: usize, of: usize) -> bool { self.eyes.heard(done, of); !self.cx.cancel.is_cancelled() }
    fn begins(&self, all: &occt_io::StepOutlook) {
        let firm = all.solid.iter().filter(|s| **s).count();
        let mut next = [firm, 0];
        let no = all.solid.iter().map(|s| { let n = &mut next[usize::from(*s)]; *n += 1; *n - 1 }).collect();
        // (a file without places is gone through a second time in another way)
        let _ = self.no.set(no);
        if let Some(b) = all.reach { self.eyes.begins(Aabb3::from_points(b.map(|p| kern_math::Vec3::new(p.x(), p.y(), p.z()))), all.faces); }
    }
    fn ready(&self, shapes: &[Shape], places: &[occt_io::StepPlace]) {
        // a surface in several pieces is put together later
        let ([shape], [first, ..], false) = (shapes, places, self.cx.cancel.is_cancelled()) else { return };
        let done = guard("a body cannot be read", || {
            let mut shape = shape.clone();
            if !first.at.is_identity() { shape.move_(&first.at); }
            let body = upright(Body::made(shape.clone(), self.cx.feature));
            if let Ok(mut m) = self.made.lock() { m.insert(first.nth, (shape, body.clone())); }
            let (home, no) = (first.at.inverted(), self.no.get());
            let places: Vec<(usize, Transform)> = places.iter().filter_map(|p| Some((*no?.get(p.nth)?, motion(&p.at.multiplied(&home))?))).collect();
            self.eyes.ready(&body, &places);
            Ok(())
        });
        if let Err(e) = done { note("step", &e.message); }
    }
}

/// `eyes` see how far it is, and every body as soon as it is there. Stops when `cx` is cancelled.
pub fn read(cx: &Ctx, bytes: &[u8], eyes: &dyn Eyes) -> Res<Brought> {
    let what = "the STEP file cannot be read";
    guard(what, || {
        let early = Early { cx, eyes, no: OnceLock::new(), made: Mutex::default() };
        let r = match occt_io::read_step_seen(bytes, &early) {
            Err(occt_io::IoError::Stopped) => return Err(KernelError::cancelled()),
            // there is something in it, but nothing with a shape: that is for others to say
            Err(occt_io::IoError::EmptyShape(e)) => { note("step", &e); return Ok(Brought::default()); }
            r => r.because(what)?,
        };
        let early = early.made.into_inner().unwrap_or_default();
        for w in &r.warnings { note("step", w); }
        // solids are counted first: what was called after its number before surfaces were read keeps its name
        let kinds: BTreeMap<usize, bool> = r.pieces.iter().map(|p| (p.nth, p.solid)).chain(r.lost.iter().map(|l| (l.nth, l.solid))).collect();
        let order = [true, false].into_iter().flat_map(|solid| kinds.iter().filter(move |k| *k.1 == solid).map(|k| *k.0));
        let no: HashMap<usize, usize> = order.enumerate().map(|(i, nth)| (nth, i)).collect();
        // a surface may come in several pieces
        let mut shapes: BTreeMap<usize, (bool, Vec<Shape>)> = BTreeMap::new();
        for p in r.pieces { shapes.entry(no[&p.nth]).or_insert((p.solid, vec![])).1.push(p.shape); }
        let early: HashMap<usize, (Shape, Body)> = early.into_iter().filter_map(|(nth, b)| Some((*no.get(&nth)?, b))).collect();
        let mut lost: Vec<Lost> = r.lost.iter().map(|l| Lost { nth: no[&l.nth], solid: l.solid, faces: l.why.is_none().then_some(l.faces) }).collect();
        // Equal parts, such as the screws of an assembly, are looked at once. The others only stand elsewhere.
        let mut alike: BTreeMap<(usize, bool), Vec<(usize, bool, Vec<Shape>)>> = BTreeMap::new();
        for (nth, (solid, v)) in shapes { alike.entry(match &v[..] { [one] => (one.tshape_addr(), one.orientation() == Orientation::Reversed), _ => (nth, false) }).or_default().push((nth, solid, v)); }
        // (the largest first, so that the last core does not begin with it when the others are done)
        let mut alike: Vec<Vec<(usize, bool, Vec<Shape>)>> = alike.into_values().collect();
        alike.sort_by_cached_key(|l| (std::cmp::Reverse(l[0].2.iter().map(|s| all(s, ShapeEnum::Face).len()).sum::<usize>()), l[0].0));
        let made: Vec<(usize, bool, Res<Body>)> = alike.into_par_iter().with_max_len(1).flat_map_iter(|l| {
            let mut first: Option<(Shape, Body)> = None;
            l.into_iter().map(|(nth, solid, mut v)| (nth, solid, guard("a body cannot be read", || {
                if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
                let shape = if v.len() == 1 { v.remove(0) } else { compound(v)? };
                if let Some((was, b)) = &first {
                    if b.shape.is_same(was) { return Ok(Body::like(b, shape, cx.feature)); }
                    // The body was changed after it had been read, so this one is moved from it.
                    let mut to = b.shape.clone();
                    to.move_(&shape.location().multiplied(&was.location().inverted()));
                    return Ok(Body::like(b, to, cx.feature));
                }
                // (the reader has turned solids that are inside out already; measuring them exactly here would take longer than all the rest)
                let b = match early.get(&nth) { Some((was, b)) if was.is_equal(&shape) => b.clone(), _ => upright(Body::made(shape.clone(), cx.feature)) };
                first = Some((shape, b.clone()));
                Ok(b)
            }))).collect::<Vec<_>>()
        }).collect();
        if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
        let mut pieces = Vec::with_capacity(made.len());
        for (nth, solid, b) in made { match b { Ok(body) => pieces.push(Piece { body, nth }), Err(_) => lost.push(Lost { nth, solid, faces: None }) } }
        pieces.sort_by_key(|p| p.nth);
        lost.sort_by_key(|l| l.nth);
        lost.dedup_by_key(|l| l.nth);
        Ok(Brought { pieces, lost })
    })
}

/// Solids, then surfaces, for scripts. What cannot be read is told.
pub fn bodies(cx: &Ctx, bytes: &[u8]) -> Res<Vec<Body>> {
    let r = read(cx, bytes, &|_: usize, _: usize| {})?;
    let many = |n: usize, one: &str, more: &str| if n == 1 { format!("1 {one}") } else { format!("{n} {more}") };
    for (solid, one, more) in [(true, "solid", "solids"), (false, "surface", "surfaces")] {
        let (gone, holed) = (r.lost.iter().filter(|l| l.solid == solid && l.faces.is_none()).count(), r.lost.iter().filter(|l| l.solid == solid && l.faces.is_some()).count());
        if gone > 0 { cx.remark(format!("{} of the STEP file cannot be read and {} missing", many(gone, one, more), if gone == 1 { "is" } else { "are" }), "write the file again, as AP214 or AP242"); }
        if holed > 0 { cx.remark(format!("{} of the STEP file {} without some faces", many(holed, one, more), if holed == 1 { "is" } else { "are" }), "write the file again, as AP214 or AP242"); }
    }
    Ok(r.pieces.into_iter().map(|p| p.body).collect())
}
