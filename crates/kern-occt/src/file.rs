//! Everything a STEP file of another program holds: solids and surfaces, large assemblies too, and what of it could not be read.
use crate::body::{Body, compound};
use crate::fail::{Explain, Res, guard, note};
use kern_script::kernel::{Ctx, KernelError};
use occt_topo::Shape;
use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap};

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

/// `heard` is told how many shapes are ready, and of how many, from any thread. Stops when `cx` is cancelled.
pub fn read(cx: &Ctx, bytes: &[u8], heard: &(dyn Fn(usize, usize) + Sync)) -> Res<Brought> {
    let what = "the STEP file cannot be read";
    guard(what, || {
        let r = match occt_io::read_step_with(bytes, &|done, of| { heard(done, of); !cx.cancel.is_cancelled() }) {
            Err(occt_io::IoError::Stopped) => return Err(KernelError::cancelled()),
            // there is something in it, but nothing with a shape: that is for others to say
            Err(occt_io::IoError::EmptyShape(e)) => { note("step", &e); return Ok(Brought::default()); }
            r => r.because(what)?,
        };
        for w in &r.warnings { note("step", w); }
        // solids are counted first: what was called after its number before surfaces were read keeps its name
        let kinds: BTreeMap<usize, bool> = r.pieces.iter().map(|p| (p.nth, p.solid)).chain(r.lost.iter().map(|l| (l.nth, l.solid))).collect();
        let order = [true, false].into_iter().flat_map(|solid| kinds.iter().filter(move |k| *k.1 == solid).map(|k| *k.0));
        let no: HashMap<usize, usize> = order.enumerate().map(|(i, nth)| (nth, i)).collect();
        // a surface may come in several pieces
        let mut shapes: BTreeMap<usize, (bool, Vec<Shape>)> = BTreeMap::new();
        for p in r.pieces { shapes.entry(no[&p.nth]).or_insert((p.solid, vec![])).1.push(p.shape); }
        let mut lost: Vec<Lost> = r.lost.iter().map(|l| Lost { nth: no[&l.nth], solid: l.solid, faces: l.why.is_none().then_some(l.faces) }).collect();
        let made: Vec<(usize, bool, Res<Body>)> = shapes.into_par_iter().map(|(nth, (solid, mut v))| (nth, solid, guard("a body cannot be read", || {
            if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
            let shape = if v.len() == 1 { v.remove(0) } else { compound(v)? };
            let b = Body::made(shape.clone(), cx.feature);
            // A solid that is inside out is turned, not refused. One that cannot be measured can still be looked at.
            let out = solid && b.mass().is_ok_and(|m| m.volume < 0.0) && b.parts.open_edges() == 0;
            Ok(if out { Body::made(shape.reversed(), cx.feature) } else { b })
        }))).collect();
        if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
        let mut pieces = Vec::with_capacity(made.len());
        for (nth, solid, b) in made { match b { Ok(body) => pieces.push(Piece { body, nth }), Err(_) => lost.push(Lost { nth, solid, faces: None }) } }
        lost.sort_by_key(|l| l.nth);
        lost.dedup_by_key(|l| l.nth);
        Ok(Brought { pieces, lost })
    })
}

/// The solids alone, for scripts. What is left out is told.
pub fn solids(cx: &Ctx, bytes: &[u8]) -> Res<Vec<Body>> {
    let r = read(cx, bytes, &|_, _| {})?;
    let many = |n: usize, one: &str, more: &str| if n == 1 { format!("1 {one}") } else { format!("{n} {more}") };
    let (gone, holed) = (r.lost.iter().filter(|l| l.solid && l.faces.is_none()).count(), r.lost.iter().filter(|l| l.solid && l.faces.is_some()).count());
    if gone > 0 { cx.remark(format!("{} of the STEP file cannot be read and {} missing", many(gone, "solid", "solids"), if gone == 1 { "is" } else { "are" }), "write the file again, as AP214 or AP242"); }
    if holed > 0 { cx.remark(format!("{} of the STEP file {} without some faces", many(holed, "solid", "solids"), if holed == 1 { "is" } else { "are" }), "write the file again, as AP214 or AP242"); }
    let (all, thin): (Vec<Body>, Vec<Body>) = r.pieces.into_iter().map(|p| p.body).partition(|b| !b.sheet);
    if !thin.is_empty() { cx.remark(format!("{} without a volume in the STEP file {} left out", many(thin.len(), "surface", "surfaces"), if thin.len() == 1 { "is" } else { "are" }), "sew the surfaces to a solid in the program that wrote it"); }
    Ok(all)
}
