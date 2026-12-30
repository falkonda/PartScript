//! Everything a STEP file of another program holds: solids and surfaces, large assemblies too, and what of it could not be read.
use crate::body::{Body, all, compound};
use crate::fail::{Explain, Res, guard, note};
use kern_script::kernel::{Ctx, KernelError};
use occt_topo::{Orientation, Shape, ShapeEnum};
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
        // Equal parts, such as the screws of an assembly, are looked at once. The others only stand elsewhere.
        let mut alike: BTreeMap<(usize, bool), Vec<(usize, bool, Vec<Shape>)>> = BTreeMap::new();
        for (nth, (solid, v)) in shapes { alike.entry(match &v[..] { [one] => (one.tshape_addr(), one.orientation() == Orientation::Reversed), _ => (nth, false) }).or_default().push((nth, solid, v)); }
        // (the largest first, so that the last core does not begin with it when the others are done)
        let mut alike: Vec<Vec<(usize, bool, Vec<Shape>)>> = alike.into_values().collect();
        alike.sort_by_cached_key(|l| (std::cmp::Reverse(l[0].2.iter().map(|s| all(s, ShapeEnum::Face).len()).sum::<usize>()), l[0].0));
        let made: Vec<(usize, bool, Res<Body>)> = alike.into_par_iter().with_max_len(1).flat_map_iter(|l| {
            let mut first: Option<Body> = None;
            l.into_iter().map(|(nth, solid, mut v)| (nth, solid, guard("a body cannot be read", || {
                if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
                let shape = if v.len() == 1 { v.remove(0) } else { compound(v)? };
                if let Some(b) = &first { return Ok(Body::like(b, shape, cx.feature)); }
                // (the reader has turned solids that are inside out already; measuring them exactly here would take longer than all the rest)
                let b = Body::made(shape, cx.feature);
                first = Some(b.clone());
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

/// The solids alone, for scripts. What is left out is told.
pub fn solids(cx: &Ctx, bytes: &[u8]) -> Res<Vec<Body>> { Ok(numbered(cx, bytes, &|_, _| {})?.into_iter().map(|p| p.body).collect()) }

/// The same with the place that each has among the solids of the file. `heard` as for [`read`].
pub fn numbered(cx: &Ctx, bytes: &[u8], heard: &(dyn Fn(usize, usize) + Sync)) -> Res<Vec<Piece>> {
    let r = read(cx, bytes, heard)?;
    let many = |n: usize, one: &str, more: &str| if n == 1 { format!("1 {one}") } else { format!("{n} {more}") };
    let (gone, holed) = (r.lost.iter().filter(|l| l.solid && l.faces.is_none()).count(), r.lost.iter().filter(|l| l.solid && l.faces.is_some()).count());
    if gone > 0 { cx.remark(format!("{} of the STEP file cannot be read and {} missing", many(gone, "solid", "solids"), if gone == 1 { "is" } else { "are" }), "write the file again, as AP214 or AP242"); }
    if holed > 0 { cx.remark(format!("{} of the STEP file {} without some faces", many(holed, "solid", "solids"), if holed == 1 { "is" } else { "are" }), "write the file again, as AP214 or AP242"); }
    let (all, thin): (Vec<Piece>, Vec<Piece>) = r.pieces.into_iter().partition(|p| !p.body.sheet);
    if !thin.is_empty() { cx.remark(format!("{} without a volume in the STEP file {} left out", many(thin.len(), "surface", "surfaces"), if thin.len() == 1 { "is" } else { "are" }), "sew the surfaces to a solid in the program that wrote it"); }
    Ok(all)
}
