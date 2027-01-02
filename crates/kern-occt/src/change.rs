//! Changes to one body: moving, rounding, hollowing, growing and tilting.
use crate::again::{Key, again};
use crate::aside::Aside;
use crate::body::{Body, all};
use crate::boolean::{History, trace};
use crate::familiar::familiar;
use crate::fail::{Explain, Res, guard, note};
use crate::geom::{Surf, SurfKind, ovec};
use crate::grow::{self, push::Pushed};
use crate::heal::New;
use crate::measure::onwards;
use crate::merge::merge;
use crate::over::Cut;
use crate::parting;
use crate::swell::{self, Stop};
use crate::tilt;
use kern_math::{Frame, Transform, Vec3};
use kern_script::kernel::{Ball, Bend, By, Chamfer, Ctx, EdgeInfo, EdgeKind, ErrorKind, FaceKind, KernelError, Law, Parting, Strip, Wall, Walls};
use occt_fillet::{BlendSection, MakeChamfer, MakeFillet};
use occt_gp::Trsf;
use occt_offset::{JoinType, MakeOffsetShape, MakeThickSolid, OffsetMode};
use occt_topo::{Builder, Face, Shape, ShapeEnum, Vertex, top_exp};
use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::f64::consts::SQRT_2;
use std::time::{Duration, Instant};
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

/// Only a solid has walls to work on.
fn firm(b: &Body) -> Res<()> { if b.sheet { Err(KernelError::failed("a surface has no inside to work on").hint("make it solid first with .thicken(t) or sew(...)")) } else { Ok(()) } }

pub(crate) fn trsf(t: &Transform) -> Res<Trsf> {
    let (x, y, z, o) = (t.vector(Vec3::X), t.vector(Vec3::Y), t.vector(Vec3::Z), t.point(Vec3::ZERO));
    // A plain move stays exact.
    if (x, y, z) == (Vec3::X, Vec3::Y, Vec3::Z) { return Ok(Trsf::translation(&ovec(o))); }
    let mut r = Trsf::new();
    r.set_values(x.x, y.x, z.x, o.x, x.y, y.y, z.y, o.y, x.z, y.z, z.z, o.z).because("the move is not possible")?;
    Ok(r)
}

pub fn transform(b: &Body, t: &Transform, relabel: &[(u32, u32)]) -> Res<Body> {
    let what = "the body cannot be moved";
    let new = |t: &crate::body::Tags| -> Res<crate::body::Tags> {
        let mut v = crate::body::Tags::new();
        for f in t {
            if *f == crate::score::KEPT { v.push(*f); continue; }
            let i = relabel.binary_search_by_key(f, |r| r.0).ok().because("internal error: a feature has no new name")?;
            if !v.contains(&relabel[i].1) { v.push(relabel[i].1); }
        }
        Ok(v)
    };
    let (f, e) = (b.face_tags.iter().map(new).collect::<Res<Vec<_>>>()?, b.edge_tags.iter().map(new).collect::<Res<Vec<_>>>()?);
    let s = occt_brepbuilder2::modifier::Transform::new(&b.shape, &trsf(t)?, true).because(what)?.shape().because(what)?.clone();
    if let Some(n) = &b.net { return Ok(crate::tri::with(s, n.moved(t), f.into_iter().next().unwrap_or_default())); }
    // The copy has its parts in the same order.
    let parts = crate::body::Parts::of(&s);
    if parts.faces.len() != f.len() || parts.edges.len() != e.len() { return Err(KernelError::failed(what)); }
    Ok(Body::new(s, parts, f, e))
}

macro_rules! history {
    ($($t:ty),*) => { $(impl History for $t {
        fn modified(&mut self, s: &Shape) -> Vec<Shape> { <$t>::modified(self, s).to_vec() }
        fn deleted(&mut self, s: &Shape) -> bool { self.is_deleted(s) }
    })* };
}
history!(MakeFillet, MakeChamfer);

/// For operations that do not say what became of the faces: everything is recognised by its place.
struct Unknown;
impl History for Unknown {
    fn modified(&mut self, _: &Shape) -> Vec<Shape> { vec![] }
    fn deleted(&mut self, _: &Shape) -> bool { false }
}

/// The one solid of a result.
fn one(s: &Shape, what: &str) -> Res<Shape> {
    let v = all(s, ShapeEnum::Solid);
    match &v[..] { [one] => Ok(one.clone()), _ => { note(what, &format!("{} solids", v.len())); Err(KernelError::failed(what)) } }
}

/// How the volume has to change.
#[derive(Clone, Copy, PartialEq)]
enum Grows { Yes, No, Unsure }

/// [`sound`] without the port's own check of all faces.
fn closed(old: &Body, new: Body, grows: Grows, margin: f64) -> Result<Body, String> {
    let text = |e: KernelError| e.message;
    // both are measured from the same place, so that what is learned of one can be used for what is made of it
    let x = old.bounds().map_err(text)?.inflate(margin);
    let new = if new.is_weighed() { new } else { let c = new.same_as(old).of(&new.parts); new.carrying(c) };
    let (a, b) = (old.mass().map_err(text)?.volume, new.mass().map_err(text)?.volume);
    if new.parts.open_edges() > 0 { return Err(format!("{} open edges", new.parts.open_edges())); }
    if !(b > 0.0) { return Err(format!("volume {b}")); }
    let e = 1e-9 * a;
    if grows == Grows::Yes && b < a + e || grows == Grows::No && b > a - e { return Err(format!("volume {a} became {b}")); }
    let y = new.bounds().map_err(text)?;
    if !(x.contains(y.min) && x.contains(y.max)) { return Err(format!("box {x:?} became {y:?}")); }
    Ok(new)
}

/// Closed, not inside out, inside the old box unless it may grow, and changed the right way.
fn sound(old: &Body, new: Body, grows: Grows, margin: f64) -> Result<Body, String> {
    let text = |e: KernelError| e.message;
    let new = closed(old, new, grows, margin)?;
    let (a, crossed) = crate::ask::analyzed(&new).map_err(text)?;
    if crossed || !a.is_valid_shape().map_err(|e| format!("{e:?}"))? { return Err(format!("the port's own check: {:?}", crate::ask::check(&new))); }
    Ok(merge(new))
}

fn place(e: &EdgeInfo) -> String {
    let r = |x: f64| crate::fail::short(x);
    let at = format!("[{},{},{}]", r(e.mid.x), r(e.mid.y), r(e.mid.z));
    match e.kind { EdgeKind::Line { .. } => format!("the line of length {} at {at}", r(e.len)), EdgeKind::Circle { r: q, .. } => format!("the circle of radius {} at {at}", r(q)), EdgeKind::Other => format!("the curve at {at}") }
}

/// Edges that have a corner to work on, and how the volume will change.
fn corners(b: &Body, edges: impl Iterator<Item = usize>, verb: &str) -> Res<(Vec<usize>, Grows)> {
    let info = b.edges()?;
    let v: Vec<usize> = edges.filter(|i| info.get(*i).is_some_and(|e| e.bend != Bend::Smooth)).collect();
    if v.is_empty() { return Err(KernelError::failed(format!("there is no corner to {verb}: the faces already meet smoothly")).hint("select edges with convex or concave")); }
    let (x, y) = (v.iter().any(|i| info[*i].bend == Bend::Convex), v.iter().any(|i| info[*i].bend == Bend::Concave));
    Ok((v, match (x, y) { (true, false) => Grows::No, (false, true) => Grows::Yes, _ => Grows::Unsure }))
}

/// The radius of the round beside each edge, if all of them have one and no corner.
fn along_rounds(b: &Body, edges: &[(usize, f64)]) -> Res<Option<Vec<f64>>> {
    let (info, faces) = (b.edges()?, b.faces()?);
    let radius = |f: &usize| match faces.get(*f)?.kind { FaceKind::Cylinder { r, .. } | FaceKind::Sphere { r } => Some(r), FaceKind::Torus { minor, .. } => Some(minor), _ => None };
    Ok(edges.iter().map(|(i, r)| {
        let e = info.get(*i).filter(|e| e.bend == Bend::Smooth)?;
        e.faces.iter().filter_map(radius).min_by(|a, b| (a - r).abs().total_cmp(&(b - r).abs()))
    }).collect())
}

/// Whether the edges are the two sides of chamfers of this size on right-angled corners. Nothing
/// more could be cut there.
fn along_chamfers(b: &Body, edges: &[(usize, Chamfer)]) -> Res<bool> {
    let info = b.edges()?;
    let mut at: HashMap<usize, Vec<&EdgeInfo>> = HashMap::new();
    for e in edges.iter().filter_map(|(i, _)| info.get(*i)) { for f in e.faces { at.entry(f).or_default().push(e); } }
    let line = |e: &EdgeInfo| matches!(e.kind, EdgeKind::Line { .. });
    Ok(edges.iter().all(|(i, c)| c.d1 == c.d2 && info.get(*i).is_some_and(|e| {
        line(e) && e.faces.iter().filter_map(|f| at.get(f)).flatten().any(|o| line(o) && ((e.mid - o.mid).norm() - c.d1 * SQRT_2).abs() < 1e-6)
    })))
}

/// The edges with what to do at each, and those that go on smoothly from them. `on` carries what
/// is done from one edge over to the next, given which face goes on as which.
fn followed<T: Copy>(b: &Body, v: &[usize], of: impl Fn(usize) -> Option<T>, on: impl Fn(T, [(usize, usize); 2]) -> T) -> Res<Vec<(usize, T)>> {
    let mut all: Vec<(usize, T)> = v.iter().filter_map(|i| Some((*i, of(*i)?))).collect();
    for (next, last, faces) in onwards(b, v)? {
        let Some(t) = all.iter().find(|e| e.0 == last).map(|e| e.1) else { continue };
        all.push((next, on(t, faces)));
    }
    Ok(all)
}

/// How long to look for what would have worked, after something did not, in milliseconds.
static SEARCH: AtomicU64 = AtomicU64::new(1200);
fn search() -> Duration { Duration::from_millis(SEARCH.load(Relaxed)) }

/// How long all further work may look for a size that fits after one did not, instead of 1.2 s. For tests, whose answer
/// must not go by how busy the computer is.
pub fn patience(ms: u64) { SEARCH.store(ms, Relaxed); }

/// Until a first size that fits is found, the search may take this many times as long.
const FIRST: u32 = 4;

/// Where to look first if nothing is known about the size that fits.
const WIDE: f64 = 0.9;

/// Time for attempts that only make a message better. None starts that would probably end too late.
struct Spare { end: Instant, /** Until nothing that works is known. */ late: Instant, each: Cell<Duration> }

impl Spare {
    /// Where nothing was tried yet, so that nobody knows how long it takes.
    fn new() -> Self { Self::within(search(), Duration::ZERO) }

    fn within(time: Duration, each: Duration) -> Self { let now = Instant::now(); Self { end: now + time, late: now + FIRST * time, each: Cell::new(each) } }

    /// Runs `f`. The time it takes tells how long further attempts will take.
    fn after<T>(f: impl FnOnce() -> T) -> (T, Self) {
        let start = Instant::now();
        let r = f();
        (r, Self::within(search(), start.elapsed()))
    }

    /// `None` if there is no time left for it.
    fn attempt(&self, cx: &Ctx, f: impl FnOnce() -> bool) -> Res<Option<bool>> { self.until(cx, self.end, f) }

    fn until(&self, cx: &Ctx, end: Instant, f: impl FnOnce() -> bool) -> Res<Option<bool>> {
        if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
        let start = Instant::now();
        if cx.brief || start + self.each.get() > end { return Ok(None); }
        let ok = f();
        self.each.set(start.elapsed());
        Ok(Some(ok))
    }

    /// The largest scale in `0..1` at which `f` works, within a few percent; 0 if there is none.
    /// `None` if time ran out before one was found. It looks at `first`, and then halves; below
    /// `WIDE` that was worked out before, and where a try takes long it stays at that.
    fn largest(&self, cx: &Ctx, first: f64, f: impl Fn(f64) -> bool) -> Res<Option<f64>> {
        let (mut lo, mut hi) = (0.0, 1.0);
        for k in 0..7 {
            let m = if k == 0 { first } else { 0.5 * (lo + hi) };
            match self.until(cx, if lo > 0.0 { self.end } else { self.late }, || f(m))? { Some(true) if k == 0 && m < WIDE && 5 * self.each.get() > search() => return Ok(Some(m)), Some(true) => lo = m, Some(false) => hi = m, None => return Ok((lo > 0.0).then_some(lo)) }
        }
        Ok(Some(lo))
    }
}

/// How to speak about rounding and about chamfering.
struct Words { size: &'static str, most: &'static str, verb: &'static str, done: &'static str, apart: &'static str, early: &'static str }
const ROUND: Words = Words { size: "a radius", most: "use r of at most", verb: "round", done: "rounded", apart: "round them in several steps, the largest radius first", early: "leave them out, or round before the cut or join that made them" };
const SMOOTH: Words = Words { size: "a smooth round", ..ROUND };
const CHAMFER: Words = Words { size: "a chamfer", most: "use at most", verb: "chamfer", done: "cut", apart: "chamfer them in several steps", early: "leave them out, or chamfer before the cut or join that made them" };

/// Why the size `top` does not fit the edges `v`. `scaled` tries them at a part of it, at `first` before others, and `alone`
/// one of them with a small size.
fn no_fit(cx: &Ctx, b: &Body, v: &[usize], top: f64, spare: &Spare, w: &Words, first: f64, scaled: impl Fn(f64) -> bool, alone: impl Fn(usize) -> bool) -> Res<KernelError> {
    let (these, size) = (if v.len() == 1 { "this edge".into() } else { format!("these {} edges", v.len()) }, crate::fail::short(top));
    let found = spare.largest(cx, first, scaled)?;
    let most = found.map_or(0.0, |k| below(k * top));
    if most > 0.0 { return Ok(KernelError::failed(format!("{} of {size} does not fit {these}", w.size)).hint(format!("{} {}", w.most, crate::fail::short(most)))); }
    // Not even a small one: name the edges that are to blame. One takes less time than all.
    let (info, faces) = (b.edges()?, b.faces()?);
    let (mut bad, mut all) = (vec![], found.is_some());
    spare.each.set(Duration::ZERO);
    for i in v {
        match spare.attempt(cx, || alone(*i))? { Some(true) => {} Some(false) => bad.push(place(&info[*i])), None => { all = false; break; } }
        if bad.len() == 3 { break; }
    }
    let free = v.iter().any(|i| info[*i].faces.iter().any(|f| faces.get(*f).is_some_and(|f| f.kind == FaceKind::Other)));
    let hint = |other: &'static str| if free { "there are free-form faces beside them. If these come from rounded upright edges, round the corners of the 2D shape before .extrude instead: that is exact" } else { other };
    Ok(match (&bad[..], all) {
        ([], true) => KernelError::failed(format!("these edges cannot be {} together", w.done)).hint(w.apart),
        ([], false) => KernelError::failed(format!("{these} cannot be {} with {} of {size}", w.done, w.size)).hint(hint("use a smaller size, or fewer edges at a time")),
        _ => KernelError::failed(format!("cannot {} {}", w.verb, bad.join(", "))).hint(hint(w.early)),
    })
}

/// Two digits, rounded down.
fn below(x: f64) -> f64 { if x <= 0.0 { return 0.0; } let p = 10f64.powf(x.log10().floor() - 1.0); let y = ((x / p).floor() * p * 1e9).round() / 1e9; y.min(x) }

/// How many corners where three or more of these edges meet did not become a piece of their own. A round
/// ends in a piece of a ball there; smooth ones have a piece too, but not where outside and inside edges meet.
fn lined(b: &Body, edges: &[usize], m: &MakeFillet) -> Res<usize> {
    let mut at: Vec<(Vertex, usize)> = vec![];
    for i in edges {
        let (p, q) = top_exp::vertices(b.edge(*i)?, false);
        for v in [p, q] { match at.iter_mut().find(|x| x.0.as_shape().is_same(v.as_shape())) { Some(x) => x.1 += 1, None => at.push((v, 1)) } }
    }
    Ok(at.iter().filter(|x| x.1 > 2 && m.generated(x.0.as_shape()).is_empty()).count())
}

fn try_fillet(cx: &Ctx, b: &Body, edges: &[usize], r: impl Fn(usize) -> f64, grows: Grows, smooth: bool, lines: &Cell<usize>) -> Result<Body, String> {
    guard("fillet", || {
        let mut m = MakeFillet::new(b.shape.clone());
        // One call per run of smoothly joined edges.
        for i in edges {
            let e = b.edge(*i)?;
            if m.contour(e) != 0 { continue; }
            if smooth { m.add_section(BlendSection::Curvature, r(*i), r(*i), e, None).because("cannot be smooth here")?; } else { m.add_radius(r(*i), e); }
        }
        m.build();
        if !m.is_done() { note("fillet", &m.last_error()); return Err(KernelError::failed("not done")); }
        lines.set(if smooth { lined(b, edges, &m)? } else { 0 });
        let s = one(m.shape().because("no shape")?, "fillet")?;
        sound(b, trace(s, &[b], &mut m, cx.feature), grows, 1e-6).map_err(KernelError::failed)
    }).map_err(|e| { note("fillet", &e.message); e.message })
}

/// How much of the radii `r` of these edges fits at most, as far as a ball that rolls along each of them tells: before the round folds over
/// itself, seen a little further than asked, and before a face ends, which does not always hinder.
fn fitting(b: &Body, v: impl Iterator<Item = usize>, r: impl Fn(usize) -> f64) -> [f64; 2] {
    v.filter_map(|i| { let (r, m) = (r(i), crate::room::Room::of(b, i)?); Some([m.unfolded(1.3 * r) / r, m.standing(r) / r]) }).fold([1.3, 1.0], |a, b| [a[0].min(b[0]), a[1].min(b[1])])
}

fn chosen<T>(edges: &[(usize, T)]) -> Vec<usize> { edges.iter().map(|e| e.0).collect() }

/// A round, or with `smooth` a blend that meets the faces without a jump in curvature.
pub fn fillet(cx: &Ctx, b: &Body, edges: &[(usize, f64)], smooth: bool) -> Res<Body> {
    let on = |a: &Aside| edges.iter().map(|e| Some((a.edge(e.0)?, e.1))).collect::<Option<Vec<_>>>();
    let some = quick(cx, b, if smooth { "smooth" } else { "round" }, &chosen(edges), |k, _| edges.iter().for_each(|e| { k.num(e.1); }), |cx, p, a| on(a).map(|e| rounded(cx, p, &e, smooth)).transpose())?;
    if let Some(n) = some { return Ok(n); }
    Ok(familiar(rounded(cx, b, edges, smooth)?, b))
}

fn rounded(cx: &Ctx, b: &Body, edges: &[(usize, f64)], smooth: bool) -> Res<Body> {
    firm(b)?;
    if let Some(found) = along_rounds(b, edges)? {
        // An earlier step has gone on around them, as around a block whose upright edges are round.
        if !smooth && found.iter().zip(edges).all(|(a, (_, r))| (a - r).abs() < 1e-9 * (1.0 + r)) {
            cx.remark("these edges are rounded already, because rounds go on along smooth edges", "leave this step out");
            return Ok(b.clone());
        }
        let r = found.iter().fold(0.0, |a: f64, b| a.max(*b));
        return Err(KernelError::failed(format!("there is no corner left: a round of radius {} already runs along these edges", crate::fail::short(r))).hint("leave this step out, or select edges with convex or concave"));
    }
    let (v, grows) = corners(b, edges.iter().map(|e| e.0), "round")?;
    let edges = followed(b, &v, |i| edges.iter().find(|e| e.0 == i).map(|e| e.1), |r, _| r)?;
    let r = |i: usize| edges.iter().find(|e| e.0 == i).map_or(0.0, |e| e.1);
    let run: Vec<usize> = edges.iter().map(|e| e.0).collect();
    let lines = Cell::new(0);
    let told = |b: Body| {
        let n = lines.get();
        if n > 0 { cx.remark(format!("{} smooth rounds meet in fine lines. Without lines: make the upright edges plain rounds first, in a step of their own", if n == 1 { "at one corner".into() } else { format!("at {n} corners") }), "b.fillet(5,Z), then b.fillet(2,top,smooth=True)"); }
        Ok(b)
    };
    let cuts: Vec<(usize, Cut)> = edges.iter().map(|e| (e.0, Cut::Round(e.1))).collect();
    let port = |on: &Body, e: &[(usize, usize)], k: f64, grows: Grows| try_fillet(cx, on, &e.iter().map(|e| e.1).collect::<Vec<_>>(), |i| k * e.iter().find(|e| e.1 == i).map_or(0.0, |e| r(e.0)), grows, smooth, &lines);
    let here = |e: &[usize], k: f64, grows: Grows| eased(cx, b, &e.iter().map(|i| (*i, *i)).collect::<Vec<_>>(), k, grows, &port);
    let some = |e: &[usize]| cuts.iter().filter(|c| e.contains(&c.0)).copied().collect::<Vec<_>>();
    let top = v.iter().map(|i| r(*i)).fold(0.0, f64::max);
    let small = |spare: &Spare, [folds, ends]: [f64; 2]| {
        // (the port gives up a little before)
        let k = 0.85 * folds.min(ends);
        let first = if k < WIDE { (below(k * top) / top).max(0.01) } else { WIDE };
        if first < WIDE { spare.each.set(Duration::ZERO); }
        no_fit(cx, b, &v, top, spare, if smooth { &SMOOTH } else { &ROUND }, first, |k| here(&v, k, grows).is_ok(), |i| here(&[i], 0.1, Grows::Unsure).is_ok())
    };
    // A round that folds over itself is built all the same, and only then found to be broken. Between plain faces there are other ways.
    if !smooth {
        let k = fitting(b, v.iter().copied().filter(|i| crate::room::Room::free(b, *i)), r);
        if k[0] < 0.98 { note("fillet", &format!("folds over itself from {} on", crate::fail::short(k[0] * top))); return Err(small(&Spare::new(), k)?); }
    }
    let dead = Dead::default();
    if !smooth && crate::over::overruns(b, &cuts) && let Some(b) = past(cx, b, true, &cuts, &run, grows, &port, &dead, &|_, e| !crate::over::overruns(b, &some(e)))? { return Ok(b); }
    let (first, mut spare) = Spare::after(|| if dies(&dead, &run) { Err(String::new()) } else { here(&run, 1.0, grows) });
    if let Ok(n) = first {
        // no part of a round is flat: such a face only closes a hole that the port was left with
        let bad = |n: &Body, e: &[usize]| patched(n, cx.feature) || crate::over::strays(b, n, &some(e), cx.feature);
        if !smooth && bad(&n, &run) && let Some(b) = past(cx, b, true, &cuts, &v, grows, &port, &dead, &|n, e| !bad(n, e))? { return Ok(b); }
        return told(n);
    }
    let further = run.len() > v.len();
    if further {
        // Edges that the port cannot do together may go one after the other.
        if let Some(b) = past(cx, b, !smooth, &cuts, &run, grows, &port, &dead, &|_, _| true)? { return told(b); }
        // Where the edges that go on from them cannot be rounded, the chosen ones alone.
        let (second, s) = Spare::after(|| if dies(&dead, &v) { Err(String::new()) } else { here(&v, 1.0, grows) });
        if let Ok(b) = second { shorter(cx, ROUND.done); return told(b); }
        spare = s;
    }
    if let Some(b) = past(cx, b, !smooth, &some(&v), &v, grows, &port, &dead, &|_, _| true)? { if further { shorter(cx, ROUND.done); } return told(b); }
    Err(small(&spare, if cx.brief { [1.3, 1.0] } else { fitting(b, v.iter().copied(), r) })?)
}

fn bevel(b: &Body, i: usize, c: &Chamfer) -> Res<Cut> { Ok(Cut::Bevel(if c.face.is_some_and(|f| b.edges().is_ok_and(|e| e.get(i).is_some_and(|e| e.faces[0] != f))) { [c.d2, c.d1] } else { [c.d1, c.d2] })) }

/// Rounds and chamfers that do not go on along smooth edges.
pub fn alone(cx: &Ctx, b: &Body, edges: &[(usize, Strip)]) -> Res<Body> {
    let on = |a: &Aside| edges.iter().map(|(e, s)| Some((a.edge(*e)?, match s { Strip::Round(r) => Strip::Round(*r), Strip::Bevel(c) => Strip::Bevel(a.bevel(c)?) }))).collect::<Option<Vec<_>>>();
    let tell = |k: &mut Key, a: &Aside| edges.iter().for_each(|(_, s)| { match s { Strip::Round(r) => { k.num(*r).num(0.0); } Strip::Bevel(c) => a.tell(k, c) } });
    if let Some(n) = quick(cx, b, "alone", &chosen(edges), tell, |cx, p, a| on(a).map(|e| by_itself(cx, p, &e)).transpose())? { return Ok(n); }
    Ok(familiar(by_itself(cx, b, edges)?, b))
}

fn by_itself(cx: &Ctx, b: &Body, edges: &[(usize, Strip)]) -> Res<Body> {
    firm(b)?;
    let (v, grows) = corners(b, edges.iter().map(|e| e.0), "round")?;
    let chosen: Vec<(usize, Strip)> = edges.iter().filter(|e| v.contains(&e.0)).copied().collect();
    let cuts = chosen.iter().map(|(i, s)| Ok((*i, match s { Strip::Round(r) => Cut::Round(*r), Strip::Bevel(c) => bevel(b, *i, c)? }))).collect::<Res<Vec<_>>>()?;
    let what = "this cannot end where the edge goes on smoothly";
    let made = guard(what, || crate::over::over(cx, b, b, &cuts)).and_then(|n| sound(b, n, grows, 1e-6).map_err(|e| { note("alone", &e); KernelError::failed(what) }));
    let why = match made { Ok(n) => return Ok(n), Err(e) if e.kind == ErrorKind::Cancelled => return Err(e), Err(_) => KernelError::failed(what).hint("let it go on along the smooth edges") };
    if onwards(b, &v)?.is_empty() {
        let rounds: Vec<(usize, f64)> = chosen.iter().filter_map(|e| if let Strip::Round(r) = e.1 { Some((e.0, r)) } else { None }).collect();
        if rounds.len() == chosen.len() { return fillet(cx, b, &rounds, false); }
        let bevels: Vec<(usize, Chamfer)> = chosen.iter().filter_map(|e| if let Strip::Bevel(c) = e.1 { Some((e.0, c)) } else { None }).collect();
        if bevels.len() == chosen.len() { return chamfer(cx, b, &bevels); }
    }
    Err(why)
}

/// Whether a round has flat faces of its own.
fn patched(n: &Body, feature: u32) -> bool { n.parts.faces.iter().zip(&n.face_tags).any(|(f, t)| t[..] == [feature] && Surf::of(f).is_ok_and(|s| matches!(s.kind, SurfKind::Plane))) }


/// What the port makes of some edges. Each stands with its number in the body that was asked for and in the one here.
type Port<'a> = &'a dyn Fn(&Body, &[(usize, usize)], f64, Grows) -> Result<Body, String>;

/// A body with more faces than this is worth being made small first.
const LARGE: usize = 48;

/// Work on some edges of a large body, done on a small one: everything that these edges have nothing to do with is set aside, and put back
/// afterwards. What comes out for the small one is kept, so that the same work on a body that was changed elsewhere costs next to nothing.
/// `f` gets the small body and finds an edge or a face of the large one in it. None if it does not work so, whatever the reason.
fn quick(cx: &Ctx, b: &Body, what: &str, edges: &[usize], tell: impl Fn(&mut Key, &Aside), f: impl FnOnce(&Ctx, &Body, &Aside) -> Res<Option<Body>>) -> Res<Option<Body>> {
    if b.parts.faces.len() < LARGE || b.sheet || !b.tidy() { return Ok(None); }
    let made = guard("aside", || {
        // the edges that they go on along take part too
        let all: Vec<usize> = edges.iter().copied().chain(onwards(b, edges)?.into_iter().map(|e| e.0)).collect();
        let Some(a) = Aside::of(b, &all)?.filter(|a| a.plain.parts.faces.len() * 2 < b.parts.faces.len()) else { return Ok(None) };
        let mut k = Key::new(what, cx.feature);
        k.body(&a.plain).int(edges.len());
        for e in edges { let Some(e) = a.edge(*e) else { return Ok(None) }; k.int(e); }
        tell(&mut k, &a);
        let own = Ctx::new(cx.feature, cx.cancel.clone()).briefly(true);
        let got = again(k, |g: &Option<(Body, Vec<(String, String)>)>| g.as_ref().map_or(0, |g| g.0.parts.faces.len()), || Ok(f(&own, &a.plain, &a)?.map(|n| (familiar(n, &a.plain), own.remarks()))))?;
        let Some((n, remarks)) = got else { return Ok(None) };
        let (n, cut) = a.back(cx, &n, cx.feature)?;
        // (the port's own check was there already for everything that is new)
        let n = if cut { sound(b, n, Grows::Unsure, 1e-6) } else { closed(b, n, Grows::Unsure, 1e-6) }.map_err(KernelError::failed)?;
        for (t, h) in remarks { cx.remark(t, h); }
        Ok(Some(n))
    });
    match made { Err(e) if e.kind == ErrorKind::Cancelled => Err(e), Err(e) => { note("only near edges", &e.message); Ok(None) } r => r }
}

/// The port alone, or else with everything set aside that the edges have nothing to do with.
fn eased(cx: &Ctx, b: &Body, e: &[(usize, usize)], k: f64, grows: Grows, port: Port) -> Result<Body, String> {
    port(b, e, k, grows).or_else(|why| {
        if cx.cancel.is_cancelled() { return Err(why); }
        guard("aside", || {
            let Some(a) = Aside::of(b, &e.iter().map(|e| e.1).collect::<Vec<_>>())? else { return Ok(None) };
            let on = e.iter().map(|e| Some((e.0, a.edge(e.1)?))).collect::<Option<Vec<_>>>().because("aside")?;
            let n = port(&a.plain, &on, k, if a.turned { Grows::Unsure } else { grows }).map_err(KernelError::failed)?;
            sound(b, a.back(cx, &n, cx.feature)?.0, grows, 1e-6).map(Some).map_err(KernelError::failed)
        }).unwrap_or_else(|e| { note("aside", &e.message); None }).ok_or(why)
    })
}

/// Where an edge of a body is in one that was changed elsewhere.
fn found(b: &Body, i: usize, on: &Body) -> Res<Option<usize>> {
    let e = &b.edges()?[i];
    let like = |o: &EdgeInfo| (o.len - e.len).abs() < 1e-6 && o.mid.dist(e.mid) < 1e-6 && o.bend == e.bend && std::mem::discriminant(&o.kind) == std::mem::discriminant(&e.kind) && o.bounds.min.dist(e.bounds.min) < 1e-5 && o.bounds.max.dist(e.bounds.max) < 1e-5;
    let all: Vec<usize> = on.edges()?.iter().enumerate().filter(|o| like(o.1)).map(|o| o.0).collect();
    Ok(if let [one] = all[..] { Some(one) } else { None })
}

/// Whether the strips that a body has already are the same in the next one: those of edges that do not touch must not run into each other.
fn kept(on: &Body, n: &Body, feature: u32) -> Res<bool> {
    let (old, new) = (on.faces()?, n.faces()?);
    let mut strips = old.iter().zip(&on.face_tags).filter(|f| f.1.contains(&feature)).map(|f| f.0);
    Ok(strips.all(|f| new.iter().any(|g| (f.area - g.area).abs() < 1e-7 * f.area && f.bounds.min.dist(g.bounds.min) < 1e-6 && f.bounds.max.dist(g.bounds.max) < 1e-6)))
}

/// Groups of edges one after the other, as many at a time as go together. Those that do not go at all come back with what the others made.
struct Steps<'a> { cx: &'a Ctx, b: &'a Body, port: Port<'a>, fine: &'a dyn Fn(&Body, &[usize]) -> bool, hard: Vec<usize>, /** Whether a group that the port cannot do goes another way. */ other: &'a dyn Fn(&[usize]) -> bool, /** A group that goes no way at all, so that the others need not be tried, and whether the port itself gave up on it. */ never: Option<(usize, bool)> }

impl Steps<'_> {
    fn go(&mut self, on: &Body, groups: &[(usize, Vec<usize>)], tried: bool) -> Res<Body> {
        if self.cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
        let mut gave_up = false;
        if !tried {
            let e: Vec<usize> = groups.iter().flat_map(|g| g.1.iter().copied()).collect();
            let here = e.iter().map(|i| Ok(found(self.b, *i, on)?.map(|k| (*i, k)))).collect::<Res<Option<Vec<_>>>>()?;
            if let Some(here) = here {
                match eased(self.cx, on, &here, 1.0, Grows::Unsure, self.port) { Ok(n) => if (self.fine)(&n, &e) && kept(on, &n, self.cx.feature)? { return Ok(n); }, Err(_) => gave_up = true }
            }
        }
        if let [one] = groups { if (self.other)(&one.1) { self.hard.push(one.0); } else { self.never = Some((one.0, gave_up)); } return Ok(on.clone()); }
        let (x, y) = groups.split_at(groups.len() / 2);
        let on = self.go(on, x, false)?;
        if self.never.is_some() { return Ok(on); }
        self.go(&on, y, false)
    }
}

/// Edges that touch each other and cannot be done in any way, as soon as such are known. Whatever else has them in it fails as well.
type Dead = RefCell<Option<Vec<usize>>>;
fn dies(dead: &Dead, e: &[usize]) -> bool { dead.borrow().as_ref().is_some_and(|d| d.iter().all(|i| e.contains(i))) }

/// Says that only the chosen edges were done, and not those that go on smoothly from them.
fn shorter(cx: &Ctx, done: &str) { cx.remark(format!("only the chosen edges were {done}: those that go on smoothly from them do not take this size"), "use a smaller size, or choose the other edges in a step of their own"); }

/// Strips that run over the end of a wall, which the port cannot build. `all` are the edges with those that go on smoothly from the
/// chosen ones `v`. Groups of edges that the port can do are left to it, and without `own` there is nothing else.
fn past(cx: &Ctx, b: &Body, own: bool, all: &[(usize, Cut)], v: &[usize], grows: Grows, port: Port, dead: &Dead, fine: &dyn Fn(&Body, &[usize]) -> bool) -> Res<Option<Body>> {
    let tried = |on: &Body, e: &[(usize, Cut)]| guard("over", || crate::over::over(cx, b, on, e)).and_then(|n| sound(b, n, grows, 1e-6).map_err(|e| { note("over", &e); KernelError::failed("over") }));
    let stop = || if cx.cancel.is_cancelled() { Err(KernelError::cancelled()) } else { Ok(()) };
    let chosen: Vec<(usize, Cut)> = all.iter().filter(|e| v.contains(&e.0)).copied().collect();
    let tried = |on: &Body, e: &[(usize, Cut)]| if own { tried(on, e) } else { Err(KernelError::failed("over")) };
    let mut ways = vec![all.to_vec()];
    if chosen.len() < all.len() { ways.push(chosen); }
    let mut never = dead.borrow().clone();
    for way in ways {
        stop()?;
        let given = |n: Body| { if way.len() < all.len() { shorter(cx, if matches!(way[0].1, Cut::Round(_)) { ROUND.done } else { CHAMFER.done }); } Ok(Some(n)) };
        // edges that touch stay together
        let ends = way.iter().map(|e| Ok(top_exp::vertices(b.edge(e.0)?, false))).collect::<Res<Vec<_>>>()?;
        let touch = |i: usize, j: usize| [&ends[i].0, &ends[i].1].iter().any(|p| [&ends[j].0, &ends[j].1].iter().any(|q| p.as_shape().is_same(q.as_shape())));
        let mut groups: Vec<Vec<usize>> = vec![];
        for i in 0..way.len() {
            let (near, rest): (Vec<_>, Vec<_>) = groups.into_iter().partition(|g: &Vec<usize>| g.iter().any(|j| touch(i, *j)));
            groups = rest;
            groups.push(near.into_iter().flatten().chain([i]).collect());
        }
        if groups.len() > 1 {
            let groups: Vec<(usize, Vec<usize>)> = groups.iter().map(|g| g.iter().map(|i| way[*i].0).collect()).enumerate().collect();
            if groups.iter().any(|g| Some(&g.1) == never.as_ref()) { continue; }
            let other = |g: &[usize]| tried(b, &way.iter().filter(|e| g.contains(&e.0)).copied().collect::<Vec<_>>()).is_ok();
            let mut s = Steps { cx, b, port, fine, hard: vec![], other: &other, never: None };
            let on = s.go(b, &groups, true)?;
            if let Some((g, gave_up)) = s.never {
                // on the same circle one may only be possible together with the other
                if crate::over::gapped(b, &way) && let Ok(n) = tried(b, &way) { return given(n); }
                never = Some(groups[g].1.clone());
                if gave_up { dead.replace(never.clone()); }
                continue;
            }
            if s.hard.is_empty() { return given(on); }
            let hard: Vec<(usize, Cut)> = s.hard.iter().flat_map(|g| &groups[*g].1).filter_map(|i| way.iter().find(|e| e.0 == *i)).copied().collect();
            if hard.len() < way.len() && let Ok(n) = tried(&on, &hard) && kept(&on, &n, cx.feature)? { return given(n); }
        }
        if let Ok(n) = tried(b, &way) { return given(n); }
    }
    Ok(None)
}

/// Which end of an edge comes first: the lower one, else the left one, else the front one.
fn upwards(b: &Body, i: usize) -> Res<bool> {
    let (p, q) = top_exp::vertices(b.edge(i)?, false);
    let [p, q] = [p, q].map(|v| crate::geom::at(&occt_topo::brep::tool::pnt(&v)));
    let d = q - p;
    if let Some(x) = [d.z, d.x, d.y].into_iter().find(|x| x.abs() > 1e-6) { return Ok(x > 0.0); }
    Err(KernelError::failed(format!("{} is closed, so its radius cannot change from one end to the other", place(&b.edges()?[i]))).hint("leave out to="))
}

fn try_swell(cx: &Ctx, b: &Body, edges: &[(usize, bool)], r: [f64; 2], grows: Grows) -> Result<Body, String> {
    guard("fillet", || {
        let mut m = MakeFillet::new(b.shape.clone());
        for (i, up) in edges { let [p, q] = if *up { r } else { [r[1], r[0]] }; m.add_variable_linear(p, q, b.edge(*i)?); }
        m.build();
        if !m.is_done() { note("fillet", &m.last_error()); return Err(KernelError::failed("not done")); }
        let s = one(m.shape().because("no shape")?, "fillet")?;
        sound(b, trace(s, &[b], &mut m, cx.feature), grows, 1e-6).map_err(KernelError::failed)
    }).map_err(|e| { note("fillet", &e.message); e.message })
}

/// The rounds built straight away, or else, for one even change on single edges, by the port.
fn try_law(cx: &Ctx, b: &Body, v: &[usize], law: &(dyn Fn(bool) -> Law + Sync), grows: Grows) -> Result<Body, (String, bool)> {
    let own = guard(ROUND.done, || Ok(match swell::swell(b, v, law, cx.feature) {
        Ok(n) => sound(b, n, grows, 1e-6).map_err(|e| { note("swell", &e); (String::new(), true) }),
        Err(Stop::Big(e)) => Err((e, true)),
        Err(Stop::Never(e)) => Err((e, false)),
        Err(Stop::Other(e)) => { note("swell", &e); Err((String::new(), false)) }
    })).unwrap_or_else(|e| { note("swell", &e); Err((String::new(), false)) });
    let (why, big) = match own { Ok(b) => return Ok(b), Err(e) => e };
    note("swell", &why);
    let law = law(false);
    let ([a, z], false, false) = (&law.at[..], law.smooth, big) else { return Err((why, big)) };
    // One by one, because edges that are chosen themselves are not reported as going on.
    let alone = v.iter().map(|i| Ok(onwards(b, &[*i])?.is_empty())).collect::<Res<Vec<_>>>().is_ok_and(|v| !v.contains(&false));
    let edges = v.iter().map(|i| Ok((*i, upwards(b, *i)?))).collect::<Res<Vec<_>>>();
    match edges { Ok(e) if alone => try_swell(cx, b, &e, [a[1], z[1]], grows).map_err(|_| (why, false)), _ => Err((why, false)) }
}

/// Rounds whose radius changes along each smooth run of edges. The law may be another one where a run comes back to its start.
pub fn swell(cx: &Ctx, b: &Body, edges: &[usize], law: &(dyn Fn(bool) -> Law + Sync)) -> Res<Body> {
    let tell = |k: &mut Key, _: &Aside| for l in [law(false), law(true)] { k.int(l.smooth as usize).int(l.at.len()); l.at.iter().flatten().for_each(|x| { k.num(*x); }); };
    if let Some(n) = quick(cx, b, "swell", edges, tell, |cx, p, a| edges.iter().map(|e| a.edge(*e)).collect::<Option<Vec<_>>>().map(|e| swelled(cx, p, &e, law)).transpose())? { return Ok(n); }
    Ok(familiar(swelled(cx, b, edges, law)?, b))
}

fn swelled(cx: &Ctx, b: &Body, edges: &[usize], law: &(dyn Fn(bool) -> Law + Sync)) -> Res<Body> {
    firm(b)?;
    let (v, grows) = corners(b, edges.iter().copied(), "round")?;
    let (first, spare) = Spare::after(|| try_law(cx, b, &v, law, grows));
    let (why, big) = match first { Ok(b) => return Ok(b), Err(e) => e };
    if !big && !why.is_empty() { return Err(KernelError::failed(format!("a changing radius does not work here: {why}")).hint("choose other edges, or leave out to=")); }
    let times = |k: f64| move |closed: bool| { let l = law(closed); Law { at: l.at.iter().map(|p| [p[0], p[1] * k]).collect(), smooth: l.smooth } };
    let top = [false, true].iter().flat_map(|c| law(*c).at).map(|p| p[1]).fold(0.0, f64::max);
    no_fit(cx, b, &v, top, &spare, &ROUND, WIDE, |k| try_law(cx, b, &v, &times(k), grows).is_ok(), |i| try_law(cx, b, &[i], &times(0.1), Grows::Unsure).is_ok()).and_then(Err)
}

fn try_chamfer(cx: &Ctx, b: &Body, edges: &[(usize, Chamfer)], k: f64, grows: Grows) -> Result<Body, String> {
    guard("chamfer", || {
        let mut m = MakeChamfer::new(b.shape.clone());
        for (i, c) in edges {
            let e = b.edge(*i)?;
            if m.contour(e) != 0 { continue; }
            match c.face { Some(f) if c.d1 != c.d2 => m.add_two_dist(c.d1 * k, c.d2 * k, e, b.face(f)?), _ => m.add_sym(c.d1 * k, e) }
        }
        m.build();
        if !m.is_done() { note("chamfer", &m.last_error()); return Err(KernelError::failed("not done")); }
        let s = one(m.shape().because("no shape")?, "chamfer")?;
        sound(b, trace(s, &[b], &mut m, cx.feature), grows, 1e-6).map_err(KernelError::failed)
    }).map_err(|e| { note("chamfer", &e.message); e.message })
}

pub fn chamfer(cx: &Ctx, b: &Body, edges: &[(usize, Chamfer)]) -> Res<Body> {
    let on = |a: &Aside| edges.iter().map(|(e, c)| Some((a.edge(*e)?, a.bevel(c)?))).collect::<Option<Vec<_>>>();
    let some = quick(cx, b, "chamfer", &chosen(edges), |k, a| edges.iter().for_each(|(_, c)| a.tell(k, c)), |cx, p, a| on(a).map(|e| cut(cx, p, &e)).transpose())?;
    if let Some(n) = some { return Ok(n); }
    Ok(familiar(cut(cx, b, edges)?, b))
}

fn cut(cx: &Ctx, b: &Body, edges: &[(usize, Chamfer)]) -> Res<Body> {
    firm(b)?;
    if along_chamfers(b, edges)? {
        cx.remark("these edges are cut already, because chamfers go on along smooth edges", "leave this step out");
        return Ok(b.clone());
    }
    let (v, grows) = corners(b, edges.iter().map(|e| e.0), "cut")?;
    let edges: Vec<(usize, Chamfer)> = followed(b, &v, |i| edges.iter().find(|e| e.0 == i).map(|e| e.1), |c, faces| Chamfer { face: c.face.map(|f| faces.iter().find(|x| x.0 == f).map_or(f, |x| x.1)), ..c })?;
    let cuts = edges.iter().map(|(i, c)| Ok((*i, bevel(b, *i, c)?))).collect::<Res<Vec<_>>>()?;
    let some = |e: &[usize]| cuts.iter().filter(|c| e.contains(&c.0)).copied().collect::<Vec<_>>();
    // the face that one of the two sizes belongs to has another number in another body
    let turned = |on: &Body, i: usize, c: Chamfer| -> Result<Chamfer, String> {
        let Some(f) = c.face.filter(|_| on.id() != b.id()) else { return Ok(c) };
        let of = |b: &Body, f: usize| b.face(f).and_then(Surf::of).map_err(|e| e.message);
        let was = of(b, f)?;
        for g in on.edges().map_err(|e| e.message)?[i].faces { if of(on, g)?.same(&was) { return Ok(Chamfer { face: Some(g), ..c }); } }
        Err("a face is lost".into())
    };
    let port = |on: &Body, e: &[(usize, usize)], k: f64, grows: Grows| {
        let e = e.iter().filter_map(|(i, n)| Some((*n, edges.iter().find(|x| x.0 == *i)?.1))).map(|(n, c)| Ok((n, turned(on, n, c)?))).collect::<Result<Vec<_>, String>>()?;
        try_chamfer(cx, on, &e, k, grows)
    };
    let here = |e: &[usize], k: f64, grows: Grows| eased(cx, b, &e.iter().map(|i| (*i, *i)).collect::<Vec<_>>(), k, grows, &port);
    let run: Vec<usize> = edges.iter().map(|e| e.0).collect();
    let dead = Dead::default();
    if crate::over::turning(b, &cuts) && let Some(b) = past(cx, b, true, &cuts, &run, grows, &port, &dead, &|_, e| !crate::over::turning(b, &some(e)))? { return Ok(b); }
    let (first, mut spare) = Spare::after(|| if dies(&dead, &run) { Err(String::new()) } else { here(&run, 1.0, grows) });
    if let Ok(n) = first {
        let bad = |n: &Body, e: &[usize]| crate::over::strays(b, n, &some(e), cx.feature) || crate::over::squared(b, n, &some(e), cx.feature);
        if bad(&n, &run) && let Some(b) = past(cx, b, true, &cuts, if crate::over::strays(b, &n, &cuts, cx.feature) { &v } else { &run }, grows, &port, &dead, &|n, e| !bad(n, e))? { return Ok(b); }
        return Ok(n);
    }
    let further = run.len() > v.len();
    if further {
        if let Some(b) = past(cx, b, true, &cuts, &run, grows, &port, &dead, &|_, _| true)? { return Ok(b); }
        let (second, s) = Spare::after(|| if dies(&dead, &v) { Err(String::new()) } else { here(&v, 1.0, grows) });
        if let Ok(b) = second { shorter(cx, CHAMFER.done); return Ok(b); }
        spare = s;
    }
    if let Some(b) = past(cx, b, true, &some(&v), &v, grows, &port, &dead, &|_, _| true)? { if further { shorter(cx, CHAMFER.done); } return Ok(b); }
    let top = edges.iter().map(|e| e.1.d1.max(e.1.d2)).fold(0.0, f64::max);
    Err(no_fit(cx, b, &v, top, &spare, &CHAMFER, WIDE, |k| here(&run, k, grows).is_ok(), |i| here(&[i], 0.1, Grows::Unsure).is_ok())?)
}

/// All faces moved by `d`, outwards if positive.
fn grown(b: &Body, d: f64) -> Res<Shape> {
    let what = "the faces cannot be moved that far";
    guard(what, || {
        let mut m = MakeOffsetShape::new();
        m.perform_by_join(&b.shape, d, 1e-5, OffsetMode::Skin, false, false, JoinType::Intersection, false);
        if !m.is_done() { note("offset", &m.make_offset().error()); return Err(KernelError::failed(what)); }
        let s = m.shape().clone();
        if s.shape_type() == ShapeEnum::Solid || !all(&s, ShapeEnum::Solid).is_empty() { return one(&s, what); }
        // The port may return the bare shell.
        let v = all(&s, ShapeEnum::Shell);
        let [shell] = &v[..] else { return Err(KernelError::failed(what)) };
        let solid = Builder.make_solid();
        Builder.add(solid.as_shape(), shell).because(what)?;
        Ok(solid.into_shape())
    })
}

/// Tries the own way first. Only what it does not know is left to the port.
fn moved(b: &Body, own: impl FnOnce() -> Res<Body>, port: impl FnOnce() -> Res<Body>, grows: Grows, margin: f64) -> Res<Body> {
    let what = "the faces cannot be moved that far";
    let fits = |n: Body| sound(b, n, grows, margin).map_err(|e| { note("moved", &e); KernelError::failed(what) });
    match guard(what, own).and_then(fits) {
        Err(e) if e.kind == ErrorKind::Unsupported => guard(what, port).and_then(fits).map_err(|_| e),
        r => r,
    }
}

pub fn offset(cx: &Ctx, b: &Body, d: f64) -> Res<Body> {
    firm(b)?;
    let (grows, margin) = if d > 0.0 { (Grows::Yes, 1e3 * d) } else { (Grows::No, 1e-6) };
    let one = |d: f64| moved(b, || grow::offset(b, d), || grown(b, d).map(|s| Body::made(s, cx.feature)), grows, margin);
    let (first, spare) = Spare::after(|| one(d));
    first.or_else(|e| {
        let most = below(d.abs() * spare.largest(cx, WIDE, |k| one(k * d).is_ok())?.unwrap_or(0.0));
        let e = KernelError { message: format!("an offset of {} does not fit this body: {}", crate::fail::short(d), e.message), ..e };
        Err(if most > 0.0 { e.hint(format!("use {} at most", crate::fail::short(most.copysign(d)))) } else if e.hint.is_none() { e.hint("offset before adding rounds and details") } else { e })
    })
}

/// A hollow body. Each face has a wall of its own, which may also grow outwards.
pub fn hollow(cx: &Ctx, b: &Body, w: &Walls) -> Res<Body> {
    firm(b)?;
    let all = || std::iter::once(&w.wall).chain(w.own.iter().map(|o| &o.1));
    if all().any(|w| !(w.inside >= 0.0 && w.outside >= 0.0 && (w.inside + w.outside).is_finite())) { return Err(KernelError::failed("a wall cannot be thinner than nothing")); }
    let (plain, out) = (w.own.is_empty() && w.wall.outside == 0.0, all().map(|w| w.outside).fold(0.0, f64::max));
    let said = RefCell::new(vec![]);
    let one = |k: f64| {
        let scaled = |w: &Wall| Wall { inside: k * w.inside, outside: k * w.outside };
        let own: Vec<(usize, Wall)> = w.own.iter().map(|o| (o.0, scaled(&o.1))).collect();
        let w = Walls { open: w.open, wall: scaled(&w.wall), own: &own };
        let own_way = || grow::hollow::hollow(cx, b, &w).map(|(b, s)| { *said.borrow_mut() = s; b });
        let port = || if plain { thick(cx, b, w.open, w.wall.inside) } else { Err(KernelError::failed("the walls cannot be built")) };
        moved(b, own_way, port, if out == 0.0 { Grows::No } else { Grows::Unsure }, if out == 0.0 { 1e-6 } else { 1e3 * out })
    };
    let (first, spare) = Spare::after(|| one(1.0));
    for s in said.take() { cx.remark(s, "that is how a wall can go over from one face into the next"); }
    first.or_else(|e| {
        if e.kind == ErrorKind::Cancelled { return Err(e); }
        // a wall that cannot go over into the next one does not get better by being thin
        if e.hint.is_some() { return Err(e); }
        let t = all().map(|w| w.inside + w.outside).fold(0.0, f64::max);
        let most = below(t * spare.largest(cx, WIDE, |k| one(k).is_ok())?.unwrap_or(0.0));
        let e = KernelError { message: format!("{} {} does not fit this body: {}", if w.own.is_empty() { "a wall of" } else { "walls of up to" }, crate::fail::short(t), e.message), ..e };
        Err(if most > 0.0 { e.hint(if w.own.is_empty() { format!("use a wall of at most {}", crate::fail::short(most)) } else { format!("make all walls thinner, the thickest at most {}", crate::fail::short(most)) }) } else { e.hint("shell before adding small details") })
    })
}

/// The port's way to hollow a body.
fn thick(cx: &Ctx, b: &Body, open: &[usize], t: f64) -> Res<Body> {
    let what = "the walls cannot be built";
    if open.is_empty() {
        // The outside, and the shrunk body as a void in it.
        let inner = Body::made(grown(b, -t)?, cx.feature);
        let s = Builder.make_solid();
        for (body, turned) in [(b, false), (&inner, true)] {
            for sh in all(&body.shape, ShapeEnum::Shell) { Builder.add(s.as_shape(), &if turned { sh.reversed() } else { sh }).because(what)?; }
        }
        return Ok(trace(s.into_shape(), &[b], &mut Unknown, cx.feature));
    }
    let faces: Vec<Face> = open.iter().map(|i| b.face(*i).cloned()).collect::<Res<_>>()?;
    let mut m = MakeThickSolid::new();
    m.make_thick_solid_by_join(&b.shape, &faces, -t, 1e-5, OffsetMode::Skin, false, false, JoinType::Intersection, false);
    if !m.is_done() { note("shell", &m.make_offset().error()); return Err(KernelError::failed(what)); }
    Ok(trace(one(m.shape(), what)?, &[b], &mut Unknown, cx.feature))
}

/// Tilts faces towards the axis of `neutral`, in whose plane they keep their size.
pub fn draft(cx: &Ctx, b: &Body, faces: &[usize], neutral: &Frame, angle: f64) -> Res<Body> {
    firm(b)?;
    let what = "these faces cannot be tilted";
    let size = b.bounds()?.size().norm();
    let one = |k: f64| guard(what, || tilt::draft(cx, b, faces, neutral, k * angle)).and_then(|n| sound(b, n, Grows::Unsure, size).map_err(|e| { note("draft", &e); KernelError::failed(what) }));
    let (first, spare) = Spare::after(|| one(1.0));
    first.or_else(|e| {
        // Then no other angle would do.
        if e.hint.is_some() { return Err(e); }
        let deg = angle.to_degrees();
        let found = spare.largest(cx, WIDE, |k| one(k).is_ok())?;
        let most = below(deg.abs() * found.unwrap_or(0.0));
        let e = KernelError { message: format!("{} degrees do not fit this body: {}", crate::fail::short(deg), e.message), ..e };
        Err(e.hint(match found {
            _ if most > 0.0 => format!("use {} at most", crate::fail::short(most.copysign(deg))),
            None => "use a smaller angle".into(),
            Some(_) => "draft before adding rounds and small details".into(),
        }))
    })
}

/// Tilts faces to both sides of a parting line.
pub fn part(cx: &Ctx, b: &Body, faces: &[usize], how: &Parting<'_, Body>) -> Res<Body> {
    firm(b)?;
    let what = "these faces cannot be tilted";
    if !(how.above.abs() + how.below.abs() > 0.0) { return Err(KernelError::failed("no angle is given to tilt by")); }
    let size = b.bounds()?.size().norm();
    let said = RefCell::new(None);
    let one = |k: f64| {
        let (n, s) = guard(what, || parting::part(cx, b, faces, how, k))?;
        let n = sound(b, n, Grows::Unsure, size).map_err(|e| { note("part", &e); KernelError::failed(what) })?;
        *said.borrow_mut() = s;
        Ok(n)
    };
    let (first, spare) = Spare::after(|| one(1.0));
    if let (Ok(_), Some(s)) = (&first, said.take()) { cx.remark(s, "a parting line that runs level, or straight over each flat face, stays without ledges"); }
    first.or_else(|e: KernelError| {
        if e.hint.is_some() || e.kind == ErrorKind::Cancelled { return Err(e); }
        let deg = how.above.abs().max(how.below.abs()).to_degrees();
        let most = below(deg * spare.largest(cx, WIDE, |k| one(k).is_ok())?.unwrap_or(0.0));
        let e = KernelError { message: format!("{} degrees do not fit this body: {}", crate::fail::short(deg), e.message), ..e };
        Err(e.hint(if most > 0.0 { format!("make the larger angle {} at most", crate::fail::short(most)) } else { "draft before adding rounds and small details".into() }))
    })
}

/// A round from face to face, over what lies between them.
pub fn roll(cx: &Ctx, b: &Body, from: &[usize], to: &[usize], ball: Ball<'_>) -> Res<Body> {
    firm(b)?;
    let what = "the round does not fit between these faces";
    if let Ball::Radius(r) = ball && !(r > 0.0 && r.is_finite()) { return Err(KernelError::failed("a round needs a radius above 0")); }
    if let Some(i) = from.iter().find(|i| to.contains(i)) { return Err(KernelError::failed(format!("the face at {} is on both sides of the round", grow::say(b.faces()?[*i].mid))).hint("choose two different faces")); }
    let (v, said) = guard(what, || crate::span::span(cx, b, from, to, ball))?;
    let [n] = <[Body; 1]>::try_from(v).map_err(|_| KernelError::failed("the body would come apart under the round"))?;
    let size = b.bounds()?.size().norm();
    let n = sound(b, n, Grows::Unsure, size).map_err(|e| { note("between", &e); KernelError::failed(what) })?;
    if let Some(s) = said { cx.remark(s, "choose the two sides as well to say which"); }
    Ok(n)
}

/// The body without some faces. Those around them grow until it is closed again.
pub fn remove(cx: &Ctx, b: &Body, faces: &[usize]) -> Res<Vec<Body>> {
    if b.sheet { return crate::skin::take(cx, b, &(0..b.parts.faces.len()).filter(|i| !faces.contains(i)).collect::<Vec<_>>()); }
    let what = "the faces around cannot close the gap";
    let size = b.bounds()?.size().norm();
    let without = |faces: &[usize]| -> Res<Vec<Body>> {
        let v = guard(what, || crate::heal::heal(cx, b, faces, &[], None))?;
        v.into_iter().map(|n| sound(b, n, Grows::Unsure, 10.0 * size).map_err(|e| { note("remove", &e); KernelError::failed(what) })).collect()
    };
    // Half of a tip that is two faces grows back out of its other half, or finds no end. Who picks one of them means both.
    let volume = b.mass()?.volume;
    let first = match without(faces) {
        Ok(v) if v.len() != 1 || v[0].parts.faces.len() != b.parts.faces.len() || (v[0].mass()?.volume - volume).abs() > 1e-9 * volume.abs() => return Ok(v),
        Ok(_) => KernelError::failed("the faces around close the gap just as it was"),
        Err(e) if e.kind == ErrorKind::Cancelled => return Err(e),
        Err(e) => e,
    };
    let surf = b.parts.faces.iter().map(crate::geom::Surf::of).collect::<Res<Vec<_>>>()?;
    let (mut all, mut k) = (faces.to_vec(), 0);
    while let Some(f) = all.get(k).copied() {
        for e in b.edges()? { if e.faces.contains(&f) { for g in &e.faces { if !all.contains(g) && surf[*g].same(&surf[f]) { all.push(*g); } } } }
        k += 1;
    }
    if all.len() == faces.len() { return Err(first); }
    without(&all).map_err(|n| if n.kind == ErrorKind::Cancelled { n } else { first })
}

/// The body with other surfaces in the place of some faces.
pub fn replace(cx: &Ctx, b: &Body, faces: &[usize], by: &By<'_, Body>) -> Res<Vec<Body>> {
    firm(b)?;
    let what = "the new face and the faces around do not close the body";
    let new = match by {
        By::Faces(o, i) => i.iter().map(|i| Ok(New { face: o.face(*i)?.clone(), like: None })).collect::<Res<Vec<_>>>()?,
        By::Plane(f) => vec![New { face: crate::heal::flat(f.origin(), f.z())?, like: None }],
    };
    if new.is_empty() { return Err(KernelError::failed("no face is given to take their place")); }
    let gap = |e: KernelError| if e.message == crate::heal::WHAT { KernelError::failed(what).hint("the new face has to reach past the faces around the old one") } else { e };
    let v = guard(what, || crate::heal::heal(cx, b, faces, &new, None)).map_err(gap)?;
    let size = b.bounds()?.size().norm();
    v.into_iter().map(|n| sound(b, n, Grows::Unsure, 10.0 * size).map_err(|e| { note("replace", &e); KernelError::failed(what) })).collect()
}

/// Some faces moved by `d` along their normals, outwards if positive. Those around them grow or shrink until they meet them again, and
/// rounds between a moved face and one that stays go along.
pub fn push(cx: &Ctx, b: &Body, faces: &[usize], d: f64) -> Res<Vec<Body>> {
    firm(b)?;
    if faces.is_empty() || d == 0.0 { return Ok(vec![b.clone()]); }
    let parts = crate::stamp::stamped(b, faces)?;
    if parts.len() == faces.len() { return crate::stamp::stamp(cx, b, faces, d); }
    if !parts.is_empty() { return Err(KernelError::failed("parts of a divided face cannot move together with whole faces").hint("move them one after the other")); }
    let what = "the faces cannot be moved that far";
    let (grows, size) = (if d > 0.0 { Grows::Yes } else { Grows::No }, b.bounds()?.size().norm());
    let one = |d: f64| -> Res<Vec<Body>> {
        let p = guard(what, || Pushed::of(b, faces, d))?;
        let fits = |n: Body| sound(b, n, grows, 10.0 * size + 1e3 * d.abs()).map_err(|e| { note("push", &e); KernelError::failed(what) });
        guard(what, || p.body(b, cx.feature)).and_then(fits).map(|b| vec![b]).or_else(|e| {
            note("push", &e.message);
            // Where faces meet others than before, space is cut anew.
            let gone: Vec<usize> = p.stirred().iter().enumerate().filter(|x| *x.1).map(|x| x.0).collect();
            let v = guard(what, || crate::heal::heal(cx, b, &gone, &p.news()?, Some(d > 0.0))).map_err(|n| if n.kind == ErrorKind::Cancelled { n } else { note("push anew", &n.message); e.clone() })?;
            let m = |v: &[Body]| v.iter().map(|b| b.mass().map(|m| m.volume)).sum::<Res<f64>>();
            let (old, new) = (b.mass()?.volume, m(&v)?);
            if (new - old) * d <= 0.0 { return Err(e); }
            v.into_iter().map(|n| sound(b, n, Grows::Unsure, 10.0 * size + 1e3 * d.abs()).map_err(|x| { note("push anew", &x); e.clone() })).collect()
        })
    };
    let (first, spare) = Spare::after(|| one(d));
    first.or_else(|e| {
        if e.kind == ErrorKind::Cancelled { return Err(e); }
        let most = below(d.abs() * spare.largest(cx, WIDE, |k| one(k * d).is_ok())?.unwrap_or(0.0));
        let e = KernelError { message: format!("moving by {} does not fit this body: {}", crate::fail::short(d), e.message), ..e };
        Err(if most > 0.0 { e.hint(format!("use {} at most", crate::fail::short(most.copysign(d)))) } else { e })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use kern_script::kernel::Cancel;

    #[test]
    fn a_search_ends_in_time() {
        let cx = Ctx::new(0, Cancel::new());
        let spare = |ms, each| Spare::within(Duration::from_millis(ms), Duration::from_millis(each));
        // Enough time: seven steps come within a few percent.
        let k = spare(60_000, 0).largest(&cx, WIDE, |k| k < 0.7).unwrap().unwrap();
        assert!(k < 0.7 && k > 0.68, "{k}");
        assert_eq!(spare(60_000, 0).largest(&cx, WIDE, |_| false).unwrap(), Some(0.0));
        // An attempt that took too long before is not started again.
        assert_eq!(spare(100, 500).largest(&cx, WIDE, |_| panic!("no time for this")).unwrap(), None);
        // On a slow computer there is more of it until something works, so that a size can be offered at all.
        assert_eq!(spare(100, 200).largest(&cx, WIDE, |k| { std::thread::sleep(Duration::from_millis(90)); k < 0.5 }).unwrap(), Some(0.45));
        // What was found before time ran out still counts.
        let slow = |k: f64| { std::thread::sleep(Duration::from_millis(60)); k < 0.95 };
        assert_eq!(spare(100, 0).largest(&cx, WIDE, slow).unwrap(), Some(0.9));
        cx.cancel.cancel();
        assert_eq!(spare(100, 0).largest(&cx, WIDE, |_| true).unwrap_err().kind, ErrorKind::Cancelled);
    }
}
