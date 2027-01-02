//! Work on a few faces that comes again. Where a step early in a long part changes, most of the later ones do on a new body what
//! they did on the old one, because the faces they work on are the very same. What comes out is then the same as well, to the last digit.
//!
//! What the work depends on is told in full and compared in full. The faces in it are told by their surfaces and edges as they stand in
//! memory. They are held on to, so that nothing else can come to stand there.
use crate::body::{Body, Tags, children};
use crate::fail::Res;
use crate::geom::motion;
use kern_math::Vec3;
use occt_topo::brep::tool as bt;
use occt_topo::{Face, Orientation, Shape};
use std::any::Any;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// All that some work depends on.
pub struct Key { told: Vec<u64>, hold: Vec<Shape>, /** Something has no number. */ blank: bool }

impl Key {
    pub fn new(what: &str, feature: u32) -> Self { Self { told: what.bytes().map(u64::from).chain([u64::MAX, u64::from(feature)]).collect(), hold: vec![], blank: false } }
    pub fn int(&mut self, n: usize) -> &mut Self { self.told.push(n as u64); self }
    pub fn num(&mut self, x: f64) -> &mut Self { self.told.push(x.to_bits()); self }
    pub fn tags(&mut self, t: &Tags) -> &mut Self { self.int(t.len()).told.extend(t.iter().map(|t| u64::from(*t))); self }
    pub fn shape(&mut self, s: &Shape) {
        self.told.push(s.tshape_addr() as u64 * 4 + match s.orientation() { Orientation::Forward => 0, Orientation::Reversed => 1, Orientation::Internal => 2, Orientation::External => 3 });
        self.place(s.location());
    }
    pub fn hold(&mut self, s: &Shape) { self.shape(s); self.hold.push(s.clone()); }
    fn place(&mut self, l: &occt_topo::Location) {
        if l.is_identity() { self.told.push(0); return; }
        let Some(t) = motion(l) else { self.blank = true; return };
        self.told.push(1);
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] { let p = t.point(p); self.num(p.x).num(p.y).num(p.z); }
    }
    /// A face by what it is made of: it may have been put together anew.
    pub fn face(&mut self, f: &Face) -> &mut Self {
        let (s, l) = bt::surface(f);
        self.told.push(s.map_or(0, |s| Arc::as_ptr(&s).cast::<()>() as u64));
        self.place(&l);
        self.num(bt::tolerance_face(f)).int((f.as_shape().orientation() == Orientation::Reversed) as usize);
        let wires = children(&f.as_shape().oriented(Orientation::Forward));
        self.int(wires.len());
        for w in wires { let e = children(&w); self.int(e.len()); e.iter().for_each(|e| self.shape(e)); }
        self.hold.push(f.as_shape().clone());
        self
    }
    /// All faces of a body and whose they are.
    pub fn body(&mut self, b: &Body) -> &mut Self {
        self.int(b.parts.faces.len());
        for (f, t) in b.parts.faces.iter().zip(&b.face_tags) { self.face(f).tags(t); }
        b.edge_tags.iter().for_each(|t| { self.tags(t); });
        self
    }
}

struct Slot { got: Arc<dyn Any + Send + Sync>, _hold: Vec<Shape>, size: usize, used: u64 }
#[derive(Default)]
struct Kept { all: HashMap<Vec<u64>, Slot>, size: usize, clock: u64 }

/// So many faces at most. Nearly all of them belong to bodies that are kept anyway.
const MOST: usize = 60_000;

fn kept() -> &'static Mutex<Kept> { static K: OnceLock<Mutex<Kept>> = OnceLock::new(); K.get_or_init(Mutex::default) }

static OFF: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
/// Does some work without looking at what came out before, to hold the one against the other. That goes for all threads until it is done.
pub fn anew<T>(work: impl FnOnce() -> T) -> T {
    use std::sync::atomic::Ordering::SeqCst;
    struct On; impl Drop for On { fn drop(&mut self) { OFF.fetch_sub(1, SeqCst); } }
    OFF.fetch_add(1, SeqCst);
    let _on = On;
    work()
}

/// What came out the last time, or else the work is done. An error is not kept. `size` counts the faces in it.
pub fn again<T: Clone + Send + Sync + 'static>(k: Key, size: impl Fn(&T) -> usize, work: impl FnOnce() -> Res<T>) -> Res<T> {
    if k.blank || OFF.load(std::sync::atomic::Ordering::SeqCst) > 0 { return work(); }
    if let Ok(mut l) = kept().lock() {
        l.clock += 1;
        let now = l.clock;
        if let Some(s) = l.all.get_mut(&k.told) { s.used = now; if let Some(t) = s.got.downcast_ref::<T>() { return Ok(t.clone()); } }
    }
    let t = work()?;
    let size = 1 + k.hold.len() + size(&t);
    if let Ok(mut l) = kept().lock() {
        l.clock += 1;
        let used = l.clock;
        l.size += size;
        if let Some(old) = l.all.insert(k.told, Slot { got: Arc::new(t.clone()), _hold: k.hold, size, used }) { l.size -= old.size; }
        if l.size > MOST {
            // the older half goes
            let mut at: Vec<u64> = l.all.values().map(|s| s.used).collect();
            let half = at.len() / 2;
            let line = *at.select_nth_unstable(half).1;
            l.all.retain(|_, s| s.used >= line);
            l.size = l.all.values().map(|s| s.size).sum();
        }
    }
    Ok(t)
}
