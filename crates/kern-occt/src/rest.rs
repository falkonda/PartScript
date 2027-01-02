//! Bodies at rest. A part of a thousand steps has a body for every one of them, each with thousands of faces that it shares with the one
//! before. The shapes are shared, but what is known of the faces is written down for each body, and that adds up to gigabytes. So only
//! the bodies that were used last have all of it at hand. The others keep their shape, whose each face is, and what was measured before
//! it was rounded, which they share too. The rest is put together again as soon as somebody asks, and comes to the very same.
use crate::body::{Inner, Parts, Row, Tags};
use crate::measure::{Carry, Raw};
use kern_script::kernel::Mass;
use occt_topo::Shape;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock, Weak};

/// Lists of numbers in one piece.
struct Lists { ends: Vec<u32>, all: Vec<u32> }
impl Lists {
    fn new(l: &[Tags]) -> Self {
        let mut s = Self { ends: Vec::with_capacity(l.len()), all: Vec::with_capacity(l.iter().map(|t| t.len()).sum()) };
        for t in l { s.all.extend(t); s.ends.push(s.all.len() as u32); }
        s
    }
    fn open(&self) -> Vec<Tags> { let mut from = 0; self.ends.iter().map(|e| { let t = self.all[from..*e as usize].into(); from = *e as usize; t }).collect() }
}

/// What a body keeps.
struct Rest { shape: Shape, rows: Vec<Arc<Row>>, sheet: bool, faces: Lists, edges: Lists, raw: Option<(Arc<Raw>, Mass)>, carry: Option<Arc<Carry>>, tidy: Option<bool>, last: Weak<Inner> }

enum State { Awake(Arc<Inner>), Asleep(Box<Rest>) }

/// Where a body lies, for everybody who holds it.
pub struct Home { pub id: u64, pub faces: usize, pub edges: usize, pub news: OnceLock<[usize; 2]>, pub settled: OnceLock<()>, size: usize, used: AtomicU64, state: Mutex<State> }

static CLOCK: AtomicU64 = AtomicU64::new(1);
/// Faces and edges of all bodies that are awake.
static AWAKE: AtomicUsize = AtomicUsize::new(0);
static ALL: Mutex<Vec<Weak<Home>>> = Mutex::new(Vec::new());
/// Smaller bodies never rest.
const LITTLE: usize = 300;

/// So many faces and edges may be awake, each of them about 600 bytes: a twelfth of the memory of this computer, and 300 MB at least.
fn most() -> usize {
    static MOST: OnceLock<usize> = OnceLock::new();
    *MOST.get_or_init(|| {
        let all = std::fs::read_to_string("/proc/meminfo").ok().and_then(|s| s.lines().find_map(|l| l.strip_prefix("MemTotal:")?.trim().strip_suffix("kB")?.trim().parse::<usize>().ok()));
        (all.unwrap_or(8 << 20) / 12 * 1024 / 600).clamp(500_000, 4_000_000)
    })
}

impl Home {
    pub fn new(b: Inner) -> Arc<Self> {
        let (faces, edges) = (b.parts.faces.len(), b.parts.edges.len());
        let size = if b.net.is_some() || faces + edges < LITTLE { 0 } else { faces + edges };
        let h = Arc::new(Self { id: b.id, faces, edges, news: OnceLock::new(), settled: OnceLock::new(), size, used: AtomicU64::new(CLOCK.fetch_add(1, Ordering::Relaxed)), state: Mutex::new(State::Awake(Arc::new(b))) });
        if size > 0 {
            if let Ok(mut l) = ALL.lock() { l.push(Arc::downgrade(&h)); }
            AWAKE.fetch_add(size, Ordering::Relaxed);
            tuck_in(most());
        }
        h
    }
    /// All of it.
    pub fn wake(&self) -> Arc<Inner> {
        self.used.store(CLOCK.fetch_add(1, Ordering::Relaxed), Ordering::Relaxed);
        let b = {
            let mut s = self.state.lock().unwrap_or_else(|e| e.into_inner());
            let r = match &*s { State::Awake(b) => return b.clone(), State::Asleep(r) => r };
            let b = r.last.upgrade().unwrap_or_else(|| Arc::new(Inner::again(self.id, r.shape.clone(), r.sheet, Parts::again(&r.shape, r.rows.clone()), r.faces.open(), r.edges.open(), r.raw.clone(), r.carry.clone(), r.tidy)));
            *s = State::Awake(b.clone());
            b
        };
        AWAKE.fetch_add(self.size, Ordering::Relaxed);
        tuck_in(most());
        b
    }
    pub fn sleep(&self) {
        let Ok(mut s) = self.state.lock() else { return };
        let State::Awake(b) = &*s else { return };
        // (a copy takes nearly nothing from its own)
        if b.kin().is_some() { return; }
        #[cfg(test)]
        {
            let p = Parts::of(&b.shape);
            assert!(p.faces.len() == b.parts.faces.len() && p.faces.iter().zip(&b.parts.faces).all(|(a, b)| a.as_shape().is_equal(b.as_shape())), "its faces stand in another order");
            assert!(p.edges.len() == b.parts.edges.len() && p.edges.iter().zip(&b.parts.edges).all(|(a, b)| a.edge.as_shape().is_same(b.edge.as_shape())), "its edges stand in another order");
        }
        let (raw, carry) = b.measured();
        let rest = Rest { shape: b.shape.clone(), rows: b.parts.rows.clone(), sheet: b.sheet, faces: Lists::new(&b.face_tags), edges: Lists::new(&b.edge_tags), raw, carry, tidy: b.tidied(), last: Arc::downgrade(b) };
        let was = std::mem::replace(&mut *s, State::Asleep(Box::new(rest)));
        // (there is much to clear away, and nobody has to wait for that)
        rayon::spawn(move || drop(was));
        AWAKE.fetch_sub(self.size, Ordering::Relaxed);
    }
    #[cfg(test)]
    pub fn is_awake(&self) -> bool { self.state.lock().is_ok_and(|s| matches!(*s, State::Awake(_))) }
}
impl Drop for Home { fn drop(&mut self) { if self.size > 0 && self.state.get_mut().is_ok_and(|s| matches!(s, State::Awake(_))) { AWAKE.fetch_sub(self.size, Ordering::Relaxed); } } }

/// Lets the bodies rest that were not used for the longest time, down to three quarters of what may be awake.
pub fn tuck_in(most: usize) {
    if AWAKE.load(Ordering::Relaxed) <= most { return; }
    let mut l: Vec<(u64, Arc<Home>)> = match ALL.try_lock() { Ok(mut l) => { l.retain(|h| h.strong_count() > 0); l.iter().filter_map(Weak::upgrade).map(|h| (h.used.load(Ordering::Relaxed), h)).collect() } Err(_) => return };
    l.sort_unstable_by_key(|h| h.0);
    // the last ones are in use
    let n = l.len().saturating_sub(8);
    for (_, h) in &l[..n] { if AWAKE.load(Ordering::Relaxed) <= most / 4 * 3 { break; } h.sleep(); }
}

#[cfg(test)]
mod tests {
    use crate::{Body, Occt};
    use kern_math::{Frame, Transform, Vec3};
    use kern_script::kernel::{BoolOp, Cancel, Ctx, Kernel};

    fn told(b: &Body) -> String { format!("{:?} {:?} {:?} {:?} {:?} {:?} {:?}", b.mass(), b.bounds(), b.faces(), b.edges(), b.face_tags, b.edge_tags, crate::show::lies(b).unwrap().iter().map(|l| (l.sits, l.hollow, l.rim.clone())).collect::<Vec<_>>()) }

    /// A body that rested is the very same, and so is what is made from it.
    #[test]
    fn nothing_is_lost_while_it_rests() {
        let cx = |f| Ctx::new(f, Cancel::default());
        let hole = |f: u32, x: f64, y: f64| Occt.transform(&cx(f), &Occt.cylinder(&cx(f), &Frame::WORLD, 1.5, 9.0).unwrap(), &Transform::translation(Vec3::new(x, y, -2.0)), &[(f, f)]).unwrap();
        let mut b = Occt.cuboid(&cx(1), &Frame::WORLD, Vec3::new(100.0, 100.0, 4.0)).unwrap();
        for i in 0..90 { b = Occt.boolean(&cx(i + 2), BoolOp::Difference, &[&b], &[&hole(i + 2, f64::from(i % 10) * 9.0 + 8.0, f64::from(i / 10) * 9.0 + 8.0)]).unwrap().remove(0); }
        let more = |b: &Body| Occt.boolean(&cx(200), BoolOp::Difference, &[b], &[&hole(200, 94.0, 94.0)]).unwrap().remove(0);
        let (was, next) = (told(&b), crate::anew(|| told(&more(&b))));
        let b = b.rested();
        assert_eq!(told(&b), was);
        let b = b.rested();
        assert_eq!(crate::anew(|| told(&more(&b))), next);
    }
}
