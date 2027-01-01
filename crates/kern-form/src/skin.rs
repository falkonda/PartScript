//! The soft surface as exact patches: B-spline surfaces that meet without a jump in direction, and nearly none in curvature.
//!
//! Where four faces meet at every point the soft surface is a cubic B-spline already. The mesh is made finer only where that isn't so yet: beside
//! edges that are sharp for a while, and around points where more or fewer faces meet. What is left of those gets a `Cap`. Then everything between
//! the lines that leave such points becomes one patch. All of it is weights on the points of the cage, so it stays right while they move.
use crate::cap::{self, Cap, DEGREE, raise};
use crate::net::{NONE, Net, Weights};
use crate::star::Kind;
use kern_math::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// A patch. Its poles are `nu * nv` rows of `Skin::poles` from `first` on, those along v one after the other.
#[derive(Clone, Debug)]
pub struct Patch { pub degree: usize, /// Knots with their repeats.
    pub ku: Vec<f64>, pub kv: Vec<f64>, pub nu: usize, pub nv: usize, pub first: usize,
    /// The face of the cage that most of it comes from.
    pub face: u32 }

/// Where an edge runs on a patch: along which of its sides (v = 0, u = 1, v = 1, u = 0, all walked around it), from where to where.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Side { pub patch: u32, pub side: u8, pub from: f64, pub to: f64 }

/// Between two patches, or at the end of the surface.
#[derive(Clone, Debug)]
pub struct Border { pub ends: [u32; 2], pub hard: bool, /// The patch that walks it from the first end to the second, and the other one.
    pub sides: [Option<Side>; 2], /// The points of the cage it comes from, if it lies on one of its edges.
    pub edge: Option<(u32, u32)> }

#[derive(Clone, Debug, Default)]
pub struct Skin { pub patches: Vec<Patch>, pub borders: Vec<Border>, pub poles: Weights, /// Ends of borders.
    pub ends: Weights }

/// Sums of points of the cage, put together piece by piece.
#[derive(Default)]
struct Rows { w: Weights }
impl Rows {
    fn keep(&mut self, r: impl Iterator<Item = (u32, f64)>) -> u32 { if self.w.start.is_empty() { self.w.start.push(0); } for (i, x) in r { self.w.of.push(i); self.w.w.push(x); } self.w.start.push(self.w.of.len() as u32); self.w.len() as u32 - 1 }
}
/// Adds rows up without a list of all points for each.
struct Sum { at: Vec<f64>, seen: Vec<bool>, list: Vec<u32> }
impl Sum {
    fn new(n: usize) -> Self { Self { at: vec![0.0; n], seen: vec![false; n], list: vec![] } }
    fn add(&mut self, w: &Weights, row: u32, k: f64) { if k == 0.0 { return; } for (i, x) in w.row(row as usize) { let i = i as usize; if !self.seen[i] { self.seen[i] = true; self.list.push(i as u32); } self.at[i] += k * x; } }
    fn take(&mut self) -> Vec<(u32, f64)> { self.list.sort_unstable(); let r = self.list.iter().map(|i| { self.seen[*i as usize] = false; (*i, std::mem::take(&mut self.at[*i as usize])) }).filter(|x| x.1 != 0.0).collect(); self.list.clear(); r }
}

/// A piece of the surface that is one polynomial, in a square of a face of the first mesh with only four-sided faces.
pub(crate) struct Leaf { pub level: u32, pub x: u32, pub y: u32, /// The square corner where its own grid begins, counted around.
    pub turn: u8, pub body: Body }
/// Out of which it is made: the sixteen points of a spline, or those of a star at that level.
pub(crate) enum Body { Spline(Vec<u32>), Cap(Arc<Cap>, usize, Vec<u32>) }

/// A place around a point: the face, and which of its corners the point is.
type Spot = (usize, usize);

impl Net {
    /// The next face around the point at a corner, and the corner there. The point stays, the walk goes the way the faces turn.
    pub(crate) fn turn(&self, (f, i): Spot) -> Option<Spot> {
        let s = self.around(f);
        let e = s[(i + s.len() - 1) % s.len()] as usize;
        let b = self.beside[e];
        let g = if b[0] == f as u32 { b[1] } else { b[0] };
        if g == NONE { return None; }
        let j = self.around(g as usize).iter().position(|x| *x as usize == e)?;
        // Walked the other way there, so the point is where that side begins.
        Some((g as usize, j))
    }
    pub(crate) fn hard(&self, e: u32) -> bool { self.sharp[e as usize].is_infinite() }
    /// The corners around a point, cut apart at hard edges. Those of each sector are in order.
    pub(crate) fn sectors(&self, start: Spot) -> (Kind, Vec<Vec<Spot>>) {
        let p = self.face(start.0)[start.1];
        let mut all = vec![start];
        let first_edge = |s: &Spot| self.around(s.0)[s.1];
        // Back to where the surface begins, if it does.
        let mut at = start;
        while let Some(n) = self.turn(at) { if n == start { break; } all.push(n); at = n; }
        if self.turn(at).is_none() {
            let mut k = start;
            // The other way round: over the edge that leaves the point.
            loop {
                let e = self.around(k.0)[k.1] as usize;
                let b = self.beside[e];
                let g = if b[0] == k.0 as u32 { b[1] } else { b[0] };
                if g == NONE { break; }
                let s = self.around(g as usize);
                let Some(j) = s.iter().position(|x| *x as usize == e) else { break };
                k = (g as usize, (j + 1) % s.len());
                all.insert(0, k);
            }
        }
        let hard: usize = self.edges_at(p as usize).iter().filter(|e| self.hard(**e)).count();
        let kind = match hard { 0 => Kind::Soft, 1 => Kind::Dart, 2 if !self.pinned[p as usize].is_infinite() => Kind::Crease, _ => Kind::Corner };
        if hard > 0 { let k = all.iter().position(|s| self.hard(first_edge(s))).unwrap_or(0); all.rotate_left(k); }
        if hard < 2 { return (kind, vec![all]); }
        let mut out: Vec<Vec<Spot>> = vec![];
        for s in all { if out.is_empty() || self.hard(first_edge(&s)) { out.push(vec![]); } if let Some(l) = out.last_mut() { l.push(s); } }
        (kind, out)
    }
    /// The faces listed, as a mesh of their own, with the points and edges as they are here.
    fn part(&self, faces: &[usize]) -> (Self, Vec<u32>) {
        let mut new = vec![NONE; self.points];
        let mut old = vec![];
        let list: Vec<Vec<u32>> = faces.iter().map(|f| self.face(*f).iter().map(|p| { let n = &mut new[*p as usize]; if *n == NONE { *n = old.len() as u32; old.push(*p); } *n }).collect()).collect();
        let mut n = Self::new(old.len(), &list, &[], &[]).unwrap_or_default();
        for (e, s) in n.sharp.iter_mut().enumerate() { if n.beside[e][1] == NONE { continue; } let [a, b] = n.edges[e]; if let Some(o) = self.edge(old[a as usize], old[b as usize]) { *s = self.sharp[o as usize]; } }
        for (p, s) in n.pinned.iter_mut().enumerate() { *s = self.pinned[old[p] as usize]; }
        (n, old)
    }
}

/// What to do at a corner of a face.
enum At { Plain, Cap(Kind, Vec<Spot>, usize), Finer }

/// The pieces, and what they are sums of: rows for splines, and the points of each level for stars.
pub(crate) struct Pieces { pub leaves: Vec<Vec<Leaf>>, pub rows: Weights, pub levels: Vec<Weights> }

struct Maker<'a> { points: usize, rows: Rows, sum: Sum, levels: Vec<Weights>, /// How much finer the mesh gets before a soft point gets its cap, by the number of that point in the first mesh.
    depth: &'a dyn Fn(u32) -> usize, /// Whether a sector at a corner points inward.
    inward: &'a dyn Fn(&Net, &[Spot], &Weights) -> bool }

impl Maker<'_> {
    fn semi(n: &Net, p: u32) -> bool { n.edges_at(p as usize).iter().any(|e| { let s = n.sharp[*e as usize]; s > 0.0 && s.is_finite() }) }
    fn look(&self, n: &Net, w: &Weights, at: Spot, level: usize, name: u32) -> At {
        let p = n.face(at.0)[at.1];
        let (kind, sectors) = n.sectors(at);
        let Some((mine, i)) = sectors.into_iter().find_map(|s| s.iter().position(|x| *x == at).map(|i| (s, i))) else { return At::Finer };
        let k = mine.len();
        let kind = if kind == Kind::Corner && k > 1 && (self.inward)(n, &mine, w) { Kind::Inner } else { kind };
        if kind.plain(k) { return At::Plain; }
        if Self::semi(n, p) || n.edges_at(p as usize).iter().any(|e| Self::semi(n, n.other(*e, p))) || level < (self.depth)(name) { return At::Finer; }
        At::Cap(kind, mine, i)
    }
    /// The two points beyond an edge of a face, those beside its corner `i` and beside the next.
    fn beyond(n: &Net, f: usize, i: usize) -> Option<(usize, usize, [u32; 2])> {
        let e = n.around(f)[i % 4];
        if n.hard(e) { return None; }
        let b = n.beside[e as usize];
        let g = if b[0] == f as u32 { b[1] } else { b[0] } as usize;
        let j = n.around(g).iter().position(|x| *x == e)?;
        let c = n.face(g);
        Some((g, j, [c[(j + 2) % 4], c[(j + 3) % 4]]))
    }
    /// The sixteen points of the spline over a face whose corners are all plain, `[u][v]`.
    fn spline(&mut self, n: &Net, w: &Weights, f: usize) -> [[u32; 4]; 4] {
        let c = n.face(f);
        let mut g = [[NONE; 4]; 4];
        let mut own: HashMap<u32, u32> = HashMap::new();
        let mut row = |m: &mut Self, p: u32| *own.entry(p).or_insert_with(|| m.rows.keep(w.row(p as usize)));
        (g[1][1], g[2][1], g[2][2], g[1][2]) = (row(self, c[0]), row(self, c[1]), row(self, c[2]), row(self, c[3]));
        let sides: Vec<_> = (0..4).map(|i| Self::beyond(n, f, i)).collect();
        if let Some(s) = &sides[0] { (g[1][0], g[2][0]) = (row(self, s.2[0]), row(self, s.2[1])); }
        if let Some(s) = &sides[1] { (g[3][1], g[3][2]) = (row(self, s.2[0]), row(self, s.2[1])); }
        if let Some(s) = &sides[2] { (g[2][3], g[1][3]) = (row(self, s.2[0]), row(self, s.2[1])); }
        if let Some(s) = &sides[3] { (g[0][2], g[0][1]) = (row(self, s.2[0]), row(self, s.2[1])); }
        // Across the corners, where neither side ends.
        for (i, (x, y)) in [(0, 0), (3, 0), (3, 3), (0, 3)].into_iter().enumerate() {
            if sides[i].is_some() && sides[(i + 3) % 4].is_some() { if let Some((h, k)) = n.turn((f, i)).and_then(|s| n.turn(s)) { g[x][y] = row(self, n.face(h)[(k + 2) % 4]); } }
        }
        let mirror = |m: &mut Self, a: u32, b: u32| { m.sum.add(&m.rows.w, a, 2.0); m.sum.add(&m.rows.w, b, -1.0); let r = m.sum.take(); m.rows.keep(r.into_iter()) };
        // Beyond a hard edge everything is mirrored.
        for (i, (out, near, far)) in [(0, (0, 1, 2)), (2, (3, 2, 1))] { if sides[i].is_none() { for x in 0..4 { if g[x][near] != NONE && g[x][far] != NONE { g[x][out] = mirror(self, g[x][near], g[x][far]); } } } }
        for (i, (out, near, far)) in [(3, (0, 1, 2)), (1, (3, 2, 1))] { if sides[i].is_none() { for y in 0..4 { if g[out][y] == NONE { g[out][y] = mirror(self, g[near][y], g[far][y]); } } } }
        g
    }
    /// The points of the star around a point, in the order `Star` counts them.
    fn star(n: &Net, s: &crate::star::Star, mine: &[Spot]) -> Option<Vec<u32>> {
        let mut out = vec![NONE; s.points()];
        for (i, (f, c)) in mine.iter().enumerate() {
            let q = n.face(*f);
            let at = |j: usize| q[(c + j) % 4];
            out[0] = at(0);
            out[s.id(i, 1, 0) as usize] = at(1);
            out[s.id(i, 1, 1) as usize] = at(2);
            out[s.id(i, 0, 1) as usize] = at(3);
            let (g, j, [far, near]) = Self::beyond(n, *f, c + 1)?;
            out[s.id(i, 2, 0) as usize] = far;
            out[s.id(i, 2, 1) as usize] = near;
            let (_, _, [far, near]) = Self::beyond(n, *f, c + 2)?;
            out[s.id(i, 1, 2) as usize] = far;
            out[s.id(i, 0, 2) as usize] = near;
            let (_, _, [far, _]) = Self::beyond(n, g, j + 3)?;
            out[s.id(i, 2, 2) as usize] = far;
        }
        out.iter().all(|p| *p != NONE).then_some(out)
    }
}

impl Leaf {
    pub(crate) fn degree(&self) -> usize { match self.body { Body::Spline(_) => 3, Body::Cap(..) => DEGREE } }
}
impl Pieces {
    /// Its `(degree + 1)^2` Bernstein points.
    fn expand(&self, l: &Leaf, sum: &mut Sum, out: &mut Rows) -> Vec<u32> {
        const B: [[f64; 4]; 4] = [[1.0, 4.0, 1.0, 0.0], [0.0, 4.0, 2.0, 0.0], [0.0, 2.0, 4.0, 0.0], [0.0, 1.0, 4.0, 1.0]];
        let mut to = vec![];
        match &l.body {
            Body::Spline(g) => for a in B { for b in B { for (i, x) in a.iter().enumerate() { for (j, y) in b.iter().enumerate() { sum.add(&self.rows, g[i * 4 + j], x * y / 36.0); } } to.push(out.keep(sum.take().into_iter())); } },
            Body::Cap(c, i, star) => { let d = (DEGREE + 1) * (DEGREE + 1); for q in 0..d { for (p, x) in star.iter().zip(c.weights.row(i * d + q)) { sum.add(&self.levels[l.level as usize], *p, *x); } to.push(out.keep(sum.take().into_iter())); } }
        }
        to
    }
}

/// Why a cage has no skin.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Stuck { /// So many faces meet at a point that no smooth piece is made for it.
    Crowded(u32), /// It should not happen: a place that never becomes smooth.
    Deep(u32) }

/// How often the mesh is halved around a point at most.
const DEEPEST: usize = 8;
/// More faces than that around one point are refused.
pub const CROWD: usize = 32;

/// The mesh that patches are cut from: the cage once finer, or twice where it has faces with other than four sides.
pub(crate) fn base(cage: &Net) -> (Net, Weights) {
    let (n, w) = cage.finer();
    if cage.quads() { return (n, w); }
    let (m, v) = n.finer();
    let v = v.after(&w, cage.points);
    (m, v)
}

/// `points` is where the points of the cage are now. It only decides which corners point inward and how fine the caps have to be: the skin stays right for others.
pub fn skin(cage: &Net, points: &[Vec3], within: f64) -> Result<Skin, Stuck> {
    let (n0, w0) = base(cage);
    let p = pieces(&n0, &w0, points, within)?;
    Ok(join(&p, &n0, &w0, cage))
}
pub(crate) fn pieces(n0: &Net, w0: &Weights, points: &[Vec3], within: f64) -> Result<Pieces, Stuck> {
    let here: Vec<Vec3> = w0.apply(points);
    let inward = |n: &Net, s: &[Spot], w: &Weights| {
        let at = |p: u32| w.row(p as usize).fold(Vec3::ZERO, |a, (i, x)| a + points[i as usize] * x);
        s.iter().map(|(f, c)| { let q = n.face(*f); let o = at(q[*c]); (at(q[(c + 1) % 4]) - o).angle(at(q[(c + 2) % 4]) - o) + (at(q[(c + 2) % 4]) - o).angle(at(q[(c + 3) % 4]) - o) }).sum::<f64>() > std::f64::consts::PI
    };
    // How deep to go at each point that is no ordinary one, so that its cap comes close enough to the soft surface.
    let mut deep: HashMap<u32, usize> = HashMap::new();
    let mut seen = vec![false; n0.points];
    for f in 0..n0.faces() { for i in 0..4 {
        let p = n0.face(f)[i];
        if std::mem::replace(&mut seen[p as usize], true) { continue; }
        let (kind, sectors) = n0.sectors((f, i));
        for s in sectors {
            if kind.plain(s.len()) { continue; }
            if s.len() > CROWD { return Err(Stuck::Crowded(p)); }
            let kind = if kind == Kind::Corner && s.len() > 1 && inward(n0, &s, w0) { Kind::Inner } else { kind };
            let cap = cap::cap(kind, s.len());
            let Some(star) = Maker::star(n0, &cap.star, &s) else { continue };
            let mut star: Vec<Vec3> = star.iter().map(|p| here[*p as usize]).collect();
            let mut k = 0;
            while k < DEEPEST && cap.off(&star) >= within { star = cap.star.inward(&star); k += 1; }
            // Both sides of a sharp edge go as deep as the one that needs it.
            let d = deep.entry(p).or_insert(0);
            *d = k.max(*d);
        }
    } }
    let depth = |p: u32| deep.get(&p).copied().unwrap_or(0);
    let mut m = Maker { points: points.len(), rows: Rows::default(), sum: Sum::new(points.len()), levels: vec![], depth: &depth, inward: &inward };
    let leaves = m.leaves(n0, w0)?;
    Ok(Pieces { leaves, rows: m.rows.w, levels: m.levels })
}

impl Maker<'_> {
    /// All pieces, by the face of the first mesh they lie in.
    fn leaves(&mut self, n0: &Net, w0: &Weights) -> Result<Vec<Vec<Leaf>>, Stuck> {
        let mut out: Vec<Vec<Leaf>> = (0..n0.faces()).map(|_| vec![]).collect();
        // Which square of which face of the first mesh each face is: face, x, y, turn.
        let mut own: Vec<(u32, u32, u32, u8)> = (0..n0.faces() as u32).map(|f| (f, 0, 0, 0)).collect();
        let mut names: Vec<u32> = (0..n0.points as u32).collect();
        let mut want: Vec<usize> = (0..n0.faces()).collect();
        let (mut net, mut w) = (n0.clone(), w0.clone());
        let mut level = 0;
        loop {
            let mut open = vec![];
            for f in want {
                let mut fine = false;
                let mut capped = None;
                for i in 0..4 { let name = names[net.face(f)[i] as usize]; match self.look(&net, &w, (f, i), level, name) { At::Plain => {} At::Finer => fine = true, At::Cap(kind, mine, at) => capped = Some((kind, mine, at, i)) } }
                fine |= net.face(f).iter().any(|p| Self::semi(&net, *p));
                if fine { open.push(f); continue; }
                let (face, x, y, turn) = own[f];
                let at = |body, turn| Leaf { level: level as u32, x, y, turn, body };
                let leaf = match capped {
                    None => { let g = self.spline(&net, &w, f); at(Body::Spline(g.concat()), turn) }
                    Some((kind, mine, s, i)) => {
                        let k = mine.len();
                        if k > CROWD { return Err(Stuck::Crowded(net.face(f)[i])); }
                        let c: Arc<Cap> = cap::cap(kind, k);
                        let star = Self::star(&net, &c.star, &mine).ok_or(Stuck::Deep(face))?;
                        at(Body::Cap(c, s, star), (turn + i as u8) % 4)
                    }
                };
                out[face as usize].push(leaf);
            }
            if open.is_empty() { self.levels.push(w); return Ok(out); }
            level += 1;
            if level > 24 { return Err(Stuck::Deep(own[open[0]].0)); }
            // Only these and what touches them goes on.
            let mut near = vec![false; net.points];
            let mut is_open = vec![false; net.faces()];
            for f in &open { is_open[*f] = true; for p in net.face(*f) { near[*p as usize] = true; } }
            let keep: Vec<usize> = (0..net.faces()).filter(|f| net.face(*f).iter().any(|p| near[*p as usize])).collect();
            let (part, old) = net.part(&keep);
            let mut some = Rows::default();
            for p in &old { some.keep(w.row(*p as usize)); }
            let (next, step) = part.finer();
            self.levels.push(std::mem::replace(&mut w, step.after(&some.w, self.points)));
            names = old.iter().map(|p| names[*p as usize]).chain(std::iter::repeat(NONE)).take(next.points).collect();
            let mut now = Vec::with_capacity(next.faces());
            want = vec![];
            for f in &keep { let (face, x, y, turn) = own[*f]; for c in 0..4u8 {
                let t = (turn + c) % 4;
                let (dx, dy) = [(0, 0), (1, 0), (1, 1), (0, 1)][t as usize];
                if is_open[*f] { want.push(now.len()); }
                now.push((face, 2 * x + dx, 2 * y + dy, t));
            } }
            own = now;
            net = next;
        }
    }
}

/// A block of faces of the first mesh that becomes one patch: which face lies at each place, and by how many quarters it is turned there.
struct Block { nx: usize, ny: usize, cells: Vec<(u32, u8)> }

/// Which edges of the first mesh become borders, and what lies between them.
fn blocks(n: &Net) -> (Vec<bool>, Vec<Block>) {
    let mut line: Vec<bool> = (0..n.edges.len()).map(|e| n.hard(e as u32)).collect();
    let mut spot: Vec<Option<Spot>> = vec![None; n.points];
    for f in 0..n.faces() { for (i, p) in n.face(f).iter().enumerate() { if spot[*p as usize].is_none() { spot[*p as usize] = Some((f, i)); } } }
    let kinds: Vec<Option<bool>> = spot.iter().map(|s| s.map(|s| { let (k, l) = n.sectors(s); l.iter().all(|s| k.plain(s.len())) })).collect();
    // Straight on over a soft point with four edges.
    let on = |e: u32, p: u32| -> Option<u32> {
        if n.edges_at(p as usize).iter().any(|e| n.hard(*e)) || kinds[p as usize] != Some(true) { return None; }
        let near = n.beside[e as usize];
        n.edges_at(p as usize).iter().copied().find(|x| *x != e && !n.beside[*x as usize].iter().any(|f| near.contains(f)))
    };
    let draw = |line: &mut Vec<bool>, e: u32, p: u32| { let (mut e, mut p) = (e, p); loop { line[e as usize] = true; let q = n.other(e, p); match on(e, q) { Some(x) if !line[x as usize] => { e = x; p = q; } _ => break } } };
    for p in 0..n.points { if kinds[p] == Some(false) { for e in n.edges_at(p) { if !line[*e as usize] { draw(&mut line, *e, p as u32); } } } }
    loop {
        let mut of = vec![NONE; n.faces()];
        let mut out: Vec<Block> = vec![];
        let mut again = false;
        for f in 0..n.faces() {
            if of[f] != NONE { continue; }
            let me = out.len() as u32;
            of[f] = me;
            let mut at: HashMap<(i32, i32), (u32, u8)> = HashMap::from([((0, 0), (f as u32, 0))]);
            let mut todo = vec![(f, 0i32, 0i32, 0u8)];
            let mut place: HashMap<u32, (i32, i32, u8)> = HashMap::from([(f as u32, (0, 0, 0))]);
            let mut cut = None;
            while let Some((g, x, y, t)) = todo.pop() {
                for i in 0..4 {
                    let e = n.around(g)[i];
                    if line[e as usize] { continue; }
                    let b = n.beside[e as usize];
                    let h = if b[0] == g as u32 { b[1] } else { b[0] } as usize;
                    let Some(j) = n.around(h).iter().position(|s| *s == e) else { continue };
                    // Side i of this face lies on side i + t of its square; there side j has to lie on the opposite one.
                    let s = (i + t as usize) % 4;
                    let (dx, dy) = [(0, -1), (1, 0), (0, 1), (-1, 0)][s];
                    let u = ((s + 2 + 8 - j) % 4) as u8;
                    let want = (x + dx, y + dy, u);
                    match place.get(&(h as u32)) {
                        Some(p) if *p == want => {}
                        Some(_) => cut = Some(e),
                        None => { if at.contains_key(&(want.0, want.1)) { cut = Some(e); continue; } place.insert(h as u32, want); at.insert((want.0, want.1), (h as u32, u)); of[h] = me; todo.push((h, want.0, want.1, u)); }
                    }
                }
            }
            let (x0, x1) = (at.keys().map(|k| k.0).min().unwrap_or(0), at.keys().map(|k| k.0).max().unwrap_or(0));
            let (y0, y1) = (at.keys().map(|k| k.1).min().unwrap_or(0), at.keys().map(|k| k.1).max().unwrap_or(0));
            let (nx, ny) = ((x1 - x0 + 1) as usize, (y1 - y0 + 1) as usize);
            // It goes around and meets itself: cut it there, or in the middle if it was cut there before.
            let both = |line: &mut Vec<bool>, e: u32| { let [a, b] = n.edges[e as usize]; draw(line, e, a); draw(line, e, b); };
            if let Some(e) = cut { both(&mut line, e); again = true; }
            else if nx * ny != at.len() {
                // An inner step in its outline can't be if all lines run on; cut everything in it apart then.
                for g in place.keys() { for e in n.around(*g as usize) { line[*e as usize] = true; } }
                again = true;
            } else {
                let mut selves = [false; 2];
                for (g, (_, _, t)) in &place { for (i, e) in n.around(*g as usize).iter().enumerate() { let b = n.beside[*e as usize]; if b[1] != NONE && b.iter().all(|h| place.contains_key(h)) && line[*e as usize] { selves[(i + *t as usize + 1) % 2] = true; } } }
                // Side 1 and 3 look along x: those meet around x.
                let mid = |along: bool| { let (x, y) = if along { (x0 + nx as i32 / 2, y0) } else { (x0, y0 + ny as i32 / 2) }; at.get(&(x, y)).map(|(g, t)| n.around(*g as usize)[((if along { 3 } else { 0 }) + 4 - *t as usize) % 4]) };
                for (s, along, len) in [(selves[0], true, nx), (selves[1], false, ny)] { if s && len > 1 && let Some(e) = mid(along) { both(&mut line, e); again = true; } }
            }
            if again { break; }
            let mut cells = Vec::with_capacity(nx * ny);
            for y in y0..=y1 { for x in x0..=x1 { cells.push(at[&(x, y)]); } }
            out.push(Block { nx, ny, cells });
        }
        if !again { return (line, out); }
    }
}

/// How much each Bernstein point counts in the blossom of a polynomial at `t`.
fn blossom(t: &[f64]) -> Vec<f64> {
    let d = t.len();
    let mut b = vec![0.0; d + 1];
    b[0] = 1.0;
    for (i, t) in t.iter().enumerate() { let mut keep = 0.0; for x in b.iter_mut().take(i + 1) { let y = *x; *x = keep + (1.0 - t) * y; keep = t * y; } b[i + 1] = keep; }
    b
}

/// How many threads to work with.
pub(crate) fn cores() -> usize { std::thread::available_parallelism().map_or(1, usize::from).min(8) }

fn join(pieces: &Pieces, n: &Net, w: &Weights, cage: &Net) -> Skin {
    let (line, blocks) = blocks(n);
    // From a side of a face to where it lies on a patch.
    let mut lies: HashMap<(u32, u8), (u32, u8, usize)> = HashMap::new();
    for (me, b) in blocks.iter().enumerate() { for (c, (f, t)) in b.cells.iter().enumerate() { for side in 0..4u8 { lies.insert((*f, side), (me as u32, (side + t) % 4, match (side + t) % 4 { 0 | 2 => c % b.nx, _ => c / b.nx })); } } }
    let next = std::sync::atomic::AtomicUsize::new(0);
    let work = || {
        let (mut sum, mut out) = (Sum::new(cage.points), vec![]);
        loop { let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed); let Some(b) = blocks.get(i) else { return out }; out.push((i, patch(pieces, b, cage, &mut sum))); }
    };
    let mut made: Vec<(usize, (Patch, Weights))> = if blocks.len() < 4 { work() } else { std::thread::scope(|s| { let h: Vec<_> = (0..cores()).map(|_| s.spawn(work)).collect(); h.into_iter().flat_map(|h| h.join().unwrap_or_default()).collect() }) };
    made.sort_unstable_by_key(|m| m.0);
    let mut skin = Skin::default();
    skin.poles.start.push(0);
    for (_, (mut p, w)) in made { p.first = skin.poles.len(); skin.poles.append(w); skin.patches.push(p); }
    Ends { sum: Sum::new(cage.points) }.borders(n, w, &line, &lies, cage, &blocks, &mut skin);
    skin
}

/// One block as a patch, with its poles.
fn patch(all: &Pieces, b: &Block, cage: &Net, sum: &mut Sum) -> (Patch, Weights) {
    let deg = if b.cells.iter().any(|c| all.leaves[c.0 as usize].iter().any(|l| l.degree() > 3)) { DEGREE } else { 3 };
    let mut rows = Rows::default();
    // Pieces in the place and direction they have on the patch, with corner and size.
    let mut pieces: Vec<(f64, f64, f64, Vec<u32>)> = vec![];
    let (mut us, mut vs): (Vec<f64>, Vec<f64>) = ((0..=b.nx).map(|i| i as f64).collect(), (0..=b.ny).map(|i| i as f64).collect());
    for (c, (f, t)) in b.cells.iter().enumerate() {
        let (cx, cy) = ((c % b.nx) as f64, (c / b.nx) as f64);
        for l in &all.leaves[*f as usize] {
            let s = 0.5f64.powi(l.level as i32);
            let (x, y) = (l.x as f64 * s, l.y as f64 * s);
            let (x, y) = match t { 0 => (x, y), 1 => (1.0 - y - s, x), 2 => (1.0 - x - s, 1.0 - y - s), _ => (y, 1.0 - x - s) };
            let turn = (l.turn + t) % 4;
            let points = all.turned(l, turn, deg, sum, &mut rows);
            us.extend([cx + x, cx + x + s]);
            vs.extend([cy + y, cy + y + s]);
            pieces.push((cx + x, cy + y, s, points));
        }
    }
    for k in [&mut us, &mut vs] { k.sort_by(f64::total_cmp); k.dedup(); }
    let knots = |b: &[f64]| { let mut k = vec![b[0]; deg + 1]; for t in &b[1..b.len() - 1] { k.extend(std::iter::repeat_n(*t, deg - 2)); } k.extend(std::iter::repeat_n(b[b.len() - 1], deg + 1)); k };
    let (ku, kv) = (knots(&us), knots(&vs));
    let (nu, nv) = (ku.len() - deg - 1, kv.len() - deg - 1);
    // For each pole the widest span it has a say in: from there its blossom is worked out.
    let spans = |k: &[f64], n: usize| -> Vec<(f64, f64)> { (0..n).map(|i| (i..=i + deg).map(|j| (k[j], k[j + 1])).max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0))).unwrap_or((0.0, 1.0))).collect() };
    let (su, sv) = (spans(&ku, nu), spans(&kv, nv));
    let mut face_of: HashMap<u32, usize> = HashMap::new();
    for (f, _) in &b.cells { *face_of.entry(cage_face(cage, *f)).or_default() += 1; }
    let mut poles = Rows::default();
    for i in 0..nu { for j in 0..nv {
        let (mu, mv) = (0.5 * (su[i].0 + su[i].1), 0.5 * (sv[j].0 + sv[j].1));
        let Some((x, y, s, p)) = pieces.iter().find(|p| mu > p.0 && mu < p.0 + p.2 && mv > p.1 && mv < p.1 + p.2) else { continue };
        let local = |k: &[f64], i: usize, o: f64| blossom(&k[i + 1..=i + deg].iter().map(|t| (t - o) / s).collect::<Vec<_>>());
        let (bu, bv) = (local(&ku, i, *x), local(&kv, j, *y));
        for (a, wu) in bu.iter().enumerate() { for (b, wv) in bv.iter().enumerate() { sum.add(&rows.w, p[a * (deg + 1) + b], wu * wv); } }
        poles.keep(sum.take().into_iter());
    } }
    let face = face_of.into_iter().max_by_key(|(f, n)| (*n, std::cmp::Reverse(*f))).map_or(0, |x| x.0);
    (Patch { degree: deg, ku, kv, nu, nv, first: 0, face }, poles.w)
}

impl Pieces {
    /// The Bernstein points of a piece as they lie on the patch, of the degree of the patch.
    fn turned(&self, l: &Leaf, turn: u8, deg: usize, sum: &mut Sum, rows: &mut Rows) -> Vec<u32> {
        let d = l.degree();
        let points = self.expand(l, sum, rows);
        let get = |i: usize, j: usize| { let (a, b) = match turn { 0 => (i, j), 1 => (j, d - i), 2 => (d - i, d - j), _ => (d - j, i) }; points[a * (d + 1) + b] };
        if d == deg { return (0..=d).flat_map(|i| (0..=d).map(move |j| (i, j))).map(|(i, j)| get(i, j)).collect(); }
        let one = |i: usize| -> Vec<f64> { (0..=d).map(|j| f64::from(i == j)).collect() };
        let up = raise(&(0..=d).map(one).collect::<Vec<_>>(), deg);
        let mut out = vec![];
        for a in &up { for b in &up { for (i, x) in a.iter().enumerate() { for (j, y) in b.iter().enumerate() { sum.add(&rows.w, get(i, j), x * y); } } let r = sum.take(); out.push(rows.keep(r.into_iter())); } }
        out
    }
}

struct Ends { sum: Sum }
impl Ends {
    #[allow(clippy::too_many_arguments)]
    fn borders(&mut self, n: &Net, w: &Weights, line: &[bool], lies: &HashMap<(u32, u8), (u32, u8, usize)>, cage: &Net, blocks: &[Block], skin: &mut Skin) {
        let side_of = |e: u32, f: u32| -> Option<(u32, u8, usize)> { let i = n.around(f as usize).iter().position(|x| *x == e)? as u8; lies.get(&(f, i)).copied() };
        let lines_at = |p: u32| n.edges_at(p as usize).iter().filter(|e| line[**e as usize]).copied().collect::<Vec<_>>();
        // A line goes on over a point if nothing else happens there: the same sides of the same patches, one step on.
        let same = |a: u32, b: u32| { let key = |e: u32| { let mut k: Vec<_> = n.beside[e as usize].iter().filter(|f| **f != NONE).filter_map(|f| side_of(e, *f)).map(|s| (s.0, s.1)).collect(); k.sort_unstable(); k }; key(a) == key(b) && n.hard(a) == n.hard(b) };
        let node = |p: u32| { let l = lines_at(p); l.len() != 2 || !same(l[0], l[1]) };
        let mut ends: HashMap<u32, u32> = HashMap::new();
        let mut rows = Rows::default();
        let limit = n.limit();
        let mut done = vec![false; n.edges.len()];
        let mut end = |m: &mut Self, p: u32| *ends.entry(p).or_insert_with(|| { let (first, r) = m.tip(n, w, &limit, p, lies, blocks, skin); let _ = first; rows.keep(r.into_iter()) });
        let mut out = vec![];
        for e in 0..n.edges.len() as u32 {
            if !line[e as usize] || done[e as usize] { continue; }
            // To the start of the run, then along it.
            let [a, _] = n.edges[e as usize];
            let (mut at, mut from) = (e, a);
            let next = |at: u32, p: u32| if node(p) { None } else { lines_at(p).into_iter().find(|x| *x != at) };
            while let Some(x) = next(at, from) { if x == e { break; } at = x; from = n.other(x, from); }
            let start = from;
            let mut run = vec![(at, from)];
            let mut to = n.other(at, from);
            while let Some(x) = next(at, to) { if x == run[0].0 { break; } at = x; run.push((at, to)); to = n.other(at, to); }
            for r in &run { done[r.0 as usize] = true; }
            let mut sides = [None, None];
            for f in n.beside[run[0].0 as usize] {
                if f == NONE { continue; }
                let Some((patch, side, _)) = side_of(run[0].0, f) else { continue };
                // Whether this face walks the run forward.
                let ahead = (n.beside[run[0].0 as usize][0] == f) == (n.edges[run[0].0 as usize][0] == run[0].1);


                let cells: Vec<usize> = run.iter().filter_map(|(e, _)| n.beside[*e as usize].iter().filter(|f| **f != NONE).find_map(|f| side_of(*e, *f).filter(|s| (s.0, s.1) == (patch, side)))).map(|s| s.2).collect();
                let (lo, hi) = (cells.iter().min().copied().unwrap_or(0) as f64, cells.iter().max().copied().unwrap_or(0) as f64 + 1.0);

                // Sides 0 and 1 are walked towards larger numbers, 2 and 3 towards smaller ones.
                let (p, q) = if (side < 2) == ahead { (lo, hi) } else { (hi, lo) };
                sides[usize::from(!ahead)] = Some(Side { patch, side, from: p, to: q });
            }
            let edge = self.parent(n, cage, &run);
            out.push(Border { ends: [end(self, start), end(self, to)], hard: n.hard(run[0].0), sides, edge });
        }
        skin.ends = rows.w;
        skin.borders = out;
    }
    /// Where a point of the first mesh ends up on the skin, as it is and not as the endless surface has it.
    #[allow(clippy::too_many_arguments)]
    fn tip(&mut self, n: &Net, w: &Weights, limit: &Weights, p: u32, lies: &HashMap<(u32, u8), (u32, u8, usize)>, blocks: &[Block], skin: &Skin) -> (u32, Vec<(u32, f64)>) {
        // A corner of a patch if there is one, as its pole is exactly there.
        for e in n.edges_at(p as usize) { for f in n.beside[*e as usize] { if f == NONE { continue; } let c = n.face(f as usize); if let Some(i) = c.iter().position(|q| *q == p) {
            let Some((patch, side, at)) = lies.get(&(f, i as u8)).copied() else { continue };
            let b = &blocks[patch as usize];
            // The point is where this side begins.
            let (x, y) = match side { 0 => (at, 0), 1 => (b.nx, at), 2 => (at + 1, b.ny), _ => (0, at + 1) };
            let q = &skin.patches[patch as usize];
            if (x == 0 || x == b.nx) && (y == 0 || y == b.ny) { let r = q.first + if x == 0 { 0 } else { (q.nu - 1) * q.nv } + if y == 0 { 0 } else { q.nv - 1 }; return (patch, skin.poles.row(r).collect()); }
        } } }
        for (q, x) in limit.row(p as usize) { self.sum.add(w, q, x); }
        (NONE, self.sum.take())
    }
    /// The edge of the cage that a run lies on.
    fn parent(&self, n: &Net, cage: &Net, run: &[(u32, u32)]) -> Option<(u32, u32)> {
        // Points of the cage keep their numbers, those in the middle of its edges come next.
        let (np, ne) = (cage.points as u32, cage.edges.len() as u32);
        run.iter().flat_map(|(e, _)| n.edges[*e as usize]).find(|p| *p >= np && *p < np + ne).filter(|_| run.iter().any(|(e, _)| n.edges[*e as usize].iter().any(|p| *p < np))).map(|p| { let [a, b] = cage.edges[(p - np) as usize]; (a, b) })
    }
}

/// The face of the cage that a face of the first mesh is cut from.
pub(crate) fn cage_face(cage: &Net, f: u32) -> u32 {
    let f = if cage.quads() { f } else { f / 4 };
    cage.start.partition_point(|s| *s <= f) as u32 - 1
}

impl Skin {
    /// The place on a patch and its two directions there.
    pub fn at(&self, poles: &[Vec3], patch: usize, u: f64, v: f64) -> [Vec3; 6] {
        let p = &self.patches[patch];
        let (iu, bu) = spline(&p.ku, p.degree, u);
        let (iv, bv) = spline(&p.kv, p.degree, v);
        let mut out = [Vec3::ZERO; 6];
        for a in 0..=p.degree { for b in 0..=p.degree {
            let q = poles[p.first + (iu + a) * p.nv + iv + b];
            for (o, (x, y)) in out.iter_mut().zip([(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)]) { *o += q * (bu[x][a] * bv[y][b]); }
        } }
        out
    }
}

/// The first pole that counts at `t`, and how much each counts for the value and its first two derivatives.
pub fn spline(k: &[f64], d: usize, t: f64) -> (usize, [Vec<f64>; 3]) {
    let n = k.len() - d - 1;
    let i = k[d + 1..n].partition_point(|x| *x <= t) + d;
    let low = |to: usize| { let mut b = vec![1.0]; for q in 1..=to { let mut c = vec![0.0; q + 1]; for (j, x) in b.iter().enumerate() { let (lo, hi) = (k[i + 1 + j - q], k[i + 1 + j]); let a = (t - lo) / (hi - lo); c[j] += (1.0 - a) * x; c[j + 1] += a * x; } b = c; } b };
    let lift = |b: Vec<f64>, q: usize| { let mut c = vec![0.0; q + 1]; for (j, x) in b.iter().enumerate() { let (lo, hi) = (k[i + 1 + j - q], k[i + 1 + j]); let a = q as f64 / (hi - lo) * x; c[j] -= a; c[j + 1] += a; } c };
    (i - d, [low(d), lift(low(d - 1), d), if d > 1 { lift(lift(low(d - 2), d - 1), d) } else { vec![0.0; d + 1] }])
}
