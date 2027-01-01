//! How the points, edges and faces of a cage hang together, and one step of Catmull-Clark subdivision as weights on its points.
//! The rules for sharp edges are those of DeRose, Kass and Truong, "Subdivision Surfaces in Character Animation" (1998).
use kern_math::Vec3;
use std::collections::HashMap;

/// No face on that side.
pub const NONE: u32 = u32::MAX;
/// From here on an edge stays sharp for good.
pub const HARD: f64 = 10.0;

/// A mesh whose edges have two faces at most, all of them turned the same way.
#[derive(Clone, Debug, Default)]
pub struct Net {
    pub points: usize,
    /// Where the corners of each face begin, and one more.
    pub start: Vec<u32>,
    pub corners: Vec<u32>,
    /// The edge from each corner to the next.
    pub sides: Vec<u32>,
    pub edges: Vec<[u32; 2]>,
    /// The face that walks the edge forward, and the one that walks it back.
    pub beside: Vec<[u32; 2]>,
    pub sharp: Vec<f64>,
    /// How much closer to each of its ends the middle of an edge goes, beside sharp edges that more or fewer faces than usual lie between.
    pub pull: Vec<[f64; 2]>,
    /// Points that stay where they are, by how long.
    pub pinned: Vec<f64>,
    /// Edges at each point.
    at_start: Vec<u32>,
    at: Vec<u32>,
}

/// What keeps faces from being a mesh.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Flaw {
    /// Fewer than three corners.
    Few { face: usize },
    /// A corner that is no point.
    Lost { face: usize, point: u32 },
    /// The same point twice.
    Twice { face: usize, point: u32 },
    /// More than two faces at the edge.
    Many { face: usize, a: u32, b: u32 },
    /// Two faces that look to different sides.
    Turned { face: usize, other: usize, a: u32, b: u32 },
}

/// New points as weighted sums of old ones.
#[derive(Clone, Debug, Default)]
pub struct Weights { pub start: Vec<u32>, pub of: Vec<u32>, pub w: Vec<f64> }

impl Weights {
    /// The rows of another one behind these.
    pub fn append(&mut self, o: Self) { let k = self.of.len() as u32; self.start.extend(o.start.iter().skip(1).map(|s| s + k)); self.of.extend(o.of); self.w.extend(o.w); }
    fn with(rows: usize, n: usize) -> Self { let mut s = Self { start: Vec::with_capacity(rows + 1), of: Vec::with_capacity(n), w: Vec::with_capacity(n) }; s.start.push(0); s }
    fn put(&mut self, i: u32, w: f64) { self.of.push(i); self.w.push(w); }
    fn done(&mut self) { self.start.push(self.of.len() as u32); }
    pub fn len(&self) -> usize { self.start.len().saturating_sub(1) }
    pub fn is_empty(&self) -> bool { self.len() == 0 }
    pub fn row(&self, i: usize) -> impl Iterator<Item = (u32, f64)> + '_ { (self.start[i] as usize..self.start[i + 1] as usize).map(|k| (self.of[k], self.w[k])) }
    pub fn apply(&self, p: &[Vec3]) -> Vec<Vec3> {
        let mut out = vec![Vec3::ZERO; self.len()];
        self.apply_to(p, &mut out);
        out
    }
    pub fn apply_to(&self, p: &[Vec3], out: &mut [Vec3]) {
        for (i, o) in out.iter_mut().enumerate() {
            let (a, b) = (self.start[i] as usize, self.start[i + 1] as usize);
            let mut s = Vec3::ZERO;
            for (k, w) in self.of[a..b].iter().zip(&self.w[a..b]) { s += p[*k as usize] * *w; }
            *o = s;
        }
    }
    /// The same for points with any number of coordinates, `n` for each.
    pub fn apply_wide(&self, p: &[f64], n: usize) -> Vec<f64> {
        let mut out = vec![0.0; self.len() * n];
        for (i, o) in out.chunks_exact_mut(n.max(1)).enumerate() { for (k, w) in self.row(i) { for (o, x) in o.iter_mut().zip(&p[k as usize * n..]) { *o += w * x; } } }
        out
    }
    /// What this makes out of what `first` made.
    pub fn after(&self, first: &Self, points: usize) -> Self {
        let mut out = Self::with(self.len(), self.of.len() * 4);
        let (mut sum, mut seen, mut list) = (vec![0.0; points], vec![false; points], vec![]);
        for i in 0..self.len() {
            for (k, w) in self.row(i) { for (j, v) in first.row(k as usize) { if !std::mem::replace(&mut seen[j as usize], true) { list.push(j); } sum[j as usize] += w * v; } }
            list.sort_unstable();
            for j in list.drain(..) { out.put(j, std::mem::take(&mut sum[j as usize])); seen[j as usize] = false; }
            out.done();
        }
        out
    }
}

/// How a point moves when the mesh is made finer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rule { Soft, Crease, Corner }

impl Net {
    /// `sharp` names edges by their ends, `pinned` points. Edges with one face are sharp for good, and so are points with one face.
    pub fn new(points: usize, faces: &[Vec<u32>], sharp: &[(u32, u32, f64)], pinned: &[(u32, f64)]) -> Result<Self, Flaw> {
        let mut n = Self { points, start: vec![0], ..Self::default() };
        let mut ids: HashMap<(u32, u32), u32> = HashMap::with_capacity(faces.len() * 2);
        for (f, c) in faces.iter().enumerate() {
            if c.len() < 3 { return Err(Flaw::Few { face: f }); }
            for (i, p) in c.iter().enumerate() {
                if *p as usize >= points { return Err(Flaw::Lost { face: f, point: *p }); }
                if c[..i].contains(p) { return Err(Flaw::Twice { face: f, point: *p }); }
                let q = c[(i + 1) % c.len()];
                if q == *p { return Err(Flaw::Twice { face: f, point: *p }); }
                let e = *ids.entry((*p.min(&q), *p.max(&q))).or_insert_with(|| { n.edges.push([*p, q]); n.beside.push([NONE; 2]); n.edges.len() as u32 - 1 });
                let way = usize::from(n.edges[e as usize][0] != *p);
                let had = n.beside[e as usize];
                if had[way] != NONE { return Err(if had[1 - way] == NONE { Flaw::Turned { face: f, other: had[way] as usize, a: *p, b: q } } else { Flaw::Many { face: f, a: *p, b: q } }); }
                n.beside[e as usize][way] = f as u32;
                n.sides.push(e);
            }
            n.corners.extend(c);
            n.start.push(n.corners.len() as u32);
        }
        n.sharp = n.beside.iter().map(|b| if b[1] == NONE { f64::INFINITY } else { 0.0 }).collect();
        for (a, b, s) in sharp { if let Some(e) = ids.get(&(*a.min(b), *a.max(b))) && n.beside[*e as usize][1] != NONE { n.sharp[*e as usize] = if *s >= HARD { f64::INFINITY } else { s.max(0.0) }; } }
        n.pinned = vec![0.0; points];
        n.pull = vec![[0.0; 2]; n.edges.len()];
        n.index();
        let mut near = vec![0u8; points];
        for p in &n.corners { near[*p as usize] = near[*p as usize].saturating_add(1); }
        for p in 0..points { if near[p] == 1 { n.pinned[p] = f64::INFINITY; } }
        for (p, s) in pinned { if let Some(x) = n.pinned.get_mut(*p as usize) && *x < *s { *x = if *s >= HARD { f64::INFINITY } else { *s }; } }
        Ok(n)
    }
    fn index(&mut self) {
        let mut c = vec![0u32; self.points + 1];
        for e in &self.edges { for p in e { c[*p as usize + 1] += 1; } }
        for i in 0..self.points { c[i + 1] += c[i]; }
        self.at_start.clone_from(&c);
        self.at = vec![0; self.edges.len() * 2];
        for (i, e) in self.edges.iter().enumerate() { for p in e { let k = &mut c[*p as usize]; self.at[*k as usize] = i as u32; *k += 1; } }
    }
    pub fn faces(&self) -> usize { self.start.len() - 1 }
    pub fn span(&self, f: usize) -> std::ops::Range<usize> { self.start[f] as usize..self.start[f + 1] as usize }
    pub fn face(&self, f: usize) -> &[u32] { &self.corners[self.span(f)] }
    pub fn around(&self, f: usize) -> &[u32] { &self.sides[self.span(f)] }
    pub fn edges_at(&self, p: usize) -> &[u32] { &self.at[self.at_start[p] as usize..self.at_start[p + 1] as usize] }
    pub fn other(&self, e: u32, p: u32) -> u32 { let [a, b] = self.edges[e as usize]; if a == p { b } else { a } }
    pub fn edge(&self, a: u32, b: u32) -> Option<u32> { self.edges_at(a as usize).iter().copied().find(|e| self.other(*e, a) == b) }
    pub fn closed(&self) -> bool { self.beside.iter().all(|b| b[1] != NONE) }
    pub fn quads(&self) -> bool { self.start.windows(2).all(|w| w[1] - w[0] == 4) }

    /// The rule at a point once the edges have lost `less` of their sharpness.
    pub fn rule(&self, p: usize, less: f64) -> Rule {
        if self.pinned[p] > less { return Rule::Corner; }
        match self.edges_at(p).iter().filter(|e| self.sharp[**e as usize] > less).count() { 0 | 1 => Rule::Soft, 2 => Rule::Crease, _ => Rule::Corner }
    }
    fn weigh(&self, p: usize, rule: Rule, less: f64, k: f64, w: &mut Weights) {
        let me = p as u32;
        match rule {
            Rule::Corner => w.put(me, k),
            Rule::Crease => {
                w.put(me, 0.75 * k);
                for e in self.edges_at(p).iter().filter(|e| self.sharp[**e as usize] > less).take(2) { w.put(self.other(*e, me), 0.125 * k); }
            }
            Rule::Soft => {
                let es = self.edges_at(p);
                let n = es.len() as f64;
                if es.is_empty() { w.put(me, k); return; }
                w.put(me, k * (n - 2.0) / n);
                for e in es { w.put(self.other(*e, me), k / (n * n)); }
                for e in es { let b = self.beside[*e as usize]; let f = if self.edges[*e as usize][0] == me { b[0] } else { b[1] }; if f != NONE { let c = self.face(f as usize); for q in c { w.put(*q, k / (n * n * c.len() as f64)); } } }
            }
        }
    }
    /// Every face with n corners becomes n faces with four. First come the points of the old points, then those of the edges, then those of the faces.
    pub fn finer(&self) -> (Self, Weights) {
        let (np, ne, nf) = (self.points, self.edges.len(), self.faces());
        let mut w = Weights::with(np + ne + nf, self.corners.len() * 9);
        for p in 0..np {
            let (now, then) = (self.rule(p, 0.0), self.rule(p, 1.0));
            if now == then { self.weigh(p, now, if now == Rule::Crease { 0.0 } else { 1.0 }, 1.0, &mut w); }
            else {
                // Sharpness that ends within this step counts by how much of it is left.
                let mut part = vec![];
                if self.pinned[p] > 0.0 && self.pinned[p] <= 1.0 { part.push(self.pinned[p]); }
                part.extend(self.edges_at(p).iter().map(|e| self.sharp[*e as usize]).filter(|s| *s > 0.0 && *s <= 1.0));
                let k = (part.iter().sum::<f64>() / part.len().max(1) as f64).min(1.0);
                self.weigh(p, now, 0.0, k, &mut w);
                self.weigh(p, then, 1.0, 1.0 - k, &mut w);
            }
            w.done();
        }
        for (e, [a, b]) in self.edges.iter().enumerate() {
            let s = self.sharp[e].min(1.0);
            let k = 0.25 + 0.25 * s;
            let p = 0.75 * (1.0 - s) * (self.pull[e][0] - self.pull[e][1]);
            w.put(*a, k + p);
            w.put(*b, k - p);
            if s < 1.0 { for f in self.beside[e] { let c = self.face(f as usize); for q in c { w.put(*q, 0.25 * (1.0 - s) / c.len() as f64); } } }
            w.done();
        }
        for f in 0..nf { let c = self.face(f); for q in c { w.put(*q, 1.0 / c.len() as f64); } w.done(); }

        let less = |s: f64| (s - 1.0).max(0.0);
        let mut n = Self { points: np + ne + nf, start: Vec::with_capacity(self.corners.len() + 1), corners: Vec::with_capacity(self.corners.len() * 4), sides: Vec::with_capacity(self.corners.len() * 4), edges: Vec::with_capacity(ne * 2 + self.corners.len()), beside: vec![[NONE; 2]; ne * 2 + self.corners.len()], sharp: Vec::with_capacity(ne * 2 + self.corners.len()), pull: Vec::with_capacity(ne * 2 + self.corners.len()), pinned: self.pinned.iter().map(|s| less(*s)).collect(), at_start: vec![], at: vec![] };
        n.pinned.resize(n.points, 0.0);
        // Two halves of each edge, from its ends to its middle, then a spoke from the middle of each side to the middle of the face.
        for (e, [a, b]) in self.edges.iter().enumerate() { for (i, p) in [a, b].into_iter().enumerate() { n.edges.push([*p, (np + e) as u32]); n.sharp.push(less(self.sharp[e])); n.pull.push([self.pull[e][i], 0.0]); } }
        for f in 0..nf { for k in self.span(f) { n.edges.push([np as u32 + self.sides[k], (np + ne + f) as u32]); n.sharp.push(0.0); n.pull.push([0.0; 2]); } }
        n.start.push(0);
        for f in 0..nf {
            let s = self.span(f);
            for k in s.clone() {
                let before = if k == s.start { s.end - 1 } else { k - 1 };
                let (p, e, d) = (self.corners[k], self.sides[k], self.sides[before]);
                let me = n.faces() as u32;
                n.corners.extend([p, np as u32 + e, (np + ne + f) as u32, np as u32 + d]);
                let half = |e: u32| 2 * e + u32::from(self.edges[e as usize][0] != p);
                let sides = [half(e), (2 * ne + k) as u32, (2 * ne + before) as u32, half(d)];
                for (i, s) in sides.into_iter().enumerate() { n.sides.push(s); n.beside[s as usize][usize::from(i >= 2)] = me; }
                n.start.push(n.corners.len() as u32);
            }
        }
        n.index();
        (n, w)
    }
    /// Where the points end up when the mesh is made finer without end. Edges that are still sharp count as hard.
    pub fn limit(&self) -> Weights {
        let mut w = Weights::with(self.points, self.corners.len() * 3);
        for p in 0..self.points {
            let me = p as u32;
            let es = self.edges_at(p);
            match self.rule(p, 0.0) {
                Rule::Soft if !es.is_empty() => {
                    // Faces with other than four corners are only there before the first step.
                    let n = es.len() as f64;
                    let k = 1.0 / (n * (n + 5.0));
                    w.put(me, n * n * k);
                    for e in es { w.put(self.other(*e, me), 4.0 * k); }
                    for e in es { let b = self.beside[*e as usize]; let f = if self.edges[*e as usize][0] == me { b[0] } else { b[1] }; if f != NONE { let c = self.face(f as usize); if let Some(i) = c.iter().position(|q| *q == me) { w.put(c[(i + 2) % c.len()], k); } } }
                }
                Rule::Crease => { w.put(me, 2.0 / 3.0); for e in es.iter().filter(|e| self.sharp[**e as usize] > 0.0).take(2) { w.put(self.other(*e, me), 1.0 / 6.0); } }
                _ => w.put(me, 1.0),
            }
            w.done();
        }
        w
    }
}
