//! The cage that a person shapes, and everything that can be done to it.
//!
//! Points, edges and faces are named by number. After each step the cage is a mesh again, or the step is refused and nothing changed.
use crate::net::{Flaw, NONE, Net};
use kern_math::{Transform, Vec3};
use std::collections::{BTreeMap, BTreeSet, HashMap};

pub type Edge = (u32, u32);
/// The edge with the smaller number first.
pub fn edge(a: u32, b: u32) -> Edge { (a.min(b), a.max(b)) }

/// The soft shape is the same on both sides of a plane, and what is done on one side is done on the other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mirror { pub at: Vec3, pub normal: Vec3 }

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cage {
    pub points: Vec<Vec3>,
    /// Counted around so that they look outward.
    pub faces: Vec<Vec<u32>>,
    /// From 0, soft, to 1, hard. Edges that aren't in here are soft.
    pub sharp: BTreeMap<Edge, f64>,
    pub mirror: Option<Mirror>,
}

/// Why something can't be done, and what would work.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Trouble { pub why: String, pub hint: String }
pub type Done<T> = Result<T, Trouble>;
fn no<T>(why: impl Into<String>, hint: impl Into<String>) -> Done<T> { Err(Trouble { why: why.into(), hint: hint.into() }) }

/// How long an edge stays sharp while the mesh is made finer. Three and a half steps leave a round of about a twentieth of a face.
pub fn steps(sharp: f64) -> f64 { if sharp >= 0.999 { f64::INFINITY } else { 3.5 * sharp.max(0.0) } }

/// What to do with a selection.
#[derive(Clone, Debug, PartialEq)]
pub enum Way { /// Out of the faces, along the way they look on average.
    Out(f64), By(Vec3) }

impl Cage {
    pub fn new(points: Vec<Vec3>, faces: Vec<Vec<u32>>) -> Self { Self { points, faces, ..Self::default() } }

    pub fn net(&self) -> Done<Net> {
        let s: Vec<(u32, u32, f64)> = self.sharp.iter().map(|((a, b), s)| (*a, *b, steps(*s))).collect();
        Net::new(self.points.len(), &self.faces, &s, &[]).map_err(|f| self.told(f))
    }
    fn told(&self, f: Flaw) -> Trouble {
        let list = |f: usize| self.faces.get(f).map_or(String::new(), |c| format!("face {f} {c:?}"));
        let t = |why: String, hint: &str| Trouble { why, hint: hint.into() };
        match f {
            Flaw::Few { face } => t(format!("{} has fewer than three corners", list(face)), "give it at least three points"),
            Flaw::Lost { face, point } => t(format!("{} uses point {point}, which is not there", list(face)), &format!("points are counted from 0 to {}", self.points.len().saturating_sub(1))),
            Flaw::Twice { face, point } => t(format!("{} has point {point} twice", list(face)), "each corner of a face has to be another point"),
            Flaw::Many { face, a, b } => t(format!("{} is the third one at the edge between the points {a} and {b}", list(face)), "at most two faces can meet in an edge"),
            Flaw::Turned { face, other, a, b } => t(format!("{} and {} look to different sides: both go from point {a} to point {b}", list(face), list(other)), "write the points of one of them in the other order"),
        }
    }
    /// Every point is used and is only touched by faces that hang together there.
    pub fn check(&self) -> Done<Net> {
        if let Some(i) = self.points.iter().position(|p| !p.is_finite()) { return no(format!("point {i} is not a number"), "give it three numbers"); }
        if self.faces.is_empty() { return no("the form has no face", "begin with a box, a ball or a sheet"); }
        let n = self.net()?;
        let mut sets: HashMap<Vec<u32>, usize> = HashMap::new();
        for (i, f) in self.faces.iter().enumerate() { let mut k = f.clone(); k.sort_unstable(); if let Some(j) = sets.insert(k, i) { return no(format!("the faces {j} and {i} have the same corners, so nothing is left between them"), "delete one of them, or choose something else"); } }
        let mut used = vec![0usize; self.points.len()];
        for p in &n.corners { used[*p as usize] += 1; }
        let mut seen = vec![false; self.points.len()];
        for f in 0..n.faces() { for (i, p) in n.face(f).iter().enumerate() {
            if std::mem::replace(&mut seen[*p as usize], true) { continue; }
            // Walk around from here, both ways.
            let mut count = 1;
            let start = (f, i);
            let mut at = start;
            let mut round = false;
            while let Some(x) = n.turn(at) { if x == start { round = true; break; } at = x; count += 1; }
            if !round { let mut at = start; loop { let e = n.around(at.0)[at.1] as usize; let b = n.beside[e]; let g = if b[0] == at.0 as u32 { b[1] } else { b[0] }; if g == NONE { break; } let s = n.around(g as usize); let Some(j) = s.iter().position(|x| *x as usize == e) else { break }; at = (g as usize, (j + 1) % s.len()); count += 1; } }
            if count != used[*p as usize] { return no(format!("the form only touches itself in point {p}"), "join the parts with a face, or move them apart"); }
        } }
        Ok(n)
    }

    pub fn center(&self, f: usize) -> Vec3 { let c = &self.faces[f]; c.iter().fold(Vec3::ZERO, |s, p| s + self.points[*p as usize]) / c.len() as f64 }
    /// Twice the area of a face, square to it.
    pub fn look(&self, f: usize) -> Vec3 { let c = &self.faces[f]; let o = self.points[c[0] as usize]; (1..c.len() - 1).fold(Vec3::ZERO, |s, i| s + (self.points[c[i] as usize] - o).cross(self.points[c[i + 1] as usize] - o)) }
    pub fn edges(&self) -> Vec<Edge> { let mut s: Vec<Edge> = self.faces.iter().flat_map(|c| (0..c.len()).map(|i| edge(c[i], c[(i + 1) % c.len()]))).collect(); s.sort_unstable(); s.dedup(); s }
    fn size(&self) -> f64 { let b = kern_math::Aabb3::from_points(self.points.iter().copied()); if self.points.is_empty() { 0.0 } else { b.size().norm() } }
    pub fn corners_of(&self, faces: &[usize]) -> BTreeSet<u32> { faces.iter().filter_map(|f| self.faces.get(*f)).flatten().copied().collect() }
    fn has(&self, faces: &[usize]) -> Done<Vec<usize>> {
        let mut f = faces.to_vec();
        f.sort_unstable();
        f.dedup();
        if f.is_empty() { return no("no face is chosen", "choose one or more faces first"); }
        if let Some(x) = f.iter().find(|f| **f >= self.faces.len()) { return no(format!("there is no face {x}"), format!("faces are counted from 0 to {}", self.faces.len() - 1)); }
        Ok(f)
    }
    fn has_edges(&self, edges: &[Edge]) -> Done<BTreeSet<Edge>> {
        let all: BTreeSet<Edge> = self.edges().into_iter().collect();
        let e: BTreeSet<Edge> = edges.iter().map(|e| edge(e.0, e.1)).collect();
        if e.is_empty() { return no("no edge is chosen", "choose one or more edges first"); }
        if let Some(x) = e.iter().find(|e| !all.contains(*e)) { return no(format!("no edge runs between the points {} and {}", x.0, x.1), "choose the two ends of an edge"); }
        Ok(e)
    }
    /// Does `f` on a copy and keeps it if a good cage comes out.
    fn try_it<T>(&mut self, f: impl FnOnce(&mut Self) -> Done<T>) -> Done<T> {
        let mut c = self.clone();
        let r = f(&mut c)?;
        c.check()?;
        if self.across().is_some() && c.across().is_none() { return no("both sides would no longer be alike", "do it somewhere else, or switch the symmetry off first"); }
        *self = c;
        Ok(r)
    }
    /// Drops points that no face uses, and sharpness of edges that are gone. Gives the new numbers.
    pub(crate) fn tidy(&mut self) -> Vec<u32> {
        let mut new = vec![NONE; self.points.len()];
        for p in self.faces.iter().flatten() { new[*p as usize] = 0; }
        let mut k = 0;
        for n in &mut new { if *n == 0 { *n = k; k += 1; } }
        let mut i = 0;
        self.points.retain(|_| { i += 1; new[i - 1] != NONE });
        for p in self.faces.iter_mut().flatten() { *p = new[*p as usize]; }
        let all: BTreeSet<Edge> = self.edges().into_iter().collect();
        self.sharp = std::mem::take(&mut self.sharp).into_iter().filter(|(e, s)| *s > 0.0 && new[e.0 as usize] != NONE && new[e.1 as usize] != NONE).map(|(e, s)| (edge(new[e.0 as usize], new[e.1 as usize]), s)).filter(|(e, _)| all.contains(e)).collect();
        new
    }

    // ---- The same on both sides.

    /// For each point the one across, itself if it lies in the plane.
    pub fn across(&self) -> Option<Vec<u32>> { let m = self.mirror?; self.partners(m) }
    fn partners(&self, m: Mirror) -> Option<Vec<u32>> {
        let tol = 1e-6 * self.size().max(1e-9);
        let key = |p: Vec3| { let k = |x: f64| (x / (4.0 * tol)).round() as i64; (k(p.x), k(p.y), k(p.z)) };
        let mut at: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
        for (i, p) in self.points.iter().enumerate() { at.entry(key(*p)).or_default().push(i as u32); }
        let mut all: Vec<Vec<u32>> = self.points.iter().map(|p| {
            let q = m.of(*p);
            let k = key(q);
            (-1..=1).flat_map(|x| (-1..=1).flat_map(move |y| (-1..=1).map(move |z| (k.0 + x, k.1 + y, k.2 + z)))).filter_map(|k| at.get(&k)).flatten().copied().filter(|i| self.points[*i as usize].dist(q) <= tol).collect()
        }).collect();
        // Where points lie on each other their neighbours tell them apart.
        if all.iter().any(|a| a.len() > 1) {
            let mut near: Vec<Vec<u32>> = vec![vec![]; all.len()];
            for (a, b) in self.edges() { near[a as usize].push(b); near[b as usize].push(a); }
            let mut todo: Vec<u32> = (0..all.len() as u32).filter(|p| all[*p as usize].len() == 1).collect();
            loop {
                while let Some(p) = todo.pop() {
                    let q = all[p as usize][0];
                    // They belong to each other, and to nobody else.
                    if all[q as usize].len() > 1 { all[q as usize] = vec![p]; todo.push(q); }
                    for i in 0..all.len() as u32 { let l = &mut all[i as usize]; if l.len() > 1 { l.retain(|x| *x != q && *x != p); if l.len() == 1 { todo.push(i); } } }
                    for n in &near[p as usize] { let l = &mut all[*n as usize]; if l.len() > 1 { let k: Vec<u32> = l.iter().copied().filter(|x| near[q as usize].contains(x)).collect(); if !k.is_empty() && k.len() < l.len() { *l = k; if l.len() == 1 { todo.push(*n); } } } }
                }
                let Some(p) = (0..all.len()).find(|p| all[*p].len() > 1) else { break };
                let q = all[p].iter().copied().find(|q| *q == p as u32).unwrap_or(all[p][0]);
                all[p] = vec![q];
                todo.push(p as u32);
            }
        }
        let one: Vec<u32> = all.into_iter().map(|a| a.first().copied()).collect::<Option<_>>()?;
        one.iter().enumerate().all(|(i, j)| one[*j as usize] == i as u32).then_some(one)
    }
    fn face_across(&self, a: &[u32], f: usize) -> Option<usize> {
        let want: BTreeSet<u32> = self.faces[f].iter().map(|p| a[*p as usize]).collect();
        (0..self.faces.len()).find(|g| self.faces[*g].len() == want.len() && self.faces[*g].iter().all(|p| want.contains(p)))
    }
    /// The faces chosen and those across.
    pub fn both(&self, faces: &[usize]) -> Vec<usize> { let mut out = faces.to_vec(); if let Some(a) = self.across() { out.extend(faces.iter().filter(|f| **f < self.faces.len()).filter_map(|f| self.face_across(&a, *f))); } out.sort_unstable(); out.dedup(); out }
    pub fn both_edges(&self, edges: &[Edge]) -> Vec<Edge> { let mut out: Vec<Edge> = edges.iter().map(|e| edge(e.0, e.1)).collect(); if let Some(a) = self.across() { out.extend(edges.iter().filter(|e| (e.0.max(e.1) as usize) < a.len()).map(|e| edge(a[e.0 as usize], a[e.1 as usize]))); } out.sort_unstable(); out.dedup(); out }
    pub fn both_points(&self, points: &[u32]) -> Vec<u32> { let mut out = points.to_vec(); if let Some(a) = self.across() { out.extend(points.iter().filter_map(|p| a.get(*p as usize))); } out.sort_unstable(); out.dedup(); out }

    /// Makes both sides of a plane alike. What lies on the side `normal` looks to stays, the other side becomes its mirror image.
    pub fn symmetric(&mut self, at: Vec3, normal: Vec3) -> Done<()> {
        let Some(normal) = normal.normalized() else { return no("the plane has no direction", "choose X, Y or Z") };
        let m = Mirror { at, normal };
        if let Some(a) = self.partners(m) && (0..self.faces.len()).all(|f| self.face_across(&a, f).is_some()) { self.mirror = Some(m); self.even(); return Ok(()); }
        self.try_it(|c| {
            let tol = 1e-6 * c.size();
            let far: Vec<f64> = c.points.iter().map(|p| { let d = (*p - at).dot(normal); if d.abs() <= tol { 0.0 } else { d } }).collect();
            if !far.iter().any(|d| *d > 0.0) { return no("nothing lies on the side that is kept", "choose the other side, or move the form"); }
            let mut cut: HashMap<Edge, u32> = HashMap::new();
            let mut faces = vec![];
            for f in std::mem::take(&mut c.faces) {
                let mut keep = vec![];
                for i in 0..f.len() {
                    let (a, b) = (f[i], f[(i + 1) % f.len()]);
                    let (x, y) = (far[a as usize], far[b as usize]);
                    if x >= 0.0 { keep.push(a); }
                    if x * y < 0.0 {
                        let k = *cut.entry(edge(a, b)).or_insert_with(|| { c.points.push(c.points[a as usize].lerp(c.points[b as usize], x / (x - y))); c.points.len() as u32 - 1 });
                        if let Some(s) = c.sharp.get(&edge(a, b)).copied() { for p in [a, b] { c.sharp.insert(edge(p, k), s); } }
                        keep.push(k);
                    }
                }
                if f.iter().any(|p| far[*p as usize] > 0.0) && keep.len() > 2 { faces.push(keep); }
            }
            let n = c.points.len();
            let flat = |p: Vec3| (p - at).dot(normal).abs() <= tol;
            for p in &mut c.points { if flat(*p) { *p -= normal * (*p - at).dot(normal); } }
            let other: Vec<u32> = (0..n).map(|i| if flat(c.points[i]) { i as u32 } else { c.points.push(m.of(c.points[i])); c.points.len() as u32 - 1 }).collect();
            let back: Vec<Vec<u32>> = faces.iter().filter(|f| f.iter().any(|p| other[*p as usize] != *p)).map(|f| f.iter().rev().map(|p| other[*p as usize]).collect()).collect();
            let s: Vec<(Edge, f64)> = c.sharp.iter().map(|(e, s)| (edge(other[e.0 as usize], other[e.1 as usize]), *s)).collect();
            c.sharp.extend(s);
            c.faces = faces.into_iter().chain(back).collect();
            c.mirror = Some(m);
            c.tidy();
            Ok(())
        })
    }
    /// Takes out what rounding has made uneven.
    fn even(&mut self) { if let Some(a) = self.across() { self.even_by(&a); } }
    fn even_by(&mut self, a: &[u32]) {
        let Some(m) = self.mirror else { return };
        for i in 0..self.points.len() { let j = a[i] as usize; if j == i { let d = (self.points[i] - m.at).dot(m.normal); self.points[i] -= m.normal * d; } else if i < j { let p = (self.points[i] + m.of(self.points[j])) * 0.5; self.points[i] = p; self.points[j] = m.of(p); } }
        let s: Vec<(Edge, f64)> = self.sharp.iter().map(|(e, s)| (edge(a[e.0 as usize], a[e.1 as usize]), *s)).collect();
        for (e, s) in s { let x = self.sharp.entry(e).or_insert(s); *x = x.max(s); }
    }

    // ---- Moving.

    /// Moves points. Those within `reach` of them follow, less the farther they are away.
    pub fn shift(&mut self, points: &[u32], reach: f64, to: &dyn Fn(Vec3) -> Vec3) -> Done<()> {
        if points.is_empty() { return no("nothing is chosen", "choose points, edges or faces first"); }
        if let Some(p) = points.iter().find(|p| **p as usize >= self.points.len()) { return no(format!("there is no point {p}"), format!("points are counted from 0 to {}", self.points.len() - 1)); }
        let mut c = self.clone();
        let across = self.across();
        let chosen: BTreeSet<u32> = points.iter().copied().collect();
        // With a mirror each side listens to what is chosen on it; what is chosen on both follows what is meant for the side that the plane looks to.
        let side = |p: u32| self.mirror.map_or(0.0, |m| { let d = (self.points[p as usize] - m.at).dot(m.normal); match &across { Some(a) if d.abs() <= 1e-9 && a[p as usize] != p => if p < a[p as usize] { 1e-6 } else { -1e-6 }, _ => d } });
        let lead = { let s: Vec<f64> = points.iter().map(|p| side(*p)).filter(|s| s.abs() > 1e-9).collect(); if !s.is_empty() && s.iter().all(|s| *s < 0.0) { -1.0 } else { 1.0 } };
        let own: Vec<u32> = match &across { None => chosen.iter().copied().collect(), Some(a) => chosen.iter().copied().filter(|p| side(*p) * lead >= -1e-9 || !chosen.contains(&a[*p as usize])).collect() };
        // Points that lie on each other are still not the same: only those chosen go all the way.
        let set: BTreeSet<u32> = own.iter().copied().collect();
        let part = |i: u32, p: Vec3| if set.contains(&i) { 1.0 } else if reach > 0.0 { let d = own.iter().map(|q| self.points[*q as usize].dist(p)).fold(f64::MAX, f64::min) / reach; if d < 1.0 { let x = 1.0 - d * d; x * x } else { 0.0 } } else { 0.0 };
        for (i, p) in self.points.iter().enumerate() {
            let w = part(i as u32, *p);
            let mine = if w > 0.0 { (to(*p) - *p) * w } else { Vec3::ZERO };
            let Some((a, m)) = across.as_ref().zip(self.mirror) else { c.points[i] = *p + mine; continue };
            // What the other side does, seen in the mirror.
            let q = self.points[a[i] as usize];
            let v = part(a[i], q);
            let theirs = if v > 0.0 { m.turn((to(q) - q) * v) } else { Vec3::ZERO };
            c.points[i] = *p + if a[i] as usize == i { let d = if w > 0.0 { mine } else { theirs }; d - m.normal * d.dot(m.normal) } else if side(i as u32) * lead >= 0.0 { if w >= v { mine } else { theirs } } else if v >= w { theirs } else { mine };
        }
        if let Some(a) = &across { c.even_by(a); }
        if c.points.iter().any(|p| !p.is_finite()) { return no("a point would end up nowhere", "use a smaller number"); }
        *self = c;
        Ok(())
    }
    pub fn slide(&mut self, points: &[u32], by: Vec3) -> Done<()> { self.shift(points, 0.0, &|p| p + by) }
    pub fn turn(&mut self, points: &[u32], at: Vec3, axis: Vec3, degrees: f64) -> Done<()> { let Some(t) = Transform::rotation(at, axis, degrees.to_radians()) else { return no("the axis has no direction", "choose X, Y or Z") }; self.shift(points, 0.0, &|p| t.point(p)) }
    pub fn stretch(&mut self, points: &[u32], at: Vec3, k: Vec3) -> Done<()> { self.shift(points, 0.0, &|p| { let d = p - at; at + Vec3::new(d.x * k.x, d.y * k.y, d.z * k.z) }) }
    /// The middle of some points.
    pub fn middle(&self, points: &[u32]) -> Vec3 { points.iter().filter_map(|p| self.points.get(*p as usize)).fold(Vec3::ZERO, |s, p| s + *p) / (points.len().max(1)) as f64 }
    /// Pulls points toward the middle of their neighbours: `k` from 0 to 1.
    pub fn relax(&mut self, points: &[u32], k: f64) -> Done<()> {
        let n = self.net()?;
        let new: HashMap<u32, Vec3> = self.both_points(points).into_iter().filter(|p| (*p as usize) < self.points.len()).map(|p| {
            let e = n.edges_at(p as usize);
            let open: Vec<u32> = e.iter().copied().filter(|e| n.beside[*e as usize][1] == NONE || self.sharp.get(&edge(p, n.other(*e, p))).is_some_and(|s| *s >= 0.999)).collect();
            // Along the rim, or along a hard edge, it only moves along that.
            let e = if open.len() == 2 { &open[..] } else if open.len() > 2 { &[] } else { e };
            let m = e.iter().fold(Vec3::ZERO, |s, e| s + self.points[n.other(*e, p) as usize]) / e.len().max(1) as f64;
            (p, if e.is_empty() { self.points[p as usize] } else { self.points[p as usize].lerp(m, k) })
        }).collect();
        for (p, q) in new { self.points[p as usize] = q; }
        self.even();
        Ok(())
    }
    /// Brings points into one plane, the one that fits them best or one that is given.
    pub fn flatten(&mut self, points: &[u32], normal: Option<Vec3>) -> Done<()> {
        if points.len() < 3 && normal.is_none() { return no("three points at least make a plane", "choose more points, or a face"); }
        let o = self.middle(points);
        let n = match normal { Some(n) => n.normalized(), None => fit_plane(&points.iter().filter_map(|p| self.points.get(*p as usize)).map(|p| *p - o).collect::<Vec<_>>()) };
        let Some(n) = n else { return no("the plane has no direction", "choose X, Y or Z") };
        self.shift(points, 0.0, &|p| p - n * (p - o).dot(n))
    }

    // ---- New faces.

    /// Which corners of the chosen faces stay together: for each corner of each the number of its group, and for each group its point and whether it reaches the border of the choice.
    fn groups(&self, n: &Net, inside: &[bool], faces: &[usize]) -> (HashMap<(usize, usize), usize>, Vec<(u32, bool)>) {
        let mut of: HashMap<(usize, usize), usize> = HashMap::new();
        let mut out = vec![];
        for f in faces { for i in 0..self.faces[*f].len() {
            if of.contains_key(&(*f, i)) { continue; }
            let id = out.len();
            let mut rim = false;
            let mut todo = vec![(*f, i)];
            of.insert((*f, i), id);
            while let Some((g, i)) = todo.pop() {
                let s = n.around(g);
                let k = s.len();
                for (e, first) in [(s[i], true), (s[(i + k - 1) % k], false)] {
                    let b = n.beside[e as usize];
                    let h = if b[0] == g as u32 { b[1] } else { b[0] };
                    if h == NONE || !inside[h as usize] { rim = true; continue; }
                    let t = n.around(h as usize);
                    let Some(j) = t.iter().position(|x| *x == e) else { continue };
                    let j = if first { (j + 1) % t.len() } else { j };
                    if let std::collections::hash_map::Entry::Vacant(v) = of.entry((h as usize, j)) { v.insert(id); todo.push((h as usize, j)); }
                }
            }
            out.push((self.faces[*f][i], rim));
        } }
        (of, out)
    }
    /// Lifts faces off: their border is doubled, and walls join it to what stays. Gives the points that belong to the lifted faces.
    fn lift(&mut self, faces: &[usize]) -> Done<Vec<u32>> {
        let n = self.net()?;
        let mut inside = vec![false; self.faces.len()];
        for f in faces { inside[*f] = true; }
        let (of, groups) = self.groups(&n, &inside, faces);
        // An open surface that is lifted as a whole leaves its back behind, so that it becomes closed.
        let whole = faces.len() == self.faces.len() && !n.closed();
        let new: Vec<u32> = groups.iter().map(|(p, rim)| if *rim || whole { self.points.push(self.points[*p as usize]); self.points.len() as u32 - 1 } else { *p }).collect();
        let sharp = |a: u32, b: u32| n.edge(a, b).map_or(0.0, |_| self.sharp.get(&edge(a, b)).copied().unwrap_or(0.0));
        let (mut walls, mut had) = (vec![], self.sharp.clone());
        let back: Vec<Vec<u32>> = if whole { self.faces.iter().map(|f| f.iter().rev().copied().collect()).collect() } else { vec![] };
        let mut upright: HashMap<Edge, f64> = HashMap::new();
        for f in faces { let c = &self.faces[*f]; for i in 0..c.len() {
            let j = (i + 1) % c.len();
            let e = n.around(*f)[i];
            let b = n.beside[e as usize];
            let h = if b[0] == *f as u32 { b[1] } else { b[0] };
            let (p, q) = (new[of[&(*f, i)]], new[of[&(*f, j)]]);
            let s = sharp(c[i], c[j]);
            if s > 0.0 { had.insert(edge(p, q), s); }
            if h != NONE && inside[h as usize] { continue; }
            walls.push(vec![c[i], c[j], q, p]);
            // The upright edges are as sharp as the softer of the two edges that meet at their foot.
            for (a, b) in [(c[i], p), (c[j], q)] { let x = upright.entry(edge(a, b)).or_insert(1.0); *x = x.min(s); }
        } }
        for f in faces { for i in 0..self.faces[*f].len() { self.faces[*f][i] = new[of[&(*f, i)]]; } }
        self.faces.extend(walls);
        self.faces.extend(back);
        had.extend(upright.into_iter().filter(|x| x.1 > 0.0));
        self.sharp = had;
        Ok(new)
    }
    /// The parts of a choice that hang together over edges.
    pub fn parts(&self, faces: &[usize]) -> Done<Vec<Vec<usize>>> {
        let n = self.net()?;
        let mut left: BTreeSet<usize> = faces.iter().copied().collect();
        let mut out = vec![];
        while let Some(f) = left.pop_first() {
            let mut part = vec![f];
            let mut k = 0;
            while k < part.len() { for e in n.around(part[k]) { for g in n.beside[*e as usize] { if g != NONE && left.remove(&(g as usize)) { part.push(g as usize); } } } k += 1; }
            part.sort_unstable();
            out.push(part);
        }
        Ok(out)
    }
    /// Pulls faces out, or pushes them in with less than 0. Faces that hang together go as one. They keep their numbers.
    pub fn pull(&mut self, faces: &[usize], way: Way) -> Done<Vec<usize>> {
        let all = self.has(&self.both(&self.has(faces)?))?;
        let across = self.across();
        // A direction is meant for the side where something is chosen, and with something on both for the side that the plane looks to.
        let side = |c: &Self, f: &[usize]| c.mirror.map_or(0.0, |m| { let d = f.iter().map(|f| (c.center(*f) - m.at).dot(m.normal)).sum::<f64>() / f.len() as f64; if d.abs() < 1e-9 * c.size() { 0.0 } else { d } });
        let lead = if faces.iter().all(|f| side(self, &[*f]) < 0.0) { -1.0 } else { 1.0 };
        self.try_it(|c| {
            for part in c.parts(&all)? {
                let look = part.iter().fold(Vec3::ZERO, |s, f| s + c.look(*f)).normalized();
                let own = across.is_none() || side(c, &part) * lead >= 0.0;
                let by = match &way {
                    Way::Out(d) => { let Some(n) = look else { return no("these faces look to all sides at once, so there is no way out of them", "choose fewer faces, or give a direction") }; n * *d }
                    Way::By(v) => if own { *v } else { c.mirror.map_or(*v, |m| m.turn(*v)) },
                };
                // What stands across the plane and is one piece stays there.
                let by = match (c.mirror, &across) { (Some(m), Some(a)) if part.iter().all(|f| c.face_across(a, *f).is_some_and(|g| part.contains(&g))) => by - m.normal * by.dot(m.normal), _ => by };
                if by.norm() < 1e-9 { return no("the faces would stay where they are", "give a distance other than 0"); }
                let under = part.len() == c.faces.len() && look.is_some_and(|n| n.dot(by) < 0.0);
                let pts: BTreeSet<u32> = c.lift(&part)?.into_iter().collect();
                for p in pts { c.points[p as usize] += by; }
                // A sheet that is pulled down would be inside out.
                if under && c.net()?.closed() { c.flip(); }
            }
            c.even();
            Ok(all.clone())
        })
    }
    /// New faces at the border of an open surface: these edges are pulled away from it. Gives the edges that are the border now.
    pub fn pull_edges(&mut self, edges: &[Edge], way: Way) -> Done<Vec<Edge>> {
        let all = self.has_edges(&self.both_edges(edges))?;
        let n = self.net()?;
        let across = self.across();
        let side = |p: u32| self.mirror.map_or(0.0, |m| (self.points[p as usize] - m.at).dot(m.normal));
        let mid = |e: &Edge| side(e.0) + side(e.1);
        let lead = if edges.iter().all(|e| mid(e) < -1e-9) { -1.0 } else { 1.0 };
        // Each edge as its face walks it, and the way that leads off that face.
        let (mut runs, mut go): (Vec<Edge>, BTreeMap<u32, (Vec3, f64)>) = (vec![], BTreeMap::new());
        for e in &all {
            let i = n.edge(e.0, e.1).unwrap_or(0) as usize;
            if n.beside[i][1] != NONE { return no(format!("the edge between the points {} and {} has faces on both sides", e.0, e.1), "only the open border of a surface can be pulled on by its edges. Pull a face instead"); }
            let f = n.beside[i][0] as usize;
            let c = &self.faces[f];
            let Some(k) = (0..c.len()).find(|k| edge(c[*k], c[(*k + 1) % c.len()]) == *e) else { continue };
            let (a, b) = (c[k], c[(k + 1) % c.len()]);
            let by = match &way {
                Way::Out(d) => { let Some(v) = (self.points[b as usize] - self.points[a as usize]).cross(self.look(f)).normalized() else { return no("the face beside this edge has no area", "give a direction") }; v * *d }
                Way::By(v) => if across.is_none() || mid(e) * lead >= -1e-9 { *v } else { self.mirror.map_or(*v, |m| m.turn(*v)) },
            };
            runs.push((a, b));
            for p in [a, b] { let x = go.entry(p).or_insert((Vec3::ZERO, 0.0)); x.0 += by; x.1 += 1.0; }
        }
        self.try_it(|c| {
            let mut new = BTreeMap::new();
            for (p, (v, k)) in &go {
                let mut by = *v / *k;
                // Where two edges meet in a corner, both of them go as far as they should.
                if let Way::Out(d) = way { let l = by.norm(); if l > 0.3 * d.abs() { by = by * (d.abs() / l).powi(2); } }
                if let (Some(m), Some(a)) = (c.mirror, &across) && a[*p as usize] == *p { by -= m.normal * by.dot(m.normal); }
                if by.norm() < 1e-9 { return no("the edges would stay where they are", "give a distance other than 0"); }
                new.insert(*p, c.points.len() as u32);
                c.points.push(c.points[*p as usize] + by);
            }
            let mut out = vec![];
            for (a, b) in &runs {
                let (p, q) = (new[a], new[b]);
                c.faces.push(vec![*b, *a, p, q]);
                out.push(edge(p, q));
                if let Some(s) = c.sharp.remove(&edge(*a, *b)) { c.sharp.insert(edge(p, q), s); }
            }
            c.even();
            Ok(out)
        })
    }
    /// Smaller faces inside of faces: the border of each part goes `d` inward.
    pub fn inset(&mut self, faces: &[usize], d: f64) -> Done<Vec<usize>> {
        if !(d > 0.0) { return no("the distance has to be more than 0", "give how far the new edges lie inside"); }
        let all = self.has(&self.both(&self.has(faces)?))?;
        self.try_it(|c| {
            for part in c.parts(&all)? {
                let Some(up) = part.iter().fold(Vec3::ZERO, |s, f| s + c.look(*f)).normalized() else { return no("these faces look to all sides at once", "choose fewer faces") };
                let set: BTreeSet<usize> = part.iter().copied().collect();
                let n = c.net()?;
                let mut go: HashMap<u32, Vec<Vec3>> = HashMap::new();
                for f in &part { for i in 0..c.faces[*f].len() {
                    let b = n.beside[n.around(*f)[i] as usize];
                    let h = if b[0] == *f as u32 { b[1] } else { b[0] };
                    if h != NONE && set.contains(&(h as usize)) { continue; }
                    let (p, q) = (c.faces[*f][i], c.faces[*f][(i + 1) % c.faces[*f].len()]);
                    let look = c.look(*f).normalized().unwrap_or(up);
                    let Some(v) = look.cross(c.points[q as usize] - c.points[p as usize]).normalized() else { continue };
                    go.entry(p).or_default().push(v);
                    go.entry(q).or_default().push(v);
                } }
                if go.is_empty() { return no("the faces have no border", "choose fewer faces"); }
                let old: Vec<Vec<u32>> = part.iter().map(|f| c.faces[*f].clone()).collect();
                c.lift(&part)?;
                let mut to: HashMap<u32, Vec3> = HashMap::new();
                for (f, was) in part.iter().zip(&old) { for (p, q) in was.iter().zip(&c.faces[*f]) { if p != q && let Some(v) = go.get(p) { let s = v.iter().fold(Vec3::ZERO, |s, v| s + *v); let k = if v.len() == 2 { 1.0 + v[0].dot(v[1]) } else { v.len() as f64 }; to.insert(*q, c.points[*q as usize] + s * (d / k.max(0.2))); } } }
                let before = c.points.clone();
                for (q, p) in to { c.points[q as usize] = p; }
                for f in &part { let g = &c.faces[*f]; for i in 0..g.len() { let (a, b) = (g[i] as usize, g[(i + 1) % g.len()] as usize); if (c.points[b] - c.points[a]).dot(before[b] - before[a]) <= 0.0 { return no(format!("{d} mm is too far, the new edges would run into each other"), "use a smaller distance"); } } }
            }
            c.even();
            Ok(all.clone())
        })
    }
    /// A new loop of edges that crosses `at`, and all the edges that lie opposite of it from face to face. `t` says where, from its first point on. Gives the new edges.
    pub fn cut_loop(&mut self, at: Edge, t: f64) -> Done<Vec<Edge>> {
        self.has_edges(&[at])?;
        if !(t > 0.0 && t < 1.0) { return no("the loop has to lie between the ends of the edge", "choose a place between 0 and 1"); }
        let twin = self.across().map(|a| (a[at.0 as usize], a[at.1 as usize]));
        self.try_it(|c| {
            let mut new = c.one_loop(at, t)?;
            // The mirror image of the loop, unless it is the same one.
            if let Some(b) = twin && c.edges().binary_search(&edge(b.0, b.1)).is_ok() { new.extend(c.one_loop(b, t)?); }
            c.even();
            Ok(new)
        })
    }
    /// The edges that a loop would cross, with the end of each that it is measured from, in order, and whether it closes.
    pub fn ladder(&self, at: Edge) -> Done<(Vec<Edge>, bool)> {
        let n = self.net()?;
        let Some(e) = n.edge(at.0, at.1) else { return no(format!("no edge runs between the points {} and {}", at.0, at.1), "choose the two ends of an edge") };
        let walk = |way: usize| -> (Vec<Edge>, bool) {
            let (mut e, mut from, mut out) = (e, at.0, vec![]);
            let mut f = n.beside[e as usize][if n.edges[e as usize][0] == at.0 { way } else { 1 - way }];
            loop {
                if f == NONE || n.face(f as usize).len() != 4 { return (out, false); }
                let s = n.around(f as usize);
                let Some(i) = s.iter().position(|x| *x == e) else { return (out, false) };
                let c = n.face(f as usize);
                // The end that `from` is joined to on the other side.
                let j = if c[i] == from { (i + 3) % 4 } else { (i + 2) % 4 };
                from = c[j];
                e = s[(i + 2) % 4];
                if edge(from, n.other(e, from)) == edge(at.0, at.1) { return (out, true); }
                if out.len() > n.edges.len() { return (out, false); }
                out.push((from, n.other(e, from)));
                let b = n.beside[e as usize];
                f = if b[0] == f { b[1] } else { b[0] };
            }
        };
        let (mut ahead, round) = walk(0);
        if round { ahead.insert(0, at); return Ok((ahead, true)); }
        let (mut back, _) = walk(1);
        back.reverse();
        back.push(at);
        back.append(&mut ahead);
        Ok((back, false))
    }
    fn one_loop(&mut self, at: Edge, t: f64) -> Done<Vec<Edge>> {
        let (rungs, _) = self.ladder(at)?;
        let n = self.net()?;
        if rungs.len() < 2 && n.beside[n.edge(at.0, at.1).unwrap_or(0) as usize].iter().filter(|f| **f != NONE).all(|f| n.face(*f as usize).len() != 4) { return no("no loop can run over this edge, as the faces beside it do not have four sides", "choose an edge between faces with four sides"); }
        let mut mid: HashMap<Edge, u32> = HashMap::new();
        for (a, b) in &rungs {
            if mid.contains_key(&edge(*a, *b)) { return no("the loop would run over the same edge twice", "choose another edge"); }
            self.points.push(self.points[*a as usize].lerp(self.points[*b as usize], t));
            let k = self.points.len() as u32 - 1;
            mid.insert(edge(*a, *b), k);
            if let Some(s) = self.sharp.remove(&edge(*a, *b)) { self.sharp.insert(edge(*a, k), s); self.sharp.insert(edge(*b, k), s); }
        }
        let mut out = vec![];
        let mut more = vec![];
        for f in &mut self.faces {
            let k = f.len();
            let m: Vec<Option<u32>> = (0..k).map(|i| mid.get(&edge(f[i], f[(i + 1) % k])).copied()).collect();
            let count = m.iter().flatten().count();
            if count == 0 { continue; }
            if k == 4 && count == 4 && let [Some(a), Some(b), Some(c), Some(d)] = m[..] {
                // Two loops cross in here.
                let o = f.iter().fold(Vec3::ZERO, |s, p| s + self.points[*p as usize]) / 4.0;
                self.points.push(o);
                let o = self.points.len() as u32 - 1;
                let g = f.clone();
                *f = vec![g[0], a, o, d];
                more.extend([vec![a, g[1], b, o], vec![o, b, g[2], c], vec![d, o, c, g[3]]]);
                out.extend([a, b, c, d].map(|x| edge(x, o)));
                continue;
            }
            let i = m.iter().position(Option::is_some).unwrap_or(0);
            if k == 4 && let (Some(a), Some(b)) = (m[i], m[(i + 2) % 4]) {
                let g = f.clone();
                *f = vec![g[i], a, b, g[(i + 3) % 4]];
                more.push(vec![a, g[(i + 1) % 4], g[(i + 2) % 4], b]);
                out.push(edge(a, b));
                continue;
            }
            // Where the loop ends the face gets one more corner.
            *f = (0..k).flat_map(|i| [Some(f[i]), m[i]]).flatten().collect();
        }
        self.faces.extend(more);
        Ok(out)
    }
    /// All edges that go straight on from one, over points with four edges, or along the rim.
    pub fn run(&self, at: Edge) -> Done<Vec<Edge>> {
        let n = self.net()?;
        let Some(e) = n.edge(at.0, at.1) else { return no("there is no such edge", "choose an edge") };
        let mut out = vec![edge(at.0, at.1)];
        for mut p in [at.0, at.1] {
            let mut e = e;
            loop {
                let l = n.edges_at(p as usize);
                let rim = n.beside[e as usize][1] == NONE;
                let next = if rim { l.iter().copied().find(|x| *x != e && n.beside[*x as usize][1] == NONE) } else if l.len() == 4 && l.iter().all(|x| n.beside[*x as usize][1] != NONE) { l.iter().copied().find(|x| *x != e && !n.beside[*x as usize].iter().any(|f| n.beside[e as usize].contains(f))) } else { None };
                let Some(x) = next else { break };
                let q = n.other(x, p);
                if out.contains(&edge(p, q)) { break; }
                out.push(edge(p, q));
                e = x;
                p = q;
            }
        }
        Ok(out)
    }

    /// The closed runs around openings, each walked the way a face that fills it would.
    pub fn openings(&self) -> Done<Vec<Vec<u32>>> {
        let n = self.net()?;
        let next: HashMap<u32, u32> = n.edges.iter().zip(&n.beside).filter(|(_, b)| b[1] == NONE).map(|(e, _)| (e[1], e[0])).collect();
        Ok(runs(next))
    }
    /// The border of some faces, walked as they walk it. It has to be one run.
    fn border(&self, faces: &[usize]) -> Done<Vec<u32>> {
        let mut all: BTreeSet<Edge> = BTreeSet::new();
        for f in faces { let c = &self.faces[*f]; for i in 0..c.len() { let (a, b) = (c[i], c[(i + 1) % c.len()]); if !all.remove(&(b, a)) { all.insert((a, b)); } } }
        let count = all.len();
        let mut r = runs(all.into_iter().collect());
        if r.len() != 1 || r[0].len() != count { return no("the border of these faces is not one closed run", "choose faces that hang together, without a hole in them"); }
        Ok(r.swap_remove(0))
    }
    /// What to join: faces, whose border counts, or edges of an opening.
    fn mouth(&self, w: &Mouth) -> Done<(Vec<u32>, Vec<usize>)> {
        match w {
            Mouth::Faces(f) => { let f = self.has(f)?; Ok((self.border(&f)?, f)) }
            Mouth::Rim(e) => { self.has_edges(&[*e])?; match self.openings()?.into_iter().find(|r| (0..r.len()).any(|i| edge(r[i], r[(i + 1) % r.len()]) == edge(e.0, e.1))) { Some(r) => Ok((r, vec![])), None => no("this edge does not lie at an opening", "delete a face first, or choose faces to join") } }
        }
    }
    /// Joins two places by a tube with `rings` loops in between. The faces there go away.
    pub fn bridge(&mut self, a: &Mouth, b: &Mouth, rings: usize) -> Done<()> {
        let twin = match self.across() { Some(x) => { let m = |w: &Mouth| match w { Mouth::Faces(f) => f.iter().map(|f| self.face_across(&x, *f)).collect::<Option<Vec<_>>>().map(Mouth::Faces), Mouth::Rim(e) => Some(Mouth::Rim((x[e.0 as usize], x[e.1 as usize]))) }; m(a).zip(m(b)) } None => None };
        let ((ra, fa), (rb, fb)) = (self.mouth(a)?, self.mouth(b)?);
        let same = |x: &[u32], y: &[u32]| { let s: BTreeSet<_> = x.iter().collect(); x.len() == y.len() && y.iter().all(|p| s.contains(p)) };
        let mut jobs = vec![(ra.clone(), rb.clone())];
        let mut gone: BTreeSet<usize> = fa.into_iter().chain(fb).collect();
        if let Some((c, d)) = &twin { let ((rc, fc), (rd, fd)) = (self.mouth(c)?, self.mouth(d)?); if !(same(&ra, &rc) && same(&rb, &rd) || same(&ra, &rd) && same(&rb, &rc)) { gone.extend(fc.into_iter().chain(fd)); jobs.push((rc, rd)); } }
        self.try_it(|c| {
            for (x, y) in &jobs {
                if x.len() != y.len() { return no(format!("one side has {} edges and the other {}", x.len(), y.len()), "add loops until both have the same number"); }
                if x.iter().any(|p| y.contains(p)) { return no("both sides share a point", "choose places that lie apart"); }
                if jobs.len() == 2 && jobs[0].0.iter().any(|p| jobs[1].0.contains(p) || jobs[1].1.contains(p)) { return no("the joint and its mirror image would run into each other", "choose places that are farther from the middle"); }
            }
            let look = |c: &Self, r: &[u32]| { let o = c.middle(r); (0..r.len()).fold(Vec3::ZERO, |s, i| s + (c.points[r[i] as usize] - o).cross(c.points[r[(i + 1) % r.len()] as usize] - o)).normalized().unwrap_or(Vec3::ZERO) };
            let mut keep = 0;
            c.faces.retain(|_| { keep += 1; !gone.contains(&(keep - 1)) });
            for (x, y) in &jobs {
                let n = x.len();
                let (ox, oy) = (c.middle(x), c.middle(y));
                // The far side is walked the other way, and begins where the tube is least twisted. Both rims are held side by side for that.
                let (nx, ny) = (look(c, x), look(c, y));
                let turn = { let (p, q) = (nx, -ny); let ax = p.cross(q); if ax.norm() > 1e-9 { Transform::rotation(Vec3::ZERO, ax, p.angle(q)) } else if p.dot(q) < 0.0 { p.any_perp().and_then(|a| Transform::rotation(Vec3::ZERO, a, std::f64::consts::PI)) } else { None } };
                let lay = |p: u32| { let v = c.points[p as usize] - ox; turn.as_ref().map_or(v, |t| t.direction(v)) };
                let pair = |s: usize, i: usize| y[(s + n - i) % n];
                let far = |s: usize| (0..n).map(|i| (lay(x[i]) - (c.points[pair(s, i) as usize] - oy)).norm2()).sum::<f64>();
                let s = (0..n).min_by(|a, b| far(*a).total_cmp(&far(*b))).unwrap_or(0);
                let long = ox.dist(oy);
                let mut before = x.clone();
                for r in 1..=rings + 1 {
                    let now: Vec<u32> = if r == rings + 1 { (0..n).map(|i| pair(s, i)).collect() } else {
                        let t = r as f64 / (rings + 1) as f64;
                        // It leaves both faces straight and bends in between.
                        let h = [(1.0 + 2.0 * t) * (1.0 - t) * (1.0 - t), t * (1.0 - t) * (1.0 - t) * long, t * t * (3.0 - 2.0 * t), t * t * (t - 1.0) * long];
                        (0..n).map(|i| { let (p, q) = (c.points[x[i] as usize], c.points[pair(s, i) as usize]); c.points.push(p * h[0] + nx * h[1] + q * h[2] - ny * h[3]); c.points.len() as u32 - 1 }).collect()
                    };
                    for i in 0..n { let j = (i + 1) % n; c.faces.push(vec![before[i], before[j], now[j], now[i]]); }
                    before = now;
                }
            }
            c.tidy();
            c.even();
            Ok(())
        })
    }
    /// Closes the opening that an edge lies at.
    pub fn fill(&mut self, at: Edge) -> Done<()> {
        let mut rims = vec![self.mouth(&Mouth::Rim(at))?.0];
        if let Some(a) = self.across() && let Ok((r, _)) = self.mouth(&Mouth::Rim((a[at.0 as usize], a[at.1 as usize]))) && !rims[0].contains(&r[0]) { rims.push(r); }
        self.try_it(|c| { for r in &rims { c.cover(r); } c.even(); Ok(()) })
    }
    /// A grid of four-sided faces over a run of points where that works, else one face.
    pub fn cover(&mut self, r: &[u32]) {
        let n = r.len();
        if n < 6 || n % 2 == 1 { self.faces.push(r.to_vec()); return; }
        let (a, b) = (n / 4, n / 2 - n / 4);
        // It begins where its corners fit the bends of the run best.
        let bend = |i: usize| { let (p, q, s) = (self.points[r[(i + n - 1) % n] as usize], self.points[r[i % n] as usize], self.points[r[(i + 1) % n] as usize]); (q - p).angle(s - q) };
        let s = (0..n).max_by(|x, y| { let f = |s: usize| bend(s) + bend(s + a) + bend(s + a + b) + bend(s + 2 * a + b); (f(*x) - f(*y)).total_cmp(&1e-9).then(y.cmp(x)) }).unwrap_or(0);
        let at = |i: usize| r[(s + i) % n];
        let mut g = vec![vec![NONE; b + 1]; a + 1];
        for i in 0..=a { g[i][0] = at(i); g[a - i][b] = at(a + b + i); }
        for j in 0..=b { g[a][j] = at(a + j); g[0][b - j] = at(2 * a + b + j); }
        for i in 1..a { for j in 1..b {
            let (u, v) = (i as f64 / a as f64, j as f64 / b as f64);
            let p = |i: usize, j: usize| self.points[g[i][j] as usize];
            let x = p(0, j) * (1.0 - u) + p(a, j) * u + p(i, 0) * (1.0 - v) + p(i, b) * v - (p(0, 0) * ((1.0 - u) * (1.0 - v)) + p(a, 0) * (u * (1.0 - v)) + p(0, b) * ((1.0 - u) * v) + p(a, b) * (u * v));
            self.points.push(x);
            g[i][j] = self.points.len() as u32 - 1;
        } }
        for i in 0..a { for j in 0..b { self.faces.push(vec![g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1]]); } }
    }

    // ---- Less.

    pub fn delete_faces(&mut self, faces: &[usize]) -> Done<()> {
        let all = self.has(&self.both(&self.has(faces)?))?;
        if all.len() == self.faces.len() { return no("nothing would be left", "keep at least one face"); }
        self.try_it(|c| { let mut i = 0; c.faces.retain(|_| { i += 1; all.binary_search(&(i - 1)).is_err() }); c.tidy(); Ok(()) })
    }
    /// Takes edges away, so that the faces beside them become one.
    pub fn delete_edges(&mut self, edges: &[Edge]) -> Done<()> {
        let gone = self.has_edges(&self.both_edges(edges))?;
        let n = self.net()?;
        if let Some(e) = gone.iter().find(|e| n.edge(e.0, e.1).is_some_and(|e| n.beside[e as usize][1] == NONE)) { return no(format!("the edge between the points {} and {} is the end of the form", e.0, e.1), "delete the face beside it instead"); }
        self.try_it(|c| {
            let mut root: Vec<usize> = (0..c.faces.len()).collect();
            fn top(r: &[usize], mut i: usize) -> usize { while r[i] != i { i = r[i]; } i }
            for e in &gone { if let Some(e) = n.edge(e.0, e.1) { let [a, b] = n.beside[e as usize]; let (a, b) = (top(&root, a as usize), top(&root, b as usize)); root[a.max(b)] = a.min(b); } }
            let mut sets: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
            for f in 0..c.faces.len() { sets.entry(top(&root, f)).or_default().push(f); }
            let mut new = vec![];
            for s in sets.values() { new.push(if s.len() == 1 { c.faces[s[0]].clone() } else { c.border(s)? }); }
            c.faces = new;
            // Points in the middle of a straight run are left over where only two edges are left.
            let ends: BTreeSet<u32> = gone.iter().flat_map(|e| [e.0, e.1]).collect();
            c.drop_idle(&ends);
            c.tidy();
            c.even();
            Ok(())
        })
    }
    fn drop_idle(&mut self, points: &BTreeSet<u32>) {
        let mut near: HashMap<u32, BTreeSet<u32>> = HashMap::new();
        for e in self.edges() { near.entry(e.0).or_default().insert(e.1); near.entry(e.1).or_default().insert(e.0); }
        let across = self.across();
        let mut done = BTreeSet::new();
        for p in points {
            if !done.insert(*p) { continue; }
            // Both sides lose theirs, or none does.
            let twin = across.as_ref().map(|a| a[*p as usize]).filter(|q| q != p);
            let before = twin.map(|_| (self.faces.clone(), self.sharp.clone(), near.clone()));
            let first = self.drop_one(*p, &mut near);
            if let Some(q) = twin { done.insert(q); if first != self.drop_one(q, &mut near) && let Some((f, s, n)) = before { self.faces = f; self.sharp = s; near = n; } }
        }
    }
    fn drop_one(&mut self, p: u32, near: &mut HashMap<u32, BTreeSet<u32>>) -> bool {
        let p = &p;
        {
            let Some(l) = near.get(p).filter(|l| l.len() == 2) else { return false };
            if self.faces.iter().any(|f| f.len() <= 3 && f.contains(p)) { return false; }
            let l: Vec<u32> = l.iter().copied().collect();
            if near.get(&l[0]).is_some_and(|x| x.contains(&l[1])) { return false; }
            let s = l.iter().map(|q| self.sharp.get(&edge(*p, *q)).copied().unwrap_or(0.0)).fold(1.0, f64::min);
            for f in &mut self.faces { f.retain(|q| q != p); }
            if s > 0.0 { self.sharp.insert(edge(l[0], l[1]), s); }
            for (a, b) in [(l[0], l[1]), (l[1], l[0])] { if let Some(x) = near.get_mut(&a) { x.remove(p); x.insert(b); } }
        }
        true
    }
    /// Takes points away; the faces around each become one.
    pub fn delete_points(&mut self, points: &[u32]) -> Done<()> {
        let all: BTreeSet<u32> = self.both_points(points).into_iter().collect();
        let n = self.net()?;
        let mut e = vec![];
        for p in &all { if *p as usize >= self.points.len() { return no(format!("there is no point {p}"), "choose a point"); } if n.edges_at(*p as usize).iter().any(|e| n.beside[*e as usize][1] == NONE) { return no("the point lies at the end of the form", "delete the faces beside it instead"); } e.extend(n.edges_at(*p as usize).iter().map(|e| { let [a, b] = n.edges[*e as usize]; edge(a, b) })); }
        self.delete_edges(&e)
    }
    /// Makes one point out of several, in their middle or where the first one is.
    pub fn weld(&mut self, points: &[u32], first: bool) -> Done<()> {
        let mut sets = vec![points.to_vec()];
        if let Some(p) = points.iter().find(|p| **p as usize >= self.points.len()) { return no(format!("there is no point {p}"), "choose points that are there"); }
        if points.iter().collect::<BTreeSet<_>>().len() < 2 { return no("two points at least become one", "choose more points"); }
        if let Some(a) = self.across() { let t: Vec<u32> = points.iter().map(|p| a[*p as usize]).collect(); if !t.iter().all(|p| points.contains(p)) { if t.iter().any(|p| points.contains(p)) { sets[0].extend(t); } else { sets.push(t); } } }
        self.try_it(|c| {
            for s in &sets { let p = if first { c.points[s[0] as usize] } else { c.middle(s) }; c.points[s[0] as usize] = p; let set: BTreeSet<u32> = s.iter().copied().collect(); c.merge(&|q| if set.contains(&q) { s[0] } else { q }); }
            c.tidy();
            c.even();
            Ok(())
        })
    }
    /// Joins all points that lie closer together than `gap`, for forms that were put together.
    pub fn weld_close(&mut self, gap: f64) -> Done<usize> {
        self.try_it(|c| {
            let mut to: Vec<u32> = (0..c.points.len() as u32).collect();
            let mut order: Vec<usize> = (0..to.len()).collect();
            order.sort_by(|a, b| c.points[*a].x.total_cmp(&c.points[*b].x));
            let mut count = 0;
            for (i, a) in order.iter().enumerate() { for b in &order[i + 1..] { if c.points[*b].x - c.points[*a].x > gap { break; } if to[*b] == *b as u32 && c.points[*a].dist(c.points[*b]) <= gap { to[*b] = to[*a]; count += 1; } } }
            c.merge(&|p| to[p as usize]);
            c.tidy();
            Ok(count)
        })
    }
    fn merge(&mut self, to: &dyn Fn(u32) -> u32) {
        let mut out: Vec<Vec<u32>> = vec![];
        for f in std::mem::take(&mut self.faces) {
            let mut g: Vec<u32> = vec![];
            for p in f { let p = to(p); if g.last() != Some(&p) { g.push(p); } }
            while g.len() > 1 && g.first() == g.last() { g.pop(); }
            if g.len() > 2 { out.push(g); }
        }
        // Two faces back to back leave nothing between them.
        let key = |f: &[u32]| { let mut k = f.to_vec(); k.sort_unstable(); k };
        let mut seen: HashMap<Vec<u32>, usize> = HashMap::new();
        let mut drop = BTreeSet::new();
        for (i, f) in out.iter().enumerate() { if let Some(j) = seen.insert(key(f), i) { drop.extend([i, j]); } }
        let mut i = 0;
        out.retain(|_| { i += 1; !drop.contains(&(i - 1)) });
        self.faces = out;
        self.sharp = std::mem::take(&mut self.sharp).into_iter().map(|(e, s)| (edge(to(e.0), to(e.1)), s)).filter(|(e, _)| e.0 != e.1).collect();
    }

    // ---- The rest.

    /// From 0, soft, to 1, hard.
    pub fn sharpen(&mut self, edges: &[Edge], k: f64) -> Done<()> { let e = self.has_edges(&self.both_edges(edges))?; for e in e { if k > 0.0 { self.sharp.insert(e, k.min(1.0)); } else { self.sharp.remove(&e); } } Ok(()) }
    /// Four faces for each. The soft shape stays as it is.
    pub fn finer(&mut self) -> Done<()> {
        self.try_it(|c| {
            let n = c.net()?;
            let (f, w) = n.finer();
            c.points = w.apply(&c.points);
            c.faces = (0..f.faces()).map(|i| f.face(i).to_vec()).collect();
            c.sharp = f.edges.iter().zip(&f.sharp).zip(&f.beside).filter(|((_, s), b)| **s > 0.0 && b[1] != NONE).map(|((e, s), _)| (edge(e[0], e[1]), if s.is_infinite() { 1.0 } else { (s / 3.5).min(0.998) })).collect();
            Ok(())
        })
    }
    /// Another form beside this one, as part of the same.
    pub fn add(&mut self, o: &Self) { let k = self.points.len() as u32; self.points.extend(&o.points); self.faces.extend(o.faces.iter().map(|f| f.iter().map(|p| p + k).collect())); self.sharp.extend(o.sharp.iter().map(|(e, s)| ((e.0 + k, e.1 + k), *s))); }
    /// Everything put somewhere else.
    pub fn moved(&self, t: &Transform) -> Self {
        let mut c = self.clone();
        for p in &mut c.points { *p = t.point(*p); }
        if t.is_mirrored() { for f in &mut c.faces { f.reverse(); } }
        c.mirror = c.mirror.map(|m| Mirror { at: t.point(m.at), normal: t.direction(m.normal) });
        c
    }
    /// Turns all faces around.
    pub fn flip(&mut self) { for f in &mut self.faces { f.reverse(); } }
}

/// A place to join: faces that make room, or an edge of an opening.
#[derive(Clone, Debug, PartialEq)]
pub enum Mouth { Faces(Vec<usize>), Rim(Edge) }

impl Mirror {
    pub fn of(&self, p: Vec3) -> Vec3 { p - self.normal * (2.0 * (p - self.at).dot(self.normal)) }
    pub fn turn(&self, v: Vec3) -> Vec3 { v - self.normal * (2.0 * v.dot(self.normal)) }
}

fn runs(mut next: HashMap<u32, u32>) -> Vec<Vec<u32>> {
    let mut out = vec![];
    while let Some(start) = next.keys().min().copied() {
        let mut run = vec![];
        let mut at = start;
        while let Some(n) = next.remove(&at) { run.push(at); at = n; }
        if at == start { out.push(run); }
    }
    out
}

/// The way in which some places, seen from their middle, spread least.
fn fit_plane(p: &[Vec3]) -> Option<Vec3> {
    let mut m = [[0.0f64; 3]; 3];
    for v in p { let v = [v.x, v.y, v.z]; for i in 0..3 { for j in 0..3 { m[i][j] += v[i] * v[j]; } } }
    let t = m[0][0] + m[1][1] + m[2][2];
    if t <= 0.0 { return None; }
    // Powers of what is left when the largest share is taken away.
    let mut best: Option<(f64, Vec3)> = None;
    for s in [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(1.0, 1.0, 1.0)] {
        let mut v = s;
        for _ in 0..400 { let w = Vec3::new((t - m[0][0]) * v.x - m[0][1] * v.y - m[0][2] * v.z, -m[1][0] * v.x + (t - m[1][1]) * v.y - m[1][2] * v.z, -m[2][0] * v.x - m[2][1] * v.y + (t - m[2][2]) * v.z); v = w.normalized()?; }
        let spread: f64 = p.iter().map(|q| q.dot(v).powi(2)).sum();
        if best.is_none_or(|b| spread < b.0) { best = Some((spread, v)); }
    }
    best.map(|b| b.1)
}
