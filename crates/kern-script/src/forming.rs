//! Forms: a cage of flat faces with a soft surface, what a script does to it, and how it names parts of it.
//!
//! The words of the selectors mean what they mean for bodies, but nothing on a form is ever quite level: `top` is what looks up more than to any
//! side and hangs together with the highest of it, and `X` are the edges that run along x more than along y or z.
use crate::build::Bound;
use crate::diag::{Diag, num, point};
use crate::eval::{Ev, Eval, Halt, err};
use crate::graph::Op;
use crate::kernel::{Kernel, Profile, Seg2};
use crate::select::{Sel, Word, axis};
use crate::value::*;
use kern_form::Cage;
use kern_form::cage::{Done, Edge, Mouth, Trouble, Way, edge};
use kern_math::{Aabb3, Transform, Vec3};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

#[derive(Clone, Debug, PartialEq)]
pub struct Form { pub cage: Cage, /// What the last step made: `new` in a selection.
    last: Bits }

/// Parts of a form by their numbers.
#[derive(Clone, Debug, PartialEq)]
pub enum Bits { Faces(Vec<usize>), Edges(Vec<Edge>), Points(Vec<u32>) }

/// With the form they were chosen on.
#[derive(Clone, Debug)]
pub struct Chosen { form: Arc<Form>, bits: Bits }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Of { Faces, Edges, Points }
impl Of { fn word(self) -> &'static str { match self { Of::Faces => "faces", Of::Edges => "edges", Of::Points => "points" } } }

impl Bits {
    fn of(&self) -> Of { match self { Bits::Faces(_) => Of::Faces, Bits::Edges(_) => Of::Edges, Bits::Points(_) => Of::Points } }
    fn count(&self) -> usize { match self { Bits::Faces(v) => v.len(), Bits::Edges(v) => v.len(), Bits::Points(v) => v.len() } }
    fn points(&self, c: &Cage) -> Vec<u32> {
        let s: BTreeSet<u32> = match self { Bits::Faces(f) => c.corners_of(f), Bits::Edges(e) => e.iter().flat_map(|e| [e.0, e.1]).collect(), Bits::Points(p) => p.iter().copied().collect() };
        s.into_iter().collect()
    }
}

fn told<T>(line: u32, r: Done<T>) -> Ev<T> { r.map_err(|Trouble { why, hint }| Halt::Diag(Diag::new(line, why).fix(hint))) }
pub fn whole(c: Cage) -> Value { Value::Form(Arc::new(Form { last: Bits::Faces((0..c.faces.len()).collect()), cage: c })) }

/// Which way along the axes something points most.
fn mostly(v: Vec3) -> impl Fn(usize) -> f64 { let most = v.x.abs().max(v.y.abs()).max(v.z.abs()); move |k| { let x = axis(v, k); if most > 0.0 && x.abs() >= most * (1.0 - 1e-6) { x.signum() } else { 0.0 } } }

/// Everything of one kind on a form, to choose from.
struct Pool<'a> { f: &'a Form, of: Of, edges: Vec<Edge>, /// The faces beside each edge.
    beside: BTreeMap<Edge, Vec<usize>> }

impl<'a> Pool<'a> {
    fn new(f: &'a Form, of: Of) -> Self {
        let mut beside: BTreeMap<Edge, Vec<usize>> = BTreeMap::new();
        for (i, c) in f.cage.faces.iter().enumerate() { for k in 0..c.len() { beside.entry(edge(c[k], c[(k + 1) % c.len()])).or_default().push(i); } }
        Self { f, of, edges: beside.keys().copied().collect(), beside }
    }
    fn len(&self) -> usize { match self.of { Of::Faces => self.f.cage.faces.len(), Of::Edges => self.edges.len(), Of::Points => self.f.cage.points.len() } }
    fn corners(&self, i: usize) -> Vec<Vec3> { let p = |i: u32| self.f.cage.points[i as usize]; match self.of { Of::Faces => self.f.cage.faces[i].iter().map(|i| p(*i)).collect(), Of::Edges => vec![p(self.edges[i].0), p(self.edges[i].1)], Of::Points => vec![p(i as u32)] } }
    fn mid(&self, i: usize) -> Vec3 { let c = self.corners(i); c.iter().fold(Vec3::ZERO, |s, p| s + *p) / c.len() as f64 }
    /// The faces that look one way, up to where they turn away, from the farthest one on.
    fn side(&self, k: usize, high: bool) -> Vec<usize> {
        let c = &self.f.cage;
        let sign = if high { 1.0 } else { -1.0 };
        let fits: BTreeSet<usize> = (0..c.faces.len()).filter(|f| mostly(c.look(*f))(k) == sign).collect();
        let far = |f: &usize| axis(c.center(*f), k) * sign;
        let most = fits.iter().map(far).fold(f64::NEG_INFINITY, f64::max);
        let size = Aabb3::from_points(c.points.iter().copied()).size().norm();
        let mut todo: Vec<usize> = fits.iter().copied().filter(|f| far(f) >= most - 1e-6 * size).collect();
        let mut out: BTreeSet<usize> = todo.iter().copied().collect();
        while let Some(f) = todo.pop() { let p = &c.faces[f]; for i in 0..p.len() { for g in &self.beside[&edge(p[i], p[(i + 1) % p.len()])] { if fits.contains(g) && out.insert(*g) { todo.push(*g); } } } }
        out.into_iter().collect()
    }
    fn convex(&self, i: usize) -> Option<f64> { let c = &self.f.cage; let [a, b] = self.beside[&self.edges[i]][..] else { return None }; let (m, n) = (c.look(a).normalized()?, c.look(b).normalized()?); let d = (c.center(b) - c.center(a)).dot(m) - (c.center(b) - c.center(a)).dot(n); (m.angle(n) > 1e-6).then_some(-d) }
    fn hit(&self, i: usize, s: &Sel<Feat>) -> Result<bool, (String, String)> {
        let within = |x: f64, a: f64, b: f64| x >= a - 1e-6 && x <= b + 1e-6;
        let c = &self.f.cage;
        let no = |w: &str| Err((format!("`{w}` does not choose {} of a form", self.of.word()), match self.of { Of::Faces => "use top, bottom, left, right, front, back, facing(dir), near(x,y,z), new, area=, x=, y= or z=", Of::Edges => "use X, Y, Z, top and the like for their rim, near(x,y,z), convex, concave, outer for open ends, new, len=, x=, y= or z=", Of::Points => "use top and the like, near(x,y,z), new, x=, y= or z=" }.to_string()));
        Ok(match (s, self.of) {
            (Sel::Word(Word::All), _) => true,
            (Sel::Within(k, a, b), _) => self.corners(i).iter().all(|p| within(axis(*p, *k), *a, *b)),
            (Sel::Facing(d), Of::Faces) => c.look(i).angle(*d) < 0.7855,
            (Sel::Area(a, b), Of::Faces) => within(0.5 * c.look(i).norm(), *a, *b),
            (Sel::Along(d), Of::Edges) => { let [a, b] = self.corners(i)[..] else { return Ok(false) }; let (v, k) = (b - a, mostly(*d)); let one = (0..3).filter(|i| k(*i) != 0.0).collect::<Vec<_>>(); if let ([k], true) = (&one[..], d.norm() - axis(*d, one[0]).abs() < 1e-9) { mostly(v)(*k) != 0.0 } else { let a = v.angle(*d); a.min(std::f64::consts::PI - a) < 0.5 } }
            (Sel::Len(a, b), Of::Edges) => { let c = self.corners(i); within(c[0].dist(c[1]), *a, *b) }
            (Sel::Word(Word::Convex), Of::Edges) => self.convex(i).is_some_and(|x| x > 0.0),
            (Sel::Word(Word::Concave), Of::Edges) => self.convex(i).is_some_and(|x| x < 0.0),
            (Sel::Word(Word::Outer), Of::Edges) => self.beside[&self.edges[i]].len() == 1,
            (Sel::Word(Word::Smooth), Of::Edges) => !c.sharp.contains_key(&self.edges[i]),
            (Sel::Along(_), _) => return no("X, Y or Z"),
            (Sel::Facing(_), _) => return no("facing"),
            (Sel::Area(..), _) => return no("area="),
            (Sel::Len(..), _) => return no("len="),
            (Sel::R(..), _) => return no("r="),
            (Sel::Word(w), _) => return no(match w { Word::Line => "line", Word::Circle => "circle", Word::Curve => "curve", Word::Flat => "flat", Word::Round => "round", Word::Cone => "cone", Word::Sphere => "sphere", Word::Torus => "torus", Word::Convex => "convex", Word::Concave => "concave", Word::Smooth => "smooth", Word::Outer => "outer", Word::Inner | Word::All => "inner" }),
            _ => false,
        })
    }
    fn eval(&self, s: &Sel<Feat>, pool: Vec<usize>) -> Result<Vec<usize>, (String, String)> {
        let keep = |pool: Vec<usize>, hit: &BTreeSet<usize>| pool.into_iter().filter(|i| hit.contains(i)).collect::<Vec<_>>();
        Ok(match s {
            Sel::And(v) => {
                let last = |s: &Sel<Feat>| matches!(s, Sel::Near(_)) || matches!(s, Sel::Or(v) if v.iter().all(|s| matches!(s, Sel::Near(_))));
                let mut out = pool;
                for s in v.iter().filter(|s| !last(s) && !matches!(s, Sel::Count(_))) { out = self.eval(s, out)?; }
                for s in v.iter().filter(|s| last(s)) { out = self.eval(s, out)?; }
                for s in v.iter().filter(|s| matches!(s, Sel::Count(_))) { if !out.is_empty() { out = self.eval(s, out)?; } }
                out
            }
            Sel::Or(v) => { let mut all = BTreeSet::new(); for s in v { all.extend(self.eval(s, pool.clone())?); } all.into_iter().collect() }
            Sel::Not(s) => { let hit: BTreeSet<usize> = self.eval(s, pool.clone())?.into_iter().collect(); pool.into_iter().filter(|i| !hit.contains(i)).collect() }
            Sel::Side(k, high) => {
                let f: BTreeSet<usize> = self.side(*k, *high).into_iter().collect();
                let hit = match self.of {
                    Of::Faces => f,
                    Of::Edges => self.edges.iter().enumerate().filter(|(_, e)| self.beside[*e].iter().filter(|g| f.contains(g)).count() == 1).map(|x| x.0).collect(),
                    Of::Points => f.iter().flat_map(|f| &self.f.cage.faces[*f]).map(|p| *p as usize).collect(),
                };
                keep(pool, &hit)
            }
            Sel::Feature(Feat::New) => {
                let c = &self.f.cage;
                let pts: BTreeSet<u32> = self.f.last.points(c).into_iter().collect();
                let hit = match (&self.f.last, self.of) {
                    (Bits::Faces(f), Of::Faces) => f.iter().copied().collect(),
                    (Bits::Edges(e), Of::Edges) => e.iter().filter_map(|e| self.edges.binary_search(e).ok()).collect(),
                    (_, Of::Points) => pts.iter().map(|p| *p as usize).collect(),
                    // The rim of new faces, and the faces between new edges.
                    (Bits::Faces(f), Of::Edges) => { let f: BTreeSet<usize> = f.iter().copied().collect(); self.edges.iter().enumerate().filter(|(_, e)| self.beside[*e].iter().filter(|g| f.contains(g)).count() == 1).map(|x| x.0).collect() }
                    (_, Of::Faces) => (0..c.faces.len()).filter(|f| c.faces[*f].iter().all(|p| pts.contains(p))).collect(),
                    (Bits::Points(_), Of::Edges) => self.edges.iter().enumerate().filter(|(_, e)| pts.contains(&e.0) && pts.contains(&e.1)).map(|x| x.0).collect(),
                };
                keep(pool, &hit)
            }
            Sel::Feature(_) => return Err(("names and bodies do not choose parts of a form".into(), "use words such as top, or near(x,y,z)".into())),
            Sel::Near(p) => {
                let far: Vec<f64> = pool.iter().map(|i| self.mid(*i).dist(*p)).collect();
                let best = far.iter().copied().fold(f64::INFINITY, f64::min);
                let hit: Vec<usize> = pool.iter().zip(&far).filter(|x| *x.1 <= best + 1e-6).map(|x| *x.0).collect();
                // One and its mirror image are the same choice.
                let twin = hit.len() == 2 && self.f.cage.mirror.is_some_and(|m| m.of(self.mid(hit[0])).dist(self.mid(hit[1])) < 1e-5);
                if hit.len() > 1 && !twin { return Err((format!("near({},{},{}) is ambiguous: {} {} are equally near", num(p.x), num(p.y), num(p.z), hit.len(), self.of.word()), format!("move the point; they are at {}", hit.iter().take(4).map(|i| point(self.mid(*i))).collect::<Vec<_>>().join(", ")))); }
                hit.into_iter().take(1).collect()
            }
            Sel::Count(n) => { if pool.len() != *n { return Err((format!("{} {} match, not {n}", pool.len(), self.of.word()), "narrow the selection, or change n".into())); } pool }
            s => { let mut out = vec![]; for i in pool { if self.hit(i, s)? { out.push(i); } } out }
        })
    }
}

impl Form {
    fn choose(&self, of: Of, s: &Sel<Feat>) -> Result<Bits, (String, String)> {
        let p = Pool::new(self, of);
        let hit = p.eval(s, (0..p.len()).collect())?;
        if hit.is_empty() {
            let b = Aabb3::from_points(self.cage.points.iter().copied());
            return Err((format!("no {} of the form match", of.word()), format!("it has {} {}, and its cage reaches from {} to {}", p.len(), of.word(), point(b.min), point(b.max))));
        }
        Ok(match of { Of::Faces => Bits::Faces(hit), Of::Edges => Bits::Edges(hit.into_iter().map(|i| p.edges[i]).collect()), Of::Points => Bits::Points(hit.into_iter().map(|i| i as u32).collect()) })
    }
}

/// What a selector can only mean, if it says so.
fn meant(s: &Sel<Feat>) -> Option<Of> {
    match s {
        Sel::And(v) | Sel::Or(v) => v.iter().find_map(meant),
        Sel::Not(s) => meant(s),
        Sel::Along(_) | Sel::Len(..) | Sel::Word(Word::Convex | Word::Concave | Word::Outer | Word::Smooth) => Some(Of::Edges),
        Sel::Facing(_) | Sel::Area(..) => Some(Of::Faces),
        _ => None,
    }
}

/// The outline of a flat shape as the points a soft rim goes through.
fn around(p: &Profile, each: usize) -> Vec<Vec3> {
    let mut out = vec![];
    for s in &p.outer {
        let n = match s {
            Seg2::Line { .. } => each,
            Seg2::Circle { .. } | Seg2::Ellipse { .. } => (4 * each).max(8),
            Seg2::Arc { a, b, center, ccw } => { let (u, v) = (*a - *center, *b - *center); let t = (u.x * v.y - u.y * v.x).atan2(u.dot(v)); let t = if *ccw { t } else { -t }.rem_euclid(std::f64::consts::TAU); each * (t / 0.8).ceil().max(1.0) as usize }
            s => { let q = crate::flat::rough(s); let n = each * (q.len() / 16).clamp(3, 12); for i in 0..n { out.push(q[i * (q.len() - 1) / n]); } continue }
        };
        for i in 0..n { out.push(crate::flat::point(s, i as f64 / n as f64)); }
    }
    out.iter().map(|q| p.frame.to_world(Vec3::new(q.x, q.y, 0.0))).collect()
}

/// A rectangle: a corner and the two sides from there.
fn oblong(p: &Profile) -> Option<(Vec3, Vec3, Vec3)> {
    let c: Vec<Vec3> = p.outer.iter().map(|s| if let Seg2::Line { a, .. } = s { Some(p.frame.to_world(Vec3::new(a.x, a.y, 0.0))) } else { None }).collect::<Option<_>>()?;
    let [a, b, q, d] = c[..] else { return None };
    ((b - a).dot(d - a).abs() < 1e-9 * (b - a).norm() * (d - a).norm() && (a + q).dist(b + d) < 1e-9 * a.dist(q)).then_some((a, b - a, d - a))
}

impl<K: Kernel> Eval<'_, K> {
    fn counts(&mut self, line: u32, b: &mut Bound, usual: &[usize]) -> Ev<Vec<usize>> {
        let v = match b.take("n") { None => return Ok(usual.to_vec()), Some(v) => self.settle(line, v)? };
        let v = match v { Value::Num(x) => vec![x; usual.len()], v => self.numbers(line, v, "n")? };
        if v.len() != usual.len() { return err(line, format!("n has {} numbers", v.len()), format!("give {} here, or one for all", usual.len())); }
        v.into_iter().map(|x| if x.fract() == 0.0 && (1.0..=64.0).contains(&x) { Ok(x as usize) } else { err(line, format!("n is {}", num(x)), "faces along each side: a whole number from 1 to 64") }).collect()
    }
    /// What a body was made as, and where it stands now.
    fn origin(&self, mut n: NodeId) -> (Op, Transform) {
        let mut t = Transform::IDENTITY;
        loop { let node = self.eng.graph.node(n); if let Op::Move(m) = &node.op { t = m.then(&t); n = node.inputs[0]; } else { return (node.op.clone(), t); } }
    }

    pub fn new_form(&mut self, line: u32, b: &mut Bound) -> Ev<Value> {
        let how = "form(box(80,50,30)), form(sphere(20)), form(cylinder(15,60)), form(torus(30,8)), form(shape,h), or form(points,faces)";
        let from = b.take("from").unwrap_or(Value::None);
        let mut c = match from {
            Value::Body(n) => {
                if b.vals[1].is_some() { return err(line, "a form of a body takes no height", how); }
                let (op, t) = self.origin(n);
                let c = match op {
                    Op::Cuboid { frame, size } => { let n = self.counts(line, b, &[1, 1, 1])?; self.charge(line, 8 * n.iter().map(|n| n * n).sum::<usize>())?; let c = told(line, Cage::block(size, [n[0], n[1], n[2]]))?; c.moved(&Transform::from_frame(&frame.with_origin(frame.to_world(size * 0.5)))) }
                    Op::Sphere { frame, r } => { let n = self.counts(line, b, &[2])?[0]; self.charge(line, 24 * n * n)?; told(line, Cage::ball(2.0 * r, n))?.moved(&Transform::from_frame(&frame)) }
                    Op::Cylinder { frame, r, h } => { let n = self.counts(line, b, &[8, 2])?; told(line, Cage::tube(2.0 * r, h, n[0], n[1]))?.moved(&Transform::from_frame(&frame.with_origin(frame.to_world(Vec3::Z * (0.5 * h))))) }
                    Op::Torus { frame, major, minor } => { let n = self.counts(line, b, &[8, 4])?; told(line, Cage::ring(2.0 * major, 2.0 * minor, n[0], n[1]))?.moved(&Transform::from_frame(&frame)) }
                    op => return err(line, format!("a form cannot begin from a {}", op.title()), how),
                };
                c.moved(&t)
            }
            Value::Shape(p) => {
                if !p.holes.is_empty() { return err(line, "a form cannot begin from a shape with a hole", "leave the hole out; delete a face later, or bridge two"); }
                let up = match b.take("h") { None => None, Some(v @ Value::List(_)) => Some(self.point(line, v, "h")?), Some(v) => { let h = self.number(line, v, "h")?; Some(p.frame.z() * h) } };
                let mut c = match oblong(&p) {
                    Some((o, u, v)) => { let n = self.counts(line, b, &[1, 1])?; let mut c = told(line, Cage::sheet(1.0, 1.0, [n[0], n[1]]))?; for q in &mut c.points { *q = o + u * (q.x + 0.5) + v * (q.y + 0.5); } c }
                    None => { let n = self.counts(line, b, &[1])?[0]; let mut r = around(&p, n); if r.len() % 2 == 1 { let i = (0..r.len()).max_by(|a, b| r[*a].dist(r[(a + 1) % r.len()]).total_cmp(&r[*b].dist(r[(b + 1) % r.len()]))).unwrap_or(0); let m = r[i].lerp(r[(i + 1) % r.len()], 0.5); r.insert(i + 1, m); } self.charge(line, r.len() * r.len())?; told(line, Cage::outline(&r, None))? }
                };
                if let Some(up) = up {
                    // The soft shape is as large as the shape and the height say.
                    let f = p.frame;
                    let own = |v: &Vec3| f.to_local(*v);
                    let size = Aabb3::from_points(c.points.iter().map(own));
                    let all: Vec<usize> = (0..c.faces.len()).collect();
                    let straight = up.cross(f.z()).norm() < 1e-9 * up.norm();
                    told(line, c.pull(&all, Way::By(up)))?;
                    if straight {
                        for q in &mut c.points { *q = own(q); }
                        let h = up.dot(f.z());
                        told(line, c.fit(Vec3::new(size.size().x, size.size().y, h.abs())))?;
                        let mid = size.center() + Vec3::Z * (0.5 * h);
                        for q in &mut c.points { *q = f.to_world(*q + mid); }
                    }
                }
                c
            }
            v @ Value::List(_) => {
                let Value::List(l) = &v else { return Err(Halt::Poison) };
                self.charge(line, l.items.len())?;
                let mut points = vec![];
                for p in &l.items { points.push(self.point(line, p.clone(), "a point of the form")?); }
                let Some(f) = b.take("h").or_else(|| b.take("faces")) else { return err(line, "the form has points but no faces", "form(points,[[0,1,2,3],...]): the numbers of the corners of each face, walked around as seen from outside") };
                let Value::List(l) = self.settle(line, f)? else { return err(line, "faces must be a list", "[[0,1,2,3],...]") };
                let mut faces = vec![];
                for (i, f) in l.items.iter().enumerate() {
                    let v = self.numbers(line, f.clone(), "a face")?;
                    self.charge(line, v.len())?;
                    let mut out = vec![];
                    for x in v { if x.fract() != 0.0 || x < 0.0 || x >= points.len() as f64 { return err(line, format!("face {i} uses point {}, which is not there", num(x)), format!("points are counted from 0 to {}", points.len().saturating_sub(1))); } out.push(x as u32); }
                    faces.push(out);
                }
                Cage::new(points, faces)
            }
            v => return err(line, format!("a form cannot begin from {}", self.what(&v)), how),
        };
        if let Some(v) = b.take("sharp") {
            let Value::List(l) = self.settle(line, v)? else { return err(line, "sharp must be a list of edges", "[[0,1],[1,2,0.5]]: two points, and how sharp from 0 to 1") };
            for v in &l.items {
                let v = self.numbers(line, v.clone(), "a sharp edge")?;
                let ([a, b] | [a, b, _]) = v[..] else { return err(line, "a sharp edge has two points", "[0,1] or [0,1,0.5]") };
                told(line, c.sharpen(&[edge(a.max(0.0) as u32, b.max(0.0) as u32)], v.get(2).copied().unwrap_or(1.0)))?;
            }
        }
        told(line, c.check().map(|_| ()))?;
        self.charge(line, 8 * c.faces.len())?;
        Ok(whole(c))
    }

    /// The parts that the arguments of a step name, or `None` without any.
    fn gather(&mut self, line: u32, f: &Arc<Form>, b: &mut Bound, only: Option<Of>, usual: Of) -> Ev<Option<Bits>> {
        let mut found: Option<Bits> = None;
        let mut rest = vec![];
        let mut todo: Vec<Value> = std::mem::take(&mut b.rest).into_iter().rev().collect();
        while let Some(v) = todo.pop() {
            match v {
                Value::Bits(c) => self.add_bits(line, f, &c, only, &mut found)?,
                Value::List(l) if l.items.iter().any(|v| matches!(v, Value::Bits(_))) => todo.extend(l.items.iter().rev().cloned()),
                v => rest.push(v),
            }
        }
        b.rest = rest;
        let Some(s) = self.selection(line, b)? else { return Ok(found) };
        if found.is_some() { return err(line, "words and chosen parts are mixed", "put the words into the choice: f.faces(top,near(0,0,9))"); }
        self.one_choice(line, f, &s, only, usual).map(Some)
    }
    fn one_choice(&mut self, line: u32, f: &Form, s: &Sel<Feat>, only: Option<Of>, usual: Of) -> Ev<Bits> {
        let of = only.or_else(|| meant(s)).unwrap_or(usual);
        self.charge(line, f.cage.faces.len())?;
        f.choose(of, s).map_err(|(m, x)| Halt::Diag(Diag::new(line, m).fix(x)))
    }
    fn add_bits(&self, line: u32, f: &Form, c: &Chosen, only: Option<Of>, found: &mut Option<Bits>) -> Ev<()> {
        if c.form.cage.faces != f.cage.faces { return err(line, format!("these {} were chosen before the form got other faces", c.bits.of().word()), "choose them again, on the form as it is now"); }
        if let Some(o) = only && o != c.bits.of() { return err(line, format!("this works on {}, not on {}", o.word(), c.bits.of().word()), format!("write f.{}(...)", o.word())); }
        match (found.as_mut(), &c.bits) {
            (None, b) => *found = Some(b.clone()),
            (Some(Bits::Faces(a)), Bits::Faces(b)) => a.extend(b),
            (Some(Bits::Edges(a)), Bits::Edges(b)) => a.extend(b),
            (Some(Bits::Points(a)), Bits::Points(b)) => a.extend(b),
            _ => return err(line, "faces, edges and points are mixed", "give one kind"),
        }
        Ok(())
    }
    /// One side of a joint: faces, or an edge of an opening.
    fn mouth(&mut self, line: u32, f: &Form, v: Value) -> Ev<Mouth> {
        let bits = match v { Value::Bits(c) => { let mut o = None; self.add_bits(line, f, &c, None, &mut o)?; o.unwrap_or(Bits::Faces(vec![])) } v => { let s = self.selector(line, v)?; self.one_choice(line, f, &s, None, Of::Faces)? } };
        match bits { Bits::Faces(v) => Ok(Mouth::Faces(v)), Bits::Edges(v) if !v.is_empty() => Ok(Mouth::Rim(v[0])), _ => err(line, "bridge joins faces, or openings by one of their edges", "f.bridge(left,right)") }
    }

    pub fn form_word(&mut self, line: u32, name: &str, f: &Arc<Form>, b: &mut Bound) -> Ev<Value> {
        self.charge(line, f.cage.faces.len() + 1)?;
        let mut c = f.cage.clone();
        let done = |c: Cage, last: Bits| Ok(Value::Form(Arc::new(Form { cage: c, last })));
        let need = |what: &str, how: &str| err(line, format!("{name} needs to know which {what}"), how.to_string());
        match name {
            "pull" => {
                let how = "f.pull(10,top)";
                let v = b.take("d").unwrap_or(Value::None);
                let Some(s) = self.gather(line, f, b, None, Of::Faces)? else { return need("faces", how) };
                let way = match self.settle(line, v)? { v @ Value::List(_) => Way::By(self.point(line, v, "d")?), v => Way::Out(self.number(line, v, "d")?) };
                let out = match s {
                    Bits::Faces(s) => Bits::Faces(told(line, c.pull(&s, way))?),
                    Bits::Edges(s) => Bits::Edges(told(line, c.pull_edges(&s, way))?),
                    Bits::Points(_) => return err(line, "pull works on faces, or on edges at the border of an open form", how),
                };
                done(c, out)
            }
            "inset" => {
                let d = self.length(line, b, "d")?;
                let Some(Bits::Faces(s)) = self.gather(line, f, b, Some(Of::Faces), Of::Faces)? else { return need("faces", "f.inset(3,top)") };
                let out = told(line, c.inset(&s, d))?;
                done(c, Bits::Faces(out))
            }
            "loop" => {
                let at = self.opt_num(line, b, "at")?;
                let parts = match b.take("parts") { Some(v) => self.whole(line, v, "parts")?, None => 2 };
                if !(2..=32).contains(&parts) || at.is_some() && parts != 2 { return err(line, "loop takes a place or a number of parts", "f.loop(X,at=0.3) or f.loop(X,parts=3)"); }
                let Some(Bits::Edges(s)) = self.gather(line, f, b, Some(Of::Edges), Of::Edges)? else { return need("edges", "the loop crosses the edges you name: f.loop(X)") };
                // One loop crosses many edges: those it has crossed are done.
                let mut new = vec![];
                let mut crossed = BTreeSet::new();
                for e in s {
                    if crossed.contains(&e) { continue; }
                    let e = if axis_start(&c, e) { e } else { (e.1, e.0) };
                    crossed.extend(told(line, c.ladder(e))?.0.into_iter().map(|e| edge(e.0, e.1)));
                    if let Some(a) = c.across() { let twin = (a[e.0 as usize], a[e.1 as usize]); crossed.extend(told(line, c.ladder(twin))?.0.into_iter().map(|e| edge(e.0, e.1))); }
                    // From the far end, so that the edge that is left keeps its beginning.
                    let mut far = e.1;
                    for i in (1..parts).rev() {
                        let t = at.unwrap_or(i as f64 / (i + 1) as f64);
                        let had = c.points.len() as u32;
                        new.extend(told(line, c.cut_loop((e.0, far), t))?);
                        // The point on this edge is the one that is new beside its beginning.
                        far = c.edges().iter().filter_map(|x| if x.0 == e.0 { Some(x.1) } else if x.1 == e.0 { Some(x.0) } else { None }).filter(|p| *p >= had).min_by(|a, b| { let d = |p: &u32| (c.points[*p as usize] - c.points[e.0 as usize].lerp(f.cage.points[e.1 as usize], at.unwrap_or(i as f64 / parts as f64))).norm(); d(a).total_cmp(&d(b)) }).unwrap_or(far);
                    }
                }
                let all: BTreeSet<Edge> = c.edges().into_iter().collect();
                new.sort_unstable();
                new.dedup();
                new.retain(|e| all.contains(e));
                done(c, Bits::Edges(new))
            }
            "bridge" => {
                let (Some(x), Some(y)) = (b.take("a"), b.take("b")) else { return need("places to join", "f.bridge(left,right)") };
                let rings = match b.take("rings") { Some(v) => self.whole(line, v, "rings")?, None => 1 };
                if !(0..=32).contains(&rings) { return err(line, format!("rings is {rings}"), "0 to 32 loops along the joint"); }
                let (x, y) = (self.mouth(line, f, x)?, self.mouth(line, f, y)?);
                let had = c.faces.len();
                told(line, c.bridge(&x, &y, rings as usize))?;
                let n = c.faces.len();
                let gone = match (&x, &y) { (Mouth::Faces(a), Mouth::Faces(b)) => a.len() + b.len(), (Mouth::Faces(a), _) | (_, Mouth::Faces(a)) => a.len(), _ => 0 };
                done(c, Bits::Faces((had.saturating_sub(gone).min(n)..n).collect()))
            }
            "fill" => {
                let had = c.faces.len();
                match self.gather(line, f, b, Some(Of::Edges), Of::Edges)? {
                    None => { let all = told(line, c.openings())?; if all.is_empty() { return err(line, "the form has no opening", "nothing to fill"); } for r in all { if told(line, c.openings())?.iter().any(|q| q.contains(&r[0])) { told(line, c.fill((r[0], r[1])))?; } } }
                    Some(Bits::Edges(e)) => for e in e { if told(line, c.openings())?.iter().any(|r| r.contains(&e.0) && r.contains(&e.1)) || c.faces.len() == had { told(line, c.fill(e))?; } },
                    Some(_) => return need("edges", "f.fill(near(0,0,20))"),
                }
                let n = c.faces.len();
                done(c, Bits::Faces((had..n).collect()))
            }
            "delete" => {
                match self.gather(line, f, b, None, Of::Faces)? { None => return need("parts", "f.delete(top)"), Some(Bits::Faces(v)) => told(line, c.delete_faces(&v))?, Some(Bits::Edges(v)) => told(line, c.delete_edges(&v))?, Some(Bits::Points(v)) => told(line, c.delete_points(&v))? }
                Ok(whole(c))
            }
            "weld" => {
                let gap = self.opt_num(line, b, "gap")?;
                match (self.gather(line, f, b, None, Of::Edges)?, gap) {
                    (None, g) => { let g = self.positive(line, g.unwrap_or(0.01), "gap")?; if told(line, c.weld_close(g))? == 0 { return err(line, format!("no two points lie within {} mm", num(g)), "give a larger gap="); } }
                    (Some(s), None) => { let p = s.points(&c); told(line, c.weld(&p, false))?; }
                    _ => return err(line, "weld takes points or a gap", "f.weld(f.points(near(0,0,9)),...) or f.weld(gap=0.1)"),
                }
                Ok(whole(c))
            }
            "sharp" => {
                let k = self.num_or(line, b, "k", 1.0)?;
                if !(0.0..=1.0).contains(&k) { return err(line, format!("the sharpness is {}", num(k)), "from 0, soft, to 1, hard"); }
                let Some(Bits::Edges(s)) = self.gather(line, f, b, Some(Of::Edges), Of::Edges)? else { return need("edges", "f.sharp(top) for its rim, f.sharp(0.5,X)") };
                told(line, c.sharpen(&s, k))?;
                done(c, Bits::Edges(s))
            }
            "relax" | "flatten" => {
                let k = if name == "relax" { self.num_or(line, b, "k", 0.5)? } else { 0.0 };
                let dir = if name == "flatten" && b.sig.params.iter().zip(&b.vals).any(|(p, v)| p.name == "dir" && v.is_some()) { Some(self.direction(line, b, "dir", Vec3::Z)?) } else { None };
                let s = self.gather(line, f, b, None, Of::Faces)?;
                if !(0.0..=1.0).contains(&k) { return err(line, format!("k is {}", num(k)), "from 0 to 1"); }
                let p = match &s { Some(s) => s.points(&c), None if name == "relax" => (0..c.points.len() as u32).collect(), None => return need("faces", "f.flatten(bottom)") };
                told(line, if name == "relax" { c.relax(&p, k) } else { c.flatten(&p, dir) })?;
                done(c, s.unwrap_or_else(|| f.last.clone()))
            }
            "finer" => { if c.faces.len() > 5000 { return err(line, "the form has many faces already", "make only a part finer, with loop"); } self.charge(line, 32 * c.faces.len())?; told(line, c.finer())?; Ok(whole(c)) }
            "symmetric" => {
                match b.take("normal") {
                    Some(Value::Bool(false)) => { c.mirror = None; return done(c, f.last.clone()); }
                    None | Some(Value::Bool(true)) => told(line, c.symmetric(Vec3::ZERO, Vec3::X))?,
                    Some(v) => { let n = self.point(line, v, "the direction")?; let at = self.opt_point(line, b, "at", Vec3::ZERO)?; told(line, c.symmetric(at, n))? }
                }
                Ok(whole(c))
            }
            "at" | "rotate" | "scale" => self.moved_form(line, name, f, c, b),
            "mirror" => {
                let n = self.direction(line, b, "normal", Vec3::X)?;
                let at = self.opt_point(line, b, "at", Vec3::ZERO)?;
                let Some(t) = Transform::mirror(at, n) else { return err(line, "the mirror has no direction", "use X, Y, Z or [x,y,z]") };
                done(c.moved(&t), f.last.clone())
            }
            "union" => {
                for v in std::mem::take(&mut b.rest) { let Value::Form(o) = v else { return err(line, format!("a form cannot be joined with {}", self.what(&v)), "make it a body first: f.solid()") }; self.charge(line, o.cage.faces.len())?; c.add(&o.cage); }
                if c.across().is_none() { c.mirror = None; }
                Ok(whole(c))
            }
            "solid" | "surface" => {
                let n = told(line, c.check())?;
                if name == "solid" && !n.closed() {
                    let r = told(line, c.openings())?;
                    let at = r.first().map_or(Vec3::ZERO, |r| c.middle(r));
                    return err(line, format!("the form is open around {}", point(at)), "close it with f.fill(), or take f.surface() and thicken it");
                }
                if name == "surface" && n.closed() { return err(line, "the form is closed", "take f.solid()"); }
                self.body(line, Op::Form(Arc::new(c)))
            }
            "faces" | "edges" | "points" => {
                let of = match name { "faces" => Of::Faces, "edges" => Of::Edges, _ => Of::Points };
                let bits = match self.gather(line, f, b, Some(of), of)? { Some(s) => s, None => self.one_choice(line, f, &Sel::Word(Word::All), Some(of), of)? };
                Ok(Value::Bits(Arc::new(Chosen { form: f.clone(), bits })))
            }
            "box" => { let b = told(line, c.extent())?; self.list(line, vec![Value::vec3(b.min), Value::vec3(b.max)]) }
            "size" => Ok(Value::vec3(told(line, c.extent())?.size())),
            _ => err(line, format!("internal error: `{name}` is not implemented for forms"), "report this script as a bug"),
        }
    }

    /// All of it, or the parts that are named.
    fn moved_form(&mut self, line: u32, name: &str, f: &Arc<Form>, mut c: Cage, b: &mut Bound) -> Ev<Value> {
        let reach = if name == "at" { self.opt_num(line, b, "reach")?.unwrap_or(0.0) } else { 0.0 };
        let s = self.gather(line, f, b, None, Of::Faces)?;
        if s.is_none() && reach != 0.0 { return err(line, "reach needs something that is moved", "f.at([0,0,5],near(0,0,20),reach=15)"); }
        let points = s.as_ref().map(|s| s.points(&c));
        let own = |e: &mut Self, b: &mut Bound| -> Ev<Vec3> { let d = points.as_ref().map_or(Vec3::ZERO, |p| c.middle(p)); e.opt_point(line, b, "at", d) };
        let gone = || Halt::Diag(Diag::new(line, "the move makes the form degenerate").fix("use smaller numbers"));
        let whole_by = |c: &Cage, t: &Transform| Value::Form(Arc::new(Form { cage: c.moved(t), last: f.last.clone() }));
        match name {
            "at" => {
                if points.is_none() && let Some(Value::List(l)) = &b.vals[0] && !l.items.is_empty() && l.items.iter().all(|v| matches!(v, Value::List(_))) {
                    let l = l.clone();
                    let z = self.num_or(line, b, "z", 0.0)?;
                    let mut out = vec![];
                    for p in &l.items { let p = self.point(line, p.clone(), "a point")? + Vec3::Z * z; self.charge(line, c.faces.len())?; out.push(whole_by(&c, &Transform::translation(p))); }
                    return self.list(line, out);
                }
                let d = self.coordinates(line, b)?;
                let Some(p) = points else { return Ok(whole_by(&c, &Transform::translation(d))) };
                told(line, c.shift(&p, reach, &|q| q + d))?;
            }
            "rotate" => {
                let ax = self.direction(line, b, "axis", Vec3::Z)?;
                let deg = self.num_or(line, b, "deg", 0.0)?;
                let at = own(self, b)?;
                let t = self.turn(line, at, ax, deg)?;
                let Some(p) = points else { return Ok(whole_by(&c, &t)) };
                told(line, c.shift(&p, 0.0, &|q| t.point(q)))?;
            }
            _ => {
                let at = own(self, b)?;
                let v = b.take("k").unwrap_or(Value::None);
                let k = match self.settle(line, v)? { v @ Value::List(_) => self.point(line, v, "k")?, v => Vec3::new(1.0, 1.0, 1.0) * self.number(line, v, "k")? };
                let flat = points.is_some();
                if [k.x, k.y, k.z].iter().any(|x| *x < 0.0 || *x == 0.0 && !flat) { return err(line, format!("the factor is {}", point(k)), "use more than 0"); }
                let p = points.unwrap_or_else(|| (0..c.points.len() as u32).collect());
                let on = |q: Vec3| { let d = q - at; at + Vec3::new(d.x * k.x, d.y * k.y, d.z * k.z) };
                if flat { told(line, c.shift(&p, 0.0, &on))?; } else { for q in &mut c.points { *q = on(*q); } if let Some(m) = &mut c.mirror { m.at = on(m.at); } if c.across().is_none() { c.mirror = None; } }
            }
        }
        if c.points.iter().any(|p| !p.is_finite() || p.norm() > 1e6) { return Err(gone()); }
        Ok(Value::Form(Arc::new(Form { cage: c, last: s.unwrap_or_else(|| f.last.clone()) })))
    }

    pub fn show_form(&mut self, line: u32, f: &Form) -> Ev<String> {
        let c = &f.cage;
        let n = told(line, c.check())?;
        let b = told(line, c.extent())?;
        let s = |n: usize, w: &str| format!("{n} {w}{}", if n == 1 { "" } else { "s" });
        Ok(format!("form, {}, {}, soft box {}..{}, {}{}", s(c.faces.len(), "face"), s(c.points.len(), "point"), point(b.min), point(b.max), if n.closed() { "closed" } else { "open" }, if c.mirror.is_some() { ", symmetric" } else { "" }))
    }
    pub fn show_bits(&self, b: &Chosen) -> String {
        let c = &b.form.cage;
        let at: Vec<Vec3> = match &b.bits { Bits::Faces(v) => v.iter().map(|f| c.center(*f)).collect(), Bits::Edges(v) => v.iter().map(|e| c.points[e.0 as usize].lerp(c.points[e.1 as usize], 0.5)).collect(), Bits::Points(v) => v.iter().map(|p| c.points[*p as usize]).collect() };
        format!("{} {} at {}{}", at.len(), if at.len() == 1 { b.bits.of().word().trim_end_matches('s') } else { b.bits.of().word() }, at.iter().take(6).map(|p| point(*p)).collect::<Vec<_>>().join(", "), if at.len() > 6 { ", ..." } else { "" })
    }
    pub fn bits_word(&mut self, line: u32, name: &str, b: &Chosen) -> Ev<Value> {
        let c = &b.form.cage;
        match name { "count" => Ok(Value::Num(b.bits.count() as f64)), "center" => Ok(Value::vec3(c.middle(&b.bits.points(c)))), _ => err(line, format!("internal error: `{name}` is not implemented for parts of forms"), "report this script as a bug") }
    }
}

/// Places along an edge count from its lower, left or front end.
fn axis_start(c: &Cage, e: Edge) -> bool {
    let d = c.points[e.1 as usize] - c.points[e.0 as usize];
    let k = (0..3).max_by(|a, b| (axis(d, *a).abs() + if *a == 2 { 1e-9 } else { 0.0 }).total_cmp(&axis(d, *b).abs())).unwrap_or(0);
    axis(d, k) >= 0.0
}
