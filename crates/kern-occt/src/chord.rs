//! Long outlines cut short. A comb of two hundred teeth has one flat side with eight hundred edges, and one more groove takes part in
//! work on all of them. Where a run of these edges lies away from the tools, one straight edge between its two ends stands for it
//! meanwhile. Close to the tools the face is the very same one as before, so what comes out there is as well. Then the run is put back.
use crate::again::{Key, again};
use crate::body::children;
use crate::fail::{Explain, Res};
use crate::geom::{Curve, CurveKind, Surf};
use crate::profile::{close, hedge, line};
use kern_math::{Aabb3, Vec2, Vec3};
use occt_topo::{Builder, Edge, Orientation, Shape, ShapeEnum, Vertex, top_exp};
use occt_bop::ShapeKey;
use std::collections::HashMap;
use std::sync::Arc;

/// Shorter loops are not worth it.
const LONG: usize = 24;
/// A run of fewer edges stays as it is, and with more pieces than this nothing is gained.
const RUN: usize = 3;
const MOST: usize = 40;

/// An edge that stands for others: those, in the order and in the direction in which the loop goes through them when it goes along this one.
pub struct Chord { pub edge: Edge, pub run: Vec<Shape> }

#[derive(Clone, Copy)]
struct Rect { lo: Vec2, hi: Vec2 }
impl Rect {
    const NONE: Self = Self { lo: Vec2::new(f64::INFINITY, f64::INFINITY), hi: Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY) };
    fn with(self, p: Vec2) -> Self { Self { lo: Vec2::new(self.lo.x.min(p.x), self.lo.y.min(p.y)), hi: Vec2::new(self.hi.x.max(p.x), self.hi.y.max(p.y)) } }
    fn grown(self, d: f64) -> Self { let d = Vec2::new(d, d); Self { lo: self.lo - d, hi: self.hi + d } }
    fn meets(&self, o: &Self) -> bool { self.lo.x <= o.hi.x && o.lo.x <= self.hi.x && self.lo.y <= o.hi.y && o.lo.y <= self.hi.y }
    fn corners(&self) -> [Vec2; 4] { [self.lo, Vec2::new(self.hi.x, self.lo.y), self.hi, Vec2::new(self.lo.x, self.hi.y)] }
    /// Whether a straight line comes into it.
    fn hit(&self, a: Vec2, b: Vec2) -> bool {
        if !self.meets(&Self::NONE.with(a).with(b)) { return false; }
        let d = b - a;
        let side = self.corners().map(|c| d.x * (c.y - a.y) - d.y * (c.x - a.x));
        !(side.iter().all(|s| *s > 0.0) || side.iter().all(|s| *s < 0.0))
    }
    fn middle(&self) -> Vec2 { (self.lo + self.hi) * 0.5 }
}

/// How far a point is from a straight line between two others.
fn away(p: Vec2, a: Vec2, b: Vec2) -> f64 { let d = b - a; let t = ((p - a).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0); (p - (a + d * t)).norm() }
fn crossing(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let side = |p: Vec2, q: Vec2, r: Vec2| (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0
}

/// One edge of a loop, seen in its plane.
struct Bit { shape: Shape, from: Vertex, a: Vec2, b: Vec2, room: Rect, line: bool, /** Close to a tool, or both of its faces take part. */ near: bool }

#[derive(Clone, Copy, PartialEq)]
enum Piece { One(usize), /** So many from here on. */ Run(usize, usize) }

struct Loop<'a> { bits: &'a [Bit], tools: &'a [Rect], others: &'a [Rect], hair: f64 }
impl Loop<'_> {
    fn at(&self, i: usize) -> &Bit { &self.bits[i % self.bits.len()] }
    fn ends(&self, p: Piece) -> (Vec2, Vec2) { match p { Piece::One(i) => (self.at(i).a, self.at(i).b), Piece::Run(i, n) => (self.at(i).a, self.at(i + n).a) } }

    /// Whether the face stays the same close to the tools with a straight line instead of these edges.
    fn fits(&self, i: usize, n: usize) -> bool {
        let (a, b) = (self.at(i).a, self.at(i + n).a);
        if (b - a).norm() < 100.0 * self.hair + 1e-3 || self.tools.iter().any(|t| t.hit(a, b)) { return false; }
        self.tools.iter().all(|t| {
            // (no edge of the run comes into the box, so it does not matter which point of it is asked)
            let p = t.middle();
            let mut inside = false;
            let mut over = |q: Vec2, r: Vec2| if (q.y > p.y) != (r.y > p.y) && p.x < q.x + (p.y - q.y) / (r.y - q.y) * (r.x - q.x) { inside = !inside; };
            for k in i..i + n { over(self.at(k).a, self.at(k).b); }
            over(b, a);
            !inside
        })
    }
    fn split(&self, i: usize, n: usize, out: &mut Vec<Piece>) {
        if n < RUN { out.extend((i..i + n).map(|k| Piece::One(k % self.bits.len()))); }
        else if self.fits(i, n) { out.push(Piece::Run(i % self.bits.len(), n)); }
        else { self.split(i, n / 2, out); self.split(i + n / 2, n - n / 2, out); }
    }
    /// Whether a straight line runs free of another piece, and comes together with it at an end they have in common only.
    fn free(&self, p: Piece, q: Piece) -> bool {
        let ((a, b), (c, d)) = (self.ends(p), self.ends(q));
        let gap = 10.0 * self.hair + 1e-6;
        if let Piece::One(i) = q && !self.at(i).line { return !self.at(i).room.grown(gap).hit(a, b); }
        let same = |x: Vec2, y: Vec2| (x - y).norm() <= gap;
        match (same(a, c), same(a, d), same(b, c), same(b, d)) {
            (true, _, _, false) => away(d, a, b) > gap && away(b, c, d) > gap,
            (false, _, _, true) => away(c, a, b) > gap && away(a, c, d) > gap,
            (_, true, false, _) => away(c, a, b) > gap && away(b, c, d) > gap,
            (_, false, true, _) => away(d, a, b) > gap && away(a, c, d) > gap,
            (false, false, false, false) => !crossing(a, b, c, d) && away(a, c, d) > gap && away(b, c, d) > gap && away(c, a, b) > gap && away(d, a, b) > gap,
            _ => false,
        }
    }

    fn short(&self) -> Option<Vec<Piece>> {
        let n = self.bits.len();
        let first = self.bits.iter().position(|b| b.near).unwrap_or(0);
        let mut v = vec![];
        let mut i = first;
        while i < first + n {
            if self.at(i).near { v.push(Piece::One(i % n)); i += 1; continue; }
            let m = (i..first + n).take_while(|k| !self.at(*k).near).count();
            if m == n { self.split(i, n / 2, &mut v); self.split(i + n / 2, n - n / 2, &mut v); } else { self.split(i, m, &mut v); }
            i += m;
        }
        // none may meet another one, or what else is near
        loop {
            if v.len() > MOST { return None; }
            let bad = v.iter().enumerate().position(|(i, p)| matches!(p, Piece::Run(..)) && {
                let (a, b) = self.ends(*p);
                self.others.iter().any(|o| o.hit(a, b)) || v.iter().enumerate().any(|(j, q)| i != j && !self.free(*p, *q))
            });
            let Some(k) = bad else { break };
            let Piece::Run(i, m) = v[k] else { return None };
            let mut w = vec![];
            self.split(i, m / 2, &mut w);
            self.split(i + m / 2, m - m / 2, &mut w);
            v.splice(k..=k, w);
        }
        (v.len() >= 3 && 2 * v.len() < n).then_some(v)
    }
}

fn flat(s: &Surf, p: Vec3) -> Vec2 { let d = p - s.at.o; Vec2::new(d.dot(s.at.x), d.dot(s.at.y)) }
fn shadow(s: &Surf, b: &Aabb3) -> Rect { (0..8).fold(Rect::NONE, |r, i| r.with(flat(s, Vec3::new(if i & 1 == 0 { b.min.x } else { b.max.x }, if i & 2 == 0 { b.min.y } else { b.max.y }, if i & 4 == 0 { b.min.z } else { b.max.z })))) }

/// Each edge after the one that it goes on from, if that is plain: in a wire they may lie in any order.
fn in_a_row(l: &mut Vec<Bit>) {
    let from: HashMap<ShapeKey, usize> = l.iter().enumerate().map(|(i, b)| (ShapeKey(b.from.as_shape().clone()), i)).collect();
    if from.len() < l.len() { return; }
    let mut order = vec![0];
    while let Some(k) = order.last() && order.len() <= l.len() {
        let to = top_exp::vertices(&Edge::from_shape_unchecked(l[*k].shape.clone()), true).1;
        match from.get(&ShapeKey(to.as_shape().clone())) { Some(0) | None => break, Some(n) => order.push(*n) }
    }
    if order.len() != l.len() { return; }
    let mut all: Vec<Option<Bit>> = l.drain(..).map(Some).collect();
    l.extend(order.into_iter().filter_map(|i| all[i].take()));
}

/// The loops `wires` of a flat face with straight edges for what is long and far from the boxes. `held` tells which edges have to stay.
/// None if that is not worth it or not plain.
pub fn short(s: &Surf, wires: &[Shape], boxes: &[Aabb3], hair: f64, held: &dyn Fn(&Shape) -> bool) -> Res<Option<(Vec<Shape>, Vec<Chord>)>> {
    let edges: Vec<Vec<Shape>> = wires.iter().map(children).collect();
    if edges.iter().all(|e| e.len() < LONG) { return Ok(None); }
    let tools: Vec<Rect> = boxes.iter().map(|b| shadow(s, b).grown(2.0 * hair)).collect();
    let mut loops: Vec<Vec<Bit>> = vec![];
    for l in &edges {
        let mut bits: Vec<Bit> = Vec::with_capacity(l.len());
        for e in l {
            if e.shape_type() != ShapeEnum::Edge { return Ok(None); }
            let edge = Edge::from_shape_unchecked(e.clone());
            let back = match e.orientation() { Orientation::Forward => false, Orientation::Reversed => true, _ => return Ok(None) };
            let (v, w) = top_exp::vertices(&edge, false);
            let (v, w) = if back { (w, v) } else { (v, w) };
            let Some(c) = Curve::of(&edge) else { return Ok(None) };
            if v.is_null() || w.is_null() { return Ok(None); }
            let (p, q) = (flat(s, c.d0(c.a)), flat(s, c.d0(c.b)));
            let line = matches!(c.kind, CurveKind::Line { .. });
            let room = if line { Rect::NONE.with(p).with(q) } else { shadow(s, &c.bounds()) };
            let other = matches!(c.kind, CurveKind::Other);
            bits.push(Bit { shape: e.clone(), from: v, a: if back { q } else { p }, b: if back { p } else { q }, near: other || l.len() < LONG || tools.iter().any(|t| t.meets(&room)) || held(e), room, line });
        }
        loops.push(bits);
    }
    for l in loops.iter_mut().filter(|l| l.len() >= LONG) { in_a_row(l); }
    let (mut out, mut chords) = (vec![], vec![]);
    for (i, bits) in loops.iter().enumerate() {
        // each goes on where the one before ends
        let n = bits.len();
        let gap = 10.0 * hair + 1e-6;
        let row = n >= LONG && (0..n).all(|k| { let (b, c) = (&bits[k], &bits[(k + 1) % n]); (b.b - c.a).norm() <= gap && top_exp::vertices(&Edge::from_shape_unchecked(b.shape.clone()), true).1.as_shape().is_same(c.from.as_shape()) });
        if !row { out.push(wires[i].clone()); continue; }
        let others: Vec<Rect> = loops.iter().enumerate().filter(|l| l.0 != i).flat_map(|l| l.1).map(|b| b.room.grown(gap)).collect();
        let Some(v) = (Loop { bits, tools: &tools, others: &others, hair }).short() else { out.push(wires[i].clone()); continue };
        let mut made = vec![];
        for p in v {
            match p {
                Piece::One(k) => made.push(Edge::from_shape_unchecked(bits[k].shape.clone())),
                Piece::Run(k, m) => {
                    let (v, w) = (&bits[k].from, &bits[(k + m) % n].from);
                    let edge = stand_in(v, w)?;
                    made.push(edge.clone());
                    chords.push(Chord { edge, run: (k..k + m).map(|j| bits[j % n].shape.clone()).collect() });
                }
            }
        }
        out.push(close(&made)?.into_shape());
    }
    Ok((!chords.is_empty()).then_some((out, chords)))
}

/// A straight edge between two corners, the same one each time.
fn stand_in(v: &Vertex, w: &Vertex) -> Res<Edge> {
    let (v, w) = (v.oriented(Orientation::Forward), w.oriented(Orientation::Forward));
    let mut k = Key::new("stands in", 0);
    for v in [&v, &w] { k.hold(v.as_shape()); }
    again(k, |_| 1, || {
        let at = |v: &Vertex| { let p = occt_topo::brep::tool::pnt(v); Vec3::new(p.x(), p.y(), p.z()) };
        let (p, q) = (at(&v), at(&w));
        hedge(&Arc::new(line(p, q)?), &v, &w, 0.0, p.dist(q))
    })
}

/// A loop with the runs in it again.
pub fn long(w: &Shape, chords: &[&Chord]) -> Res<Shape> {
    let edges = children(w);
    if !edges.iter().any(|e| chords.iter().any(|c| c.edge.as_shape().is_same(e))) { return Ok(w.clone()); }
    let out = Builder.make_wire();
    let add = |e: &Shape| Builder.add(out.as_shape(), e).because("an outline cannot be put back");
    for e in &edges {
        match chords.iter().find(|c| c.edge.as_shape().is_same(e)) {
            None => add(e)?,
            Some(c) if e.orientation() == Orientation::Forward => for r in &c.run { add(r)?; },
            Some(c) => for r in c.run.iter().rev() { add(&r.reversed())?; },
        }
    }
    out.as_shape().set_closed(true);
    Ok(out.into_shape())
}
