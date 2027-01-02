//! A line that a surface runs through: edges in a row with the faces beside them, or a path. It is walked by its length, from 0 to 1.
use crate::body::Body;
use crate::fail::{Explain, Res};
use crate::geom::{Curve, Even};
use crate::grow::{place, say};
use crate::join::bends;
use crate::measure::Skin;
use crate::patch::{Beside, GAP, Rim, turn_back};
use kern_math::{Vec2, Vec3};
use kern_script::kernel::{Join, KernelError, Line, Rail};
use std::sync::Arc;

const WHAT: &str = "the surface cannot follow this line";
/// Pieces that turn by more than this where they meet make a corner.
const CORNER: f64 = 0.01;

/// The face beside a place: the way out of it, and how it lies there.
pub struct Edge { pub out: Vec3, pub n: Vec3, form: [Vec3; 6] }
impl Edge {
    /// How far it leaves its tangent plane towards `n`, twice, for a step `x`.
    pub fn bends(&self, x: Vec3) -> f64 { bends(&self.form, self.n, x).unwrap_or(0.0) }
}

/// A place on the line: where it is, the way it goes on, how it bends, and what lies beside it.
pub struct Place { pub p: Vec3, pub t: Vec3, pub k: Vec3, pub beside: Option<Edge> }

pub struct Track {
    pub rims: Vec<Rim>, even: Vec<Even>, /** The length up to each piece, and all of it. */ upto: Vec<f64>,
    pub ring: bool, /** Where a ring begins, as a part of its length. */ shift: f64,
    /// The two sides of an edge between two faces, of which one has to be chosen.
    other: Vec<Option<Beside>>,
    pub join: Join, pub full: f64,
}

impl Track {
    pub fn new(r: &Rail<'_, Body>) -> Res<Self> {
        if !(r.full > 0.0) { return Err(KernelError::failed("the strength has to be more than zero")); }
        let mut rims = vec![];
        let mut other = vec![];
        match r.line {
            Line::Edges(b, edges) => {
                if edges.is_empty() { return Err(KernelError::failed("no edge is left")); }
                let mut edges = edges.to_vec();
                edges.sort_unstable();
                edges.dedup();
                let real = edges.iter().map(|e| b.parts.edges.get(*e).because("internal error: no such edge")).collect::<Res<Vec<_>>>()?;
                let curves = real.iter().map(|e| Curve::of(&e.edge).because(WHAT)).collect::<Res<Vec<_>>>()?;
                let v = crate::ruled::chains(&curves)?;
                let [(run, _)] = &v[..] else { return Err(KernelError::failed("the edges are not in one row").hint("choose edges that go on into each other")) };
                let mut skins: Vec<Option<Arc<Skin>>> = vec![None; b.parts.faces.len()];
                for (i, back) in run {
                    let e = real[*i];
                    let mut sides = vec![];
                    for s in &e.sides {
                        let skin = match &skins[s.face] { Some(s) => s.clone(), None => { let k = Arc::new(Skin::of(&b.parts.faces[s.face])?); skins[s.face] = Some(k.clone()); k } };
                        sides.push(Beside { skin, edge: e.edge.clone(), reversed: s.reversed });
                    }
                    // First the faces on the left of the walk, then those on the right.
                    let left = sides.iter().position(|s| s.reversed == *back).unwrap_or(0);
                    let mut side = Some(sides.remove(left));
                    let mut two = sides.pop();
                    if r.join == Join::Touch && two.is_some() { (side, two) = (None, None); }
                    let mut rim = Rim::new(curves[*i].clone(), side);
                    rim.rev = *back;
                    rims.push(rim);
                    other.push(two);
                }
            }
            Line::Path(p) => {
                if r.join != Join::Touch { return Err(KernelError::failed("there is no surface beside a line that it could go over into").hint("choose an edge of a surface instead, or let it only touch the line")); }
                for c in crate::skin::curves(p)? {
                    let mut rim = Rim::new(c, None);
                    if let Some(last) = rims.last().map(|r: &Rim| r.at(1.0)) { rim.rev = last.dist(rim.at(1.0)) < last.dist(rim.at(0.0)); }
                    rims.push(rim);
                    other.push(None);
                }
            }
        }
        let mut t = Self { rims, even: vec![], upto: vec![], ring: false, shift: 0.0, other, join: r.join, full: r.full };
        t.measure();
        let long = t.len();
        if !(long > 1e-6) { return Err(KernelError::failed("the line has no length")); }
        t.ring = t.rims[0].at(0.0).dist(t.rims[t.rims.len() - 1].at(1.0)) < GAP && long > 4.0 * GAP;
        Ok(t)
    }

    /// A line of curves that follow each other, with nothing beside them.
    pub fn of(curves: Vec<Curve>) -> Res<Self> {
        let mut rims: Vec<Rim> = vec![];
        for c in curves {
            let mut rim = Rim::new(c, None);
            if let Some(last) = rims.last().map(|r| r.at(1.0)) { rim.rev = last.dist(rim.at(1.0)) < last.dist(rim.at(0.0)); }
            rims.push(rim);
        }
        if rims.is_empty() { return Err(KernelError::failed("the line has no length")); }
        let other = rims.iter().map(|_| None).collect();
        let mut t = Self { rims, even: vec![], upto: vec![], ring: false, shift: 0.0, other, join: Join::Touch, full: 1.0 };
        t.measure();
        if !(t.len() > 1e-6) { return Err(KernelError::failed("the line has no length")); }
        t.ring = t.rims[0].at(0.0).dist(t.rims[t.rims.len() - 1].at(1.0)) < GAP && t.len() > 4.0 * GAP;
        Ok(t)
    }

    fn measure(&mut self) {
        self.even = self.rims.iter().map(|r| r.c.even()).collect();
        self.upto = vec![0.0];
        for e in &self.even { self.upto.push(self.upto[self.upto.len() - 1] + e.all()); }
    }

    pub fn len(&self) -> f64 { self.upto[self.upto.len() - 1] }
    /// The same line walked the other way.
    pub fn turn(&mut self) { turn_back(&mut self.rims); self.other.reverse(); self.shift = (1.0 - self.shift).rem_euclid(1.0); self.measure(); }
    pub fn begin(&mut self, shift: f64) { self.shift = shift.rem_euclid(1.0); }
    pub fn start(&self) -> f64 { self.shift }
    /// Whether every piece has a face beside it.
    pub fn sided(&self) -> bool { self.rims.iter().all(|r| r.side.is_some()) }

    /// Of two faces at an edge of a solid the one is followed that goes on more nearly to `to`.
    pub fn choose(&mut self, to: impl Fn(f64) -> Vec3) {
        if self.other.iter().all(Option::is_none) { return; }
        let mut sum = [0.0; 2];
        for k in 0..2 {
            if k == 1 { for (r, o) in self.rims.iter_mut().zip(&mut self.other) { if o.is_some() { std::mem::swap(&mut r.side, o); } } }
            for i in 0..32 { let s = (f64::from(i) + 0.5) / 32.0; let a = self.at(s, s); if let (Some(e), Some(d)) = (&a.beside, (to(s) - a.p).normalized()) { sum[k] += e.out.dot(d); } }
        }
        if sum[0] >= sum[1] { for (r, o) in self.rims.iter_mut().zip(&mut self.other) { if o.is_some() { std::mem::swap(&mut r.side, o); } } }
    }

    /// The piece at a part of the walk and the length into it. At a joint it is the one towards `lean`.
    fn find(&self, s: f64, lean: f64) -> (usize, f64) {
        let l = self.len();
        let wrap = |x: f64| if self.ring { (x + self.shift).rem_euclid(1.0) } else { x };
        let near = wrap(s + (lean - s).clamp(-1e-7, 1e-7)).clamp(0.0, 1.0) * l;
        let k = self.upto[1..self.upto.len() - 1].partition_point(|x| *x <= near);
        let mut x = wrap(s) * l;
        // Just over the start of a ring.
        if self.ring { if x - near > 0.5 * l { x -= l; } else if near - x > 0.5 * l { x += l; } }
        (k, (x - self.upto[k]).clamp(0.0, self.upto[k + 1] - self.upto[k]))
    }

    /// The parameter of a piece at a part of the walk.
    fn own(&self, s: f64, lean: f64) -> (usize, f64) {
        let (k, x) = self.find(s, lean);
        let (r, e) = (&self.rims[k], &self.even[k]);
        (k, e.at(&r.c, if r.rev { e.all() - x } else { x }))
    }

    pub fn d0(&self, s: f64) -> Vec3 { let (k, t) = self.own(s, s); self.rims[k].c.d0(t) }

    /// Everything about a place. `lean` tells which piece is meant at a corner.
    pub fn at(&self, s: f64, lean: f64) -> Place {
        let (k, t) = self.own(s, lean);
        let r = &self.rims[k];
        let (p, d) = r.c.d1(t);
        let t1 = (if r.rev { -d } else { d }).normalized().unwrap_or(Vec3::ZERO);
        let bend = r.c.d2(t).map_or(Vec3::ZERO, |(_, d, dd)| (dd - t1 * dd.dot(t1)) / d.norm2());
        let beside = r.side.as_ref().and_then(|e| {
            let uv = if e.skin.surf.is_plane() { place(&e.skin.surf, p, Vec2::ZERO) } else { e.skin.uv_at(&e.edge, e.reversed, t)? };
            let n = e.skin.normal(uv.x, uv.y)?;
            Some(Edge { out: (if e.reversed { -d } else { d }).cross(n).normalized()?, n, form: e.skin.surf.bent(uv.x, uv.y) })
        });
        Place { p, t: t1, k: bend, beside }
    }

    /// The part of the walk for a parameter of one of its pieces.
    pub fn part(&self, k: usize, t: f64) -> f64 {
        let (r, e) = (&self.rims[k], &self.even[k]);
        let x = e.to(&r.c, t);
        let s = (self.upto[k] + if r.rev { e.all() - x } else { x }) / self.len();
        if self.ring { let s = s - self.shift; if s < 0.0 { s + 1.0 } else { s } } else { s }
    }

    /// Where its pieces meet, and whether there is a corner. A ring has one at its start too, if there is one.
    pub fn joints(&self) -> Vec<(f64, bool)> {
        let n = self.rims.len();
        (if self.ring { 0 } else { 1 }..n).map(|k| {
            let (a, b) = (&self.rims[(k + n - 1) % n], &self.rims[k]);
            let way = |r: &Rim, s: f64| r.c.d1(r.own(s)).1 * if r.rev { -1.0 } else { 1.0 };
            let s = self.upto[k] / self.len();
            (if self.ring { (s - self.shift).rem_euclid(1.0) } else { s }, way(a, 1.0).angle(way(b, 0.0)) > CORNER || self.creased(k))
        }).collect()
    }

    /// Whether the faces beside two pieces meet with a kink. `k` is the later piece.
    fn creased(&self, k: usize) -> bool {
        if self.join == Join::Touch { return false; }
        let n = self.rims.len();
        let look = |r: &Rim, at: f64| { let e = r.side.as_ref()?; let t = r.own(at); let uv = if e.skin.surf.is_plane() { place(&e.skin.surf, r.c.d0(t), Vec2::ZERO) } else { e.skin.uv_at(&e.edge, e.reversed, t)? }; e.skin.normal(uv.x, uv.y) };
        look(&self.rims[(k + n - 1) % n], 1.0).zip(look(&self.rims[k], 0.0)).is_some_and(|(a, b)| a.angle(b) > CORNER)
    }

    /// Places inside its pieces where the curves themselves are less smooth. None if there are a great many: a fit finds them.
    pub fn breaks(&self) -> Vec<f64> {
        let v: Vec<f64> = self.rims.iter().enumerate().flat_map(|(k, r)| { let b = r.c.breaks(); b[1..b.len() - 1].iter().map(|t| self.part(k, *t)).collect::<Vec<_>>() }).collect();
        if v.len() > 24 { vec![] } else { v }
    }

    /// The pieces between two parts of the walk, in its order.
    pub fn cut(&self, a: f64, b: f64) -> Res<Vec<(usize, Rim)>> {
        let mut at: Vec<f64> = vec![a, b];
        for (s, _) in self.joints() { for s in [s, s + 1.0] { if s > a + 1e-9 && s < b - 1e-9 { at.push(s); } } }
        at.sort_by(f64::total_cmp);
        at.windows(2).map(|w| {
            let m = 0.5 * (w[0] + w[1]);
            let ((k, p), (_, q)) = (self.own(w[0], m), self.own(w[1], m));
            let r = &self.rims[k];
            let (lo, hi) = if r.rev { (q, p) } else { (p, q) };
            // A whole circle that begins somewhere else goes on over its end.
            let mut c = Curve::new(r.c.standing().because(WHAT)?, None, lo, hi);
            if !(hi > lo) { return Err(KernelError::failed(format!("the line turns back at {}", say(r.c.d0(lo))))); }
            (c.a, c.b) = (lo, hi);
            let mut x = Rim::new(c, None);
            x.rev = r.rev;
            Ok((k, x))
        }).collect()
    }
}
