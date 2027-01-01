//! How large a ball can be that rolls along an edge, before a round is built at all.
//!
//! Where the ball touches a face that is narrower there than the ball itself, as the face around a rounded corner may be, the round would
//! fold over itself. And where it touches a face beyond its end, there is nothing to stand on. Both are seen from a few places along the
//! edge in milliseconds. Building a round only to find it folded takes a second in a part of some size.
use crate::body::Body;
use crate::geom::{Curve, SurfKind};
use crate::grow::place;
use crate::measure::Skin;
use kern_math::{Vec2, Vec3};
use kern_script::kernel::Bend;
use occt_classify::brep_class::FaceClassifier;
use std::cell::RefCell;

/// Places along an edge.
const PLACES: usize = 24;
/// The ball grows to its size in so many steps, as a large one alone may find another part of a face.
const STEPS: usize = 8;

/// A place on the edge: the point, the way along it, out of both faces, and where on them it is.
struct Spot { p: Vec3, t: Vec3, out: [Vec3; 2], uv: [Vec2; 2] }

/// A ball between both faces: its centre, where on them it touches, and how large it is.
#[derive(Clone, Copy)]
struct Ball { c: Vec3, uv: [Vec2; 2], r: f64 }

/// An edge with both of its faces.
pub struct Room { skins: [Skin; 2], borders: [RefCell<FaceClassifier>; 2], spots: Vec<Spot>, /** On which side of the faces the ball lies. */ side: f64 }

impl Room {
    /// Nothing for a smooth edge, and where the faces do not say enough.
    pub fn of(b: &Body, edge: usize) -> Option<Self> {
        let info = b.edges().ok()?.get(edge)?;
        let side = match info.bend { Bend::Convex => -1.0, Bend::Concave => 1.0, _ => return None };
        let (e, sides) = (b.edge(edge).ok()?, &b.parts.edges.get(edge)?.sides);
        let [s, t] = &sides[..] else { return None };
        let skins = [Skin::of(&b.parts.faces[s.face]).ok()?, Skin::of(&b.parts.faces[t.face]).ok()?];
        let c = Curve::of(e)?;
        let spots = (0..=PLACES).map(|i| {
            // (the very end may be the tip of a face)
            let at = c.a + (c.b - c.a) * (i as f64 / PLACES as f64).clamp(1e-3, 1.0 - 1e-3);
            let (p, d) = c.d1(at);
            let uv = [(s, 0), (t, 1)].map(|(s, k)| skins[k].uv_at(e, s.reversed, at).map(|q| if matches!(skins[k].surf.kind, SurfKind::Plane) { place(&skins[k].surf, p, q) } else { q }));
            let uv = [uv[0]?, uv[1]?];
            let out = [skins[0].normal(uv[0].x, uv[0].y)?, skins[1].normal(uv[1].x, uv[1].y)?];
            Some(Spot { p, t: d.normalized()?, out, uv })
        }).collect::<Option<Vec<_>>>()?;
        Some(Self { skins, borders: Default::default(), spots, side })
    }

    /// Whether one of the two faces has no plain form.
    pub fn free(b: &Body, edge: usize) -> bool { b.parts.edges.get(edge).is_some_and(|e| e.sides.iter().any(|s| !crate::measure::elementary(&b.parts.faces[s.face]))) }

    /// The ball of this size in the plane across the edge.
    fn ball(&self, s: &Spot, r: f64, from: Ball) -> Option<Ball> {
        let way = (s.out[0] + s.out[1]).normalized()?;
        let x = (way - s.t * way.dot(s.t)).normalized()?;
        let y = s.t.cross(x);
        let want = self.side * r;
        let Ball { mut c, mut uv, r: before } = from;
        // (as if both faces were flat)
        c += x * ((want - self.side * before) / x.dot(s.out[0]).max(0.05));
        for _ in 0..30 {
            let mut lines = [(0.0, 0.0, 0.0); 2];
            for k in 0..2 {
                let surf = &self.skins[k].surf;
                uv[k] = place(surf, c, uv[k]);
                let n = self.skins[k].normal(uv[k].x, uv[k].y)?;
                lines[k] = (n.dot(x), n.dot(y), want - (c - surf.d0(uv[k].x, uv[k].y)).dot(n));
            }
            let [(a, b, e), (d, f, g)] = lines;
            let det = a * f - b * d;
            if !(det.abs() > 1e-9) { return None; }
            let (u, v) = ((e * f - b * g) / det, (a * g - e * d) / det);
            let step = u.hypot(v);
            if !step.is_finite() { return None; }
            if step < 1e-9 * (1.0 + r) { return Some(Ball { c, uv, r }); }
            c += (x * u + y * v) * (0.5 * r / step).min(1.0);
        }
        None
    }

    fn on(&self, k: usize, b: &Ball) -> bool { self.skins[k].holds_by(b.uv[k], 1e-9, &mut self.borders[k].borrow_mut()) }

    /// How much a face bends towards the side of the ball: one over the radius of its narrowest bend there.
    fn bend(&self, k: usize, q: Vec2) -> f64 {
        if matches!(self.skins[k].surf.kind, SurfKind::Plane) { return 0.0; }
        let Some(n) = self.skins[k].normal(q.x, q.y) else { return 0.0 };
        let m = n * self.side;
        let [_, a, b, uu, uv, vv] = self.skins[k].surf.bent(q.x, q.y);
        let (e, f, g, l, p, t) = (a.dot(a), a.dot(b), b.dot(b), uu.dot(m), uv.dot(m), vv.dot(m));
        let d = e * g - f * f;
        if !(d > 1e-20 * e * g) { return 0.0; }
        let (h, j) = ((l * g - 2.0 * p * f + t * e) / (2.0 * d), (l * t - p * p) / d);
        h + (h * h - j).max(0.0).sqrt()
    }

    /// The largest radius up to `r` before the first ball that is `bad`, within a hundredth of `r`.
    fn until(&self, r: f64, bad: impl Fn(usize, &Ball) -> bool) -> f64 {
        let balls = |r: f64, from: &[Option<Ball>]| -> Option<Vec<Option<Ball>>> {
            self.spots.iter().zip(from).enumerate().map(|(i, (s, b))| match b.and_then(|b| self.ball(s, r, b)) { Some(b) if bad(i, &b) => None, b => Some(b) }).collect()
        };
        let mut from: Vec<Option<Ball>> = self.spots.iter().map(|s| Some(Ball { c: s.p, uv: s.uv, r: 0.0 })).collect();
        let at = |k: f64| r * k / STEPS as f64;
        for k in 1..=STEPS {
            if let Some(next) = balls(at(k as f64), &from) { from = next; continue; }
            let (mut lo, mut hi) = ((k - 1) as f64, k as f64);
            while hi - lo > 0.05 { let m = 0.5 * (lo + hi); match balls(at(m), &from) { Some(b) => (lo, from) = (m, b), None => hi = m } }
            return at(lo);
        }
        r
    }

    /// The largest radius up to `r` at which the round does not fold over itself.
    pub fn unfolded(&self, r: f64) -> f64 {
        // (beyond a face another one goes on, in its own way)
        self.until(r, |_, b| (0..2).any(|k| b.r * self.bend(k, b.uv[k]) > 1.0) && (0..2).all(|k| self.on(k, b)))
    }

    /// The largest radius up to `r` at which the ball stands on both faces, but for the places next to the ends of the edge.
    pub fn standing(&self, r: f64) -> f64 {
        self.until(r, |i, b| (PLACES / 4..=PLACES - PLACES / 4).contains(&i) && (0..2).any(|k| !self.on(k, b)))
    }
}
