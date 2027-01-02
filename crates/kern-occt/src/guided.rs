//! Shapes that change on their way: a sweep along guide lines, with a twist or a growth, and a skin through several shapes that follows
//! guide lines or a middle line, or closes into a ring.
//!
//! For every part of the way there is a plane, and in it the shape as it would be without guide lines: carried along without twist, or
//! between the given shapes. Each guide line goes through that plane somewhere. What is missing to there is made up by moving, turning and
//! stretching the whole shape evenly as far as that goes, so that a circle with four equal guide lines stays a circle; only what is left
//! after that is spread over the stretch between two guide lines.
use crate::body::Body;
use crate::cross::Cross;
use crate::fail::{Explain, Res, guard, note, short};
use crate::geom::Curve;
use crate::grow::say;
use crate::mono::Mono;
use crate::net::crossing;
use crate::profile::Outline;
use crate::rail::Track;
use crate::tube::{self, Flow, Loop, Piece};
use kern_math::{Frame, Transform, Vec3};
use kern_script::kernel::{Ctx, Form, Grow, KernelError, Lead, Path, Seg3, Span};
use rayon::prelude::*;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};

/// A guide line that is further from a shape misses it.
const MISS: f64 = 1e-3;
/// Pieces of a way that turn by more where they meet make a corner.
const SMOOTH: f64 = 1e-3;
/// A shape may not become smaller than this part of itself.
const LEAST: f64 = 1e-3;

fn mix(w: &[f64], v: &[Vec3]) -> Vec3 { w.iter().zip(v).fold(Vec3::ZERO, |s, (w, v)| s + *v * *w) }

/// Three directions as the columns of a map.
#[derive(Clone, Copy, Debug)]
struct Map3([Vec3; 3]);
impl Map3 {
    const NONE: Self = Self([Vec3::ZERO; 3]);
    fn on(&self, v: Vec3) -> Vec3 { self.0[0] * v.x + self.0[1] * v.y + self.0[2] * v.z }
    fn plus(&self, o: &Self) -> Self { Self(std::array::from_fn(|i| self.0[i] + o.0[i])) }
    /// `a b^T`.
    fn outer(a: Vec3, b: Vec3) -> Self { Self([a * b.x, a * b.y, a * b.z]) }
    /// This map after another one.
    fn after(&self, o: &Self) -> Self { Self(o.0.map(|c| self.on(c))) }
    fn inverse(&self) -> Option<Self> {
        let [a, b, c] = self.0;
        let d = a.dot(b.cross(c));
        if !(d.abs() > 0.0) { return None; }
        let (x, y, z) = (b.cross(c) / d, c.cross(a) / d, a.cross(b) / d);
        Some(Self([Vec3::new(x.x, y.x, z.x), Vec3::new(x.y, y.y, z.y), Vec3::new(x.z, y.z, z.z)]))
    }
}

/// The even change that brings places nearest to where they shall be: what is added, for a distance from the first result.
fn even(p: &[Vec3], m: &[Vec3]) -> (Vec3, Map3, Vec3) {
    let n = p.len() as f64;
    let c = p.iter().fold(Vec3::ZERO, |s, p| s + *p) / n;
    let mut t = m.iter().fold(Vec3::ZERO, |s, p| s + *p) / n;
    let mut d = Map3::NONE;
    let size: f64 = p.iter().map(|p| (*p - c).norm2()).sum();
    if size < 1e-18 { return (c, d, t); }
    let mut a = Map3([Vec3::X * (1e-6 * size), Vec3::Y * (1e-6 * size), Vec3::Z * (1e-6 * size)]);
    for p in p { a = a.plus(&Map3::outer(*p - c, *p - c)); }
    let Some(back) = a.inverse() else { return (c, d, t) };
    // The small number above keeps it calm where the places lie in one line; twice more takes its trace away again.
    for _ in 0..3 {
        let left: Vec<Vec3> = p.iter().zip(m).map(|(p, m)| *m - d.on(*p - c) - t).collect();
        t = t + left.iter().fold(Vec3::ZERO, |s, p| s + *p) / n;
        let b = p.iter().zip(&left).fold(Map3::NONE, |s, (p, l)| s.plus(&Map3::outer(*l, *p - c)));
        d = d.plus(&b.after(&back));
    }
    (c, d, t)
}

/// The way with a frame that does not turn about it.
struct Spine { track: Track, /** The part of it that is used. */ from: f64, to: f64, nodes: Vec<(f64, Vec3)>, /** By how much the frame comes back turned, if the way closes. */ off: f64, wound: bool }

impl Spine {
    /// Of a whole line; `wound` says that it is a helix, which has a frame of its own.
    fn new(p: &Path, name: &str) -> Res<Self> {
        let track = line(p)?;
        for (s, _) in track.joints() {
            let (a, b) = (track.at(s, s - 1e-6), track.at(s, s + 1e-6));
            if a.t.angle(b.t) > SMOOTH { return Err(KernelError::failed(format!("the {name} has a corner at {}", say(a.p))).hint("round its corners, with r= or an arc")); }
        }
        let wound = matches!(&p.segs[..], [Seg3::Helix { .. }]);
        let mut s = Self { track, from: 0.0, to: 1.0, nodes: vec![], off: 0.0, wound };
        s.walk()?;
        Ok(s)
    }

    /// Only the part between two places; on a ring the whole from the first one.
    fn part(&mut self, a: f64, b: f64) -> Res<()> {
        if self.track.ring { let at = self.track.start() + a; self.track.begin(at); } else { (self.from, self.to) = (a, b); }
        self.walk()
    }

    fn own(&self, v: f64) -> f64 { self.from + (self.to - self.from) * v }
    fn back(&self, s: f64) -> f64 { (s - self.from) / (self.to - self.from) }

    fn walk(&mut self) -> Res<()> {
        let what = "the way stands still";
        let mut at: Vec<f64> = vec![self.from, self.to];
        at.extend(self.breaks().iter().map(|v| self.own(*v)));
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let first = self.track.at(self.from, self.from + 1e-6);
        let mut u = first.t.any_perp().because(what)?;
        self.nodes = vec![(self.from, u)];
        if self.wound { return Ok(()); }
        let l = self.track.len();
        for w in at.windows(2) {
            let turn = (0..16).map(|i| { let s = w[0] + (w[1] - w[0]) * (f64::from(i) + 0.5) / 16.0; self.track.at(s, s).k.norm() }).fold(0.0, f64::max) * l * (w[1] - w[0]);
            if turn > 1e4 { return Err(KernelError::failed("the way bends too sharply").hint("use wider bends")); }
            let n = if turn < 1e-9 { 1 } else { (turn / 0.05).ceil().max(4.0) as usize };
            for i in 0..n {
                let (a, b) = (w[0] + (w[1] - w[0]) * i as f64 / n as f64, w[0] + (w[1] - w[0]) * (i + 1) as f64 / n as f64);
                u = self.carried(a, b, u);
                self.nodes.push((b, u));
            }
        }
        if self.track.ring {
            let (t, a) = (first.t, self.nodes[0].1);
            self.off = u.cross(a).dot(t).atan2(u.dot(a));
        }
        Ok(())
    }

    /// From one place to a near one without a turn about the way.
    fn carried(&self, a: f64, b: f64, u: Vec3) -> Vec3 {
        let mid = 0.5 * (a + b);
        let l = self.track.len();
        let f = |s: f64, u: Vec3| { let p = self.track.at(s, mid); p.t * (-u.dot(p.k) * l) };
        let h = (b - a) / 2.0;
        let mut u = u;
        for i in 0..2 {
            let s = a + h * f64::from(i);
            let k1 = f(s, u);
            let k2 = f(s + 0.5 * h, u + k1 * (0.5 * h));
            let k3 = f(s + 0.5 * h, u + k2 * (0.5 * h));
            let k4 = f(s + h, u + k3 * h);
            u = u + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (h / 6.0);
        }
        let t = self.track.at(b, mid).t;
        (u - t * u.dot(t)).normalized().unwrap_or(u)
    }

    /// Where it is at a part of the used way, ahead, and two directions across.
    fn at(&self, v: f64) -> (Vec3, [Vec3; 3]) {
        let s = self.own(v);
        let p = self.track.at(s, 0.5 * (self.from + self.to));
        let u = if self.wound { (p.k - p.t * p.k.dot(p.t)).normalized().unwrap_or(Vec3::X) } else {
            let i = self.nodes[..self.nodes.len() - 1].partition_point(|n| n.0 <= s).max(1) - 1;
            let (a, u) = self.nodes[i];
            if s - a < 1e-13 { u } else { self.carried(a, s, u) }
        };
        let b = p.t.cross(u);
        let (x, c) = (self.off * v).sin_cos();
        (p.p, [p.t, u * c + b * x, b * c - u * x])
    }

    /// Where it is less smooth, as parts of the used way.
    fn breaks(&self) -> Vec<f64> { self.track.joints().iter().map(|j| j.0).chain(self.track.breaks()).map(|s| self.back(s)).filter(|v| *v > 1e-9 && *v < 1.0 - 1e-9).collect() }
}

fn line(p: &Path) -> Res<Track> { Track::of(crate::skin::curves(p)?) }

/// A guide line: where it goes through the plane at each part of the way.
struct Guide { track: Track, /** Its number as it was given. */ name: usize, /** The part of the shape that it touches. */ u: f64, /** How it misses the shapes, by less than counts. */ miss: Vec<Vec3>, along: Along }
enum Along { Planes(Vec<(f64, f64)>), Parts(Mono) }

/// The shape at one place of the way.
struct Stage { w: Vec<f64>, o: Vec3, axes: [Vec3; 3], n: Vec3, c: Vec3, d: Map3, t: Vec3, left: Vec<Vec3> }

struct Course {
    /// The given shapes line by line, for each the lines of all shapes, and which parts of them belong together.
    lines: Vec<(Vec<Track>, Vec<Mono>)>,
    loops: Vec<Loop>,
    /// Corners that all shapes have, in the first line.
    hard: Vec<f64>,
    at: Vec<f64>, cross: Cross, closed: bool,
    spine: Option<Spine>,
    /// The frames that the shapes are told in.
    seats: Vec<(Vec3, [Vec3; 3])>,
    /// Middle and normal of each shape in them.
    mids: Vec<Vec3>, looks: Option<Vec<Vec3>>,
    twist: f64, scale: f64, grow: Grow,
    guides: Vec<Guide>, spread: Option<Cross>,
    /// With a sweep the way itself holds its place too.
    held: Held,
    known: Mutex<HashMap<u64, Arc<Stage>>>,
}
#[derive(Clone, Copy, PartialEq)]
enum Held { /** The guide lines alone. */ No, /** The place on the way stays where it is as long as there is one guide line. */ Alone, /** It counts like one more guide line. */ Too }

const STAND: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];
fn told(seat: &(Vec3, [Vec3; 3]), p: Vec3) -> Vec3 { let d = p - seat.0; Vec3::new(d.dot(seat.1[0]), d.dot(seat.1[1]), d.dot(seat.1[2])) }
fn turned(a: &[Vec3; 3], p: Vec3) -> Vec3 { a[0] * p.x + a[1] * p.y + a[2] * p.z }

impl Course {
    fn row(&self, l: usize, u: f64, lean: f64) -> Vec<Vec3> {
        let (t, m) = &self.lines[l];
        t.iter().zip(m).zip(&self.seats).map(|((t, m), s)| told(s, t.at(m.at(u, 0), m.at(lean, 0)).p)).collect()
    }

    /// The frame and the weights, before any guide line counts.
    fn frame(&self, v: f64) -> Stage {
        let mut w = self.cross.weights(v, 0);
        w.truncate(self.seats.len());
        let (o, mut a) = self.spine.as_ref().map_or((Vec3::ZERO, STAND), |s| s.at(v));
        let (s, c) = (self.twist * v).sin_cos();
        let k = 1.0 + (self.scale - 1.0) * v;
        // ahead nothing grows, so a shape that stands aslant keeps its plane only if it does not grow
        let (x, y) = (a[1], a[2]);
        a[1] = (x * c + y * s) * k;
        a[2] = (y * c - x * s) * k;
        let n = self.looks.as_ref().map_or(Vec3::ZERO, |l| { let q = mix(&w, l); let q = a[0] * q.x + a[1] * (q.y / k) + a[2] * (q.z / k); q.normalized().unwrap_or(Vec3::ZERO) });
        Stage { w, o, axes: a, n, c: Vec3::ZERO, d: Map3::NONE, t: Vec3::ZERO, left: vec![] }
    }

    fn plain(&self, s: &Stage, row: &[Vec3]) -> Vec3 { s.o + turned(&s.axes, mix(&s.w, row)) }

    /// How far a place lies before the plane at a part of the way.
    fn ahead(&self, s: &Stage, p: Vec3) -> f64 { (p - self.plain(s, &self.mids)).dot(s.n) }

    /// Where a guide line goes through the plane of a stage: a part of it.
    fn through(&self, g: &Track, s: &Stage, near: f64) -> Option<f64> {
        let l = g.len();
        let free = |x: f64| if g.ring { x } else { x.clamp(0.0, 1.0) };
        let (mut w, mut best) = (near, f64::INFINITY);
        for _ in 0..40 {
            let p = g.at(w, w);
            let f = self.ahead(s, p.p);
            let d = p.t.dot(s.n);
            if d < 0.05 { return None; }
            best = best.min(f.abs());
            if f.abs() < 1e-12 * (1.0 + l) { return Some(w); }
            let n = free(w - (f / (d * l)).clamp(-0.02, 0.02));
            if (n - w).abs() < 1e-15 { return (f.abs() < 1e-9 * (1.0 + l)).then_some(w); }
            w = n;
        }
        (best < 1e-9 * (1.0 + l)).then_some(w)
    }

    fn on(&self, g: &Guide, s: &Stage, v: f64) -> Option<Vec3> {
        Some(g.track.d0(match &g.along {
            Along::Planes(t) => {
                let i = t[..t.len() - 1].partition_point(|n| n.0 <= v).clamp(1, t.len() - 1);
                let ((a, x), (b, y)) = (t[i - 1], t[i]);
                self.through(&g.track, s, x + (y - x) * (v - a) / (b - a))?
            }
            Along::Parts(m) => m.at(v, 0),
        }))
    }

    /// Goes along the way and looks where each plane cuts the guide line. Says where it failed.
    fn follow(&self, g: &Track, hits: &[f64]) -> Result<Vec<(f64, f64)>, (f64, f64)> {
        let n = 128.max(16 * self.at.len());
        // A line that lies a little beside the outline is not nearest to it exactly in the plane.
        let mut w = self.through(g, &self.frame(0.0), hits[0]).filter(|w| (w - hits[0]).abs() * g.len() < 50.0 * MISS).unwrap_or(hits[0]);
        let mut out = vec![(0.0, w)];
        let mut vs: Vec<f64> = (1..=n).map(|i| i as f64 / n as f64).chain(self.at.iter().copied().filter(|v| *v > 0.0)).collect();
        vs.sort_by(f64::total_cmp);
        vs.dedup();
        for v in vs {
            let s = self.frame(v);
            w = self.through(g, &s, w).ok_or((v, w))?;
            out.push((v, w));
        }
        for (v, h) in self.at.iter().zip(hits) { if out.iter().any(|o| o.0 == *v && (o.1 - h).abs() * g.len() > 50.0 * MISS) { return Err((*v, *h)); } }
        if self.closed && (out[out.len() - 1].1 - out[0].1 - 1.0).abs() > 1e-7 { return Err((1.0, w)); }
        Ok(out)
    }

    fn stage(&self, v: f64) -> Option<Arc<Stage>> {
        if let Some(s) = self.known.lock().ok()?.get(&v.to_bits()) { return Some(s.clone()); }
        let s = Arc::new(self.made(v)?);
        self.known.lock().ok()?.insert(v.to_bits(), s.clone());
        Some(s)
    }

    fn made(&self, v: f64) -> Option<Stage> {
        let mut s = self.frame(v);
        if self.guides.is_empty() { return Some(s); }
        let mut p: Vec<Vec3> = self.guides.iter().map(|g| self.plain(&s, &self.row(0, g.u, g.u))).collect();
        let mut m: Vec<Vec3> = self.guides.iter().zip(&p).map(|(g, p)| Some(self.on(g, &s, v)? - *p - mix(&s.w, &g.miss))).collect::<Option<_>>()?;
        let count = p.len();
        let whole = self.grow != Grow::Toward && (count == 1 || count == 2 && self.held != Held::Too);
        if whole {
            // Turned and grown about one place, in the plane.
            let (o, a, b) = if count == 1 { let o = if self.held == Held::No { self.plain(&s, &self.mids) } else { s.o }; (o, p[0] - o, p[0] + m[0] - o) } else { (p[0], p[1] - p[0], p[1] + m[1] - p[0] - m[0]) };
            let n = if s.n == Vec3::ZERO { a.cross(b).normalized().unwrap_or(Vec3::ZERO) } else { s.n };
            let flat = |x: Vec3| x - n * x.dot(n);
            let (a, b) = (flat(a), flat(b));
            let (mut x, mut y) = (a.dot(b) / a.norm2(), n.dot(a.cross(b)) / a.norm2());
            if self.grow == Grow::Turn { let k = x.hypot(y); (x, y) = (x / k, y / k); }
            let col = |e: Vec3| { let f = flat(e); f * (x - 1.0) + n.cross(f) * y };
            s.c = o;
            s.d = Map3([col(Vec3::X), col(Vec3::Y), col(Vec3::Z)]);
            if count == 2 { s.t = m[0]; }
            if self.grow == Grow::Turn { return Some(s); }
        } else {
            match self.held {
                Held::Alone if count == 1 => { p.push(s.o); m.push(Vec3::ZERO); }
                Held::Too => { p.push(s.o); m.push(Vec3::ZERO); }
                // The other side of the shape stays.
                Held::No if count == 1 => { let u = self.across(); p.push(self.plain(&s, &self.row(0, u, u))); m.push(Vec3::ZERO); }
                _ => {}
            }
            (s.c, s.d, s.t) = even(&p, &m);
        }
        s.left = p.iter().zip(&m).take(count).map(|(p, m)| *m - s.d.on(*p - s.c) - s.t).collect();
        Some(s)
    }

    /// The part of the shape that lies across from the only guide line.
    fn across(&self) -> f64 { let u = self.guides[0].u; if self.loops[0].ring { (u + 0.5).rem_euclid(1.0) } else if u < 0.5 { 1.0 } else { 0.0 } }

    /// How much each guide line counts at a part of the shape for what is left.
    fn shares(&self, u: f64) -> Vec<f64> {
        let n = self.guides.len();
        let Some(all) = &self.spread else { return vec![1.0; n] };
        let wide = |u: f64| { let mut w = all.weights(u, 0); w.truncate(n); w };
        let ring = self.loops[0].ring;
        if self.hard.is_empty() { return wide(u); }
        // Between two corners only what lies there counts, so straight sides stay straight.
        let u = if ring { self.hard[0] + (u - self.hard[0]).rem_euclid(1.0) } else { u };
        let i = self.hard.partition_point(|h| *h <= u);
        let (a, b) = if ring { (self.hard[i - 1], self.hard.get(i).copied().unwrap_or(self.hard[0] + 1.0)) } else { (if i == 0 { 0.0 } else { self.hard[i - 1] }, self.hard.get(i).copied().unwrap_or(1.0)) };
        if b - a < 1e-9 { return wide(u); }
        let mut inner: Vec<(f64, usize)> = self.guides.iter().enumerate().flat_map(|(j, g)| [(g.u, j), (g.u + 1.0, j)]).filter(|x| x.0 > a + 1e-7 && x.0 < b - 1e-7).collect();
        inner.sort_by(|x, y| x.0.total_cmp(&y.0));
        let at: Vec<f64> = std::iter::once(a).chain(inner.iter().map(|x| x.0)).chain([b]).collect();
        let Some(c) = Cross::new(at, [0, 0]) else { return wide(u) };
        let w = c.weights(u, 0);
        let (p, q) = (wide(a), wide(b));
        (0..n).map(|j| w[0] * p[j] + w[inner.len() + 1] * q[j] + inner.iter().enumerate().filter(|x| x.1.1 == j).map(|(k, _)| w[k + 1]).sum::<f64>()).collect()
    }

    fn place(&self, s: &Stage, row: &[Vec3], shares: &[f64]) -> Vec3 { let p = self.plain(s, row); p + s.d.on(p - s.c) + s.t + mix(shares, &s.left) }

    /// Looks at the whole way before anything is built, so that what cannot work is told with its place.
    fn probe(&self, way: &str) -> Res<()> {
        let n = 240;
        let mut vs: Vec<f64> = (0..=n).map(|i| f64::from(i) / f64::from(n)).chain(self.at.iter().copied()).collect();
        vs.sort_by(f64::total_cmp);
        vs.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
        let stages: Vec<Option<Arc<Stage>>> = vs.par_iter().map(|v| self.stage(*v)).collect();
        let stages: Vec<Arc<Stage>> = stages.into_iter().collect::<Option<_>>().because("the guide lines cannot be followed")?;
        let us: Vec<(Vec<Vec3>, Vec<f64>)> = (0..64).map(|i| { let u = (f64::from(i) + 0.5) / 64.0; (self.row(0, u, u), self.shares(u)) }).collect();
        let rows: Vec<Vec<Vec3>> = stages.par_iter().map(|s| us.iter().map(|(r, k)| self.place(s, r, k)).collect()).collect();
        for s in &stages {
            if s.n == Vec3::ZERO { continue; }
            let e = s.n.any_perp().unwrap_or(Vec3::X);
            let f = s.n.cross(e);
            let (a, b) = (e + s.d.on(e), f + s.d.on(f));
            if a.cross(b).dot(s.n) < LEAST * LEAST { return Err(KernelError::failed(format!("the guide lines leave no room for the shape at {}", say(s.c + s.t))).hint("let them stay apart, and on their own side of each other")); }
        }
        // The way goes on everywhere, or the shape would run back into itself.
        for k in 1..vs.len() {
            let (a, b) = (&stages[k - 1], &stages[k]);
            let n = a.n + b.n;
            if n == Vec3::ZERO { continue; }
            let steps: Vec<f64> = rows[k - 1].iter().zip(&rows[k]).map(|(p, q)| (*q - *p).dot(n)).collect();
            let (most, least) = steps.iter().fold((0.0f64, f64::INFINITY), |s, x| (s.0.max(*x), s.1.min(*x)));
            if let Some(i) = steps.iter().position(|x| *x == least) && least <= 1e-9 * most.max(1e-6) {
                return Err(KernelError::failed(format!("the shape runs into itself at {}, where the {way} bends more tightly than the shape is wide", say(rows[k][i]))).hint("make that bend wider, or the shape smaller there"));
            }
        }
        Ok(())
    }

    /// How the whole shape is moved from where it was given to a place on the way, if it only turns and grows evenly.
    fn similar(&self, i: usize, s: &Stage) -> Option<Transform> {
        let seat = &self.seats[i];
        let n = self.looks.as_ref().map_or(Vec3::X, |l| l[i]);
        let x = n.any_perp()?;
        let y = n.cross(x);
        let m = |d: Vec3| { let q = turned(&s.axes, d); q + s.d.on(q) };
        let (a, b) = (m(x), m(y));
        let k = a.norm();
        if (k - b.norm()).abs() > 1e-10 * k || a.dot(b).abs() > 1e-10 * k * k || s.left.iter().any(|l| l.norm() > 1e-9) { return None; }
        let from = Frame::new(seat.0 + turned(&seat.1, self.mids[i]), turned(&seat.1, n), turned(&seat.1, x))?;
        let o = s.o + turned(&s.axes, self.mids[i]);
        let to = Frame::new(o + s.d.on(o - s.c) + s.t, a.cross(b), a)?;
        Some(Transform::from_frame(&from).inverse().then(&Transform::scaling(Vec3::ZERO, k)?).then(&Transform::from_frame(&to)))
    }
}

impl Flow for Course {
    fn loops(&self) -> &[Loop] { &self.loops }
    fn places(&self, l: usize, us: &[f64], vs: &[f64], lean: f64) -> Option<Vec<Vec3>> {
        let stages: Vec<Option<Arc<Stage>>> = if vs.len() > 1 { vs.par_iter().map(|v| self.stage(*v)).collect() } else { vs.iter().map(|v| self.stage(*v)).collect() };
        let stages: Vec<Arc<Stage>> = stages.into_iter().collect::<Option<_>>()?;
        let one = |u: &f64| -> Vec<Vec3> {
            let (r, k) = (self.row(l, *u, lean), if l == 0 { self.shares(*u) } else { vec![] });
            stages.iter().map(|s| self.place(s, &r, &k)).collect()
        };
        Some(if us.len() > 1 { us.par_iter().map(one).collect::<Vec<_>>().concat() } else { us.iter().flat_map(one).collect() })
    }
    fn exact(&self, l: usize, strip: [f64; 2], v: f64) -> Res<Option<Vec<Piece<'_>>>> {
        // At a given shape it is that shape; a single one can also come out moved and grown.
        let i = if self.seats.len() == 1 { Some(0) } else { self.at.iter().position(|a| *a == v || self.closed && *a == 0.0 && v == 1.0) };
        let Some((i, s)) = i.zip(self.stage(v)) else { return Ok(None) };
        let Some(t) = self.similar(i, &s) else { return Ok(None) };
        let (tracks, maps) = &self.lines[l];
        let still = (t.scale() - 1.0).abs() < 1e-12 && [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z].iter().all(|p| t.point(*p).dist(*p) < 1e-11);
        let move_by = crate::change::trsf(&t)?;
        tube::pieces(&tracks[i], &maps[i], strip, |c| {
            if still { return Ok(c); }
            // Its parameters are lengths where it is straight.
            let k = if matches!(c.kind, crate::geom::CurveKind::Line { .. }) { t.scale() } else { 1.0 };
            let raw = c.standing().and_then(|c| c.transformed(&move_by).ok()).because("a line cannot be moved")?;
            Ok(Curve::new(Arc::new(raw), None, c.a * k, c.b * k))
        }, t.scale()).map(Some)
    }
}

/// One of the given shapes: its lines, all running against the clock as seen from ahead.
struct Given { lines: Vec<Track>, mid: Vec3, look: Option<Vec3> }

fn given(f: &Form<'_>) -> Res<Vec<Given>> {
    match f {
        Form::Shapes(p) => p.iter().map(|p| {
            let o = Outline::new(p)?;
            let lines = o.wires()?.iter().map(|w| Track::of(crate::skin::along(w)?)).collect::<Res<Vec<_>>>()?;
            let mid = Body::made(o.face()?.into_shape(), 0).mass()?.center;
            Ok(Given { lines, mid, look: Some(o.frame().z()) })
        }).collect(),
        Form::Lines(p) => p.iter().map(|p| {
            let t = line(p)?;
            let q: Vec<Vec3> = (0..256).map(|i| t.d0(f64::from(i) / 255.0)).collect();
            let mid = q.iter().fold(Vec3::ZERO, |s, p| s + *p) / q.len() as f64;
            let n = q.windows(2).fold(Vec3::ZERO, |s, w| s + (w[0] - mid).cross(w[1] - mid));
            let size = q.iter().map(|p| p.dist(mid)).fold(0.0, f64::max);
            let look = n.normalized().filter(|n| q.iter().all(|p| (*p - mid).dot(*n).abs() < 1e-6 * size.max(1.0)));
            Ok(Given { lines: vec![t], mid, look })
        }).collect(),
    }
}

impl Given {
    /// Lets it look the other way.
    fn turn(&mut self) { self.look = self.look.map(|n| -n); for l in &mut self.lines { l.turn(); } }
}

fn corners(t: &Track) -> Vec<f64> { let mut c: Vec<f64> = t.joints().into_iter().filter(|j| j.1).map(|j| if t.ring && j.0 > 1.0 - 1e-10 { 0.0 } else { j.0 }).collect(); c.sort_by(f64::total_cmp); c }

/// Lets closed lines begin where they belong together. `seen` tells a place as its shape sees it. With a ring of shapes the last one has to
/// fit the first one again.
fn begin(t: &mut [Track], seen: &dyn Fn(usize, Vec3) -> Vec3, closed: bool) -> Res<()> {
    const N: usize = 64;
    if !t[0].ring { return Ok(()); }
    let c: Vec<Vec<f64>> = t.iter().map(corners).collect();
    if let Some(s) = c[0].first() { let s = *s; let from = t[0].start() + s; t[0].begin(from); }
    let n = t.len();
    let far = |t: &[Track], i: usize, k: usize, from: f64| (0..N).map(|q| { let s = q as f64 / N as f64; seen(k, t[k].d0((from + s).rem_euclid(1.0))).dist(seen(i, t[i].d0(s))) }.powi(2)).sum::<f64>();
    let best = |t: &[Track], i: usize, k: usize, c: &[f64]| -> f64 {
        let list: Vec<f64> = if c.is_empty() { (0..N).map(|k| k as f64 / N as f64).collect() } else { c.to_vec() };
        let cost: Vec<f64> = list.iter().map(|s| far(t, i, k, *s)).collect();
        let least = cost.iter().copied().fold(f64::INFINITY, f64::min);
        // Of equally good ones the first, whatever the last digits say.
        let s = list[cost.iter().position(|c| *c <= least * (1.0 + 1e-9) + 1e-12).unwrap_or(0)];
        if !c.is_empty() { return s; }
        let (mut a, mut b) = (s - 1.0 / N as f64, s + 1.0 / N as f64);
        for _ in 0..24 { let (p, q) = (a + (b - a) / 3.0, b - (b - a) / 3.0); if far(t, i, k, p) < far(t, i, k, q) { b = q } else { a = p } }
        let (m, h) = (0.5 * (a + b), 1e-3);
        let (x, y, z) = (far(t, i, k, m - h), far(t, i, k, m), far(t, i, k, m + h));
        let f = if x + z - 2.0 * y > 0.0 { m + 0.5 * h * (x - z) / (x + z - 2.0 * y) } else { m };
        if (f - s).abs() < 1e-9 { s } else { f }
    };
    for i in 1..n { let s = best(t, i - 1, i, &corners(&t[i])); let from = t[i].start() + s; t[i].begin(from); }
    if closed && n > 1 {
        let s = best(t, n - 1, 0, &corners(&t[0]));
        let s = s - s.round();
        if s.abs() > 1e-6 {
            if c.iter().any(|c| !c.is_empty()) { return Err(KernelError::failed("the shapes come back turned to the first one when the ring closes").hint("turn them less from one to the next, or use guide lines")); }
            for (i, t) in t.iter_mut().enumerate() { let from = t.start() - s * i as f64 / n as f64; t.begin(from); }
        }
    }
    Ok(())
}

/// Which parts of the lines belong together, where faces end, and which of these are corners in all of them. `hits` are the parts of each
/// line that guide lines touch, in the order of the guide lines; the first one is the start of closed lines.
/// Where a guide line is nearest to an outline, as a part of each, and how far apart they are there. One that touches a corner touches it
/// exactly there, and not a hair beside it.
fn touching(t: &Track, g: &Track) -> (f64, f64, f64) {
    let (u, w, far) = crossing(t, g);
    let p = t.d0(u);
    let mut c = corners(t);
    if !t.ring { c.extend([0.0, 1.0]); }
    c.into_iter().filter(|c| t.d0(*c).dist(p) < 50.0 * MISS).filter_map(|c| {
        let (q, mut w) = (t.d0(c), w);
        for _ in 0..30 { let a = g.at(w, w); w += (q - a.p).dot(a.t) / g.len(); if !g.ring { w = w.clamp(0.0, 1.0); } }
        let d = g.d0(w).dist(q);
        (d < MISS).then_some((c, w, d))
    }).min_by(|a, b| a.2.total_cmp(&b.2)).unwrap_or((u, w, far))
}

fn matched(t: &[Track], hits: &[Vec<f64>]) -> Res<(Vec<Mono>, Loop, Vec<f64>, Vec<f64>)> {
    let ring = t[0].ring;
    let n = t.len();
    let c: Vec<Vec<f64>> = t.iter().map(corners).collect();
    let near = |i: usize, a: f64, b: f64| { let d = (a - b).abs(); (if ring { d.min((1.0 - d).abs()) } else { d }) * t[i].len() < 2.0 * MISS };
    // What is known to belong together: the ends, the guide lines, and between these corners where there are equally many.
    let guides = hits[0].len();
    let mut known: Vec<(Vec<f64>, Option<usize>)> = vec![];
    for j in 0..guides { known.push((hits.iter().map(|h| h[j]).collect(), Some(j))); }
    if !ring { if guides == 0 || (0..n).any(|i| !near(i, hits[i][0], 0.0)) { known.insert(0, (vec![0.0; n], None)); } else { known[0].0 = vec![0.0; n]; } }
    else if guides == 0 { known.push((vec![0.0; n], None)); }
    if ring || (0..n).any(|i| !near(i, known[known.len() - 1].0[i], 1.0)) { known.push((vec![1.0; n], None)); } else { let k = known.len() - 1; known[k].0 = vec![1.0; n]; }
    let mut out: Vec<(Vec<f64>, Option<usize>, u8)> = vec![];
    let mut loose: Vec<(usize, f64)> = vec![];
    let is = |v: &[f64]| { let m = (0..n).filter(|i| c[*i].iter().any(|x| near(*i, *x, v[*i]))).count(); if m == n { 2 } else { u8::from(m > 0) } };
    for w in known.windows(2) {
        out.push((w[0].0.clone(), w[0].1, is(&w[0].0)));
        let inner: Vec<Vec<f64>> = (0..n).map(|i| c[i].iter().copied().filter(|x| *x > w[0].0[i] && *x < w[1].0[i] && !near(i, *x, w[0].0[i]) && !near(i, *x, w[1].0[i])).collect()).collect();
        if inner.iter().all(|x| x.len() == inner[0].len()) { for k in 0..inner[0].len() { out.push((inner.iter().map(|x| x[k]).collect(), None, 2)); } }
        else { for (i, x) in inner.iter().enumerate() { loose.extend(x.iter().map(|x| (i, *x))); } }
    }
    let last = &known[known.len() - 1];
    out.push((last.0.clone(), last.1, if ring { out[0].2 } else { 0 }));
    let mean: Vec<f64> = out.iter().map(|o| o.0.iter().sum::<f64>() / n as f64).collect();
    let maps = (0..n).map(|i| {
        if n == 1 { return Ok(Mono::same(ring)); }
        let p: Vec<(f64, f64, bool)> = out.iter().zip(&mean).map(|(o, m)| (*m, o.0[i], o.2 > 0)).collect();
        Mono::through(&p, ring).ok_or_else(|| KernelError::failed("the guide lines touch the shapes in another order from shape to shape, or in the same place").hint("let them run side by side without crossing"))
    }).collect::<Res<Vec<_>>>()?;
    let inside = |u: f64| u > 1e-9 && u < 1.0 - 1e-9;
    let mut cuts: Vec<f64> = out.iter().zip(&mean).filter(|(o, m)| o.2 > 0 && (ring && **m < 1.0 - 1e-9 || inside(**m))).map(|(_, m)| *m).collect();
    let mut hard: Vec<f64> = out.iter().zip(&mean).filter(|(o, m)| o.2 == 2 && (ring && **m < 1.0 - 1e-9 || inside(**m))).map(|(_, m)| *m).collect();
    cuts.extend(loose.iter().map(|(i, x)| maps[*i].back(*x)));
    if ring { if cuts.is_empty() { cuts.push(0.0); } if cuts.len() == 1 { cuts.push((cuts[0] + 0.5).rem_euclid(1.0)); } } else { cuts.extend([0.0, 1.0]); }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-8);
    hard.sort_by(f64::total_cmp);
    let mut knots: Vec<f64> = t.iter().zip(&maps).flat_map(|(t, m)| t.joints().iter().map(|j| j.0).chain(t.breaks()).map(|s| m.back(s)).chain(m.breaks()).collect::<Vec<_>>()).collect();
    let at: Vec<f64> = (0..guides).map(|j| out.iter().position(|o| o.1 == Some(j)).map(|k| mean[k])).collect::<Option<_>>().because("internal error: a guide line is lost")?;
    knots.extend(&at);
    Ok((maps, Loop { cuts, ring, knots }, hard, at))
}

/// Guide lines as they were given, each with its number.
fn guides(p: &[Path]) -> Res<Vec<(usize, Track)>> { p.iter().enumerate().map(|(i, p)| Ok((i + 1, line(p).map_err(|e| KernelError { message: format!("guide line {}: {}", i + 1, e.message), ..e })?))).collect() }

pub fn sweep(cx: &Ctx, form: &Form<'_>, by: &Lead<'_>) -> Res<Body> { guard("the sweep failed", || led(cx, form, by)) }

fn led(cx: &Ctx, form: &Form<'_>, by: &Lead<'_>) -> Res<Body> {
    let what = "the sweep failed";
    if !(by.scale > LEAST) || !by.scale.is_finite() { return Err(KernelError::failed("the shape cannot shrink to nothing").hint("let it end with a size of at least 0.001")); }
    if !by.twist.is_finite() { return Err(KernelError::failed("the twist is not a number")); }
    if !by.guides.is_empty() && by.twist != 0.0 { return Err(KernelError::failed("a guide line already says how the shape turns").hint("leave the twist away, or the guide line")); }
    if !by.guides.is_empty() && by.grow != Grow::Turn && by.scale != 1.0 { return Err(KernelError::failed("a guide line already says how the shape grows").hint("leave the size at the end away, or let the guide line only turn the shape")); }
    if by.grow == Grow::Turn && by.guides.len() > 1 { return Err(KernelError::failed("only one guide line can turn the shape").hint("leave the others away, or let them change its size")); }
    let mut g = given(form)?;
    let [one] = &mut g[..] else { return Err(KernelError::failed("a sweep carries one shape")) };
    let spine = Spine::new(by.way, "way")?;
    let closed = spine.track.ring;
    let seat = spine.at(0.0);
    let (start, [t, ..]) = seat;
    let solid = matches!(form, Form::Shapes(_));
    if solid && let Some(n) = one.look {
        let d = (one.mid - start).dot(n);
        if d.abs() > 1e-6 { return Err(KernelError::failed(format!("the shape is not at the start of the way at {}", say(start))).hint("draw it flat and unmoved; sweep puts it there")); }
        let square = n.dot(t);
        if square.abs() < if spine.wound { 0.2 } else { 1.0 - 1e-6 } { return Err(KernelError::failed("the shape is not square to the start of the way").hint("draw it flat and unmoved; sweep turns it to face the way")); }
        if square < 0.0 { one.turn(); }
    } else if let Some(n) = one.look && one.lines[0].ring && n.dot(t) < 0.0 { one.turn(); }
    if by.scale != 1.0 && solid && one.look.is_some_and(|n| n.dot(t) < 1.0 - 1e-6) { return Err(KernelError::failed("only a shape that stands square to the way can grow").hint("draw it flat and unmoved")); }
    if closed && by.scale != 1.0 { return Err(KernelError::failed("the way closes, so the shape has to end as large as it began").hint("leave the size at the end at 1")); }
    let one = g.remove(0);
    // Across the way, where nothing else is known.
    let look = if solid { one.look.unwrap_or(t) } else { t };
    let mut list = guides(by.guides)?;
    let mut hits = vec![];
    for (name, g) in &mut list {
        if closed != g.ring { return Err(KernelError::failed(if closed { format!("the way closes, but guide line {name} does not") } else { format!("guide line {name} closes, but the way does not") })); }
        let (u, mut w, far) = touching(&one.lines[0], g);
        if by.grow != Grow::Turn && far > MISS { return Err(KernelError::failed(format!("guide line {name} misses the shape by {} mm near {}", short(far), say(one.lines[0].d0(u)))).hint("let it begin on the outline of the shape")); }
        if by.grow == Grow::Turn {
            // It only has to go through the plane of the shape.
            w = planed(g, start, look, one.mid).map_err(|d| KernelError::failed(format!("guide line {name} ends {} mm before the plane of the shape", short(d))).hint("let it begin beside the shape"))?;
        }
        // One that begins here goes on from here, whatever it does next.
        let back = if !g.ring && w < 1e-6 { false } else if !g.ring && w > 1.0 - 1e-6 { true } else { g.at(w, w).t.dot(look) < 0.0 };
        if back { g.turn(); w = 1.0 - w; if g.ring { w = w.rem_euclid(1.0); } }
        if g.d0(w).dist(start) < 1e-4 { return Err(KernelError::failed(format!("guide line {name} begins on the way itself")).hint("let it begin on the outline of the shape, beside the way")); }
        hits.push((u, w));
    }
    let mut order: Vec<usize> = (0..list.len()).collect();
    order.sort_by(|a, b| hits[*a].0.total_cmp(&hits[*b].0));
    let us: Vec<f64> = order.iter().map(|i| hits[*i].0).collect();
    let (maps, mut lp, hard, _) = matched(&one.lines[..1], &[vec![]])?;
    lp.knots.extend(&us);
    let mut lines = vec![];
    let mut loops = vec![lp];
    let mut it = one.lines.into_iter();
    lines.push((it.by_ref().take(1).collect(), maps));
    for l in it { let l = vec![l]; let (m, lp, ..) = matched(&l, &[vec![]])?; loops.push(lp); lines.push((l, m)); }
    // With two guide lines the way holds its place as well, unless it lies between them.
    let held = match &order[..] {
        [a, b] => {
            let p = [*a, *b].map(|i| list[i].1.d0(hits[i].1));
            let (d, l) = (p[1] - p[0], p[0].dist(p[1]));
            let away = d.cross(start - p[0]).norm() / l.max(1e-12);
            if away > 0.1 * l { Held::Too } else { Held::Alone }
        }
        _ => Held::Alone,
    };
    let ring = loops[0].ring;
    let spread = if us.len() < 2 { None } else { if ring { Cross::ring(us.clone(), 1.0) } else { Cross::new(us.clone(), [0, 0]) } };
    if us.len() > 1 && spread.is_none() { return Err(KernelError::failed("two guide lines touch the shape in the same place")); }
    let mut c = Course {
        lines, loops, hard, at: vec![0.0], cross: Cross::new(vec![0.0], [0, 0]).because(what)?, closed, seats: vec![seat], mids: vec![told(&seat, one.mid)], looks: Some(vec![{ let q = told(&(Vec3::ZERO, seat.1), look); q }]),
        twist: by.twist, scale: by.scale, grow: by.grow, guides: vec![], spread, held, spine: Some(spine), known: Mutex::default(),
    };
    let mut left: Vec<Option<(usize, Track)>> = list.into_iter().map(Some).collect();
    for i in order {
        let Some((name, track)) = left[i].take() else { continue };
        let (u, w) = hits[i];
        let places = c.follow(&track, &[w]).map_err(|(v, w)| lost(&c, &track, name, v, w))?;
        let from = places[0].1;
        let along = Along::Planes(places);
        let miss = vec![if by.grow == Grow::Turn { Vec3::ZERO } else { track.d0(from) - c.lines[0].0[0].d0(u) }];
        c.guides.push(Guide { track, name, u, miss, along });
    }
    finish(cx, c, solid, what, "way")
}

/// The part of a line where it goes through a plane, the one nearest to a place. Else how far it is from it.
fn planed(g: &Track, o: Vec3, n: Vec3, near: Vec3) -> Result<f64, f64> {
    const N: usize = 512;
    let f = |s: f64| (g.d0(s) - o).dot(n);
    let v: Vec<f64> = (0..=N).map(|i| f(i as f64 / N as f64)).collect();
    let mut all: Vec<f64> = vec![];
    for i in 0..N {
        if v[i] * v[i + 1] > 0.0 { continue; }
        let (mut a, mut b) = (i as f64 / N as f64, (i + 1) as f64 / N as f64);
        for _ in 0..60 { let m = 0.5 * (a + b); if (f(m) > 0.0) == (v[i + 1] > v[i]) { b = m } else { a = m } }
        all.push(0.5 * (a + b));
    }
    for e in [0, N] { if v[e].abs() < 1e-6 { all.push(e as f64 / N as f64); } }
    all.into_iter().min_by(|a, b| g.d0(*a).dist(near).total_cmp(&g.d0(*b).dist(near))).ok_or_else(|| v.iter().fold(f64::INFINITY, |s, x| s.min(x.abs())))
}

/// Why a guide line cannot be followed any further.
fn lost(c: &Course, g: &Track, name: usize, v: f64, w: f64) -> KernelError {
    let s = c.frame(v);
    let at = g.d0(w);
    if !g.ring {
        // All of it lies behind a plane further on.
        let end = c.frame(1.0);
        let gap = -c.ahead(&end, g.d0(1.0));
        if c.ahead(&s, g.d0(1.0)) < 0.0 && gap > 0.0 { return KernelError::failed(format!("guide line {name} ends {} mm before the way does, at {}", short(gap), say(g.d0(1.0)))).hint("make it as long as the way"); }
    }
    KernelError::failed(format!("guide line {name} turns back or runs across the way at {}", say(at))).hint("let it run on beside the way")
}

pub fn loft(cx: &Ctx, by: &Span<'_>) -> Res<Body> { guard("the loft failed", || spanned(cx, by)) }

fn spanned(cx: &Ctx, by: &Span<'_>) -> Res<Body> {
    let what = "the loft failed";
    if by.grow == Grow::Turn { return Err(KernelError::failed("between shapes a guide line cannot only turn")); }
    let solid = matches!(by.through, Form::Shapes(_));
    let mut g = given(&by.through)?;
    let need = if by.ring && by.middle.is_none() { 3 } else { 2 };
    if g.len() < need { return Err(KernelError::failed(format!("{} needs at least {need} shapes", if by.ring { "a ring" } else { "a loft" }))); }
    let count = g[0].lines.len();
    if let Some(i) = g.iter().position(|x| x.lines.len() != count) { return Err(KernelError::failed(format!("shape 1 has {} holes and shape {} has {}", count - 1, i + 1, g[i].lines.len() - 1)).hint("give every shape the same number of holes, or cut the holes afterwards")); }
    if let Some(i) = g.iter().position(|x| x.lines[0].ring != g[0].lines[0].ring) { return Err(KernelError::failed(format!("line {} is {}, the first one is not", i + 1, if g[i].lines[0].ring { "closed" } else { "open" }))); }
    let ring = g[0].lines[0].ring;
    let mut names: Vec<usize> = (1..=g.len()).collect();
    let mut list = guides(by.guides)?;
    // The middle line gives the places of the shapes, and their order.
    let mut spine = by.middle.map(|m| Spine::new(m, "middle line")).transpose()?;
    let mut at: Vec<f64> = vec![];
    if let Some(s) = &mut spine {
        if s.track.ring != by.ring { return Err(KernelError::failed(if by.ring { "the middle line does not close" } else { "the middle line closes, but the loft does not" }).hint(if by.ring { "close it, or leave the ring open" } else { "close the loft into a ring, or use an open line" })); }
        let mut v: Vec<(f64, usize)> = vec![];
        for (i, x) in g.iter().enumerate() {
            let Some(n) = x.look else { return Err(KernelError::failed(format!("line {} does not lie in a plane, so a middle line cannot be used", i + 1))) };
            let w = planed(&s.track, x.mid, n, x.mid).map_err(|d| KernelError::failed(format!("the middle line misses shape {} by {} mm", i + 1, short(d))).hint("let it go through the plane of every shape"))?;
            let w = if by.ring && w > 1.0 - 1e-9 { 0.0 } else { w };
            if s.track.at(w, 0.5).t.dot(n).abs() < 0.1 { return Err(KernelError::failed(format!("the middle line runs along shape {} instead of through it", i + 1)).hint("turn the shape to face it")); }
            v.push((w, i));
        }
        // A line that was drawn from the other end is as good.
        if v[0].0 > v[v.len() - 1].0 && !by.ring { s.track.turn(); for x in &mut v { x.0 = 1.0 - x.0; } }
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        if let Some(w) = v.windows(2).find(|w| w[1].0 - w[0].0 < 1e-6) { return Err(KernelError::failed(format!("shapes {} and {} lie at the same place of the middle line", w[0].1 + 1, w[1].1 + 1))); }
        let (a, b) = (v[0].0, v[v.len() - 1].0);
        s.part(a, b)?;
        at = v.iter().map(|x| if by.ring { x.0 - a } else { (x.0 - a) / (b - a) }).collect();
        let mut old: Vec<Option<Given>> = g.into_iter().map(Some).collect();
        g = v.iter().filter_map(|x| old[x.1].take()).collect();
        names = v.iter().map(|x| names[x.1]).collect();
    } else if let Some((_, l)) = list.first() && !by.ring && g.len() > 2 {
        // So does the first guide line.
        let mut v: Vec<(f64, usize)> = g.iter().enumerate().map(|(i, x)| (crossing(&x.lines[0], l).1, i)).collect();
        if v[0].0 > v[v.len() - 1].0 { v.reverse(); for x in &mut v { x.0 = -x.0; } }
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut old: Vec<Option<Given>> = g.into_iter().map(Some).collect();
        g = v.iter().filter_map(|x| old[x.1].take()).collect();
        names = v.iter().map(|x| names[x.1]).collect();
    }
    let n = g.len();
    let whole = g.iter().all(|x| x.look.is_some());
    for i in 1..if by.ring { n + 1 } else { n } {
        let (a, b) = (&g[i - 1], &g[i % n]);
        if let (Some(p), Some(q)) = (a.look, b.look) && p.cross(q).norm() < 1e-9 && (a.mid - b.mid).dot(p).abs() < 1e-6 { return Err(KernelError::failed(format!("shapes {} and {} lie in the same plane", names[i - 1], names[i % n])).hint("move one of them")); }
    }
    // All of them look ahead.
    let mids: Vec<Vec3> = g.iter().map(|x| x.mid).collect();
    for i in 0..n {
        let Some(look) = g[i].look else { continue };
        let way = match &spine { Some(s) => s.track.at(s.own(at[i]), 0.5).t, None => if by.ring { mids[(i + 1) % n] - mids[(i + n - 1) % n] } else { mids[(i + 1).min(n - 1)] - mids[i.saturating_sub(1)] } };
        let k = look.dot(way) / way.norm();
        if !(k.abs() > 1e-3) { if ring { return Err(KernelError::failed(format!("shape {} is seen edge-on from its neighbours", names[i])).hint("turn it to face them")); } continue; }
        if k < 0.0 { if ring { g[i].turn(); } else { g[i].look = Some(-look); } }
    }
    if !ring { for i in 1..n {
        let ends = |t: &Track| (t.d0(0.0) - mids[i], t.d0(1.0) - mids[i]);
        let (p, q) = { let t = &g[i - 1].lines[0]; (t.d0(0.0) - mids[i - 1], t.d0(1.0) - mids[i - 1]) };
        let (a, b) = ends(&g[i].lines[0]);
        if p.dist(b).powi(2) + q.dist(a).powi(2) < (p.dist(a).powi(2) + q.dist(b).powi(2)) * (1.0 - 1e-9) { g[i].lines[0].turn(); }
    } }
    let seats: Vec<(Vec3, [Vec3; 3])> = match &spine { Some(s) => at.iter().map(|v| s.at(*v)).collect(), None => vec![(Vec3::ZERO, STAND); n] };
    let looks: Option<Vec<Vec3>> = whole.then(|| g.iter().zip(&seats).filter_map(|(x, s)| x.look.map(|l| told(&(Vec3::ZERO, s.1), l))).collect());
    let mid: Vec<Vec3> = mids.iter().zip(&seats).map(|(m, s)| told(s, *m)).collect();
    let mut by_line: Vec<Vec<Track>> = (0..count).map(|_| vec![]).collect();
    for x in g { for (l, t) in x.lines.into_iter().enumerate() { by_line[l].push(t); } }
    let seen = |i: usize, p: Vec3| told(&seats[i], p) - mid[i];
    // Holes belong together by where they lie.
    for i in 1..n { for l in 1..count {
        let place = |t: &Track, i: usize| (0..32).fold(Vec3::ZERO, |s, k| s + seen(i, t.d0(f64::from(k) / 32.0))) / 32.0;
        let want = place(&by_line[l][i - 1], i - 1);
        if let Some(k) = (l..count).min_by(|a, b| place(&by_line[*a][i], i).dist(want).total_cmp(&place(&by_line[*b][i], i).dist(want))) && k != l {
            let (x, y) = by_line.split_at_mut(k);
            std::mem::swap(&mut x[l][i], &mut y[0][i]);
        }
    } }

    // Where the guide lines touch the shapes, all in the order of the first shape.
    let m = list.len();
    let mut hits: Vec<Vec<(f64, f64)>> = vec![vec![]; n];
    for (name, l) in &mut list {
        if l.ring != by.ring { return Err(KernelError::failed(if by.ring { format!("the loft closes, but guide line {name} does not") } else { format!("guide line {name} closes, but the loft does not") })); }
        let h: Vec<(f64, f64, f64)> = by_line[0].iter().map(|t| touching(t, l)).collect();
        // The worst one is told.
        if let Some(i) = (0..n).filter(|i| h[*i].2 > MISS).max_by(|a, b| h[*a].2.total_cmp(&h[*b].2)) { return Err(KernelError::failed(format!("guide line {name} misses shape {} by {} mm near {}", names[i], short(h[i].2), say(by_line[0][i].d0(h[i].0)))).hint("let it touch the outline of every shape")); }
        let back = if by.ring { let x = (1..n).filter(|i| (h[*i].1 - h[i - 1].1).rem_euclid(1.0) < 0.5).count(); 2 * x < n - 1 } else { h[0].1 > h[n - 1].1 };
        if back { l.turn(); }
        let mut w: Vec<f64> = h.iter().map(|h| if back { 1.0 - h.1 } else { h.1 }).collect();
        if by.ring { for i in 0..n { w[i] = if i == 0 { w[0].rem_euclid(1.0) } else { w[0] + (w[i] - w[0]).rem_euclid(1.0) }; } }
        if let Some(i) = (1..n).find(|i| w[*i] <= w[i - 1] + 1e-9) { return Err(KernelError::failed(format!("guide line {name} touches shapes {} and {} in the wrong order", names[i - 1], names[i])).hint("let it run from the first shape to the last one")); }
        for i in 0..n { hits[i].push((h[i].0, w[i])); }
    }
    let mut order: Vec<usize> = (0..m).collect();
    let mut us: Vec<f64> = vec![];
    let mut lines = vec![];
    let mut loops = vec![];
    let mut hard = vec![];
    for (l, mut t) in by_line.into_iter().enumerate() {
        if l == 0 && m > 0 {
            order.sort_by(|a, b| hits[0][*a].0.total_cmp(&hits[0][*b].0));
            let mut parts: Vec<Vec<f64>> = hits.iter().map(|h| order.iter().map(|j| h[*j].0).collect()).collect();
            if ring { for (t, p) in t.iter_mut().zip(&mut parts) {
                let from = p[0];
                let start = t.start() + from;
                t.begin(start);
                for x in p.iter_mut() { *x = (*x - from).rem_euclid(1.0); }
                p[0] = 0.0;
            } }
            for (i, p) in parts.iter().enumerate() { if let Some(k) = (1..m).find(|k| p[*k] <= p[k - 1] + 1e-7) { return Err(KernelError::failed(format!("guide lines {} and {} stand in another order at shape {}, or in the same place", list[order[k - 1]].0, list[order[k]].0, names[i])).hint("let them run side by side without crossing")); } }
            let (maps, lp, h, u) = matched(&t, &parts)?;
            (us, hard) = (u, h);
            loops.push(lp);
            lines.push((t, maps));
        } else {
            begin(&mut t, &seen, by.ring)?;
            let (maps, lp, h, _) = matched(&t, &vec![vec![]; n])?;
            if l == 0 { hard = h; }
            loops.push(lp);
            lines.push((t, maps));
        }
    }
    // Without a middle line the shapes stand as far apart as they are on average.
    if at.is_empty() {
        let (t, maps): &(Vec<Track>, Vec<Mono>) = &lines[0];
        let gap = |a: usize, b: usize| (0..32).map(|k| { let u = (f64::from(k) + 0.5) / 32.0; t[a].d0(maps[a].at(u, 0)).dist(t[b].d0(maps[b].at(u, 0))) }).sum::<f64>() / 32.0;
        let mut v = vec![0.0];
        for i in 1..n { v.push(v[i - 1] + gap(i - 1, i)); }
        let all = if by.ring { v[n - 1] + gap(n - 1, 0) } else { v[n - 1] };
        at = v.iter().map(|x| x / all).collect();
        if !by.ring { at[n - 1] = 1.0; }
    }
    let cross = if by.ring { Cross::ring(at.clone(), 1.0) } else { Cross::new(at.clone(), [0, 0]) }.because(what)?;
    let spread = if m < 2 { None } else { if ring { Cross::ring(us.clone(), 1.0) } else { Cross::new(us.clone(), [0, 0]) } };
    let mut c = Course { lines, loops, hard, at, cross, closed: by.ring, spine, seats, mids: mid, looks, twist: 0.0, scale: 1.0, grow: by.grow, guides: vec![], spread, held: Held::No, known: Mutex::default() };
    let mut left: Vec<Option<(usize, Track)>> = list.into_iter().map(Some).collect();
    for (k, i) in order.iter().enumerate() {
        let Some((name, track)) = left[*i].take() else { continue };
        let w: Vec<f64> = hits.iter().map(|h| h[*i].1).collect();
        // By planes where the line goes through all of them, else by its length from shape to shape.
        let along = match if c.looks.is_some() { c.follow(&track, &w) } else { Err((0.0, 0.0)) } {
            Ok(t) => Along::Planes(t),
            Err(e) => {
                note("a guide line by its length", &(name, e));
                let mut p: Vec<(f64, f64, bool)> = c.at.iter().zip(&w).map(|(v, w)| (*v, *w, false)).collect();
                if by.ring { p.push((1.0, w[0] + 1.0, false)); }
                Along::Parts(Mono::through(&p, by.ring).because(what)?)
            }
        };
        let w: Vec<f64> = if let Along::Planes(t) = &along { c.at.iter().zip(&w).map(|(v, w)| t.iter().find(|t| t.0 == *v).map_or(*w, |t| t.1)).collect() } else { w };
        let miss = (0..n).map(|j| { let p = track.d0(w[j]) - { let (t, m) = &c.lines[0]; t[j].d0(m[j].at(us[k], 0)) }; told(&(Vec3::ZERO, STAND), p) }).collect();
        c.guides.push(Guide { track, name, u: us[k], miss, along });
    }
    finish(cx, c, solid, what, if by.middle.is_some() { "middle line" } else { "loft" })
}

fn finish(cx: &Ctx, c: Course, solid: bool, what: &str, way: &str) -> Res<Body> {
    c.probe(way)?;
    // Kinks of guide lines are edges of the shape.
    let back = |g: &Guide, s: f64| -> Vec<f64> {
        let list: Vec<f64> = if g.track.ring { vec![s - 1.0, s, s + 1.0, s + 2.0] } else { vec![s] };
        list.into_iter().filter_map(|s| match &g.along {
            Along::Parts(m) => { let (a, b) = (m.at(0.0, 0), m.at(1.0, 0)); (s > a && s < b).then(|| m.back(s)) }
            Along::Planes(t) => {
                let i = t.partition_point(|n| n.1 <= s);
                if i == 0 || i == t.len() { return None; }
                let (mut lo, mut hi) = (t[i - 1], t[i]);
                let p = g.track.d0(s);
                for _ in 0..60 { let v = 0.5 * (lo.0 + hi.0); if c.ahead(&c.frame(v), p) > 0.0 { lo.0 = v } else { hi.0 = v } }
                Some(0.5 * (lo.0 + hi.0))
            }
        }).filter(|v| *v > 1e-7 && *v < 1.0 - 1e-7).collect()
    };
    let mut vs = vec![0.0, 1.0];
    let mut knots = c.at.clone();
    for g in &c.guides {
        for (s, corner) in g.track.joints() { let v = back(g, s); knots.extend(&v); if corner && c.grow != Grow::Turn || corner { vs.extend(&v); } }
        knots.extend(g.track.breaks().iter().flat_map(|s| back(g, *s)));
    }
    if let Some(s) = &c.spine { knots.extend(s.breaks()); }
    if c.closed && vs.len() == 2 { vs.push(0.5); }
    vs.sort_by(f64::total_cmp);
    vs.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    let lid = |v: f64, sign: f64| -> Res<(Vec3, Vec3)> { let s = c.stage(v).because(what)?; let o = c.plain(&s, &c.mids); Ok((o + s.d.on(o - s.c) + s.t, s.n * sign)) };
    let lids = if solid && !c.closed { Some([lid(0.0, -1.0)?, lid(1.0, 1.0)?]) } else { None };
    let b = tube::build(cx, &c, &vs, &knots, c.closed, solid, lids, what)?;
    // Every guide line lies on it, unless it only turns the shape.
    if c.grow != Grow::Turn { for g in &c.guides {
        let mut worst = (0.0f64, Vec3::ZERO);
        for k in 0..=200 {
            let v = f64::from(k) / 200.0;
            let s = c.stage(v).because(what)?;
            let (p, q) = (c.place(&s, &c.row(0, g.u, g.u), &c.shares(g.u)), c.on(g, &s, v).because(what)?);
            if p.dist(q) > worst.0 { worst = (p.dist(q), q); }
        }
        note("guide", &(g.name, worst));
        if worst.0 > 2.0 * MISS { return Err(KernelError::failed(format!("the shape would leave guide line {} by {} mm near {}", g.name, short(worst.0), say(worst.1)))); }
    } }
    Ok(b)
}

