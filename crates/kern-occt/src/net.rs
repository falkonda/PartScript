//! Surfaces between lines: a blend from one edge to another, a skin through several lines, and one through a net of crossing lines. Where
//! a line is the edge of a surface the new one goes over into that without a kink, or with equal curvature too.
//!
//! First the lines of one family are joined by the smoothest curves across, which leave the edges as they have to. What is still missing
//! to the lines of the other family is added after that, spread over the room between them. So each of them lies in the surface.
use crate::body::{Body, compound};
use crate::cross::{Cross, bump};
use crate::fail::{Explain, Res, guard, note, short};
use crate::fit;
use crate::geom::{Curve, pnt};
use crate::grow::say;
use crate::patch::{GAP, Rim, bounded, curve2};
use crate::profile::nurbs;
use crate::rail::Track;
use crate::spline::Fast;
use kern_math::Vec3;
use kern_script::kernel::{Ctx, Join, KernelError, Nurbs, Rail};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{BSplineSurface, Surface};
use occt_topo::{Location, Orientation};
use rayon::prelude::*;
use std::sync::Arc;

const WHAT: &str = "no surface runs through these lines";
/// How near the surface comes to what was worked out.
const CLOSE: f64 = 1e-8;
/// Lines of a net may miss each other by this.
const MISS: f64 = 0.01;
/// How far the surface may run beside a line, as a part of its size, so that it can go over into the surfaces beside it.
const AWAY: f64 = 0.02;

/// The part of its line that a track is at, for a part of the way that all of them share.
enum Map { Same, Even(Vec<(f64, f64)>), Smooth(Cross, Vec<f64>) }

impl Map {
    fn at(&self, s: f64, k: usize) -> f64 {
        match self {
            Map::Same => [s, 1.0, 0.0][k],
            Map::Even(p) => { let i = p[1..p.len() - 1].partition_point(|x| x.0 <= s); let ((a, x), (b, y)) = (p[i], p[i + 1]); let g = (y - x) / (b - a); [x + (s - a) * g, g, 0.0][k] }
            Map::Smooth(c, v) => c.blend(s, k, v),
        }
    }
    /// The way back.
    fn back(&self, x: f64) -> f64 {
        match self {
            Map::Same => x,
            Map::Even(p) => { let i = p[1..p.len() - 1].partition_point(|q| q.1 <= x); let ((a, x0), (b, y)) = (p[i], p[i + 1]); a + (x - x0) * (b - a) / (y - x0) }
            Map::Smooth(..) => {
                let (mut a, mut b) = (0.0, 1.0);
                let mut s = x.clamp(0.0, 1.0);
                for _ in 0..80 {
                    let d = self.at(s, 0) - x;
                    if d.abs() < 1e-14 { break; }
                    if d > 0.0 { b = s } else { a = s }
                    let n = s - d / self.at(s, 1);
                    s = if n > a && n < b { n } else { 0.5 * (a + b) };
                }
                s
            }
        }
    }
    fn breaks(&self) -> Vec<f64> { match self { Map::Smooth(c, _) => c.at[1..c.at.len().max(2) - 1].to_vec(), _ => vec![] } }
}

/// A smooth map through places that grow.
fn smooth(at: &[f64], to: &[f64]) -> Option<Map> {
    if at.len() < 2 { return None; }
    if at.iter().zip(to).all(|(a, b)| (a - b).abs() < 1e-12) { return Some(Map::Same); }
    let v: Vec<f64> = to.iter().copied().chain([0.0; 4]).collect();
    let c = Cross::new(at.to_vec(), [0, 0])?;
    let n = 40 * at.len();
    (0..=n).all(|i| c.blend(at[0] + (at[at.len() - 1] - at[0]) * i as f64 / n as f64, 1, &v) > 0.05).then_some(Map::Smooth(c, v))
}

/// Lines of the second family, each where it crosses the others.
struct Guide { track: Track, map: Map, s: f64, /** What the surface without them has there. */ row: Vec<Vec3>, /** What of its ends is not kept, so that the edges are: directions, then bends. */ miss: [Vec3; 4] }

struct Skin { tracks: Vec<Track>, maps: Vec<Map>, cross: Cross, guides: Vec<Guide>, across: Option<Cross>, /** What the guides add to the directions and bends at the ends, along the edge and out of it. */ more: Vec<[f64; 8]>, pieces: Vec<Piece> }

/// What lies between two corners. For the first and the last line, at its start and at its end, what brings it together with the next piece:
/// how much further to the side it leaves the edge, and what the bend gets along the edge and out of it.
struct Piece { a: f64, b: f64, add: [[[f64; 3]; 2]; 2] }

fn mix(w: &[f64], v: &[Vec3]) -> Vec3 { w.iter().zip(v).fold(Vec3::ZERO, |s, (w, v)| s + *v * *w) }

impl Skin {
    fn n(&self) -> usize { self.tracks.len() }

    /// What stands along one curve across: its places, then direction and bend at both ends.
    fn row(&self, s: f64, lean: f64) -> Vec<Vec3> {
        let n = self.n();
        let part = |i: usize| (self.maps[i].at(s, 0), self.maps[i].at(lean, 0));
        let mut out: Vec<Vec3> = (0..n).map(|i| self.tracks[i].at(part(i).0, part(i).1).p).collect();
        out.extend([Vec3::ZERO; 4]);
        let add = self.across.as_ref().map(|c| c.weights(s, 0));
        let piece = self.pieces.iter().find(|p| lean >= p.a && lean <= p.b);
        let corner = |e: usize, k: usize| piece.map_or(0.0, |p| { let x = (s - p.a) / (p.b - p.a); p.add[e][0][k] * bump(x, 0) + p.add[e][1][k] * bump(1.0 - x, 0) });
        for (e, i, next) in [(0, 0, 1), (1, n - 1, n - 2)] {
            let t = &self.tracks[i];
            if t.join == Join::Touch { continue; }
            let a = t.at(part(i).0, part(i).1);
            let Some(b) = &a.beside else { continue };
            let sign = if e == 0 { 1.0 } else { -1.0 };
            let step = (self.cross.at[next] - self.cross.at[i]).abs();
            let way = out[next] - a.p;
            let gap = way.norm();
            let c = way / gap.max(1e-300);
            // Out of the face, and as much to the side as the other line lies there.
            let side = c.dot(a.t).clamp(-0.9, 0.9);
            let d = (b.out + a.t * (side / (1.0 - side * side).sqrt() + corner(e, 0))).normalized().unwrap_or(b.out);
            // An arc that begins like this and ends there is so much longer than its chord.
            let turn = d.angle(c);
            let long = if turn < 1e-4 { 1.0 } else if turn < 2.2 { turn / turn.sin() } else { 2.2 / 2.2f64.sin() };
            let mut d = d * (sign * t.full * gap * long / step);
            let mut bend = a.t * corner(e, 1) + b.out * corner(e, 2);
            if let Some(w) = &add {
                let sum = |k: usize| w.iter().zip(&self.more).map(|(w, m)| w * m[4 * e + k]).sum::<f64>();
                d = d + a.t * sum(0) + b.out * sum(1);
                bend += a.t * sum(2) + b.out * sum(3);
            }
            out[n + 2 * e] = d;
            out[n + 2 * e + 1] = b.n * b.bends(d) + bend;
        }
        out
    }

    /// Lets the pieces on both sides of each corner have one curve in common there.
    fn meet(&mut self, ends: &[f64], ring: bool) {
        self.pieces = ends.windows(2).map(|w| Piece { a: w[0], b: w[1], add: [[[0.0; 3]; 2]; 2] }).collect();
        let m = self.pieces.len();
        let n = self.n();
        for k in if ring { 0 } else { 1 }..m {
            // The piece before the corner, and the one after it.
            let (x, y) = ((k + m - 1) % m, k);
            let (p, q) = ((self.pieces[x].b, 0.5 * (self.pieces[x].a + self.pieces[x].b)), (self.pieces[y].a, 0.5 * (self.pieces[y].a + self.pieces[y].b)));
            for e in 0..2 {
                let i = if e == 0 { 0 } else { n - 1 };
                if self.tracks[i].join == Join::Touch { continue; }
                let at = |(s, lean): (f64, f64)| { let a = self.tracks[i].at(self.maps[i].at(s, 0), self.maps[i].at(lean, 0)); a.beside.map(|b| (a.t, b)) };
                let Some(((t, a), (r, b))) = at(p).zip(at(q)) else { continue };
                if t.angle(r) < 1e-6 && a.n.angle(b.n) < 1e-6 { continue; }
                // Both tangent planes hold only one direction, if they are not the same.
                let mid = a.out + b.out;
                let turned = a.n.cross(b.n);
                let c = if turned.norm() > 0.01 { let c = turned.normalized().unwrap_or(mid); if c.dot(mid) < 0.0 { -c } else { c } } else { mid.normalized().unwrap_or(a.out) };
                let now = |s: &Self, (at, lean): (f64, f64), t: Vec3, out: Vec3| { let d = s.row(at, lean)[n + 2 * e]; d.dot(t) / d.dot(out) };
                let (u, v) = (c.dot(t) / c.dot(a.out), c.dot(r) / c.dot(b.out));
                if !(u.abs() < 20.0 && v.abs() < 20.0) { continue; }
                // The other end of a piece may have changed what is asked for here only by nothing: its part is gone by then.
                let (u, v) = (u - now(self, p, t, a.out), v - now(self, q, r, b.out));
                self.pieces[x].add[e][1][0] = u;
                self.pieces[y].add[e][0][0] = v;
                if self.tracks[i].join < Join::Curved || turned.norm() <= 0.01 { continue; }
                let (d, f) = (self.row(p.0, p.1)[n + 2 * e], self.row(q.0, q.1)[n + 2 * e]);
                let (k1, k2, g) = (a.bends(d), b.bends(f), a.n.dot(b.n));
                let z = (a.n * (k1 - g * k2) + b.n * (k2 - g * k1)) / (1.0 - g * g);
                self.pieces[x].add[e][1][1..].copy_from_slice(&[z.dot(t), z.dot(a.out)]);
                self.pieces[y].add[e][0][1..].copy_from_slice(&[z.dot(r), z.dot(b.out)]);
            }
        }
    }

    /// How a guide is away from the surface without it.
    fn miss(&self, g: &Guide, v: f64) -> Vec3 {
        let mut x = g.track.d0(g.map.at(v, 0)) - mix(&self.cross.weights(v, 0), &g.row);
        let k = &self.cross.at;
        for (e, l) in [k[1] - k[0], k[k.len() - 1] - k[k.len() - 2]].into_iter().enumerate() {
            let at = if e == 0 { v - k[0] } else { k[k.len() - 1] - v } / l;
            let sign = if e == 0 { 1.0 } else { -1.0 };
            x = x - g.miss[2 * e] * (sign * l * bump(at, 1)) - g.miss[2 * e + 1] * (l * l * bump(at, 2));
        }
        x
    }

    fn places(&self, us: &[f64], vs: &[f64], lean: f64) -> Vec<Vec3> {
        let w: Vec<Vec<f64>> = vs.iter().map(|v| self.cross.weights(*v, 0)).collect();
        let miss: Vec<Vec<Vec3>> = self.guides.par_iter().map(|g| vs.iter().map(|v| self.miss(g, *v)).collect()).collect();
        us.par_iter().map(|s| {
            let row = self.row(*s, lean);
            let b = self.across.as_ref().map(|c| c.weights(*s, 0));
            w.iter().enumerate().map(|(j, w)| { let p = mix(w, &row); b.as_ref().map_or(p, |b| miss.iter().zip(b).fold(p, |p, (m, b)| p + m[j] * *b)) }).collect::<Vec<_>>()
        }).collect::<Vec<_>>().concat()
    }
}

/// Lets each line run the way of the one before it, and a ring begin beside its start.
fn aligned(t: &mut [Track]) -> Res<()> {
    if t.iter().any(|x| x.ring != t[0].ring) { return Err(KernelError::failed("some of the lines are closed and some are not").hint("cut the closed ones, or close the others")); }
    let ring = t[0].ring;
    // A ring begins at a corner, if it has one.
    if ring && let Some((s, _)) = t[0].joints().into_iter().find(|j| j.1) { t[0].begin(s); }
    for i in 1..t.len() {
        const N: usize = 64;
        let was: Vec<Vec3> = (0..=N).map(|k| t[i - 1].d0(k as f64 / N as f64)).collect();
        let far = |x: &Track, from: f64| (0..N).map(|k| x.d0((from + k as f64 / N as f64).rem_euclid(1.0)).dist(was[k]).powi(2)).sum::<f64>();
        if !ring {
            let (a, b) = (t[i].d0(0.0), t[i].d0(1.0));
            if was[0].dist(b).powi(2) + was[N].dist(a).powi(2) < (was[0].dist(a).powi(2) + was[N].dist(b).powi(2)) * (1.0 - 1e-9) { t[i].turn(); }
            continue;
        }
        let corners: Vec<f64> = t[i].joints().into_iter().filter(|j| j.1).map(|j| j.0).collect();
        let mut best = (f64::INFINITY, false, 0.0);
        for back in [false, true] {
            if back { t[i].turn(); }
            let list: Vec<f64> = if corners.is_empty() { (0..N).map(|k| k as f64 / N as f64).collect() } else { t[i].joints().into_iter().filter(|j| j.1).map(|j| j.0).collect() };
            for s in list { let d = far(&t[i], s); if d < best.0 * (1.0 - 1e-9) { best = (d, back, s); } }
        }
        if !best.1 { t[i].turn(); }
        let mut s = best.2;
        if corners.is_empty() {
            // Down to where the lines lie nearest: by thirds, then through three places.
            let (mut a, mut b) = (s - 1.0 / N as f64, s + 1.0 / N as f64);
            for _ in 0..24 { let (p, q) = (a + (b - a) / 3.0, b - (b - a) / 3.0); if far(&t[i], p) < far(&t[i], q) { b = q } else { a = p } }
            let (m, h) = (0.5 * (a + b), 1e-3);
            let (x, y, z) = (far(&t[i], m - h), far(&t[i], m), far(&t[i], m + h));
            s = if x + z - 2.0 * y > 0.0 { m + 0.5 * h * (x - z) / (x + z - 2.0 * y) } else { m };
            if (s - best.2).abs() < 1e-9 { s = best.2; }
        }
        t[i].begin(s);
    }
    Ok(())
}

/// Where two lines cross: the parts of both walks, and how far they miss each other.
pub(crate) fn crossing(a: &Track, b: &Track) -> (f64, f64, f64) {
    const N: usize = 96;
    let line = |t: &Track| -> Vec<Vec3> { (0..=N).map(|i| t.d0(i as f64 / N as f64)).collect() };
    let (p, q) = (line(a), line(b));
    let mut near: Vec<(f64, usize, usize)> = (0..=N).flat_map(|i| (0..=N).map(move |j| (i, j))).map(|(i, j)| (p[i].dist(q[j]), i, j)).collect();
    near.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut best = (f64::INFINITY, 0.0, 0.0);
    for (_, i, j) in near.into_iter().take(4) {
        let (mut s, mut t) = (i as f64 / N as f64, j as f64 / N as f64);
        let far = |s: f64, t: f64| a.d0(s).dist(b.d0(t));
        for _ in 0..60 {
            let (x, y) = (a.at(s, 0.5), b.at(t, 0.5));
            let (u, v, r) = (x.t * a.len(), y.t * b.len(), y.p - x.p);
            let (uu, uv, vv) = (u.dot(u), u.dot(v), v.dot(v));
            let det = uu * vv - uv * uv;
            if det < 1e-9 * uu * vv { break; }
            let (ds, dt) = ((r.dot(u) * vv - r.dot(v) * uv) / det, (r.dot(u) * uv - r.dot(v) * uu) / det);
            let next = |x: f64, d: f64, ring: bool| { let x = x + d.clamp(-0.05, 0.05); if ring { x.rem_euclid(1.0) } else { x.clamp(0.0, 1.0) } };
            let (n, m) = (next(s, ds, a.ring), next(t, dt, b.ring));
            let done = (n - s).abs() + (m - t).abs() < 1e-14;
            (s, t) = (n, m);
            if done { break; }
        }
        let d = far(s, t);
        if d < best.0 { best = (d, s, t); }
    }
    (best.1, best.2, best.0)
}

pub fn over(cx: &Ctx, across: &[Rail<'_, Body>], along: &[Rail<'_, Body>]) -> Res<Body> { guard(WHAT, || through(cx, across, along)) }

fn through(cx: &Ctx, across: &[Rail<'_, Body>], along: &[Rail<'_, Body>]) -> Res<Body> {
    if across.len() < 2 { return Err(KernelError::failed("a surface between lines needs at least two of them")); }
    let mut tracks = across.iter().map(Track::new).collect::<Res<Vec<_>>>()?;
    let mut guides = along.iter().map(Track::new).collect::<Res<Vec<_>>>()?;
    if let Some(i) = guides.iter().position(|g| g.ring) { return Err(KernelError::failed(format!("line {} of the second direction is closed", i + 1)).hint("closed lines belong into the first direction")); }
    // The order of the walk along the first guide, whatever the order in which they were chosen.
    if let Some(g) = guides.first() {
        let mut at: Vec<(f64, Track)> = tracks.into_iter().map(|t| (crossing(&t, g).1, t)).collect();
        if at[0].0 > at[at.len() - 1].0 { at.reverse(); }
        at.sort_by(|a, b| a.0.total_cmp(&b.0));
        tracks = at.into_iter().map(|x| x.1).collect();
    }
    let n = tracks.len();
    if let Some(i) = tracks[1..n - 1].iter().position(|t| t.join != Join::Touch) { return Err(KernelError::failed(format!("line {} lies between others, so the surface cannot go over into the one beside it", i + 2)).hint("only the first and the last line can do that")); }
    aligned(&mut tracks)?;
    let ring = tracks[0].ring;
    // Edges of a solid have two faces.
    for (i, j) in [(0, 1), (n - 1, n - 2)] {
        let to: Vec<Vec3> = (0..=64).map(|k| tracks[j].d0(f64::from(k) / 64.0)).collect();
        tracks[i].choose(|s| to[(s * 64.0).round() as usize]);
    }
    if let Some(t) = tracks.iter().chain(&guides).find(|t| t.join != Join::Touch && !t.sided()) { return Err(KernelError::failed(format!("there is no face beside the line at {}", say(t.d0(0.5))))); }

    // Where the lines of both families cross.
    let mut cuts: Vec<(f64, bool)> = vec![];
    let mut at: Vec<f64> = vec![];
    let mut maps: Vec<Map> = vec![];
    let mut ways: Vec<Map> = vec![];
    let mut size = tracks.iter().map(Track::len).fold(0.0, f64::max);
    let reach: Vec<f64> = (1..n).map(|i| (0..32).map(|k| { let s = (f64::from(k) + 0.5) / 32.0; tracks[i].d0(s).dist(tracks[i - 1].d0(s)) }).sum::<f64>() / 32.0).collect();
    if let Some(i) = reach.iter().position(|r| *r < 1e-6) { return Err(KernelError::failed(format!("lines {} and {} lie in the same place", i + 1, i + 2))); }
    let mut v = vec![0.0];
    for r in &reach { v.push(v[v.len() - 1] + r); }
    size = size.max(v[n - 1]);
    if guides.is_empty() {
        let whole = v[n - 1];
        v.iter_mut().for_each(|x| *x /= whole);
        v[n - 1] = 1.0;
    } else {
        let hit: Vec<Vec<(f64, f64, f64)>> = tracks.iter().map(|t| guides.iter().map(|g| crossing(t, g)).collect()).collect();
        for (i, r) in hit.iter().enumerate() { for (j, h) in r.iter().enumerate() { if h.2 > MISS { return Err(KernelError::failed(format!("line {} of the first direction and line {} of the second one do not meet, they are {} mm apart near {}", i + 1, j + 1, short(h.2), say(tracks[i].d0(h.0)))).hint("each line has to cross all lines of the other direction")); } } }
        // The guides run from the first to the last line, and stand side by side.
        let mut back = vec![];
        for (j, g) in guides.iter_mut().enumerate() { let b = hit[0][j].1 > hit[n - 1][j].1; if b { g.turn(); } back.push(b); }
        let hit: Vec<Vec<(f64, f64)>> = hit.iter().map(|r| r.iter().zip(&back).map(|(h, b)| (h.0, if *b { 1.0 - h.1 } else { h.1 })).collect()).collect();
        let mut order: Vec<usize> = (0..guides.len()).collect();
        if ring {
            // The ring begins at the first guide.
            order.sort_by(|a, b| hit[0][*a].0.total_cmp(&hit[0][*b].0));
        } else { order.sort_by(|a, b| hit[0][*a].0.total_cmp(&hit[0][*b].0)); }
        let mut left: Vec<Option<Track>> = guides.into_iter().map(Some).collect();
        guides = order.iter().filter_map(|i| left[*i].take()).collect();
        let hit: Vec<Vec<(f64, f64)>> = hit.iter().map(|r| order.iter().map(|i| r[*i]).collect()).collect();
        for w in 1..n { for (j, g) in guides.iter().enumerate() { if hit[w][j].1 <= hit[w - 1][j].1 + 1e-6 { return Err(KernelError::failed(format!("the line at {} crosses the others in another order than the rest", say(g.d0(hit[w][j].1))))); } } }
        let m = guides.len();
        // Along the first family: the places of the guides as the mean of what the lines say.
        let mut parts: Vec<Vec<f64>> = hit.iter().map(|r| r.iter().map(|h| h.0).collect()).collect();
        if ring { for (t, p) in tracks.iter_mut().zip(&mut parts) {
            let from = p[0];
            t.begin(t_shift(t, from));
            for x in p.iter_mut() { *x = (*x - from).rem_euclid(1.0); if *x > 1.0 - 1e-9 { *x = 0.0; } }
        } }
        for p in &parts { if p.windows(2).any(|w| w[1] <= w[0] + 1e-6) { return Err(KernelError::failed("the lines of the second direction cross each other, or do not stand in the same order everywhere")); } }
        // With two of them or more the outer ones are its sides.
        let trim = m > 1 && !ring;
        for p in &mut parts { let (a, b) = if trim { (p[0], p[m - 1]) } else { (0.0, 1.0) }; if trim { p.push(a); p.push(b); } else { p.push(0.0); p.push(1.0); } }
        at = (0..m).map(|j| parts.iter().map(|p| (p[j] - p[m]) / (p[m + 1] - p[m])).sum::<f64>() / n as f64).collect();
        for p in &parts {
            let (mut s, mut x) = (at.clone(), p[..m].to_vec());
            if !trim { if s[0] > 1e-9 { s.insert(0, 0.0); x.insert(0, 0.0); } if s[s.len() - 1] < 1.0 - 1e-9 { s.push(1.0); x.push(1.0); } }
            maps.push(smooth(&s, &x).ok_or_else(|| KernelError::failed("the lines cross at very uneven distances").hint("let the lines of the second direction stand more evenly"))?);
        }
        v = (0..n).map(|i| hit[i].iter().zip(&hit[0]).zip(&hit[n - 1]).map(|((h, a), b)| (h.1 - a.1) / (b.1 - a.1)).sum::<f64>() / m as f64).collect();
        for j in 0..m { let x: Vec<f64> = hit.iter().map(|r| r[j].1).collect(); ways.push(smooth(&v, &x).ok_or_else(|| KernelError::failed("the lines cross at very uneven distances").hint("let the lines of the first direction stand more evenly"))?); }
    }

    // Corners make faces of their own. Lines with as many of them match corner by corner.
    let corners: Vec<Vec<f64>> = tracks.iter().map(|t| { let mut c: Vec<f64> = t.joints().into_iter().filter(|j| j.1).map(|j| j.0).filter(|s| *s > 1e-9 && *s < 1.0 - 1e-9).collect(); c.sort_by(f64::total_cmp); c }).collect();
    if maps.is_empty() {
        let k = corners[0].len();
        if k > 0 && corners.iter().all(|c| c.len() == k) {
            let mean: Vec<f64> = (0..k).map(|i| corners.iter().map(|c| c[i]).sum::<f64>() / n as f64).collect();
            cuts = mean.iter().map(|s| (*s, true)).collect();
            maps = corners.iter().map(|c| Map::Even(std::iter::once((0.0, 0.0)).chain(mean.iter().copied().zip(c.iter().copied())).chain([(1.0, 1.0)]).collect())).collect();
        } else { maps = (0..n).map(|_| Map::Same).collect(); }
    }
    if cuts.is_empty() { cuts = corners.iter().zip(&maps).flat_map(|(c, m)| c.iter().map(|s| (m.back(*s), true)).collect::<Vec<_>>()).filter(|c| c.0 > 1e-9 && c.0 < 1.0 - 1e-9).collect(); }
    if ring && cuts.is_empty() { cuts.push((at.iter().copied().filter(|s| *s > 0.2 && *s < 0.8).min_by(|a, b| (a - 0.5).abs().total_cmp(&(b - 0.5).abs())).unwrap_or(0.5), false)); }
    let mut ends: Vec<f64> = [0.0, 1.0].into_iter().chain(cuts.iter().map(|c| c.0)).collect();
    ends.sort_by(f64::total_cmp);
    ends.dedup_by(|a, b| (*a - *b).abs() < 1e-7);

    let level = |t: &Track| t.join as usize;
    let cross = Cross::new(v.clone(), [level(&tracks[0]), level(&tracks[n - 1])]).because(WHAT)?;
    let mut skin = Skin { tracks, maps, cross, guides: vec![], across: None, more: vec![], pieces: vec![] };
    skin.meet(&ends, ring);
    if !guides.is_empty() {
        // What the guides ask for at the ends, beside what would be there without them.
        let across = if ring { Cross::ring(at.clone(), 1.0) } else { Cross::new(at.clone(), [0, 0]) }.because(WHAT)?;
        let mut more = vec![];
        let ask = |j: usize, v: f64, skin: &Skin, e: usize, guides: &[Track], ways: &[Map]| -> Option<[Vec3; 5]> {
            let i = if e == 0 { 0 } else { n - 1 };
            let g = guides[j].at(ways[j].at(v, 0), 0.5);
            let speed = guides[j].len() * ways[j].at(v, 1);
            let a = skin.tracks[i].at(skin.maps[i].at(at[j], 0), skin.maps[i].at(0.5, 0));
            let b = a.beside?;
            Some([g.t * speed, g.k * (speed * speed) + g.t * (guides[j].len() * ways[j].at(v, 2)), a.t, b.out, b.n])
        };
        for (j, s) in at.iter().enumerate() {
            let row = skin.row(*s, if *s < 0.5 { s + 0.01 } else { s - 0.01 });
            let mut m = [0.0; 8];
            for e in 0..2 {
                if skin.tracks[if e == 0 { 0 } else { n - 1 }].join == Join::Touch { continue; }
                let [d, dd, t, out, nn] = ask(j, v[if e == 0 { 0 } else { n - 1 }], &skin, e, &guides, &ways).because(WHAT)?;
                let lift = (d.dot(nn) / d.norm()).abs().min(1.0).asin().to_degrees();
                if lift > 5.0 { return Err(KernelError::failed(format!("the line at {} leaves the surface beside the edge at an angle of {}°, so the new surface cannot follow both", say(row[if e == 0 { 0 } else { n - 1 }]), short((lift * 10.0).round() / 10.0))).hint("let the line begin along that surface, or let the new one only touch the edge")); }
                let was = row[n + 2 * e];
                let x = d - was;
                let y = dd - nn * dd.dot(nn);
                [m[4 * e], m[4 * e + 1], m[4 * e + 2], m[4 * e + 3]] = [x.dot(t), x.dot(out), y.dot(t), y.dot(out)];
            }
            more.push(m);
        }
        skin.across = Some(across);
        skin.more = more;
        let mut list = vec![];
        for (j, (track, map)) in guides.into_iter().zip(ways).enumerate() {
            let row = skin.row(at[j], if at[j] < 0.5 { at[j] + 0.01 } else { at[j] - 0.01 });
            let mut miss = [Vec3::ZERO; 4];
            for e in 0..2 {
                let i = if e == 0 { 0 } else { n - 1 };
                let l = level(&skin.tracks[i]);
                let g = track.at(map.at(v[i], 0), 0.5);
                let speed = track.len() * map.at(v[i], 1);
                if l > 0 { miss[2 * e] = g.t * speed - row[n + 2 * e]; }
                if l > 1 { miss[2 * e + 1] = g.k * (speed * speed) + g.t * (track.len() * map.at(v[i], 2)) - row[n + 2 * e + 1]; }
            }
            list.push(Guide { track, map, s: at[j], row, miss });
        }
        skin.guides = list;
    }

    // Which way it looks: as the faces beside its edges do.
    let own = |e: usize| -> f64 { let t = &skin.tracks[if e == 0 { 0 } else { n - 1 }]; if !t.sided() { return 0.0; } (0..16).map(|k| { let s = (f64::from(k) + 0.5) / 16.0; let a = t.at(s, s); a.beside.map_or(0.0, |b| a.t.cross(b.out).dot(b.n) * if e == 0 { 1.0 } else { -1.0 }) }).sum::<f64>() / 16.0 };
    let look = [own(0), own(1)].into_iter().find(|x| x.abs() > 0.5);
    let back = look.map_or_else(|| ring && clockwise(&skin.tracks), |x| x < 0.0);

    let mut bodies = vec![];
    let mut off = (0.0, Vec3::ZERO);
    let last = ends.len() - 2;
    for (i, w) in ends.windows(2).enumerate() {
        cx.cancel.is_cancelled().then(|| Err::<(), _>(KernelError::cancelled())).transpose()?;
        let (body, o) = face(cx, &skin, w[0], w[1], [i == 0 && !ring, i == last && !ring], back, size)?;
        if o.0 > off.0 { off = o; }
        bodies.push(body);
    }
    let body = if bodies.len() == 1 { bodies.remove(0) } else {
        let mut v = crate::skin::sew(cx, &bodies.iter().collect::<Vec<_>>(), 1e-4)?;
        if v.len() != 1 { note(WHAT, &v.len()); return Err(KernelError::failed(WHAT)); }
        v.remove(0)
    };
    let bad = crate::ask::check(&body)?;
    if !bad.is_empty() || body.mass()?.area <= 0.0 { note("net", &bad); return Err(KernelError::failed("the surface would run into itself").hint("change the lines, or make it weaker at its edges")); }
    if off.0 > GAP { cx.remark(format!("the surface runs {} mm beside the line at {}, because it goes over into the surfaces at its edges", short(off.0), say(off.1)), "let the line begin and end with the direction and the bend of these surfaces"); }
    Ok(body)
}

/// Where a ring has to begin so that `from` becomes its start.
fn t_shift(t: &Track, from: f64) -> f64 { t.start() + from }

/// Whether closed lines run against the clock for one who looks against the way to the next one.
fn clockwise(t: &[Track]) -> bool {
    const N: usize = 64;
    let line = |t: &Track| -> Vec<Vec3> { (0..N).map(|i| t.d0(i as f64 / N as f64)).collect() };
    let (p, q) = (line(&t[0]), line(&t[1]));
    let mid = |p: &[Vec3]| p.iter().fold(Vec3::ZERO, |s, p| s + *p) / N as f64;
    let o = mid(&p);
    (0..N).fold(Vec3::ZERO, |s, i| s + (p[i] - o).cross(p[(i + 1) % N] - o)).dot(mid(&q) - o) < 0.0
}

pub fn spline(s: &fit::Sheet) -> Res<Surface> {
    let poles: Vec<_> = s.poles.iter().map(|p| pnt(*p)).collect();
    Ok(Surface::BSpline(BSplineSurface::new(&poles, s.across, &s.u.at, &s.v.at, &s.u.times, &s.v.times, fit::DEGREE as i32, fit::DEGREE as i32, false, false).because(WHAT)?))
}

/// The curve of a surface at one of its sides.
fn side(f: impl Fn(f64) -> Vec3, breaks: &[f64]) -> Res<Rim> {
    let s = fit::curve(breaks, CLOSE, |t| Some(f(t)), |t, x| f(t).dist(x)).because(WHAT)?;
    let knots = s.knots.at.iter().zip(&s.knots.times).flat_map(|(k, n)| std::iter::repeat_n(*k, *n as usize)).collect();
    Ok(Rim::new(Curve::new(nurbs(&Nurbs { degree: fit::DEGREE, knots, poles: s.poles, weights: vec![] })?, None, breaks[0], breaks[breaks.len() - 1]), None))
}

/// The face of a whole surface between two places along `u`.
pub fn framed(s: Surface, fast: &Fast, sheet: &fit::Sheet, [a, b]: [f64; 2]) -> Res<occt_topo::Face> {
    let (us, vs) = (&sheet.u.at, &sheet.v.at);
    let mut run = vec![side(|u| fast.d1(u, 0.0).0, us)?, side(|v| fast.d1(b, v).0, vs)?, side(|u| fast.d1(u, 1.0).0, us)?, side(|v| fast.d1(a, v).0, vs)?];
    (run[2].rev, run[3].rev) = (true, true);
    let on = |k: usize| -> Res<HCurve2d> { let r = &run[k]; curve2(fit::curve(&[r.c.a, r.c.b], CLOSE, |t| Some(match k { 0 => Vec3::new(t, 0.0, 0.0), 1 => Vec3::new(b, t, 0.0), 2 => Vec3::new(t, 1.0, 0.0), _ => Vec3::new(a, t, 0.0) }), |_, _| 0.0).because(WHAT)?) };
    bounded(&run, Some((Arc::new(s), Location::default())), &Some(&on), 1e-7)
}

type Off = (f64, Vec3);

/// The piece between two corners. `free` says at which of its sides it may still be turned to go over into a surface there.
fn face(cx: &Ctx, skin: &Skin, a: f64, b: f64, free: [bool; 2], back: bool, size: f64) -> Res<(Body, Off)> {
    let lean = 0.5 * (a + b);
    let n = skin.n();
    let within = |s: &f64| *s > a + 1e-6 * (b - a) && *s < b - 1e-6 * (b - a);
    let mut us: Vec<f64> = vec![a, b];
    for (t, m) in skin.tracks.iter().zip(&skin.maps) { us.extend(t.joints().iter().map(|j| j.0).chain(t.breaks()).map(|s| m.back(s))); us.extend(m.breaks()); }
    us.extend(skin.guides.iter().map(|g| g.s));
    us.retain(|s| *s == a || *s == b || within(s));
    us.sort_by(f64::total_cmp);
    us.dedup_by(|x, y| (*x - *y).abs() < 1e-6 * (b - a));
    let mut vs = skin.cross.at.clone();
    let inner = |v: &f64| *v > 1e-6 && *v < 1.0 - 1e-6 && !skin.cross.at.iter().any(|k| (k - v).abs() < 1e-6);
    let mut more: Vec<f64> = skin.guides.iter().flat_map(|g| g.track.joints().iter().map(|j| j.0).chain(g.track.breaks()).map(|s| g.map.back(s)).collect::<Vec<_>>()).filter(inner).collect();
    more.sort_by(f64::total_cmp);
    more.dedup_by(|x, y| (*x - *y).abs() < 1e-6);
    vs.extend(more);
    vs.sort_by(f64::total_cmp);
    let mut sheet = fit::surface(&us, &vs, CLOSE, |us, vs| Some(skin.places(us, vs, lean)).filter(|p| p.iter().all(|p| p.is_finite()))).because(WHAT)?;
    note("net", &(sheet.u.at.len(), sheet.v.at.len()));
    let mut surf = spline(&sheet)?;
    let mut fast = Fast::of(&surf, crate::geom::at).because(WHAT)?;

    // Now the sides, where guides are edges of surfaces: only square to these surfaces, so that no line is lost.
    for level in [Join::Tangent, Join::Curved] {
        let ends: Vec<(usize, &Guide, f64, f64)> = [(0, skin.guides.first(), a), (1, skin.guides.last(), b)].into_iter().filter_map(|(e, g, s)| {
            let g = g.filter(|g| free[e] && g.track.join >= level && (g.s - s).abs() < 1e-9)?;
            let next = skin.guides.iter().map(|g| (g.s - s).abs()).filter(|d| *d > 1e-9).fold(b - a, f64::min);
            Some((e, g, s, next))
        }).collect();
        if ends.is_empty() { continue; }
        let turn = |v: f64| -> Option<Vec<(usize, f64, f64, Vec3)>> {
            ends.iter().map(|(e, g, s, l)| {
                let sign = if *e == 0 { 1.0 } else { -1.0 };
                let x = g.track.at(g.map.at(v, 0), 0.5).beside?;
                let d = fast.d2(*s, v);
                let more = if level == Join::Tangent { x.n * (-x.n.dot(d[1]) * sign * l) } else { x.n * ((x.bends(d[1] - x.n * x.n.dot(d[1])) - x.n.dot(d[3])) * l * l) };
                Some((*e, *s, *l, more))
            }).collect()
        };
        let mut us = us.clone();
        for (e, _, s, l) in &ends { let x = if *e == 0 { s + l } else { s - l }; if within(&x) { us.push(x); } }
        us.sort_by(f64::total_cmp);
        us.dedup_by(|x, y| (*x - *y).abs() < 1e-6 * (b - a));
        let k = if level == Join::Tangent { 1 } else { 2 };
        let next = fit::surface(&us, &sheet.v.at, CLOSE, |us, vs| {
            let add = vs.par_iter().map(|v| turn(*v)).collect::<Option<Vec<_>>>()?;
            Some(us.par_iter().map(|u| { let row = fast.row(*u); vs.iter().zip(&add).map(|(v, add)| add.iter().fold(row.at(&fast.base(*v)).0, |p, (_, s, l, m)| p + *m * bump((u - s).abs() / l, k))).collect::<Vec<_>>() }).collect::<Vec<_>>().concat())
        }).because(WHAT)?;
        note("side", &(level, next.u.at.len(), next.v.at.len()));
        sheet = next;
        surf = spline(&sheet)?;
        fast = Fast::of(&surf, crate::geom::at).because(WHAT)?;
    }

    // How far it runs beside its lines.
    let mut off: Off = (0.0, Vec3::ZERO);
    let mut rim = 0.0f64;
    for i in 0..=200 {
        let s = a + (b - a) * f64::from(i) / 200.0;
        for (k, t) in skin.tracks.iter().enumerate() {
            let (p, q) = (t.at(skin.maps[k].at(s, 0), skin.maps[k].at(lean, 0)).p, fast.d1(s, skin.cross.at[k]).0);
            let d = p.dist(q);
            if k == 0 || k == n - 1 { rim = rim.max(d); }
            if d > off.0 { off = (d, p); }
        }
        let v = f64::from(i) / 200.0;
        for g in skin.guides.iter().filter(|g| g.s > a - 1e-9 && g.s < b + 1e-9) { let p = g.track.d0(g.map.at(v, 0)); let d = p.dist(fast.d1(g.s, v).0); if d > off.0 { off = (d, p); } }
    }
    note("off", &(off, rim));
    if rim > GAP { return Err(KernelError::failed(format!("the surface cannot go over into all of its edges at once, it would be {} mm off near {}", short(rim), say(off.1))).hint("let the lines meet the edges without a kink, or let one of the edges only touch")); }
    if off.0 > AWAY * size { return Err(KernelError::failed(format!("the surface would run {} mm beside the line at {}", short(off.0), say(off.1))).hint("let the line begin and end with the direction and the bend of the surfaces there, or let the new one only touch them")); }

    // Its border: the first line, up at one end, the last line back, and down again.
    type Foot<'a> = Box<dyn Fn(f64) -> Vec3 + 'a>;
    let mut run: Vec<Rim> = vec![];
    let mut foot: Vec<Foot<'_>> = vec![];
    let lines = |i: usize, v: f64| -> Res<Vec<(Rim, Foot<'_>)>> {
        let (t, m) = (&skin.tracks[i], &skin.maps[i]);
        Ok(t.cut(m.at(a, 0), m.at(b, 0))?.into_iter().map(|(k, r)| {
            let mid = r.c.half();
            let near = m.back(t.part(k, mid));
            // On a ring the start is the end too.
            (r, Box::new(move |x: f64| { let mut s = t.part(k, x); if t.ring { let c = m.at(near, 0); if s - c > 0.5 { s -= 1.0 } else if c - s > 0.5 { s += 1.0 } } Vec3::new(m.back(s).clamp(a, b), v, 0.0) }) as Foot<'_>)
        }).collect())
    };
    for (r, f) in lines(0, 0.0)? { run.push(r); foot.push(f); }
    let upright = |s: f64| side(|v| fast.d1(s, v).0, &sheet.v.at);
    run.push(upright(b)?);
    foot.push(Box::new(move |v| Vec3::new(b, v, 0.0)));
    for (mut r, f) in lines(n - 1, 1.0)?.into_iter().rev() { r.rev = !r.rev; run.push(r); foot.push(f); }
    let mut r = upright(a)?;
    r.rev = true;
    run.push(r);
    foot.push(Box::new(move |v| Vec3::new(a, v, 0.0)));
    let on = |k: usize| -> Res<HCurve2d> { curve2(fit::curve(&run[k].c.breaks(), CLOSE / size, |t| Some(foot[k](t)), |t, x| foot[k](t).dist(x)).because(WHAT)?) };
    let f = bounded(&run, Some((Arc::new(surf), Location::default())), &Some(&on), (1.5 * rim).max(1e-7))?;
    Ok((Body::made(compound([f.oriented(if back { Orientation::Reversed } else { Orientation::Forward }).into_shape()])?, cx.feature), off))
}
