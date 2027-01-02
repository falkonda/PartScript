//! The walls of a shape that changes on its way, and the lids at its ends: faces on a grid that share their edges and corners. Where a
//! place lies is told by a function of the part of the way around and the part of the way along.
use crate::body::{Body, compound};
use crate::fail::{Explain, Res, note, short};
use crate::fit;
use crate::geom::{Curve, ax3};
use crate::merge::merge;
use crate::net;
use crate::patch::{Rim, curve2};
use crate::profile;
use crate::rail::Track;
use crate::spline::Fast;
use kern_math::{Frame, Vec2, Vec3};
use kern_script::kernel::{Ctx, KernelError};
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{HSurface, Plane, Surface};
use occt_gp::{Dir2d, Pnt2d};
use occt_topo::{Builder, Edge, Face, Location, Orientation, Shape, Vertex};
use rayon::prelude::*;
use std::sync::Arc;

/// How near the faces come to what the function says.
pub const CLOSE: f64 = 1e-8;
const TOL: f64 = 1e-7;
/// A face whose poles lie this close to a plane, as a part of its size, is flat.
const FLAT: f64 = 1e-10;

/// A line that goes around, cut where it has corners.
pub struct Loop { /** Where faces end, growing. On a ring the last one goes on to the first. */ pub cuts: Vec<f64>, pub ring: bool, /** Where it is less smooth. */ pub knots: Vec<f64> }

impl Loop {
    fn strips(&self) -> Vec<[f64; 2]> {
        let mut v: Vec<[f64; 2]> = self.cuts.windows(2).map(|w| [w[0], w[1]]).collect();
        if self.ring { v.push([self.cuts[self.cuts.len() - 1], self.cuts[0] + 1.0]); }
        v
    }
}

/// A piece of a border: the curve, and where it runs in the net of its faces.
pub struct Piece<'a> { pub rim: Rim, pub foot: Box<dyn Fn(f64) -> f64 + Sync + 'a> }

pub trait Flow: Sync {
    fn loops(&self) -> &[Loop];
    /// The places for all pairs, `u` by `u`; `lean` lies inside of the face that is meant.
    fn places(&self, l: usize, us: &[f64], vs: &[f64], lean: f64) -> Option<Vec<Vec3>>;
    /// Exact curves for a part of a loop at a place along the way, if there are any.
    fn exact(&self, l: usize, strip: [f64; 2], v: f64) -> Res<Option<Vec<Piece<'_>>>>;
}

/// Exact curves of a line between two of its parts.
pub fn pieces<'a>(t: &'a Track, map: &'a crate::mono::Mono, [a, b]: [f64; 2], put: impl Fn(Curve) -> Res<Curve>, grown: f64) -> Res<Vec<Piece<'a>>> {
    t.cut(map.at(a, 0), map.at(b, 0))?.into_iter().map(|(k, r)| {
        let near = { let x = map.back(t.part(k, r.c.half())); x + (0.5 * (a + b) - x).round() * f64::from(u8::from(t.ring)) };
        let rev = r.rev;
        // a straight line is as long as its parameters say, so these grow with it
        let k2 = if matches!(r.c.kind, crate::geom::CurveKind::Line { .. }) { grown } else { 1.0 };
        let mut rim = Rim::new(put(r.c)?, None);
        rim.rev = rev;
        // On a ring the start is the end too.
        let foot = move |x: f64| { let u = map.back(t.part(k, x / k2)); let u = if t.ring { u + (near - u).round() } else { u }; u.clamp(a, b) };
        Ok(Piece { rim, foot: Box::new(foot) })
    }).collect()
}

/// A piece of a border as an edge with its ends.
struct Side { edge: Edge, /** It runs against the grid. */ rev: bool, foot: Foot }
enum Foot { /** Its parameter is the one of the grid. */ Same, Curve(fit::Spline) }

fn moved(s: &fit::Spline, d: Vec2) -> Res<HCurve2d> { curve2(fit::Spline { knots: fit::Knots { at: s.knots.at.clone(), times: s.knots.times.clone() }, poles: s.poles.iter().map(|p| *p + Vec3::new(d.x, d.y, 0.0)).collect() }) }

type Wall = (Vec<Side>, [usize; 2]);

fn straight(p: Vec2, d: Vec2) -> Res<HCurve2d> { Ok(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(p.x, p.y), Dir2d::new(d.x, d.y).because("internal error: no direction")?)))) }

/// The curve through these places, with the parameter of the grid.
fn fitted(f: impl Fn(f64) -> Option<Vec3>, breaks: &[f64], what: &str) -> Res<Curve> {
    let s = fit::curve(breaks, CLOSE, &f, |t, x| f(t).map_or(f64::INFINITY, |p| p.dist(x))).because(what)?;
    let knots = s.knots.at.iter().zip(&s.knots.times).flat_map(|(k, n)| std::iter::repeat_n(*k, *n as usize)).collect();
    Ok(Curve::new(profile::nurbs(&kern_script::kernel::Nurbs { degree: fit::DEGREE, knots, poles: s.poles, weights: vec![] })?, None, breaks[0], breaks[breaks.len() - 1]))
}

fn within(k: &[f64], a: f64, b: f64, ring: bool) -> Vec<f64> {
    let mut v: Vec<f64> = vec![a, b];
    for s in if ring { vec![-1.0, 0.0, 1.0] } else { vec![0.0] } { v.extend(k.iter().map(|k| k + s).filter(|k| *k > a + 1e-6 * (b - a) && *k < b - 1e-6 * (b - a))); }
    v.sort_by(f64::total_cmp);
    v.dedup_by(|x, y| (*x - *y).abs() < 1e-7 * (b - a));
    v
}

/// What a lid lies in: a place and its normal, looking out.
pub type Lid = (Vec3, Vec3);

/// The solid, or only the surface. A solid has lids where the way does not close. `vs` are the places along the way where faces end.
pub fn build(cx: &Ctx, flow: &dyn Flow, vs: &[f64], knots: &[f64], closed: bool, solid: bool, lids: Option<[Lid; 2]>, what: &str) -> Res<Body> {
    let loops = flow.loops();
    let rows = vs.len();
    let mut faces: Vec<Shape> = vec![];
    let mut from = vec![];
    // For the lids: every run of edges at the first and the last place, as they run around.
    let mut ends: [Vec<Vec<Edge>>; 2] = [vec![], vec![]];
    for (l, lp) in loops.iter().enumerate() {
        cx.cancel.is_cancelled().then(|| Err::<(), _>(KernelError::cancelled())).transpose()?;
        from.push(faces.len());
        let strips = lp.strips();
        let n = strips.len();
        let across = if lp.ring { n } else { n + 1 };
        let one = |u: f64, v: f64, lean: f64| flow.places(l, &[u], &[v], lean).map(|p| p[0]);
        let mut spots = vec![];
        for v in vs { for i in 0..across { let (u, lean) = if i < n { (strips[i][0], 0.5 * (strips[i][0] + strips[i][1])) } else { (strips[n - 1][1], 0.5 * (strips[n - 1][0] + strips[n - 1][1])) }; spots.push(one(u, *v, lean).because(what)?); } }
        // A way that closes may bring the shape back turned by some of its corners.
        let shift = if !closed { None } else {
            let last = &spots[(rows - 1) * across..];
            let off = |k: usize| (0..across).map(|i| last[i].dist(spots[(i + k) % across])).fold(0.0, f64::max);
            let k = (0..if lp.ring { across } else { 1 }).find(|k| off(*k) < 1e-6).because("").map_err(|_| KernelError::failed("the shape comes back turned to the start of this closed way"))?;
            Some(k)
        };
        let tips: Vec<Vertex> = spots.iter().map(|p| profile::vertex(*p)).collect();
        let tip = |i: usize, j: usize| -> usize { let i = if lp.ring { i % n } else { i }; match shift { Some(k) if j + 1 == rows => (i + k) % across, _ => j * across + i } };
        let size = spots.iter().flat_map(|p| [p.x.abs(), p.y.abs(), p.z.abs()]).fold(1.0, f64::max);

        // The edges along the way.
        let up: Vec<Option<Curve>> = (0..across * (rows - 1)).into_par_iter().map(|k| {
            let (i, j) = (k % across, k / across);
            let (u, lean) = if i < n { (strips[i][0], 0.5 * (strips[i][0] + strips[i][1])) } else { (strips[n - 1][1], 0.5 * (strips[n - 1][0] + strips[n - 1][1])) };
            fitted(|v| one(u, v, lean), &within(knots, vs[j], vs[j + 1], false), what).map(Some)
        }).collect::<Res<_>>()?;
        let ups: Vec<Edge> = up.iter().enumerate().map(|(k, c)| {
            let (i, j) = (k % across, k / across);
            let c = c.as_ref().because(what)?;
            profile::hedge(&c.standing().because(what)?, &tips[tip(i, j)], &tips[tip(i, j + 1)], c.a, c.b)
        }).collect::<Res<_>>()?;

        // Those around it.
        let mut level: Vec<Vec<Wall>> = vec![];
        for (j, v) in vs.iter().enumerate() {
            if shift.is_some() && j + 1 == rows { break; }
            let mut row = vec![];
            for (i, s) in strips.iter().enumerate() {
                let (a, b) = (tip(i, j), tip(i + 1, j));
                let lean = 0.5 * (s[0] + s[1]);
                let sides = match flow.exact(l, *s, *v)? {
                    Some(p) => {
                        let m = p.len();
                        let mut at = tips[a].clone();
                        p.into_iter().enumerate().map(|(k, p)| {
                            let next = if k + 1 == m { tips[b].clone() } else { profile::vertex(p.rim.at(1.0)) };
                            let c = p.rim.c.standing().because(what)?;
                            let (x, y) = if p.rim.rev { (&next, &at) } else { (&at, &next) };
                            let edge = profile::hedge(&c, x, y, p.rim.c.a, p.rim.c.b)?;
                            at = next.clone();
                            // In the net of the faces beside it; the height is added for each of them.
                            let breaks = p.rim.c.breaks();
                            let foot = fit::curve(&breaks, CLOSE / size, |t| Some(Vec3::new((p.foot)(t), *v, 0.0)), |t, x| ((p.foot)(t) - x.x).abs()).because(what)?;
                            Ok(Side { edge, rev: p.rim.rev, foot: Foot::Curve(foot) })
                        }).collect::<Res<Vec<_>>>()?
                    }
                    None => {
                        let c = fitted(|u| one(u, *v, lean), &within(&lp.knots, s[0], s[1], lp.ring), what)?;
                        vec![Side { edge: profile::hedge(&c.standing().because(what)?, &tips[a], &tips[b], c.a, c.b)?, rev: false, foot: Foot::Same }]
                    }
                };
                row.push((sides, [a, b]));
            }
            level.push(row);
        }
        for (e, j) in [(0, 0), (1, level.len() - 1)] { if lids.is_some() { ends[e].push(level[j].iter().flat_map(|w| w.0.iter().map(|s| s.edge.oriented(if s.rev { Orientation::Reversed } else { Orientation::Forward }))).collect()); } }

        // The faces between them.
        let grid: Vec<(usize, usize)> = (0..rows - 1).flat_map(|j| (0..n).map(move |i| (i, j))).collect();
        let sheets: Vec<(fit::Sheet, Option<(Vec3, Vec3)>)> = grid.par_iter().map(|(i, j)| {
            let s = strips[*i];
            let (us, ws) = (within(&lp.knots, s[0], s[1], lp.ring), within(knots, vs[*j], vs[*j + 1], false));
            let sheet = fit::surface(&us, &ws, CLOSE, |us, vs| flow.places(l, us, vs, 0.5 * (s[0] + s[1])).filter(|p| p.iter().all(|p| p.is_finite()))).because(what)?;
            let flat = level_of(&sheet.poles, sheet.across);
            Ok((sheet, flat))
        }).collect::<Res<_>>()?;
        for ((i, j), (sheet, flat)) in grid.iter().zip(&sheets) {
            let (i, j) = (*i, *j);
            let s = strips[i];
            let surface: HSurface = Arc::new(match flat { Some((o, z)) => Surface::Plane(Plane::new(ax3(&Frame::from_z(*o, *z).because(what)?)?)), None => net::spline(sheet)? });
            if flat.is_none() { far(flow, l, s, &surface, [vs[j], vs[j + 1]], what)?; }
            let face: Face = Builder.make_face_loc(Some(surface.clone()), &Location::default(), TOL);
            let lay = |e: &Edge, c: HCurve2d| -> Res<()> { if flat.is_none() { Builder.update_edge_pcurve(e, Some(c), Some(&surface), &Location::default(), TOL).because(what)?; } Ok(()) };
            let mut run: Vec<Edge> = vec![];
            let turn = |e: &Edge, rev: bool| e.oriented(if rev { Orientation::Reversed } else { Orientation::Forward });
            // Around at the start of the way, up, back around at its end, and down.
            let (low, high) = (&level[j][i], match shift { Some(k) if j + 2 == rows => &level[0][(i + k) % n], _ => &level[j + 1][i] });
            for s in &low.0 { lay(&s.edge, match &s.foot { Foot::Same => straight(Vec2::new(0.0, vs[j]), Vec2::new(1.0, 0.0))?, Foot::Curve(c) => moved(c, Vec2::ZERO)? })?; run.push(turn(&s.edge, s.rev)); }
            let right = if lp.ring { (i + 1) % n } else { i + 1 };
            let e = &ups[j * across + right];
            lay(e, straight(Vec2::new(s[1], 0.0), Vec2::new(0.0, 1.0))?)?;
            run.push(turn(e, false));
            for x in high.0.iter().rev() {
                // What closes the way lies at its end now, and maybe some strips further.
                let by = shift.filter(|_| j + 2 == rows).map(|k| { let q = strips[(i + k) % n]; Vec2::new(s[0] - q[0], vs[j + 1] - vs[0]) });
                let c = match (&x.foot, by) {
                    (Foot::Same, None) => straight(Vec2::new(0.0, vs[j + 1]), Vec2::new(1.0, 0.0))?,
                    (Foot::Same, Some(d)) => straight(Vec2::new(d.x, vs[j + 1]), Vec2::new(1.0, 0.0))?,
                    (Foot::Curve(c), d) => moved(c, d.unwrap_or(Vec2::ZERO))?,
                };
                lay(&x.edge, c)?;
                run.push(turn(&x.edge, !x.rev));
            }
            let e = &ups[j * across + i];
            lay(e, straight(Vec2::new(s[0], 0.0), Vec2::new(0.0, 1.0))?)?;
            run.push(turn(e, true));
            Builder.add(face.as_shape(), profile::close(&run)?.as_shape()).because(what)?;
            faces.push(face.into_shape());
        }
    }
    if let Some(lids) = lids {
        for (e, (o, n)) in lids.into_iter().enumerate() {
            // Seen from the end of the way the outline runs against the clock and its holes with it, from the start it is the other way round.
            let f = Frame::from_z(o, n).because(what)?;
            let wires = ends[e].iter().map(|r| {
                let turn = e == 0;
                let r: Vec<Edge> = if turn { r.iter().rev().map(|x| x.oriented(if x.as_shape().orientation() == Orientation::Forward { Orientation::Reversed } else { Orientation::Forward })).collect() } else { r.clone() };
                profile::close(&r)
            }).collect::<Res<Vec<_>>>()?;
            faces.push(profile::face(&f, &wires)?.into_shape());
        }
    } else if !solid {
        return crate::skin::surface(cx, &compound(faces)?, what, None);
    }
    let b = if closed && loops.len() > 1 {
        // Holes that go around with it are rooms inside.
        from.push(faces.len());
        let mut all: Vec<Shape> = vec![];
        for (l, w) in from.windows(2).enumerate() { let s = crate::sweep::glue(&faces[w[0]..w[1]], what)?; all.extend(crate::body::all(&s, occt_topo::ShapeEnum::Face).into_iter().map(|f| if l > 0 { f.reversed() } else { f })); }
        let tags = |s: Shape| (s, smallvec![cx.feature]);
        let edges = crate::body::Parts::of(&compound(all.iter().cloned())?).edges.iter().map(|e| (e.edge.clone(), smallvec![cx.feature])).collect();
        crate::grow::solid(all.into_iter().map(tags).collect(), edges)?
    } else { Body::made(crate::sweep::glue(&faces, what)?, cx.feature) };
    let bad = crate::ask::check(&b)?;
    let v = b.mass()?.volume;
    note(what, &(v, &bad, b.parts.open_edges()));
    if !bad.is_empty() || b.parts.open_edges() > 0 || v <= 0.0 { return Err(KernelError::failed(format!("{what}: the shape would run into itself")).hint("make the changes on its way smaller, or the way longer")); }
    Ok(merge(b))
}

/// The plane that all poles lie in.
fn level_of(q: &[Vec3], across: usize) -> Option<(Vec3, Vec3)> {
    let (a, b, c, d) = (q[0], q[q.len() - across], q[q.len() - 1], q[across - 1]);
    let n = (c - a).cross(d - b).normalized()?;
    let o = (a + b + c + d) * 0.25;
    let size = a.dist(c).max(b.dist(d)).max(o.norm()).max(1.0);
    q.iter().all(|p| (*p - o).dot(n).abs() <= FLAT * size).then_some((o, n))
}

/// Looks between the places that the surface was made from.
fn far(flow: &dyn Flow, l: usize, s: [f64; 2], surface: &Surface, v: [f64; 2], what: &str) -> Res<()> {
    let f = Fast::of(surface, crate::geom::at).because(what)?;
    let part = |a: f64, b: f64, k: usize, n: usize| a + (b - a) * (k as f64 + 0.37) / n as f64;
    let us: Vec<f64> = (0..11).map(|k| part(s[0], s[1], k, 11)).collect();
    let vs: Vec<f64> = (0..23).map(|k| part(v[0], v[1], k, 23)).collect();
    let p = flow.places(l, &us, &vs, 0.5 * (s[0] + s[1])).because(what)?;
    let worst = us.iter().enumerate().flat_map(|(i, u)| vs.iter().enumerate().map(move |(j, v)| (i, j, *u, *v))).map(|(i, j, u, v)| f.d1(u, v).0.dist(p[i * vs.len() + j])).fold(0.0, f64::max);
    note("off", &worst);
    if worst > 1e-4 { return Err(KernelError::failed(format!("{what}: a face would be {} mm off", short(worst))).hint("let the lines bend less sharply")); }
    Ok(())
}
