//! Ruled surfaces along edges: from every place of an edge a straight line of the same length goes out. It leaves at an angle to the
//! face beside the edge, or to a fixed direction. Where two edges meet in a corner their surfaces are cut, or go on, until they meet.
use crate::body::{Body, compound};
use crate::fail::{Explain, Res, guard, note, short};
use crate::fit;
use crate::geom::{Curve, CurveKind, dir, pnt};
use crate::grow::say;
use crate::measure::Skin;
use crate::patch::{Beside, Rim, bounded, curve2, turn_back};
use crate::profile;
use kern_math::{Frame, Vec2, Vec3};
use kern_script::kernel::{Ctx, KernelError};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{BSplineCurve, BSplineSurface, ConicalSurface, Curve as OCurve, CylindricalSurface, Plane, Surface};
use occt_gp::Ax3;
use occt_topo::{Location, Orientation};
use std::sync::Arc;

const WHAT: &str = "no ruled surface leaves these edges";
/// Ends of edges closer than this meet.
const GAP: f64 = 1e-4;
const CLOSE: f64 = 1e-8;
/// Directions that differ less are the same.
const SAME: f64 = 1e-7;
/// Rows in which a corner is followed.
const ROWS: usize = 32;
/// How far a surface may go on beyond its edge to meet the next one, as a multiple of its width.
const REACH: f64 = 20.0;

/// How the lines leave.
#[derive(Clone, Copy)]
struct Lead { along: Option<Vec3>, sin: f64, cos: f64 }

#[derive(Clone, Copy, Debug)]
enum Form {
    /// A line whose lines all go one way.
    Flat,
    /// An arc whose lines turn with it: so much away from its axis, and so much along it.
    Round { p: f64, q: f64 },
    Free,
}

/// The surface that leaves one edge, over the parameters of its curve and the way along its lines.
struct Strip { c: Curve, /** Walked against the curve. */ rev: bool, side: Beside, lead: Lead, /** Whether a fixed direction leans to the other side of `T x w`. */ left: bool, form: Form }

/// The direction away from the face beside the edge, and the way it looks.
fn beside(c: &Curve, s: &Beside, t: f64) -> Option<(Vec3, Vec3, Vec3)> {
    let uv = s.skin.uv_at(&s.edge, s.reversed, t)?;
    let n = s.skin.normal(uv.x, uv.y)?;
    let d = c.d1(t).1.normalized()?;
    Some((if s.reversed { -d } else { d }.cross(n).normalized()?, n, d))
}

impl Strip {
    fn new(c: Curve, rev: bool, side: Beside, lead: Lead) -> Res<Self> {
        let mut s = Self { c, rev, side, lead, left: false, form: Form::Free };
        let m = s.c.half();
        let here = || say(s.c.d0(m));
        let (out, n, t) = beside(&s.c, &s.side, m).because(WHAT)?;
        if let Some(w) = lead.along {
            let to = t.cross(w).normalized().filter(|_| t.cross(w).norm() > 1e-3).ok_or_else(|| KernelError::failed(format!("the edge at {} runs along the direction itself", here())).hint("leave it out, or choose another direction"))?;
            // Leaning goes away from the face, or, where that stands along the direction, to the side it looks to.
            let x = to.dot(out);
            s.left = if x.abs() > 0.1 { x < 0.0 } else { to.dot(n) < 0.0 };
        }
        let k: Vec<f64> = (0..=16).map(|i| s.c.a + (s.c.b - s.c.a) * f64::from(i) / 16.0).collect();
        let d = k.iter().map(|t| s.dir(*t)).collect::<Option<Vec<_>>>().ok_or_else(|| KernelError::failed(format!("the direction is not clear at the edge near {}", here())))?;
        s.form = match s.c.kind {
            CurveKind::Line { .. } if d.iter().all(|x| x.dist(d[0]) < 1e-9) => Form::Flat,
            CurveKind::Circle { at, .. } => {
                let own = |t: f64, d: Vec3| { let (s, c) = t.sin_cos(); Vec3::new(d.dot(at.x * c + at.y * s), d.dot(at.z), d.dot(at.y * c - at.x * s)) };
                let x = own(k[8], d[8]);
                if x.z.abs() < 1e-9 && k.iter().zip(&d).all(|(t, d)| own(*t, *d).dist(x) < 1e-8) { Form::Round { p: x.x, q: x.y } } else { Form::Free }
            }
            _ => Form::Free,
        };
        Ok(s)
    }

    /// The direction of the line at a place on the edge.
    fn dir(&self, t: f64) -> Option<Vec3> {
        let (out, n, d) = beside(&self.c, &self.side, t)?;
        let Lead { along, sin, cos } = self.lead;
        match along {
            None => (out * cos + n * sin).normalized(),
            Some(w) => { let to = d.cross(w).normalized()?; (w * cos + if self.left { -to } else { to } * sin).normalized() }
        }
    }

    /// A place on the edge and the direction there. Beyond the edge lines and arcs go on as they are, everything else straight on.
    fn ray(&self, t: f64) -> Option<(Vec3, Vec3)> {
        let k = t.clamp(self.c.a, self.c.b);
        match (self.form, self.c.kind) {
            (Form::Flat, _) => Some((self.c.d0(t), self.dir(self.c.half())?)),
            (Form::Round { p, q }, CurveKind::Circle { at, .. }) => { let (s, c) = t.sin_cos(); Some((self.c.d0(t), (at.x * c + at.y * s) * p + at.z * q)) }
            _ => { let (p, d) = self.c.d1(k); Some((p + d * (t - k), self.dir(k)?)) }
        }
    }

    fn at(&self, t: f64, v: f64) -> Option<Vec3> { let (p, d) = self.ray(t)?; Some(p + d * v) }
    /// The parameter where the walk along the edge begins or ends, and the way it goes on beyond that.
    fn end(&self, last: bool) -> (f64, f64) { if last != self.rev { (self.c.b, 1.0) } else { (self.c.a, -1.0) } }
    fn speed(&self, t: f64) -> f64 { self.c.d1(t.clamp(self.c.a, self.c.b)).1.norm() }

    /// The front of the whole run: with a face as guide it goes on like that face.
    fn front(&self) -> Option<(Vec3, Vec3)> {
        let m = self.c.half();
        let (out, n, d) = beside(&self.c, &self.side, m)?;
        let look = d.cross(self.dir(m)?).normalized()?;
        let Lead { along, sin, cos } = self.lead;
        let want = match along { None => n * cos - out * sin, Some(_) => if look.dot(out).abs() > 0.1 { out } else { n } };
        Some((look, want))
    }
}

/// Where a surface ends beside a corner: the parameter of its edge and the way along the line, for each row.
struct Bound { rows: Vec<Vec2>, /** The place for any part of the height. */ at: Box<dyn Fn(f64) -> Option<Vec2>> }

impl Bound {
    fn straight(t: f64, d: f64) -> Self { Self { rows: vec![Vec2::new(t, 0.0), Vec2::new(t, d)], at: Box::new(move |x| Some(Vec2::new(t, d * x))) } }
    fn last(&self) -> Vec2 { self.rows[self.rows.len() - 1] }
    /// Where the end stands at a height.
    fn side(&self, v: f64) -> f64 {
        let r = &self.rows;
        let i = r[1..r.len() - 1].partition_point(|p| p.y < v);
        let (p, q) = (r[i], r[i + 1]);
        if q.y - p.y < 1e-12 { q.x } else { p.x + (q.x - p.x) * ((v - p.y) / (q.y - p.y)).clamp(0.0, 1.0) }
    }
}

/// Follows the line in which two surfaces meet from their common corner: the parameters of both and the height on `b` for each row, or
/// how far they do meet.
fn meet(a: &Strip, ea: bool, b: &Strip, eb: bool, d: f64, own: bool) -> Result<Vec<[f64; 3]>, f64> {
    let ((ta, _), (tb, _)) = (a.end(ea), b.end(eb));
    let (ka, kb) = (a.speed(ta).max(1e-9), b.speed(tb).max(1e-9));
    let mut out = vec![[ta, tb, 0.0]];
    for i in 1..=ROWS {
        let v = d * i as f64 / ROWS as f64;
        // On from the last two rows.
        let p = out[i - 1];
        let q = if i > 1 { out[i - 2] } else { p };
        let mut guess = [2.0 * p[0] - q[0], 2.0 * p[1] - q[1], if own && i > 1 { 2.0 * p[2] - q[2] } else { v }];
        if i == 1 { guess = [ta, tb, v]; }
        let so_far = d * (i - 1) as f64 / ROWS as f64;
        let x = solve(a, b, v, guess, [ka, kb], own, d).ok_or(so_far)?;
        if (x[0] - ta).abs() * ka > REACH * d || (x[1] - tb).abs() * kb > REACH * d { return Err(so_far); }
        out.push(x);
    }
    Ok(out)
}

/// The place at height `v` on `a` that lies on `b` too: at the same height, or at its `own`.
fn solve(a: &Strip, b: &Strip, v: f64, mut x: [f64; 3], k: [f64; 2], own: bool, d: f64) -> Option<[f64; 3]> {
    let n = if own { 3 } else { 2 };
    if !own { x[2] = v; }
    let miss = |x: &[f64; 3]| Some(a.at(x[0], v)? - b.at(x[1], x[2])?);
    let mut r = miss(&x)?;
    for _ in 0..60 {
        if r.norm() < 1e-11 * (1.0 + d) { break; }
        // All unknowns count in millimetres.
        let h = 1e-6 * d;
        let mut j = [Vec3::ZERO; 3];
        for (i, j) in j.iter_mut().enumerate().take(n) {
            let s = if i < 2 { h / k[i] } else { h };
            let (mut p, mut q) = (x, x);
            p[i] += s;
            q[i] -= s;
            *j = (miss(&p)? - miss(&q)?) / (2.0 * h);
        }
        let mut m = [[0.0; 4]; 3];
        for p in 0..n { for q in 0..n { m[p][q] = j[p].dot(j[q]); } m[p][p] += 1e-13; m[p][3] = -j[p].dot(r); }
        let mut step = lin(m, n)?;
        let long = step.iter().map(|s| s.abs()).fold(0.0, f64::max);
        if long > 0.5 * d { step.iter_mut().for_each(|s| *s *= 0.5 * d / long); }
        let mut y = x;
        for i in 0..n { y[i] += step[i] / if i < 2 { k[i] } else { 1.0 }; }
        let s = miss(&y)?;
        // As close as numbers go.
        if s.norm() >= r.norm() && r.norm() < 1e-9 * (1.0 + d) { break; }
        (x, r) = (y, s);
    }
    (r.norm() < 1e-8 * (1.0 + d)).then_some(x)
}

fn lin(mut m: [[f64; 4]; 3], n: usize) -> Option<[f64; 3]> {
    for c in 0..n {
        let p = (c..n).max_by(|a, b| m[*a][c].abs().total_cmp(&m[*b][c].abs()))?;
        m.swap(c, p);
        if m[c][c].abs() < 1e-30 { return None; }
        for r in (0..n).filter(|r| *r != c) { let f = m[r][c] / m[c][c]; for k in c..4 { m[r][k] -= f * m[c][k]; } }
    }
    let mut x = [0.0; 3];
    for i in 0..n { x[i] = m[i][3] / m[i][i]; }
    Some(x)
}

/// The ends of `a` and `b` at the corner between them. `a` ends there and `b` begins.
fn corner(a: &Arc<Strip>, b: &Arc<Strip>, d: f64) -> Res<(Bound, Bound)> {
    let ((ta, _), (tb, _)) = (a.end(true), b.end(false));
    let (p, x) = a.ray(ta).because(WHAT)?;
    let (_, y) = b.ray(tb).because(WHAT)?;
    if x.dist(y) < SAME { return Ok((Bound::straight(ta, d), Bound::straight(tb, d))); }
    let k = [a.speed(ta).max(1e-9), b.speed(tb).max(1e-9)];
    // `from` is the one whose height counts the rows.
    let bounds = |from: &Arc<Strip>, to: &Arc<Strip>, k: [f64; 2], rows: Vec<[f64; 3]>, own: bool| {
        let rows = Arc::new(rows);
        let place = { let (from, to, rows) = (from.clone(), to.clone(), rows.clone()); move |x: f64| -> Option<[f64; 4]> {
            let (v, i) = (d * x, ((x * ROWS as f64).round() as usize).min(ROWS));
            let s = if i == 0 && x < 1e-12 { rows[0] } else { let mut g = rows[i]; if i == 0 { g = std::array::from_fn(|k| rows[0][k] + (rows[1][k] - rows[0][k]) * x * ROWS as f64); } solve(&from, &to, v, g, k, own, d)? };
            Some([s[0], v, s[1], s[2]])
        } };
        let place = Arc::new(place);
        let other = place.clone();
        let one = Bound { rows: rows.iter().enumerate().map(|(i, r)| Vec2::new(r[0], d * i as f64 / ROWS as f64)).collect(), at: Box::new(move |x| place(x).map(|p| Vec2::new(p[0], p[1]))) };
        let two = Bound { rows: rows.iter().map(|r| Vec2::new(r[1], r[2])).collect(), at: Box::new(move |x| other(x).map(|p| Vec2::new(p[2], p[3]))) };
        (one, two)
    };
    let even = meet(a, true, b, false, d, false);
    let far = even.as_ref().err().copied().unwrap_or(0.0);
    if let Ok(r) = even { return Ok(bounds(a, b, k, r, false)); }
    if let Ok(r) = meet(a, true, b, false, d, true) && r[ROWS][2] > 0.0 && r[ROWS][2] <= d { return Ok(bounds(a, b, k, r, true)); }
    if let Ok(r) = meet(b, false, a, true, d, true) && r[ROWS][2] > 0.0 && r[ROWS][2] <= d { let (b, a) = bounds(b, a, [k[1], k[0]], r, true); return Ok((a, b)); }
    let most = (far * 1000.0).floor() / 1000.0;
    Err(KernelError::failed(format!("the surfaces beside the corner at {} do not meet", say(p))).hint(if most > 0.0 { format!("use a length of at most {}", short(most)) } else { "make them one by one, or use another angle".into() }))
}

fn too_long(most: f64) -> KernelError {
    let e = KernelError::failed("the surface would run into itself");
    let most = (most * 0.999 * 1000.0).floor() / 1000.0;
    if most > 0.0 { e.hint(format!("use a length of at most {}", short(most))) } else { e.hint("use another angle") }
}

/// The first height at which the lines of a surface cross, or both of its ends.
fn crossing(s: &Strip, lo: &Bound, hi: &Bound, d: f64) -> Option<f64> {
    let mut most = f64::INFINITY;
    for i in 1..=4 * ROWS { let v = d * i as f64 / (4 * ROWS) as f64; if lo.side(v) >= hi.side(v) { most = d * (i - 1) as f64 / (4 * ROWS) as f64; break; } }
    const N: usize = 200;
    let (a, b) = (s.c.a, s.c.b);
    let h = 1e-5 * (b - a);
    for i in 0..=N {
        let t = (a + (b - a) * i as f64 / N as f64).clamp(a + h, b - h);
        let (Some(p), Some(q)) = (s.ray(t - h), s.ray(t + h)) else { continue };
        let along = s.c.d1(t).1;
        let (still, turn) = ((q.0 - p.0).dot(along), (q.1 - p.1).dot(along));
        if turn >= 0.0 { continue; }
        let v = -still / turn;
        if v <= d * (1.0 + 1e-9) && v < most && t >= lo.side(v) && t <= hi.side(v) { most = v; }
    }
    (most < f64::INFINITY).then_some(most)
}

/// Poles row by row of the surface between two lines with the same parameters.
fn between(s: &Strip, breaks: &[f64], d: f64) -> Res<Surface> {
    let (k, rows) = fit::rows(breaks, CLOSE, |t| Some([s.at(t, 0.0)?, s.at(t, d)?])).because(WHAT)?;
    let poles: Vec<_> = rows.iter().flatten().map(|p| pnt(*p)).collect();
    Ok(Surface::BSpline(BSplineSurface::new(&poles, 2, &k.at, &[0.0, 1.0], &k.times, &[2, 2], fit::DEGREE as i32, 1, false, false).because(WHAT)?))
}

fn spline(s: fit::Spline) -> Res<OCurve> { Ok(OCurve::BSpline(BSplineCurve::new(s.poles.iter().map(|p| pnt(*p)).collect(), s.knots.at, s.knots.times, fit::DEGREE as i32, false).because(WHAT)?)) }

/// The line between two places as a piece of the rim, measured in millimetres.
fn straight(p: Vec3, q: Vec3) -> Res<Rim> { Ok(Rim::new(Curve::new(Arc::new(profile::line(p, q)?), None, 0.0, p.dist(q)), None)) }

/// The place on the surface for a place on its rim.
type Foot<'a> = Box<dyn Fn(f64) -> Option<Vec2> + 'a>;

/// The line in which a surface ends beside a corner.
fn riser(s: &Strip, e: &Bound, d: f64) -> Res<Rim> {
    let (p, q) = (e.rows[0], e.last());
    let (x, y) = (s.at(p.x, p.y).because(WHAT)?, s.at(q.x, q.y).because(WHAT)?);
    let line = e.rows.iter().all(|r| s.at(r.x, r.y).is_some_and(|z| (z - x).cross((y - x).normalized().unwrap_or(Vec3::Z)).norm() < 1e-9 * (1.0 + d)));
    let c = if line { profile::line(x, y)? } else {
        let f = |k: f64| (e.at)(k).and_then(|p| s.at(p.x, p.y));
        spline(fit::curve(&[0.0, 1.0], CLOSE, f, |t, x| f(t).map_or(f64::INFINITY, |p| p.dist(x))).because(WHAT)?)?
    };
    Ok(Rim::new(Curve::new(Arc::new(c), None, 0.0, if line { x.dist(y) } else { 1.0 }), None))
}

/// The same up to the full width, with the places on the surface.
fn rise<'a>(s: &'a Strip, e: &'a Bound, d: f64, down: bool) -> Res<Vec<(Rim, Foot<'a>)>> {
    let mut own = vec![];
    let r = riser(s, e, d)?;
    let (long, line) = (r.c.b, matches!(r.c.kind, CurveKind::Line { .. }));
    // Along a straight one the places are found from its rows, as the way along it may differ from the height.
    let f: Foot<'a> = if line {
        let o = s.at(e.rows[0].x, 0.0).because(WHAT)?;
        Box::new(move |t| {
            let want = t.clamp(0.0, long);
            let mut k = want / long;
            for _ in 0..30 { let p = (e.at)(k)?; let miss = s.at(p.x, p.y)?.dist(o) - want; if miss.abs() < 1e-11 * (1.0 + long) { break; } k = (k - miss / long).clamp(0.0, 1.0); }
            (e.at)(k)
        })
    } else { Box::new(move |t| (e.at)(t)) };
    own.push((r, f));
    let l = e.last();
    if l.y < d * (1.0 - 1e-9) {
        let (p, q) = (s.at(l.x, l.y).because(WHAT)?, s.at(l.x, d).because(WHAT)?);
        own.push((straight(p, q)?, Box::new(move |t| Some(Vec2::new(l.x, l.y + t)))));
    }
    if down { own.reverse(); for r in &mut own { r.0.rev = true; } }
    Ok(own)
}

/// One face between its edge, the ends beside it and the far side. `lo` stands where the parameter is small.
fn face(s: &Strip, lo: &Bound, hi: &Bound, d: f64, turned: bool) -> Res<occt_topo::Face> {
    if let Some(v) = crossing(s, lo, hi, d) { return Err(too_long(v)); }
    let (a, b) = (s.c.a, s.c.b);
    let ends = lo.rows.iter().chain(&hi.rows).fold((a, b), |e, p| (e.0.min(p.x), e.1.max(p.x)));
    let mut breaks = s.c.breaks();
    if ends.0 < a - 1e-9 * (b - a) { breaks.insert(0, ends.0); }
    if ends.1 > b + 1e-9 * (b - a) { breaks.push(ends.1); }
    // Places on the surface for a parameter of the edge and a way along the line.
    let (surf, to, natural): (Surface, Box<dyn Fn(Vec2) -> Vec2>, f64) = match (s.form, s.c.kind) {
        (Form::Flat, CurveKind::Line { d: t, .. }) => {
            let (o, w) = s.ray(a).because(WHAT)?;
            let f = Frame::from_z(o, t.cross(w)).because(WHAT)?;
            (Surface::Plane(Plane::new(crate::geom::ax3(&f)?)), Box::new(|p| p), 1.0)
        }
        (Form::Round { p, q }, CurveKind::Circle { at, r }) => {
            if p < 0.0 && r + p * d < 1e-6 * r { return Err(too_long(-r / p)); }
            // Heights are counted the way the lines go.
            let up = if q < 0.0 { -1.0 } else { 1.0 };
            let ax = || Ax3::new(pnt(at.o), dir(at.z * up)?, dir(at.x)?).because(WHAT);
            let to = move |x: Vec2| Vec2::new(up * x.x, x.y);
            if q.abs() < 1e-9 { (Surface::Plane(Plane::new(ax()?)), Box::new(to), -p.signum()) }
            else if p.abs() < 1e-9 { (Surface::Cylinder(CylindricalSurface::new(ax()?, r).because(WHAT)?), Box::new(to), up) }
            else { (Surface::Cone(ConicalSurface::new(ax()?, p.atan2(q.abs()), r).because(WHAT)?), Box::new(to), up) }
        }
        _ => (between(s, &breaks, d)?, Box::new(move |p| Vec2::new(p.x, p.y / d)), 1.0),
    };
    let flat = matches!(surf, Surface::Plane(_));
    let mut rim: Vec<(Rim, Foot<'_>)> = vec![];
    // Around the face the way the curve runs.
    let base = Curve::new(s.c.standing().because(WHAT)?, None, a, b);
    rim.push((Rim::new(base, None), Box::new(|t| Some(Vec2::new(t, 0.0)))));
    rim.extend(rise(s, hi, d, false)?);
    let (x, y) = (lo.last().x, hi.last().x);
    let far = match (s.form, s.c.kind) {
        (Form::Flat, _) => { let mut r = straight(s.at(x, d).because(WHAT)?, s.at(y, d).because(WHAT)?)?; r.rev = true; (r, Box::new(move |t| Some(Vec2::new(x + t, d))) as Foot<'_>) }
        (Form::Round { p, q }, CurveKind::Circle { at, r }) => {
            let c = profile::circle(at.o + at.z * (q * d), at.z, at.x, r + p * d)?;
            let mut r = Rim::new(Curve::new(Arc::new(c), None, x, y), None);
            r.rev = true;
            (r, Box::new(move |t| Some(Vec2::new(t, d))) as _)
        }
        _ => {
            let k: Vec<f64> = std::iter::once(x).chain(breaks.iter().copied().filter(|t| *t > x + 1e-9 * (b - a) && *t < y - 1e-9 * (b - a))).chain([y]).collect();
            let f = |t: f64| s.at(t, d);
            let mut r = Rim::new(Curve::new(Arc::new(spline(fit::curve(&k, CLOSE, f, |t, x| f(t).map_or(f64::INFINITY, |p| p.dist(x))).because(WHAT)?)?), None, x, y), None);
            r.rev = true;
            (r, Box::new(move |t| Some(Vec2::new(t, d))) as _)
        }
    };
    rim.push(far);
    rim.extend(rise(s, lo, d, true)?);
    let (mut run, mut uv): (Vec<Rim>, Vec<_>) = rim.into_iter().unzip();
    if natural < 0.0 { turn_back(&mut run); uv.reverse(); }
    let on = |k: usize| -> Res<HCurve2d> {
        let c = &run[k].c;
        let foot = |t: f64| uv[k](t).map(|p| { let p = to(p); Vec3::new(p.x, p.y, 0.0) });
        let scale = |t: f64, x: Vec3| foot(t).map_or(f64::INFINITY, |p| ((p.x - x.x) * s.speed(0.5 * (a + b))).hypot((p.y - x.y) * d.max(1.0)));
        curve2(fit::curve(&c.breaks(), CLOSE, foot, scale).because(WHAT)?)
    };
    let f = bounded(&run, Some((Arc::new(surf), Location::default())), &if flat { None } else { Some(&on) }, 1e-7)?;
    Ok(f.oriented(if turned != (natural < 0.0) { Orientation::Reversed } else { Orientation::Forward }))
}

/// Edges in the order in which they meet, each with whether it is walked backwards.
pub(crate) fn chains(c: &[Curve]) -> Res<Vec<(Vec<(usize, bool)>, bool)>> {
    let ends: Vec<[Vec3; 2]> = c.iter().map(|c| [c.d0(c.a), c.d0(c.b)]).collect();
    let near = |p: Vec3| ends.iter().enumerate().flat_map(move |(i, e)| (0..2).filter(move |k| e[*k].dist(p) < GAP).map(move |k| (i, k))).collect::<Vec<_>>();
    for e in ends.iter().flatten() { if near(*e).len() > 2 { return Err(KernelError::failed(format!("more than two of the edges meet at {}", say(*e))).hint("choose edges in a row, such as those around one face")); } }
    let mut used = vec![false; c.len()];
    let mut out = vec![];
    // First the runs with two ends, from one of them.
    let starts: Vec<(usize, usize)> = (0..c.len()).flat_map(|i| [(i, 0), (i, 1)]).filter(|(i, k)| near(ends[*i][*k]).len() == 1).chain((0..c.len()).map(|i| (i, 0))).collect();
    for (i, k) in starts {
        if used[i] { continue; }
        used[i] = true;
        let mut run = vec![(i, k == 1)];
        let mut end = ends[i][1 - k];
        while let Some((j, k)) = near(end).into_iter().find(|(j, _)| !used[*j]) { used[j] = true; run.push((j, k == 1)); end = ends[j][1 - k]; }
        out.push((run, end.dist(ends[i][k]) < GAP));
    }
    Ok(out)
}

/// Surfaces of the width `d` along edges, one for each run of them. Their lines leave at `angle` to the face beside the edge, which 0
/// carries on and a quarter turn leaves upright, or to the direction `along`. Each run follows the faces on one of its sides, that of the
/// fewest, or on the `other`.
pub fn along(cx: &Ctx, b: &Body, edges: &[usize], along: Option<Vec3>, d: f64, angle: f64, other: bool) -> Res<Vec<Body>> {
    if !(d > 1e-6) { return Err(KernelError::failed("the length has to be more than zero")); }
    if edges.is_empty() { return Err(KernelError::failed("no edge is left")); }
    let along = match along { Some(v) => Some(v.normalized().because("the direction has no length")?), None => None };
    let (sin, cos) = angle.sin_cos();
    let lead = Lead { along, sin, cos };
    guard(WHAT, || {
        let mut edges = edges.to_vec();
        edges.sort_unstable();
        edges.dedup();
        let real = edges.iter().map(|e| b.parts.edges.get(*e).because("internal error: no such edge")).collect::<Res<Vec<_>>>()?;
        let c = real.iter().map(|e| Curve::of(&e.edge).because(WHAT)).collect::<Res<Vec<_>>>()?;
        let mut skins: Vec<Option<Arc<Skin>>> = vec![None; b.parts.faces.len()];
        let mut out = vec![];
        for (run, closed) in chains(&c)? {
            // The faces on the left and on the right of the walk.
            let on = |left: bool, i: usize, rev: bool| real[i].sides.iter().find(|s| (s.reversed == rev) == left);
            let count = |left: bool| { let mut f: Vec<usize> = run.iter().filter_map(|(i, r)| on(left, *i, *r)).map(|s| s.face).collect(); let all = f.len() == run.len(); f.sort_unstable(); f.dedup(); (!all, f.len()) };
            let (l, r) = (count(true), count(false));
            let left = (l <= r) != (other && l.1 > 0 && r.1 > 0);
            let mut strips: Vec<Arc<Strip>> = vec![];
            for (i, rev) in &run {
                let s = on(left, *i, *rev).or_else(|| on(!left, *i, *rev)).because(WHAT)?;
                let skin = match &skins[s.face] { Some(k) => k.clone(), None => { let k = Arc::new(Skin::of(&b.parts.faces[s.face])?); skins[s.face] = Some(k.clone()); k } };
                let side = || Beside { skin: skin.clone(), edge: real[*i].edge.clone(), reversed: s.reversed };
                let whole = Curve::of(&real[*i].edge).because(WHAT)?;
                // An edge that comes back to its start is made in two halves.
                if run.len() == 1 && closed {
                    let raw = whole.standing().because(WHAT)?;
                    let m = whole.half();
                    let mut two = vec![Curve::new(raw.clone(), None, whole.a, m), Curve::new(raw, None, m, whole.b)];
                    if *rev { two.reverse(); }
                    for c in two { strips.push(Arc::new(Strip::new(c, *rev, side(), lead)?)); }
                } else { strips.push(Arc::new(Strip::new(whole, *rev, side(), lead)?)); }
            }
            let n = strips.len();
            let mut first: Vec<Option<Bound>> = (0..n).map(|_| None).collect();
            let mut last: Vec<Option<Bound>> = (0..n).map(|_| None).collect();
            for k in 0..n {
                if k + 1 == n && !closed { break; }
                let (x, y) = corner(&strips[k], &strips[(k + 1) % n], d)?;
                last[k] = Some(x);
                first[(k + 1) % n] = Some(y);
            }
            let (look, want) = strips[0].front().because(WHAT)?;
            let against = (look.dot(want) < 0.0) != strips[0].rev;
            let mut made = vec![];
            for (k, s) in strips.iter().enumerate() {
                let x = first[k].take().unwrap_or_else(|| Bound::straight(s.end(false).0, d));
                let y = last[k].take().unwrap_or_else(|| Bound::straight(s.end(true).0, d));
                let (lo, hi) = if s.rev { (y, x) } else { (x, y) };
                made.push(Body::made(compound([face(s, &lo, &hi, d, against != s.rev)?.into_shape()])?, cx.feature));
            }
            let body = if made.len() == 1 { made.remove(0) } else {
                let mut v = crate::skin::sew(cx, &made.iter().collect::<Vec<_>>(), 1e-4)?;
                if v.len() != 1 { note(WHAT, &v.len()); return Err(KernelError::failed(WHAT)); }
                v.remove(0)
            };
            let bad = crate::ask::check(&body)?;
            if !bad.is_empty() || body.mass()?.area <= 0.0 { note("ruled", &bad); return Err(KernelError::failed("the surface would run into itself").hint("make it shorter, or use another angle")); }
            out.push(body);
        }
        Ok(out)
    })
}
