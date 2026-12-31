//! How two faces meet along an edge: the gap between them, the angle, and how much more one bends than the other, square to
//! the edge. Everything is taken from the surfaces themselves, not from triangles.
use crate::body::{Body, RealEdge, Side};
use crate::fail::{Explain, Res, guard};
use crate::geom::{Curve, Surf};
use crate::grow::place;
use crate::measure::Skin;
use kern_math::{Vec2, Vec3};
use kern_script::kernel::{KernelError, Seam, Spot};

const WHAT: &str = "the join cannot be measured";
/// A bend with a radius of so many times the size of the body counts as flat: below it no share is told.
const FLAT: f64 = 10.0;

/// How far a surface leaves its tangent plane towards `n`, twice, for a step `x` in that plane: the second fundamental form.
pub fn bends(d: &[Vec3; 6], n: Vec3, x: Vec3) -> Option<f64> {
    let [_, a, b, uu, uv, vv] = d;
    let (aa, ab, bb) = (a.dot(*a), a.dot(*b), b.dot(*b));
    let det = aa * bb - ab * ab;
    if !(det > 1e-18 * aa * bb) { return None; }
    let (p, q) = (x.dot(*a), x.dot(*b));
    let (s, t) = ((p * bb - q * ab) / det, (q * aa - p * ab) / det);
    Some(n.dot(*uu * (s * s) + *uv * (2.0 * s * t) + *vv * (t * t))).filter(|k| k.is_finite())
}

/// The most and the least that a surface bends at a place, in any direction: 1 / radius, positive towards `n`.
pub fn most(d: &[Vec3; 6], n: Vec3) -> Option<[f64; 2]> {
    let [_, a, b, uu, uv, vv] = d;
    let (e, f, g) = (a.dot(*a), a.dot(*b), b.dot(*b));
    let (l, m, k) = (n.dot(*uu), n.dot(*uv), n.dot(*vv));
    let det = e * g - f * f;
    if !(det > 1e-18 * e * g) { return None; }
    let (mean, all) = ((e * k - 2.0 * f * m + g * l) / (2.0 * det), (l * k - m * m) / det);
    let r = (mean * mean - all).max(0.0).sqrt();
    Some([mean + r, mean - r]).filter(|v| v[0].is_finite() && v[1].is_finite())
}

/// One face at a place of its edge.
struct Look { p: Vec3, /** Along the edge. */ t: Vec3, /** Away from the face, square to the edge. */ out: Vec3, uv: Vec2 }

fn look(s: &Skin, e: &RealEdge, side: &Side, c: &Curve, t: f64) -> Option<Look> {
    let uv = if s.surf.is_plane() { place(&s.surf, c.d0(t), Vec2::ZERO) } else { s.uv_at(&e.edge, side.reversed, t)? };
    let n = s.normal(uv.x, uv.y)?;
    let d = c.d1(t).1.normalized()?;
    Some(Look { p: s.surf.d0(uv.x, uv.y), t: d, out: if side.reversed { -d } else { d }.cross(n).normalized()?, uv })
}

/// How much a surface bends along `x` at a place, seen from the side of `n`.
fn bent(s: &Surf, uv: Vec2, x: Vec3, n: Vec3) -> Option<f64> { bends(&s.bent(uv.x, uv.y), n, x) }

fn spot(p: Vec3, gap: f64, (a, x, u): (&Surf, Vec3, Vec2), (b, y, v): (&Surf, Vec3, Vec2), t: Vec3) -> Option<Spot> {
    // `x` leads out of the first face, `y` on into the second one.
    let angle = x.cross(y).norm().atan2(x.dot(y));
    Some(Spot { at: p, gap, angle, bend: [bent(a, u, x, t.cross(x).normalized()?)?, bent(b, v, y, t.cross(y).normalized()?)?] })
}

/// Places along a curve, some in each of its pieces.
fn places(c: &Curve) -> Vec<f64> {
    let k = c.breaks();
    let n = (96 / (k.len() - 1)).clamp(4, 48);
    let mut v: Vec<f64> = k.windows(2).flat_map(|w| (0..n).map(move |i| w[0] + (w[1] - w[0]) * i as f64 / n as f64)).chain([c.b]).collect();
    // Not in the very corner, where a surface may have no direction.
    let e = 1e-4 * (c.b - c.a);
    let last = v.len() - 1;
    (v[0], v[last]) = (c.a + e, c.b - e);
    v
}

fn seam(v: Vec<Spot>, size: f64) -> Res<Seam> {
    if v.is_empty() { return Err(KernelError::failed(WHAT)); }
    let flat = 1.0 / (FLAT * size);
    let worst = |f: &dyn Fn(&Spot) -> f64| v.iter().map(|s| (f(s), s.at)).max_by(|a, b| a.0.total_cmp(&b.0)).unwrap_or((0.0, Vec3::ZERO));
    let (gap, angle) = (worst(&|s| s.gap), worst(&|s| s.angle));
    let jump = worst(&|s| (s.bend[0] - s.bend[1]).abs() / s.bend[0].abs().max(s.bend[1].abs()).max(flat));
    Ok(Seam { gap: gap.0, angle: angle.0, jump: jump.0, at: [gap.1, angle.1, jump.1], spots: v })
}

/// How the two faces of an edge meet.
pub fn inside(b: &Body, edge: usize) -> Res<Seam> {
    guard(WHAT, || {
        let e = b.parts.edges.get(edge).because("internal error: no such edge")?;
        let [s, r] = &e.sides[..] else { return Err(KernelError::failed("only one face ends in this edge").hint("choose an edge where two faces meet, or two edges that lie side by side")) };
        let (c, x, y) = (Curve::of(&e.edge).because(WHAT)?, Skin::of(&b.parts.faces[s.face])?, Skin::of(&b.parts.faces[r.face])?);
        let v = places(&c).into_iter().filter_map(|t| {
            let (p, q) = (look(&x, e, s, &c, t)?, look(&y, e, r, &c, t)?);
            // The nearest place on the other face, not the one that happens to have the same parameter.
            let near = place(&y.surf, p.p, q.uv);
            let foot = y.surf.d0(near.x, near.y).dist(p.p);
            let (gap, uv) = if foot <= q.p.dist(p.p) { (foot, near) } else { (q.p.dist(p.p), q.uv) };
            let n = y.normal(uv.x, uv.y)?;
            let on = -(if r.reversed { -q.t } else { q.t }.cross(n).normalized()?);
            spot(p.p, gap, (&x.surf, p.out, p.uv), (&y.surf, on, uv), p.t)
        }).collect();
        seam(v, b.reach().size().norm().max(1e-9))
    })
}

/// The parameter of the place of a curve that is nearest to `p`.
pub fn nearest(c: &Curve, p: Vec3) -> f64 {
    let mut best = (f64::INFINITY, c.a);
    for w in c.breaks().windows(2) { for i in 0..=16 { let t = w[0] + (w[1] - w[0]) * f64::from(i) / 16.0; let d = c.d0(t).dist(p); if d < best.0 { best = (d, t); } } }
    let mut t = best.1;
    for _ in 0..40 {
        let Some((q, d, dd)) = c.d2(t) else { break };
        let mut g = d.norm2() + (q - p).dot(dd);
        if g <= 0.0 { g = d.norm2(); }
        let n = (t - (q - p).dot(d) / g).clamp(c.a, c.b);
        let far = (n - t).abs();
        t = n;
        if far < 1e-14 * (1.0 + t.abs()) { break; }
    }
    if c.d0(t).dist(p) <= best.0 { t } else { best.1 }
}

/// How the face at an edge of one body meets the faces at edges of another one, or of the same, that lie beside it. Measured along the
/// first edge.
pub fn between(a: &Body, edge: usize, b: &Body, edges: &[usize]) -> Res<Seam> {
    guard(WHAT, || {
        let real = |b: &Body, i: usize| -> Res<(Curve, Vec<Skin>)> { let e = b.parts.edges.get(i).because("internal error: no such edge")?; Ok((Curve::of(&e.edge).because(WHAT)?, e.sides.iter().map(|s| Skin::of(&b.parts.faces[s.face])).collect::<Res<_>>()?)) };
        let (c, x) = real(a, edge)?;
        let others = edges.iter().map(|i| Ok((*i, real(b, *i)?))).collect::<Res<Vec<_>>>()?;
        if others.is_empty() { return Err(KernelError::failed("there is no edge to compare with")); }
        let ea = &a.parts.edges[edge];
        // Where an edge has two faces, those count that go on most smoothly.
        let one = |i: usize, t: f64| -> Option<Spot> {
            let p = look(&x[i], ea, &ea.sides[i], &c, t)?;
            let (e, c, y, t) = others.iter().map(|(e, (c, y))| (e, c, y, nearest(c, p.p))).min_by(|a, b| a.1.d0(a.3).dist(p.p).total_cmp(&b.1.d0(b.3).dist(p.p)))?;
            let e = &b.parts.edges[*e];
            e.sides.iter().zip(y).filter_map(|(s, y)| { let q = look(y, e, s, c, t)?; spot(p.p, q.p.dist(p.p), (&x[i].surf, p.out, p.uv), (&y.surf, -q.out, q.uv), p.t) }).min_by(|a, b| a.angle.total_cmp(&b.angle))
        };
        let all = places(&c);
        let most = |v: &[Spot]| v.iter().map(|s| s.angle).fold(0.0, f64::max);
        let v = (0..x.len()).map(|i| all.iter().filter_map(|t| one(i, *t)).collect::<Vec<_>>()).filter(|v| !v.is_empty()).min_by(|a, b| most(a).total_cmp(&most(b))).because(WHAT)?;
        seam(v, a.reach().union(b.reach()).size().norm().max(1e-9))
    })
}
