//! How a face goes on beyond its own edges, for what has to be cut where it would be.
use crate::geom::{Surf, SurfKind, ax3, basis_surface, pnt, at as of};
use crate::grow::place;
use kern_math::{Aabb3, Frame, Vec2, Vec3};
use occt_brepbuilder::MakeFace;
use occt_geom::{BSplineSurface, GeomSurface, HSurface, Surface};
use occt_topo::brep::tool as bt;
use occt_topo::{Face, Orientation};
use std::f64::consts::TAU;
use std::sync::Arc;

/// The surface of a face, wider than the face, the likeliest form first. Each looks the way the surface of the face does.
pub fn ahead(f: &Face, room: &Aabb3) -> Vec<Face> {
    if let Some(p) = plain(f, room) { return vec![p]; }
    let spline = bt::surface_transformed(f).ok().flatten().and_then(|s| if let Surface::BSpline(b) = basis_surface(&s) { Some([1.0, 0.3, 0.1].into_iter().filter_map(|k| longer(b, k)).collect::<Vec<_>>()) } else { None });
    spline.unwrap_or_default().into_iter().chain(crate::heal::wide(f, room)).collect()
}

/// A free-form face that is part of a cone or a cylinder, on that surface and as wide as the box needs. Other programs write
/// such faces as splines, which end where the face does.

fn plain(f: &Face, room: &Aabb3) -> Option<Face> {
    let skin = crate::measure::Skin::of(&f.oriented(Orientation::Forward)).ok()?;
    if !matches!(skin.surf.kind, SurfKind::Other) { return None; }
    let [u0, u1, v0, v1] = skin.uv();
    let spots: Vec<(Vec3, Vec3)> = (0..25).filter_map(|i| {
        let (u, v) = (u0 + (u1 - u0) * (f64::from(i % 5) + 0.5) / 5.0, v0 + (v1 - v0) * (f64::from(i / 5) + 0.5) / 5.0);
        Some((skin.surf.d0(u, v), skin.surf.normal(u, v)?))
    }).collect();
    if spots.len() < 25 { return None; }
    // all normals lean the same way against the axis
    let n = spots[0].1;
    let far = spots.iter().map(|s| s.1 - n).max_by(|a, b| a.norm2().total_cmp(&b.norm2()))?;
    let axis = spots.iter().map(|s| far.cross(s.1 - n)).max_by(|a, b| a.norm2().total_cmp(&b.norm2())).filter(|a| a.norm() > 1e-6);
    // on a cylinder they all lie in one plane, and so do those of a narrow cone nearly
    let axis = match axis { Some(a) => a.normalized()?, None => return None };
    let lean = n.dot(axis);
    if spots.iter().any(|s| (s.1.dot(axis) - lean).abs() > 1e-6) { return None; }
    // the axis goes through where the normals meet: p + n k for one k per place
    let flat = |v: Vec3| v - axis * v.dot(axis);
    let (p0, m0) = (spots[0].0, flat(n).normalized()?);
    let o = spots.iter().filter_map(|(p, m)| { let m = flat(*m).normalized()?; let k = m0.cross(m).dot(axis); (k.abs() > 1e-3).then(|| (k.abs(), p0 + m0 * (flat(*p - p0).cross(m).dot(axis) / k))) }).max_by(|a, b| a.0.total_cmp(&b.0))?.1;
    let (r, h) = { let q = p0 - o; (flat(q).norm(), q.dot(axis)) };
    // how the radius grows along the axis
    let grow = { let out = flat(p0 - o).dot(m0).signum(); -lean / flat(n).norm() * out };
    if spots.iter().any(|(p, _)| { let q = *p - o; (flat(q).norm() - (r + grow * (q.dot(axis) - h))).abs() > 1e-6 }) { return None; }
    let at = ax3(&Frame::from_z(o + axis * h, axis)?).ok()?;
    let raw: HSurface = std::sync::Arc::new(if grow.abs() < 1e-9 { Surface::Cylinder(occt_geom::CylindricalSurface::new(at, r).ok()?) } else { Surface::Cone(occt_geom::ConicalSurface::new(at, grow.atan(), r).ok()?) });
    let first = MakeFace::surface_bounds(&raw, 0.0, TAU, 0.0, 1.0, 1e-7).ok()?.face_result().ok()?.clone();
    let wide = crate::heal::wide(&first, room)?;
    // the same side as before
    let s = Surf::of(&wide).ok()?;
    let q = place(&s, p0, Vec2::ZERO);
    Some(wide.oriented(if s.normal(q.x, q.y)?.dot(n) < 0.0 { Orientation::Reversed } else { Orientation::Forward }))
}

type Pole = [f64; 4];

/// Rows of poles with a straight piece before them, `k` times as long as their first piece. `t` are all knots of the spline.
fn sooner(rows: &mut [Vec<Pole>], t: &mut Vec<f64>, p: usize, k: f64) {
    let (first, step) = (t[p], k * (t[p + 1] - t[p]));
    let slope = p as f64 / (t[p + 1] - t[1]);
    for row in rows {
        let way = [0, 1, 2, 3].map(|c| (row[1][c] - row[0][c]) * slope * step);
        let new: Vec<Pole> = (0..p).map(|i| { let x = (i as f64 / p as f64) - 1.0; [0, 1, 2, 3].map(|c| row[0][c] + way[c] * x) }).collect();
        row.splice(0..0, new);
    }
    t.remove(0);
    t.splice(0..0, vec![first - step; p + 1]);
}

/// A spline surface that goes on straight by `k` times its outermost pieces, on all sides, as other programs let it go on.
fn longer(s: &BSplineSurface, k: f64) -> Option<Face> {
    if s.is_u_periodic() || s.is_v_periodic() { return None; }
    let (nu, nv) = (s.nb_u_poles() as usize, s.nb_v_poles() as usize);
    let (w, p) = (s.weights_opt(), s.poles());
    let mut rows: Vec<Vec<Pole>> = (0..nu).map(|i| (0..nv).map(|j| { let (q, w) = (of(&p[i * nv + j]), w.map_or(1.0, |w| w[i * nv + j])); [q.x * w, q.y * w, q.z * w, w] }).collect()).collect();
    let turned = |r: &Vec<Vec<Pole>>| -> Vec<Vec<Pole>> { (0..r[0].len()).map(|j| r.iter().map(|x| x[j]).collect()).collect() };
    let mut sides: Vec<(Vec<f64>, Vec<i32>)> = vec![];
    for (t, deg) in [(s.v_knot_sequence(), s.v_degree()), (s.u_knot_sequence(), s.u_degree())] {
        let (mut t, deg) = (t.to_vec(), deg as usize);
        for _ in 0..2 {
            sooner(&mut rows, &mut t, deg, k);
            // the other end is the first one of the spline that runs the other way
            rows.iter_mut().for_each(|r| r.reverse());
            t = t.iter().rev().map(|x| -x).collect();
        }
        let mut many: (Vec<f64>, Vec<i32>) = (vec![], vec![]);
        for x in t { if many.0.last() == Some(&x) { *many.1.last_mut()? += 1; } else { many.0.push(x); many.1.push(1); } }
        sides.push(many);
        rows = turned(&rows);
    }
    let all: Vec<Pole> = rows.into_iter().flatten().collect();
    let most = all.iter().map(|p| p[3]).fold(0.0, f64::max);
    if all.iter().any(|p| !(p[3] > 0.05 * most)) { return None; }
    let (poles, weights): (Vec<_>, Vec<f64>) = all.iter().map(|p| (pnt(Vec3::new(p[0], p[1], p[2]) * (1.0 / p[3])), p[3])).unzip();
    let [(kv, mv), (ku, mu)] = &sides[..] else { return None };
    let made = BSplineSurface::new_rational(&poles, &weights, nv + 2 * s.v_degree() as usize, ku, kv, mu, mv, s.u_degree(), s.v_degree(), false, false).ok()?;
    let h: HSurface = Arc::new(Surface::BSpline(made));
    MakeFace::surface_bounds(&h, ku[0], ku[ku.len() - 1], kv[0], kv[kv.len() - 1], 1e-7).ok()?.face_result().ok().cloned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_spline_goes_on_straight() {
        // a parabola that is swept along a line, in two pieces across
        let poles: Vec<Vec3> = [0.0, 1.0, 2.5, 3.0].iter().flat_map(|x| [0.0, 2.0].map(|y| Vec3::new(*x, y, x * x - y))).collect();
        let s = BSplineSurface::new(&poles.iter().map(|p| pnt(*p)).collect::<Vec<_>>(), 2, &[0.0, 1.0, 2.0], &[0.0, 1.0], &[3, 1, 3], &[2, 2], 2, 1, false, false).unwrap();
        let f = longer(&s, 0.5).unwrap();
        let g = bt::surface_transformed(&f).unwrap().unwrap();
        for (u, v) in [(0.0, 0.0), (0.3, 0.8), (1.0, 0.5), (1.7, 0.1), (2.0, 1.0)] { assert!(of(&s.d0(u, v).unwrap()).dist(of(&g.d0(u, v).unwrap())) < 1e-12, "{u} {v}"); }
        let (start, way) = (of(&s.d0(0.0, 0.0).unwrap()), of(&s.d0(1e-6, 0.0).unwrap()) - of(&s.d0(0.0, 0.0).unwrap()));
        assert!(of(&g.d0(-0.4, 0.0).unwrap()).dist(start - way * 4e5) < 1e-5);
    }
}
