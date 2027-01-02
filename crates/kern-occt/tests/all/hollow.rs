//! Walls of different thickness, inwards, outwards and to both sides. Every wall is measured at 20 places.
use crate::common::*;
use kern_math::Vec3;
use kern_occt::{Body, Occt};
use kern_script::Kernel;
use kern_script::kernel::{Cancel, Ctx, FaceInfo, FaceKind, Wall, Walls};

fn cx() -> Ctx { Ctx::new(77, Cancel::new()) }
fn the(src: &str) -> Body { let mut v = bodies(src, "b"); assert_eq!(v.len(), 1, "{src}"); v.remove(0) }
fn towards(b: &Body, d: Vec3) -> usize {
    let f = Occt.faces(b).unwrap();
    (0..f.len()).filter(|i| matches!(f[*i].kind, FaceKind::Flat { normal, .. } if normal.dot(d) > 0.999)).max_by(|a, b| f[*a].mid.dot(d).total_cmp(&f[*b].mid.dot(d))).expect("a face that looks there")
}
fn inwards(t: f64) -> Wall { Wall { inside: t, outside: 0.0 } }
fn part(t: f64, out: f64) -> Wall { Wall { inside: t - out, outside: out } }

fn hollowed(b: &Body, open: &[usize], wall: Wall, own: &[(usize, Wall)], what: &str) -> Body {
    let n = Occt.hollow(&cx(), b, &Walls { open, wall, own }).unwrap_or_else(|e| panic!("{what}: {} ({:?})", e.message, e.hint));
    assert!(Occt.check(&n).unwrap().is_empty(), "{what}: {:?}", Occt.check(&n));
    n
}

/// Where the material begins and ends on a straight way, `from` being off the wall: looked for in steps and then halved.
fn thick(b: &Body, from: Vec3, dir: Vec3, far: f64) -> Option<f64> {
    let inside = |t: f64| Occt.contains(b, from + dir * t).unwrap();
    let edge = |mut a: f64, mut z: f64| { let w = inside(a); for _ in 0..19 { let m = 0.5 * (a + z); if inside(m) == w { a = m } else { z = m } } 0.5 * (a + z) };
    let step = far / 10.0;
    let on = (1..10).map(|i| step * i as f64).find(|t| inside(*t))?;
    let off = (1..10).map(|i| on + step * i as f64).find(|t| !inside(*t))?;
    Some(edge(off - step, off) - edge(on - step, on))
}

/// The wall behind a flat face of the body before, at 20 places that stay `rim` away from its border.
fn flat_wall(was: &FaceInfo, n: &Body, w: Wall, rim: f64, what: &str) {
    let FaceKind::Flat { normal, .. } = was.kind else { panic!("not flat") };
    let (x, s) = (was.bounds, was.bounds.size());
    let (u, v) = if normal.x.abs() > 0.9 { (Vec3::Y, Vec3::Z) } else if normal.y.abs() > 0.9 { (Vec3::X, Vec3::Z) } else { (Vec3::X, Vec3::Y) };
    for i in 0..5 { for j in 0..4 {
        let at = |d: Vec3, k: f64| d * (rim + (s.dot(d) - 2.0 * rim) * k);
        let p = x.min + at(u, (i as f64 + 0.5) / 5.0) + at(v, (j as f64 + 0.5) / 4.0);
        let p = p + normal * ((was.mid - p).dot(normal) + w.outside + 1.03);
        let t = thick(n, p, -normal, (w.inside + w.outside) * 1.5 + 2.0).unwrap_or_else(|| panic!("{what}: no wall at {p:?}"));
        assert!((t - w.inside - w.outside).abs() < 1e-5, "{what}: {t} at {p:?}, wanted {w:?}");
    } }
}

#[test]
fn walls_of_a_box() {
    let b = the("b=box(40,30,20)");
    let [top, bottom, left, front] = [Vec3::Z, -Vec3::Z, -Vec3::X, -Vec3::Y].map(|d| towards(&b, d));
    let own = [(bottom, inwards(4.0)), (left, inwards(1.0))];
    near(Occt.mass(&hollowed(&b, &[top], inwards(2.0), &own, "inwards")).unwrap().volume, 24000.0 - 37.0 * 26.0 * 16.0, 1e-12, "inwards");
    let out = |t: f64| part(t, t);
    near(Occt.mass(&hollowed(&b, &[top], out(2.0), &[(bottom, out(4.0)), (left, out(1.0))], "outwards")).unwrap().volume, 43.0 * 34.0 * 24.0 - 24000.0, 1e-12, "outwards");
    near(Occt.mass(&hollowed(&b, &[top, front], part(2.0, 0.5), &[(bottom, part(4.0, 1.0))], "both")).unwrap().volume, 41.0 * 30.5 * 21.0 - 37.0 * 28.5 * 17.0, 1e-12, "both, two open");
    near(Occt.mass(&hollowed(&b, &[], part(2.0, 1.0), &[], "closed")).unwrap().volume, 42.0 * 32.0 * 22.0 - 38.0 * 28.0 * 18.0, 1e-12, "both, closed");
}

#[test]
fn rounds_between_walls() {
    let cases = [("b=box(60,40,25)\nb.fillet(6,Z)", 6.0), ("b=box(60,40,25)\nb.fillet(6,Z)\nb.fillet(5,bottom)", 8.0), ("b=box(60,40,25)\nb.fillet(6)", 6.0), ("b=box(60,40,25)\nb.fillet(1.5,Z)\nb.fillet(1.5,bottom)", 6.0), ("b=box(60,40,25)\nb.chamfer(3,Z)", 7.5)];
    all(&cases, |(src, rim)| {
        let b = the(src);
        let f = Occt.faces(&b).unwrap();
        let sides = [Vec3::Z, -Vec3::Z, -Vec3::X, -Vec3::Y, Vec3::X, Vec3::Y].map(|d| towards(&b, d));
        for out in [0.0, 1.0, 0.5] {
            for (own, t) in [(1, 4.0), (1, 1.0), (2, 4.0), (3, 0.8), (0, 3.0)] {
                for open in [vec![], vec![sides[0]]] {
                    if open.contains(&sides[own]) { continue; }
                    let what = format!("{src}, wall {own} of {t}, {out} outwards, {} open", open.len());
                    let (wall, mine) = (part(2.0, 2.0 * out), part(t, t * out));
                    // a rounded opening is cut straight through, and only some rounds can do with that
                    if src.ends_with("fillet(6)") && !open.is_empty() && let Err(e) = Occt.hollow(&cx(), &b, &Walls { open: &open, wall, own: &[(sides[own], mine)] }) {
                        assert!(own > 1 || out > 0.0 || t > 2.0, "{what}: {}", e.message);
                        assert!(e.message.contains("an opening with rounded edges"), "{what}: {}", e.message);
                        continue;
                    }
                    let n = hollowed(&b, &open, wall, &[(sides[own], mine)], &what);
                    for (k, i) in sides.iter().enumerate().filter(|x| !open.contains(x.1)) { flat_wall(&f[*i], &n, if k == own { mine } else { wall }, *rim, &what); }
                }
            }
        }
    });
}

#[test]
fn round_walls() {
    let b = the("b=cylinder(20,30)\nb.fillet(4,bottom)");
    let (top, bottom) = (towards(&b, Vec3::Z), towards(&b, -Vec3::Z));
    let f = Occt.faces(&b).unwrap();
    for out in [0.0, 1.0, 0.25] {
        for t in [1.0, 5.0] {
            let what = format!("a cup with a floor of {t}, {out} outwards");
            let n = hollowed(&b, &[top], part(2.0, 2.0 * out), &[(bottom, part(t, t * out))], &what);
            flat_wall(&f[bottom], &n, part(t, t * out), 8.0, &what);
            for i in 0..20 {
                let (a, z) = (i as f64 * 0.37, 9.5 + 18.0 * i as f64 / 20.0);
                let d = Vec3::new(a.cos(), a.sin(), 0.0);
                let got = thick(&n, d * 24.0 + Vec3::Z * z, -d, 8.0).unwrap();
                assert!((got - 2.0).abs() < 1e-5, "{what}: {got} at the height {z}");
            }
        }
    }
}

#[test]
fn smooth_neighbours_and_reasons() {
    // the ends of a slot are as thick as the sides ask for
    let b = the("b=slot(60,20).extrude(15)");
    let (top, front, back) = (towards(&b, Vec3::Z), towards(&b, -Vec3::Y), towards(&b, Vec3::Y));
    let n = hollowed(&b, &[top], inwards(2.0), &[(front, inwards(4.0))], "slot");
    let f = Occt.faces(&b).unwrap();
    flat_wall(&f[front], &n, inwards(4.0), 2.0, "slot, front");
    flat_wall(&f[back], &n, inwards(2.0), 2.0, "slot, back");
    // too thick: a number that works comes with it
    let b = the("b=box(40,30,20)");
    let (top, bottom) = (towards(&b, Vec3::Z), towards(&b, -Vec3::Z));
    let e = Occt.hollow(&cx(), &b, &Walls { open: &[top], wall: inwards(2.0), own: &[(bottom, inwards(25.0))] }).err().expect("refused");
    assert!(e.message.contains("does not fit this body") && e.hint.as_deref().is_some_and(|h| h.contains("the thickest at most 19")), "{} {:?}", e.message, e.hint);
}
