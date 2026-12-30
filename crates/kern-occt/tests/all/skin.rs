//! Surfaces from open and closed lines, held against areas that are known exactly.
use crate::common::Body;
use kern_math::{Frame, Vec3};
use kern_occt::Occt;
use kern_script::Kernel;
use kern_script::kernel::{Cancel, Ctx, FaceKind, Path, Seg3};
use std::f64::consts::{PI, TAU};

fn cx() -> Ctx { Ctx::new(5, Cancel::default()) }
fn v(x: f64, y: f64, z: f64) -> Vec3 { Vec3::new(x, y, z) }
fn lines(p: &[Vec3]) -> Path { Path { segs: p.windows(2).map(|w| Seg3::Line { a: w[0], b: w[1] }).collect() } }
fn path(segs: Vec<Seg3>) -> Path { Path { segs } }
fn arc(a: Vec3, mid: Vec3, b: Vec3) -> Seg3 { Seg3::Arc { a, mid, b } }
/// All of it is sound, and it has so much area and so many faces.
#[track_caller]
fn is(b: &Body, area: f64, faces: usize) {
    let bad = Occt.check(b).unwrap();
    assert!(bad.is_empty(), "{bad:?}");
    let m = Occt.mass(b).unwrap();
    assert!((m.area - area).abs() < 1e-6 * area && m.volume == 0.0, "{} instead of {area}, volume {}", m.area, m.volume);
    let f = Occt.faces(b).unwrap();
    assert_eq!(f.len(), faces, "{:?}", f.iter().map(|f| &f.kind).collect::<Vec<_>>());
}

#[test]
fn a_line_is_pulled() {
    let b = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0), v(30.0, 20.0, 0.0)]), v(0.0, 0.0, 10.0)).unwrap();
    is(&b, 500.0, 2);
    // aslant, and with an arc that becomes a real cylinder
    is(&Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0)]), v(10.0, 0.0, 10.0)).unwrap(), 300.0, 1);
    let b = Occt.pull(&cx(), &path(vec![Seg3::Line { a: v(-20.0, -5.0, 0.0), b: v(0.0, -5.0, 0.0) }, arc(v(0.0, -5.0, 0.0), v(5.0, 0.0, 0.0), v(0.0, 5.0, 0.0))]), v(0.0, 0.0, 8.0)).unwrap();
    is(&b, 8.0 * (20.0 + 5.0 * PI), 2);
    assert!(Occt.faces(&b).unwrap().iter().any(|f| matches!(f.kind, FaceKind::Cylinder { r, .. } if (r - 5.0).abs() < 1e-9)));
    // closed: a tube without lids
    let ring = path(vec![arc(v(5.0, 0.0, 0.0), v(0.0, 5.0, 0.0), v(-5.0, 0.0, 0.0)), arc(v(-5.0, 0.0, 0.0), v(0.0, -5.0, 0.0), v(5.0, 0.0, 0.0))]);
    is(&Occt.pull(&cx(), &ring, v(0.0, 0.0, 8.0)).unwrap(), 80.0 * PI, 1);
    is(&Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0), v(10.0, 10.0, 0.0), v(0.0, 0.0, 0.0)]), v(0.0, 0.0, 5.0)).unwrap(), 5.0 * (20.0 + 200f64.sqrt()), 3);
    // a free curve and a line in space
    let c = path(vec![Seg3::Spline(vec![v(0.0, 0.0, 0.0), v(10.0, 8.0, 0.0), v(20.0, -3.0, 0.0), v(30.0, 4.0, 0.0)])]);
    let b = Occt.pull(&cx(), &c, v(0.0, 0.0, 12.0)).unwrap();
    assert!(Occt.check(&b).unwrap().is_empty() && Occt.mass(&b).unwrap().area > 360.0);
    let e = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(0.0, 0.0, 9.0)]), v(0.0, 0.0, 5.0)).err().unwrap();
    assert_eq!(e.message, "the line runs along the direction it is pulled in");
}

#[test]
fn a_line_is_turned() {
    let z = |p: &Path, a: f64| Occt.spin(&cx(), p, Vec3::ZERO, Vec3::Z, a);
    // a cylinder, a cone up to its tip, a disk with a hole, and a ball from half a circle
    is(&z(&lines(&[v(10.0, 0.0, 0.0), v(10.0, 0.0, 20.0)]), TAU).unwrap(), 400.0 * PI, 1);
    is(&z(&lines(&[v(10.0, 0.0, 0.0), v(0.0, 0.0, 10.0)]), TAU).unwrap(), 100.0 * PI * 2f64.sqrt(), 1);
    is(&z(&lines(&[v(4.0, 0.0, 0.0), v(10.0, 0.0, 0.0)]), PI).unwrap(), 42.0 * PI, 1);
    is(&z(&path(vec![arc(v(0.0, 0.0, -10.0), v(10.0, 0.0, 0.0), v(0.0, 0.0, 10.0))]), TAU).unwrap(), 400.0 * PI, 1);
    is(&z(&lines(&[v(10.0, 0.0, 0.0), v(12.0, 0.0, 0.0), v(12.0, 0.0, 9.0)]), 1.0).unwrap(), 22.0 + 108.0, 2);
    assert_eq!(z(&lines(&[v(-5.0, 0.0, 0.0), v(5.0, 0.0, 9.0)]), TAU).err().unwrap().message, "the line crosses the axis it turns about");
    assert_eq!(z(&lines(&[v(0.0, 0.0, 0.0), v(0.0, 0.0, 9.0)]), TAU).err().unwrap().message, "the line lies on the axis it turns about");
}

#[test]
fn a_line_is_carried_along() {
    let small = path(vec![arc(v(0.0, -3.0, 0.0), v(0.0, 0.0, 3.0), v(0.0, 3.0, 0.0))]);
    // straight, around a bend, and both, which gives half a pipe
    is(&Occt.carry(&cx(), &small, &lines(&[v(0.0, 0.0, 0.0), v(40.0, 0.0, 0.0)])).unwrap(), 120.0 * PI, 1);
    let q = 20.0 * (1.0 - 0.5f64.sqrt());
    let bend = arc(v(40.0, 0.0, 0.0), v(60.0 - q, q, 0.0), v(60.0, 20.0, 0.0));
    let b = Occt.carry(&cx(), &small, &path(vec![Seg3::Line { a: v(0.0, 0.0, 0.0), b: v(40.0, 0.0, 0.0) }, bend])).unwrap();
    is(&b, 120.0 * PI + 3.0 * PI * 20.0 * PI / 2.0, 2);
    // along a helix: a band that stands upright on a cylinder of radius 20
    let h = Path { segs: vec![Seg3::Helix { frame: Frame::WORLD, r: 20.0, pitch: 15.0, turns: 2.0, grow: 0.0 }] };
    let b = Occt.carry(&cx(), &lines(&[v(20.0, 0.0, 0.0), v(20.0, 0.0, 5.0)]), &h).unwrap();
    let m = Occt.mass(&b).unwrap();
    assert!(Occt.check(&b).unwrap().is_empty() && (m.area - 5.0 * 40.0 * TAU).abs() < 1e-3 * m.area, "{}", m.area);
    let e = Occt.carry(&cx(), &small, &lines(&[v(0.0, 0.0, 0.0), v(40.0, 0.0, 0.0), v(40.0, 40.0, 0.0)])).err().unwrap();
    assert_eq!(e.message, "the way has a corner at [40,0,0]");
}

#[test]
fn a_skin_runs_through_lines() {
    let at = |z: f64, w: f64, back: bool| lines(&if back { [v(w, 0.0, z), v(-w, 0.0, z)] } else { [v(-w, 0.0, z), v(w, 0.0, z)] });
    is(&Occt.stretch(&cx(), &[at(0.0, 10.0, false), at(10.0, 5.0, true)], false).unwrap(), 150.0, 1);
    // straight pieces between three, and one smooth surface
    is(&Occt.stretch(&cx(), &[at(0.0, 10.0, false), at(10.0, 5.0, true), at(20.0, 10.0, false)], true).unwrap(), 300.0, 2);
    let bow = |x: f64, h: f64| path(vec![arc(v(x, -10.0, 0.0), v(x, 0.0, h), v(x, 10.0, 0.0))]);
    let b = Occt.stretch(&cx(), &[bow(0.0, 2.0), bow(15.0, 6.0), bow(30.0, 3.0)], false).unwrap();
    assert!(Occt.check(&b).unwrap().is_empty() && Occt.faces(&b).unwrap().len() == 1);
    // a twisted one, with a known area: a hyperbolic paraboloid over a square
    let b = Occt.stretch(&cx(), &[lines(&[v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0)]), lines(&[v(0.0, 10.0, 0.0), v(10.0, 10.0, 10.0)])], false).unwrap();
    let n = 400;
    let want: f64 = (0..n * n).map(|i| { let (x, y) = (((i % n) as f64 + 0.5) / n as f64, ((i / n) as f64 + 0.5) / n as f64); (1.0 + x * x + y * y).sqrt() }).sum::<f64>() * 100.0 / (n * n) as f64;
    let m = Occt.mass(&b).unwrap().area;
    assert!((m - want).abs() < 1e-5 * want, "{m} instead of {want}");
}
