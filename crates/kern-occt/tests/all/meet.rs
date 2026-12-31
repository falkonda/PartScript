//! Lines where faces meet others.
use crate::common::bodies;
use kern_math::{Frame, Vec3};
use kern_occt::{Body, Occt, meet};
use kern_script::Kernel;
use kern_script::kernel::{By, Path, Seg3};

fn body(src: &str) -> Body { bodies(&format!("b={src}"), "b").remove(0) }
/// Those of its faces whose middle passes.
fn faces(b: &Body, f: impl Fn(&kern_script::kernel::FaceInfo) -> bool) -> Vec<usize> { Occt.faces(b).unwrap().iter().enumerate().filter(|x| f(x.1)).map(|x| x.0).collect() }
fn every(b: &Body) -> Vec<usize> { faces(b, |_| true) }
fn round(b: &Body) -> Vec<usize> { faces(b, |f| !matches!(f.kind, kern_script::kernel::FaceKind::Flat { .. })) }
fn places(p: &Path) -> Vec<Vec3> {
    p.segs.iter().flat_map(|s| match s { Seg3::Line { a, b } => vec![*a, *b], Seg3::Arc { a, mid, b } => vec![*a, *mid, *b], Seg3::Nurbs(c) => { assert_eq!(c.wrong(), None); c.points(20) } _ => panic!("{s:?}") }).collect()
}
fn closed(p: &Path) -> bool { let l = places(p); l[0].dist(l[l.len() - 1]) < 1e-9 }
/// Each piece begins where the one before ends.
#[track_caller]
fn whole(p: &Path) { for w in p.segs.windows(2) { let (a, b) = (places(&Path { segs: vec![w[0].clone()] }), places(&Path { segs: vec![w[1].clone()] })); assert!(a[a.len() - 1].dist(b[0]) < 1e-9, "{w:?}"); } }
#[track_caller]
fn lies(l: &[Path], off: impl Fn(Vec3) -> f64) { for p in l { whole(p); for q in places(p) { let d = off(q); assert!(d.abs() < 2e-7, "{d} at {q:?}"); } } }

#[test]
fn round_pipes_go_through_each_other() {
    let (a, b) = (body("cylinder(10,60,center=True)"), body("cylinder(7,60,center=True).rotate(X,90)"));
    let l = meet(&[By::Faces(&a, &round(&a))], &[By::Faces(&b, &round(&b))]).unwrap();
    assert_eq!(l.len(), 2);
    lies(&l, |p| (p.x.hypot(p.y) - 10.0).abs().max((p.x.hypot(p.z) - 7.0).abs()));
    assert!(l.iter().all(closed));
    // few pieces with few poles, and not a great many short ones
    for p in &l { let n: usize = p.segs.iter().map(|s| if let Seg3::Nurbs(c) = s { c.poles.len() } else { 0 }).sum(); assert!(p.segs.len() <= 4 && n < 200, "{} {n}", p.segs.len()); }
}

#[test]
fn planes_cut_exact_lines_and_circles() {
    let b = body("cylinder(10,40)");
    let at = |z: f64, n: Vec3| By::Plane(Frame::from_z(Vec3::new(0.0, 0.0, z), n).unwrap());
    let l = meet(&[By::Faces(&b, &round(&b))], &[at(15.0, Vec3::Z)]).unwrap();
    assert!(l.len() == 1 && closed(&l[0]) && l[0].segs.iter().all(|s| matches!(s, Seg3::Arc { .. })), "{l:?}");
    // leaning it is an ellipse, all around the box four lines with corners
    let l = meet(&[By::Faces(&b, &round(&b))], &[at(20.0, Vec3::new(0.0, 1.0, 1.0))]).unwrap();
    assert!(l.len() == 1 && closed(&l[0]));
    lies(&l, |p| (p.x.hypot(p.y) - 10.0).abs().max((p.y + p.z - 20.0).abs()));
    let b = body("box(40,30,10)");
    let l = meet(&[By::Faces(&b, &every(&b))], &[at(5.0, Vec3::Z)]).unwrap();
    assert!(l.len() == 1 && l[0].segs.len() == 4 && closed(&l[0]), "{l:?}");
    // two faces of one body meet in the edge between them
    let (top, front) = (faces(&b, |f| f.mid.z > 9.9), faces(&b, |f| f.mid.y < -14.9));
    let l = meet(&[By::Faces(&b, &top)], &[By::Faces(&b, &front)]).unwrap();
    assert!(matches!(&l[0].segs[..], [Seg3::Line { a, b }] if (a.dist(*b) - 40.0).abs() < 1e-9 && (a.y + 15.0).abs() < 1e-9 && (a.z - 10.0).abs() < 1e-9), "{l:?}");
}

#[test]
fn balls_cones_rings_and_free_faces() {
    let ball = body("sphere(12)");
    let cone = body("cone(9,3,40,center=True).move(4,2,0)");
    let l = meet(&[By::Faces(&ball, &round(&ball))], &[By::Faces(&cone, &round(&cone))]).unwrap();
    assert_eq!(l.len(), 2);
    let k = 40f64.hypot(6.0);
    lies(&l, |p| (p.norm() - 12.0).abs().max((((p.x - 4.0).hypot(p.y - 2.0) - 6.0) * 40.0 / k + p.z * 6.0 / k).abs()));
    let ring = body("torus(20,5)");
    // where both only touch at one place the line runs through it like an eight
    let pipe = body("cylinder(4,60,center=True).move(21,0,0)");
    let l = meet(&[By::Faces(&ring, &round(&ring))], &[By::Faces(&pipe, &round(&pipe))]).unwrap();
    assert!(l.len() == 1 && closed(&l[0]), "{}", l.len());
    let pipe = body("cylinder(3,60,center=True).move(21,0,0)");
    let l = meet(&[By::Faces(&ring, &round(&ring))], &[By::Faces(&pipe, &round(&pipe))]).unwrap();
    assert!(l.len() == 2 && l.iter().all(closed));
    lies(&l, |p| ((p.x.hypot(p.y) - 20.0).hypot(p.z) - 5.0).abs().max(((p.x - 21.0).hypot(p.y) - 3.0).abs()));
    // two walls over free lines, square to each other: the curve whose views these are
    let a = body("path([0,0],spline([10,8],[20,-3],[30,5])).extrude(40)");
    let b = body("path([0,2],spline([12,15],[22,9],[30,30])).extrude(-40).rotate(X,90).move(0,-20,0)");
    let l = meet(&[By::Faces(&a, &every(&a))], &[By::Faces(&b, &every(&b))]).unwrap();
    assert_eq!(l.len(), 1);
    whole(&l[0]);
    // a cut straight across a wall gives its place there to compare with
    let q = places(&l[0]);
    for p in q.iter().skip(3).step_by(q.len() / 9) {
        let cut = Frame::from_z(Vec3::new(p.x, 0.0, 0.0), Vec3::X).unwrap();
        for w in [&a, &b] {
            let l = meet(&[By::Faces(w, &every(w))], &[By::Plane(cut)]).unwrap();
            let Seg3::Line { a, b } = &l[0].segs[0] else { panic!("{l:?}") };
            let d = (*b - *a).normalized().unwrap();
            let off = (*p - *a).cross(d).norm();
            assert!(off < 2e-7, "{off} at {p:?}");
        }
    }
}

#[test]
fn what_does_not_meet_is_said() {
    let (a, b) = (body("box(10,10,10)"), body("sphere(3).move(50,0,0)"));
    let e = meet(&[By::Faces(&a, &every(&a))], &[By::Faces(&b, &every(&b))]).unwrap_err();
    assert!(e.message.contains("do not meet"), "{e:?}");
    let p = |z: f64| By::Plane(Frame::from_z(Vec3::new(0.0, 0.0, z), Vec3::Z).unwrap());
    assert!(meet(&[p(0.0)], &[p(1.0)]).unwrap_err().message.contains("without an end"));
}

#[test]
fn touching_and_overlapping_sides() {
    let b = body("cylinder(10,40)");
    // a plane that only touches a cylinder has one line with it
    let l = meet(&[By::Faces(&b, &round(&b))], &[By::Plane(Frame::from_z(Vec3::new(10.0, 0.0, 0.0), Vec3::X).unwrap())]);
    if let Ok(l) = &l { assert!(l.len() == 1 && matches!(&l[0].segs[..], [Seg3::Line { a, b }] if (a.x - 10.0).abs() < 1e-6 && a.y.abs() < 1e-3 && (a.dist(*b) - 40.0).abs() < 1e-6), "{l:?}"); } else { assert!(l.unwrap_err().message.contains("do not meet")); }
    // two flat faces in one plane share an area: its border is what they meet in
    let (p, q) = (body("box(20,20,5)"), body("box(20,20,5).move(10,0,0)"));
    let (t, u) = (faces(&p, |f| f.mid.z > 4.9), faces(&q, |f| f.mid.z > 4.9));
    // the same face twice as well
    for (b, f, x) in [(&q, &u, 0.0), (&p, &t, -10.0)] {
        let l = meet(&[By::Faces(&p, &t)], &[By::Faces(b, f)]).unwrap();
        assert!(l.len() == 1 && l[0].segs.len() == 4 && closed(&l[0]), "{l:?}");
        lies(&l, |p| (p.z - 5.0).abs().max((x - p.x).max(0.0)));
    }
}

#[test]
fn far_from_the_middle_and_very_small() {
    // five metres away, and a pipe of a tenth of a millimetre
    for (k, at) in [(1.0, 5000.0), (0.01, 0.0), (100.0, 0.0)] {
        let a = body(&format!("cylinder({},{},center=True).move({at},0,0)", 10.0 * k, 60.0 * k));
        let b = body(&format!("cylinder({},{},center=True).rotate(X,90).move({at},0,0)", 7.0 * k, 60.0 * k));
        let l = meet(&[By::Faces(&a, &round(&a))], &[By::Faces(&b, &round(&b))]).unwrap();
        assert!(l.len() == 2 && l.iter().all(closed), "{k} {at} {}", l.len());
        lies(&l, |p| ((p.x - at).hypot(p.y) - 10.0 * k).abs().max(((p.x - at).hypot(p.z) - 7.0 * k).abs()));
    }
    // equal pipes meet in two ellipses that cross
    let (a, b) = (body("cylinder(10,60,center=True)"), body("cylinder(10,60,center=True).rotate(X,90)"));
    let l = meet(&[By::Faces(&a, &round(&a))], &[By::Faces(&b, &round(&b))]).unwrap();
    assert!(l.len() == 2 && l.iter().all(closed), "{}", l.len());
    lies(&l, |p| (p.y.abs() - p.z.abs()).abs());
    // each stays in its own plane
    assert!(l.iter().all(|l| { let q = places(l); q.iter().all(|p| (p.y - p.z).abs() < 1e-6) || q.iter().all(|p| (p.y + p.z).abs() < 1e-6) }));
}

/// As it stands in a path, where the first pole is the end of what comes before.
fn written(c: &kern_script::kernel::Nurbs<Vec3>) -> String {
    let p: Vec<String> = c.poles[1..].iter().map(|p| format!("[{:.9},{:.9},{:.9}]", p.x, p.y, p.z)).collect();
    let weights = if c.weights.is_empty() { String::new() } else { format!(",weights={:?}", c.weights) };
    format!("nurbs({},degree={},knots={:?}{weights})", p.join(","), c.degree, c.knots)
}

/// The last digits of a path differ from one computer to the next, and in a written script. A ring closes with all of them.
#[test]
fn a_bead_closes_whatever_the_last_digits_are() {
    let (a, b) = (body("cylinder(15,100,center=True)"), body("cylinder(9,100,center=True).rotate(X,90)"));
    let l = meet(&[By::Faces(&a, &round(&a))], &[By::Faces(&b, &round(&b))]).unwrap();
    let mut n = 1u64;
    let mut hair = || { n = n.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); ((n >> 33) as f64 / (1u64 << 30) as f64 - 1.0) * 1e-9 };
    let mut size = None;
    for i in 0..24 {
        let mut segs = l[i % 2].segs.clone();
        for s in &mut segs { if let Seg3::Nurbs(c) = s { let k = c.poles.len(); for p in &mut c.poles[1..k - 1] { *p = *p + Vec3::new(hair(), hair(), hair()); } } }
        let text: Vec<String> = segs.iter().map(|s| if let Seg3::Nurbs(c) = s { written(c) } else { panic!("{s:?}") }).collect();
        let p = places(&Path { segs: segs.clone() })[0];
        let r = body(&format!("circle(1).sweep(path([{:?},{:?},{:?}],{}))", p.x, p.y, p.z, text.join(",")));
        assert_eq!(Occt.check(&r).unwrap(), Vec::<String>::new());
        let v = Occt.mass(&r).unwrap().volume;
        assert!((v - *size.get_or_insert(v)).abs() < 1e-4, "{v} {size:?}");
        assert!(r.parts.faces.len() <= 2, "{}", r.parts.faces.len());
    }
}
