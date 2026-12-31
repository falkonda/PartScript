//! The picture of a body has no gaps, its triangles look outwards, and it is as large as the body itself.
use kern_math::{Frame, Vec2, Vec3};
use kern_occt::show::{Fine, Shown, Sits, show};
use kern_occt::{Body, Occt};
use kern_script::Kernel;
use kern_script::kernel::{BoolOp, Cancel, Chamfer, Ctx, EdgeKind, FaceKind, Profile, Seg2};
use std::collections::HashMap;

const FINE: Fine = Fine { chord: 0.01, turn: 0.12, small: 0.0 };

fn cx(f: u32) -> Ctx { Ctx::new(f, Cancel::default()) }
fn frame(o: Vec3, z: Vec3) -> Frame { Frame::new(o, z, if z.x.abs() < 0.9 { Vec3::X } else { Vec3::Y }).unwrap() }

/// Volume inside of the triangles; also checks that they close and look outwards.
fn volume(s: &Shown) -> f64 {
    let key = |p: Vec3| ((p.x * 1e6).round() as i64, (p.y * 1e6).round() as i64, (p.z * 1e6).round() as i64);
    let mut sides: HashMap<_, i32> = HashMap::new();
    let mut v = 0.0;
    for t in &s.tri {
        let [a, b, c] = t.map(|i| s.at[i as usize]);
        let n = (b - a).cross(c - a);
        for i in t { let m = s.out[*i as usize]; assert!((m.norm() - 1.0).abs() < 1e-9); assert!(m.dot(n) >= -1e-9 * n.norm(), "a triangle of face {} looks inwards", s.face[t[0] as usize]); }
        v += a.dot(b.cross(c)) / 6.0;
        for (p, q) in [(a, b), (b, c), (c, a)] {
            let (p, q) = (key(p), key(q));
            if p == q { continue; }
            *sides.entry(if p < q { (p, q) } else { (q, p) }).or_default() += if p < q { 1 } else { -1 };
        }
    }
    let open = sides.values().filter(|n| **n != 0).count();
    assert_eq!(open, 0, "{open} open sides of triangles");
    v
}

fn check(name: &str, b: &Body) -> Shown {
    let s = show(b, FINE).unwrap_or_else(|e| panic!("{name}: {e}"));
    let real = Occt.mass(b).unwrap().volume;
    // Every face is covered once.
    let mut area = vec![0.0; s.faces.len()];
    for t in &s.tri { let [a, b, c] = t.map(|i| s.at[i as usize]); area[s.face[t[0] as usize] as usize] += (b - a).cross(c - a).norm() / 2.0; }
    for (i, (a, f)) in area.iter().zip(Occt.faces(b).unwrap()).enumerate() { assert!((a - f.area).abs() < 0.01 * f.area + 1e-6, "{name}: face {i} {:?} has an area of {a} instead of {}", f.kind, f.area); }
    let v = volume(&s);
    assert!((v - real).abs() < 2e-3 * real, "{name}: {v} instead of {real}");
    let (faces, edges) = (Occt.faces(b).unwrap(), Occt.edges(b).unwrap());
    assert_eq!((s.faces.len(), s.edges.len()), (faces.len(), edges.len()));
    for (i, (a, f)) in s.faces.iter().zip(&faces).enumerate() {
        match (a.sits, f.kind) {
            (Sits::Plane { n, .. }, FaceKind::Flat { normal }) => assert!(n.dist(normal) < 1e-9, "{name}: face {i}"),
            (Sits::Cylinder { axis, r, .. }, FaceKind::Cylinder { axis: b, r: q }) => assert!((r - q).abs() < 1e-9 && axis.cross(b).norm() < 1e-9),
            (Sits::Cone { .. }, FaceKind::Cone { .. }) | (Sits::Sphere { .. }, FaceKind::Sphere { .. }) | (Sits::Torus { .. }, FaceKind::Torus { .. }) | (Sits::Other, FaceKind::Other) => {}
            (a, b) => panic!("{name}: face {i} is {a:?} here and {b:?} there"),
        }
        assert_eq!(a.from.first(), Some(&f.origin.feature));
        assert!((a.out.norm() - 1.0).abs() < 1e-9);
        // The place really is on the face: just inside there is material, just outside there is none.
        let e = 1e-4;
        assert!(Occt.contains(b, a.spot - a.out * e).unwrap() && !Occt.contains(b, a.spot + a.out * e).unwrap(), "{name}: face {i} {:?}", a.sits);
    }
    for (i, (a, e)) in s.edges.iter().zip(&edges).enumerate() {
        assert_eq!(a.faces, e.faces, "{name}: edge {i}");
        let len: f64 = a.pts.windows(2).map(|w| w[0].dist(w[1])).sum();
        assert!(a.pts.len() >= 2 && (len - e.len).abs() < 0.01 * e.len + 1e-6, "{name}: edge {i} is {len} instead of {} long, {:?}", e.len, e.kind);
        assert_eq!(a.sharp, e.bend != kern_script::kernel::Bend::Smooth, "{name}: edge {i} {:?}", e.kind);
        if matches!(e.kind, EdgeKind::Line { .. }) { assert_eq!(a.pts.len(), 2); }
    }
    s
}

fn plate(w: f64, d: f64) -> Profile {
    let c = [Vec2::new(-w, -d), Vec2::new(w, -d), Vec2::new(w, d), Vec2::new(-w, d)];
    Profile { frame: frame(Vec3::ZERO, Vec3::Z), outer: (0..4).map(|i| Seg2::Line { a: c[i], b: c[(i + 1) % 4] }).collect(), holes: vec![vec![Seg2::Circle { center: Vec2::ZERO, r: 6.0, ccw: false }]] }
}

#[test]
fn simple_bodies() {
    for (o, z) in [(Vec3::ZERO, Vec3::Z), (Vec3::new(100.0, -40.0, 7.0), Vec3::new(0.3, -0.5, 0.8))] {
        let f = frame(o, z.normalized().unwrap());
        check("box", &Occt.cuboid(&cx(1), &f, Vec3::new(20.0, 30.0, 40.0)).unwrap());
        let s = check("cylinder", &Occt.cylinder(&cx(1), &f, 10.0, 25.0).unwrap());
        assert_eq!((s.faces.len(), s.edges.len()), (3, 2));
        check("cone", &Occt.cone(&cx(1), &f, 10.0, 4.0, 25.0).unwrap());
        check("pointed cone", &Occt.cone(&cx(1), &f, 10.0, 0.0, 25.0).unwrap());
        check("ball", &Occt.sphere(&cx(1), &f, 12.0).unwrap());
        check("ring", &Occt.torus(&cx(1), &f, 20.0, 5.0).unwrap());
    }
}

#[test]
fn a_plate_with_everything() {
    let a = Occt.extrude(&cx(1), &plate(40.0, 25.0), Vec3::Z * 12.0).unwrap();
    let s = check("plate", &a);
    let wall = s.faces.iter().find(|f| matches!(f.sits, Sits::Cylinder { .. })).unwrap();
    assert!(wall.hollow);
    let up: Vec<(usize, f64)> = Occt.edges(&a).unwrap().iter().enumerate().filter(|(_, e)| matches!(e.kind, EdgeKind::Line { dir } if dir.z.abs() > 0.9)).map(|(i, _)| (i, 5.0)).collect();
    assert_eq!(up.len(), 4);
    let a = Occt.fillet(&cx(2), &a, &up).unwrap();
    let s = check("rounded plate", &a);
    assert_eq!(s.faces.iter().filter(|f| f.from[0] == 2 && matches!(f.sits, Sits::Cylinder { r, .. } if (r - 5.0).abs() < 1e-9) && !f.hollow).count(), 4);
    let top: Vec<(usize, f64)> = s.edges.iter().enumerate().filter(|(_, e)| e.pts.iter().all(|p| (p.z - 12.0).abs() < 1e-9 && p.x.hypot(p.y) > 10.0)).map(|(i, _)| (i, 2.0)).collect();
    let a = Occt.fillet(&cx(3), &a, &top).unwrap();
    check("rounded on top", &a);
    let hole: Vec<(usize, Chamfer)> = Occt.edges(&a).unwrap().iter().enumerate().filter(|(_, e)| matches!(e.kind, EdgeKind::Circle { r, .. } if (r - 6.0).abs() < 1e-9)).map(|(i, _)| (i, Chamfer { d1: 0.6, d2: 0.6, face: None })).collect();
    let a = Occt.chamfer(&cx(4), &a, &hole).unwrap();
    let s = check("with chamfers", &a);
    assert!(s.faces.iter().any(|f| f.from[0] == 4 && matches!(f.sits, Sits::Cone { half, .. } if (half - std::f64::consts::FRAC_PI_4).abs() < 1e-9) && f.hollow));
}

#[test]
fn a_moved_and_a_mirrored_copy() {
    let a = Occt.extrude(&cx(1), &plate(40.0, 25.0), Vec3::Z * 12.0).unwrap();
    let tool = Occt.cylinder(&cx(2), &frame(Vec3::new(20.0, 5.0, 4.0), Vec3::new(0.2, 0.1, 1.0).normalized().unwrap()), 6.0, 30.0).unwrap();
    let a = Occt.boolean(&cx(2), BoolOp::Difference, &[&a], &[&tool]).unwrap().remove(0);
    check("cut", &a);
    let map = [(1, 1), (2, 2)];
    let m = kern_math::Transform::mirror(Vec3::new(3.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.5).normalized().unwrap()).unwrap();
    check("mirrored", &Occt.transform(&cx(3), &a, &m, &map).unwrap());
    let t = kern_math::Transform::rotation(Vec3::new(5.0, 5.0, 5.0), Vec3::new(1.0, 1.0, 0.0).normalized().unwrap(), 0.7).unwrap();
    check("turned", &Occt.transform(&cx(3), &a, &t, &map).unwrap());
}

#[test]
fn edges_without_a_corner_belong_together() {
    // a plate with round ends: its rims are one line each, the four lines down its sides stay alone
    let p = |x: f64, y: f64| Vec2::new(x, y);
    let outer = vec![Seg2::Line { a: p(0.0, 0.0), b: p(40.0, 0.0) }, Seg2::Arc { a: p(40.0, 0.0), b: p(40.0, 20.0), center: p(40.0, 10.0), ccw: true }, Seg2::Line { a: p(40.0, 20.0), b: p(0.0, 20.0) }, Seg2::Arc { a: p(0.0, 20.0), b: p(0.0, 0.0), center: p(0.0, 10.0), ccw: true }];
    let b = Occt.extrude(&cx(1), &Profile { frame: Frame::WORLD, outer, holes: vec![] }, Vec3::Z * 5.0).unwrap();
    let c = kern_occt::show::chains(&b);
    let mut n: HashMap<u32, usize> = HashMap::new();
    for k in &c { *n.entry(*k).or_default() += 1; }
    let mut n: Vec<usize> = n.into_values().collect();
    n.sort();
    assert_eq!(n, [1, 1, 1, 1, 4, 4]);
    // and those of a block all stand for themselves
    let b = Occt.cuboid(&cx(2), &Frame::WORLD, Vec3::new(10.0, 20.0, 5.0)).unwrap();
    let mut c = kern_occt::show::chains(&b);
    c.sort();
    c.dedup();
    assert_eq!(c.len(), 12);
}

/// Equal parts of an assembly are divided once; the others are the same triangles in another place.
#[test]
fn equal_parts_are_shown_once_and_moved() {
    use kern_occt::show::{apart, chains, lies, moved};
    use occt_gp::{Ax1, Dir, Pnt, Trsf};
    let a = Occt.cylinder(&cx(1), &frame(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 1.0, 0.2)), 4.0, 9.0).unwrap();
    let mut t = Trsf::default();
    t.set_rotation(&Ax1::new(Pnt::new(3.0, 0.0, 1.0), Dir::new(0.0, 1.0, 1.0).unwrap()), 0.7);
    let b = Body::made(a.shape.moved(&occt_topo::Location::new(&t)), 2);
    let m = apart(&a, &b).unwrap();
    assert!(apart(&a, &a).unwrap().point(Vec3::X).dist(Vec3::X) < 1e-12);
    let (p, q) = (show(&a, FINE).unwrap(), show(&b, FINE).unwrap());
    // (a round flat face can be divided in many ways, which are equally good)
    assert_eq!((p.tri.len(), p.at.len()), (q.tri.len(), q.at.len()));
    for (u, v) in p.at.iter().zip(&q.at) { assert!(m.point(*u).dist(*v) < 1e-9); }
    for (u, v) in moved(&p.faces, &b, &m).iter().zip(&q.faces) {
        assert!(u.from == v.from && u.hollow == v.hollow);
        if let (Sits::Plane { n: x, .. }, Sits::Plane { n: y, .. }) = (u.sits, v.sits) { assert!(x.dist(y) < 1e-9 && u.out.dist(v.out) < 1e-9 && (u.spot - v.spot).dot(x).abs() < 1e-9); }
        if let (Sits::Cylinder { axis: x, r: r1, .. }, Sits::Cylinder { axis: y, r: r2, .. }) = (u.sits, v.sits) { assert!(x.dist(y) < 1e-9 && r1 == r2); }
    }
    // A copy knows what is known of the first one, as if it had been measured itself.
    for quarter in [true, false] {
        let mut t = Trsf::default();
        t.set_rotation(&Ax1::new(Pnt::new(3.0, 0.0, 1.0), Dir::new(0.0, 0.0, 1.0).unwrap()), if quarter { std::f64::consts::FRAC_PI_2 } else { 0.4 });
        let place = a.shape.moved(&occt_topo::Location::new(&t));
        let (c, d) = (Body::like(&a, place.clone(), 2), Body::made(place, 2));
        assert!(c.kin().is_some_and(|k| k.0.id() == a.id()) && d.kin().is_none());
        let (reach, exact) = (c.reach(), d.bounds().unwrap());
        let near = 0.05 * exact.size().norm();
        assert!(reach.inflate(near).contains(exact.min) && reach.inflate(near).contains(exact.max) && reach.size().norm() < 2.0 * exact.size().norm());
        let (m, n) = (Occt.mass(&c).unwrap(), Occt.mass(&d).unwrap());
        assert!((m.volume - n.volume).abs() < 1e-9 && m.center.dist(n.center) < 1e-9);
        assert!(c.bounds().unwrap().min.dist(exact.min) < 1e-9 && c.bounds().unwrap().max.dist(exact.max) < 1e-9);
        for (u, v) in Occt.faces(&c).unwrap().iter().zip(&Occt.faces(&d).unwrap()) {
            assert!(u.bounds.min.dist(v.bounds.min) < 1e-9 && u.bounds.max.dist(v.bounds.max) < 1e-9 && u.mid.dist(v.mid) < 1e-9 && (u.area - v.area).abs() < 1e-9 && u.convex == v.convex && u.origin == v.origin);
            match (u.kind, v.kind) { (FaceKind::Flat { normal: x }, FaceKind::Flat { normal: y }) => assert!(x.dist(y) < 1e-9), (FaceKind::Cylinder { axis: x, .. }, FaceKind::Cylinder { axis: y, .. }) => assert!(x.dist(y) < 1e-9), k => panic!("{k:?}") }
        }
        for (u, v) in Occt.edges(&c).unwrap().iter().zip(&Occt.edges(&d).unwrap()) { assert!(u.bounds.min.dist(v.bounds.min) < 1e-9 && u.mid.dist(v.mid) < 1e-9 && u.faces == v.faces && u.bend == v.bend && u.inner == v.inner); }
        for (u, v) in lies(&c).unwrap().iter().zip(lies(&d).unwrap()) { assert!(u.rim.iter().zip(&v.rim).all(|(p, q)| p.dist(*q) < 1e-9) && u.hollow == v.hollow && u.from == v.from); }
        assert_eq!(chains(&c), chains(&d));
    }
    assert!(apart(&a, &Occt.cylinder(&cx(1), &frame(Vec3::ZERO, Vec3::Z), 4.0, 9.0).unwrap()).is_none(), "made anew, so nothing is known");
}

/// So many points on the rims of one flat face take a way of their own to triangles.
#[test]
fn a_plate_full_of_holes_has_no_gaps() {
    let b = Occt.cuboid(&cx(1), &frame(Vec3::ZERO, Vec3::Z), Vec3::new(130.0, 120.0, 4.0)).unwrap();
    let holes: Vec<Body> = (0..132).map(|i| {
        let at = Vec3::new((i % 12) as f64 * 10.0 + 10.0, (i / 12) as f64 * 10.0 + 10.0, -1.0);
        if i % 5 == 0 { Occt.cuboid(&cx(2), &frame(at, Vec3::new(0.0, 0.0, 1.0)), Vec3::new(3.0, 2.0, 9.0)).unwrap() } else { Occt.cylinder(&cx(2), &frame(at, Vec3::Z), 1.0 + (i % 7) as f64 * 0.5, 9.0).unwrap() }
    }).collect();
    let b = Occt.boolean(&cx(3), BoolOp::Difference, &[&b], &holes.iter().collect::<Vec<_>>()).unwrap().remove(0);
    let s = check("plate", &b);
    assert!(s.tri.len() > 10_000, "{}", s.tri.len());
}
