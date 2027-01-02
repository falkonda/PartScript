//! Rounds from face to face: full ones over the face between, and those of a given radius over whatever lies there.
use crate::common::*;
use kern_math::Vec3;
use kern_occt::{Body, Occt};
use kern_script::Kernel;
use kern_script::kernel::{Ball, Bend, Cancel, Ctx, FaceInfo, FaceKind};
use std::f64::consts::PI;

fn cx() -> Ctx { Ctx::new(77, Cancel::new()) }
fn the(src: &str) -> Body { let mut v = bodies(src, "b"); assert_eq!(v.len(), 1, "{src}"); v.remove(0) }
fn face(b: &Body, good: impl Fn(&FaceInfo) -> bool) -> usize { let f = Occt.faces(b).unwrap(); let v: Vec<usize> = (0..f.len()).filter(|i| good(&f[*i])).collect(); assert_eq!(v.len(), 1, "{v:?}"); v[0] }
fn looks(f: &FaceInfo, d: Vec3) -> bool { matches!(f.kind, FaceKind::Flat { normal } if normal.dot(d) > 1.0 - 1e-9) }
fn good(n: kern_script::kernel::KResult<Body>, what: &str) -> Body {
    let n = n.unwrap_or_else(|e| panic!("{what}: {} ({:?})", e.message, e.hint));
    assert!(Occt.check(&n).unwrap().is_empty(), "{what}: {:?}", Occt.check(&n));
    n
}
/// The new round goes over smoothly into both faces.
fn smooth(n: &Body, at_least: usize, what: &str) {
    let f = Occt.faces(n).unwrap();
    let k = Occt.edges(n).unwrap().iter().filter(|e| e.bend == Bend::Smooth && e.faces.iter().any(|i| f[*i].origin.feature == 77)).count();
    assert!(k >= at_least, "{what}: {k} smooth edges");
}

#[test]
fn full_rounds() {
    let top = |f: &FaceInfo| looks(f, Vec3::Z);
    for (src, left) in [
        // a rib, a slot's floor, a ring, a pin, a tapered rib, a leaning one, and one with holes across
        ("b=box(60,6,20)", 60.0 * (6.0 * 17.0 + 4.5 * PI)),
        ("b=cylinder(20,15)-cylinder(16,15)", PI * (400.0 - 256.0) * 13.0 + 2.0 * PI * 18.0 * 2.0 * PI),
        ("b=cylinder(6,20)", PI * 36.0 * 14.0 + 2.0 / 3.0 * PI * 216.0),
        ("b=slot(40,8).extrude(20)", (32.0 * 8.0 + 16.0 * PI) * 16.0 + 32.0 * 8.0 * PI + 2.0 / 3.0 * PI * 64.0),
    ] {
        let b = the(src);
        let n = good(Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[face(&b, top)])), src);
        near(Occt.mass(&n).unwrap().volume, left, 1e-9, src);
        smooth(&n, 1, src);
    }
    let b = the("b=box(60,30,20)-box(60,8,12).at(z=8)");
    let n = good(Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[face(&b, |f| looks(f, Vec3::Z) && f.mid.z < 10.0)])), "slot");
    near(Occt.mass(&n).unwrap().volume, 60.0 * (30.0 * 20.0 - 8.0 * 12.0 + 32.0 - 8.0 * PI), 1e-9, "slot");
    let b = the("b=loft(rect(60,8),rect(60,4).at(z=20))");
    let n = good(Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[face(&b, top)])), "tapered rib");
    smooth(&n, 2, "tapered rib");
    let b = the("b=poly([-30,-4],[30,-2],[30,2],[-30,4]).extrude(20)");
    let n = good(Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[face(&b, top)])), "a rib that gets thinner");
    assert!(Occt.faces(&n).unwrap().iter().any(|f| matches!(f.kind, FaceKind::Cone { .. })));
    smooth(&n, 2, "a rib that gets thinner");
    // round a bend, where the strip has three parts; and over the top of a rib that is round itself
    let b = the("b=poly([-40,-3],[0,-3],arc([23,20]),[23,60],[17,60],[17,20],arc([0,3]),[-40,3]).extrude(15)");
    let n = good(Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[face(&b, top)])), "a bend");
    smooth(&n, 6, "a bend");
    let b = the("b=box(80,30,8)&cylinder(30,8)\nb=b.rotate(X,90)");
    let over = face(&b, |f| matches!(f.kind, FaceKind::Cylinder { .. }) && f.mid.x > 5.0);
    let n = good(Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[over])), "a round rib");
    smooth(&n, 2, "a round rib");

    // a hole through the round stays, and what stands on the face is not lost in silence
    let b = the("b=box(60,8,20)\nb.hole(3)");
    let n = good(Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[face(&b, top)])), "with a hole");
    assert_eq!(Occt.faces(&n).unwrap().iter().filter(|f| matches!(f.kind, FaceKind::Cylinder { r, .. } if (r - 1.5).abs() < 1e-9)).count(), 1);
    let b = the("b=box(60,8,20)+cylinder(2,30)");
    let e = Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[face(&b, |f| top(f) && (f.mid.z - 20.0).abs() < 1e-6)])).err().map(|e| (e.message, e.hint));
    println!("{e:?}");
    // on a plate, and up to a wall
    let b = the("b=box(60,40,5)+box(50,6,15).at(z=5)+box(5,40,40).at(x=-27.5)");
    let n = good(Occt.roll(&cx(), &b, &[], &[], Ball::Over(&[face(&b, |f| looks(f, Vec3::Z) && (f.mid.z - 20.0).abs() < 1e-6)])), "a rib at a wall");
    smooth(&n, 2, "a rib at a wall");
}

#[test]
fn from_face_to_face() {
    // over a step between two walls, from outside and from inside
    let b = the("b=box(40,20,20)-box(40,6,6).at(y=7,z=14)");
    let (top, side) = (face(&b, |f| looks(f, Vec3::Z) && f.mid.z > 19.0), face(&b, |f| looks(f, Vec3::Y) && f.mid.y > 9.0));
    let n = good(Occt.roll(&cx(), &b, &[top], &[side], Ball::Radius(12.0)), "over a step");
    near(Occt.mass(&n).unwrap().volume, 40.0 * (400.0 - 144.0 * (1.0 - PI / 4.0)), 1e-9, "over a step");
    smooth(&n, 2, "over a step");
    let b = the("b=box(40,30,5)+box(40,5,30).at(y=-12.5)+box(40,4,4).at(y=-8,z=5)");
    let (floor, wall) = (face(&b, |f| looks(f, Vec3::Z) && (f.mid.z - 5.0).abs() < 1e-6), face(&b, |f| looks(f, Vec3::Y) && (f.mid.y + 10.0).abs() < 1e-6));
    let n = good(Occt.roll(&cx(), &b, &[floor], &[wall], Ball::Radius(15.0)), "over a ledge");
    near(Occt.mass(&n).unwrap().volume, 40.0 * (150.0 + 125.0 + 225.0 * (1.0 - PI / 4.0)), 1e-9, "over a ledge");
    // round an axis: a stepped shaft
    let b = the("b=cylinder(20,5)+cylinder(8,30)+cylinder(10,8)");
    let (floor, pin) = (face(&b, |f| looks(f, Vec3::Z) && (f.mid.z - 5.0).abs() < 1e-6), face(&b, |f| matches!(f.kind, FaceKind::Cylinder { r, .. } if (r - 8.0).abs() < 1e-9)));
    let n = good(Occt.roll(&cx(), &b, &[floor], &[pin], Ball::Radius(9.0)), "a shaft");
    assert!(Occt.faces(&n).unwrap().iter().any(|f| matches!(f.kind, FaceKind::Torus { major, minor } if (major - 17.0).abs() < 1e-7 && (minor - 9.0).abs() < 1e-7)));
    smooth(&n, 2, "a shaft");
    let e = Occt.roll(&cx(), &b, &[floor], &[pin], Ball::Radius(40.0)).err().expect("too large");
    println!("{} {:?}", e.message, e.hint);
    assert!(e.message.contains("cannot touch") && e.hint.unwrap().contains("radii from about"));
}
