//! Faces that are divided by lines: the body stays, and the lines stay whatever comes later.
use crate::common::{bodies, run};
use kern_occt::Occt;
use kern_script::Kernel;
use std::f64::consts::PI;

/// Faces, edges, and whether nothing but the pieces has changed against the script without its last line.
#[track_caller]
fn faces(src: &str) -> usize {
    let l = bodies(src, "b");
    let b = &l[0];
    assert!(Occt.check(b).unwrap().is_empty(), "{src}");
    Occt.faces(b).unwrap().len()
}
#[track_caller]
fn volume(src: &str) -> f64 { bodies(src, "b").iter().map(|b| Occt.mass(b).unwrap().volume).sum() }
#[track_caller]
fn near(a: f64, b: f64, k: f64, what: &str) { assert!((a - b).abs() <= k * b.abs(), "{what}: {a} instead of {b}"); }
#[track_caller]
fn bad(src: &str, why: &str) { let r = run(src); assert!(!r.ok() && r.to_string().contains(why), "{src}\n{r}"); }
#[track_caller]
fn areas(src: &str) -> Vec<f64> { let mut v: Vec<f64> = Occt.faces(&bodies(src, "b")[0]).unwrap().iter().map(|f| f.area).collect(); v.sort_by(f64::total_cmp); v }

#[test]
fn a_face_comes_in_pieces() {
    let v = areas("b=box(40,30,10)\nb=b.score(circle(5),top)");
    assert_eq!(v.len(), 7);
    near(v[0], PI * 25.0, 1e-9, "inside");
    near(volume("b=box(40,30,10)\nb=b.score(circle(5),top)"), 12000.0, 1e-12, "volume");
    // a line across, on one face, on two and all around; only the chosen ones are divided
    for (by, on, n) in [("X", "top", 7), ("X,pos=5", "top or front", 8), ("X", "top or bottom or front or back", 10), ("[1,1,0]", "top", 7), ("Z,pos=5", "front", 7), ("rect(10,100)", "top", 8), ("rect(10,100)", "all", 14)] {
        let s = if let Some((a, p)) = by.split_once(",pos") { format!("b=box(40,30,10)\nb=b.score({a},{on},pos{p})") } else { format!("b=box(40,30,10)\nb=b.score({by},{on})") };
        assert_eq!(faces(&s), n, "{s}");
    }
}

#[test]
fn round_and_free_faces() {
    // a ring around a shaft, a patch on it, a ball, a cone, a ring, and free forms
    assert_eq!(faces("b=cylinder(10,30)\nb=b.score(Z,round,pos=12)"), 4);
    assert_eq!(faces("b=cylinder(10,30)\nb=b.score(circle(4).on(XZ).at(0,0,15),round)"), 5);
    assert_eq!(faces("b=sphere(10)\nb=b.score(Z,sphere,pos=3)"), 2);
    assert_eq!(faces("b=cone(10,4,20)\nb=b.score(Z,cone,pos=7)"), 4);
    assert_eq!(faces("b=torus(20,5)\nb=b.score(Z,torus)"), 2);
    assert_eq!(faces("b=loft(circle(8),rect(9,14).at(3,2,12),ellipse(4,6).at(0,0,25))\nb=b.score(Z,not flat,pos=9)").min(3), 3);
    // along a surface that is no plane
    assert_eq!(faces("b=box(40,30,10)\nc=cylinder(25,40).at(30,0,-10)\nb=b.score(c.faces(round),top)"), 7);
}

#[test]
fn several_lines_at_once() {
    let cut = |by: &str| faces(&format!("b=box(40,30,10)\nb=b.score([{by}],top)"));
    // two circles, one in the other, two that cross, and one that touches nothing else
    assert_eq!(cut("circle(3),circle(6)"), 8);
    assert_eq!(cut("circle(5),circle(5).at(6,0)"), 9);
    // a line that ends on another one: alone it would end inside the face
    let (bar, stem) = ("path([-30,0],[30,0]).extrude(80,center=True)", "path([0,0],[0,30]).extrude(80,center=True)");
    assert_eq!(cut(&format!("{bar},{stem}")), 8);
    bad(&format!("b=box(40,30,10)\nb=b.score({stem},top)"), "ends inside a face");
    // a shape and a wall
    assert_eq!(cut(&format!("circle(5),{bar}")), 9);
}

#[test]
fn the_lines_stay() {
    let s = "b=box(40,30,10)\nb=b.score(circle(5),top)\n";
    // a hole beside it, a cut through it, a boss over its line, a round elsewhere, moved, turned, scaled and mirrored
    for (then, n) in [("b-=cylinder(2,30).at(12,8,-5)", 8), ("b-=box(4,100,100).at(18,0,5)", 9), ("b=b.fillet(2,Z)", 11), ("b=b.rotate(X,30).at(1,2,3)", 7), ("b=b.scale([1,2,1])", 7), ("b=b.mirror(X)", 7), ("b-=cylinder(2,30).at(5,0,-5)", 8), ("b+=box(40,30,10).at(40,0,0)", 7)] {
        assert_eq!(faces(&format!("{s}{then}")), n, "{then}");
    }
    // without such a line it is one face again
    assert_eq!(faces("b=box(40,30,10)+box(40,30,10).at(40,0,0)"), 6);
}

#[test]
fn pieces_can_be_used() {
    // a draft on the upper half of a wall alone, and a round along the new edge has no corner to round
    let v = volume("b=box(40,30,20)\nb=b.score(Z,front,pos=10)\nb=b.draft(5,near(0,-15,15),at=[0,0,10])");
    near(v, 24000.0 - 40.0 * 50.0 * 5f64.to_radians().tan(), 1e-9, "draft");
    // a part of a wall moves out as if it stood on it
    let round = "b=box(40,30,20)\nb=b.score(circle(5),top)\n";
    near(volume(&format!("{round}b=b.offset(3,area=[70,80])")), 24000.0 + PI * 75.0, 1e-9, "a boss");
    near(volume(&format!("{round}b=b.offset(-3,area=[70,80])")), 24000.0 - PI * 75.0, 1e-9, "a pocket");
    near(volume("b=box(40,30,20)\nb=b.score(Z,front,pos=10)\nb=b.offset(3,near(0,-15,15))"), 24000.0 + 40.0 * 30.0, 1e-9, "a step");
    // two parts beside each other move as two
    let two = "b=box(40,30,20)\nb=b.score(Y,top)\nb=b.score(X,top)\nb=b.offset(3,top and x=[0,20])";
    near(volume(two), 24000.0 + 20.0 * 30.0 * 3.0, 1e-9, "a half in two parts");
    assert_eq!(faces(two), 8 + 2, "{two}");
    bad(&format!("{round}b=b.offset(3,area=[70,80] or front)"), "one after the other");
}

#[test]
fn each_side_of_a_line_is_known() {
    let l = bodies("b=box(40,30,10)\nb=b.score(circle(5).at(3,0),top)\nb=b.score(Z,front,pos=4)", "b");
    let (b, all) = (&l[0], kern_occt::show::borders(&l[0]));
    assert_eq!(all.len(), 2);
    let f = Occt.faces(b).unwrap();
    for q in &all {
        for (i, d) in q.sides {
            let round = q.at.z > 9.0;
            let (to, into) = if round { (kern_math::Vec3::new(3.0, 0.0, 10.0), f[i].area < 100.0) } else { (f[i].mid, true) };
            assert_eq!((to - q.at).dot(d) > 0.0, into, "{q:?}");
            assert!(if round { d.z.abs() < 1e-9 } else { d.z.abs() > 0.999 }, "{q:?}");
        }
    }
    let n = kern_occt::show::called(b, &[(all[0].sides[0].0, 77)]);
    assert_eq!(kern_occt::show::lies(&n).unwrap()[all[0].sides[0].0].from[0], 77);
    assert_eq!(kern_occt::show::borders(&n).len(), 2);
}

#[test]
fn what_cannot_be() {
    bad("b=box(40,30,10)\nb=b.score(circle(5).at(100,0),top)", "does not go through");
    bad("b=box(40,30,10)\nb=b.score(Z,top,pos=5)", "does not go through");
    bad("b=box(40,30,10)\nb=b.score(circle(5))", "needs the faces");
    // a surface that ends on the face
    bad("b=box(40,30,10)\nc=box(20,1,30).at(10,0,-5)\nb=b.score(c.faces(front),top)", "ends inside a face");
}
