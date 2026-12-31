//! Faces that move along their normals while the others follow, against the same body made in another way.
use crate::common::*;
use kern_occt::Occt;
use kern_script::Kernel;

/// The same body as another script makes, with as many faces and edges, sound, and with the names of all its faces.
fn same(src: &str, like: &str) { if std::panic::catch_unwind(|| check(src, like)).is_err() { MISSED.with(|m| m.set(m.get() + 1)); } }
thread_local!(static MISSED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) });
fn check(src: &str, like: &str) {
    let start = std::time::Instant::now();
    let (v, w) = (bodies(src, "b"), bodies(like, "b"));
    if start.elapsed().as_millis() > 300 { println!("{} ms for {src}", start.elapsed().as_millis()); }
    assert_eq!(v.len(), w.len(), "{src}: pieces");
    for (a, b) in v.iter().zip(&w) {
        let bad = Occt.check(a).unwrap();
        assert!(bad.is_empty(), "{src}: {bad:?}");
        let (m, n) = (Occt.mass(a).unwrap(), Occt.mass(b).unwrap());
        near(m.volume, n.volume, 2e-8, src);
        near(m.area, n.area, 2e-8, src);
        near((m.center - n.center).norm() + 1.0, 1.0, 1e-8, src);
        assert_eq!(Occt.faces(a).unwrap().len(), Occt.faces(b).unwrap().len(), "{src}: faces");
        assert_eq!(Occt.edges(a).unwrap().len(), Occt.edges(b).unwrap().len(), "{src}: edges");
    }
}

#[test]
fn flat_faces() {
    same("b=box(40,30,10)\nb.offset(5,top)", "b=box(40,30,15)");
    same("b=box(40,30,10)\nb.offset(-4,top)", "b=box(40,30,6)");
    same("b=box(40,30,10)\nb.offset(3,top,right)", "b=box(43,30,13).at(1.5,0,0)");
    same("b=box(40,30,10)\nb.offset(3,all)", "b=box(46,36,16).at(0,0,-3)");
    // the other walls lean, so the top gets smaller on its way
    same("b=loft(rect(40,30),rect(20,15).at(0,0,10))\nb.offset(5,top)", "b=loft(rect(40,30),rect(10,7.5).at(0,0,15))");
    // through holes, pockets and bosses on it
    same("b=box(40,30,10)-cylinder(4,30,center=True)\nb.offset(5,top)", "b=box(40,30,15)-cylinder(4,40,center=True)");
    same("b=box(40,30,10)-box(10,8,6).at(5,0,6)\nb.offset(2,top)", "b=box(40,30,12)-box(10,8,16).at(5,0,6)");
    same("b=box(40,30,10)+cylinder(5,8).at(0,0,10)\nb.offset(2,top)", "b=box(40,30,10)+cylinder(5,10).at(0,0,10)");
    same("b=box(40,30,10)+cylinder(5,8).at(0,0,10)\nb.offset(2,facing(Z),z=10)", "b=box(40,30,12)+cylinder(5,18)");
    // a free-form wall beside it
    same("b=ellipse(20,12).extrude(10)\nb.offset(5,top)", "b=ellipse(20,12).extrude(15)");
    same("b=ellipse(20,12).extrude(10)\nb.offset(1,near(20,0,5))\nb.offset(1,top,bottom)", "b=ellipse(20,12).extrude(10)\nb.offset(1)");
    assert_eq!(MISSED.get(), 0);
}

#[test]
fn round_faces() {
    same("b=box(40,30,10)-cylinder(4,30,center=True)\nb.offset(-1,round)", "b=box(40,30,10)-cylinder(5,30,center=True)");
    same("b=box(40,30,10)-cylinder(4,30,center=True)\nb.offset(1,round)", "b=box(40,30,10)-cylinder(3,30,center=True)");
    same("b=box(40,30,10)+cylinder(5,8).at(0,0,10)\nb.offset(2,round)", "b=box(40,30,10)+cylinder(7,8).at(0,0,10)");
    same("b=cone(10,5,20)\nb.offset(1,cone)", "k=(20*20+5*5)**0.5/20\nb=cone(10+k,5+k,20)");
    same("b=sphere(10)-box(40,40,40).at(0,0,2)\nb.offset(1,near(0,0,-10))", "b=sphere(11)-box(40,40,40).at(0,0,2)");
    same("b=torus(20,4)-box(80,80,40)\nb.offset(1,torus)", "b=torus(20,5)-box(80,80,40)");
    assert_eq!(MISSED.get(), 0);
}

/// Rounds between a moved face and one that stays keep their radius and go along.
#[test]
fn rounds_go_along() {
    for r in ["top", "Z", "top and front", "all"] {
        for d in [5, -2] { same(&format!("b=box(40,30,12)\nb.fillet(2,{r})\nb.offset({d},top and flat)"), &format!("b=box(40,30,{})\nb.fillet(2,{r})", 12 + d)); }
    }
    // rims, where the round is a ring
    for d in [3, -3] {
        same(&format!("b=cylinder(10,20)\nb.fillet(3,top)\nb.offset({d},top and flat)"), &format!("b=cylinder(10,{})\nb.fillet(3,top)", 20 + d));
        same(&format!("b=cylinder(10,20)\nb.fillet(3,top)\nb.offset({d},round)"), &format!("b=cylinder({},20)\nb.fillet(3,top)", 10 + d));
    }
    // at the foot of a boss, when the boss gets wider and when the ground comes up
    same("b=box(40,30,10)+cylinder(5,10).at(0,0,10)\nb.fillet(2,concave)\nb.offset(1.5,round)", "b=box(40,30,10)+cylinder(6.5,10).at(0,0,10)\nb.fillet(2,concave)");
    same("b=box(40,30,10)+cylinder(5,10).at(0,0,10)\nb.fillet(2,concave)\nb.offset(1.5,facing(Z),z=10)", "b=box(40,30,11.5)+cylinder(5,20)\nb.fillet(2,concave)");
    // walls that lean
    same("b=loft(rect(40,30),rect(20,15).at(0,0,20))\nb.fillet(1.5,top)\nb.offset(-5,top and flat)", "b=loft(rect(40,30),rect(25,18.75).at(0,0,15))\nb.fillet(1.5,top)");
    assert_eq!(MISSED.get(), 0);
}

/// Longer chains of rounds, pockets with round floors and walls, and faces that push into the part.
#[test]
fn rounds_everywhere() {
    let pocket = |d: f64, r: f64| format!("b=box(60,40,20)-box(30,20,{d}).at(0,0,{})\nb.fillet({r},Z,len={})\nb.fillet(2,z={},concave)", 20.0 - d, d, 20.0 - d);
    // the floor of a pocket down and up, its round corners stay
    same(&format!("{}\nb.offset(-3,flat,z=10)", pocket(10.0, 4.0)), &pocket(13.0, 4.0));
    same(&format!("{}\nb.offset(4,flat,z=10)", pocket(10.0, 4.0)), &pocket(6.0, 4.0));
    // one wall of it, where a ring in the corner would have to become longer, moves with both corners
    same("b=box(60,40,20)-box(30,20,10).at(0,0,10)\nb.fillet(4,Z,len=10)\nb.offset(-3,flat,x=15)", "b=box(60,40,20)-box(33,20,10).at(1.5,0,10)\nb.fillet(4,Z,len=10)");
    // a rib between two rounds gets thicker
    same("b=box(60,40,10)+box(4,40,15).at(0,0,10)\nb.fillet(3,concave)\nb.offset(1.5,near(2,0,19),near(-2,0,19))", "b=box(60,40,10)+box(7,40,15).at(0,0,10)\nb.fillet(3,concave)");
    // a plate with round corners and a rounded rim, longer at one end
    same("b=box(60,40,10)\nb.fillet(8,Z)\nb.fillet(2,top)\nb.offset(5,right)", "b=box(65,40,10).at(2.5,0,0)\nb.fillet(8,Z)\nb.fillet(2,top)");
    same("b=box(60,40,10)\nb.fillet(8,Z)\nb.fillet(2,top)\nb.offset(-1,bottom)", "b=box(60,40,9).at(0,0,1)\nb.fillet(8,Z)\nb.fillet(2,top)");
    assert_eq!(MISSED.get(), 0);
}

/// Where the faces meet others than before.
#[test]
fn faces_that_meet_others() {
    // a chamfer that is used up, and more than that
    same("b=box(40,30,10)\nb.chamfer(2,top and right)\nb.offset(-3,top)", "b=box(40,30,7)");
    // a step that goes level
    same("b=box(40,30,10)+box(10,30,5).at(15,0,10)\nb.offset(-5,top)", "b=box(40,30,10)");
    // a hole that grows out of its boss
    same("b=box(40,30,10)-cylinder(4,30,center=True).at(-15,0,0)\nb.offset(-2,round)", "b=box(40,30,10)-cylinder(6,30,center=True).at(-15,0,0)");
    assert_eq!(MISSED.get(), 0);
}

#[test]
fn what_cannot_be_moved_says_why() {
    let why = |s: &str, words: &str| { let r = run(s); assert!(!r.ok() && r.to_string().contains(words), "{s}\n{r}"); };
    why("b=box(40,30,10)\nb.offset(-12,top)", "use -9.9 at most");
    why("b=box(40,30,10)-cylinder(4,30,center=True)\nb.offset(5,round)", "use 3.9 at most");
    why("b=slot(30,10).extrude(5)\nb.offset(2,near(15,0,2))", "goes over smoothly into others that cannot follow");
    // the floor of a pocket would come out below
    why("b=box(40,30,10)-box(10,8,6).at(5,0,6)\nb.offset(-7,flat,z=6)", "use -5.9 at most");
    // a step does not turn into a hole in its neighbour
    why("b=box(40,30,10)+box(10,30,5).at(15,0,10)\nb.offset(-7,top)", "does not fit this body");
    why("b=rect(9,9)\nb.offset(2,right)", "a 2D shape moves all of its sides");
}

/// A moved face is still called after the step that made it, and after the one that moved it.
#[test]
fn names_stay() {
    for src in ["b=box(40,30,10,name=\"plate\")\nb.fillet(2,top,name=\"soft\")\nb.offset(3,top and flat,name=\"up\")", "b=box(40,30,10,name=\"plate\")\nb.chamfer(2,top and right,name=\"soft\")\nb.offset(-3,top,name=\"up\")"] {
        let r = run(&format!("{src}\nprint(b.faces(top and flat).count,b.faces(\"plate\" and top and flat).count,b.faces(\"up\" and top and flat).count)"));
        assert!(r.ok() && r.to_string().contains("1 1 1"), "{r}");
    }
}
