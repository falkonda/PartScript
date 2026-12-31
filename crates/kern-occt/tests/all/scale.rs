//! Bodies made longer by another factor in each direction. Volume and middle then follow from those before, to the last digit.
use crate::common::*;
use kern_math::Vec3;
use kern_occt::Occt;
use kern_script::Kernel;
use kern_script::kernel::{Bend, Ctx, FaceKind, Format, Part};

const BY: [[f64; 3]; 6] = [[1.0, 1.0, 2.0], [2.0, 1.0, 1.0], [0.5, 1.0, 1.0], [1.5, 1.5, 0.7], [1.3, 0.8, 2.1], [1.0, 3.0, 1.0]];

fn fits(src: &str) {
    for b in bodies(src, "b") {
        let m = Occt.mass(&b).unwrap();
        for k in BY {
            let start = std::time::Instant::now();
            let what = format!("{src} by {k:?}");
            let [x, y, z] = k;
            let (at, by) = (Vec3::new(3.0, -2.0, 1.0), Vec3::new(x, y, z));
            let n = Occt.scale(&Ctx::new(1, Default::default()), &b, at, by).unwrap_or_else(|e| panic!("{what}: {e:?}"));
            let bad = Occt.check(&n).unwrap();
            assert!(bad.is_empty(), "{what}: {bad:?}");
            let q = Occt.mass(&n).unwrap();
            near(q.volume, m.volume * x * y * z, 1e-8, &what);
            let c = m.center - at;
            near((q.center - at - Vec3::new(c.x * x, c.y * y, c.z * z)).norm() + 10.0, 10.0, 1e-8, &what);
            let (e, f) = (Occt.edges(&b).unwrap(), Occt.edges(&n).unwrap());
            assert_eq!((e.len(), Occt.faces(&b).unwrap().len()), (f.len(), Occt.faces(&n).unwrap().len()), "{what}");
            // (an edge with next to no bend may count as smooth on one side of the change)
            for (e, f) in e.iter().zip(&f) { assert!(e.faces == f.faces && (e.bend == f.bend || e.bend == Bend::Smooth || f.bend == Bend::Smooth), "{what}"); }
            // and back again
            let r = Occt.scale(&Ctx::new(1, Default::default()), &n, at, Vec3::new(1.0 / x, 1.0 / y, 1.0 / z)).unwrap_or_else(|e| panic!("{what} back: {e:?}"));
            let r = Occt.mass(&r).unwrap();
            near(r.volume, m.volume, 1e-8, &what);
            near(r.area, m.area, 1e-7, &what);
            if start.elapsed().as_millis() > 400 { println!("{} ms for {what}", start.elapsed().as_millis()); }
        }
    }
}

#[test]
fn flat_and_round_walls() {
    for s in ["b=box(40,30,10)", "b=box(40,30,10).rotate([1,2,3],25)", "b=cylinder(8,20)", "b=cylinder(8,20).rotate(X,90)", "b=cylinder(8,20).rotate([1,2,3],35)", "b=cone(10,4,15)", "b=cone(10,0,15)", "b=cone(10,4,15).rotate(Y,30)", "b=box(40,30,10)-cylinder(4,30,center=True)"] { fits(s); }
}

#[test]
fn balls_and_rings() {
    for s in ["b=sphere(10)", "b=sphere(10).rotate([1,2,3],35)", "b=torus(20,5)", "b=torus(20,5).rotate([1,0.3,0],50)", "b=sphere(10)-box(30,30,30).at(4,3,2)", "b=torus(20,5)-box(80,80,40).at(5,7,1)", "b=torus(20,5)&cylinder(8,40,center=True).at(20,0,0)"] { fits(s); }
}

#[test]
fn rounds_and_corners() {
    for s in ["b=box(40,30,12)\nb.fillet(3,all)", "b=box(40,30,12).rotate([1,1,0],20)\nb.fillet(3,all)", "b=box(40,30,12)-cylinder(6,40,center=True)\nb.fillet(2,round and top)\nb.chamfer(1,Z)", "b=box(40,30,12)\nb.shell(2,top)"] { fits(s); }
}

#[test]
fn free_forms() {
    for s in [
        "b=loft(ellipse(20,12),ellipse(15,9).at(0,0,10))", "b=loft(rect(40,30),circle(8).at(0,0,20))", "b=circle(2).sweep(helix(10,6,3))", "b=text(\"Rust\",20).extrude(3)", "b=loft(circle(8),rect(9,14).at(3,2,12),ellipse(4,6).at(0,0,25))",
        "b=rect(6,10).at(15,0).revolve(200)", "b=ellipse(4,7).at(15,0).revolve(200)",
    ] { fits(s); }
}

#[test]
fn kinds_stay_where_they_can() {
    let kinds = |s: &str| bodies(s, "b").iter().flat_map(|b| Occt.faces(b).unwrap()).map(|f| f.kind).collect::<Vec<_>>();
    let round = |s: &str| kinds(s).iter().find_map(|k| if let FaceKind::Cylinder { r, .. } = k { Some(*r) } else { None });
    near(round("b=cylinder(8,20).scale([1,1,2])").unwrap(), 8.0, 1e-12, "along");
    near(round("b=cylinder(8,20).scale([2,2,1])").unwrap(), 16.0, 1e-12, "across");
    assert_eq!(round("b=cylinder(8,20).scale([2,1,1])"), None);
    near(round("b=cylinder(8,20).scale([2,1,1]).scale([0.5,1,1])").unwrap(), 8.0, 1e-12, "back");
    assert!(kinds("b=cone(10,4,15).scale([2,2,1])").iter().any(|k| matches!(k, FaceKind::Cone { .. })));
    assert_eq!(kinds("b=box(4,5,6).rotate([1,2,3],20).scale([1,2,3])").iter().filter(|k| matches!(k, FaceKind::Flat { .. })).count(), 6);
}

/// What comes out is worked on like any other body.
#[test]
fn work_goes_on() {
    let v = |s: &str| { let b = bodies(s, "b"); for x in &b { let bad = Occt.check(x).unwrap(); assert!(bad.is_empty(), "{s}: {bad:?}"); } b.iter().map(|b| Occt.mass(b).unwrap().volume).sum::<f64>() };
    use std::f64::consts::PI;
    let ball = 4.0 / 3.0 * PI * 1000.0 * 1.5 * 0.8;
    near(v("b=sphere(10).scale([1.5,0.8,1])-box(100,100,100)"), ball / 2.0, 1e-8, "half a pressed ball");
    near(v("b=sphere(10).scale([1.5,0.8,1])-box(100,100,100).at(50,0,-50)"), ball / 2.0, 1e-8, "the other half");
    near(v("b=box(60,60,60,center=True)-sphere(10).scale([1.5,0.8,1])"), 216000.0 - ball, 1e-8, "a hollow");
    near(v("b=cylinder(10,20).scale([1.5,1,1])-box(100,100,100).at(0,50,-50)"), PI * 150.0 * 10.0, 1e-8, "half a wall");
    near(v("b=cylinder(10,20).scale([1,1.5,1])-box(100,100,100).at(50,0,-50)"), PI * 150.0 * 10.0, 1e-8, "half a wall across");
    near(v("b=cylinder(10,20).scale([1,1.5,1])+cylinder(10,20).scale([1,1.5,1]).at(0,0,20)"), PI * 150.0 * 40.0, 1e-8, "one on the other");
    near(v("b=cylinder(10,20).rotate(X,90).scale([1,1.5,1.2])+cylinder(10,20).rotate(X,90).scale([1,1.5,1.2]).at(0,30,0)"), PI * 100.0 * 20.0 * 1.8 * 2.0, 1e-8, "one behind the other");
    near(v("b=cylinder(10,20).scale([1,1.5,1]).rotate(Z,90)+cylinder(10,20).scale([1.5,1,1]).at(0,0,20)"), PI * 150.0 * 40.0, 1e-8, "turned");
    near(v("b=torus(20,5).scale([1,2,1])-box(200,200,100)"), PI * PI * 20.0 * 25.0 * 2.0, 1e-8, "half a pressed ring");
    let full = v("b=cylinder(10,20).scale([1,1.5,1])");
    for s in ["b=cylinder(10,20).scale([1,1.5,1])\nb.fillet(2,top)", "b=cylinder(10,20).scale([1,1.5,1])\nb.chamfer(2,top)", "b=cylinder(10,20).scale([1,1.5,1])\nb.shell(1,top)", "b=cylinder(10,20).scale([1,1.5,1])\nb.offset(-1)", "b=cylinder(10,20).scale([1,1.5,1])\nb.hole(4)"] { let x = v(s); assert!(x < full && x > 0.1 * full, "{s}: {x}"); }
}

#[test]
fn through_a_file() {
    for s in ["b=sphere(10).scale([1.5,0.8,1])", "b=cylinder(10,20).scale([1,1.5,1])", "b=box(40,30,12)\nb.fillet(3,all)\nb=b.scale([1,2,1.2])"] {
        let b = bodies(s, "b");
        let cx = Ctx::new(1, Default::default());
        let data = Occt.write(&cx, Format::Step, &[Part { name: "t", bodies: &b }]).unwrap();
        let back = Occt.read(&cx, &data).unwrap();
        near(back.iter().map(|b| Occt.mass(b).unwrap().volume).sum(), b.iter().map(|b| Occt.mass(b).unwrap().volume).sum(), 1e-8, s);
        for x in &back { let bad = Occt.check(x).unwrap(); assert!(bad.is_empty(), "{s}: {bad:?}"); }
    }
}

#[test]
fn what_is_wrong_is_said() {
    let why = |s: &str, words: &str| { let r = run(s); assert!(!r.ok() && r.to_string().contains(words), "{s}\n{r}"); };
    why("b=box(4,5,6).scale([1,0,1])", "more than 0");
    why("b=box(4,5,6).scale([1,-1,1])", "more than 0");
    why("b=circle(5).scale([1,2,1])", "takes only one factor");
}
