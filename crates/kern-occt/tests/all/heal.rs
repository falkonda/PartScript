//! Faces that are taken away, and faces that get another place, with the volumes they have to leave.
use crate::common::*;
use kern_occt::Occt;
use kern_script::kernel::{Cancel, Ctx, FaceInfo, FaceKind, Kernel};
use std::f64::consts::PI;

fn cx() -> Ctx { Ctx::new(9, Cancel::default()) }
fn curved(f: &FaceInfo) -> bool { !matches!(f.kind, FaceKind::Flat { .. }) }
fn radius(f: &FaceInfo) -> f64 { match f.kind { FaceKind::Cylinder { r, .. } | FaceKind::Sphere { r } => r, FaceKind::Torus { minor, .. } => minor, _ => 0.0 } }

/// What is left without the faces that `f` takes.
#[track_caller]
fn without(src: &str, f: impl Fn(&FaceInfo) -> bool) -> Vec<Body> {
    let b = bodies(src, "b").remove(0);
    let gone: Vec<usize> = Occt.faces(&b).unwrap().iter().enumerate().filter(|x| f(x.1)).map(|x| x.0).collect();
    assert!(!gone.is_empty(), "{src}: no face is taken");
    let start = std::time::Instant::now();
    let v = kern_occt::remove(&cx(), &b, &gone).unwrap_or_else(|e| panic!("{src} without {gone:?}: {e:?}"));
    if start.elapsed().as_millis() > 300 { println!("{} ms for {src}", start.elapsed().as_millis()); }
    for b in &v { let bad = Occt.check(b).unwrap(); assert!(bad.is_empty(), "{src}: {bad:?}"); }
    v
}
/// The same body as another script makes, with as many faces.
#[track_caller]
fn leaves(src: &str, f: impl Fn(&FaceInfo) -> bool, like: &str) {
    let v = without(src, f);
    assert_eq!(v.len(), 1, "{src} falls apart");
    let (a, w) = (Occt.mass(&v[0]).unwrap(), bodies(like, "b").remove(0));
    let b = Occt.mass(&w).unwrap();
    near(a.volume, b.volume, 1e-9, src);
    near(a.area, b.area, 1e-9, src);
    near((a.center - b.center).norm() + 1.0, 1.0, 1e-9, src);
    assert_eq!(Occt.faces(&v[0]).unwrap().len(), Occt.faces(&w).unwrap().len(), "{src}: faces");
    assert_eq!(Occt.edges(&v[0]).unwrap().len(), Occt.edges(&w).unwrap().len(), "{src}: edges");
}

const BLOCK: &str = "b=box(40,30,10)";

#[test]
fn holes_and_pockets() {
    leaves("b=box(40,30,10)-cylinder(4,30,center=True)", curved, BLOCK);
    leaves("b=box(40,30,10)-cylinder(4,6).at(0,0,6)", |f| curved(f) || f.bounds.max.z < 7.0 && f.bounds.min.z > 5.0, BLOCK);
    leaves("b=box(40,30,10)-box(10,8,6).at(5,0,6)", |f| f.bounds.min.x > -1.0 && f.bounds.max.x < 11.0, BLOCK);
    // open at the side, and right through
    leaves("b=box(40,30,10)-box(10,8,6).at(18,0,6)", |f| f.bounds.min.x > 10.0 && f.bounds.max.z > 5.9 && f.bounds.min.z > 5.0 && f.bounds.min.y > -5.0 && f.bounds.max.y < 5.0, BLOCK);
    leaves("b=box(40,30,10)-box(60,8,6).at(0,0,6)", |f| f.bounds.min.y > -5.0 && f.bounds.max.y < 5.0 && f.bounds.min.z > 5.0, BLOCK);
    // the bore of two, with its seat
    leaves("b=box(40,30,10)-cylinder(4,30,center=True).at(-8,0,0)-cylinder(3,30,center=True).at(8,0,0)", |f| radius(f) == 3.0, "b=box(40,30,10)-cylinder(4,30,center=True).at(-8,0,0)");
}

#[test]
fn bosses_and_steps() {
    leaves("b=box(40,30,10)+cylinder(4,6).at(5,5,10)", |f| f.bounds.max.z > 11.0, BLOCK);
    leaves("b=box(40,30,10)+box(10,30,5).at(15,0,10)", |f| f.bounds.min.z > 9.9 && f.bounds.max.z > 11.0, BLOCK);
}

#[test]
fn rounds_and_chamfers() {
    for (r, n) in [("b.fillet(2,top and front)", 1), ("b.fillet(2,top)", 4), ("b.fillet(2,all)", 20), ("b.fillet(2,Z)", 4)] {
        let src = format!("{BLOCK}\n{r}");
        let took = bodies(&src, "b")[0].clone();
        assert_eq!(Occt.faces(&took).unwrap().iter().filter(|f| curved(f)).count(), n, "{r}");
        leaves(&src, curved, BLOCK);
    }
    let lean = |f: &FaceInfo| matches!(f.kind, FaceKind::Flat { normal, .. } if normal.x.abs().max(normal.y.abs()).max(normal.z.abs()) < 0.99);
    leaves(&format!("{BLOCK}\nb.chamfer(2,top)"), lean, BLOCK);
    leaves(&format!("{BLOCK}\nb.chamfer(2,all)"), lean, BLOCK);
    // around a rim, and at the foot of a boss
    leaves("b=cylinder(10,20)\nb.fillet(3,top)", |f| radius(f) == 3.0, "b=cylinder(10,20)");
    leaves("b=box(40,30,10)+cylinder(5,10).at(0,0,10)\nb.fillet(2,concave)", |f| radius(f) == 2.0, "b=box(40,30,10)+cylinder(5,10).at(0,0,10)");
    leaves("b=box(40,30,10)-cylinder(5,20,center=True)\nb.fillet(1,circle and top)", |f| radius(f) == 1.0, "b=box(40,30,10)-cylinder(5,20,center=True)");
    // inside and outside in one go
    let l = "b=box(40,30,10)+box(10,30,20).at(-15,0,10)";
    leaves(&format!("{l}\nb.fillet(2,concave)\nb.fillet(1,convex and top)"), curved, l);
}

#[test]
fn slants_that_meet_further_away() {
    // the top of a pyramid that was cut off
    let b = bodies("b=cone(10,5,10)", "b").remove(0);
    let top = Occt.faces(&b).unwrap().iter().position(|f| f.bounds.min.z > 9.0).unwrap();
    let v = kern_occt::remove(&cx(), &b, &[top]).unwrap();
    near(Occt.mass(&v[0]).unwrap().volume, PI * 100.0 * 20.0 / 3.0, 1e-9, "a cone gets its tip");
}
