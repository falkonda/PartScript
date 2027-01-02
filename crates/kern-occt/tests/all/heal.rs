//! Faces that are taken away, and faces that get another place, with the volumes they have to leave.
use crate::common::*;
use kern_occt::Occt;
use kern_math::{Frame, Vec3};
use kern_script::kernel::{By, Cancel, Ctx, FaceInfo, FaceKind, Kernel};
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
    let v = Occt.remove(&cx(), &b, &gone).unwrap_or_else(|e| panic!("{src} without {gone:?}: {e:?}"));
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
    let v = Occt.remove(&cx(), &b, &[top]).unwrap();
    near(Occt.mass(&v[0]).unwrap().volume, PI * 100.0 * 20.0 / 3.0, 1e-9, "a cone gets its tip");
}

#[test]
fn hard_cases() {
    // leaning walls: the gap closes along the slopes
    leaves("b=box(40,30,10).draft(5)-cylinder(4,30,center=True)", |f| radius(f) == 4.0, "b=box(40,30,10).draft(5)");
    // a pocket in a pocket: only the inner one, then both
    let (one, two) = ("b=box(40,30,20)-box(20,16,8).at(0,0,12)", "b=box(40,30,20)-box(20,16,8).at(0,0,12)-box(10,8,6).at(0,0,6)");
    leaves(two, |f| f.bounds.min.x > -6.0 && f.bounds.max.x < 6.0, one);
    leaves(two, |f| f.bounds.min.x > -11.0 && f.bounds.max.x < 11.0, "b=box(40,30,20)");
    // a hole across another, and a hole in a round bar
    leaves("b=cylinder(10,40)-cylinder(3,40,center=True,axis=X).at(0,0,20)", |f| radius(f) == 3.0, "b=cylinder(10,40)");
    leaves("b=sphere(10)-cylinder(3,40,center=True)", |f| radius(f) == 3.0, "b=sphere(10)");
    leaves("b=torus(20,5)-cylinder(2,40,center=True).at(20,0,0)", |f| radius(f) == 2.0, "b=torus(20,5)");
    // the same with something that stays: a hole beside, a cut through the pole, a tip
    leaves("b=torus(20,5)-cylinder(2,40,center=True).at(-14,14,0)-cylinder(1,40,center=True).at(14,14,0)", |f| radius(f) == 1.0, "b=torus(20,5)-cylinder(2,40,center=True).at(-14,14,0)");
    leaves("b=sphere(10)-cylinder(3,40,center=True)-cylinder(2,40,center=True,axis=X)", |f| radius(f) == 2.0, "b=sphere(10)-cylinder(3,40,center=True)");
    leaves("b=sphere(10)-cylinder(2,40,center=True,axis=X)", |f| radius(f) == 2.0, "b=sphere(10)");
    leaves("b=cone(10,0,20)-cylinder(2,40,center=True,axis=X).at(0,0,5)", |f| radius(f) == 2.0, "b=cone(10,0,20)");
}

/// A face that nothing around it can replace is an error and never a wrong body.
#[test]
fn what_cannot_close_is_said() {
    for (src, z) in [("b=box(40,30,10)", 9.0), ("b=cylinder(10,20)", 19.0)] {
        let b = bodies(src, "b").remove(0);
        let top = Occt.faces(&b).unwrap().iter().position(|f| f.bounds.min.z > z).unwrap();
        let e = Occt.remove(&cx(), &b, &[top]);
        println!("{src}: {:?}", e.as_ref().map(|v| v.len()));
        assert!(e.is_err(), "{src}");
    }
    let b = bodies("b=sphere(10)", "b").remove(0);
    assert!(Occt.remove(&cx(), &b, &[0]).is_err());
}

#[test]
fn many_faces_at_once() {
    let src = "b=box(60,60,10)-cylinder(1.5,30,center=True).at(grid(10,10,5,5))";
    leaves(src, curved, "b=box(60,60,10)");
    without(src, |f| curved(f) && f.bounds.min.x < -23.5 && f.bounds.min.y < -23.5);
}

#[test]
fn as_a_word_in_a_script() {
    let volume = |s: &str| Occt.mass(&bodies(s, "b")[0]).unwrap().volume;
    near(volume("b=box(40,30,10)\nb.hole(6)\nb.remove(round and r=3)"), 12000.0, 1e-9, "a hole");
    near(volume("b=box(40,30,10)\nb.fillet(2,all,name=\"soft\")\nb.remove(\"soft\")"), 12000.0, 1e-9, "a named step");
    near(volume("b=box(40,30,10)\npin=cylinder(4,6).on(b,top)\nb+=pin\nb.remove(pin)"), 12000.0, 1e-9, "what a body brought");
    near(volume("b=box(40,30,10)-cylinder(4,30,center=True)\nb.faces(round).remove()"), 12000.0, 1e-9, "a pick");
    near(volume("b=box(40,30,10)\nb.replace(rect(1,1).at(0,0,15),top)"), 18000.0, 1e-9, "up to a plane");
    near(volume("b=box(40,30,10)\nc=box(5,5,5).at(100,0,20)\nb.faces(top).replace(c.faces(bottom))"), 24000.0, 1e-9, "up to a face of another body");
    near(volume("b=box(40,30,10)\nb.replace(sphere(40).at(0,0,60),top)"), volume("b=box(40,30,60)-sphere(40).at(0,0,60)"), 1e-9, "up to a ball");
}

/// The body with other surfaces in place of the faces that `f` takes.
#[track_caller]
fn with(src: &str, f: impl Fn(&FaceInfo) -> bool, by: &By<'_, Body>) -> Body {
    let b = bodies(src, "b").remove(0);
    let old: Vec<usize> = Occt.faces(&b).unwrap().iter().enumerate().filter(|x| f(x.1)).map(|x| x.0).collect();
    assert!(!old.is_empty(), "{src}: no face is taken");
    let mut v = Occt.replace(&cx(), &b, &old, by).unwrap_or_else(|e| panic!("{src}: {e:?}"));
    assert_eq!(v.len(), 1, "{src} falls apart");
    let bad = Occt.check(&v[0]).unwrap();
    assert!(bad.is_empty(), "{src}: {bad:?}");
    v.remove(0)
}
fn plane(o: Vec3, z: Vec3) -> By<'static, Body> { By::Plane(Frame::new(o, z, if z.x.abs() < 0.9 { Vec3::X } else { Vec3::Y }).unwrap()) }
fn volume(b: &Body) -> f64 { Occt.mass(b).unwrap().volume }
fn top(f: &FaceInfo) -> bool { matches!(f.kind, FaceKind::Flat { normal } if normal.z > 0.9) }

#[test]
fn faces_get_another_place() {
    // higher, lower, leaning, and given from the other side
    for (z, up) in [(15.0, 1.0), (4.0, 1.0), (15.0, -1.0)] { near(volume(&with(BLOCK, top, &plane(Vec3::Z * z, Vec3::Z * up))), 1200.0 * z, 1e-9, "a flat top"); }
    let b = with(BLOCK, top, &plane(Vec3::Z * 10.0, Vec3::new(0.2, 0.1, 1.0)));
    near(volume(&b), 12000.0, 1e-9, "a leaning top keeps the volume around its middle");
    assert_eq!(Occt.faces(&b).unwrap().len(), 6);
    // a hole and a boss reach the new face
    near(volume(&with("b=box(40,30,10)-cylinder(4,30,center=True)", top, &plane(Vec3::Z * 14.0, Vec3::new(0.0, 0.2, 1.0)))), 14.0 * (1200.0 - 16.0 * PI), 1e-9, "a hole goes on");
    near(volume(&with("b=box(40,30,10)+cylinder(4,6).at(0,0,10)", |f| top(f) && f.bounds.min.z > 15.0, &plane(Vec3::Z * 20.0, Vec3::new(0.3, 0.0, 1.0)))), 12000.0 + 160.0 * PI, 1e-9, "a boss goes on");
}

#[test]
fn a_face_of_another_body_takes_the_place() {
    // up to a cylinder lying across, larger than the block
    let c = bodies("b=cylinder(30,60,center=True,axis=X)", "b").remove(0);
    let i: Vec<usize> = Occt.faces(&c).unwrap().iter().enumerate().filter(|f| curved(f.1)).map(|f| f.0).collect();
    let b = with(BLOCK, top, &By::Faces(&c, &i));
    let like = bodies("b=box(40,30,40)&cylinder(30,60,center=True,axis=X)", "b").remove(0);
    near(volume(&b), volume(&like), 1e-9, "a bulging top");
    // up to the ball from below: the top becomes a hollow
    let s = bodies("b=sphere(40).at(0,0,60)", "b").remove(0);
    let b = with(BLOCK, top, &By::Faces(&s, &[0]));
    near(volume(&b), volume(&bodies("b=box(40,30,60)-sphere(40).at(0,0,60)", "b")[0]), 1e-9, "a hollow top");
}

#[test]
fn a_new_face_that_does_not_fit_is_said() {
    let b = bodies(BLOCK, "b").remove(0);
    let i = Occt.faces(&b).unwrap().iter().position(top).unwrap();
    let say = |by: &By<'_, Body>| Occt.replace(&cx(), &b, &[i], by).map(|v| v.len()).unwrap_err().message;
    assert_eq!(say(&plane(Vec3::ZERO, Vec3::X)), "the new face stands upright on the old one");
    let open = "the new face and the faces around do not close the body";
    assert_eq!(say(&plane(Vec3::Z * -5.0, Vec3::Z)), open);
    let ball = bodies("b=sphere(5).at(0,0,20)", "b").remove(0);
    assert_eq!(say(&By::Faces(&ball, &[0])), open);
}

#[test]
fn a_face_goes_level_with_another_of_its_body() {
    let src = "b=box(40,30,10)+box(10,30,5).at(15,0,10)";
    let b = bodies(src, "b").remove(0);
    let f = Occt.faces(&b).unwrap();
    let find = |z: f64| f.iter().position(|f| top(f) && (f.bounds.max.z - z).abs() < 1e-6).unwrap();
    for (from, to, v, faces) in [(10.0, 15.0, 18000.0, 6), (15.0, 10.0, 12000.0, 6)] {
        let v2 = Occt.replace(&cx(), &b, &[find(from)], &By::Faces(&b, &[find(to)]));
        let v2 = v2.unwrap_or_else(|e| panic!("{from} to {to}: {e:?}"));
        near(volume(&v2[0]), v, 1e-9, "level");
        assert_eq!(Occt.faces(&v2[0]).unwrap().len(), faces);
    }
}

#[test]
fn a_boss_goes_level_with_its_neighbour() {
    for (more, v) in [("cylinder(4,14).at(15,0,20)", 224.0 * PI), ("box(8,8,14).at(15,0,20)", 896.0), ("cylinder(8,14).at(20,10,20)", 896.0 * PI)] {
        let b = bodies(&format!("b=box(60,40,20)+box(10,10,6).at(-15,0,20)+{more}"), "b").remove(0);
        let f = Occt.faces(&b).unwrap();
        let find = |z: f64| f.iter().position(|f| top(f) && (f.bounds.max.z - z).abs() < 1e-6);
        let low = find(26.0).unwrap();
        let v2 = Occt.replace(&cx(), &b, &[low], &By::Faces(&b, &[find(34.0).unwrap()]));
        near(volume(&v2.unwrap_or_else(|e| panic!("{more}: {e:?}"))[0]), 48000.0 + 1400.0 + v, 1e-9, more);
    }
}

/// The tip of a drilled hole whose axis lies in a side of the part is two faces. One of them alone grew back out of the other, and nothing
/// had happened, or there was no end to it.
#[test]
fn a_tip_in_two_halves_goes_as_one() {
    let r = run("b=box(20,20,20)\np=poly([0,0],[2.5,0],[2.5,-5],[0,-7]).revolve(360)\nb-=p.rotate(Z,270).at(0,10,20)\nb.remove(near(0.5,9.5,13.1))");
    assert!(r.ok(), "{r}");
    let v: f64 = r.bodies.iter().find(|b| b.0 == "b").unwrap().1.iter().map(|b| b.mass().unwrap().volume).sum();
    // half a hole all the way through
    let should = 8000.0 - std::f64::consts::PI * 2.5 * 2.5 / 2.0 * 20.0;
    assert!((v - should).abs() < 1e-3, "{v} and not {should}");
}
