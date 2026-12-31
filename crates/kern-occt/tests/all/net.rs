//! Bodies that are only triangles, among solids, with the words of the language.
use crate::common::*;
use kern_occt::kern_mesh::{obj, ply, stl, Mesh};
use kern_occt::Occt;
use kern_script::kernel::Kernel;
use kern_script::{Options, Report, Runner};
use std::f64::consts::PI;

fn with(src: &str, name: &str, bytes: Vec<u8>) -> Report<Body> {
    let mut opt = Options::default();
    opt.inputs.insert(name.into(), bytes.into());
    Runner::new(Occt).run(src, &opt)
}
fn one(src: &str) -> Body { let l = bodies(src, "b"); assert_eq!(l.len(), 1, "{src}"); l[0].clone() }
fn wrong(src: &str, says: &str) { let r = run(src); let t = r.to_string(); assert!(!r.ok() && t.contains(says), "{src}\n{t}"); }

#[test]
fn a_solid_becomes_a_mesh_and_works_like_one() {
    let b = one("b=box(10,20,30).mesh()");
    assert!(b.mesh().is_some_and(|m| m.is_closed()));
    near(volume("b=box(10,20,30).mesh()"), 6000.0, 1e-12, "box");
    let ball = 4.0 / 3.0 * PI * 1000.0;
    near(volume("b=sphere(r=10).mesh(off=0.01)"), ball, 4e-3, "ball");
    assert!(one("b=sphere(r=10).mesh(off=0.01)").mesh().unwrap().t.len() > one("b=sphere(r=10).mesh(off=0.2)").mesh().unwrap().t.len());
    // moving, turning, mirroring and sizes, as with any other body
    let m = mass("b=box(10,20,30).mesh().at(5,0,0).rotate(Z,90).mirror(X)");
    let w = mass("b=box(10,20,30).at(5,0,0).rotate(Z,90).mirror(X)");
    near(m.volume, w.volume, 1e-12, "moved");
    assert!((m.center - w.center).norm() < 1e-9, "{:?} {:?}", m.center, w.center);
    near(volume("b=box(10,20,30).mesh().scale([1,2,0.5])"), 6000.0, 1e-12, "sizes");
    assert!(one("b=box(10,20,30).mesh().mirror(X)").mesh().unwrap().volume() > 0.0);
}

#[test]
fn joined_and_cut_with_solids() {
    let hole = PI * 64.0 * 10.0;
    for (src, want) in [
        ("b=box(20,20,10).mesh()-cylinder(8,30)", 4000.0 - hole),
        ("b=box(20,20,10)-cylinder(8,30).mesh(off=0.002)", 4000.0 - hole),
        ("b=box(20,20,10).mesh()+box(20,20,10).at(10,0,0)", 6000.0),
        ("b=box(20,20,10)&box(20,20,10).mesh().at(10,5,0)", 10.0 * 15.0 * 10.0),
        ("b=union(box(20,20,10).mesh(),box(5,5,40),box(40,5,5))", mass("b=union(box(20,20,10),box(5,5,40),box(40,5,5))").volume),
    ] { near(volume(src), want, 2e-3, src); assert!(one(src).mesh().is_some(), "{src}"); }
    // what no mesh touches stays a solid
    let r = run("b=box(10,10,10)-box(5,5,5).mesh().at(50,0,0)");
    assert!(r.ok() && r.to_string().contains("misses") && r.bodies[0].1[0].mesh().is_none(), "{r}");
}

#[test]
fn split_and_flat_cut() {
    near(volume("a,b=box(20,20,10).mesh().split(Z,1)"), 20.0 * 20.0 * 9.0, 1e-9, "the upper part");
    near(volume("b,a=box(20,20,10).mesh().split(Z,1)"), 20.0 * 20.0, 1e-9, "the lower part");
    let whole = "s=box(20,20,10)-cylinder(8,30)\n";
    let want = mass(&format!("{whole}b=s.section(Z,1).thicken(3)")).volume;
    near(volume(&format!("{whole}b=s.mesh(off=0.002).section(Z,1).thicken(3)")), want, 2e-3, "a face with a hole in it");
    // a ring within a ring
    let tubes = "s=cylinder(40,10)-cylinder(30,20)+(cylinder(20,10)-cylinder(10,20))\n";
    let want = mass_of_pieces(&format!("{tubes}b=s.section(X,0)")).area;
    near(mass_of_pieces(&format!("{tubes}b=s.mesh(off=0.002).section(X,0)")).area, want, 2e-3, "a ring within a ring");
}

/// A cube with a side missing, one side the wrong way round and a loose crumb.
fn broken() -> Mesh {
    let mut m = (**one("b=box(20,20,20).mesh()").mesh().unwrap()).clone();
    m.t.remove(0);
    let l = m.t.len() - 1; m.t[l].swap(0, 1);
    let crumb = m.p.len() as u32;
    let c = kern_math::Vec3::new(30.0, 0.0, 0.0);
    m.p.extend([c, c + kern_math::Vec3::X * 0.1, c + kern_math::Vec3::Y * 0.1]);
    m.t.push([crumb, crumb + 1, crumb + 2]);
    m
}

#[test]
fn files_come_in_as_meshes_and_are_repaired() {
    let m = broken();
    for (name, file) in [("s.stl", stl(&[&m])), ("s.obj", obj(&[("s", &m)])), ("s.ply", ply(&m))] {
        let r = with(&format!("s=load(\"{name}\")\nb=s.repair()\nb"), name, file.clone());
        assert!(r.ok(), "{name}\n{r}");
        let b = &r.bodies.iter().find(|x| x.0 == "b").unwrap().1[0];
        near(Occt.mass(b).unwrap().volume, 8000.0, 1e-6, name);
        assert!(Occt.check(b).unwrap().is_empty());
        let r = with(&format!("s=load(\"{name}\")\nb=s-box(5,5,50)"), name, file);
        assert!(!r.ok() && r.to_string().contains("repair()"), "{name}\n{r}");
    }
}

#[test]
fn lighter_and_smoother() {
    let b = one("b=sphere(r=10).mesh(off=0.005).reduce(500)");
    let n = b.mesh().unwrap().t.len();
    assert!((400..=500).contains(&n), "{n}");
    near(volume("b=sphere(r=10).mesh(off=0.005).reduce(off=0.05)"), 4.0 / 3.0 * PI * 1000.0, 1.5e-2, "a ball");
    near(volume("b=box(10,10,10).mesh().smooth(0.5)"), 1000.0, 1e-9, "sharp edges stay");
}

#[test]
fn out_again() {
    let r = run("b=box(20,20,10).mesh()-cylinder(8,30)\nexport(b,\"b.stl\")\nexport(b,\"b.3mf\")\nexport(b,\"b.glb\")\nexport(b,\"b.png\")");
    assert!(r.ok(), "{r}");
    assert_eq!(r.exports.len(), 4);
    for (i, name) in ["b.stl", "b.3mf"].iter().enumerate() {
        let back = with(&format!("b=load(\"{name}\")\nb"), name, r.exports[i].bytes.to_vec());
        assert!(back.ok(), "{back}");
        near(Occt.mass(&back.bodies[0].1[0]).unwrap().volume, volume("b=box(20,20,10).mesh()-cylinder(8,30)"), 1e-5, "there and back");
    }
}

#[test]
fn says_what_a_mesh_cannot_do() {
    for s in ["fillet(1)", "chamfer(1)", "shell(1)", "offset(1)", "draft(5)"] { let src = format!("b=box(9,9,9).mesh().{s}"); let r = run(&src); let t = r.to_string(); assert!(!r.ok() && !t.contains("panic"), "{src}\n{t}"); println!("{src}: {}", t.lines().take(3).collect::<Vec<_>>().join(" / ")); }
    wrong("b=box(9,9,9).mesh().fillet(1)", "a mesh has none that");
    wrong("b=box(9,9,9).repair()", "no mesh");
    wrong("b=box(9,9,9).mesh().reduce()", "one of the two");
    wrong("b=box(9,9,9).mesh().reduce(100,off=1)", "one of the two");
    wrong("b=box(9,9,9).mesh()\nexport(b,\"b.step\")", "STEP");
    let r = run("b=box(9,9,9).mesh()\nexport(b,\"b.pdf\")"); println!("{r}"); assert!(!r.ok());
}

#[test]
fn moments_of_inertia() {
    for (src, rel) in [("box(20,30,5).at(100,3,7).rotate(X,20)", 1e-9), ("(box(30,20,10)-cylinder(4,50).at(9,2,0)).rotate(Y,30)", 1e-3), ("box(20,30,5).shell(1,top)", 1e-9)] {
        let of = |s: String| Occt.squares(&one(&s)).unwrap();
        let (a, b) = (of(format!("b={src}")), of(format!("b=({src}).mesh(off=0.002)")));
        let most = a[0].max(a[1]).max(a[2]);
        for k in 0..6 { assert!((a[k] - b[k]).abs() < rel * most, "{src}: {a:?} {b:?}"); }
    }
}

#[test]
fn two_things_in_a_file_are_two_bodies() {
    let r = run("a=box(9,9,9).mesh()\nc=sphere(4).at(20,0,0)\nexport([a,c],\"t.3mf\")");
    let back = with("b=load(\"t.3mf\")\nassert b.solids==2\nb", "t.3mf", r.exports[0].bytes.to_vec());
    assert!(back.ok(), "{back}");
}
