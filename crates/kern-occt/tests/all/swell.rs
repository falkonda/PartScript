//! Rounds whose radius changes along the edge, against integrals over the arcs they are made of.
use crate::common::*;
use kern_occt::Occt;
use kern_script::kernel::{Ctx, Format, Kernel, Part};
use std::f64::consts::PI;

/// What a square corner loses to a round of radius 1, and how far from the corner the middle of that lies.
const AREA: f64 = 1.0 - PI / 4.0;
const MIDDLE: f64 = (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);

/// From 0 to 1 without a jump in slope.
fn ease(t: f64) -> f64 { t * t * (3.0 - 2.0 * t) }

/// The integral of `f` from 0 to 1.
fn sum(f: impl Fn(f64) -> f64) -> f64 { const N: usize = 20000; (0..N).map(|i| f((i as f64 + 0.5) / N as f64)).sum::<f64>() / N as f64 }

/// What a run loses: pieces with their length and the radius they bend with (0 for straight), and the radius by the length.
fn lost(pieces: &[(f64, f64)], r: impl Fn(f64) -> f64) -> f64 {
    let mut from = 0.0;
    pieces.iter().map(|(len, bend)| {
        let v = len * sum(|t| { let r = r(from + t * len); AREA * r * r * if *bend == 0.0 { 1.0 } else { 1.0 - MIDDLE * r / bend } });
        from += len;
        v
    }).sum()
}

fn exact(src: &str) -> f64 { occt_gprop::brep_gprop::volume_properties_eps(&bodies(src, "b")[0].shape, 1e-11, false, false).unwrap().0.mass() }
fn cut(base: &str, round: &str) -> f64 { let r = format!("{base}\nb.fillet({round})"); near(volume(&r), exact(&r), 1e-6, &r); exact(base) - exact(&r) }

#[test]
fn along_one_edge() {
    let b = "b=box(20,10,10)";
    near(cut(b, "1,top and front,to=3,ease=True"), lost(&[(20.0, 0.0)], |x| 1.0 + 2.0 * ease(x / 20.0)), 1e-8, "level at both ends");
    let up = |x: f64| if x < 10.0 { 1.0 + 0.2 * x } else { 3.0 - 0.15 * (x - 10.0) };
    near(cut(b, "1,top and front,to=[3,1.5]"), lost(&[(20.0, 0.0)], up), 1e-8, "a kink in the middle");
    near(cut(b, "1,top and front,to=[[0.5,3],[1,1.5]]"), lost(&[(20.0, 0.0)], up), 1e-8, "the same by its places");
    let hill = |x: f64| if x < 10.0 { 1.0 + 2.0 * ease(x / 10.0) } else { 3.0 - 1.5 * ease(x / 10.0 - 1.0) };
    near(cut(b, "1,top and front,to=[3,1.5],ease=True"), lost(&[(20.0, 0.0)], hill), 1e-8, "a hill");
    near(cut(b, "1,top and front,to=[[0.25,3]]"), lost(&[(20.0, 0.0)], |x| if x < 5.0 { 1.0 + 0.4 * x } else { 3.0 }), 1e-8, "the last one stays");
    let s = run("b=box(20,10,10)\nb.fillet(1,top and front,to=[3,1.5],ease=True)\nprint(b.faces().count,b.faces(top).count)");
    assert_eq!(s.output[0].1, "7 1", "one face for the whole round: {s}");
}

#[test]
fn around_corners() {
    let b = "b=box(40,25,10)\nb.fillet(5,Z)";
    // The top is one run of 4 lines and 4 arcs. It starts with the first edge that is chosen.
    let q = 2.5 * PI;
    let all = 2.0 * (30.0 + 15.0) + 4.0 * q;
    let v = cut(b, "2,top,to=[3,2]");
    let r = |x: f64| 2.0 + (1.0 - (2.0 * x / all - 1.0).abs());
    let from = |p: &[(f64, f64)]| lost(p, r);
    let (l, s, c) = ((30.0, 0.0), (15.0, 0.0), (q, 5.0));
    let ways = [[l, c, s, c, l, c, s, c], [s, c, l, c, s, c, l, c], [c, l, c, s, c, l, c, s], [c, s, c, l, c, s, c, l]].map(|p| from(&p));
    assert!(ways.iter().any(|w| (w - v).abs() < 1e-6), "{v} {ways:?}");
    // An open one, with its ends at sharp corners.
    let b = "b=box(40,25,10)\nb.fillet(5,Z and front)";
    let run = [(20.0, 0.0), c, l, c, (20.0, 0.0)];
    let all = 70.0 + 2.0 * q;
    near(cut(b, "1,top and front,to=3"), lost(&run, |x| 1.0 + 2.0 * x / all), 1e-7, "evenly over five edges");
    near(cut(b, "1,top and front,to=[4,2],ease=True"), lost(&run, |x| { let t = 2.0 * x / all; if t < 1.0 { 1.0 + 3.0 * ease(t) } else { 4.0 - 2.0 * ease(t - 1.0) } }), 1e-7, "smoothly over five edges");
}

#[test]
fn round_edges() {
    let all = 20.0 * PI;
    near(cut("b=cylinder(10,20)", "1,top,to=[3,1],ease=True"), lost(&[(all, 10.0)], |x| { let t = 2.0 * x / all; 1.0 + 2.0 * ease(if t < 1.0 { t } else { 2.0 - t }) }), 1e-7, "the rim of a pin");
    near(-cut("b=box(40,40,5)-cylinder(10,50)", "1,top,r=10,to=[3,1],ease=True") , -lost(&[(all, -10.0)], |x| { let t = 2.0 * x / all; 1.0 + 2.0 * ease(if t < 1.0 { t } else { 2.0 - t }) }), 1e-7, "the rim of a hole");
    near(-cut("b=box(40,40,5)+cylinder(10,20)", "1,concave,to=[3,1],ease=True"), lost(&[(all, -10.0)], |x| { let t = 2.0 * x / all; 1.0 + 2.0 * ease(if t < 1.0 { t } else { 2.0 - t }) }), 1e-7, "the foot of a pin");
}

/// Everything that is built is a sound body, comes back from a STEP file, and gets smaller or larger as it should.
#[test]
fn on_many_shapes() {
    for (b, round) in [
        ("b=ellipse(15,8).extrude(10)", "1,top,to=[3,1],ease=True"),
        ("b=ellipse(15,8).extrude(10)-box(40,40,40).at(0,-20,-5)", "1,top and curve,to=3"),
        ("b=box(40,25,10)\nb.fillet(5,Z)\nb.draft(5)", "1,top,to=[3,1],ease=True"),
        ("b=cone(12,8,10)", "1,top,to=[2,1]"),
        ("b=cone(12,8,10)", "1,bottom,to=[2,1],ease=True"),
        ("b=poly([0,0],[30,0],[24,12],[4,9]).extrude(8)", "1,top and front,to=3"),
        ("b=poly([0,0],[30,0],[24,12],[4,9]).extrude(8)", "1,Z,to=2,ease=True"),
        ("b=box(40,25,10)\nb.fillet(5,Z)\nb.shell(1,top)", "0.3,bottom,to=[0.8,0.3]"),
        // An outline that bends both ways, round and free-form.
        ("b=poly([0,0],[40,0],[40,30],[20,30],[20,12],[0,12],r=4).extrude(8)", "1,top,to=[2.5,0.5,1],ease=True"),
        ("b=poly([0,0],[40,0],[40,30],[20,30],[20,12],[0,12],r=4).extrude(8)", "1,bottom,to=[2.5,1]"),
        ("b=poly([0,0],[30,0],spline([34,8],[26,16],[30,24]),[0,24]).extrude(8)", "1,top and curve,to=2.5,ease=True"),
        // Beside rounds that are there already.
        ("b=box(40,25,10)\nb.fillet(3,Z)\nb.fillet(1,bottom)", "1,top,to=[2.5,1],ease=True"),
        ("b=box(40,25,10)\nb.fillet(4,Z)\nb.fillet(1,top,to=[3,1],ease=True)", "1,bottom,to=[3,1],ease=True"),
        ("b=box(40,25,10)\nb.fillet(2,top and front)", "1,top and back,to=4"),
        // With holes beside it, and at a corner of its own.
        ("b=box(40,25,10)-cylinder(3,30).at(0,-6,-5)", "1,top and front,to=[3,1],ease=True"),
        ("b=box(40,25,10)\nb.rotate([1,2,3],40)", "1,line,z=[8,99],to=2"),
    ] {
        let s = run(&format!("{b}\nv=b.volume\nb.fillet({round})\nprint(v-b.volume)\nb"));
        assert!(s.ok(), "{b} {round}: {s}");
        assert!(s.output[0].1.parse::<f64>().unwrap() > 0.01, "{b} {round}: {s}");
        let made = bodies(&format!("{b}\nb.fillet({round})"), "b");
        let cx = Ctx::new(1, Default::default());
        let file = Occt.write(&cx, Format::Step, &[Part { name: "b", bodies: &made }]).unwrap();
        let back = Occt.read(&cx, &file).unwrap();
        near(Occt.mass(&back[0]).unwrap().volume, Occt.mass(&made[0]).unwrap().volume, 1e-7, round);
        assert!(Occt.check(&back[0]).unwrap().is_empty(), "{b} {round}");
    }
}

/// An end on a leaning face is where that face cuts a longer round.
#[test]
fn ends_that_lean() {
    for (cutter, sort) in [("box(60,99,99,center=True).rotate(Y,20).at(60,0,5)", "over"), ("box(60,99,99,center=True).rotate(Y,-20).at(60,0,5)", "back"), ("box(60,99,99,center=True).rotate(Z,25).at(60,0,5)", "sideways")] {
        // The radius grows by 1 in 20 on both.
        let long = format!("b=box([0,-5,0],[40,5,10])\nb.fillet(1,top and front,to=3)\nb=b-{cutter}");
        let short = bodies(&format!("b=box([0,-5,0],[40,5,10])-{cutter}"), "b");
        let len = Occt.edges(&short[0]).unwrap().iter().find(|e| (e.mid.y + 5.0).abs() + (e.mid.z - 10.0).abs() < 1e-6).unwrap().len;
        let v = exact(&format!("b=box([0,-5,0],[40,5,10])-{cutter}\nb.fillet(1,top and front,to={})", 1.0 + len / 20.0));
        near(v, exact(&long), 1e-9, sort);
    }
}

#[test]
fn what_does_not_work_says_so() {
    for (src, says) in [
        ("b=cylinder(5,10)\nb.fillet(1,top,to=2)", "comes back to its start"),
        ("b=box(20,10,10)\nb.fillet(1,top and front,to=[2,12])", "does not fit"),
        ("b=box(20,10,10)-cylinder(1,30).at(0,-3,-5)\nb.fillet(1,top and front,to=[3.5,1])", "does not fit"),
        ("b=cylinder(10,10)\nb.fillet(1,top,to=[12,1])", "does not fit"),
        ("b=box(9,9,9)\nb.fillet(1,Z,to=[[0.5,2],[0.4,1]])", "do not go up"),
        ("b=box(9,9,9)\nb.fillet(1,Z,to=[])", "to is empty"),
        ("b=box(9,9,9)\nb.fillet(1,Z,ease=True)", "ease= is for a radius that changes"),
    ] { let r = run(src); assert!(!r.ok() && r.to_string().contains(says), "{src}: {r}"); }
}
