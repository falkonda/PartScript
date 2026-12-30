//! Surfaces over open edges and lines: flat ones, holes in a surface, and those that bend least.
use crate::common::bodies;
use kern_occt::{Body, Occt};
use kern_script::{Kernel, Options, Runner};
use kern_script::kernel::Bend;
use std::f64::consts::PI;

fn made(src: &str) -> Vec<Body> {
    let v = bodies(src, "b");
    for b in &v { assert!(Occt.check(b).unwrap().is_empty(), "{src}"); }
    v
}
fn area(src: &str) -> f64 { made(src).iter().map(|b| Occt.mass(b).unwrap().area).sum() }
fn volume(src: &str) -> f64 { made(src).iter().map(|b| Occt.mass(b).unwrap().volume).sum() }
fn near(x: f64, y: f64, part: f64, what: &str) { assert!((x - y).abs() <= part * y.abs(), "{what}: {x} instead of {y}"); }
fn wrong(src: &str) -> String { Runner::new(Occt).run(&format!("{src}\nprint(b)"), &Options::default()).errors.iter().map(|d| d.to_string()).collect::<Vec<_>>().join("\n") }

/// The front of the patch goes on the front of the surface beside it: together they close up, and thickening goes one way.
#[test]
fn flat_openings() {
    let tube = "t=rect(40,30).outline().extrude(20)\n";
    near(area(&format!("{tube}b=patch(t.edges(top))")), 1200.0, 1e-9, "one end");
    assert_eq!(made(&format!("{tube}b=patch(t)")).len(), 2);
    near(volume(&format!("{tube}b=sew(t,patch(t))")), 24000.0, 1e-9, "box");
    near(volume(&format!("{tube}b=sew(t,patch(t.edges(bottom))).thicken(2)")), 44.0 * 34.0 * 22.0 - 24000.0, 1e-9, "tray");
    near(volume("t=circle(10).outline().extrude(20)\nb=sew(t,patch(t))"), 2000.0 * PI, 1e-9, "cylinder");
    near(area("b=patch(path([0,0],[20,0],[20,10],[0,0]))"), 100.0, 1e-9, "triangle");
    near(area("b=patch(box(20,20,20).edges(top))"), 400.0, 1e-9, "solid");
    near(area("b=patch(circle(10).outline().at(3,4,5))"), 100.0 * PI, 1e-9, "circle");
}

#[test]
fn holes_in_a_surface_close_exactly() {
    let whole = 2.0 * PI * 20.0 * 60.0;
    let t = "t=circle(20).outline().extrude(60)-cylinder(8,100,center=True).rotate(Y,90).at(0,0,30)\n";
    let v = made(&format!("{t}b=patch(t.edges(not (top or bottom)),smooth=True)"));
    assert_eq!(v.len(), 2);
    let gone = whole - Occt.mass(&bodies(&format!("{t}b=t"), "b")[0]).unwrap().area;
    near(v.iter().map(|b| Occt.mass(b).unwrap().area).sum(), gone, 1e-7, "cylinder");
    near(volume(&format!("{t}t=sew(t,patch(t.edges(not (top or bottom)),smooth=True))\nb=sew(t,patch(t))")), 400.0 * PI * 60.0, 1e-7, "closed");
    // A free surface with a hole in it.
    let w = "w=path([-40,-30,10],spline([-10,-30,20],[10,-30,5],[40,-30,15])).extrude([0,60,0])\nt=w-cylinder(9,100).at(5,3,-50)\n";
    let all = area(&format!("{w}b=w"));
    near(area(&format!("{w}b=sew(t,patch(t.edges(x=[-9,19]),smooth=True))")), all, 1e-6, "wave");
}

#[test]
fn a_ball_gets_its_top_back() {
    // Cut off above, at several heights: the patch is not exactly round, but nearly.
    for (z, part) in [(18.0, 1e-3), (14.0, 3e-3), (6.0, 1e-2), (0.0, 3e-2)] {
        let b = made(&format!("t=sphere(20).faces(all).surface().split(Z,{z})[0]\nb=patch(t,smooth=True)"));
        let s = Occt.bounds(&b[0]).unwrap();
        near(s.max.z, 20.0, part, &format!("cut at {z}"));
        near(Occt.mass(&b[0]).unwrap().area, 2.0 * PI * 20.0 * (20.0 - z), 0.06, "area");
    }
    let top = |k: f64| Occt.bounds(&made(&format!("t=circle(10).outline().extrude(20)\nb=patch(t.edges(top),smooth=True,bulge={k})"))[0]).unwrap().max.z - 20.0;
    near(top(1.0), 10.0, 3e-3, "dome");
    near(top(0.5), 5.0, 3e-3, "half");
    assert!(volume("t=circle(10).outline().extrude(20)\nb=sew(t,patch(t.edges(top),smooth=True),patch(t.edges(bottom)))") > 2000.0 * PI);
}

/// How many edges have a kink, of a body whose edges are all between two faces.
fn kinks(src: &str) -> usize { Occt.edges(&made(src)[0]).unwrap().iter().filter(|e| e.bend != Bend::Smooth).count() }

#[test]
fn edges_that_wander() {
    // Four free lines in space.
    let four = "b=patch(path([0,0,0],spline([20,-3,8],[40,0,0]),spline([44,20,-6],[40,40,5]),spline([20,42,12],[0,40,0]),spline([-3,20,4],[0,0,0])))";
    assert!(area(four) > 1600.0);
    // A saddle between straight lines, and its area as a surface that bends least.
    let s = area("b=patch(path([0,0,0],[30,0,10],[30,30,0],[0,30,10],[0,0,0]))");
    assert!(s > 900.0 && s < 960.0, "{s}");
    // A corner of a box, whose edges go around three sides.
    let c = made("b=patch(path([0,0,0],[30,0,0],[30,0,30],[30,30,30],[0,30,30],[0,30,0],[0,0,0]))");
    assert_eq!(c.len(), 1);
    // The end of a tube cut slantwise and one with a wavy rim.
    near(volume("t=circle(10).outline().extrude(40).split([1,0,1],20)[0]\nb=sew(t,patch(t))"), 100.0 * PI * 20.0 * 2.0f64.sqrt(), 1e-7, "slanted");
    let w = "t=circle(10).outline().extrude(40)-cylinder(12,60,center=True).rotate(Y,90).at(0,0,45)\n";
    assert!(volume(&format!("{w}b=sew(t,patch(t))")) > 0.0);
    assert!(volume(&format!("{w}b=sew(t,patch(t.edges(not bottom),smooth=True),patch(t.edges(bottom)))")) > 0.0);
}

#[test]
fn smooth_between_several_faces() {
    // A square tube with rounded corners gets a cushion.
    let t = "t=rect(40,30).fillet(8).outline().extrude(20)\n";
    assert!(volume(&format!("{t}b=sew(t,patch(t.edges(top),smooth=True),patch(t.edges(bottom)))")) > 24000.0);
    // With sharp corners there it cannot follow both walls.
    let t = "t=rect(40,30).outline().extrude(20)\n";
    assert!(volume(&format!("{t}b=sew(t,patch(t.edges(top),smooth=True,bulge=0.5),patch(t.edges(bottom)))")) > 24000.0);
    // Only the edges of the flat end are sharp.
    let lid = |t: &str| kinks(&format!("{t}b=sew(t,patch(t.edges(top),smooth=True),patch(t.edges(bottom)))"));
    assert_eq!(lid("t=circle(10).outline().extrude(20)\n"), 1);
    assert_eq!(lid("t=rect(40,30).fillet(8).outline().extrude(20)\n"), 8);
}

#[test]
fn what_cannot_be_filled() {
    let t = "t=rect(40,30).outline().extrude(20)\n";
    assert!(wrong(&format!("{t}b=patch(t.edges(top and left))")).contains("do not close up"), "{}", wrong(&format!("{t}b=patch(t.edges(top and left))")));
    assert!(wrong("b=patch(path([0,0],[10,0],[10,10]))").contains("do not close up"));
    assert!(wrong("b=patch(box(10,10,10).edges(top),smooth=True)").contains("two faces meet"));
    assert!(wrong("b=patch(box(10,10,10))").contains("no open edge"));
}

#[test]
fn any_size_and_place() {
    for r in [0.5, 2000.0] {
        let t = format!("t=circle({r}).outline().extrude({r}).rotate([1,2,3],40).at({r},7,-{r})\n");
        near(volume(&format!("{t}b=sew(t,patch(t))")), PI * r * r * r, 1e-7, "moved");
        let h = format!("t=(circle({r}).outline().extrude({r})-cylinder({r}/4,3*{r},center=True).rotate(Y,90).at(0,0,{r}/2)).rotate([1,2,3],40)\n");
        assert!(volume(&format!("{h}b=sew(t,patch(t,smooth=True))")) > PI * r * r * r);
        let d = made(&format!("t=sphere({r}).faces(all).surface().split(Z,0)[0].rotate(X,90).at(3,4,5)\nb=patch(t,smooth=True)"));
        near(Occt.mass(&d[0]).unwrap().area, 2.0 * PI * r * r, 0.06, "ball");
        let w = format!("t=circle({r}).outline().extrude(4*{r})-cylinder(1.2*{r},6*{r},center=True).rotate(Y,90).at(0,0,4.5*{r})\nb=sew(t,patch(t))");
        assert!(volume(&w) > 9.0 * r * r * r);
    }
}

/// The outline of a shape is its very edge, also along a spline, so a wall on it closes with the shape.
#[test]
fn an_outline_is_the_edge() {
    for s in ["poly([-20,0],spline([-10,12],[5,8],[20,0]))", "poly([-20,0],[0,-9],[20,0],spline([5,8],[-10,12],[-20,0]))", "poly([0,0],[30,0],arc([36,8],[30,16]),spline([18,22],[10,9],[0,14]))"] {
        let solid = area(&format!("b={s}.extrude(7)"));
        let lid = area(&format!("b={s}.extrude(7).faces(top).surface()"));
        let wall = area(&format!("b={s}.outline().extrude(7)"));
        near(wall, solid - 2.0 * lid, 1e-8, s);
        near(volume(&format!("t={s}.outline().extrude(7)\nb=sew(t,patch(t))")), volume(&format!("b={s}.extrude(7)")), 1e-7, s);
    }
}

/// A line that almost turns back where a spline meets it: its length was measured wrongly, and the surface refused.
#[test]
fn a_line_that_turns_back() {
    let a = area("b=path([-20,0],spline([-10,12],[5,8],[20,0]),[-20,0]).extrude(7)");
    near(area("b=path([-20,0],spline([-10,12],[5,8],[20,0]),[-20,0]).extrude(70)"), 10.0 * a, 1e-9, "ten times as high");
}
