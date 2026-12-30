//! Ruled surfaces: straight lines out of edges, at an angle to a face or to a direction, with corners that close.
use crate::common::bodies;
use kern_occt::{Body, Occt};
use kern_script::{Kernel, Options, Runner};
use kern_script::kernel::FaceKind;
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
fn kinds(src: &str) -> String { made(src).iter().flat_map(|b| Occt.faces(b).unwrap().iter().map(|f| match f.kind { FaceKind::Flat { .. } => "flat ", FaceKind::Cylinder { .. } => "pipe ", FaceKind::Cone { .. } => "cone ", _ => "free " }).collect::<Vec<_>>()).collect() }

const BOX: &str = "s=box(40,30,20)\n";

#[test]
fn around_a_box() {
    let o = 10.0 * 0.5f64.sqrt();
    let a = |how: &str| area(&format!("{BOX}b=ruled(s.edges(top),10,{how})"));
    near(a("angle=0"), 60.0 * 50.0 - 1200.0, 1e-9, "level");
    near(a("angle=90"), 1400.0, 1e-9, "upright");
    near(a("angle=45"), 1400.0 + 40.0 * o, 1e-9, "outwards");
    near(a("angle=135"), 1400.0 - 40.0 * o, 1e-9, "inwards");
    near(a("angle=180"), 1000.0, 1e-9, "level, inwards");
    near(a("other=True"), 1400.0, 1e-9, "the sides go on");
    near(a("along=Z"), 1400.0, 1e-9, "a direction");
    near(a("along=Z,angle=45"), 1400.0 + 40.0 * o, 1e-9, "leaning away");
    near(a("along=Z,angle=-45"), 1400.0 - 40.0 * o, 1e-9, "leaning in");
    near(a("along=-Z,angle=45"), 1400.0 + 40.0 * o, 1e-9, "down and away");
    assert_eq!(made(&format!("{BOX}b=ruled(s.edges(top),10,angle=45)")).len(), 1);
    near(area(&format!("{BOX}b=ruled(s.edges(top and front),10,angle=45)")), 400.0, 1e-9, "one edge");
    near(area(&format!("{BOX}b=ruled(s.edges(top and (front or right)),10,angle=90)")), 700.0, 1e-9, "two edges");
    // two runs, two bodies
    assert_eq!(made(&format!("{BOX}b=ruled(s.edges(top or bottom),5)")).len(), 2);
}

#[test]
fn round_edges_give_round_faces() {
    let c = "s=cylinder(10,20)\n";
    let a = |how: &str| area(&format!("{c}b=ruled(s.edges(top),5,{how})"));
    near(a("angle=0"), PI * 125.0, 1e-9, "ring");
    near(a("angle=90"), 2.0 * PI * 50.0, 1e-9, "pipe");
    near(a("angle=30"), PI * (20.0 + 5.0 * 0.75f64.sqrt()) * 5.0, 1e-9, "funnel");
    near(a("angle=120"), PI * (20.0 - 2.5) * 5.0, 1e-9, "roof");
    near(a("angle=-90"), 2.0 * PI * 50.0, 1e-9, "down");
    near(a("angle=-150"), PI * (20.0 - 5.0 * 0.75f64.sqrt()) * 5.0, 1e-9, "down and in");
    assert_eq!(kinds(&format!("{c}b=ruled(s.edges(top),5,angle=90)")), "pipe ");
    assert_eq!(kinds(&format!("{c}b=ruled(s.edges(top),5,angle=30)")), "cone ");
    assert_eq!(kinds(&format!("{c}b=ruled(s.edges(top),5)")), "flat ");
    // lines and arcs that go over into each other
    let r = "s=rect(40,30,r=5).extrude(20)\n";
    let edge = 100.0 + 10.0 * PI;
    near(area(&format!("{r}b=ruled(s.edges(top),6,angle=90)")), edge * 6.0, 1e-9, "upright");
    near(area(&format!("{r}b=ruled(s.edges(top),6,angle=0)")), edge * 6.0 + PI * 36.0, 1e-9, "level");
    near(area(&format!("{r}b=ruled(s.edges(top),4,angle=180)")), edge * 4.0 - PI * 16.0, 1e-9, "inwards");
}

#[test]
fn an_arc_meets_a_line() {
    let h = "s=(circle(10)-rect(30,30).at(0,-15)).extrude(20)\n";
    let far = 200.0 * PI + 100.0 * 3.0f64.sqrt() + 400.0 * PI / 6.0;
    near(area(&format!("{h}b=ruled(s.edges(top),10)")), far - 50.0 * PI, 1e-7, "half a disc");
    near(area(&format!("{h}b=ruled(s.edges(top),10,angle=90)")), 10.0 * (20.0 + 10.0 * PI), 1e-9, "upright");
    // at a slant the corner is a curve
    let b = made(&format!("{h}b=ruled(s.edges(top),6,angle=40)"));
    assert_eq!(b.len(), 1);
    // inwards both ends of the line are cut
    assert!(area(&format!("{h}b=ruled(s.edges(top),3,angle=140)")) < 3.0 * (20.0 + 10.0 * PI));
}

#[test]
fn free_edges() {
    let f = "s=poly([-20,0],spline([-10,12],[5,8],[20,0]),[20,-15],[-20,-15]).extrude(20)\n";
    let s = &made(&format!("{f}b=s"))[0];
    let m = Occt.mass(s).unwrap();
    let wall = 7.0 * (m.area - 0.1 * m.volume) / 20.0;
    near(area(&format!("{f}b=ruled(s.edges(top),7,angle=90)")), wall, 1e-7, "upright");
    near(area(&format!("{f}b=ruled(s.edges(top),7,along=Z)")), wall, 1e-7, "along Z");
    for a in [0, 30, 60, 110, 150] { let b = made(&format!("{f}b=ruled(s.edges(top),3,angle={a})")); assert_eq!(b.len(), 1, "{a}"); }
    // the rim of a bore through a pipe, square to the pipe
    let p = "s=cylinder(20,60)-cylinder(8,60,center=True).rotate(X,90).at(0,0,30)\n";
    let b = made(&format!("{p}b=ruled(s.edges(not (top or bottom)),5,angle=90)"));
    assert_eq!(b.len(), 2);
}

#[test]
fn surfaces_too() {
    let t = "t=rect(40,30).outline().extrude(20)\n";
    near(area(&format!("{t}b=ruled(t.edges(top),10)")), 1400.0, 1e-9, "on");
    near(area(&format!("{t}b=ruled(t.edges(top),10,angle=90)")), 1800.0, 1e-9, "a collar");
    assert_eq!(made(&format!("{t}b=ruled(t,10)")).len(), 2, "every open edge");
    // what a mould needs: the collar closes up with the tube and a lid
    near(volume(&format!("{t}b=sew(t,ruled(t.edges(top),10),patch(t.edges(bottom)),patch(ruled(t.edges(top),10).edges(top)))")), 1200.0 * 30.0, 1e-9, "box");
}

#[test]
fn what_does_not_work_is_said() {
    let e = wrong(&format!("{BOX}b=ruled(s.edges(top),16,angle=180)"));
    assert!(e.contains("into itself") && e.contains("at most 14."), "{e}");
    let e = wrong("s=cylinder(10,20)\nb=ruled(s.edges(top),12,angle=180)");
    assert!(e.contains("at most 9.98"), "{e}");
    // circles that leave each other: outwards one grows and the other shrinks
    let moon = "s=(circle(20)-circle(8).at(15,0)).extrude(20)\n";
    let e = wrong(&format!("{moon}b=ruled(s.edges(top),4)"));
    assert!(e.contains("do not meet") && e.contains("at most 1.5"), "{e}");
    assert_eq!(made(&format!("{moon}b=ruled(s.edges(top),1.4)")).len(), 1);
    let e = wrong(&format!("{BOX}b=ruled(s.edges(top),5,along=X)"));
    assert!(e.contains("runs along the direction"), "{e}");
    let e = wrong(&format!("{BOX}b=ruled(s.edges(all),5)"));
    assert!(e.contains("more than two of the edges meet"), "{e}");
    let e = wrong(&format!("{BOX}b=ruled(s,5)"));
    assert!(e.contains("no open edge"), "{e}");
    assert!(wrong(&format!("{BOX}b=ruled(s.edges(top),0)")).contains("d"));
}

#[test]
fn at_any_size_and_place() {
    for k in [0.1, 1.0, 40.0] {
        let t = format!("s=box({},{},{})\nb=ruled(s.edges(top),{},angle=60).rotate([1,2,3],37)", 40.0 * k, 30.0 * k, 20.0 * k, 5.0 * k);
        near(area(&t), k * k * (700.0 + 4.0 * 12.5), 1e-8, "scaled");
    }
}

/// Many shapes, angles and widths: what comes out is sound, and what does not is explained.
#[test]
fn hard_cases() {
    let shapes = [
        "s=box(40,30,20)", "s=poly([0,0],[40,0],[40,10],[15,10],[15,30],[0,30]).extrude(20)", "s=poly([0,0],[40,0],[20,8]).extrude(20)",
        "s=(circle(20)-circle(8).at(15,0)).extrude(20)", "s=ellipse(20,9).extrude(20)", "s=rect(40,30,r=6).extrude(20).draft(8)",
        "s=box(40,30,20)-box(10,40,10).at(0,0,10)", "s=sphere(20).split(Z,5)[0]", "s=cylinder(20,40).split([1,0,2],8)[0]",
        "s=loft(rect(40,30),circle(10).at(0,0,20))", "s=(rect(40,12)+circle(12)).extrude(20)",
        "s=poly([-20,0],spline([-10,12],[5,8],[20,0]),[20,-15],[-20,-15]).extrude(20).draft(5)", "s=box(40,30,20).draft(6)",
    ];
    let (mut good, mut said, mut bad) = (0, 0, vec![]);
    for s in shapes { for a in [-150, -90, -45, 0, 30, 60, 90, 120, 180] { for d in [1, 4, 9] { for more in ["", ",other=True", ",along=Z"] {
        let src = format!("{s}\nb=ruled(s.edges(top),{d},angle={a}{more})");
        let r = Runner::new(Occt).run(&format!("{src}\nprint(b.area)"), &Options::default());
        if r.errors.is_empty() { good += 1; for b in made(&src) { if Occt.mass(&b).unwrap().area <= 0.0 { bad.push(src.clone()); } } continue; }
        let e = r.errors.iter().map(|d| d.to_string()).collect::<Vec<_>>().join(" | ");
        if ["into itself", "do not meet", "no edge", "selects nothing", "nothing matches"].iter().any(|x| e.contains(x)) { said += 1; if std::env::var_os("SAY").is_some() { eprintln!("SAID {} -> {e}", src.replace('\n', "; ")); } } else { bad.push(format!("{src}: {e}")); }
    } } } }
    eprintln!("{good} good, {said} explained, {} bad\n{}", bad.len(), bad.join("\n"));
    assert!(bad.is_empty());
    assert!(good > 4 * said, "{good} and {said}");
}
