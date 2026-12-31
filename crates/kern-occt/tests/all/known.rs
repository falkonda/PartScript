//! Bodies whose volume and area can be worked out by hand.
use crate::common::*;
use std::f64::consts::{PI, TAU};

const NO: f64 = f64::NAN;

#[test]
fn volumes_and_areas() {
    let s = |x: f64| x * x;
    let t3 = 3f64.to_radians().tan();
    let tray = 10.0 * (800.0 - 9.0 * (4.0 - PI));
    // A circle of radius 3 below y = 2.
    let dee = 9.0 * PI - 9.0 * (2f64 / 3.0).acos() + 2.0 * 5f64.sqrt();
    let cases: Vec<(&str, f64, f64)> = vec![
        // Basic bodies.
        ("b=box(10,20,30)", 6000.0, 2200.0),
        ("b=box([1,2,3],[4,8,5])", 36.0, 72.0),
        ("b=cylinder(5,20)", 500.0 * PI, 250.0 * PI),
        ("b=cone(10,5,20)", 3500.0 * PI / 3.0, PI * (125.0 + 15.0 * 425f64.sqrt())),
        ("b=cone(10,0,20)", 2000.0 * PI / 3.0, PI * (100.0 + 10.0 * 500f64.sqrt())),
        ("b=cone(0,10,20)", 2000.0 * PI / 3.0, PI * (100.0 + 10.0 * 500f64.sqrt())),
        ("b=sphere(10)", 4000.0 * PI / 3.0, 400.0 * PI),
        ("b=torus(10,3)", 180.0 * PI * PI, 120.0 * PI * PI),
        // Joining, cutting, common part.
        ("b=box(30,30,30)-cylinder(5,50)", 27000.0 - 750.0 * PI, 5400.0 - 50.0 * PI + 300.0 * PI),
        ("b=box(20,20,20)+sphere(10)", 8000.0 + 2000.0 * PI / 3.0, 2400.0 - 100.0 * PI + 200.0 * PI),
        ("b=box(20,20,20)&sphere(10)", 2000.0 * PI / 3.0, 300.0 * PI),
        ("b=box(20,20,20)-sphere(10)", 8000.0 - 2000.0 * PI / 3.0, 2400.0 - 100.0 * PI + 200.0 * PI),
        ("a=cylinder(5,30).at(0,0,-15)\nb=a&a.rotate(X,90)", 16.0 * 125.0 / 3.0, 400.0),
        ("a=cylinder(5,30).at(0,0,-15)\nb=a+a.rotate(X,90)", 1500.0 * PI - 2000.0 / 3.0, 700.0 * PI - 400.0),
        ("b=box(10,10,10)+box(10,10,10).at(10,0,0)", 2000.0, 1000.0),
        ("b=box(10,10,10)+box(10,10,10).at(5,5,5)", 2000.0 - 125.0, 1200.0 - 150.0),
        ("b=box(30,30,5)-cylinder(1,9).at(grid(5,5,5),z=-1)", 4500.0 - 125.0 * PI, 1800.0 + 600.0 - 50.0 * PI + 250.0 * PI),
        ("b=box(20,20,20)-box(10,10,10).at(0,0,5)", 7000.0, 2400.0 + 600.0),
        // Shapes.
        ("b=rect(40,20,r=3).extrude(5)", 5.0 * (800.0 - 9.0 * (4.0 - PI)), 2.0 * (800.0 - 9.0 * (4.0 - PI)) + 5.0 * (120.0 - 24.0 + 6.0 * PI)),
        ("b=ngon(6,across=10).extrude(5)", 5.0 * 50.0 * 3f64.sqrt(), NO),
        ("b=ngon(6,r=10).extrude(5)", 5.0 * 150.0 * 3f64.sqrt(), NO),
        ("b=slot(20,6).extrude(4,center=True)", 4.0 * (84.0 + 9.0 * PI), 2.0 * (84.0 + 9.0 * PI) + 4.0 * (28.0 + 6.0 * PI)),
        ("b=ellipse(10,5).extrude([0,2,5])", 250.0 * PI, NO),
        // Shapes joined, cut and shared before they become bodies.
        ("b=(circle(3)&rect(20,10).at(0,-3)).extrude(10)", 10.0 * dee, 2.0 * dee + 10.0 * (2.0 * 5f64.sqrt() + 6.0 * (PI - (2f64 / 3.0).acos()))),
        ("b=(rect(10,40)+rect(40,10)).extrude(5)", 3500.0, 2200.0),
        ("b=(rect(20,20)-circle(4).at(10,10)).extrude(5)", 5.0 * (400.0 - 4.0 * PI), 2.0 * (400.0 - 4.0 * PI) + 5.0 * (72.0 + 2.0 * PI)),
        ("b=(rect(20,10)+circle(5).at([[10,0],[-10,0]])).extrude(2)", 2.0 * (200.0 + 25.0 * PI), 2.0 * (200.0 + 25.0 * PI) + 2.0 * (40.0 + 10.0 * PI)),
        ("b=box(40,40,2).at(z=-2)+(rect(30,10)-circle(2).at(10,0)-rect(4,20)).extrude(2)", 3200.0 + 2.0 * (260.0 - 4.0 * PI), 3520.0 + 2.0 * (92.0 + 4.0 * PI)),
        ("b=(rect(30,20)-ellipse(8,5)).extrude(3)", 3.0 * (600.0 - 40.0 * PI), NO),
        ("b=((circle(20)-circle(10))&rect(40,50).at(20,0)).revolve()", 28000.0 * PI / 3.0, 2000.0 * PI),
        ("b=poly([0,0],[10,0],[0,10]).extrude(-3)", 150.0, 100.0 + 3.0 * (20.0 + 200f64.sqrt())),
        ("b=poly([0,0],[10,0],arc([15,5],[10,10]),[0,10]).extrude(2)", 2.0 * (100.0 + 12.5 * PI), NO),
        ("b=poly([0,0],[10,0],[10,10],[0,10],r=2).extrude(2)", 2.0 * (100.0 - 4.0 * (4.0 - PI)), NO),
        ("b=(rect(20,20)-circle(4)-circle(1).at(7,7)).extrude(3)", 3.0 * (400.0 - 17.0 * PI), NO),
        // Turning: area times the way of its centroid (Pappus).
        ("b=rect(4,4).at(10,0).revolve(180,axis=Y)", 160.0 * PI, NO),
        ("b=rect(4,4).at(10,0).revolve()", 320.0 * PI, 2.0 * PI * 10.0 * 16.0),
        ("b=poly([0,0],[10,0],[0,10]).revolve()", 1000.0 * PI / 3.0, PI * (100.0 + 10.0 * 200f64.sqrt())),
        ("b=circle(2).at(10,0).revolve(90)", 4.0 * PI * 5.0 * PI, 4.0 * PI * 5.0 * PI + 8.0 * PI),
        // Along a path: area times length.
        ("b=(circle(5)-circle(4)).sweep(path([0,0,0],[0,0,40],[50,0,40],r=10))", 9.0 * PI * (70.0 + 5.0 * PI), 18.0 * PI * (70.0 + 5.0 * PI) + 18.0 * PI),
        ("b=rect(4,3).sweep(path([0,0,0],[0,0,20]))", 240.0, 24.0 + 280.0),
        // Skins.
        ("b=loft(rect(20,20),rect(10,10).at(z=30),ruled=True)", 7000.0, 500.0 + 4.0 * 15.0 * (900f64 + 25.0).sqrt()),
        ("b=loft(circle(10),circle(5).at(z=20),ruled=True)", 3500.0 * PI / 3.0, PI * (125.0 + 15.0 * 425f64.sqrt())),
        // Rounds and slopes.
        ("b=box(20,20,20)\nb.fillet(3,Z)", 8000.0 - 180.0 * (4.0 - PI), NO),
        ("b=box(20,20,20)\nb.fillet(3)", 14f64.powi(3) + 6.0 * s(14.0) * 3.0 + 3.0 * PI * 14.0 * 9.0 + 36.0 * PI, 6.0 * s(14.0) + 12.0 * 14.0 * 1.5 * PI + 36.0 * PI),
        // One edge of a smooth run brings the others along.
        ("b=rect(40,20,r=3).extrude(10)\nb.fillet(2,near(0,-10,10))", tray - (1.0 - PI / 4.0) * 4.0 * 96.0 - 2.0 * PI * (4.0 * (1.0 - PI / 4.0) + 8.0 / 6.0), NO),
        ("b=rect(40,20,r=3).extrude(10)\nb.chamfer(1,near(0,-10,10))", tray - 48.0 - 8.0 * PI / 3.0, NO),
        ("b=rect(40,20,r=3).extrude(10)\nb.chamfer(1,near(0,-10,10),d2=2,on=top)", tray - 96.0 - 16.0 * PI / 3.0, NO),
        ("b=box(20,20,20)\nb.chamfer(2,Z)", 7840.0, NO),
        // A small triangle closes every corner; without it there would be 7568.
        ("b=box(20,20,20)\nb.chamfer(2)", 7568.0 - 8.0 * 2.0 / 3.0, NO),
        ("b=cylinder(10,20)\nb.fillet(2,top)", 2000.0 * PI - 2.0 * PI * (32.0 * (1.0 - PI / 4.0) + 8.0 / 6.0), NO),
        ("b=cylinder(10,20)\nb.chamfer(2,top)", 1800.0 * PI + 2.0 * PI / 3.0 * (100.0 + 80.0 + 64.0), NO),
        ("b=cylinder(10,20)\nb.chamfer(2,bottom)", 1800.0 * PI + 2.0 * PI / 3.0 * (100.0 + 80.0 + 64.0), NO),
        ("b=cylinder(10,20)\nb.chamfer(2)", 1600.0 * PI + 4.0 * PI / 3.0 * (100.0 + 80.0 + 64.0), 2.0 * 64.0 * PI + 320.0 * PI + 4.0 * PI * 9.0 * 8f64.sqrt()),
        ("b=(cylinder(10,20)-cylinder(5,20)).rotate(X,40)\nb.chamfer(1,inner)", 1500.0 * PI - 2.0 * PI * (11.0 / 2.0 - 1.0 / 6.0), NO),
        ("b=box(60,40,20)\nb.draft(3,left,right)", 800.0 * (60.0 - 20.0 * t3), NO),
        // All sides, with holes that get wider and rounds that get smaller upwards.
        ("b=box(60,40,20)\nb.draft(3)", 48000.0 - 40000.0 * t3 + 32000.0 / 3.0 * t3 * t3, NO),
        ("b=box(60,40,20)\nb.hole(10)\nb.draft(3)", 48000.0 - 40000.0 * t3 + 32000.0 / 3.0 * t3 * t3 - PI * (500.0 + 2000.0 * t3 + 8000.0 / 3.0 * t3 * t3), NO),
        ("b=rect(60,40,r=5).extrude(20)\nb.draft(3)", 48000.0 - 40000.0 * t3 + 32000.0 / 3.0 * t3 * t3 - (4.0 - PI) * (500.0 - 2000.0 * t3 + 8000.0 / 3.0 * t3 * t3), NO),
        ("b=cylinder(10,20)\nb.draft(3)", PI * (2000.0 - 4000.0 * t3 + 8000.0 / 3.0 * t3 * t3), NO),
        // Holes.
        ("b=box(30,30,10)\nb.hole(4)", 9000.0 - 40.0 * PI, 3000.0 - 8.0 * PI + 40.0 * PI),
        ("b=box(30,30,10)\nb.hole(4,depth=6)", 9000.0 - 24.0 * PI, 3000.0 + 24.0 * PI),
        ("b=box(30,30,10)\nb.hole(4,cbore=[6,3])", 9000.0 - 28.0 * PI - 27.0 * PI, NO),
        ("b=box(30,30,10)\nb.hole(4,csink=[8,90])", 9000.0 - 32.0 * PI - 2.0 * PI / 3.0 * 28.0, NO),
        ("b=box(60,40,20)\nb.hole(5,on=front,at=[[-15,10],[15,10]])", 48000.0 - 2.0 * 6.25 * PI * 40.0, NO),
        // Moves.
        ("b=cone(10,5,20).rotate([1,2,3],77,at=[4,5,6]).mirror([1,1,0]).at(100,0,0)", 3500.0 * PI / 3.0, PI * (125.0 + 15.0 * 425f64.sqrt())),
        ("b=cone(10,5,20).scale(3,at=[1,1,1])", 27.0 * 3500.0 * PI / 3.0, 9.0 * PI * (125.0 + 15.0 * 425f64.sqrt())),
        ("b=box(2,10,20).at(16,0,0).around(6)", 2400.0, 6.0 * 520.0),
    ];
    all(&cases, |(src, v, a)| {
        let m = mass(src);
        near(m.volume, *v, 1e-9, src);
        if a.is_finite() { near(m.area, *a, 1e-9, &format!("area of {src}")); }
    });
}

/// Positions that were rounded, as people and models write them, leave faces a hair beside each
/// other. They are joined where that is possible, and in any case the script is told.
#[test]
fn faces_that_nearly_touch() {
    let v = PI * 36.0 * PI / 2.0 * 30.0 + 2.0 * PI * 260.0 * 4.0;
    let elbow = |middle: &str| format!("f=cylinder(18,4)-cylinder(8,4)\nb=(circle(10)-circle(8)).sweep(path([0,0,0],arc([{middle}],[30,0,30])))\nb+=f.at(z=-4)\nb+=f.rotate(Y,90).at(30,0,30)");
    for (middle, off, gap) in [("30-30*cos(45),0,30*sin(45)", 1e-9, None), ("8.787,0,21.213", 1e-5, Some("0.0002")), ("8.79,0,21.21", 1e-4, Some("0.0036")), ("8.78,0,21.22", 1e-4, Some("0.0077"))] {
        let (src, r) = (elbow(middle), run(&elbow(middle)));
        assert!(r.ok() && r.bodies.iter().any(|b| b.0 == "b" && b.1.len() == 1), "{src}\n{r}");
        near(mass_of_pieces(&src).volume, v, off, &src);
        let (numbers, faces): (Vec<String>, Vec<String>) = r.warnings.iter().map(|w| w.to_string()).partition(|w| w.contains(" like a rounded result") || w.contains(" like rounded results"));
        assert_eq!((numbers.len(), faces.is_empty()), (usize::from(gap.is_some()), gap.is_none()), "{src}\n{r}");
        if let Some(d) = gap { assert!(faces.iter().all(|w| w.contains(&format!("faces miss each other by {d} mm, so the result is slightly off\n  fix: calculate"))), "{src}\n{r}"); }
    }
    // A wider gap. Only the thin wedge where the pipe runs into the flange counts once instead of twice.
    let src = elbow("8.77,0,21.23");
    let wide = run(&src);
    assert!(wide.ok() && wide.to_string().contains("faces miss each other by 0.0191 mm, so the result is slightly off\n  fix: calculate"), "{wide}");
    near(mass_of_pieces(&src).volume, v, 2e-4, &src);
    // The pipe's end leans away from the flange here.
    let bad = run(&elbow("8.8,0,21.2")).to_string();
    assert!(bad.contains("the bodies cannot be joined: faces miss each other by 0.015 mm\n  fix: calculate"), "{bad}");
    // Was joined without a word, and a quarter of it was missing.
    let lost = run(&elbow("8.85,0,21.15"));
    assert!(!lost.ok() && lost.to_string().contains("the bodies cannot be joined"), "{lost}");
    for (src, said) in [
        ("b=box(9,9,9)+box(9,9,9).at(z=9.0002)", "union: faces miss each other by 0.0002 mm, so the bodies do not touch\n  fix: calculate"),
        ("b=box(9,9,9)-cylinder(2,9)+cylinder(1.9987,20)", "union: faces miss each other by 0.0013 mm, so the bodies do not touch\n  fix: calculate"),
        // Apart on purpose.
        ("b=box(9,9,9)-cylinder(2,9)+cylinder(1.99,20)", "union: the joined bodies do not all touch: the result is 2 separate solids"),
        ("b=box(9,9,9)+box(9,9,9).at(z=9.1)", "union: the joined bodies do not all touch: the result is 2 separate solids"),
        ("b=box(9,9,9)-cylinder(2,9)+cylinder(1.9,20)", "union: the joined bodies do not all touch: the result is 2 separate solids"),
    ] {
        let r = run(src);
        assert!(r.ok() && r.warnings.len() == 1 && r.warnings[0].to_string().contains(said), "{src}\n{r}");
    }
}

fn sound(r: &kern_script::Report<kern_occt::Body>) -> bool { r.bodies.iter().all(|b| b.1.iter().all(|b| kern_script::Kernel::check(&kern_occt::Occt, b).unwrap().is_empty())) }

/// On a cone and flat, in and out. The way has no closed length, so it is summed up here.
fn grows() {
    let long = |r: f64, pitch: f64, turns: f64, grow: f64| {
        let n = 200_000;
        (0..n).map(|i| { let r = r + grow * turns * (i as f64 + 0.5) / n as f64; (2.0 * PI * r).hypot(pitch).hypot(grow) * turns / n as f64 }).sum::<f64>()
    };
    near(volume("b=circle(1).sweep(helix(10,5,4,grow=-1.5))"), PI * long(10.0, 5.0, 4.0, -1.5), 1e-6, "a spring on a cone");
    near(volume("b=(circle(1)-circle(0.6)).sweep(helix(4,0,3.3,grow=2.5))"), PI * 0.64 * long(4.0, 0.0, 3.3, 2.5), 1e-6, "a flat coil of tube");
    near(volume("b=rect(3,1).sweep(helix(20,4,2.5,grow=4))"), 3.0 * long(20.0, 4.0, 2.5, 4.0), 1e-6, "a flat band");
    near(volume("b=circle(1).sweep(helix(60,3,30,grow=-1.8))"), PI * long(60.0, 3.0, 30.0, -1.8), 1e-6, "many turns");
    let at = |s: &str| run(s).to_string();
    for (src, said) in [
        ("b=circle(1).sweep(helix(10,0,3,grow=1.9))", "neighbouring turns run into each other"),
        ("b=circle(2).sweep(helix(10,3,4,grow=1))", "neighbouring turns run into each other"),
        ("b=circle(1).sweep(helix(10,5,4,grow=-2.4))", "the shape reaches the axis of the helix"),
        ("b=circle(1).sweep(helix(10,5,4,grow=-3))", "the helix reaches its axis after 3.3333"),
        ("b=circle(1).sweep(helix(10,0,4))", "pitch"),
    ] { assert!(at(src).contains(said), "{src}\n{}", at(src)); }
}

/// A shape far from the way still starts where it was drawn, not on the turn that comes closest.
#[test]
fn beside_a_spring() {
    for (src, z) in [("b=rect(3,1).at(0,2).sweep(helix(10,4,3))", 7.996), ("b=(rect(3,1)-circle(0.2)).at(5,5).sweep(helix(10,4,3))", 10.99), ("b=circle(0.5).at(5,5).sweep(helix(10,4,3))", 10.99), ("b=rect(3,1).at(0,2).sweep(helix(10,4,3,grow=4))", 8.745)] {
        let r = run(&format!("{src}\nprint(abs(b.center[2]-{z})<0.001)"));
        assert!(r.errors.is_empty() && r.output.iter().any(|o| o.1 == "True"), "{src}\n{r}");
        assert!(sound(&r), "{src}");
    }
}

/// Along free curves in space: the surface is as wide everywhere as the outline is round, also where the bend changes its side.
#[test]
fn along_free_curves() {
    let way = "path([0,0,0],nurbs([11.004,-2.246,1.98],[33.68,-6.874,6.06],[48.873,29.992,38.833],[23.14,36.617,26.366],[10,40,20],knots=[0,0,0,0,31.6,65.2,100,100,100,100]))";
    let r = run(&format!("b=circle(d=4).sweep({way})\nprint(abs(b.area-b.volume-8*pi)<0.001)"));
    assert!(r.errors.is_empty() && r.output.iter().any(|o| o.1 == "True"), "{r}");
    assert!(sound(&r));
}

/// Out of plane a ring brings its outline back turned, which is evened out on the way round.
#[test]
fn rings_in_space() {
    let way = "path([15,0,0],[30,0,0],[30,40,0],[30,40,30],[0,20,30],[0,0,0],[15,0,0],r=8)";
    let long = volume(&format!("b=circle(1).sweep({way})")) / PI;
    near(volume(&format!("b=rect(4,2).sweep({way})")), 8.0 * long, 1e-6, "a bar");
    near(volume(&format!("b=(rect(4,2)-circle(0.5)).sweep({way})")), (8.0 - PI / 4.0) * long, 1e-6, "with a hole");
    let r = run(&format!("b=rect(4,2).at(1,1).sweep({way})"));
    assert!(r.errors.is_empty() && sound(&r), "beside the way\n{r}");
    let r = run("b=rect(4,2).sweep(path([0,0,0],[30,0,0],[30,40,0],[30,40,30],[0,20,30],[0,0,0]))").to_string();
    assert!(r.contains("round the corners of the path"), "{r}");
}

/// The path is not a line or circle, so this one is only close.
#[test]
fn a_spring() {
    let v = PI * 4.0 * (400.0 * PI * PI + 25.0).sqrt();
    near(volume("b=circle(1).sweep(helix(10,5,4))"), v, 1e-8, "spring");
    near(volume("b=circle(1).at(10,0,0).sweep(helix(10,5,4))"), v, 1e-8, "drawn where it starts");
    // stood up at the start by hand, in the plane through the axis, a shape keeps that plane: its middle runs once around for each turn
    let round = |a: f64, r: f64, n: f64| a * TAU * r * n;
    near(volume("b=circle(1).rotate(X,90).at(10,0,0).sweep(helix(10,5,4))"), round(PI, 10.0, 4.0), 1e-8, "through the axis");
    near(volume("b=circle(1).rotate(X,90).at(10,0,0).sweep(helix(10,5,0.5))"), round(PI, 10.0, 0.5), 1e-8, "half a turn");
    near(volume("b=(rect(4,2)-circle(0.5)).rotate(X,90).at(10,0,0).sweep(helix(10,5,2.3))"), round(8.0 - PI / 4.0, 10.0, 2.3), 1e-8, "a tube");
    near(volume("b=rect(4,2).at(1,0).rotate(X,90).at(10,0,0).sweep(helix(10,40,1.7))"), round(8.0, 11.0, 1.7), 1e-8, "a steep one beside the way");
    near(volume("b=circle(1).rotate(X,90).at(10,0,0).sweep(helix(10,200,1.7))"), round(PI, 10.0, 1.7), 1e-8, "a very steep one");
    grows();
    let fix = |s: &str| run(s).errors.first().and_then(|e| e.fix.clone()).unwrap_or_default();
    assert!(fix("b=circle(1).rotate(X,90).sweep(helix(10,5,4))").starts_with("draw it around the origin"));
    assert_eq!(fix("b=circle(3).sweep(helix(2,9,4))"), "use a helix radius larger than 3");
}

/// Around a block with round upright edges a round goes on by itself, so the last step has nothing
/// left to do.
#[test]
fn edges_that_are_rounded_already() {
    let all = |r: f64| (50.0 - 2.0 * r) * (40.0 - 2.0 * r) * (20.0 - 2.0 * r) + 2.0 * r * ((50.0 - 2.0 * r) * (40.0 - 2.0 * r) + (50.0 - 2.0 * r) * (20.0 - 2.0 * r) + (40.0 - 2.0 * r) * (20.0 - 2.0 * r)) + PI * r * r * (110.0 - 6.0 * r) + 4.0 * PI * r.powi(3) / 3.0;
    near(volume("b=box(50,40,20)\nb.fillet(3)"), all(3.0), 1e-9, "one step");
    let r = run("b=box(50,40,20)\nb.fillet(3,Z)\nb.fillet(3,X)\nb.fillet(3,Y)\nc=box(50,40,20)\nc.fillet(3)\nprint(abs(b.volume-c.volume)<1e-6)");
    assert!(r.errors.is_empty() && r.output.iter().any(|o| o.1 == "True"), "{r}");
    assert_eq!(r.warnings.iter().map(|w| (w.line, w.msg.as_str())).collect::<Vec<_>>(), [(4, "fillet: these edges are rounded already, because rounds go on along smooth edges")]);
    let r = run("b=box(50,40,20)\nb.fillet(3,Z)\nb.fillet(3,X)\nb.fillet(2,Y)\nb.volume");
    assert_eq!(r.errors.iter().map(|w| (w.line, w.msg.as_str())).collect::<Vec<_>>(), [(4, "fillet: there is no corner left: a round of radius 3 already runs along these edges")]);
}

#[test]
fn edges_that_are_cut_already() {
    let block = "b=box(50,40,20)\nb.fillet(3,Z)\nb.chamfer(1,X)\n";
    let r = run(&format!("{block}v=b.volume\nb.chamfer(1,Y)\nprint(b.volume==v)"));
    assert!(r.errors.is_empty() && r.output.iter().any(|o| o.1 == "True"), "{r}");
    assert_eq!(r.warnings.iter().map(|w| (w.line, w.msg.as_str())).collect::<Vec<_>>(), [(5, "chamfer: these edges are cut already, because chamfers go on along smooth edges")]);
    // A smaller one on both sides of it is another shape, and so is the next one on sharp corners.
    assert!(volume(&format!("{block}b.chamfer(0.3,Y)")) < volume(block) - 1.0);
    near(volume("b=box(50,40,20)\nb.chamfer(1,X)\nb.chamfer(1,Y)"), 40000.0 - 100.0 - 80.0 + 8.0 / 3.0, 1e-9, "sharp corners");
}

/// Moving a body by a hair so that it overlaps another one, or a cut so that it reaches out, is a habit
/// from other programs. It shows if a face ends up beside its place.
#[test]
fn a_step_that_is_not_needed() {
    let said = |src: &str| { let r = run(src); assert!(r.errors.is_empty(), "{src}\n{r}"); r.warnings.iter().map(|w| w.to_string()).collect::<Vec<_>>() };
    let step = |line: u32, what: &str| vec![format!("line {line}: {what}\n  fix: leave it out unless it is meant: bodies and cuts may end in the same plane")];
    let wheel = "b=cylinder(50,16)\nb-=(circle(42)-circle(20)).extrude(5).at(z=-0.01)\nb-=(circle(42)-circle(20)).extrude(5).at(z=11)\n";
    assert_eq!(said(&format!("{wheel}b")), step(2, "0.01 puts a face at z=4.99, not 5"));
    assert_eq!(said(&format!("{wheel}export(b,\"b.step\")")), step(2, "0.01 puts a face at z=4.99, not 5"));
    assert_eq!(said("e=0.001\nb=box(20,20,10)+cylinder(5,10).at(z=10-e)\nb"), step(1, "0.001 puts a face at z=19.999, not 20"));
    assert_eq!(said("b=box(20,20,10)\nb-=box([-11,-5,5],[-5,5,20]).at(-0.02)\nb"), step(2, "0.02 puts a face at x=-5.02, not -5"));
    for none in [
        // Nothing is shown yet, the cuts reach out on both sides, or the depth makes up for it.
        wheel, "b=cylinder(50,16)-cylinder(8,16.02).at(z=-0.01)\nb", "b=cylinder(50,16)-cylinder(8,5+0.01).at(z=-0.01)\nb",
        // Play that was asked for, a size that was given, a density.
        "b=rect(20,20).offset(0.01).extrude(5)\nb", "b=box(20,20,4.99)-cylinder(2,9).at(z=-0.01)\nb", "b=box(20,20,4.99)\nprint(b.volume*0.01)\nb",
        // A tilted body has no such faces.
        "b=box(20,20,5).at(z=0.01).rotate(X,30)\nb",
    ] { assert_eq!(said(none), [""; 0], "{none}"); }
}

/// A tool that ends a hair inside the body does not cut through.
#[test]
fn a_skin_that_a_cut_leaves() {
    let said = |src: &str| { let r = run(src); assert!(r.errors.is_empty(), "{src}\n{r}"); r.warnings.iter().map(|w| w.msg.clone()).collect::<Vec<_>>() };
    let skin = |d: &str| vec![format!("cut: a skin only {d} mm thick is left")];
    assert_eq!(said("b=cylinder(12,2.5)-cylinder(6.5,2.5).at(0,0,-0.01)"), skin("0.01"));
    assert_eq!(said("b=box(20,20,10)-box(10,10,9.98).at(z=0.01)"), [skin("0.01"), vec![]].concat());
    assert_eq!(said("b=cylinder(10,20)\nb-=cylinder(9.97,18).at(z=1)"), skin("0.03"));
    assert_eq!(said("b=cylinder(10,20)-(sphere(5)+cylinder(5,19.96)).at(z=0.02)"), skin("0.02"));
    assert_eq!(said("b=box(20,20,10)\nb.hole(5,depth=9.98)"), ["hole: a skin only 0.02 mm thick is left"]);
    assert_eq!(said("b=(rect(20,10)-rect(8,8).at(0,0.99)).extrude(5)"), [""; 0]);
    // It is said once, where the cut is, not after every later step.
    let r = run("b=cylinder(12,2.5)-box(3,3,9).at(9)\nb-=[cylinder(0.5,9).at(0,9),cylinder(0.5,9).at(0,-9)]\nb-=cylinder(6.5,2.5).at(0,0,-0.01)\nb-=box(3,3,9).at(-9)\nb.hole(1,at=[8,8])\nb.fillet(0.2,Z,convex,r=[3,99])");
    assert_eq!(r.warnings.iter().map(|w| w.to_string()).collect::<Vec<_>>(), ["line 3: cut: a skin only 0.01 mm thick is left\n  fix: let the tool reach out of the body, for example by 1 mm"], "{r}");
    for none in [
        // Through and through, or deep enough inside.
        "b=cylinder(12,2.5)-cylinder(6.5,2.52).at(0,0,-0.01)", "b=box(20,20,10)-box(10,10,10)", "b=box(20,20,10)-box(10,10,9.9)", "b=cylinder(10,20)-cylinder(9.9,20)",
        // A shallow recess, a narrow slit, a foil with a hole, a tiny part.
        "b=box(20,20,10)-box(10,10,1).at(z=9.98)", "b=box(20,20,10)-rect([4.98,0],[5,9]).revolve().at(z=5)", "b=box(20,20,0.02)\nb.hole(5)", "b=box(0.2,0.2,0.1)-box(0.1,0.1,0.08)",
        "b=box(20,20,10)\nb-=[cylinder(1,20).at(p) for p in grid(5,5,3)]",
    ] { assert_eq!(said(none), [""; 0], "{none}"); }
}

/// The top of a wheel is two rings, but both have the same middle.
#[test]
fn a_hole_in_the_middle_of_several_faces() {
    let wheel = "b=cylinder(50,16)\nb-=(circle(42)-circle(20)).extrude(5).at(z=11)\n";
    let v = PI * (2500.0 * 16.0 - (42.0 * 42.0 - 400.0) * 5.0);
    near(volume(&format!("{wheel}b.hole(15)")), v - PI * 7.5 * 7.5 * 16.0, 1e-9, "wheel");
    near(volume(&format!("{wheel}b+=cylinder(5,4).on(b,top)")), v + PI * 25.0 * 4.0, 1e-9, "on the wheel");
    let r = run("b=box(50,20,5)+box(10,20,9).at(-20)+box(10,20,9).at(20)\nb.hole(3)\nb.volume");
    assert!(r.errors.iter().any(|e| e.msg.contains("is ambiguous: it matches 2 faces")), "{r}");
}

/// Holes given by their position start where a drill from that side meets the body.
#[test]
fn holes_from_a_side() {
    let flange = PI * (3600.0 * 12.0 + 900.0 * 28.0);
    // What a drill of radius `r` takes out of a shaft of radius `s` across.
    let across = |r: f64, s: f64| { let n = 4000; (0..n).map(|i| { let t = PI * ((i as f64 + 0.5) / n as f64 - 0.5); 4.0 * r * t.cos() * (s * s - (r * t.sin()).powi(2)).sqrt() * r * t.cos() * PI / n as f64 }).sum::<f64>() };
    let cases = [
        ("b=cylinder(60,12)+cylinder(30,40)\nb.hole(9,at=ring(8,47.5))", flange - 8.0 * PI * 20.25 * 12.0),
        ("b=cylinder(60,12)+cylinder(30,40)\nb.hole(5,at=ring(4,45),cbore=[10,3])", flange - 4.0 * PI * (6.25 * 9.0 + 25.0 * 3.0)),
        ("b=cylinder(60,12)+cylinder(30,40)\nb.hole(5,at=[[0,0],[45,0]],depth=6)", flange - 2.0 * PI * 6.25 * 6.0),
        ("b=cylinder(60,12)+cylinder(30,40)\nb.hole(5,at=[45,0],depth=6,on=bottom)", flange - PI * 6.25 * 6.0),
        ("b=(cylinder(60,12)+cylinder(30,40)).rotate(X,180)\nb.hole(5,at=[45,0],depth=6,on=bottom)", flange - PI * 6.25 * 6.0),
        ("b=box(40,40,20)-box(20,20,12).at(0,0,8)\nb.hole(4,at=[0,0],depth=3)", 32000.0 - 4800.0 - 12.0 * PI),
        ("b=box(40,40,20)-box(20,20,12).at(0,0,8)\nb.hole(4,at=[5,5,20])", 32000.0 - 4800.0 - 32.0 * PI),
        ("b=box(40,40,20)\nb.hole(6)\nb.hole(12,at=[0,0],depth=5)", 32000.0 - 9.0 * PI * 20.0 - 27.0 * PI * 5.0),
        ("b=cylinder(10,50)\nb.hole(6,at=[0,25],on=front)", 5000.0 * PI - across(3.0, 10.0)),
        ("b=cylinder(10,50)\nb.hole(6,at=[[0,15],[0,35]],on=right)", 5000.0 * PI - 2.0 * across(3.0, 10.0)),
        ("b=box(30,30,30)-box(26,26,28).at(z=2)\nb.hole(5,at=[0,15],on=left)", 27000.0 - 676.0 * 28.0 - 2.0 * 6.25 * PI * 2.0),
        ("b=box(30,30,30)-box(26,26,28).at(z=2)\nb.hole(5,at=[0,15],on=left,depth=2)", 27000.0 - 676.0 * 28.0 - 6.25 * PI * 2.0),
    ];
    all(&cases, |(src, v)| near(volume(src), *v, 1e-9, src));
    let bad = [
        ("b=box(20,20,5)-box([0,0,-1],[11,11,9])\nb.hole(2,at=[5,5])", "the hole cuts nothing"),
        ("b=box(20,20,5)\nb.hole(2,at=[30,0])", "misses the body"),
    ];
    for (src, why) in bad { assert!(run(src).to_string().contains(why), "{src}\n{}", run(src)); }
}

/// The two sides of a plane: together they are the whole part again. Script, volume below, solids below and above.
#[test]
fn halves() {
    let cases = [
        ("p=(box(40,20,10)-cylinder(3,30)).split(X,5)", 25.0 * 200.0 - 90.0 * PI, 1, 1),
        ("p=sphere(10).split(Z,0)", 2000.0 / 3.0 * PI, 1, 1),
        ("p=sphere(10).split([1,1,1])", 2000.0 / 3.0 * PI, 1, 1),
        ("p=(cylinder(10,20)-cylinder(8,20)).split(X)", 360.0 * PI, 1, 1),
        // the plane lies in a face of the step
        ("p=(box(20,20,5)+box(10,10,10)).split(Z,5)", 2000.0, 1, 1),
        ("p=(box(60,20,5)+box(10,20,10).at([[-20,0],[20,0]])).split(Z,7)", 60.0 * 100.0 + 2.0 * 400.0, 1, 2),
        // the plane goes between two solids
        ("p=(box(5,5,5)+box(5,5,5).at(20,0)).split(X,10)", 125.0, 1, 1),
    ];
    all(&cases, |(src, below, low, high)| {
        let piece = |i: usize| format!("{src}\nb=p[{i}]");
        let (a, c) = (mass_of_pieces(&piece(0)).volume, mass_of_pieces(&piece(1)).volume);
        near(a, *below, 1e-9, src);
        near(a + c, mass_of_pieces(&format!("b={}", &src[2..src.find(".split").unwrap()])).volume, 1e-9, src);
        assert_eq!((bodies(&piece(0), "b").len(), bodies(&piece(1), "b").len()), (*low, *high), "{src}");
    });
}

/// Script, number of sheets, faces in all, area.
#[test]
fn sections() {
    let cases = [
        ("b=(box(20,20,5)+box(10,10,10)).section(Z,2)", 1, 1, 400.0),
        ("b=(box(20,20,5)+box(10,10,10)).section(Z,5)", 1, 1, 400.0),
        ("b=(box(20,20,5)+box(10,10,10)).section(Z,10)", 1, 1, 100.0),
        ("b=(box(20,20,5)-box(10,10,5)).section(Z,5)", 1, 1, 300.0),
        ("b=(box(20,20,10)-box(10,10,5).at(0,0,5)).section(Z,5)", 1, 1, 400.0),
        ("b=(box(60,20,5)+box(10,20,10).at([[-20,0],[20,0]])).section(Z,7)", 2, 2, 400.0),
        ("b=(box(60,20,5)+box(10,20,10).at([[-20,0],[20,0]])).section(X,20)", 1, 1, 200.0),
        ("b=sphere(10).section(X,6)", 1, 1, 64.0 * PI),
        ("b=(circle(5)-circle(4)).sweep(path([0,0,0],[0,0,40],[50,0,40],r=10)).section(Y,0)", 2, 2, 2.0 * (70.0 + 5.0 * PI)),
    ];
    all(&cases, |(src, sheets, faces, area)| {
        let b = bodies(src, "b");
        let n: usize = b.iter().map(|b| b.parts.faces.len()).sum();
        assert_eq!((b.len(), n), (*sheets, *faces), "{src}");
        near(mass_of_pieces(src).area, *area, 1e-9, src);
    });
}

#[test]
fn centroids() {
    let cases = [
        ("b=cone(10,0,20)", [0.0, 0.0, 5.0]),
        ("b=box(10,20,30).at(1,2,3)", [1.0, 2.0, 18.0]),
        ("b=box(20,20,20)&sphere(10)", [0.0, 0.0, 3.75]),
        ("b=poly([0,0],[10,0],[0,10]).extrude(6)", [10.0 / 3.0, 10.0 / 3.0, 3.0]),
        ("b=box(10,10,10)-box(10,10,10).at(5,0,5)", [(0.0 * 1000.0 - 2.5 * 250.0) / 750.0, 0.0, (5.0 * 1000.0 - 7.5 * 250.0) / 750.0]),
        ("b=rect(2,2).at(10,0).revolve(180,axis=Y)", [0.0, 0.0, f64::NAN]),
        // A shape is drawn around the start of its path, unless it lies there already.
        ("b=circle(1).at(3).sweep(path([0,0,0],[0,0,20]))", [3.0, 0.0, 10.0]),
        ("b=circle(9).at(5).sweep(path([4,0,0],[4,0,20]))", [9.0, 0.0, 10.0]),
        ("b=circle(1).at(20,5).sweep(path([20,5,0],[20,5,20]))", [20.0, 5.0, 10.0]),
        ("b=rect(4,2).at(20,5).sweep(path([20,5,0],[50,5,0]))", [35.0, 5.0, 0.0]),
    ];
    all(&cases, |(src, c)| {
        let m = mass(src).center;
        for (g, w) in [m.x, m.y, m.z].iter().zip(c) { if w.is_finite() { assert!((g - w).abs() < 1e-8, "{src}\ngot {m:?}, want {c:?}"); } }
    });
}

#[test]
fn volume_of_the_union_and_of_the_common_part_add_up() {
    let bodies = ["box(20,20,20)", "cylinder(8,30).at(3,2,-5)", "sphere(11).at(5,-3,9)", "cone(12,4,25).rotate(X,20)", "torus(9,4).at(1,2,6)", "ngon(5,r=12).extrude([2,3,18])", "box(15,30,9).rotate([1,1,1],33).at(0,0,8)"];
    let pairs: Vec<(&str, &str)> = (0..bodies.len()).flat_map(|i| (i + 1..bodies.len()).map(move |j| (i, j))).map(|(i, j)| (bodies[i], bodies[j])).collect();
    all(&pairs, |(p, q)| {
        let v = |e: &str| mass_of_pieces(&format!("p={p}\nq={q}\nb={e}")).volume;
        let (a, b, both, either, rest) = (v("p"), v("q"), v("p&q"), v("p+q"), v("p-q"));
        near(either + both, a + b, 1e-7, &format!("{p} + {q}"));
        near(rest + both, a, 1e-7, &format!("{p} - {q}"));
    });
}

/// The measuring here is not the port's own; both must agree.
#[test]
fn agrees_with_the_port_on_size() {
    let cases = [
        "b=box(60,40,10)+cylinder(8,15).at(-15,0,10)-box(20,20,5).at(15,0,5)\nb.fillet(2,circle,concave)",
        "b=loft(rect(20,20),circle(8).at(0,0,30))",
        "b=(circle(5)-circle(4)).sweep(path([0,0,0],[0,0,40],[50,0,40],r=10))",
        "b=torus(10,3)-box(30,30,30)",
        "b=sphere(10)-cylinder(3,30).at(0,0,-15)",
    ];
    all(&cases, |src| {
        let b = &bodies(src, "b")[0];
        let (p, _) = occt_gprop::brep_gprop::volume_properties_eps(&b.shape, 1e-10, false, false).unwrap();
        near(mass(src).volume, p.mass(), 1e-8, src);
    });
}

/// A round from `p` to `q` on a square edge takes away what the mean of the squares gives.
#[test]
fn rounds_that_change_their_radius() {
    let cut = |p: f64, q: f64, len: f64| (1.0 - PI / 4.0) * len * (p * p + p * q + q * q) / 3.0;
    near(volume("b=box(20,10,10)\nb.fillet(1,Z,to=3)"), 2000.0 - 4.0 * cut(1.0, 3.0, 10.0), 1e-6, "upright");
    near(volume("b=box(20,10,10)\nb.fillet(3,top and front,to=1)"), 2000.0 - cut(1.0, 3.0, 20.0), 1e-6, "level");
    near(volume("b=box(20,10,10)+box(6,10,8).at(0,0,10)\nb.fillet(1,concave,to=3)"), 2480.0 + 2.0 * cut(1.0, 3.0, 10.0), 1e-6, "inside corners");
    // The first radius is at the lower, the left or the front end, whatever way the kernel's edge runs.
    for (sel, axis) in [("Z and left and front", 2), ("Z and right and back", 2), ("top and front", 0), ("bottom and back", 0), ("top and left", 1), ("bottom and right", 1)] {
        let at = |r: &str| { let r = run(&format!("b=box(20,10,10)\nb.fillet({r})\nprint(b.center[{axis}])").replace("SEL", sel)); assert!(r.ok(), "{sel}: {r}"); r.output[0].1.parse::<f64>().unwrap() };
        assert!(at("1,SEL,to=3") < at("3,SEL,to=1"), "{sel}");
    }
    for (src, says) in [("b=cylinder(5,10)\nb.fillet(1,top,to=2)", "comes back to its start"), ("b=box(20,10,10)\nb.fillet(2,Z)\nb.fillet(.5,top,to=1)", "comes back to its start"), ("b=box(20,10,10)\nb.fillet(1,Z,to=8)", "a radius of 8 does not fit these 4 edges")] {
        assert!(run(src).to_string().contains(says), "{}", run(src));
    }
    // The same sizes at both ends are a plain round.
    assert_eq!(run("b=box(20,10,10)\nb.fillet(1,Z,to=1)\nb").to_string(), run("b=box(20,10,10)\nb.fillet(1,Z)\nb").to_string());
}

/// What the piece where three smooth rounds of size 1 meet at a square corner takes of the cube there.
const CORNER: f64 = 44.0 / 175.0;

/// A smooth round of size 1 on a square edge takes 1/10 of its length away, with the centroid 10/63 from
/// either face.
#[test]
fn smooth_rounds() {
    let around = |straight: f64, r: f64, d: f64| 0.1 * d * d * (straight + 2.0 * PI * (r - d * 10.0 / 63.0));
    near(volume("b=box(20,10,10)\nb.fillet(1,Z,smooth=True)"), 1996.0, 1e-9, "upright");
    // On and on around a block with round upright edges, whichever of the edges is meant.
    let block = 2000.0 - 9.0 * (4.0 - PI) * 10.0;
    for sel in ["top", "top and front", "top and left"] { near(volume(&format!("b=box(20,10,10)\nb.fillet(3,Z)\nb.fillet(1,{sel},smooth=True)")), block - around(36.0, 3.0, 1.0), 1e-9, sel); }
    near(volume("b=box(20,10,10)\nb.fillet(3,Z)\nb=b.mirror(X)\nb.fillet(1,top,smooth=True)"), block - around(36.0, 3.0, 1.0), 1e-9, "mirrored");
    // Inside a pocket it adds, and around a boss too.
    near(volume("b=box(40,40,10)-rect(20,20).fillet(4).extrude(8).at(0,0,2)\nb.fillet(2,concave and curve or concave and line and not Z,smooth=True)"), 16000.0 - (400.0 - 16.0 * (4.0 - PI)) * 8.0 + around(48.0, 4.0, 2.0), 1e-8, "pocket floor");
    near(volume("b=box(40,40,5)+cylinder(8,20)\nb.fillet(2,concave,smooth=True)"), 8000.0 + PI * 64.0 * 15.0 + 0.4 * 2.0 * PI * (8.0 + 20.0 / 63.0), 1e-8, "boss");
    // It is a round like any other for what comes after.
    let r = run("b=box(70,140,8)\nb.fillet(10,Z)\nb.fillet(2.5,top,smooth=True)\nprint(b.edges(top,convex).count)\nb.shell(1.2,bottom)");
    assert!(r.ok() && r.warnings.is_empty() && r.output[0].1 == "0", "{r}");
    // Three of them end on one smooth piece at a corner, which no other round has to know about.
    let taken = |n: f64, a: f64, b: f64, c: f64, d: f64| 0.1 * d * d * 4.0 * (a + b + c - 6.0 * d) + n * CORNER * d * d * d;
    for d in [0.5, 1.0, 2.0, 4.0] { near(volume(&format!("b=box(20,10,10)\nb.fillet({d},smooth=True)")), 2000.0 - taken(8.0, 20.0, 10.0, 10.0, d), 1e-8, "all around"); }
    let r = run("b=box(20,10,10)\nb.fillet(1,smooth=True)\nprint(b.faces.count)\nb.shell(0.8,front)");
    assert!(r.warnings.is_empty() && r.output[0].1 == "26", "{r}");
    // At other angles too, on and on around the axis; what the corners take does not depend on the height.
    for n in [3, 5, 6, 7] {
        let at = |h: f64| volume(&format!("b=ngon({n},10).extrude({h})\nb.fillet(1,smooth=True)"));
        let (one, two) = (at(8.0), at(9.0));
        let (area, turn) = (0.5 * n as f64 * 100.0 * (2.0 * PI / n as f64).sin(), 2.0 * PI / n as f64);
        near(two - one, area - n as f64 * 0.1 * turn.sin(), 1e-7, "a slice of a prism");
        for a in [0, 7, 30] { let r = run(&format!("b=ngon({n},10).extrude(8).rotate(Z,{a})\nb.fillet(1,Z or top,smooth=True)\nprint(b.faces.count)")); assert!(r.ok() && r.warnings.is_empty() && r.output[0].1 == format!("{}", 2 + 4 * n), "{r}"); }
    }
    // Where outside and inside edges meet there are lines, and it says so.
    let r = run("b=box(20,20,5)+box(10,10,10)\nb.fillet(1,smooth=True)");
    assert!(r.ok() && r.warnings.len() == 1 && r.warnings[0].to_string().contains("at 4 corners smooth rounds meet in fine lines"), "{r}");
    let r = run("b=box(20,10,10)\nb.fillet(5.5,Z,smooth=True)");
    assert_eq!(r.errors[0].to_string().lines().skip(1).collect::<Vec<_>>(), ["  fix: use r of at most 4.9"], "{r}");
    near(volume("b=box(20,10,10)\nb.fillet(5,Z,smooth=True)"), 1900.0, 1e-9, "as large as fits");
    assert!(run("b=rect(9,9).fillet(1,smooth=True).extrude(2)").to_string().contains("corners of a 2D shape cannot be smooth ones"));
}

/// Smooth rounds go on around free-form walls: the ones that smooth upright edges leave, and an ellipse.
#[test]
fn smooth_rounds_along_smooth_walls() {
    let length = |at: &dyn Fn(f64) -> (f64, f64)| (0..20000).map(|i| { let (p, q) = (at(i as f64 / 2e4), at((i + 1) as f64 / 2e4)); (p.0 - q.0).hypot(p.1 - q.1) }).sum::<f64>();
    // A quarter of such an outline's corner for an edge of size 1.
    let corner = length(&|t| { let s = 1.0 - t; (s.powi(4) + 2.0 * t * s.powi(3), t.powi(4) + 2.0 * s * t.powi(3)) });
    let outline = |a: f64, b: f64, d: f64| 2.0 * (a + b) - 8.0 * d + 4.0 * d * corner;
    // By Pappus, inside the outline or outside.
    let blend = |len: f64, way: f64, d: f64| 0.1 * d * d * (len + way * 2.0 * PI * d * 10.0 / 63.0);
    let case = (60.0 * 40.0 - 0.4 * 25.0) * 12.0;
    for (sel, n) in [("top", 1.0), ("bottom", 1.0), ("top and front", 1.0), ("top or bottom", 2.0)] {
        near(volume(&format!("b=box(60,40,12)\nb.fillet(5,Z,smooth=True)\nb.fillet(2,{sel},smooth=True)")), case - n * blend(outline(60.0, 40.0, 5.0), -1.0, 2.0), 1e-7, sel);
    }
    let tool = "t=box(40,30,9).at(0,0,4)\nt.fillet(5,Z,smooth=True)\n";
    let (area, len) = (1200.0 - 10.0, outline(40.0, 30.0, 5.0));
    near(volume(&format!("{tool}b=box(60,50,12)-t\nb.fillet(2,concave and not Z,smooth=True)")), 36000.0 - area * 8.0 + blend(len, -1.0, 2.0), 1e-7, "pocket floor");
    near(volume(&format!("{tool}b=box(60,50,5)+t\nb.fillet(2,concave and not Z,smooth=True)")), 15000.0 + area * 8.0 + blend(len, 1.0, 2.0), 1e-7, "boss");
    let len = length(&|t| (15.0 * (2.0 * PI * t).cos(), 8.0 * (2.0 * PI * t).sin()));
    near(volume("b=ellipse(15,8).extrude(10)\nb.fillet(2,top,smooth=True)"), PI * 1200.0 - blend(len, -1.0, 2.0), 1e-7, "ellipse");
    // It goes on to a hollow case, and says how much fits where the outline bends too tightly.
    let r = run("b=box(60,40,12)\nb.fillet(8,Z,smooth=True)\nb.fillet(2,bottom,smooth=True)\nb.shell(0.8,top)");
    assert!(r.ok() && r.warnings.is_empty(), "{r}");
    let r = run("b=box(60,40,12)\nb.fillet(5,Z,smooth=True)\nb.fillet(4,top,smooth=True)");
    assert!(r.errors[0].to_string().contains("fix: use r of at most 2."), "{r}");
}
