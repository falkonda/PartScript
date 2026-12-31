//! Moments of inertia against the formulas of textbooks, wherever a body stands and however it is turned.
use crate::common::*;
use kern_occt::Occt;
use kern_script::Kernel;
use std::f64::consts::PI;

/// Around the axes through the centre, and the three products of two coordinates.
fn told(src: &str) -> ([f64; 3], [f64; 3], f64) {
    let b = bodies(src, "b").remove(0);
    let q = Occt.squares(&b).unwrap();
    ([q[1] + q[2], q[2] + q[0], q[0] + q[1]], [q[3], q[4], q[5]], Occt.mass(&b).unwrap().volume)
}
#[track_caller]
fn same(src: &str, want: [f64; 3], rel: f64) {
    let (i, p, _) = told(src);
    let most = want[0].max(want[1]).max(want[2]);
    for k in 0..3 { near(i[k], want[k], rel, src); assert!(p[k].abs() < rel * most, "{src}: {p:?}"); }
}

#[test]
fn usual_bodies() {
    let v = 20.0 * 30.0 * 5.0;
    same("b=box(20,30,5)", [v * (900.0 + 25.0) / 12.0, v * (400.0 + 25.0) / 12.0, v * 1300.0 / 12.0], 1e-12);
    same("b=box(20,30,5).move(1000,-700,300)", [v * (900.0 + 25.0) / 12.0, v * (400.0 + 25.0) / 12.0, v * 1300.0 / 12.0], 1e-8);
    let (r, h) = (7.0f64, 40.0f64);
    let v = PI * r * r * h;
    same("b=cylinder(7,40)", [v * (3.0 * r * r + h * h) / 12.0, v * (3.0 * r * r + h * h) / 12.0, v * r * r / 2.0], 1e-10);
    let s = 8.0 / 15.0 * PI * 9f64.powi(5);
    same("b=sphere(9)", [s; 3], 1e-9);
    let (a, c) = (20.0f64, 4.0f64);
    let v = 2.0 * PI * PI * a * c * c;
    let (up, side) = (v * (a * a + 0.75 * c * c), v * (a * a / 2.0 + 0.625 * c * c));
    same("b=torus(20,4)", [side, side, up], 1e-9);
    let v = PI * 100.0 * 30.0 / 3.0;
    same("b=cone(10,0,30)", [v * 3.0 / 80.0 * (400.0 + 900.0), v * 3.0 / 80.0 * (400.0 + 900.0), v * 30.0], 1e-9);
    // a tube, and a plate with four holes, each around its own axis and carried to the middle
    let (v, w) = (PI * 100.0 * 20.0, PI * 64.0 * 20.0);
    same("b=cylinder(10,20)-cylinder(8,20)", [v * 700.0 / 12.0 - w * (192.0 + 400.0) / 12.0, v * 700.0 / 12.0 - w * (192.0 + 400.0) / 12.0, v * 50.0 - w * 32.0], 1e-9);
}

#[test]
fn turned_and_free_forms() {
    // turned, the sum of the three stays, and so does the one around the axis it is turned about
    let (i, _, _) = told("b=box(20,30,5)");
    let (j, p, _) = told("b=box(20,30,5).rotate(X,30)");
    near(j.iter().sum::<f64>(), i.iter().sum::<f64>(), 1e-11, "turned");
    near(j[0], i[0], 1e-11, "turned");
    near(p[0].abs(), (i[2] - i[1]).abs() * 0.5 * 60f64.to_radians().sin(), 1e-10, "turned");
    // as splines: an ellipsoid out of a ball
    let v = 4.0 / 3.0 * PI * 10.0 * 20.0 * 30.0;
    same("b=sphere(10).scale([1,2,3])", [v / 5.0 * 1300.0, v / 5.0 * 1000.0, v / 5.0 * 500.0], 1e-7);
}

#[test]
fn sections() {
    // an I beam, 60 high and 40 wide, with 5 mm everywhere
    let b = bodies("a=box(40,100,60)-box(17.5,100,50).move(-11.25,0,5)-box(17.5,100,50).move(11.25,0,5)\nb=a.section(Y,0)", "b").remove(0);
    let (q, m) = (Occt.squares(&b).unwrap(), Occt.mass(&b).unwrap());
    near(m.area, 40.0 * 60.0 - 35.0 * 50.0, 1e-12, "area");
    near(q[2], (40.0 * 60f64.powi(3) - 35.0 * 50f64.powi(3)) / 12.0, 1e-10, "about the level axis");
    near(q[0], (2.0 * 5.0 * 40f64.powi(3) + 50.0 * 125.0) / 12.0, 1e-10, "about the upright one");
    let b = bodies("b=cylinder(9,30).section(Z,15)", "b").remove(0);
    let q = Occt.squares(&b).unwrap();
    near(q[0], PI * 9f64.powi(4) / 4.0, 1e-10, "a disc");
}

#[test]
fn in_a_script() {
    // two pieces that do not touch are allowed, with a warning
    let r = run("b=box(10,10,10)+box(10,10,10).move(100,0,0)\nassert abs(b.inertia[2]-2*(1000*200/12+1000*50*50))<1e-3,\"apart\"\nassert abs(box(10,10,10).inertia[0]-1000*200/12)<1e-6,\"one\"");
    assert!(r.ok(), "{r}");
}
