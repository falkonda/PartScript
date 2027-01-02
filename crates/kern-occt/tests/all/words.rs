//! The words for walls of several thicknesses, drafts from a line, and rounds from face to face.
use crate::common::*;
use std::f64::consts::PI;

#[test]
fn scripts_say_it_too() {
    let k = 3f64.to_radians().tan();
    let j = 5f64.to_radians().tan();
    let tub = |a: f64, b: f64, h: f64| h * (a * b + 4.0 * 0.0); // straight prism, for the boxes below
    let frustum = |w: f64, d: f64, k: f64, h: f64| h * w * d - (w + d) * k * h * h + 4.0 / 3.0 * k * k * h * h * h;
    for (src, want) in [
        ("b=box(40,30,20)\nb.shell(2,top)", 24000.0 - 36.0 * 26.0 * 18.0),
        ("b=box(40,30,20)\nb.shell(2,top,out=2)", 44.0 * 34.0 * 22.0 - 24000.0),
        ("b=box(40,30,20)\nb.shell(2,top,out=1)", 42.0 * 32.0 * 21.0 - 38.0 * 28.0 * 19.0),
        ("b=box(40,30,20)\nb.shell(2,top,walls=[[4,bottom],[1,left]])", 24000.0 - 37.0 * 26.0 * 16.0),
        ("b=box(40,30,20)\nb.shell(2,top,walls=[4,bottom])", 24000.0 - 36.0 * 26.0 * 16.0),
        ("b=box(60,40,20)\nb.draft(3,part=8)", frustum(60.0, 40.0, k, 12.0) + frustum(60.0, 40.0, k, 8.0)),
        ("b=box(60,40,20)\nb.draft(3,part=8,below=5)", frustum(60.0, 40.0, k, 12.0) + frustum(60.0, 40.0, j, 8.0)),
        ("b=box(60,40,20)\nb.draft(3,part=8,below=0)", frustum(60.0, 40.0, k, 12.0) + tub(60.0, 40.0, 8.0)),
        ("b=box(60,40,20)\nb.draft(3,part=rect(1,1).at(z=8))", frustum(60.0, 40.0, k, 12.0) + frustum(60.0, 40.0, k, 8.0)),
        ("b=box(60,40,20)\nb.draft(3,part=path([-50,-50,8],[50,-50,8]).extrude([0,100,0]))", frustum(60.0, 40.0, k, 12.0) + frustum(60.0, 40.0, k, 8.0)),
        ("b=box(60,6,20)\nb.full_round(top)", 60.0 * (6.0 * 17.0 + 4.5 * PI)),
        ("b=box(6,6,20)\nb.full_round(top,between=[front,back])", 6.0 * (6.0 * 17.0 + 4.5 * PI)),
        // two ribs in one step
        ("b=box(60,40,5)+box(60,6,20).at(y=10)+box(60,6,20).at(y=-10)\nb.full_round(top and z=20)", 60.0 * 40.0 * 5.0 + 2.0 * 60.0 * (6.0 * 12.0 + 4.5 * PI)),
        ("b=box(40,20,20)-box(40,6,6).at(y=7,z=14)\nb.face_fillet(12,b.faces(top,z=20),b.faces(back,y=10))", 40.0 * (400.0 - 144.0 * (1.0 - PI / 4.0))),
    ] { near(mass(src).volume, want, 1e-9, src); }
}
