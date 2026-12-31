//! Rounds and chamfers on bodies with holes, pockets and blocks that they have nothing to do with, or that they run into.
use crate::common::*;
use std::f64::consts::PI;

fn grown(base: &str, step: &str) -> f64 { volume(&format!("{base}\n{step}")) - volume(base) }
/// A box with all edges rounded.
fn round_box(a: f64, b: f64, c: f64, r: f64) -> f64 {
    let (x, y, z) = (a - 2.0 * r, b - 2.0 * r, c - 2.0 * r);
    x * y * z + 2.0 * r * (x * y + y * z + z * x) + PI * r * r * (x + y + z) + 4.0 / 3.0 * PI * r.powi(3)
}
/// What a round of radius `r` takes away at the rim of a hole of radius `h`.
fn rim(h: f64, r: f64) -> f64 { 2.0 * PI * (r * r * (h + 0.5 * r) - PI / 4.0 * r * r * (h + r - 4.0 * r / (3.0 * PI))) }

#[test]
fn all_edges_of_a_box_with_holes() {
    let b = "b=box(50,50,10)\nb.hole(5)";
    let want = round_box(50.0, 50.0, 10.0, 1.0) - PI * 6.25 * 10.0;
    near(volume(&format!("{b}\nb.fillet(1,not circle)")), want, 1e-7, "the box alone");
    near(volume(&format!("{b}\nb.fillet(1)")), want - 2.0 * rim(2.5, 1.0), 1e-7, "with the rims");
    let b = "b=box(50,50,10)\nb.hole(2,at=grid(5,5,9))";
    near(volume(&format!("{b}\nb.fillet(0.3)")), round_box(50.0, 50.0, 10.0, 0.3) - 25.0 * (PI * 10.0 + 2.0 * rim(1.0, 0.3)), 1e-7, "25 holes");
}

#[test]
fn a_hole_that_the_round_runs_into() {
    // The hole ends 0.7 before the side, the round begins 1 before it.
    let b = "b=box(50,50,10)\nb.hole(5,at=[21.8,0])\nb.fillet(1,not circle)";
    let cut = volume("b=box(50,50,10)\nb.fillet(1)\nb.hole(5,at=[21.8,0])");
    near(volume(b), cut, 1e-9, "rounded before the hole");
}

#[test]
fn blocks_that_stand_on_blocks() {
    let (one, two) = ("b=box([0,0,0],[50,50,10])+box([10,10,0],[40,40,20])", "b=box([0,0,0],[50,50,10])+box([10,10,0],[40,40,20])+box([20,20,0],[30,30,30])");
    // the third one changes nothing about the rounds of the first two
    let top = grown("b=box([0,0,0],[40,40,10])+box([10,10,0],[20,20,20])", "b.fillet(1)") - grown("b=box(40,40,10)", "b.fillet(1)");
    near(grown(two, "b.fillet(1)"), grown(one, "b.fillet(1)") + top, 1e-6, "three blocks");
    // the edges of the block alone: its corners end on the floor
    let side = 4.0 * (1.0 - PI / 4.0);
    let block = round_box(30.0, 30.0, 40.0, 1.0) / 2.0 - 30.0 * 30.0 * 20.0;
    near(grown(one, "b.fillet(1,convex)"), grown("b=box(50,50,10)", "b.fillet(1)") + block + side * 10.0, 1e-6, "outside edges only");
}

#[test]
fn a_pocket_with_a_hole_in_its_floor() {
    let b = "b=box([0,0,0],[50,50,20])-box([10,10,8],[40,40,20])\nb.hole(5,at=[25,25])";
    // the block that fills the pocket, rounded below and at its sides
    let fill = 30.0 * 30.0 * 12.0 - (round_box(30.0, 30.0, 24.0, 2.0) / 2.0);
    near(grown(b, "b.fillet(2,concave)"), fill, 1e-6, "inside edges");
}

#[test]
fn rounds_that_would_run_into_each_other() {
    // One after the other they could be made, but the second would cut into the first.
    for step in ["b.fillet(5.1,Z)", "b.fillet(5.1,Z,smooth=True)", "b.chamfer(5.1,Z)"] {
        let r = run(&format!("b=box(20,10,10)\n{step}"));
        assert!(!r.ok(), "{step}: {r}");
    }
}
