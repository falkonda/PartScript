//! Rounds and chamfers that run over the end of a face, end with the chosen edge, or go around an outside corner, against integrals.
use crate::common::*;

/// The integral of `f` from `a` to `b`.
fn sum(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 { const N: usize = 20000; (0..N).map(|i| f(a + (b - a) * (i as f64 + 0.5) / N as f64)).sum::<f64>() * (b - a) / N as f64 }
fn grown(base: &str, step: &str) -> f64 { let r = format!("{base}\n{step}"); volume(&r) - volume(base) }

#[test]
fn over_the_rim_of_a_low_wall() {
    // The ball of radius 3 stands on the floor and on the edge of a step that is only 1.5 high.
    let b = "b=box([0,0,0],[30,20,5])+box([20,0,5],[30,20,6.5])";
    let w = (9.0f64 - 1.5 * 1.5).sqrt();
    near(grown(b, "b.fillet(3,concave)"), 20.0 * sum(0.0, w, |u| 3.0 - (9.0 - u * u).sqrt()), 1e-6, "a straight step");
    // Around a flat disc: the floor of the round is a ring.
    let b = "b=cylinder(20,5)+cylinder(10,1.5).at(0,0,5)";
    let ring = |x: f64| std::f64::consts::TAU * x * (3.0 - (9.0 - (10.0 + w - x).powi(2)).sqrt());
    near(grown(b, "b.fillet(3,concave)"), sum(10.0, 10.0 + w, ring), 1e-6, "a disc");
}

#[test]
fn on_over_the_next_face() {
    // The wall is flat for 1 and goes over into a cylinder of radius 4 that leans away: the ball of radius 2 stands on that.
    let b = "b=box([0,0,0],[30,20,5])+box([20,0,5],[30,20,10]).fillet(4,left and top)";
    // floor at height 0, wall at 0 up to 1, then around (4,1): the middle of the ball is 2 high and 6 from there
    let x = 4.0 - (36.0f64 - 1.0).sqrt();
    let touch = (4.0 + (x - 4.0) * 4.0 / 6.0, 1.0 + 1.0 * 4.0 / 6.0);
    let wall = |z: f64| if z < 1.0 { 0.0 } else { 4.0 - (16.0 - (z - 1.0).powi(2)).sqrt() };
    let ball = |z: f64| x + (4.0 - (z - 2.0).powi(2)).max(0.0).sqrt();
    near(ball(touch.1), touch.0, 1e-9, "where it touches");
    near(grown(b, "b.fillet(2,concave)"), 20.0 * sum(0.0, touch.1, |z| wall(z) - ball(z)), 1e-6, "a rounded step");
}

#[test]
fn around_an_outside_corner() {
    let b = "b=box(40,40,5)+box(10,10,20).at(0,0,5)";
    // four sides and four corners, each of them a pyramid
    near(grown(b, "b.chamfer(3,concave)"), 40.0 * 4.5 + 4.0 * 9.0, 1e-6, "a chamfer at the foot of a box");
    near(grown(b, "b.fillet(3,concave)"), 40.0 * 9.0 * (1.0 - std::f64::consts::FRAC_PI_4) + 4.0 * sum(0.0, 3.0, |u| corner(u)), 1e-6, "a round there");
}
/// How much of a corner of two rounds of radius 3 there is at height `z`: the square that both reach over.
fn corner(z: f64) -> f64 { let x = 3.0 - (9.0 - (3.0 - z) * (3.0 - z)).sqrt(); x * x }

#[test]
fn only_the_chosen_edge() {
    let b = "b=box(40,20,10).fillet(5,Z)";
    // Past its ends the strip goes on straight until the round corner has left it.
    let left = |d: f64| sum(d, 1.0, |u| 1.0 - (1.0 - (1.0 - u) * (1.0 - u)).sqrt());
    let ends = 2.0 * sum(0.0, 3.0, |x| left(5.0 - (25.0 - x * x).sqrt()));
    near(-grown(b, "b.fillet(1,top and front,line,chain=False)"), 30.0 * left(0.0) + ends, 1e-5, "a round");
    let left = |d: f64| 0.5 * (1.0 - d) * (1.0 - d);
    let ends = 2.0 * sum(0.0, 3.0, |x| left(5.0 - (25.0 - x * x).sqrt()));
    near(-grown(b, "b.chamfer(1,top and front,line,chain=False)"), 30.0 * left(0.0) + ends, 1e-5, "a chamfer");
    assert!(grown(b, "b.fillet(1,top and front,line)") < -110.0 * left(0.0) * 0.3, "without it the round goes all around");
}

#[test]
fn past_a_notch_beside_the_edge() {
    // A pocket that comes out of the wall within the reach of the round: it is all the same what is cut first.
    let (b, notch) = ("b=box([0,0,0],[40,40,6])", "b-=poly([36.2,0],[36.8,0],[39.3,1.5],[39.3,6],[34,6],[34,1.5]).extrude(3).at(z=3)");
    for step in ["b.fillet(5,right and front)", "b.chamfer(5,right and front)"] { near(volume(&format!("{b}\n{notch}\n{step}")), volume(&format!("{b}\n{step}\n{notch}")), 1e-7, step); }
}
