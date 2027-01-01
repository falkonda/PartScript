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

/// How high a round of radius `r` stands at the distance `t` from the wall.
fn high(r: f64, t: f64) -> f64 { r - (r * r - (r - t) * (r - t)).sqrt() }

#[test]
fn it_ends_at_a_round_corner_of_the_floor() {
    // The floor is 10 deep, and rounded by 5 on one side. The wall of that corner goes up with the round.
    let b = "b=box([0,0,0],[30,20,5]).fillet(5,front and right)+box([0,10,5],[30,20,25])";
    let gone = |t: f64| if t < 5.0 { 0.0 } else { 5.0 - (25.0 - (t - 5.0) * (t - 5.0)).sqrt() };
    near(grown(b, "b.fillet(8,concave)"), sum(0.0, 8.0, |t| high(8.0, t) * (30.0 - gone(t))), 1e-5, "a round");
}

#[test]
fn it_gets_wider_with_the_floor() {
    // Beside the wall the floor is as wide as the wall, 2 further on it is wider.
    let b = "b=box([0,-10,0],[20,0,20])+box([0,0,0],[20,2,5])+box([-5,2,0],[25,12,5])";
    near(grown(b, "b.fillet(4,concave and X)"), sum(0.0, 4.0, |t| high(4.0, t) * if t < 2.0 { 20.0 } else { 30.0 }), 1e-4, "a round");
}

#[test]
fn it_goes_on_as_long_as_the_body() {
    // The lower side is 1 higher behind the edge, and the round of the edge runs on below it.
    let b = "b=box([0,0,0],[10,20,10])+box([10,0,1],[60,20,10])";
    let want = 10.0 * sum(0.0, 3.0, |z| high(3.0, z)) + 50.0 * sum(1.0, 3.0, |z| high(3.0, z));
    near(-grown(b, "b.fillet(3,bottom and front)"), want, 1e-5, "a round");
}

#[test]
fn a_round_that_nobody_wants_ends() {
    use kern_script::kernel::{Ctx, ErrorKind, Kernel};
    // Ten thousand edges would take minutes.
    let r = kern_script::Runner::new(kern_occt::Occt).run("b=box(200,200,10)\nb.hole(2,at=grid(20,20,9))", &Default::default());
    let b = &r.bodies.iter().find(|b| b.0 == "b").unwrap().1[0];
    let cx = Ctx::new(1, Default::default());
    let (stop, all) = (cx.cancel.clone(), (0..b.edges().unwrap().len()).map(|i| (i, 0.3)).collect::<Vec<_>>());
    std::thread::spawn(move || { std::thread::sleep(std::time::Duration::from_millis(150)); stop.cancel(); });
    let begun = std::time::Instant::now();
    let Err(e) = kern_occt::Occt.fillet(&cx, b, &all) else { panic!("it went on to its end") };
    assert_eq!(e.kind, ErrorKind::Cancelled);
    assert!(begun.elapsed().as_secs_f64() < 5.0, "{:?}", begun.elapsed());
}

#[test]
fn a_ball_that_touches_nothing_is_refused() {
    let b = "b=cylinder(d=20,h=8).at(0,0,10)+box(60,40,10)\nb.hole(6,at=[0,0],name=\"bore\")";
    // It stands in the bore, and beside the boss on the other side.
    near(-grown(b, "b.fillet(8,\"bore\",top)"), sum(0.0, 7.0, |t| std::f64::consts::TAU * (3.0 + t) * high(8.0, t)), 1e-4, "past the rim");
    // This one would touch the wall below the part and the top far beside it.
    let r = kern_script::Runner::new(kern_occt::Occt).run(&format!("{b}\nb.fillet(40,\"bore\",top)"), &Default::default());
    assert!(r.errors.iter().any(|d| format!("{d:?}").contains("does not fit")), "{:?}", r.errors);
}

/// What does not fit is said soon, with a size that does, and that one works.
#[test]
fn a_ball_that_folds_over_itself_is_refused_at_once() {
    let (b, error) = ("b=box(60,40,12)\nb.fillet(5,near(60,40,6),to=2)", |r: &kern_script::Report<kern_occt::Body>| r.errors.iter().map(|e| e.to_string()).collect::<String>());
    for r in ["2.5", "2.9", "5"] {
        let begun = std::time::Instant::now();
        let r = crate::common::run(&format!("{b}\nb.fillet({r},top)"));
        let (e, took) = (error(&r), begun.elapsed().as_secs_f64());
        let most = e.split("use r of at most ").nth(1).unwrap_or_else(|| panic!("{e}")).trim().to_string();
        assert!(most.parse::<f64>().unwrap() > 2.0, "{e}");
        assert!(took < 10.0, "{took} s");
        assert!(crate::common::run(&format!("{b}\nb.fillet({most},top)")).ok(), "{most}");
    }
    // the corner opens to 2.58 where this ball touches it
    assert!(grown(b, "b.fillet(2.3,top)") < 0.0);
    // around a pocket, the other way round
    let r = crate::common::run("t=box(40,30,9).at(0,0,4)\nt.fillet(5,Z,smooth=True)\nb=box(60,50,12)-t\nb.fillet(6,concave and not Z)");
    assert!(error(&r).contains("use r of at most"), "{r}");
}

/// The edges of a sheet with its four sides folded over. The ball is higher than its wall, and small rounds lie beside it.
#[test]
fn a_wall_lower_than_the_ball_is_told_once() {
    let mut o = kern_script::Options::default();
    o.inputs.insert("hem.step".into(), include_bytes!("../data/hem.step").to_vec().into());
    let run = |r: &str| kern_script::Runner::new(kern_occt::Occt).run(&format!("b=load(\"hem.step\")\nb.fillet({r},z=2,convex)"), &o);
    let begun = std::time::Instant::now();
    let r = run("3");
    let (e, took) = (r.errors.iter().map(|e| e.to_string()).collect::<String>(), begun.elapsed().as_secs_f64());
    let most = e.split("use r of at most ").nth(1).unwrap_or_else(|| panic!("{e}")).trim().to_string();
    assert!(took < 20.0, "{took} s");
    assert!(run(&most).ok(), "{most}");
}
