//! Bodies that are bent, twisted, tapered and stretched, against sums by hand.
use crate::common::{Body, GAUSS, all, bodies, run, volume};
use kern_math::Vec3;
use kern_occt::Occt;
use kern_script::Kernel;
use kern_script::kernel::{Bow, Ctx, FaceKind, Format, Hold, Part, laid};
use std::f64::consts::PI;

fn cx() -> Ctx { Ctx::new(900, Default::default()) }
fn bend(deg: f64) -> Bow { Bow::Bend { angle: deg.to_radians() } }
fn twist(deg: f64) -> Bow { Bow::Twist { angle: deg.to_radians() } }
fn taper(k: f64) -> Bow { Bow::Taper { x: k, y: k } }

/// Flat, pipe, cone, ball, ring and free faces, in that order.
fn kinds(b: &Body) -> [usize; 6] {
    let mut n = [0; 6];
    for f in Occt.faces(b).unwrap() { n[match f.kind { FaceKind::Flat { .. } => 0, FaceKind::Cylinder { .. } => 1, FaceKind::Cone { .. } => 2, FaceKind::Sphere { .. } => 3, FaceKind::Torus { .. } => 4, FaceKind::Other => 5 }] += 1; }
    n
}

struct Case { name: &'static str, src: &'static str, how: Bow, span: Option<[f64; 2]>, at: Option<Vec3>, want: f64, kinds: [usize; 6], exact: bool }
fn case(name: &'static str, src: &'static str, how: Bow, want: f64, kinds: [usize; 6], exact: bool) -> Case { Case { name, src, how, span: None, at: None, want, kinds, exact } }

/// Integral over 0..1, in `n` pieces.
fn sum(n: usize, f: impl Fn(f64) -> f64) -> f64 { (0..n).flat_map(|i| GAUSS.map(|(x, w)| w / n as f64 * f((i as f64 + x) / n as f64))).sum() }

fn cases() -> Vec<Case> {
    let bar = "b=box(10,20,100)";
    let rod = "b=cylinder(5,100)";
    let hex = "b=ngon(6,10).extrude(80)";
    let hex_area = 1.5 * 3f64.sqrt() * 100.0;
    vec![
        case("bar bent about its middle", bar, bend(90.0), 20000.0, [4, 2, 0, 0, 0, 0], true),
        case("bar bent almost to a ring", bar, bend(355.0), 20000.0, [4, 2, 0, 0, 0, 0], true),
        case("bar bent the other way", bar, bend(-120.0), 20000.0, [4, 2, 0, 0, 0, 0], true),
        // its inside keeps its length, so the middle gets longer by 5 mm times the angle
        Case { at: Some(Vec3::new(5.0, 0.0, 0.0)), ..case("bar bent about its inside", bar, bend(90.0), 20000.0 * (1.0 + 5.0 * PI / 2.0 / 100.0), [4, 2, 0, 0, 0, 0], true) },
        Case { span: Some([30.0, 70.0]), ..case("bar with straight ends", bar, bend(90.0), 20000.0, [4, 6, 0, 0, 0, 0], true) },
        case("rod bent to a hook", rod, bend(180.0), PI * 2500.0, [2, 0, 0, 0, 1, 0], true),
        Case { span: Some([20.0, 60.0]), ..case("pipe with straight ends", "b=cylinder(5,100)-cylinder(4,100)", bend(100.0), PI * 900.0, [2, 4, 0, 0, 2, 0], true) },
        case("plate with a hole", "b=box(4,40,100)-cylinder(8,20).rotate(Y,90).at(-10,0,50)", bend(90.0), 4.0 * 4000.0 - 4.0 * PI * 64.0, [4, 2, 0, 0, 0, 1], false),
        case("bar with round edges", "b=box(10,20,100).fillet(2,Z)", bend(60.0), (200.0 - 4.0 * (4.0 - PI)) * 100.0, [4, 2, 0, 0, 4, 0], true),
        case("ball bent", "b=sphere(20)", bend(40.0), 4.0 / 3.0 * PI * 8000.0, [0, 0, 0, 0, 0, 1], false),
        case("bar twisted once", bar, twist(360.0), 20000.0, [2, 0, 0, 0, 0, 4], false),
        Case { span: Some([20.0, 60.0]), ..case("hexagon twisted in the middle", hex, twist(60.0), hex_area * 80.0, [14, 0, 0, 0, 0, 6], false) },
        case("rod twisted", rod, twist(200.0), PI * 2500.0, [2, 1, 0, 0, 0, 0], true),
        case("turned part twisted", "b=cone(10,6,30)+sphere(8).at(z=36)", twist(90.0), 0.0, [1, 0, 1, 1, 0, 0], true),
        case("bar tapered to half", bar, taper(0.5), 100.0 / 3.0 * (200.0 + 100.0 + 50.0), [6, 0, 0, 0, 0, 0], true),
        case("rod tapered to a cone", rod, taper(0.4), PI * 2500.0 * (1.0 + 0.4 + 0.16) / 3.0, [2, 0, 1, 0, 0, 0], true),
        Case { at: Some(Vec3::new(20.0, 0.0, 0.0)), ..case("rod tapered aslant", rod, taper(0.4), PI * 2500.0 * (1.0 + 0.4 + 0.16) / 3.0, [2, 0, 0, 0, 0, 1], true) },
        case("bar tapered one way", bar, Bow::Taper { x: 0.25, y: 1.0 }, 20000.0 * 0.625, [6, 0, 0, 0, 0, 0], true),
        Case { span: Some([50.0, 100.0]), ..case("bar tapered at its end", bar, taper(0.5), 10000.0 + 50.0 / 3.0 * 350.0, [10, 0, 0, 0, 0, 0], true) },
        case("cone tapered", "b=cone(10,4,50)", taper(0.5), PI * 50.0 * sum(4, |t| ((10.0 - 6.0 * t) * (1.0 - 0.5 * t)).powi(2)), [2, 0, 0, 0, 0, 1], true),
        Case { span: Some([40.0, 60.0]), ..case("bar stretched in the middle", bar, Bow::Stretch { by: 2.5 }, 200.0 * 130.0, [6, 0, 0, 0, 0, 0], true) },
        case("ball stretched", "b=sphere(20)", Bow::Stretch { by: 1.5 }, 4.0 / 3.0 * PI * 8000.0 * 1.5, [0, 0, 0, 0, 0, 1], true),
        Case { span: Some([20.0, 40.0]), ..case("holes outside stay round", "b=box(4,40,100)-cylinder(8,20).rotate(Y,90).at(-10,0,70)", Bow::Stretch { by: 2.0 }, 4.0 * 40.0 * 120.0 - 4.0 * PI * 64.0, [6, 1, 0, 0, 0, 0], true) },
    ]
}

#[test]
fn volumes_agree_with_sums_by_hand() {
    all(&cases(), |c| {
        let t = std::time::Instant::now();
        let b = bodies(c.src, "b").remove(0);
        let was = Occt.mass(&b).unwrap().volume;
        let want = if c.want == 0.0 { was } else { c.want };
        let f = laid(&Occt, &cx(), std::slice::from_ref(&b), Vec3::Z, Vec3::X, c.span, c.at, c.how, Hold::Start).unwrap();
        let (r, off) = kern_occt::flex(&cx(), &b, &f).unwrap_or_else(|e| panic!("{}: {}", c.name, e.message));
        let v = Occt.mass(&r).unwrap().volume;
        let bytes = Occt.write(&cx(), Format::Step, &[Part { name: "b", bodies: std::slice::from_ref(&r) }]).unwrap();
        let back = Occt.read(&cx(), &bytes).unwrap();
        let w = Occt.mass(&back[0]).unwrap().volume;
        println!("{:32} off {off:8.1e}  volume {:8.1e}  STEP {:8.1e}  {:?}  {} kB  {} ms", c.name, v / want - 1.0, w / want - 1.0, kinds(&r), bytes.len() / 1000, t.elapsed().as_millis());
        assert!(Occt.check(&r).unwrap().is_empty() && back.len() == 1 && Occt.check(&back[0]).unwrap().is_empty(), "{}: {:?} {:?}", c.name, Occt.check(&r), Occt.check(&back[0]));
        assert!((v / want - 1.0).abs() < 1e-9 && (w / want - 1.0).abs() < 1e-7, "{}: {v} {w} instead of {want}", c.name);
        assert_eq!(kinds(&r), c.kinds, "{}", c.name);
        assert!(off < if c.exact { 1e-10 } else { 1e-7 }, "{}: off by {off}", c.name);
    });
}
