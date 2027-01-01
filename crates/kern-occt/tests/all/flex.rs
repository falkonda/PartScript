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
        Case { span: Some([30.0, 70.0]), ..case("bar with straight ends", bar, bend(90.0), 20000.0, [8, 2, 0, 0, 0, 0], true) },
        case("rod bent to a hook", rod, bend(180.0), PI * 2500.0, [2, 0, 0, 0, 1, 0], true),
        Case { span: Some([20.0, 60.0]), ..case("pipe with straight ends", "b=cylinder(5,100)-cylinder(4,100)", bend(100.0), PI * 900.0, [2, 4, 0, 0, 2, 0], true) },
        case("plate with a hole", "b=box(4,40,100)-cylinder(8,20).rotate(Y,90).at(-10,0,50)", bend(90.0), 4.0 * 4000.0 - 4.0 * PI * 64.0, [4, 2, 0, 0, 0, 1], false),
        case("bar with round edges", "b=box(10,20,100).fillet(2,Z)", bend(60.0), (200.0 - 4.0 * (4.0 - PI)) * 100.0, [4, 2, 0, 0, 4, 0], true),
        case("ball bent", "b=sphere(20)", bend(40.0), 4.0 / 3.0 * PI * 8000.0, [0, 0, 0, 0, 0, 1], false),
        case("bar twisted once", bar, twist(360.0), 20000.0, [2, 0, 0, 0, 0, 4], false),
        Case { span: Some([20.0, 60.0]), ..case("hexagon twisted in the middle", hex, twist(60.0), hex_area * 80.0, [14, 0, 0, 0, 0, 6], false) },
        case("rod twisted", rod, twist(200.0), PI * 2500.0, [2, 1, 0, 0, 0, 0], true),
        case("turned part twisted", "b=cone(10,6,30)+sphere(8).at(z=36)", twist(90.0), 0.0, [2, 0, 1, 1, 0, 0], true),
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
        let kern_occt::Flexed { body: r, off, exact, .. } = kern_occt::flexed(&cx(), &b, &f).unwrap_or_else(|e| panic!("{}: {}", c.name, e.message));
        let v = Occt.mass(&r).unwrap().volume;
        let bytes = Occt.write(&cx(), Format::Step, &[Part { name: "b", bodies: std::slice::from_ref(&r) }]).unwrap();
        let back = Occt.read(&cx(), &bytes).unwrap();
        let w = Occt.mass(&back[0]).unwrap().volume;
        println!("{:32} off {off:8.1e}  volume {:8.1e}  STEP {:8.1e}  {:?}  {} kB  {} ms exact {exact}", c.name, v / want - 1.0, w / want - 1.0, kinds(&r), bytes.len() / 1000, t.elapsed().as_millis());
        assert!(Occt.check(&r).unwrap().is_empty() && back.len() == 1 && Occt.check(&back[0]).unwrap().is_empty(), "{}: {:?} {:?}", c.name, Occt.check(&r), Occt.check(&back[0]));
        assert!((v / want - 1.0).abs() < 1e-9 && (w / want - 1.0).abs() < 1e-7, "{}: {v} {w} instead of {want}", c.name);
        assert_eq!(kinds(&r), c.kinds, "{}", c.name);
        assert_eq!(exact, c.exact, "{}", c.name);
        assert!(off < if c.exact { 1e-8 } else { 1e-7 }, "{}: off by {off}", c.name);
    });
}

fn flexed(src: &str, how: Bow, span: Option<[f64; 2]>, hold: Hold) -> (Body, kern_script::kernel::Flex, Result<kern_occt::Flexed, String>) {
    let b = bodies(src, "b").remove(0);
    let f = laid(&Occt, &cx(), std::slice::from_ref(&b), Vec3::Z, Vec3::X, span, None, how, hold).unwrap();
    let r = kern_occt::flexed(&cx(), &b, &f).map_err(|e| e.message.to_string());
    (b, f, r)
}

/// A bar 10 wide whose inside gets to nothing when the middle has a radius of 5: 100 / 5 = 20, far beyond a ring. A ring closes at 360°.
#[test]
fn says_from_which_angle_on_it_would_run_into_itself() {
    let from = |src: &str, deg: f64, span| -> f64 {
        let e = flexed(src, bend(deg), span, Hold::Start).2.map(|_| ()).expect_err(&format!("{src} bent by {deg}°"));
        e.split("from ").nth(1).unwrap_or_else(|| panic!("{e}")).split('°').next().unwrap().parse().unwrap()
    };
    let near = |got: f64, want: f64| assert!((got - want).abs() < 0.3, "{got} instead of {want}");
    // the two ends meet
    near(from("b=box(10,20,100)", 400.0, None), 360.0);
    // the inside is folded: the middle has the radius 4 when 10 mm are bent by 143.2°, and the bar is 8 thick
    near(from("b=box(8,20,100)", 170.0, Some([45.0, 55.0])), 143.2);
    // the straight ends of a hook meet: 10 thick, 30 mm bent, the ends 85 long. At 180° they are 2r-10 apart
    let a = from("b=box(10,20,200)", 300.0, Some([85.0, 115.0]));
    assert!(a > 180.0 && a < 300.0, "{a}");
    // just below it works, and just above it does not
    assert!(flexed("b=box(10,20,200)", bend(a - 0.6), Some([85.0, 115.0]), Hold::Start).2.is_ok());
    assert!(flexed("b=box(10,20,200)", bend(a + 0.6), Some([85.0, 115.0]), Hold::Start).2.is_err());
    // a twist never runs into itself
    assert!(flexed("b=box(10,20,200)", twist(720.0), None, Hold::Start).2.is_ok());
}

#[test]
fn every_place_finds_its_way_back() {
    let mut worst = 0f64;
    for how in [bend(90.0), bend(-200.0), twist(300.0), taper(0.3), Bow::Taper { x: 2.0, y: 1.0 }, Bow::Stretch { by: 1.7 }] {
        for hold in [Hold::Start, Hold::Middle, Hold::End] { for span in [None, Some([30.0, 80.0])] {
            let (_, f, r) = flexed("b=box(10,20,100)", how, span, hold);
            let w = kern_occt::Went::new(&f).unwrap();
            for i in 0..500 {
                let q = |k: f64| (f64::from(i) * k).fract();
                let p = Vec3::new(q(0.618_034) * 10.0, q(0.754_878) * 20.0, q(0.569_84) * 100.0);
                worst = worst.max(w.back(w.there(p)).dist(p));
            }
            // and the edges of the real body are where they say
            let (b, r) = (bodies("b=box(10,20,100)", "b").remove(0), r.unwrap().body);
            let (x, y) = (Occt.mass(&b).unwrap().volume, Occt.mass(&r).unwrap().volume);
            let mids: Vec<_> = Occt.edges(&r).unwrap().iter().map(|e| e.mid).collect();
            if span.is_none() { for p in Occt.edges(&b).unwrap().iter().map(|e| e.mid) { let w = w.there(p); assert!(mids.iter().any(|e| e.dist(w) < 1e-7), "{how:?} {hold:?} {p:?}"); } }
            if matches!(how, Bow::Bend { .. } | Bow::Twist { .. }) { assert!((x / y - 1.0).abs() < 1e-9); }
        } }
    }
    assert!(worst < 1e-9, "{worst}");
}

/// The mesh of the bent body lies on the places that its faces come from.
#[test]
fn faces_know_what_they_were() {
    let src = "b=(box(12,30,90)-cylinder(4,40).rotate(Y,90).at(-20,0,60)).fillet(2,Z)";
    for (how, span) in [(bend(70.0), Some([20.0, 50.0])), (twist(45.0), None), (taper(0.6), Some([40.0, 90.0])), (bend(45.0), None)] {
        let (b, _, r) = flexed(src, how, span, Hold::Middle);
        let r = r.unwrap();
        let (was, is) = (Occt.faces(&b).unwrap(), Occt.faces(&r.body).unwrap());
        assert_eq!(is.len(), r.from.len());
        for (f, (i, _)) in is.iter().zip(&r.from) { assert_eq!(f.origin.feature, was[*i].origin.feature, "{how:?}"); }
        let mut used: Vec<_> = r.from.iter().map(|f| f.0).collect();
        used.sort();
        used.dedup();
        assert_eq!(used.len(), was.len(), "{how:?}: a face got lost");
    }
}

/// Things people really bend: with many holes, hollow, turned, with text, free forms.
#[test]
fn hard_parts() {
    let parts: &[(&str, &str)] = &[
        ("perforated plate", "p=box(2,60,160)\nfor i in range(5):\n  for j in range(9): p-=cylinder(3,10).rotate(Y,90).at(-5,-20+10*i,20+14*j)\nb=p"),
        ("holes in a row", "p=box(3,40,120)\nfor i in range(7): p-=cylinder(5,10).rotate(Y,90).at(-5,0,15+15*i)\nb=p"),
        ("hollow box", "b=box(20,30,100).shell(2,top)"),
        ("pipe with a flange", "b=cylinder(8,80)+cylinder(16,5)-cylinder(6,80)"),
        ("rounded all over", "b=box(12,24,90).fillet(3)"),
        ("turned grip", "b=rect(10,80).at(5,40).revolve()+sphere(12).at(0,0,80)"),
        ("I-beam", "b=box(20,20,120)-box(8,12,120).at(0,4,0)-box(8,12,120).at(12,4,0)"),
        ("spring clip", "b=box(1,10,60).fillet(0.3,Z)"),
        ("chamfered", "b=box(14,14,70).chamfer(2)"),
        ("slot across", "b=box(10,30,100)-box(4,30,20).at(3,0,40)"),
        ("twisted already", "b=rect(12,20).extrude(60,twist=40)"),
    ];
    let hows = [("bend", bend(75.0), None), ("bend a part", bend(40.0), Some([25.0, 45.0])), ("bend across", bend(20.0), Some([33.3, 41.7])), ("twist", twist(50.0), None), ("twist a part", twist(-30.0), Some([22.0, 47.0])), ("taper", taper(0.55), None), ("taper a part", Bow::Taper { x: 0.7, y: 1.3 }, Some([20.0, 48.0])), ("stretch", Bow::Stretch { by: 1.3 }, Some([21.0, 44.0]))];
    let jobs: Vec<_> = parts.iter().flat_map(|p| hows.iter().map(move |h| (p, h))).collect();
    all(&jobs, |((name, src), (way, how, span))| {
        let t = std::time::Instant::now();
        let r = run(src);
        assert!(r.ok() && r.warnings.is_empty(), "{name}: {r} {:?}", r.warnings);
        let t1 = std::time::Instant::now();
        let (_, f, out) = flexed(src, *how, *span, Hold::Start);
        let t1 = t1.elapsed().as_millis();
        let out = out.unwrap_or_else(|e| panic!("{name}, {way}: {e}"));
        let (m, n) = (Occt.mass(&out.body).unwrap(), Occt.faces(&out.body).unwrap().len());
        assert!(Occt.check(&out.body).unwrap().is_empty(), "{name}, {way}");

        let bytes = Occt.write(&cx(), Format::Step, &[Part { name: "b", bodies: std::slice::from_ref(&out.body) }]).unwrap();
        let back = Occt.read(&cx(), &bytes).unwrap();
        assert!(back.len() == 1 && Occt.check(&back[0]).unwrap().is_empty(), "{name}, {way}: STEP");
        let v = Occt.mass(&back[0]).unwrap().volume;
        println!("{name:20} {way:12} off {:8.1e}  STEP {:8.1e}  {n} faces {} kB {} ms, bent in {t1} ms", out.off, v / m.volume - 1.0, bytes.len() / 1000, t.elapsed().as_millis());
        assert!((v / m.volume - 1.0).abs() < 1e-7 && out.off < 1e-7, "{name}, {way}");
        let _ = f;
    });
}

#[test]
fn words_of_the_script() {
    let near = |src: &str, want: f64| { let v = volume(src); assert!((v / want - 1.0).abs() < 1e-9, "{src}: {v} instead of {want}"); };
    near("b=box(10,20,100).bend(90)", 20000.0);
    near("b=box(100,20,10).bend(90,axis=X)", 20000.0);
    near("b=box(10,20,100).twist(90,span=[20,50],hold=\"middle\")", 20000.0);
    near("b=box(10,20,100).taper([0.5,1])", 15000.0);
    near("b=box(10,20,100).stretch(1.5,span=[0,50])", 25000.0);
    let fails = |src: &str, want: &str| { let r = run(src); assert!(!r.ok() && r.to_string().contains(want), "{src}\n{r}"); };
    fails("b=box(10,20,100).bend(90,axis=Z,to=Z)", "away from the axis");
    fails("b=box(10,20,100).bend(400)", "run into itself from");
    fails("b=box(10,20,100).bend(40,span=[200,300])", "does not reach");
    fails("b=box(10,20,100).bend(40,span=[30,10])", "lower one first");
    fails("b=box(10,20,100).taper(0)", "more than 0");
}
