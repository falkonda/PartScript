//! Surfaces from open and closed lines, held against areas that are known exactly.
use crate::common::Body;
use kern_math::{Frame, Vec3};
use kern_occt::Occt;
use kern_script::Kernel;
use kern_script::kernel::{By, Cancel, Ctx, FaceKind, Format, Part, Path, Seg3};
use std::f64::consts::{PI, TAU};

fn cx() -> Ctx { Ctx::new(5, Cancel::default()) }
fn v(x: f64, y: f64, z: f64) -> Vec3 { Vec3::new(x, y, z) }
fn lines(p: &[Vec3]) -> Path { Path { segs: p.windows(2).map(|w| Seg3::Line { a: w[0], b: w[1] }).collect() } }
fn path(segs: Vec<Seg3>) -> Path { Path { segs } }
fn arc(a: Vec3, mid: Vec3, b: Vec3) -> Seg3 { Seg3::Arc { a, mid, b } }
/// All of it is sound, and it has so much area and so many faces.
#[track_caller]
fn is(b: &Body, area: f64, faces: usize) {
    // it comes back out of a STEP file as it went in
    let file = Occt.write(&cx(), Format::Step, &[Part { name: "skin", bodies: std::slice::from_ref(b) }]).unwrap();
    let back = Occt.read(&cx(), &file).unwrap();
    let [r] = &back[..] else { panic!("{} bodies", back.len()) };
    assert!(r.sheet, "it came back solid");
    assert_eq!(Occt.check(r).unwrap(), Vec::<String>::new());
    assert!((Occt.mass(r).unwrap().area - area).abs() < 1e-6 * area && Occt.faces(r).unwrap().len() == faces);
    let bad = Occt.check(b).unwrap();
    assert!(bad.is_empty(), "{bad:?}");
    let m = Occt.mass(b).unwrap();
    assert!((m.area - area).abs() < 1e-6 * area && m.volume == 0.0, "{} instead of {area}, volume {}", m.area, m.volume);
    let f = Occt.faces(b).unwrap();
    assert_eq!(f.len(), faces, "{:?}", f.iter().map(|f| &f.kind).collect::<Vec<_>>());
}

#[test]
fn a_line_is_pulled() {
    let b = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0), v(30.0, 20.0, 0.0)]), v(0.0, 0.0, 10.0)).unwrap();
    is(&b, 500.0, 2);
    // aslant, and with an arc that becomes a real cylinder
    is(&Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0)]), v(10.0, 0.0, 10.0)).unwrap(), 300.0, 1);
    let b = Occt.pull(&cx(), &path(vec![Seg3::Line { a: v(-20.0, -5.0, 0.0), b: v(0.0, -5.0, 0.0) }, arc(v(0.0, -5.0, 0.0), v(5.0, 0.0, 0.0), v(0.0, 5.0, 0.0))]), v(0.0, 0.0, 8.0)).unwrap();
    is(&b, 8.0 * (20.0 + 5.0 * PI), 2);
    assert!(Occt.faces(&b).unwrap().iter().any(|f| matches!(f.kind, FaceKind::Cylinder { r, .. } if (r - 5.0).abs() < 1e-9)));
    // closed: a tube without lids
    let ring = path(vec![arc(v(5.0, 0.0, 0.0), v(0.0, 5.0, 0.0), v(-5.0, 0.0, 0.0)), arc(v(-5.0, 0.0, 0.0), v(0.0, -5.0, 0.0), v(5.0, 0.0, 0.0))]);
    is(&Occt.pull(&cx(), &ring, v(0.0, 0.0, 8.0)).unwrap(), 80.0 * PI, 1);
    is(&Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0), v(10.0, 10.0, 0.0), v(0.0, 0.0, 0.0)]), v(0.0, 0.0, 5.0)).unwrap(), 5.0 * (20.0 + 200f64.sqrt()), 3);
    // a free curve and a line in space
    let c = path(vec![Seg3::Spline(vec![v(0.0, 0.0, 0.0), v(10.0, 8.0, 0.0), v(20.0, -3.0, 0.0), v(30.0, 4.0, 0.0)])]);
    let b = Occt.pull(&cx(), &c, v(0.0, 0.0, 12.0)).unwrap();
    assert!(Occt.check(&b).unwrap().is_empty() && Occt.mass(&b).unwrap().area > 360.0);
    let e = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(0.0, 0.0, 9.0)]), v(0.0, 0.0, 5.0)).err().unwrap();
    assert_eq!(e.message, "the line runs along the direction it is pulled in");
}

#[test]
fn a_line_is_turned() {
    let z = |p: &Path, a: f64| Occt.spin(&cx(), p, Vec3::ZERO, Vec3::Z, a);
    // a cylinder, a cone up to its tip, a disk with a hole, and a ball from half a circle
    is(&z(&lines(&[v(10.0, 0.0, 0.0), v(10.0, 0.0, 20.0)]), TAU).unwrap(), 400.0 * PI, 1);
    is(&z(&lines(&[v(10.0, 0.0, 0.0), v(0.0, 0.0, 10.0)]), TAU).unwrap(), 100.0 * PI * 2f64.sqrt(), 1);
    is(&z(&lines(&[v(4.0, 0.0, 0.0), v(10.0, 0.0, 0.0)]), PI).unwrap(), 42.0 * PI, 1);
    is(&z(&path(vec![arc(v(0.0, 0.0, -10.0), v(10.0, 0.0, 0.0), v(0.0, 0.0, 10.0))]), TAU).unwrap(), 400.0 * PI, 1);
    is(&z(&lines(&[v(10.0, 0.0, 0.0), v(12.0, 0.0, 0.0), v(12.0, 0.0, 9.0)]), 1.0).unwrap(), 22.0 + 108.0, 2);
    assert_eq!(z(&lines(&[v(-5.0, 0.0, 0.0), v(5.0, 0.0, 9.0)]), TAU).err().unwrap().message, "the line crosses the axis it turns about");
    assert_eq!(z(&lines(&[v(0.0, 0.0, 0.0), v(0.0, 0.0, 9.0)]), TAU).err().unwrap().message, "the line lies on the axis it turns about");
}

#[test]
fn a_line_is_carried_along() {
    let small = path(vec![arc(v(0.0, -3.0, 0.0), v(0.0, 0.0, 3.0), v(0.0, 3.0, 0.0))]);
    // straight, around a bend, and both, which gives half a pipe
    is(&Occt.carry(&cx(), &small, &lines(&[v(0.0, 0.0, 0.0), v(40.0, 0.0, 0.0)])).unwrap(), 120.0 * PI, 1);
    let q = 20.0 * (1.0 - 0.5f64.sqrt());
    let bend = arc(v(40.0, 0.0, 0.0), v(60.0 - q, q, 0.0), v(60.0, 20.0, 0.0));
    let b = Occt.carry(&cx(), &small, &path(vec![Seg3::Line { a: v(0.0, 0.0, 0.0), b: v(40.0, 0.0, 0.0) }, bend])).unwrap();
    is(&b, 120.0 * PI + 3.0 * PI * 20.0 * PI / 2.0, 2);
    // along a helix: a band that stands upright on a cylinder of radius 20
    let h = Path { segs: vec![Seg3::Helix { frame: Frame::WORLD, r: 20.0, pitch: 15.0, turns: 2.0, grow: 0.0 }] };
    let b = Occt.carry(&cx(), &lines(&[v(20.0, 0.0, 0.0), v(20.0, 0.0, 5.0)]), &h).unwrap();
    let m = Occt.mass(&b).unwrap();
    assert!(Occt.check(&b).unwrap().is_empty() && (m.area - 5.0 * 40.0 * TAU).abs() < 1e-3 * m.area, "{}", m.area);
    let e = Occt.carry(&cx(), &small, &lines(&[v(0.0, 0.0, 0.0), v(40.0, 0.0, 0.0), v(40.0, 40.0, 0.0)])).err().unwrap();
    assert_eq!(e.message, "the way has a corner at [40,0,0]");
}

#[test]
fn a_skin_runs_through_lines() {
    let at = |z: f64, w: f64, back: bool| lines(&if back { [v(w, 0.0, z), v(-w, 0.0, z)] } else { [v(-w, 0.0, z), v(w, 0.0, z)] });
    is(&Occt.stretch(&cx(), &[at(0.0, 10.0, false), at(10.0, 5.0, true)], false).unwrap(), 150.0, 1);
    // straight pieces between three, and one smooth surface
    is(&Occt.stretch(&cx(), &[at(0.0, 10.0, false), at(10.0, 5.0, true), at(20.0, 10.0, false)], true).unwrap(), 300.0, 2);
    let bow = |x: f64, h: f64| path(vec![arc(v(x, -10.0, 0.0), v(x, 0.0, h), v(x, 10.0, 0.0))]);
    let b = Occt.stretch(&cx(), &[bow(0.0, 2.0), bow(15.0, 6.0), bow(30.0, 3.0)], false).unwrap();
    assert!(Occt.check(&b).unwrap().is_empty() && Occt.faces(&b).unwrap().len() == 1);
    // a twisted one, with a known area: a hyperbolic paraboloid over a square
    let b = Occt.stretch(&cx(), &[lines(&[v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0)]), lines(&[v(0.0, 10.0, 0.0), v(10.0, 10.0, 10.0)])], false).unwrap();
    let n = 400;
    let want: f64 = (0..n * n).map(|i| { let (x, y) = (((i % n) as f64 + 0.5) / n as f64, ((i / n) as f64 + 0.5) / n as f64); (1.0 + x * x + y * y).sqrt() }).sum::<f64>() * 100.0 / (n * n) as f64;
    let m = Occt.mass(&b).unwrap().area;
    assert!((m - want).abs() < 1e-5 * want, "{m} instead of {want}");
}

fn sound(name: &str, b: &Body, want: f64) {
    let (bad, m) = (Occt.check(b).unwrap(), Occt.mass(b).unwrap());
    assert!(bad.is_empty() && !b.sheet, "{name}: {bad:?}");
    assert!((m.volume - want).abs() < 1e-6 * want, "{name}: volume {} instead of {want}", m.volume);
}

fn line(a: Vec3, b: Vec3) -> Path { lines(&[a, b]) }

#[test]
fn a_surface_gets_a_thickness() {
    let up = v(0.0, 0.0, 10.0);
    let is = |name: &str, b: &Body, front: f64, back: f64, want: f64| sound(name, &Occt.thicken(&cx(), b, front, back).unwrap_or_else(|e| panic!("{name}: {e:?}")), want);
    let pull = |s: Vec<Seg3>| Occt.pull(&cx(), &path(s), up).unwrap();
    let spin = |p: &Path| Occt.spin(&cx(), p, Vec3::ZERO, Vec3::Z, TAU).unwrap();
    let half = pull(vec![arc(v(20.0, 0.0, 0.0), v(0.0, 20.0, 0.0), v(-20.0, 0.0, 0.0))]);
    let corner = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0), v(30.0, 20.0, 0.0)]), up).unwrap();
    let r = 200f64.sqrt();
    let ball = spin(&path(vec![arc(v(20.0, 0.0, 0.0), v(r, 0.0, r), v(0.0, 0.0, 20.0))]));
    let tube = spin(&line(v(20.0, 0.0, 0.0), v(20.0, 0.0, 10.0)));
    let cup = spin(&lines(&[v(0.0, 0.0, 0.0), v(20.0, 0.0, 0.0), v(20.0, 0.0, 10.0)]));
    let cone = spin(&lines(&[v(0.0, 0.0, 0.0), v(20.0, 0.0, 0.0), v(30.0, 0.0, 10.0)]));
    // Rings of a cylinder: the outer radius squared times its height less the inner one's.
    let ring = |a: f64, b: f64, h: f64| PI * (a * a - b * b) * h;
    is("half", &half, 0.0, 2.0, ring(20.0, 18.0, 5.0));
    is("half", &half, 2.0, 0.0, ring(22.0, 20.0, 5.0));
    is("half", &half, 1.0, 1.0, ring(21.0, 19.0, 5.0));
    is("corner", &corner, 2.0, 0.0, 1040.0);
    is("corner", &corner, 0.0, 2.0, 960.0);
    is("corner", &corner, 1.0, 1.0, 1000.0);
    is("ball", &ball, 2.0, 0.0, 2.0 / 3.0 * PI * (22f64.powi(3) - 8000.0));
    is("ball", &ball, 1.0, 1.0, 2.0 / 3.0 * PI * (21f64.powi(3) - 19f64.powi(3)));
    is("tube", &tube, 2.0, 0.0, ring(22.0, 20.0, 10.0));
    is("cup", &cup, 2.0, 0.0, PI * (22.0 * 22.0 * 12.0 - 4000.0));
    is("cup", &cup, 0.0, 2.0, PI * (4000.0 - 18.0 * 18.0 * 8.0));
    // The rim of a cone wall is square to it.
    let (c, trunk) = (0.5f64.sqrt(), |a: f64, b: f64, h: f64| PI / 3.0 * h * (a * a + a * b + b * b));
    is("cone", &cone, 1.0, 0.0, trunk(19.0 + 2.0 * c, 30.0 + c, 11.0 - c) + trunk(30.0 + c, 30.0, c) - trunk(20.0, 30.0, 10.0));
    // Free-form ones: twice the area where both sides get the same.
    let wave = pull(vec![Seg3::Spline(vec![v(0.0, 0.0, 0.0), v(20.0, 8.0, 0.0), v(40.0, -3.0, 0.0), v(60.0, 4.0, 0.0)])]);
    is("wave", &wave, 1.0, 1.0, 2.0 * Occt.mass(&wave).unwrap().area);
    // A line, a sharp corner and a bent line; a line that runs into an arc at an angle.
    let bent = pull(vec![Seg3::Line { a: v(-30.0, -20.0, 0.0), b: v(0.0, 0.0, 0.0) }, Seg3::Spline(vec![v(0.0, 0.0, 0.0), v(20.0, 8.0, 0.0), v(40.0, -3.0, 0.0), v(60.0, 4.0, 0.0)])]);
    let arch = pull(vec![Seg3::Line { a: v(20.0, -30.0, 0.0), b: v(20.0, 0.0, 0.0) }, arc(v(20.0, 0.0, 0.0), v(30.0, 10.0, 0.0), v(20.0, 20.0, 0.0))]);
    // Beside the line a strip up to where it meets the moved arc, and then half a ring.
    let under = |r: f64| 0.5 * ((r * r - 1.0).sqrt() + r * r * (1.0 / r).asin());
    let (left, right) = (10.0 * (40.0 - under(9.0)) + ring(10.0, 9.0, 5.0), 10.0 * (40.0 - under(11.0)) + ring(11.0, 10.0, 5.0));
    is("arch", &arch, 1.0, 0.0, right);
    is("arch", &arch, 0.0, 1.0, left);
    is("arch", &arch, 1.0, 1.0, left + right);
    let one = |f: f64, k: f64| Occt.mass(&Occt.thicken(&cx(), &bent, f, k).unwrap()).unwrap().volume;
    is("bent", &bent, 1.0, 1.0, one(1.0, 0.0) + one(0.0, 1.0));
    let saddle = Occt.stretch(&cx(), &[line(v(0.0, 0.0, 0.0), v(40.0, 0.0, 0.0)), line(v(0.0, 40.0, 0.0), v(40.0, 40.0, 10.0))], false).unwrap();
    // Its faces bend both ways, which takes a little: a third of the bend times the cube of the thickness.
    let (both, flat) = (Occt.mass(&Occt.thicken(&cx(), &saddle, 1.0, 1.0).unwrap()).unwrap().volume, 2.0 * Occt.mass(&saddle).unwrap().area);
    assert!(both < flat && flat - both < 0.1, "{both} {flat}");
    // Thicker than the bend allows.
    for (b, f) in [(&half, -25.0), (&wave, 60.0), (&wave, -60.0), (&corner, -25.0)] { assert!(Occt.thicken(&cx(), b, f, 0.0).is_err(), "{f}"); }
    assert_eq!(Occt.thicken(&cx(), &Occt.sphere(&cx(), &Frame::WORLD, 5.0).unwrap(), 1.0, 0.0).err().unwrap().message, "only a surface can get a thickness");
}

#[test]
fn surfaces_are_sewn() {
    let wall = |a: Vec3, b: Vec3, d: Vec3| Occt.pull(&cx(), &line(a, b), d).unwrap();
    let (x, y, z) = (v(30.0, 0.0, 0.0), v(0.0, 20.0, 0.0), v(0.0, 0.0, 10.0));
    let sew = |b: &[&Body], gap: f64| Occt.sew(&cx(), b, gap);
    // Six walls that look anywhere.
    let six = [wall(Vec3::ZERO, x, y), wall(y, Vec3::ZERO, z), wall(Vec3::ZERO, x, z), wall(x, x + y, z), wall(x + y, y, z), wall(z, z + y, x)];
    let all = sew(&six.iter().collect::<Vec<_>>(), 1e-3).unwrap();
    assert_eq!(all.len(), 1);
    sound("box", &all[0], 6000.0);
    assert_eq!(Occt.faces(&all[0]).unwrap().len(), 6);
    // Three of them are a corner, which gets a thickness.
    let three = sew(&[&six[0], &six[1], &six[2]], 1e-3).unwrap();
    assert!(three.len() == 1 && three[0].sheet);
    assert!((Occt.mass(&three[0]).unwrap().area - 1100.0).abs() < 1e-6);
    let v3 = |f, b| Occt.mass(&Occt.thicken(&cx(), &three[0], f, b).unwrap()).unwrap().volume;
    let (p, q) = (v3(1.0, 0.0), v3(0.0, 1.0));
    let (inside, outside) = (6000.0 - 29.0 * 19.0 * 9.0, 31.0 * 21.0 * 11.0 - 6000.0);
    assert!((p.min(q) - inside).abs() < 1e-6 && (p.max(q) - outside).abs() < 1e-6, "{p} {q}");
    // A lid that is a little too high.
    let lid = wall(z + v(0.0, 0.0, 0.01), z + v(0.0, 0.0, 0.01) + y, x);
    let five: Vec<&Body> = six[..5].iter().collect();
    let near = sew(&[&five[..], &[&lid]].concat(), 0.05).unwrap();
    assert_eq!(near.len(), 1);
    assert!((Occt.mass(&near[0]).unwrap().volume - 6000.0).abs() < 6.1 && Occt.check(&near[0]).unwrap().is_empty());
    let far = sew(&[&five[..], &[&lid]].concat(), 1e-3).unwrap();
    assert!(far.len() == 2 && far.iter().all(|b| b.sheet));
    // One wall in two pieces: the long edges beside it are cut.
    let (l, r) = (wall(Vec3::ZERO, v(12.0, 0.0, 0.0), z), wall(v(12.0, 0.0, 0.0), x, z));
    let cut = sew(&[&six[0], &six[1], &l, &r, &six[3], &six[4], &six[5]], 1e-3).unwrap();
    sound("cut", &cut[0], 6000.0);
    assert_eq!(Occt.faces(&cut[0]).unwrap().len(), 6);
    // A tube and two discs, a dome and its floor.
    let spin = |p: &Path| Occt.spin(&cx(), p, Vec3::ZERO, Vec3::Z, TAU).unwrap();
    let disc = |h: f64| spin(&line(v(0.0, 0.0, h), v(20.0, 0.0, h)));
    let can = sew(&[&disc(0.0), &spin(&line(v(20.0, 0.0, 0.0), v(20.0, 0.0, 10.0))), &disc(10.0)], 1e-3).unwrap();
    sound("can", &can[0], 4000.0 * PI);
    let r = 200f64.sqrt();
    sound("dome", &sew(&[&spin(&path(vec![arc(v(20.0, 0.0, 0.0), v(r, 0.0, r), v(0.0, 0.0, 20.0))])), &disc(0.0)], 1e-3).unwrap()[0], 16000.0 / 3.0 * PI);
    assert_eq!(sew(&[&six[0], &six[5]], 1e-3).err().unwrap().message, "no two of the surfaces meet in an edge");
    assert!(sew(&[&six[0], &Occt.sphere(&cx(), &Frame::WORLD, 5.0).unwrap()], 1e-3).err().unwrap().message.contains("number 2 is solid"));
}

/// The edge whose middle is there.
fn edge(b: &Body, p: Vec3) -> usize { let e = Occt.edges(b).unwrap(); (0..e.len()).min_by(|i, j| e[*i].mid.dist(p).total_cmp(&e[*j].mid.dist(p))).unwrap() }
fn bow() -> Body {
    let c = |z: f64, h: f64| path(vec![Seg3::Spline(vec![v(0.0, 0.0, z), v(10.0, h, z), v(20.0, -3.0, z), v(30.0, 4.0, z)])]);
    Occt.stretch(&cx(), &[c(0.0, 6.0), c(20.0, 2.0), c(40.0, 5.0)], false).unwrap()
}

#[test]
fn a_surface_is_moved_aside() {
    let o = |b: &Body, d: f64| Occt.offset(&cx(), b, d);
    // a half pipe, both ways, and an angle whose edge stays sharp
    let half = Occt.pull(&cx(), &path(vec![arc(v(10.0, 0.0, 0.0), v(0.0, 10.0, 0.0), v(-10.0, 0.0, 0.0))]), v(0.0, 0.0, 20.0)).unwrap();
    let (a, b) = (o(&half, 2.0).unwrap(), o(&half, -2.0).unwrap());
    let s = if Occt.mass(&a).unwrap().area > 200.0 * PI { 1.0 } else { -1.0 };
    is(&a, 20.0 * PI * (10.0 + 2.0 * s), 1);
    is(&b, 20.0 * PI * (10.0 - 2.0 * s), 1);
    let l = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0), v(30.0, 20.0, 0.0)]), v(0.0, 0.0, 10.0)).unwrap();
    let (a, b) = (Occt.mass(&o(&l, 3.0).unwrap()).unwrap().area, Occt.mass(&o(&l, -3.0).unwrap()).unwrap().area);
    assert!((a.max(b) - 560.0).abs() < 1e-6 && (a.min(b) - 440.0).abs() < 1e-6, "{a} {b}");
    // a dish: a flat round with a wall
    let d = Occt.spin(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(20.0, 0.0, 0.0), v(20.0, 0.0, 10.0)]), Vec3::ZERO, Vec3::Z, TAU).unwrap();
    let (a, b) = (Occt.mass(&o(&d, 1.0).unwrap()).unwrap().area, Occt.mass(&o(&d, -1.0).unwrap()).unwrap().area);
    assert!((a.max(b) - PI * (441.0 + 42.0 * 11.0)).abs() < 1e-6 && (a.min(b) - PI * (361.0 + 38.0 * 9.0)).abs() < 1e-6, "{a} {b}");
    // a free one: there and back again
    let f = bow();
    let there = o(&f, 1.5).unwrap();
    assert!(Occt.check(&there).unwrap().is_empty());
    let back = Occt.mass(&o(&there, -1.5).unwrap()).unwrap();
    let was = Occt.mass(&f).unwrap();
    assert!((back.area - was.area).abs() < 1e-5 * was.area && back.center.dist(was.center) < 1e-5, "{back:?} {was:?}");
    let e = o(&half, 10.0 * -s).err().unwrap().message;
    assert_eq!(e, "a round or pin is used up near [10,0,10]");
}

#[test]
fn a_surface_goes_on() {
    let x = |b: &Body, e: &[usize], d: f64| Occt.extend(&cx(), b, e, d);
    let l = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0)]), v(0.0, 0.0, 10.0)).unwrap();
    is(&x(&l, &[], 2.0).unwrap(), 34.0 * 14.0, 1);
    is(&x(&l, &[], -2.0).unwrap(), 26.0 * 6.0, 1);
    is(&x(&l, &[edge(&l, v(30.0, 0.0, 5.0))], 5.0).unwrap(), 350.0, 1);
    // around the cylinder and up along it, and the edge between two faces goes along
    let half = Occt.pull(&cx(), &path(vec![arc(v(10.0, 0.0, 0.0), v(0.0, 10.0, 0.0), v(-10.0, 0.0, 0.0))]), v(0.0, 0.0, 20.0)).unwrap();
    is(&x(&half, &[edge(&half, v(0.0, 10.0, 20.0))], 5.0).unwrap(), 250.0 * PI, 1);
    let side = x(&half, &[edge(&half, v(10.0, 0.0, 10.0))], 3.0).unwrap();
    is(&side, 200.0 * PI + 20.0 * 10.0 * (0.3f64).asin(), 1);
    let a = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0), v(30.0, 20.0, 0.0)]), v(0.0, 0.0, 10.0)).unwrap();
    is(&x(&a, &[edge(&a, v(15.0, 0.0, 10.0)), edge(&a, v(30.0, 10.0, 10.0))], 4.0).unwrap(), 700.0, 2);
    // a free one goes on smoothly, and comes back to what it was
    let f = bow();
    let was = Occt.mass(&f).unwrap();
    let far = x(&f, &[edge(&f, v(15.0, 1.0, 40.0))], 6.0).unwrap();
    assert!(Occt.check(&far).unwrap().is_empty());
    let m = Occt.mass(&far).unwrap();
    assert!(m.area > 1.1 * was.area && m.area < 1.3 * was.area, "{} {}", m.area, was.area);
    let e = edge(&a, v(30.0, 0.0, 5.0));
    assert_eq!(x(&a, &[e], 2.0).err().unwrap().message, "the edge at [30,0,5] is not open, two faces meet there");
}

fn parts(b: &Body, by: &By<'_, Body>) -> [Vec<Body>; 2] { Occt.split(&cx(), b, by).unwrap() }
fn all_of(b: &Body) -> Vec<usize> { (0..Occt.faces(b).unwrap().len()).collect() }
fn volume(v: &[Body]) -> f64 { v.iter().map(|b| { assert!(Occt.check(b).unwrap().is_empty()); Occt.mass(b).unwrap().volume }).sum() }

#[test]
fn a_surface_splits_a_solid() {
    let block = Occt.cuboid(&cx(), &Frame::WORLD, v(40.0, 20.0, 10.0)).unwrap();
    // an arch over the block, wider than it: behind and before it
    let arch = Occt.pull(&cx(), &path(vec![arc(v(0.0, -5.0, 0.0), v(20.0, -5.0, 8.0), v(40.0, -5.0, 0.0))]), v(0.0, 30.0, 0.0)).unwrap();
    let r = (400.0 + 64.0) / 16.0;
    let half = (20.0f64 / r).asin();
    let under = 20.0 * (r * r * half - 20.0 * (r - 8.0));
    let [a, b] = parts(&block, &By::Faces(&arch, &all_of(&arch)));
    let (a, b) = (volume(&a), volume(&b));
    assert!((a + b - 8000.0).abs() < 1e-6 && (a - under).abs().min((b - under).abs()) < 1e-6 * under, "{a} {b} {under}");
    // a step made of two faces, and a plane
    let step = Occt.pull(&cx(), &lines(&[v(-1.0, -1.0, 4.0), v(15.0, -1.0, 4.0), v(15.0, -1.0, 11.0)]), v(0.0, 22.0, 0.0)).unwrap();
    let [a, b] = parts(&block, &By::Faces(&step, &all_of(&step)));
    assert!((volume(&a).min(volume(&b)) - 15.0 * 20.0 * 6.0).abs() < 1e-6 && a.len() + b.len() == 2);
    let [a, b] = parts(&block, &By::Plane(Frame::WORLD.with_origin(v(0.0, 0.0, 3.0))));
    assert!((volume(&a) - 2400.0).abs() < 1e-6 && (volume(&b) - 5600.0).abs() < 1e-6);
    // what lies beside it stays whole, on its side
    let [a, b] = parts(&block, &By::Plane(Frame::WORLD.with_origin(v(0.0, 0.0, 30.0))));
    assert!(a.len() == 1 && b.is_empty());
    // a free one
    let f = bow();
    let far = Occt.cuboid(&cx(), &Frame::WORLD.with_origin(v(5.0, -20.0, 5.0)), v(20.0, 40.0, 30.0)).unwrap();
    let [a, b] = parts(&far, &By::Faces(&f, &all_of(&f)));
    assert!((volume(&a) + volume(&b) - 24000.0).abs() < 1e-3 && a.len() == 1 && b.len() == 1);
    let short = Occt.pull(&cx(), &lines(&[v(-1.0, -1.0, 4.0), v(15.0, -1.0, 4.0)]), v(0.0, 22.0, 0.0)).unwrap();
    let e = Occt.split(&cx(), &block, &By::Faces(&short, &[0])).err().unwrap();
    assert_eq!(e.message, "the surface ends inside the body near [15,10,4]");
}

#[test]
fn a_surface_is_trimmed() {
    let area = |v: &[Body]| v.iter().map(|b| { assert!(b.sheet && Occt.check(b).unwrap().is_empty()); Occt.mass(b).unwrap().area }).sum::<f64>();
    // a tube, cut by a plane across it and by one along it
    let tube = Occt.spin(&cx(), &lines(&[v(10.0, 0.0, 0.0), v(10.0, 0.0, 20.0)]), Vec3::ZERO, Vec3::Z, TAU).unwrap();
    let [a, b] = parts(&tube, &By::Plane(Frame::WORLD.with_origin(v(0.0, 0.0, 5.0))));
    assert!((area(&a) - 100.0 * PI).abs() < 1e-6 && (area(&b) - 300.0 * PI).abs() < 1e-6);
    let [a, b] = parts(&tube, &By::Plane(Frame::new(v(5.0, 0.0, 0.0), Vec3::X, Vec3::Y).unwrap()));
    assert!((area(&b) - 400.0 * PI / 3.0).abs() < 1e-6 && (area(&a) - 800.0 * PI / 3.0).abs() < 1e-6);
    // two pipes that meet: each is cut where it runs into the other
    let small = Occt.spin(&cx(), &lines(&[v(6.0, 0.0, 0.0), v(6.0, 0.0, 30.0)]), Vec3::ZERO, Vec3::Z, TAU).unwrap();
    let small = Occt.transform(&cx(), &small, &kern_math::Transform::rotation(Vec3::ZERO, Vec3::Y, PI / 2.0).unwrap(), &[(5, 5)]).unwrap();
    let small = Occt.transform(&cx(), &small, &kern_math::Transform::translation(v(0.0, 0.0, 10.0)), &[(5, 5)]).unwrap();
    let [a, b] = parts(&small, &By::Faces(&tube, &[0]));
    assert_eq!((a.len(), b.len()), (1, 1));
    let [c, d] = parts(&tube, &By::Faces(&small, &[0]));
    assert_eq!((c.len(), d.len()), (1, 1));
    assert!((area(&a) + area(&b) - 360.0 * PI).abs() < 1e-3 && (area(&c) + area(&d) - 400.0 * PI).abs() < 1e-3);
    // a free one by a plane, and one that ends within
    let f = bow();
    let [a, b] = parts(&f, &By::Plane(Frame::new(v(12.0, 0.0, 0.0), Vec3::X, Vec3::Y).unwrap()));
    assert!((area(&a) + area(&b) - Occt.mass(&f).unwrap().area).abs() < 1e-3 && a.len() == 1 && b.len() == 1);
    let l = Occt.pull(&cx(), &lines(&[v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0)]), v(0.0, 0.0, 10.0)).unwrap();
    let k = Occt.pull(&cx(), &lines(&[v(15.0, -5.0, -1.0), v(15.0, 5.0, -1.0)]), v(0.0, 0.0, 6.0)).unwrap();
    assert!(Occt.split(&cx(), &l, &By::Faces(&k, &[0])).err().unwrap().message.starts_with("the surface ends inside"));
}

/// Some programs write a round wall as a spline and straight or round edges as splines, too. What lies there is seen all the same.
#[test]
fn a_spline_that_is_round_is_seen_as_round() {
    use kern_script::kernel::{EdgeKind, Nurbs, Seg3};
    let arc = |z: f64, r: f64, squash: f64| Path { segs: vec![Seg3::Nurbs(Nurbs::oval(v(7.0, 3.0, z), v(r, 0.0, 0.0), v(0.0, r * squash, 0.0), 0.3, 2.0))] };
    let b = Occt.stretch(&cx(), &[arc(0.0, 5.0, 1.0), arc(20.0, 5.0, 1.0)], true).unwrap();
    let l = &kern_occt::show::lies(&b).unwrap()[0];
    let kern_occt::show::Sits::Cylinder { o, axis, r } = l.sits else { panic!("{:?}", l.sits) };
    assert!((r - 5.0).abs() < 1e-9 && axis.z.abs() > 1.0 - 1e-12 && (o.x - 7.0).hypot(o.y - 3.0) < 1e-9, "{:?}", l.sits);
    let e = Occt.edges(&b).unwrap();
    let (round, straight) = (e.iter().filter(|e| matches!(e.kind, EdgeKind::Circle { r, .. } if (r - 5.0).abs() < 1e-9)).count(), e.iter().filter(|e| matches!(e.kind, EdgeKind::Line { dir } if dir.z.abs() > 1.0 - 1e-9)).count());
    assert_eq!((round, straight), (2, 2));
    // the outside of a pipe is not hollow, the inside is, whichever way its surface was made
    let f = Occt.stretch(&cx(), &[arc(20.0, 5.0, 1.0), arc(0.0, 5.0, 1.0)], true).unwrap();
    assert_ne!(l.hollow, kern_occt::show::lies(&f).unwrap()[0].hollow);
    // what is only nearly round stays what it is, and so does what gets narrower
    for (a, c) in [(arc(0.0, 5.0, 1.001), arc(20.0, 5.0, 1.001)), (arc(0.0, 5.0, 1.0), arc(20.0, 4.99, 1.0))] {
        let b = Occt.stretch(&cx(), &[a, c], true).unwrap();
        assert!(matches!(kern_occt::show::lies(&b).unwrap()[0].sits, kern_occt::show::Sits::Other));
    }
}
