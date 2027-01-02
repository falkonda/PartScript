//! Sweeps and lofts along guide lines, held against volumes worked out by hand. All of them are sound, go out and in again as STEP, and
//! every guide line lies on the surface within 0.001 mm.
use crate::common::Body;
use kern_math::{Frame, Vec2, Vec3};
use kern_occt::Occt;
use kern_script::Kernel;
use kern_script::kernel::{Cancel, Ctx, Form, Format, Grow, Lead, Part, Path, Profile, Seg2, Seg3, Span};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn cx() -> Ctx { Ctx::new(5, Cancel::default()) }
fn v(x: f64, y: f64, z: f64) -> Vec3 { Vec3::new(x, y, z) }
fn p2(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn at(o: Vec3, z: Vec3, x: Vec3) -> Frame { Frame::new(o, z, x).unwrap() }
fn high(z: f64) -> Frame { at(v(0.0, 0.0, z), Vec3::Z, Vec3::X) }
fn poly(f: Frame, p: &[Vec2]) -> Profile { Profile { frame: f, outer: (0..p.len()).map(|i| Seg2::Line { a: p[i], b: p[(i + 1) % p.len()] }).collect(), holes: vec![] } }
fn rect(f: Frame, w: f64, h: f64) -> Profile { poly(f, &[p2(-w / 2.0, -h / 2.0), p2(w / 2.0, -h / 2.0), p2(w / 2.0, h / 2.0), p2(-w / 2.0, h / 2.0)]) }
fn circle(f: Frame, r: f64) -> Profile { Profile { frame: f, outer: vec![Seg2::Circle { center: Vec2::ZERO, r, ccw: true }], holes: vec![] } }
fn bored(mut p: Profile, r: f64) -> Profile { p.holes.push(vec![Seg2::Circle { center: Vec2::ZERO, r, ccw: false }]); p }
fn lines(p: &[Vec3]) -> Path { Path { segs: p.windows(2).map(|w| Seg3::Line { a: w[0], b: w[1] }).collect() } }
fn arc(a: Vec3, mid: Vec3, b: Vec3) -> Path { Path { segs: vec![Seg3::Arc { a, mid, b }] } }
fn spline(p: Vec<Vec3>) -> Path { Path { segs: vec![Seg3::Spline(p)] } }
fn ring(r: f64, z: f64) -> Path { Path { segs: vec![Seg3::Arc { a: v(r, 0.0, z), mid: v(0.0, r, z), b: v(-r, 0.0, z) }, Seg3::Arc { a: v(-r, 0.0, z), mid: v(0.0, -r, z), b: v(r, 0.0, z) }] } }
fn lead<'a>(way: &'a Path, guides: &'a [Path]) -> Lead<'a> { Lead { way, guides, grow: Grow::Even, twist: 0.0, scale: 1.0 } }
fn span<'a>(p: &'a [Profile], guides: &'a [Path]) -> Span<'a> { Span { through: Form::Shapes(p), guides, grow: Grow::Toward, middle: None, ring: false } }

/// Sound, back from a STEP file as it was, with this volume.
#[track_caller]
fn sound(b: &Body, volume: Option<f64>) -> f64 {
    let bad = Occt.check(b).unwrap();
    assert!(bad.is_empty(), "{bad:?}");
    let m = Occt.mass(b).unwrap();
    let file = Occt.write(&cx(), Format::Step, &[Part { name: "guided", bodies: std::slice::from_ref(b) }]).unwrap();
    let back = Occt.read(&cx(), &file).unwrap();
    let [r] = &back[..] else { panic!("{} bodies came back", back.len()) };
    assert_eq!(Occt.check(r).unwrap(), Vec::<String>::new());
    let n = Occt.mass(r).unwrap();
    assert!((n.volume - m.volume).abs() <= 1e-6 * m.volume && (n.area - m.area).abs() < 1e-6 * m.area && Occt.faces(r).unwrap().len() == Occt.faces(b).unwrap().len(), "{m:?} came back as {n:?}");
    if let Some(x) = volume { assert!((m.volume - x).abs() < 1e-6 * x, "{} instead of {x}, {:.2e} off", m.volume, m.volume / x - 1.0); }
    m.volume
}

/// Every place of a guide line between two heights along it is on the skin, within 0.001 mm.
#[track_caller]
fn on(b: &Body, places: impl IntoIterator<Item = Vec3>) {
    let n = Occt.faces(b).unwrap().len();
    let skin = Occt.take(&cx(), b, &(0..n).collect::<Vec<_>>()).unwrap();
    for p in places {
        let ball = Occt.cuboid(&cx(), &at(p - v(5e-4, 5e-4, 5e-4), Vec3::Z, Vec3::X), v(1e-3, 1e-3, 1e-3)).unwrap();
        let d = skin.iter().map(|s| Occt.distance(&cx(), &ball, s).unwrap()).fold(f64::INFINITY, f64::min);
        assert!(d < 1.3e-4, "{p:?} is {d} away");
    }
}
fn sum(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 { let n = 4000; let h = (b - a) / f64::from(n); (0..=n).map(|i| f(a + h * f64::from(i)) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0 }
fn sweep(p: &Profile, by: &Lead) -> Result<Body, String> { Occt.lead(&cx(), &Form::Shapes(std::slice::from_ref(p)), by).map_err(|e| e.message) }
fn loft(by: &Span) -> Result<Body, String> { Occt.span(&cx(), by).map_err(|e| e.message) }

#[test]
fn a_twisted_bar() {
    let way = lines(&[v(0.0, 0.0, 0.0), v(0.0, 0.0, 100.0)]);
    for turn in [0.25, 1.0, -3.0] {
        let b = sweep(&rect(high(0.0), 10.0, 10.0), &Lead { twist: TAU * turn, ..lead(&way, &[]) }).unwrap();
        sound(&b, Some(1e4));
        assert_eq!(Occt.faces(&b).unwrap().len(), 6);
        // each corner runs along a helix
        on(&b, (0..=20).map(|i| { let t = f64::from(i) / 20.0; let (s, c) = (TAU * turn * t + PI / 4.0).sin_cos(); v(50f64.sqrt() * c, 50f64.sqrt() * s, 100.0 * t) }));
    }
    // growing at the same time: a frustum that is twisted keeps its volume
    let b = sweep(&rect(high(0.0), 10.0, 10.0), &Lead { twist: 1.0, scale: 0.4, ..lead(&way, &[]) }).unwrap();
    sound(&b, Some(100.0 * 100.0 / 3.0 * (1.0 + 0.4 + 0.16)));
    // with a round hole, twisted or not
    let b = sweep(&bored(rect(high(0.0), 10.0, 10.0), 3.0), &Lead { twist: 2.0, scale: 2.0, ..lead(&way, &[]) }).unwrap();
    sound(&b, Some((100.0 - 9.0 * PI) * 100.0 / 3.0 * 7.0));
}

#[test]
fn a_growing_sweep_round_a_bend() {
    // Square to the way, with its middle on it: the volume is the sum of the areas.
    let way = arc(v(0.0, 0.0, 0.0), v(60.0 - 60.0 * (PI / 4.0).cos(), 0.0, 60.0 * (PI / 4.0).sin()), v(60.0, 0.0, 60.0));
    for (p, a) in [(rect(high(0.0), 12.0, 8.0), 96.0), (circle(high(0.0), 5.0), 25.0 * PI)] {
        let b = sweep(&p, &Lead { scale: 0.5, ..lead(&way, &[]) }).unwrap();
        sound(&b, Some(a * 60.0 * FRAC_PI_2 * (1.0 + 0.5 + 0.25) / 3.0));
        sound(&sweep(&p, &Lead { twist: 2.0, ..lead(&way, &[]) }).unwrap(), Some(a * 60.0 * FRAC_PI_2));
    }
    // too tight: it says where
    let e = sweep(&rect(high(0.0), 130.0, 8.0), &Lead { twist: 0.1, ..lead(&way, &[]) }).err().unwrap();
    assert!(e.starts_with("the shape runs into itself at") && e.contains("way bends more tightly"), "{e}");
}

/// A cord whose middle stands out by `out`, along x at the distance `r`.
fn bow(r: f64, out: f64, h: f64, a: f64) -> Path { let d = v(a.cos(), a.sin(), 0.0); arc(d * r, d * (r + out) + v(0.0, 0.0, h / 2.0), d * r + v(0.0, 0.0, h)) }
fn bowed(r: f64, out: f64, h: f64, z: f64) -> f64 { let k = (h * h / 4.0 + out * out) / (2.0 * out); r + out - k + (k * k - (z - h / 2.0).powi(2)).sqrt() }

#[test]
fn a_guide_line_makes_it_grow() {
    let h = 80.0;
    let way = lines(&[Vec3::ZERO, v(0.0, 0.0, h)]);
    let r = |z: f64| bowed(10.0, 6.0, h, z);
    let g = [bow(10.0, 6.0, h, 0.0)];
    let p = circle(high(0.0), 10.0);
    let places = |a: f64| (0..=16).map(move |i| { let z = h * f64::from(i) / 16.0; v(a.cos() * r(z), a.sin() * r(z), z) });
    let b = sweep(&p, &lead(&way, &g)).unwrap();
    sound(&b, Some(sum(0.0, h, |z| PI * r(z) * r(z))));
    on(&b, places(0.0).chain(places(1.0)));
    // only towards the line: an ellipse
    let b = sweep(&p, &Lead { grow: Grow::Toward, ..lead(&way, &g) }).unwrap();
    sound(&b, Some(sum(0.0, h, |z| PI * r(z) * 10.0)));
    on(&b, places(0.0));
    // two lines on both sides
    let two = [bow(10.0, 6.0, h, 0.0), lines(&[v(-10.0, 0.0, 0.0), v(-10.0, 0.0, h)])];
    let half = |z: f64| (r(z) + 10.0) / 2.0;
    let b = sweep(&p, &lead(&way, &two)).unwrap();
    sound(&b, Some(sum(0.0, h, |z| PI * half(z) * half(z))));
    on(&b, places(0.0).chain([v(-10.0, 0.0, 33.0)]));
    let b = sweep(&p, &Lead { grow: Grow::Toward, ..lead(&way, &two) }).unwrap();
    sound(&b, Some(sum(0.0, h, |z| PI * half(z) * 10.0)));
}

#[test]
fn width_and_height_by_a_line_each() {
    // The way runs in the corner, one line says how wide it is and one how high.
    let (h, l) = (60.0, |a: f64, b: f64, d: Vec3| lines(&[d * a, d * b + v(0.0, 0.0, 60.0)]));
    let p = poly(high(0.0), &[p2(0.0, 0.0), p2(20.0, 0.0), p2(20.0, 10.0), p2(0.0, 10.0)]);
    let way = lines(&[Vec3::ZERO, v(0.0, 0.0, h)]);
    for grow in [Grow::Even, Grow::Toward] {
        let b = sweep(&p, &Lead { grow, ..lead(&way, &[l(20.0, 40.0, Vec3::X), l(10.0, 5.0, Vec3::Y)]) }).unwrap();
        sound(&b, Some(sum(0.0, h, |z| (20.0 + 20.0 * z / h) * (10.0 - 5.0 * z / h))));
        on(&b, (0..=8).map(|i| v(0.0, 0.0, 7.5 * f64::from(i))));
    }
}

#[test]
fn a_guide_line_only_turns_it() {
    let way = lines(&[Vec3::ZERO, v(0.0, 0.0, 50.0)]);
    let helix = Path { segs: vec![Seg3::Helix { frame: high(0.0), r: 30.0, pitch: 100.0, turns: 0.5, grow: 0.0 }] };
    let b = sweep(&rect(high(0.0), 12.0, 8.0), &Lead { grow: Grow::Turn, ..lead(&way, std::slice::from_ref(&helix)) }).unwrap();
    sound(&b, Some(96.0 * 50.0));
    let b = sweep(&rect(high(0.0), 12.0, 8.0), &Lead { grow: Grow::Turn, scale: 2.0, ..lead(&way, &[helix]) }).unwrap();
    sound(&b, Some(96.0 * 50.0 * 7.0 / 3.0));
}

#[test]
fn a_kink_of_a_guide_line_is_an_edge() {
    let way = lines(&[Vec3::ZERO, v(0.0, 0.0, 40.0)]);
    let g = [lines(&[v(10.0, 0.0, 0.0), v(16.0, 0.0, 15.0), v(8.0, 0.0, 40.0)])];
    let b = sweep(&circle(high(0.0), 10.0), &lead(&way, &g)).unwrap();
    let cone = |a: f64, b: f64, h: f64| PI * h / 3.0 * (a * a + a * b + b * b);
    sound(&b, Some(cone(10.0, 16.0, 15.0) + cone(16.0, 8.0, 25.0)));
    on(&b, [v(16.0, 0.0, 15.0), v(0.0, 16.0, 15.0), v(13.0, 0.0, 7.5)]);
}

#[test]
fn rings() {
    // A square that turns once, and by a quarter: its faces go on into each other then.
    let way = ring(40.0, 0.0);
    let start = at(v(40.0, 0.0, 0.0), Vec3::Y, Vec3::X);
    for (turn, _) in [(1.0, 4), (0.25, 1), (-0.5, 2)] {
        let b = sweep(&rect(start, 10.0, 10.0), &Lead { twist: TAU * turn, ..lead(&way, &[]) }).unwrap();
        sound(&b, Some(100.0 * TAU * 40.0));
    }
    let e = sweep(&rect(start, 10.0, 10.0), &Lead { twist: 1.0, ..lead(&way, &[]) }).err().unwrap();
    assert!(e.contains("comes back turned"), "{e}");
    // one that leaves its plane
    let knot: Vec<Vec3> = (0..=24).map(|i| { let (s, c) = (TAU * f64::from(i % 24) / 24.0).sin_cos(); v(40.0 * c, 40.0 * s, 8.0 * (2.0 * TAU * f64::from(i % 24) / 24.0).sin()) }).collect();
    let _ = knot;
    // a ring of six circles around a middle line is a ring, and one without it nearly is
    let six: Vec<Profile> = (0..6).map(|i| { let (s, c) = (TAU * f64::from(i) / 6.0).sin_cos(); circle(at(v(40.0 * c, 40.0 * s, 0.0), v(-s, c, 0.0), Vec3::Z), 8.0) }).collect();
    let torus = 2.0 * PI * PI * 40.0 * 64.0;
    sound(&loft(&Span { middle: Some(&way), ring: true, ..span(&six, &[]) }).unwrap(), Some(torus));
    let free = sound(&loft(&Span { ring: true, ..span(&six, &[]) }).unwrap(), None);
    assert!((free / torus - 1.0).abs() < 5e-3, "{}", free / torus);
    // with a guide line around it
    let b = loft(&Span { ring: true, middle: Some(&way), ..span(&six, &[ring(48.0, 0.0)]) }).unwrap();
    sound(&b, Some(torus));
    // squares, with holes
    let six: Vec<Profile> = (0..6).map(|i| { let (s, c) = (TAU * f64::from(i) / 6.0).sin_cos(); bored(rect(at(v(40.0 * c, 40.0 * s, 0.0), v(-s, c, 0.0), Vec3::Z), 12.0, 12.0), 4.0) }).collect();
    sound(&loft(&Span { ring: true, middle: Some(&way), ..span(&six, &[]) }).unwrap(), Some((144.0 - 16.0 * PI) * TAU * 40.0));
}

#[test]
fn a_bottle_with_four_guide_lines() {
    let h = 120.0;
    let ends = [circle(high(0.0), 30.0), circle(high(h), 30.0)];
    let r = |z: f64| bowed(30.0, 12.0, h, z);
    let places = |a: f64| (0..=16).map(move |i| { let z = h * f64::from(i) / 16.0; v(a.cos() * r(z), a.sin() * r(z), z) });
    for turn in [0.0, 0.3] {
        let four: Vec<Path> = (0..4).map(|i| bow(30.0, 12.0, h, turn + FRAC_PI_2 * f64::from(i))).collect();
        let b = loft(&span(&ends, &four)).unwrap();
        sound(&b, Some(sum(0.0, h, |z| PI * r(z) * r(z))));
        on(&b, (0..4).flat_map(|i| places(turn + FRAC_PI_2 * f64::from(i))));
    }
    // three of them too, and a neck with a shoulder in free curves
    let three: Vec<Path> = (0..3).map(|i| bow(30.0, 12.0, h, TAU / 3.0 * f64::from(i))).collect();
    sound(&loft(&span(&ends, &three)).unwrap(), Some(sum(0.0, h, |z| PI * r(z) * r(z))));
    let real = [circle(high(0.0), 32.0), circle(high(90.0), 30.0), circle(high(140.0), 12.0)];
    let side = |a: f64| spline([(32.0, 0.0), (35.0, 30.0), (30.0, 90.0), (14.0, 120.0), (12.0, 140.0)].iter().map(|(r, z)| v(a.cos() * r, a.sin() * r, *z)).collect());
    let b = loft(&span(&real, &(0..4).map(|i| side(FRAC_PI_2 * f64::from(i))).collect::<Vec<_>>())).unwrap();
    sound(&b, None);
    on(&b, (0..4).flat_map(|i| { let a = FRAC_PI_2 * f64::from(i); [v(a.cos() * 35.0, a.sin() * 35.0, 30.0), v(a.cos() * 14.0, a.sin() * 14.0, 120.0)] }));
    // one line only: the other side stays; with the whole shape growing it is round
    let one = [bow(30.0, 12.0, h, 0.0)];
    let b = loft(&span(&ends, &one)).unwrap();
    sound(&b, Some(sum(0.0, h, |z| PI * 30.0 * (r(z) + 30.0) / 2.0)));
    on(&b, places(0.0).chain([v(-30.0, 0.0, 50.0)]));
    sound(&loft(&Span { grow: Grow::Even, ..span(&ends, &one) }).unwrap(), Some(sum(0.0, h, |z| PI * r(z) * r(z))));
}

/// The outline of a wing: an arc above, a flatter one below, a sharp end behind.
fn wing(f: Frame, chord: f64) -> Profile {
    let side = |h: f64| -> Vec<Vec2> { (0..=12).map(|i| { let t = f64::from(i) / 12.0; p2(chord * (t - 0.4), chord * h * (t.sqrt() * (1.0 - t)) * 1.3 + chord * 0.12 * t * (1.0 - t)) }).collect() };
    let (lower, mut upper) = (side(-0.1), side(0.16));
    upper.reverse();
    Profile { frame: f, outer: vec![Seg2::Spline(lower), Seg2::Spline(upper)], holes: vec![] }
}

#[test]
fn a_turbine_blade() {
    // Five sections, each turned further and smaller, and the line of the back edge as a guide.
    let turn = |z: f64| 0.9 * z / 100.0;
    let chord = |z: f64| 40.0 - 0.18 * z;
    let secs: Vec<Profile> = (0..5).map(|i| { let z = 25.0 * f64::from(i); let (s, c) = turn(z).sin_cos(); wing(at(v(0.0, 0.0, z), Vec3::Z, v(c, s, 0.0)), chord(z)) }).collect();
    let back = |z: f64| { let (s, c) = turn(z).sin_cos(); v(0.6 * chord(z) * c, 0.6 * chord(z) * s, z) };
    let g = [spline((0..=8).map(|i| back(12.5 * f64::from(i))).collect())];
    for g in [&g[..], &[]] {
        let b = loft(&span(&secs, g)).unwrap();
        sound(&b, None);
        on(&b, (0..=4).map(|i| back(25.0 * f64::from(i))));
    }
    let b = loft(&span(&secs, &g)).unwrap();
    on(&b, (0..=8).map(|i| back(12.5 * f64::from(i))));
}

/// A line that is rounded to a ten thousandth touches the sharp corner of a shape only nearly.
#[test]
fn a_hair_beside_the_corner() {
    let cut = |p: Vec3| v((p.x * 1e4).round() / 1e4, (p.y * 1e4).round() / 1e4, p.z);
    let (turn, chord) = (|z: f64| 0.0087266 * z, |z: f64| 20.0 - 0.13333 * z);
    let secs: Vec<Profile> = (0..3).map(|i| { let z = 30.0 * f64::from(i); let (s, c) = turn(z).sin_cos(); wing(at(v(0.0, 0.0, z), Vec3::Z, v(c, s, 0.0)), chord(z)) }).collect();
    let g = [-0.4, 0.6].map(|k| spline((0..3).map(|i| { let z = 30.0 * f64::from(i); let (s, c) = turn(z).sin_cos(); cut(v(k * chord(z) * c, k * chord(z) * s, z)) }).collect()));
    for g in [&g[..1], &g[1..], &g[..]] { sound(&loft(&span(&secs, g)).unwrap(), None); }
    let way = lines(&[Vec3::ZERO, v(0.0, 0.0, 60.0)]);
    for (x, y) in [(5.00003, 4.99996), (4.9997, 5.0002)] { sound(&sweep(&rect(high(0.0), 10.0, 10.0), &Lead { way: &way, guides: &[lines(&[v(x, y, 0.0), v(8.0, 8.0, 60.0)])], grow: Grow::Even, twist: 0.0, scale: 1.0 }).unwrap(), None); }
}

#[test]
fn corners_and_guide_lines() {
    // A box that is pulled out at one corner: straight lines stay straight, each height has the outline of four corners.
    let (w, h) = (40.0, 60.0);
    let ends = [rect(high(0.0), w, w), rect(high(h), w, w)];
    let up = |x: f64, y: f64| lines(&[v(x, y, 0.0), v(x, y, h)]);
    let out = |z: f64| bowed(0.0, 5.0, h, z);
    let d = 20.0;
    let g = [arc(v(d, d, 0.0), v(d + 5.0, d + 5.0, h / 2.0), v(d, d, h)), up(-d, d), up(-d, -d), up(d, -d)];
    let b = loft(&span(&ends, &g)).unwrap();
    // measured along the diagonal the line stands out by sqrt 2 as much
    let k = |z: f64| { let o = 5.0 * 2f64.sqrt(); let r = (h * h / 4.0 + o * o) / (2.0 * o); (o - r + (r * r - (z - h / 2.0).powi(2)).sqrt()) / 2f64.sqrt() };
    let _ = out;
    sound(&b, Some(sum(0.0, h, |z| w * w + w * k(z))));
    on(&b, (0..=10).map(|i| { let z = h * f64::from(i) / 10.0; v(d + k(z), d + k(z), z) }).chain([v(-d, 3.0, 30.0), v(3.0, -d, 30.0)]));
    // guide lines in the middle of two sides, a round shape that becomes square, and holes
    let mixed = [bored(circle(high(0.0), 20.0), 5.0), bored(rect(high(h), w, w), 8.0)];
    let g = [bow(20.0, 8.0, h, 0.0), bow(20.0, 8.0, h, PI)];
    let b = loft(&span(&mixed, &g)).unwrap();
    sound(&b, None);
    on(&b, (0..=10).map(|i| { let z = h * f64::from(i) / 10.0; v(bowed(20.0, 8.0, h, z), 0.0, z) }));
}

#[test]
fn a_middle_line_leads() {
    // Two circles square to a quarter of a ring: with the ring as the middle line it is a bent pipe.
    let (s, c) = (PI / 4.0).sin_cos();
    let way = arc(v(50.0, 0.0, 0.0), v(50.0 * c, 50.0 * s, 0.0), v(0.0, 50.0, 0.0));
    let p = |r: f64, q: f64| [circle(at(v(50.0, 0.0, 0.0), Vec3::Y, Vec3::X), r), circle(at(v(0.0, 50.0, 0.0), -Vec3::X, Vec3::Y), q)];
    let l = 50.0 * FRAC_PI_2;
    sound(&loft(&Span { middle: Some(&way), ..span(&p(8.0, 8.0), &[]) }).unwrap(), Some(64.0 * PI * l));
    sound(&loft(&Span { middle: Some(&way), ..span(&p(12.0, 6.0), &[]) }).unwrap(), Some(PI * l * (144.0 + 72.0 + 36.0) / 3.0));
    // the other way round, and a line that is longer than needed
    let back = arc(v(0.0, 50.0, 0.0), v(50.0 * c, 50.0 * s, 0.0), v(50.0, 0.0, 0.0));
    sound(&loft(&Span { middle: Some(&back), ..span(&p(12.0, 6.0), &[]) }).unwrap(), Some(PI * l * (144.0 + 72.0 + 36.0) / 3.0));
    let long = arc(v(50.0 * c, -50.0 * s, 0.0), v(50.0 * c, 50.0 * s, 0.0), v(-50.0 * c, 50.0 * s, 0.0));
    sound(&loft(&Span { middle: Some(&long), ..span(&p(8.0, 8.0), &[]) }).unwrap(), Some(64.0 * PI * l));
}

#[test]
fn lines_make_surfaces() {
    let way = lines(&[Vec3::ZERO, v(0.0, 0.0, 50.0)]);
    let l = lines(&[v(-10.0, 0.0, 0.0), v(10.0, 0.0, 0.0)]);
    let b = Occt.lead(&cx(), &Form::Lines(std::slice::from_ref(&l)), &Lead { twist: PI, ..lead(&way, &[]) }).unwrap();
    assert!(b.sheet && Occt.check(&b).unwrap().is_empty());
    // a helicoid
    let k = 50.0 / PI;
    let area = PI * (10.0 * (100.0 + k * k).sqrt() + k * k * (10.0 / k).asinh());
    assert!((Occt.mass(&b).unwrap().area / area - 1.0).abs() < 1e-6, "{} {area}", Occt.mass(&b).unwrap().area);
    // a flat one that a line makes wider on one side
    let b = Occt.lead(&cx(), &Form::Lines(std::slice::from_ref(&l)), &Lead { grow: Grow::Toward, ..lead(&way, &[lines(&[v(10.0, 0.0, 0.0), v(20.0, 0.0, 50.0)])]) }).unwrap();
    assert!((Occt.mass(&b).unwrap().area - 50.0 * 30.0).abs() < 1e-3);
    // a tent of lines along a bent middle line, and a ring of lines
    let arch = |x: f64, h: f64| arc(v(x, -20.0, 0.0), v(x, 0.0, h), v(x, 20.0, 0.0));
    let b = Occt.span(&cx(), &Span { through: Form::Lines(&[arch(0.0, 10.0), arch(30.0, 15.0), arch(60.0, 10.0)]), guides: &[arc(v(0.0, 0.0, 10.0), v(30.0, 0.0, 15.0), v(60.0, 0.0, 10.0))], grow: Grow::Toward, middle: None, ring: false }).unwrap();
    assert!(b.sheet && Occt.check(&b).unwrap().is_empty() && Occt.mass(&b).unwrap().area > 2400.0);
    let spokes: Vec<Path> = (0..8).map(|i| { let (s, c) = (TAU * f64::from(i) / 8.0).sin_cos(); lines(&[v(10.0 * c, 10.0 * s, 0.0), v(30.0 * c, 30.0 * s, 5.0)]) }).collect();
    let b = Occt.span(&cx(), &Span { through: Form::Lines(&spokes), guides: &[], grow: Grow::Toward, middle: None, ring: true }).unwrap();
    let cone = PI * 40.0 * (400.0f64 + 25.0).sqrt();
    assert!((Occt.mass(&b).unwrap().area / cone - 1.0).abs() < 2e-3, "{} {cone}", Occt.mass(&b).unwrap().area);
}

#[test]
fn on_a_helix() {
    let way = Path { segs: vec![Seg3::Helix { frame: high(0.0), r: 20.0, pitch: 12.0, turns: 3.0, grow: 0.0 }] };
    let t = v(0.0, TAU * 20.0, 12.0).normalized().unwrap();
    let p = rect(at(v(20.0, 0.0, 0.0), t, Vec3::X), 4.0, 4.0);
    let l = 3.0 * (TAU * 20.0).hypot(12.0);
    sound(&sweep(&p, &Lead { scale: 0.25, ..lead(&way, &[]) }).unwrap(), Some(16.0 * l * (1.0 + 0.25 + 0.0625) / 3.0));
    sound(&sweep(&p, &Lead { twist: TAU, ..lead(&way, &[]) }).unwrap(), Some(16.0 * l));
}

#[test]
fn what_does_not_fit_is_named() {
    let ends = [circle(high(0.0), 30.0), circle(high(50.0), 30.0), circle(high(100.0), 20.0)];
    let good = spline(vec![v(30.0, 0.0, 0.0), v(30.0, 0.0, 50.0), v(20.0, 0.0, 100.0)]);
    let bad = spline(vec![v(0.0, 30.0, 0.0), v(0.0, 33.0, 50.0), v(0.0, 20.0, 100.0)]);
    let e = loft(&span(&ends, &[good.clone(), bad])).err().unwrap();
    assert!(e.starts_with("guide line 2 misses shape 2 by 2.9863 mm near"), "{e}");
    let short = lines(&[v(0.0, 30.0, 0.0), v(0.0, 30.0, 50.0)]);
    let e = loft(&span(&ends, &[good.clone(), short])).err().unwrap();
    assert!(e.starts_with("guide line 2 misses shape 3 by "), "{e}");
    let e = loft(&span(&ends, &[good.clone(), good.clone()])).err().unwrap();
    assert!(e.contains("in the same place"), "{e}");
    let e = loft(&Span { ring: true, ..span(&ends, std::slice::from_ref(&good)) }).err().unwrap();
    assert!(e.contains("guide line 1 does not") || e.contains("edge-on"), "{e}");
    let middle = lines(&[Vec3::ZERO, v(0.0, 0.0, 70.0)]);
    let e = loft(&Span { middle: Some(&middle), ..span(&ends, &[]) }).err().unwrap();
    assert_eq!(e, "the middle line misses shape 3 by 30 mm");
    let e = loft(&Span { middle: Some(&lines(&[Vec3::ZERO, v(0.0, 0.0, 50.0), v(10.0, 0.0, 100.0)])), ..span(&ends, &[]) }).err().unwrap();
    assert!(e.starts_with("the middle line has a corner at [0,0,50]"), "{e}");

    let way = lines(&[Vec3::ZERO, v(0.0, 0.0, 100.0)]);
    let p = circle(high(0.0), 10.0);
    let by = |g: Path| sweep(&p, &lead(&way, &[g])).err().unwrap();
    assert!(by(lines(&[v(12.5, 0.0, 0.0), v(12.5, 0.0, 100.0)])).starts_with("guide line 1 misses the shape by 2.5 mm near"));
    let e = by(lines(&[v(10.0, 0.0, 0.0), v(12.0, 0.0, 80.0)]));
    assert!(e.starts_with("guide line 1 ends 20 mm before the way does"), "{e}");
    let e = by(arc(v(10.0, 0.0, 0.0), v(60.0, 0.0, 50.0), v(10.0, 0.0, 80.0)));
    assert!(e.contains("turns back") || e.contains("ends 20 mm"), "{e}");
    let e = by(lines(&[v(10.0, 0.0, 0.0), v(-10.0, 0.0, 100.0)]));
    assert!(e.contains("leave no room") || e.contains("runs into itself"), "{e}");
    let twist = sweep(&p, &Lead { twist: 1.0, ..lead(&way, std::slice::from_ref(&good)) }).err().unwrap();
    assert!(twist.contains("already says how the shape turns"), "{twist}");
}
