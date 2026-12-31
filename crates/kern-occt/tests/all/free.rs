//! Sides that are parts of ellipses and exact free curves, given to the kernel directly.
use crate::common::near;
use kern_math::{Frame, Vec2, Vec3};
use kern_occt::{Body, Occt};
use kern_script::Kernel;
use kern_script::kernel::{BoolOp, Cancel, Ctx, Format, Nurbs, Part, Path, Profile, Seg2, Seg3};
use std::f64::consts::PI;

fn cx(f: u32) -> Ctx { Ctx::new(f, Cancel::default()) }
fn p(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
fn flat(outer: Vec<Seg2>, holes: Vec<Vec<Seg2>>) -> Profile { Profile { frame: Frame::WORLD, outer, holes } }
fn up(f: &Profile, h: f64) -> Body { let b = Occt.extrude(&cx(1), f, Vec3::Z * h).unwrap(); sound(&b); b }
#[track_caller]
fn sound(b: &Body) { assert_eq!(Occt.check(b).unwrap(), Vec::<String>::new()); }
#[track_caller]
fn volume(b: &Body, v: f64, rel: f64) { sound(b); near(Occt.mass(b).unwrap().volume, v, rel, "volume"); }
/// Written as STEP and read again it is the same.
fn kept(b: &Body) {
    let bytes = Occt.write(&cx(9), Format::Step, &[Part { name: "part", bodies: std::slice::from_ref(b) }]).unwrap();
    let r = Occt.read(&cx(10), &bytes).unwrap();
    assert_eq!(r.len(), 1);
    volume(&r[0], Occt.mass(b).unwrap().volume, 1e-9);
    assert_eq!(Occt.faces(&r[0]).unwrap().len(), Occt.faces(b).unwrap().len());
}
/// A quarter of a circle about the origin, exact.
fn quarter(r: f64) -> Nurbs<Vec2> { Nurbs { degree: 2, knots: vec![0., 0., 0., 1., 1., 1.], poles: vec![p(r, 0.), p(r, r), p(0., r)], weights: vec![1., 0.5f64.sqrt(), 1.] } }
/// A closed drop with a point at the origin.
fn drop() -> Nurbs<Vec2> { Nurbs { degree: 3, knots: vec![0., 0., 0., 0., 1., 2., 3., 3., 3., 3.], poles: vec![p(0., 0.), p(20., -4.), p(40., -16.), p(40., 16.), p(20., 4.), p(0., 0.)], weights: vec![] } }

#[test]
fn half_an_ellipse() {
    for (u, v) in [(p(30., 0.), p(0., 10.)), (p(10., 0.), p(0., 30.)), (p(20., 0.), p(0., 20.))] {
        let half = flat(vec![Seg2::EllipseArc { a: u, b: -u, center: Vec2::ZERO, u, v }, Seg2::Line { a: -u, b: u }], vec![]);
        let area = PI * u.norm() * v.norm() / 2.0;
        let b = up(&half, 5.0);
        volume(&b, area * 5.0, 1e-9);
        assert_eq!(Occt.faces(&b).unwrap().len(), 4);
        kept(&b);
        // Turned about its straight side.
        volume(&Occt.revolve(&cx(2), &half, Vec3::ZERO, Vec3::X, 2.0 * PI).unwrap(), 4.0 / 3.0 * PI * u.norm() * v.norm().powi(2), 1e-6);
        // As a hole of two parts it runs the other way round.
        let (a, c) = (p(0., v.y), p(0., -v.y));
        let hole = vec![Seg2::EllipseArc { a, b: c, center: Vec2::ZERO, u, v: -v }, Seg2::EllipseArc { a: c, b: a, center: Vec2::ZERO, u, v: -v }];
        let q = [p(-40., -40.), p(40., -40.), p(40., 40.), p(-40., 40.)];
        let plate = flat((0..4).map(|i| Seg2::Line { a: q[i], b: q[(i + 1) % 4] }).collect(), vec![hole]);
        volume(&up(&plate, 2.0), 2.0 * (6400.0 - 2.0 * area), 1e-9);
    }
}

#[test]
fn free_curves_are_exact() {
    let f = flat(vec![Seg2::Nurbs(quarter(20.0)), Seg2::Line { a: p(0., 20.), b: p(0., 0.) }, Seg2::Line { a: p(0., 0.), b: p(20., 0.) }], vec![]);
    let b = up(&f, 7.0);
    volume(&b, PI * 100.0 * 7.0, 1e-9);
    kept(&b);
    volume(&Occt.revolve(&cx(2), &f, Vec3::ZERO, Vec3::Y, 2.0 * PI).unwrap(), 2.0 / 3.0 * PI * 8000.0, 1e-6);
}

#[test]
fn work_on_a_free_body() {
    let d = drop();
    let area: f64 = d.points(4000).windows(2).map(|w| w[0].cross(w[1]) / 2.0).sum();
    let b = up(&flat(vec![Seg2::Nurbs(d.clone())], vec![]), 10.0);
    volume(&b, area * 10.0, 1e-6);
    kept(&b);
    // A hole through it, a round along the top and a hollow inside.
    let pin = Occt.cylinder(&cx(3), &Frame::WORLD.with_origin(Vec3::new(30., 0., -1.)), 3.0, 12.0).unwrap();
    let cut = Occt.boolean(&cx(4), BoolOp::Difference, &[&b], &[&pin]).unwrap();
    volume(&cut[0], area * 10.0 - PI * 90.0, 1e-6);
    let top = |b: &Body| Occt.edges(b).unwrap().iter().position(|e| (e.mid.z - 10.0).abs() < 1e-6 && !e.inner).unwrap();
    let soft = up(&flat(vec![Seg2::Nurbs(Nurbs { degree: 3, knots: vec![0., 0., 0., 0., 1., 2., 3., 3., 3., 3.], poles: vec![p(0., 0.), p(0., -10.), p(40., -16.), p(40., 16.), p(0., 10.), p(0., 0.)], weights: vec![] })], vec![]), 10.0);
    let r = Occt.fillet(&cx(7), &soft, &[(top(&soft), 2.0)]).unwrap();
    sound(&r);
    let round = Occt.fillet(&cx(5), &cut[0], &[(top(&cut[0]), 0.5)]).unwrap();
    sound(&round);
    assert!(Occt.mass(&round).unwrap().volume < Occt.mass(&cut[0]).unwrap().volume);
    let lid = Occt.faces(&b).unwrap().iter().position(|f| (f.mid.z - 10.0).abs() < 1e-6).unwrap();
    let cup = Occt.shell(&cx(6), &b, &[lid], 0.6).unwrap();
    sound(&cup);
}

#[test]
fn along_a_free_curve() {
    let path = Path { segs: vec![Seg3::Nurbs(quarter(20.0).map(|p| Vec3::new(p.x, 0.0, p.y)))] };
    let ring = Profile { frame: Frame::new(Vec3::new(20., 0., 0.), Vec3::Z, Vec3::X).unwrap(), outer: vec![Seg2::Circle { center: Vec2::ZERO, r: 3.0, ccw: true }], holes: vec![] };
    let b = Occt.sweep(&cx(1), &ring, &path).unwrap();
    volume(&b, PI * 9.0 * PI * 10.0, 1e-5);
}

#[test]
fn what_is_wrong_is_told() {
    let c = Nurbs { degree: 2, knots: vec![0., 0., 0., 1., 1., 1., 2., 2., 2.], poles: vec![p(20., 0.), p(20., 5.), p(18., 9.), p(15., 15.), p(9., 18.), p(0., 20.)], weights: vec![] };
    let f = flat(vec![Seg2::Nurbs(c), Seg2::Line { a: p(0., 20.), b: p(0., 0.) }, Seg2::Line { a: p(0., 0.), b: p(20., 0.) }], vec![]);
    assert_eq!(Occt.extrude(&cx(1), &f, Vec3::Z).err().unwrap().message, "a knot is repeated more often than the degree");
    let eight = Nurbs { degree: 3, knots: vec![0., 0., 0., 0., 1., 1., 1., 1.], poles: vec![p(0., 0.), p(40., 30.), p(40., -30.), p(0., 0.1)], weights: vec![] };
    let f = flat(vec![Seg2::Nurbs(eight), Seg2::Line { a: p(0., 0.1), b: p(-5., 5.) }, Seg2::Line { a: p(-5., 5.), b: p(0., 0.) }], vec![]);
    assert!(Occt.extrude(&cx(1), &f, Vec3::Z).err().unwrap().message.contains("crosses"));
}

#[test]
fn written_in_the_language() {
    use crate::common::mass;
    // A quarter of a circle by its poles, half an ellipse, and both as ways to sweep along.
    near(mass("b=poly([0,0],[20,0],nurbs([20,20],[0,20],degree=2,knots=[0,0,0,1,1,1],weights=[1,0.7071067811865476,1])).extrude(7)").volume, PI * 700.0, 1e-9, "quarter");
    near(mass("b=poly([30,0],ellipse_arc([0,0],[30,0],[0,10],[-30,0])).extrude(5)").volume, PI * 750.0, 1e-9, "half");
    near(mass("b=poly([30,0],ellipse_arc([0,0],[30,0],[0,-10],[-30,0]),ellipse_arc([0,0],[30,0],[0,-10],[30,0])).extrude(5)").volume, PI * 1500.0, 1e-9, "both halves");
    near(mass("b=circle(2).sweep(path([20,0,0],ellipse_arc([0,0,0],[20,0,0],[0,0,20],[-20,0,0])))").volume, 4.0 * PI * PI * 20.0, 1e-5, "half ring");
    // Without knots the poles are spread evenly.
    near(mass("b=poly([0,0],nurbs([20,-4],[40,-16],[40,16],[20,4],[0,0])).extrude(1)").volume, mass("b=poly([0,0],nurbs([20,-4],[40,-16],[40,16],[20,4],[0,0],knots=[0,0,0,0,1,2,3,3,3,3])).extrude(1)").volume, 1e-12, "even");
}

#[test]
fn a_spline_as_a_curve() {
    let q = [p(0., 0.), p(10., 5.), p(20., -3.), p(30., 0.)];
    let c = kern_occt::through(&q.map(|p| Vec3::new(p.x, p.y, 0.0))).unwrap().map(|p| Vec2::new(p.x, p.y));
    assert_eq!((c.wrong(), c.ends()), (None, (q[0], q[3])));
    let base = [Seg2::Line { a: q[3], b: p(15., 40.) }, Seg2::Line { a: p(15., 40.), b: q[0] }];
    let area = |s: Seg2| Occt.mass(&up(&flat(std::iter::once(s).chain(base.clone()).collect(), vec![]), 1.0)).unwrap().volume;
    near(area(Seg2::Nurbs(c)), area(Seg2::Spline(q.to_vec())), 1e-10, "area");
}

/// Conics from nearly the straight way to nearly the corner itself: the weight of the corner runs from a hundredth to a hundred.
#[test]
fn strong_weights() {
    let mut bad = vec![];
    for r in [0.01, 0.05, 0.2, 0.5, 0.7, 0.8, 0.9, 0.95, 0.98, 0.99] {
        let w = r / (1.0 - r);
        let c = Nurbs { degree: 2, knots: vec![0., 0., 0., 1., 1., 1.], poles: vec![p(20., 0.), p(20., 20.), p(0., 20.)], weights: vec![1., w, 1.] };
        // the area about the origin, by many narrow triangles
        let at = |t: f64| { let (a, b, d) = ((1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t) * w, t * t); p(20.0 * (a + b), 20.0 * (b + d)) * (1.0 / (a + b + d)) };
        let sum = |n: u32| (0..n).map(|i| at(f64::from(i) / f64::from(n)).cross(at(f64::from(i + 1) / f64::from(n))) * 0.5).sum::<f64>();
        let area = (4.0 * sum(200_000) - sum(100_000)) / 3.0;
        match Occt.extrude(&cx(1), &flat(vec![Seg2::Nurbs(c), Seg2::Line { a: p(0., 20.), b: p(0., 0.) }, Seg2::Line { a: p(0., 0.), b: p(20., 0.) }], vec![]), Vec3::Z * 10.0) {
            Ok(b) => { let v = Occt.mass(&b).unwrap().volume; sound(&b); if (v / (area * 10.0) - 1.0).abs() > 1e-9 { bad.push(format!("{r}: {:e}", v / (area * 10.0) - 1.0)); } }
            Err(e) => bad.push(format!("{r}: {}", e.message)),
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}

/// Whole curves that come back to where they began, on a round face: a drop cut out of a lying cylinder and out of a ball.
#[test]
fn a_drop_on_a_round_face() {
    // one of three pieces, and one in a single piece, whose ends alone say nothing about it
    for d in [drop(), Nurbs { degree: 3, knots: vec![0., 0., 0., 0., 1., 1., 1., 1.], poles: vec![p(0., 0.), p(50., -30.), p(50., 30.), p(0., 0.)], weights: vec![] }] {
    let (n, r, end) = (d.degree, 60.0f64, d.knots[d.knots.len() - 1]);
    // By Green's theorem along the drop, whose pieces are polynomials: x and x' at a parameter by de Boor.
    let at = |t: f64| -> (Vec2, Vec2) {
        let k = (n..d.poles.len()).rev().find(|k| d.knots[*k] <= t).unwrap();
        let (mut q, mut s): (Vec<Vec2>, Vec<Vec2>) = ((0..=n).map(|i| d.poles[k - n + i]).collect(), vec![Vec2::ZERO; n + 1]);
        for j in 1..=n { for i in (j..=n).rev() {
            let (a, b) = (d.knots[i + k - n], d.knots[i + 1 + k - j]);
            let w = (t - a) / (b - a);
            s[i] = s[i - 1] * (1.0 - w) + s[i] * w + (q[i] - q[i - 1]) * (1.0 / (b - a));
            q[i] = q[i - 1] * (1.0 - w) + q[i] * w;
        } }
        (q[n], s[n])
    };
    let around = |f: &dyn Fn(Vec2) -> f64| -> f64 {
        let m = 400;
        (0..3 * m).flat_map(|i| crate::common::GAUSS.map(|(x, w)| (end * (i as f64 + x) / (3 * m) as f64, end * w / (3 * m) as f64))).map(|(t, w)| { let (p, v) = at(t); f(p) * v.y * w }).sum::<f64>().abs()
    };
    let prism = up(&flat(vec![Seg2::Nurbs(d.clone())], vec![]), 100.0);
    let cut = |b: &Body| { let v = Occt.boolean(&cx(5), BoolOp::Intersection, &[b], &[&prism]).unwrap(); assert_eq!(v.len(), 1); v.into_iter().next().unwrap() };
    // the height over the drop is that of the cylinder at y, whatever x is
    let lying = Occt.cylinder(&cx(2), &Frame::new(Vec3::X * -100.0, Vec3::X, Vec3::Y).unwrap(), r, 200.0).unwrap();
    let want = around(&|p| p.x * (r * r - p.y * p.y).sqrt());
    let b = cut(&lying);
    volume(&b, want, 1e-7);
    // the integral of the height of a ball along x, from the plane through its middle
    let ball = Occt.sphere(&cx(3), &Frame::WORLD, r).unwrap();
    let want = around(&|p| { let c = r * r - p.y * p.y; 0.5 * (p.x * (c - p.x * p.x).sqrt() + c * (p.x / c.sqrt()).asin()) });
    let c = cut(&ball);
    volume(&c, want, 1e-7);
    }
}

/// A way through very many places is followed as well as one through a few: as a wire and as a tube.
#[test]
fn along_a_way_with_many_places() {
    let at = |t: f64| Vec3::new(t * 12.0, 10.0 * t.sin(), 4.0 * (t * 0.7).cos());
    let n = 160;
    let places: Vec<Vec3> = (0..=n).map(|i| at(4.0 * PI * i as f64 / n as f64)).collect();
    let long: f64 = (0..200_000).map(|i| at(4.0 * PI * i as f64 / 2e5).dist(at(4.0 * PI * (i + 1) as f64 / 2e5))).sum();
    let way = (places[1] - places[0]).normalized().unwrap();
    let frame = Frame::new(places[0], way, way.cross(Vec3::Z)).unwrap();
    let circle = |r: f64, ccw: bool| vec![Seg2::Circle { center: Vec2::ZERO, r, ccw }];
    let path = Path { segs: vec![Seg3::Through(places)] };
    // a hole runs the other way round
    for (hole, area) in [(vec![], PI), (vec![circle(0.6, false)], 0.64 * PI)] {
        let b = Occt.sweep(&cx(1), &Profile { frame, outer: circle(1.0, true), holes: hole }, &path).unwrap();
        volume(&b, area * long, 1e-5);
    }
}

/// A thick one round many tight bends: a coil that lies around half a ring.
#[test]
fn thick_along_a_coil() {
    let at = |t: f64| { let r = 30.0 + 5.0 * (12.0 * t).cos(); Vec3::new(r * t.cos(), r * t.sin(), 5.0 * (12.0 * t).sin()) };
    let n = 270;
    let places: Vec<Vec3> = (0..=n).map(|i| at(PI * i as f64 / n as f64)).collect();
    let long: f64 = (0..200_000).map(|i| at(PI * i as f64 / 2e5).dist(at(PI * (i + 1) as f64 / 2e5))).sum();
    let way = (places[1] - places[0]).normalized().unwrap();
    let frame = Frame::new(places[0], way, way.cross(Vec3::X)).unwrap();
    let b = Occt.sweep(&cx(1), &Profile { frame, outer: vec![Seg2::Circle { center: Vec2::ZERO, r: 3.0, ccw: true }], holes: vec![] }, &Path { segs: vec![Seg3::Through(places)] }).unwrap();
    volume(&b, 9.0 * PI * long, 1e-5);
    // With a frame that is hardly worked out, the surface had three times as many pieces as it needs.
    let pieces: usize = b.parts.faces.iter().filter_map(|f| if let occt_geom::Surface::BSpline(s) = &*occt_topo::brep::tool::surface(f).0? { Some(s.v_knots().len()) } else { None }).sum();
    assert!(pieces < 7 * n, "{pieces}");
    let block = Occt.cuboid(&cx(2), &Frame::WORLD, Vec3::new(50.0, 6.0, 4.0)).unwrap();
    let whole = Occt.boolean(&cx(3), BoolOp::Union, &[&b], &[&block]).unwrap();
    let both = Occt.boolean(&cx(3), BoolOp::Intersection, &[&b], &[&block]).unwrap();
    let sum = |l: &[Body]| l.iter().map(|b| { sound(b); Occt.mass(b).unwrap().volume }).sum::<f64>();
    near(sum(&whole) + sum(&both), Occt.mass(&b).unwrap().volume + 1200.0, 1e-6, "with a block");
}

/// A wire around a ring, as a closed curve that goes on without a kink where it meets itself.
#[test]
fn along_a_coil_that_closes() {
    const N: usize = 160;
    let at = |i: usize| { let t = std::f64::consts::TAU * (i % N) as f64 / N as f64; let r = 40.0 + 12.0 * (8.0 * t).cos(); Vec3::new(r * t.cos(), r * t.sin(), 12.0 * (8.0 * t).sin()) };
    // an even cubic one with these poles, span by span
    let mut poles = vec![(at(0) + at(1) * 4.0 + at(2)) / 6.0];
    for i in 0..N { let (a, b, c) = (at(i + 1), at(i + 2), at(i + 3)); poles.extend([(a * 2.0 + b) / 3.0, (a + b * 2.0) / 3.0, (a + b * 4.0 + c) / 6.0]); }
    *poles.last_mut().unwrap() = poles[0];
    let part = |i: usize, j: usize| {
        let knots = [i as f64; 3].into_iter().chain((i..=j).map(|k| k as f64)).chain([j as f64; 3]).collect();
        Seg3::Nurbs(Nurbs { degree: 3, knots, poles: poles[3 * i..3 * i + 2].iter().copied().chain((i + 2..=j).map(at)).chain(poles[3 * j - 1..=3 * j].iter().copied()).collect(), weights: vec![] })
    };
    let d = (poles[1] - poles[0]).normalized().unwrap();
    let wire = Profile { frame: Frame::from_z(poles[0], d).unwrap(), outer: vec![Seg2::Circle { center: Vec2::ZERO, r: 3.0, ccw: true }], holes: vec![] };
    let begun = std::time::Instant::now();
    let b = Occt.sweep(&cx(1), &wire, &Path { segs: vec![part(0, N / 2), part(N / 2, N)] }).unwrap();
    println!("{:?}", begun.elapsed());
    sound(&b);
    let bezier = |p: &[Vec3], t: f64| { let s = 1.0 - t; p[0] * (s * s * s) + p[1] * (3.0 * s * s * t) + p[2] * (3.0 * s * t * t) + p[3] * (t * t * t) };
    let long: f64 = (0..N).map(|i| (0..200).map(|k| bezier(&poles[3 * i..3 * i + 4], k as f64 / 200.0).dist(bezier(&poles[3 * i..3 * i + 4], (k + 1) as f64 / 200.0))).sum::<f64>()).sum();
    volume(&b, PI * 9.0 * long, 1e-4);
    assert!(b.parts.faces.len() <= 2, "{}", b.parts.faces.len());
}
