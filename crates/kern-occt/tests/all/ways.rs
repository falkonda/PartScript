//! The exact form of edges: what a drawing gets that takes them over.
use kern_math::{Frame, Transform, Vec2, Vec3};
use kern_occt::show::{Way, trace, turns, way};
use kern_occt::{Body, Occt};
use kern_script::Kernel;
use kern_script::kernel::{BoolOp, Cancel, Ctx, Nurbs, Profile, Seg2};
use std::f64::consts::{PI, TAU};

fn cx(f: u32) -> Ctx { Ctx::new(f, Cancel::default()) }
fn at(o: Vec3, z: Vec3) -> Frame { Frame::from_z(o, z).unwrap() }
fn block(f: &Frame, l: f64) -> Body { Occt.cuboid(&cx(2), &f.with_origin(f.origin() - f.x() * l - f.y() * l), Vec3::new(2.0 * l, 2.0 * l, 2.0 * l)).unwrap() }
fn common(a: &Body, b: &Body) -> Body { Occt.boolean(&cx(3), BoolOp::Intersection, &[a], &[b]).unwrap().remove(0) }

fn on(w: &Way, t: f64) -> Vec3 {
    match w {
        Way::Straight { a, b } => *a + (*b - *a) * t,
        Way::Round { c, u, v, sweep } => { let (s, k) = (sweep * t).sin_cos(); *c + *u * k + *v * s }
        Way::Free { curve, .. } => { let (lo, hi) = curve.domain(); curve.at(lo + (hi - lo) * t) }
    }
}
/// How far a place is from a curve.
fn off(w: &Way, p: Vec3) -> f64 {
    const N: usize = 800;
    let d = |t: f64| on(w, t.clamp(0.0, 1.0)).dist(p);
    let i = (0..=N).min_by(|i, j| d(*i as f64 / N as f64).total_cmp(&d(*j as f64 / N as f64))).unwrap() as f64;
    let (mut lo, mut hi) = ((i - 1.0) / N as f64, (i + 1.0) / N as f64);
    for _ in 0..80 { let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0); if d(a) < d(b) { hi = b } else { lo = a } }
    d((lo + hi) / 2.0)
}
/// Every edge has a form, which goes from the first to the last place of it and through all others. Gives the forms.
fn all(b: &Body) -> Vec<Way> {
    (0..Occt.edges(b).unwrap().len()).map(|i| {
        let (p, w) = (trace(b, i), way(b, i, 1e-5).unwrap_or_else(|| panic!("edge {i} has no form")));
        let size = p.iter().fold(1.0, |m: f64, p| m.max(p.norm()));
        assert!(on(&w, 0.0).dist(p[0]) < 1e-9 * size && on(&w, 1.0).dist(p[p.len() - 1]) < 1e-9 * size, "the ends of edge {i}: {w:?}");
        let allowed = if matches!(w, Way::Straight { .. }) { 1e-7 } else if matches!(w, Way::Free { exact: false, .. }) { 1e-5 } else { 1e-8 * size };
        for q in &p { assert!(off(&w, *q) < allowed, "edge {i} is {} away: {w:?}", off(&w, *q)); }
        if let Way::Free { curve, .. } = &w { assert_eq!(curve.wrong(), None); }
        w
    }).collect()
}
fn free(l: &[Way]) -> Vec<&Nurbs<Vec3>> { l.iter().filter_map(|w| if let Way::Free { curve, exact: true } = w { Some(curve) } else { None }).collect() }

#[test]
fn a_cone_cut_by_planes_gives_every_conic() {
    // the tip is at 40, and the wall falls by 2 for each 1 outwards
    let cone = Occt.cone(&cx(1), &Frame::WORLD, 20.0, 0.0, 40.0).unwrap();
    let on_cone = |p: Vec3| ((p.x * p.x + p.y * p.y).sqrt() - (40.0 - p.z) / 2.0).abs();
    let check = |n: Vec3, o: Vec3| -> Vec<Way> {
        let n = n.normalized().unwrap();
        let b = common(&cone, &block(&at(o, n), 100.0));
        all(&b).into_iter().filter(|w| (0..=20).all(|i| (on(w, i as f64 / 20.0) - o).dot(n).abs() < 1e-7) && !matches!(w, Way::Straight { .. }))
            .inspect(|w| for i in 0..=200 { let p = on(w, i as f64 / 200.0); assert!(on_cone(p) < 1e-7, "{} beside the cone: {w:?}", on_cone(p)); }).collect()
    };
    // flat: a circle. A little tilted: an ellipse
    for (n, r) in [(Vec3::Z, 1.0), (Vec3::new(0.5, 0.2, 1.0), 0.8)] {
        let l = check(n, Vec3::new(0.0, 0.0, 15.0));
        let [Way::Round { u, v, sweep, .. }] = l[..] else { panic!("{l:?}") };
        let k = u.norm().min(v.norm()) / u.norm().max(v.norm());
        assert!((sweep - TAU).abs() < 1e-9 && (if r == 1.0 { k > 1.0 - 1e-9 } else { k < 0.99 }), "{k}");
    }
    // as steep as the wall: a parabola, which is a polynomial. Steeper: a hyperbola, with a weight above 1
    let l = check(Vec3::new(2.0, 0.0, 1.0), Vec3::new(5.0, 0.0, 0.0));
    assert!(!l.is_empty() && l.iter().all(|w| matches!(w, Way::Free { curve, exact: true } if curve.degree == 2 && curve.weights.is_empty())), "{l:?}");
    let l = check(Vec3::X, Vec3::new(5.0, 0.0, 0.0));
    assert!(!l.is_empty() && l.iter().all(|w| matches!(w, Way::Free { curve, exact: true } if curve.degree == 2 && curve.weights.get(1).is_some_and(|w| *w > 1.0))), "{l:?}");
}

#[test]
fn splines_keep_their_poles_wherever_the_part_goes() {
    let c = Nurbs { degree: 3, knots: vec![0., 0., 0., 0., 1., 2., 2., 2., 2.], poles: [(0., 0.), (10., 25.), (30., -5.), (45., 20.), (60., 0.)].map(|p| Vec2::new(p.0, p.1)).to_vec(), weights: vec![1., 2., 1., 0.7, 1.] };
    let f = Profile { frame: Frame::WORLD, outer: vec![Seg2::Nurbs(c.clone()), Seg2::Line { a: Vec2::new(60., 0.), b: Vec2::new(60., 40.) }, Seg2::Line { a: Vec2::new(60., 40.), b: Vec2::new(0., 40.) }, Seg2::Line { a: Vec2::new(0., 40.), b: Vec2::ZERO }], holes: vec![] };
    let b = Occt.extrude(&cx(1), &f, Vec3::Z * 5.0).unwrap();
    let l = all(&b);
    assert_eq!(free(&l).len(), 2);
    for q in free(&l) {
        assert!(q.degree == 3 && q.poles.len() == 5 && q.weights.len() == 5, "{q:?}");
        let turned = q.poles[0].x > 1.0;
        for (i, p) in q.poles.iter().enumerate() { let o = c.poles[if turned { 4 - i } else { i }]; assert!(Vec2::new(p.x, p.y).dist(o) < 1e-9); }
    }
    let t = Transform::rotation(Vec3::new(5.0, -7.0, 3.0), Vec3::new(1.0, 2.0, 0.5), 0.8).unwrap();
    let m = Occt.transform(&cx(2), &b, &t, &[(1, 2)]).unwrap();
    for (a, b) in l.iter().zip(all(&m)) { for i in 0..=10 { let s = i as f64 / 10.0; assert!(t.point(on(a, s)).dist(on(&b, s)) < 1e-9); } }
    // a piece of it is a piece of the same curve
    let half = common(&b, &block(&at(Vec3::new(22.0, 0.0, 0.0), Vec3::X), 100.0));
    let q = all(&half);
    assert_eq!(free(&q).len(), 2);
    let whole = l.iter().find(|w| matches!(w, Way::Free { curve, .. } if curve.poles[0].z < 1e-9)).unwrap();
    for w in &q { if let Way::Free { curve, exact } = w && curve.poles[0].z < 1e-9 { assert!(*exact); for i in 0..=50 { assert!(off(whole, on(w, i as f64 / 50.0)) < 1e-8); } } }
}

#[test]
fn walls_that_cross_and_rounds() {
    let count = |name: &str, b: &Body| {
        let l = all(b);
        let most = l.iter().map(|w| if let Way::Free { curve, .. } = w { curve.poles.len() } else { 0 }).max().unwrap();
        println!("{name}: {} free edges, {} of them exact, at most {most} poles", l.iter().filter(|w| matches!(w, Way::Free { .. })).count(), free(&l).len());
        l
    };
    let a = Occt.cylinder(&cx(1), &at(Vec3::new(0.0, 0.0, -30.0), Vec3::Z), 10.0, 60.0).unwrap();
    let b = Occt.cylinder(&cx(2), &at(Vec3::new(-30.0, 2.0, 0.0), Vec3::X), 6.0, 60.0).unwrap();
    let cross = Occt.boolean(&cx(3), BoolOp::Union, &[&a], &[&b]).unwrap().remove(0);
    let l = count("crossing cylinders", &cross);
    let mut some = 0;
    for w in &l { if let Way::Free { .. } = w { some += 1; for i in 0..=100 { let p = on(w, i as f64 / 100.0); assert!((p.x.hypot(p.y) - 10.0).abs() < 1.1e-5 && ((p.y - 2.0).hypot(p.z) - 6.0).abs() < 1.1e-5); } } }
    assert!(some >= 2);
    let edges: Vec<(usize, f64)> = (0..Occt.edges(&cross).unwrap().len()).filter(|i| matches!(l[*i], Way::Free { .. })).map(|i| (i, 1.0)).collect();
    count("rounded crossing", &Occt.fillet(&cx(4), &cross, &edges).unwrap());
    let q = Occt.cuboid(&cx(1), &Frame::WORLD, Vec3::new(30.0, 20.0, 10.0)).unwrap();
    count("rounded block", &Occt.fillet(&cx(2), &q, &(0..12).map(|i| (i, 2.0)).collect::<Vec<_>>()).unwrap());
    let ball = Occt.sphere(&cx(5), &at(Vec3::new(8.0, 0.0, 0.0), Vec3::Z), 9.0).unwrap();
    count("ball and cylinder", &Occt.boolean(&cx(6), BoolOp::Union, &[&a], &[&ball]).unwrap().remove(0));
    assert!(way(&q, 99, 1e-6).is_none());
    // a wall cut at an angle is an ellipse, all the way round and in part
    let cut = common(&a, &block(&at(Vec3::ZERO, Vec3::new(1.0, 0.0, 1.0)), 100.0));
    let l = count("tilted cut", &cut);
    assert!(l.iter().any(|w| matches!(w, Way::Round { u, v, sweep, .. } if (sweep - TAU).abs() < 1e-9 && (u.cross(*v).norm() - 100.0 * 2f64.sqrt()).abs() < 1e-6)), "{l:?}");
    let part = common(&cut, &block(&at(Vec3::ZERO, Vec3::Y), 100.0));
    // (the seam of the wall lies in the middle)
    assert_eq!(2, all(&part).iter().filter(|w| matches!(w, Way::Round { u, v, sweep, .. } if (sweep - PI / 2.0).abs() < 1e-6 && (u.cross(*v).norm() - 100.0 * 2f64.sqrt()).abs() < 1e-6)).count());
}

/// A spline that goes through very many places is not handed on like that, and what is left has not lost its corners.
#[test]
fn few_poles_for_what_walls_leave() {
    let a = Occt.cylinder(&cx(1), &at(Vec3::new(0.0, 0.0, -30.0), Vec3::Z), 10.0, 60.0).unwrap();
    for (r, y) in [(6.0, 0.0), (9.99, 0.0), (6.0, 7.0), (9.0, 1.2), (1.0, 5.0)] {
        let b = Occt.cylinder(&cx(2), &at(Vec3::new(-30.0, y, 0.0), Vec3::X), r, 60.0).unwrap();
        let l = all(&Occt.boolean(&cx(3), BoolOp::Difference, &[&a], &[&b]).unwrap().remove(0));
        let mut n = 0;
        for w in &l { if let Way::Free { curve, .. } = w {
            n += 1;
            assert!(curve.poles.len() < if r > 9.9 { 200 } else { 90 }, "{} poles", curve.poles.len());
            for i in 0..=500 { let p = on(w, i as f64 / 500.0); assert!((p.x.hypot(p.y) - 10.0).abs() < 1.1e-5 && ((p.y - y).hypot(p.z) - r).abs() < 1.1e-5, "{p:?} for {r} at {y}"); }
        } }
        assert!(n > 0);
    }
}

/// How the faces of an edge turn, on straight and round walls, outside and inside, and where it changes along the edge.
#[test]
fn how_faces_turn_at_an_edge() {
    let is = |b: &Body, want: f64, n: usize| {
        let l: Vec<_> = (0..Occt.edges(b).unwrap().len()).map(|i| turns(b, i).unwrap()).collect();
        assert!(l.iter().all(|t| t.len() == 9));
        assert_eq!(l.iter().filter(|t| t.iter().all(|t| (t - want.to_radians()).abs() < 1e-6)).count(), n, "{want}: {l:?}");
    };
    let q = Occt.cuboid(&cx(1), &Frame::WORLD, Vec3::new(30.0, 20.0, 10.0)).unwrap();
    is(&q, 90.0, 12);
    let pipe = Occt.cylinder(&cx(2), &at(Vec3::new(15.0, 10.0, 10.0), Vec3::Z), 4.0, 9.0).unwrap();
    // a boss on the block has one more edge inside, and both of its own are square
    is(&Occt.boolean(&cx(3), BoolOp::Union, &[&q], &[&pipe]).unwrap()[0], 90.0, 14);
    // the wall of this cone leans by atan(1/2)
    let lean = 0.5f64.atan().to_degrees();
    let cone = Occt.cone(&cx(1), &Frame::WORLD, 20.0, 10.0, 20.0).unwrap();
    is(&cone, 90.0 + lean, 1);
    is(&cone, 90.0 - lean, 1);
    // cut at an angle the wall of a pipe meets the plane differently all around
    let a = Occt.cylinder(&cx(1), &at(Vec3::new(0.0, 0.0, -30.0), Vec3::Z), 10.0, 60.0).unwrap();
    let cut = common(&a, &block(&at(Vec3::ZERO, Vec3::new(1.0, 0.0, 1.0)), 100.0));
    assert!((0..Occt.edges(&cut).unwrap().len()).filter_map(|i| turns(&cut, i)).any(|t| { let (lo, hi) = t.iter().fold((9.0f64, 0.0f64), |b, v| (b.0.min(*v), b.1.max(*v))); hi - lo > 1.0 }));
    assert!(turns(&q, 99).is_none());
}
