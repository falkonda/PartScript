//! The tools on shapes whose right answer is known.
use kern_math::{Transform, Vec3};
use kern_mesh::*;
use std::f64::consts::{PI, TAU};

struct Dice(u64);
impl Dice {
    fn roll(&mut self) -> f64 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 >> 11) as f64 / (1u64 << 53) as f64 }
    fn between(&mut self, a: f64, b: f64) -> f64 { a + (b - a) * self.roll() }
    fn way(&mut self) -> Vec3 { loop { let v = Vec3::new(self.between(-1.0, 1.0), self.between(-1.0, 1.0), self.between(-1.0, 1.0)); if v.norm() < 1.0 && let Some(v) = v.normalized() { return v; } } }
}
fn block(x: f64, y: f64, z: f64) -> Mesh {
    let p = (0..8).map(|i| Vec3::new(if i & 1 == 0 { -x } else { x } / 2.0, if i & 2 == 0 { -y } else { y } / 2.0, if i & 4 == 0 { -z } else { z } / 2.0)).collect();
    Mesh::new(p, vec![[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]])
}
/// A ball of 4 n (n - 1) triangles, with waves of a height.
fn ball(n: usize, r: f64, wave: f64) -> Mesh {
    let w = 2 * n;
    let mut p = vec![Vec3::Z * r];
    let mut t = vec![];
    for i in 1..n { for j in 0..w { let (b, a) = (PI * i as f64 / n as f64, TAU * j as f64 / w as f64); p.push(Vec3::new(b.sin() * a.cos(), b.sin() * a.sin(), b.cos()) * (r + wave * (7.0 * a).sin() * (6.0 * b).sin())); } }
    p.push(Vec3::Z * -r);
    let at = |i: usize, j: usize| (1 + (i - 1) * w + j % w) as u32;
    let end = p.len() as u32 - 1;
    for j in 0..w { t.push([0, at(1, j), at(1, j + 1)]); t.push([at(n - 1, j + 1), at(n - 1, j), end]); }
    for i in 1..n - 1 { for j in 0..w { t.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]); t.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]); } }
    Mesh::new(p, t)
}
fn ring(big: f64, small: f64, n: usize, k: usize) -> Mesh {
    let (mut p, mut t) = (vec![], vec![]);
    for i in 0..n { for j in 0..k {
        let (a, b) = (TAU * i as f64 / n as f64, TAU * j as f64 / k as f64);
        let r = big + small * b.cos();
        p.push(Vec3::new(r * a.cos(), r * a.sin(), small * b.sin()));
        let at = |i: usize, j: usize| ((i % n) * k + j % k) as u32;
        t.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]); t.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
    } }
    Mesh::new(p, t)
}
fn fine(m: &Mesh) { let r = check(m, &never).unwrap(); assert!(r.fine(), "{:?} of {} triangles", r.words(), r.triangles); }
fn near(a: f64, b: f64, by: f64) { assert!((a - b).abs() <= by * a.abs().max(b.abs()).max(1e-9), "{a} is not {b}"); }

/// Any shape against any other one, in any place: 334 pairs, each joined, cut and shared, so 1,002 results. How much they hold fits together,
/// and with what is counted at random places.
#[test] fn a_thousand_cuts_and_joins_hold_what_they_should() {
    let mut d = Dice(20_261_231);
    let (mut worst, mut touching) = (0.0f64, 0);
    for round in 0..334 {
        let mut one = || {
            let m = match (d.roll() * 4.0) as u32 { 0 => block(d.between(8.0, 30.0), d.between(8.0, 30.0), d.between(8.0, 30.0)), 1 => ball(6 + (d.roll() * 20.0) as usize, d.between(8.0, 16.0), d.between(0.0, 1.5)), 2 => ring(d.between(10.0, 15.0), d.between(2.0, 6.0), 24, 12), _ => Mesh::together([&block(20.0, 6.0, 6.0), &block(6.0, 4.0, 4.0).moved(&Transform::translation(Vec3::Z * 12.0))]) };
            // some lie exactly along each other, as people like to put them
            let t = if d.roll() < 0.3 { Transform::translation(Vec3::new(d.between(-9.0, 9.0).round(), d.between(-9.0, 9.0).round(), 0.0)) } else { Transform::rotation(Vec3::ZERO, d.way(), d.between(0.0, TAU)).unwrap().then(&Transform::translation(d.way() * d.between(0.0, 14.0))) };
            m.moved(&t)
        };
        let (a, b) = (one(), one());
        let [j, c, s] = [How::Join, How::Cut, How::Common].map(|h| boolean(h, &[&a], &[&b], &never).unwrap());
        for m in [&j, &c, &s] { if m.is_empty() { continue; } assert!(m.is_closed(), "pair {round}"); touching += usize::from(!check(m, &never).unwrap().fine()); }
        let (va, vb, vj, vc, vs) = (a.volume(), b.volume(), j.volume(), c.volume(), s.volume());
        assert!(vs >= -1e-9 && vc >= -1e-9);
        worst = worst.max((vj - (va + vb - vs)).abs() / (va + vb)).max((vc - (va - vs)).abs() / va);
        if round % 10 == 0 {
            let (ta, tb, all) = (Tree::new(&a), Tree::new(&b), j.bounds());
            let size = all.size();
            let n = 20_000;
            let hit = (0..n).filter(|_| { let p = all.min + Vec3::new(size.x * d.roll(), size.y * d.roll(), size.z * d.roll()); ta.inside(p) && tb.inside(p) }).count();
            let whole = size.x * size.y * size.z;
            assert!((hit as f64 / n as f64 * whole - vs).abs() < 0.02 * whole, "pair {round}: {vs}");
        }
    }
    println!("worst {worst:e}, {touching} of 1002 touch themselves in an edge or a point");
    assert!(worst < 1e-9, "{worst}");
    assert!(touching < 60, "{touching}");
}
#[test] fn a_plane_makes_two_closed_halves() {
    let mut d = Dice(7);
    for m in [block(10.0, 20.0, 30.0), ball(30, 10.0, 1.0), ring(20.0, 5.0, 60, 24)] { for _ in 0..12 {
        let o = d.way() * 4.0;
        let [a, b] = slice(&m, o, d.way(), &never).unwrap();
        near(a.volume() + b.volume(), m.volume(), 1e-9);
        for x in [&a, &b] { if !x.is_empty() { fine(x); } }
    } }
    // along a face, beside it, and through corners only
    let m = block(10.0, 10.0, 10.0);
    let [a, b] = slice(&m, Vec3::Z * 5.0, Vec3::Z, &never).unwrap();
    assert!(a.is_empty() && b == m);
    let [a, b] = slice(&m, Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0), &never).unwrap();
    near(a.volume(), 500.0, 1e-9); near(b.volume(), 500.0, 1e-9); fine(&a); fine(&b);
    // an open one is only cut
    let mut open = m.clone();
    open.t.truncate(10);
    let [a, b] = slice(&open, Vec3::ZERO, Vec3::Z, &never).unwrap();
    near(a.area() + b.area(), open.area(), 1e-12);
    assert!(slice(&m, Vec3::ZERO, Vec3::ZERO, &never).is_err());
}
#[test] fn a_check_finds_what_is_wrong_and_repairing_takes_it_away() {
    let whole = ball(16, 10.0, 0.0);
    fine(&whole);
    let v = whole.volume();
    let ways = Ways::default();
    let see = |m: &Mesh| check(m, &never).unwrap();
    // nothing is done to one that is fine
    let d = repair(&whole, &ways, &never).unwrap();
    assert!(d.mesh == whole.joined() && d.holes == 0 && d.off == 0.0);
    // a hole
    let mut m = whole.clone();
    m.t.drain(100..106);
    assert_eq!((see(&m).holes, see(&m).closed), (1, false));
    let d = repair(&m, &ways, &never).unwrap();
    fine(&d.mesh); assert_eq!(d.holes, 1); near(d.mesh.volume(), v, 0.01);
    // which can be left open
    let d = repair(&m, &Ways { holes: Some(0.1), ..ways }, &never).unwrap();
    assert_eq!((d.holes, d.after.holes), (0, 1));
    // turned triangles, and all of it inside out
    let mut m = whole.clone();
    for i in [5, 90, 300] { m.t[i].swap(0, 1); }
    assert_eq!(see(&m).turned, 3);
    let d = repair(&m, &ways, &never).unwrap(); fine(&d.mesh); near(d.mesh.volume(), v, 1e-12);
    let d = repair(&whole.clone().turned(), &ways, &never).unwrap(); fine(&d.mesh); near(d.mesh.volume(), v, 1e-12);
    // twice the same, and a triangle without area
    let mut m = whole.clone();
    m.t.extend_from_within(10..13); m.t.push([1, 2, 1]); m.p.push((m.at(20) + m.at(21)) * 0.5); let n = m.p.len() as u32 - 1; m.t.push([20, n, 21]);
    assert_eq!(see(&m).doubled, 3); assert!(see(&m).empty > 0);
    let d = repair(&m, &ways, &never).unwrap(); fine(&d.mesh); near(d.mesh.volume(), v, 1e-6);
    // two bodies through each other become one
    let (a, b) = (block(10.0, 10.0, 10.0), block(10.0, 10.0, 10.0).moved(&Transform::translation(Vec3::new(5.0, 3.0, 2.0))));
    let m = Mesh::together([&a, &b]);
    assert!(see(&m).crossing > 0);
    let d = repair(&m, &ways, &never).unwrap(); fine(&d.mesh); near(d.mesh.volume(), 2000.0 - 5.0 * 7.0 * 8.0, 1e-9); assert!(d.off < 1e-9);
    // a loose bit goes, but only if it is asked for
    let m = Mesh::together([&whole, &block(0.05, 0.05, 0.05).moved(&Transform::translation(Vec3::X * 12.0))]);
    assert_eq!((see(&m).loose, see(&m).pieces), (1, 2));
    assert_eq!(repair(&m, &ways, &never).unwrap().after.pieces, 1);
    assert_eq!(repair(&m, &Ways { loose: false, ..ways }, &never).unwrap().after.pieces, 2);
    // a hollow stays hollow
    let m = Mesh::together([&whole, &block(4.0, 4.0, 4.0).turned()]);
    fine(&m);
    near(repair(&m, &ways, &never).unwrap().mesh.volume(), v - 64.0, 1e-12);
    // corners that are not joined, as an STL has them
    let soup = Mesh::new(whole.t.iter().flat_map(|t| t.map(|c| whole.at(c))).collect(), (0..whole.t.len() as u32).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect());
    fine(&repair(&soup, &ways, &never).unwrap().mesh);
    // what has no inside is told
    let sheet = Mesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]);
    assert!(matches!(repair(&sheet, &ways, &never), Err(No::Because(_))));
    assert!(repair(&Mesh::default(), &ways, &never).is_err());
    let mut m = whole.clone(); m.p[40] = Vec3::new(f64::NAN, 0.0, 0.0);
    fine(&repair(&m, &ways, &never).unwrap().mesh);
}
#[test] fn fewer_triangles_stay_on_the_shape() {
    let m = ball(60, 50.0, 3.0);
    let l = reduce(&m, Goal::Count(2000), &never).unwrap();
    assert!(l.mesh.t.len() <= 2000 && l.mesh.t.len() > 1990); fine(&l.mesh);
    near(l.mesh.volume(), m.volume(), 0.003); assert!(l.off.most < 1.0 && l.off.mean < 0.15, "{:?}", l.off);
    for d in [0.05, 0.5, 5.0] {
        let l = reduce(&m, Goal::Off(d), &never).unwrap();
        // measured once more, not believed
        assert!(off(&m, &l.mesh).most <= d); assert!(l.mesh.t.len() < m.t.len()); fine(&l.mesh);
    }
    // flat faces need no more than their corners
    let mut b = block(10.0, 20.0, 30.0);
    for o in [Vec3::X, Vec3::Y * 3.0, Vec3::new(1.0, 2.0, 3.0), Vec3::Z * 7.0] { let [x, y] = slice(&b, o, o, &never).unwrap(); b = boolean(How::Join, &[&x], &[&y], &never).unwrap(); }
    let l = reduce(&b, Goal::Off(0.01), &never).unwrap();
    assert_eq!(l.mesh.t.len(), 12); near(l.mesh.volume(), 6000.0, 1e-9);
    // an open rim stays where it is
    let [half, _] = { let mut o = m.clone(); o.t.remove(0); slice(&o, Vec3::X * 3.0, Vec3::X, &never).unwrap() };
    let l = reduce(&half, Goal::Count(800), &never).unwrap();
    assert!((l.mesh.bounds().min.x - 3.0).abs() < 0.2, "{:?}", l.mesh.bounds());
    assert!(reduce(&m, Goal::Count(2), &never).is_err()); assert!(reduce(&m, Goal::Off(0.0), &never).is_err());
    assert_eq!(reduce(&m, Goal::Count(1_000_000), &never).unwrap().mesh.t.len(), m.t.len());
}
#[test] fn the_same_comes_out_however_many_cores_there_are() {
    let m = ball(200, 50.0, 3.0);
    let on = |n: usize| rayon::ThreadPoolBuilder::new().num_threads(n).build().unwrap().install(|| (reduce(&m, Goal::Count(9000), &never).unwrap(), boolean(How::Cut, &[&m], &[&block(60.0, 60.0, 60.0)], &never).unwrap()));
    assert!(on(1) == on(4));
}
#[test] fn noise_goes_and_edges_stay() {
    let mut d = Dice(3);
    let calm = ball(40, 20.0, 0.0);
    let mut m = calm.clone();
    for p in &mut m.p { *p = *p * (1.0 + d.between(-0.004, 0.004)); }
    let s = smooth(&m, 0.5, 0.7, 1.0, &never).unwrap();
    let rough = |m: &Mesh| off(m, &calm).mean;
    assert!(rough(&s.mesh) < 0.5 * rough(&m), "{} of {}", rough(&s.mesh), rough(&m));
    near(s.mesh.volume(), calm.volume(), 0.003); fine(&s.mesh);
    let held = smooth(&m, 1.0, 0.7, 0.01, &never).unwrap();
    assert!(held.mesh.p.iter().zip(&m.joined().p).all(|(a, b)| a.dist(*b) <= 0.01 + 1e-12));
    let b = block(10.0, 20.0, 30.0);
    assert_eq!(smooth(&b, 1.0, 0.7, 5.0, &never).unwrap().mesh.volume(), b.volume());
    assert!(smooth(&m, 0.0, 0.7, 1.0, &never).unwrap().mesh == m.joined());
}
#[test] fn files_and_letters_give_the_same_back() {
    let mut m = ball(12, 7.0, 0.3);
    assert!(unpack(&pack(&m)).unwrap() == m);
    let same = |m: &Mesh, r: Read| { let x = r.whole(1.0).joined(); assert_eq!(x.t.len(), m.t.len()); near(x.volume(), m.volume(), 1e-6); fine(&x); };
    same(&m, read(Kind::Ply, &ply(&m)).unwrap());
    same(&m, read(Kind::Obj, &obj(&[("a ball", &m)])).unwrap());
    same(&m, read(Kind::Stl, &stl(&[&m])).unwrap());
    let r = read(Kind::Obj, &obj(&[("one", &m), ("two", &block(1.0, 2.0, 3.0))])).unwrap();
    assert_eq!(r.things.iter().map(|t| t.name.as_str()).collect::<Vec<_>>(), ["one", "two"]);
    // an STL has short numbers, and they take half the letters
    let long = pack(&m).len();
    for p in &mut m.p { *p = Vec3::new(f64::from(p.x as f32), f64::from(p.y as f32), f64::from(p.z as f32)); }
    assert!(unpack(&pack(&m)).unwrap() == m); assert!(pack(&m).len() * 3 < long * 2);
    assert_eq!(unpack(&pack(&Mesh::default())), Some(Mesh::default()));
    // nothing that is broken brings it down
    let s = pack(&m);
    for i in (0..s.len()).step_by(7) { let _ = unpack(&s[..i]); let mut b = s.clone().into_bytes(); b[i] = if b[i] == b'A' { b'z' } else { b'A' }; if let Some(m) = unpack(&String::from_utf8(b).unwrap()) { assert!(m.t.iter().flatten().all(|c| (*c as usize) < m.p.len())); } }
    let mut d = Dice(9);
    for (k, b) in [(Kind::Ply, ply(&m)), (Kind::Obj, obj(&[("x", &m)])), (Kind::Stl, stl(&[&m]))] {
        for _ in 0..150 { let mut b = b.clone(); for _ in 0..3 { let i = (d.roll() * b.len() as f64) as usize; b[i] = (d.roll() * 256.0) as u8; } b.truncate((d.roll() * 2.0 * b.len() as f64) as usize); if let Ok(r) = read(k, &b) { for t in &r.things { assert!(t.mesh.t.iter().flatten().all(|c| (*c as usize) < t.mesh.p.len())); } } }
        assert!(read(k, b"").is_err() && read(k, b"nothing of the kind").is_err());
    }
    assert!(read(Kind::ThreeMf, b"PK").is_err());
}
#[test] fn work_that_is_not_wanted_any_more_ends_at_once() {
    let m = ball(150, 50.0, 3.0);
    let stop = || true;
    assert_eq!(reduce(&m, Goal::Count(100), &stop).unwrap_err(), No::Stopped);
    assert_eq!(repair(&m, &Ways::default(), &stop).unwrap_err(), No::Stopped);
    assert_eq!(smooth(&m, 1.0, 0.7, 1.0, &stop).unwrap_err(), No::Stopped);
    assert_eq!(slice(&m, Vec3::ZERO, Vec3::Z, &stop).unwrap_err(), No::Stopped);
}

/// Many programs write a group for each side of a thing. Two things that both have holes are still two.
#[test]
fn groups_that_belong_together() {
    let (a, b) = (block(9.0, 9.0, 9.0), block(5.0, 5.0, 5.0).moved(&Transform::translation(Vec3::new(20.0, 0.0, 0.0))));
    let each: Vec<Mesh> = a.t.iter().chain(&[]).map(|t| Mesh { p: a.p.clone(), t: vec![*t] }).collect();
    let mut l: Vec<(&str, &Mesh)> = each.iter().map(|m| ("side", m)).collect();
    let r = read(Kind::Obj, &obj(&l)).unwrap();
    assert!(r.things.len() == 1 && r.things[0].mesh.joined().is_closed());
    let (mut x, mut y) = (a.clone(), b.clone());
    x.t.pop();
    y.t.pop();
    l = vec![("x", &x), ("y", &y)];
    assert_eq!(read(Kind::Obj, &obj(&l)).unwrap().things.iter().map(|t| t.mesh.t.len()).collect::<Vec<_>>(), [x.t.len(), y.t.len()]);
}

/// The last digits of sums that should be the same tear a mesh apart that somebody wrote as text.
#[test]
fn last_digits_are_no_holes() {
    let a = block(9.0, 9.0, 9.0);
    let apart = Mesh { p: a.t.iter().enumerate().flat_map(|(i, t)| t.map(|c| { let p = a.p[c as usize]; let e = i as f64 * 1e-15; Vec3::new(p.x + e, p.y - e, p.z) })).collect(), t: (0..a.t.len() as u32).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect() };
    assert!(!apart.joined().is_closed() && apart.read_in().is_closed());
}

/// What runs through itself too often is closed but not cut apart, and the answer comes at once.
#[test]
fn a_knot_is_told_and_not_cut() {
    // rods that lie across each other, all at one height
    const N: usize = 190;
    let l: Vec<Mesh> = (0..N).flat_map(|i| {
        let (b, far) = (block(1.0, N as f64 * 2.0, 1.0), i as f64 * 2.0);
        let turned = |p: &Vec3| Vec3::new(p.y, -p.x, p.z + 0.01);
        [Mesh { p: b.p.iter().map(|p| *p + Vec3::new(far, 0.0, 0.0)).collect(), t: b.t.clone() }, Mesh { p: b.p.iter().map(|p| turned(p) + Vec3::new(0.0, far + 0.5, 0.0)).collect(), t: b.t.clone() }]
    }).collect();
    let m = Mesh::together(&l);
    let from = std::time::Instant::now();
    let d = repair(&m, &Ways::default(), &never).unwrap();
    assert!(d.before.pairs > KNOT && d.after.crossing > 0 && d.after.closed, "{} pairs, {:?}", d.before.pairs, d.after.words());
    assert!(from.elapsed().as_secs() < 30);
}

/// A cup without its rim: the wall is closed, not the opening. A short piece of a tube gets its two lids instead.
#[test]
fn walls_are_closed_and_not_what_is_inside() {
    const N: u32 = 90;
    let round = |r: f64, z: f64| (0..N).map(move |i| { let a = i as f64 * TAU / N as f64; Vec3::new(r * a.cos(), r * a.sin(), z + (a * 3.0).sin() * 2.0) });
    // from one ring of corners to another one above it, looking outward
    let skin = |low: u32, high: u32| (0..N).flat_map(move |i| { let j = (i + 1) % N; [[low + i, low + j, high + j], [low + i, high + j, high + i]] });
    let lid = |ring: u32, mid: u32| (0..N).map(move |i| [ring + (i + 1) % N, ring + i, mid]);
    let back = |t: [u32; 3]| [t[0], t[2], t[1]];
    let p: Vec<Vec3> = round(20.0, 0.0).chain(round(20.0, 30.0)).chain(round(18.0, 2.0)).chain(round(18.0, 30.0)).chain([Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)]).collect();
    let cup = Mesh { p: p.clone(), t: skin(0, N).chain(lid(0, 4 * N)).chain(skin(2 * N, 3 * N).map(back)).chain(lid(2 * N, 4 * N + 1).map(back)).collect() };
    let d = repair(&cup, &Ways::default(), &never).unwrap();
    assert!(d.before.holes == 2 && d.after.fine(), "{:?}", d.after.words());
    near(d.after.volume, PI * (400.0 * 30.0 - 324.0 * 28.0), 0.01);
    let tube = Mesh { p: round(20.0, 0.0).chain(round(20.0, 8.0)).collect(), t: skin(0, N).collect() };
    let d = repair(&tube, &Ways::default(), &never).unwrap();
    assert!(d.after.fine(), "{:?}", d.after.words());
    near(d.after.volume, PI * 400.0 * 8.0, 0.01);
}

/// An edge that only lies on a face is no mistake, one where the skin goes on through the face is.
#[test]
fn touching_is_not_crossing() {
    let plate = block(20.0, 20.0, 5.0);
    let b = plate.bounds();
    let (x, y, top) = (b.center().x, b.center().y, b.max.z);
    // a roof upside down, its ridge at the height `z`
    let roof = |z: f64| Mesh { p: [(0.0, 0.0), (-2.0, 3.0), (2.0, 3.0)].iter().flat_map(|(a, h)| [-3.0, 3.1].map(|k| Vec3::new(x + a + 0.37, y + k, z + h))).collect(), t: vec![[0, 2, 4], [1, 5, 3], [0, 1, 3], [0, 3, 2], [0, 4, 5], [0, 5, 1], [2, 3, 5], [2, 5, 4]] };
    let found = |m: &Mesh| check(&Mesh::together(&[plate.clone(), m.clone()]), &never).unwrap().crossing;
    assert_eq!(found(&roof(top)), 0);
    assert!(found(&roof(top - 0.1)) > 0 && found(&roof(top - 3.0)) > 0);
    // a post with a seam around it just where it goes into the plate
    let ring = |z: f64| [(-1.0, -1.1), (1.2, -1.0), (1.0, 1.3), (-1.3, 1.0)].map(|(a, c)| Vec3::new(x + a, y + c, z));
    let sides = |k: u32| (0..4).flat_map(move |i| { let j = (i + 1) % 4; [[k + i, k + j, k + 4 + j], [k + i, k + 4 + j, k + 4 + i]] });
    let post = Mesh { p: [ring(top - 2.0), ring(top), ring(top + 2.0)].concat(), t: [[0, 2, 1], [0, 3, 2], [8, 9, 10], [8, 10, 11]].into_iter().chain(sides(0)).chain(sides(4)).collect() };
    assert!(check(&post, &never).unwrap().fine() && found(&post) > 0);
}
