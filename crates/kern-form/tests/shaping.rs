//! What a person does to a cage, by itself and in long random rows.
use kern_form::Cage;
use kern_form::cage::{Edge, Mouth, Way, edge};
use kern_form::skin::skin;
use kern_math::Vec3;

fn face(c: &Cage, d: Vec3) -> usize { (0..c.faces.len()).max_by(|a, b| c.center(*a).dot(d).total_cmp(&c.center(*b).dot(d))).unwrap() }
fn fine(c: &Cage) -> f64 { let n = c.check().unwrap(); if n.closed() { volume(c) } else { 0.0 } }
fn volume(c: &Cage) -> f64 { c.faces.iter().map(|f| (1..f.len() - 1).map(|i| c.points[f[0] as usize].dot(c.points[f[i] as usize].cross(c.points[f[i + 1] as usize])) / 6.0).sum::<f64>()).sum() }
fn euler(c: &Cage) -> i64 { c.points.len() as i64 - c.edges().len() as i64 + c.faces.len() as i64 }

#[test]
fn starts_have_their_size() {
    let near = |b: kern_math::Aabb3, s: Vec3, tol: f64| assert!((b.size() - s).norm() < tol, "{:?} {s:?}", b.size());
    near(Cage::block(Vec3::new(80.0, 50.0, 40.0), [2, 2, 1]).unwrap().reach().unwrap(), Vec3::new(80.0, 50.0, 40.0), 1e-9);
    near(Cage::tube(30.0, 90.0, 8, 3).unwrap().reach().unwrap(), Vec3::new(30.0, 30.0, 90.0), 1e-9);
    let b = Cage::ball(50.0, 2).unwrap();
    assert!(fine(&b) > 0.0);
    // Round within a hundredth of its size, better with more faces.
    for (n, tol) in [(2, 0.006), (3, 0.0015), (4, 0.0006)] {
        let b = Cage::ball(50.0, n).unwrap();
        let s = skin(&b.net().unwrap(), &b.points, 0.005).unwrap();
        let q = s.poles.apply(&b.points);
        let mut off: f64 = 0.0;
        for (i, p) in s.patches.iter().enumerate() { for x in 0..=20 { for y in 0..=20 { let [a, ..] = s.at(&q, i, p.ku[p.ku.len() - 1] * f64::from(x) / 20.0, p.kv[p.kv.len() - 1] * f64::from(y) / 20.0); off = off.max((a.norm() - 25.0).abs() / 25.0); } } }
        println!("ball {n}: {off:.5}");
        assert!(off < tol, "{n}: {off}");
    }
    near(Cage::ring(60.0, 20.0, 8, 4).unwrap().reach().unwrap(), Vec3::new(80.0, 80.0, 20.0), 1.0);
    assert_eq!(euler(&Cage::ring(60.0, 20.0, 8, 4).unwrap()), 0);
    let r: Vec<Vec3> = (0..10).map(|i| { let a = f64::from(i) * 0.2 * std::f64::consts::PI; Vec3::new(40.0 * a.cos(), 20.0 * a.sin(), 0.0) }).collect();
    let o = Cage::outline(&r, Some(Vec3::Z * 15.0)).unwrap();
    assert!(fine(&o) > 0.0 && euler(&o) == 2);
}

#[test]
fn each_step() {
    let mut c = Cage::block(Vec3::new(40.0, 40.0, 40.0), [1, 1, 1]).unwrap();
    let v = volume(&c);
    let a = (v.cbrt()) * (v.cbrt());
    let top = face(&c, Vec3::Z);
    c.pull(&[top], Way::Out(10.0)).unwrap();
    assert!((fine(&c) - v - 10.0 * a).abs() < 1e-6 && c.faces.len() == 10);
    c.inset(&[top], 5.0).unwrap();
    assert!((fine(&c) - v - 10.0 * a).abs() < 1e-6 && c.faces.len() == 14 && euler(&c) == 2);
    let side = c.edges().into_iter().find(|e| (c.points[e.0 as usize] - c.points[e.1 as usize]).normalized().unwrap().z.abs() > 0.99).unwrap();
    let n = c.faces.len();
    assert_eq!(c.cut_loop(side, 0.3).unwrap().len(), 4);
    assert!(c.faces.len() == n + 4 && euler(&c) == 2);
    // A tunnel from left to right: a handle more.
    let (l, r) = (face(&c, -Vec3::X), face(&c, Vec3::X));
    c.bridge(&Mouth::Faces(vec![l]), &Mouth::Faces(vec![r]), 1).unwrap();
    assert_eq!(euler(&c), 0);
    assert!(fine(&c) > 0.0);
    // Open, fill, and as before.
    let mut b = Cage::ball(30.0, 2).unwrap();
    let was = b.clone();
    let f = b.faces[3].clone();
    b.delete_faces(&[3]).unwrap();
    assert!(!b.net().unwrap().closed());
    b.fill((f[0], f[1])).unwrap();
    assert!((volume(&b) - volume(&was)).abs() < 1e-6 && b.faces.len() == was.faces.len());
    // A loop goes away as it came.
    let mut t = Cage::block(Vec3::new(30.0, 30.0, 30.0), [1, 1, 1]).unwrap();
    let e = edge(t.faces[0][0], t.faces[0][1]);
    let l = t.cut_loop(e, 0.5).unwrap();
    t.delete_edges(&l).unwrap();
    assert!(t.faces.len() == 6 && t.points.len() == 8);
    t.weld(&[t.faces[0][0], t.faces[0][1]], false).unwrap();
    assert!(t.points.len() == 7 && euler(&t) == 2);
    // Four times the faces, the same soft shape.
    let p = was.reach().unwrap();
    let mut w = was.clone();
    w.finer().unwrap();
    assert!((w.reach().unwrap().size() - p.size()).norm() < 0.02);
    let mut s = Cage::sheet(40.0, 30.0, [2, 2]).unwrap();
    s.pull(&[0, 1, 2, 3], Way::Out(5.0)).unwrap();
    assert!((fine(&s) - 6000.0).abs() < 1e-6);
}

#[test]
fn both_sides_stay_alike() {
    let mut c = Cage::block(Vec3::new(60.0, 40.0, 30.0), [3, 2, 1]).unwrap();
    c.slide(&[0], Vec3::new(3.0, 4.0, 5.0)).unwrap();
    c.symmetric(Vec3::ZERO, Vec3::X).unwrap();
    assert!(c.across().is_some() && c.check().unwrap().closed());
    let r = (0..c.faces.len()).max_by(|a, b| c.center(*a).dot(Vec3::new(3.0, 0.5, 1.0)).total_cmp(&c.center(*b).dot(Vec3::new(3.0, 0.5, 1.0)))).unwrap();
    let f = c.pull(&[r], Way::By(Vec3::new(12.0, 3.0, 1.0))).unwrap();
    assert_eq!(f.len(), 2);
    let a = c.across().expect("alike after a pull");
    assert!(a.iter().enumerate().all(|(i, j)| a[*j as usize] == i as u32));
    let p = c.faces[r][0];
    let (was, other) = (c.points[p as usize], c.points[a[p as usize] as usize]);
    c.slide(&[p], Vec3::new(1.0, 2.0, 3.0)).unwrap();
    assert!((c.points[p as usize] - was - Vec3::new(1.0, 2.0, 3.0)).norm() < 1e-9);
    assert!((c.points[a[p as usize] as usize] - other - Vec3::new(-1.0, 2.0, 3.0)).norm() < 1e-9);
}

struct Dice(u64);
impl Dice { fn to(&mut self, n: usize) -> usize { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 >> 11) as usize % n.max(1) } fn part(&mut self) -> f64 { self.to(1 << 20) as f64 / f64::from(1 << 20) } fn way(&mut self) -> Vec3 { Vec3::new(self.part() - 0.5, self.part() - 0.5, self.part() - 0.5) } }

/// A refused step changes nothing, and after every other one the form is a mesh whose skin has no gaps and no kinks.
#[test]
fn random_hands() {
    let from: u64 = std::env::var("FROM").ok().and_then(|s| s.parse().ok()).unwrap_or(1);
    std::thread::scope(|s| { for t in 0..4 { s.spawn(move || random(from + t)); } });
}
fn random(first: u64) {
    let rounds: u64 = std::env::var("ROUNDS").ok().and_then(|s| s.parse().ok()).unwrap_or(60);
    let (mut did, mut not) = (std::collections::BTreeMap::new(), std::collections::BTreeMap::new());
    let one: Option<u64> = std::env::var("SEED").ok().and_then(|s| s.parse().ok());
    for seed in one.map_or((first..=first - 1 + rounds).step_by(4), |s| (s..=s).step_by(1)) {
        let mut d = Dice(seed * 7919 + 13);
        let mut c = match d.to(5) { 0 => Cage::block(Vec3::new(60.0, 40.0, 30.0), [1 + d.to(3), 1 + d.to(3), 1 + d.to(2)]), 1 => Cage::ball(50.0, 1 + d.to(3)), 2 => Cage::tube(30.0, 60.0, 4 + 4 * d.to(2), 1 + d.to(3)), 3 => Cage::ring(60.0, 20.0, 5 + d.to(4), 4), _ => Cage::sheet(60.0, 40.0, [2, 2]) }.unwrap();
        if d.to(3) == 0 { c.symmetric(Vec3::ZERO, [Vec3::X, Vec3::Y][d.to(2)]).unwrap(); }
        for step in 0..12 {
            let before = c.clone();
            let f = d.to(c.faces.len());
            let e: Vec<Edge> = c.edges();
            let e = e[d.to(e.len())];
            let p = d.to(c.points.len()) as u32;
            let kind = d.to(14);
            let g = c.faces[f].clone();
            let r = match kind {
                0 => c.pull(&[f], Way::Out(5.0 + 10.0 * d.part())).map(|_| ()),
                1 => { let g = d.to(c.faces.len()); c.pull(&[f, g], Way::By(d.way() * 20.0)).map(|_| ()) }
                2 => c.inset(&[f], 1.0 + 3.0 * d.part()).map(|_| ()),
                3 => c.cut_loop(e, 0.2 + 0.6 * d.part()).map(|_| ()),
                4 => { let g = d.to(c.faces.len()); c.bridge(&Mouth::Faces(vec![f]), &Mouth::Faces(vec![g]), d.to(3)) }
                5 => c.delete_faces(&[f]),
                6 => c.openings().and_then(|o| o.first().map_or(Ok(()), |r| c.fill((r[0], r[1])))),
                7 => c.delete_edges(&[e]),
                8 => c.weld(&[e.0, e.1], d.to(2) == 0),
                9 => c.sharpen(&[e], [0.0, 0.3, 0.7, 1.0][d.to(4)]),
                10 => c.slide(&g, d.way() * 10.0),
                11 => { let at = c.middle(&g); c.turn(&g, at, d.way(), 40.0 * d.part()) }
                12 => c.delete_points(&[p]),
                _ => c.relax(&[p], 0.5),
            };
            let name = ["pull", "pull two", "inset", "loop", "bridge", "delete face", "fill", "delete edge", "weld", "sharpen", "slide", "turn", "delete point", "relax"][kind];
            match r {
                Ok(()) => *did.entry(name).or_insert(0) += 1,
                Err(t) => { assert!(!t.why.is_empty() && !t.hint.is_empty()); assert_eq!(c, before, "seed {seed} step {step}: {name} was refused and still changed something"); *not.entry(name).or_insert(0) += 1; }
            }
            if let Err(t) = c.check() { panic!("seed {seed} step {step} {name}: {t:?}"); }
            if c.mirror.is_some() { assert!(c.across().is_some(), "seed {seed} step {step}: {name} made both sides differ\n{g:?} {before:?}\n{c:?}"); }
        }
        let n = c.check().unwrap();
        let s = match skin(&n, &c.points, 0.01) { Ok(s) => s, Err(e) => panic!("seed {seed}: {e:?}") };
        let (q, ends) = (s.poles.apply(&c.points), s.ends.apply(&c.points));
        for b in &s.borders { for i in 0..=8 {
            let t = f64::from(i) / 8.0;
            let at: Vec<[Vec3; 6]> = b.sides.iter().flatten().map(|d| { let p = &s.patches[d.patch as usize]; let x = d.from + (d.to - d.from) * t; let (u, v) = match d.side { 0 => (x, 0.0), 1 => (p.ku[p.ku.len() - 1], x), 2 => (x, p.kv[p.kv.len() - 1]), _ => (0.0, x) }; s.at(&q, d.patch as usize, u, v) }).collect();
            if i == 0 { assert!(at[0][0].dist(ends[b.ends[0] as usize]) < 1e-8, "seed {seed}: an end is off"); }
            if let [x, y] = &at[..] {
                if x[0].dist(y[0]) > 1e-8 { let l = |d: &kern_form::skin::Side| { let p = &s.patches[d.patch as usize]; format!("{d:?} degree {} {}x{} ku {:?} kv {:?}", p.degree, p.nu, p.nv, p.ku, p.kv) }; panic!("seed {seed}: gap {} at {t} hard {} {:?} {:?}\n{}\n{}\n{c:?}", x[0].dist(y[0]), b.hard, b.ends, b.edge, l(b.sides[0].as_ref().unwrap()), l(b.sides[1].as_ref().unwrap())); }
                let (m, k) = (x[1].cross(x[2]), y[1].cross(y[2]));
                let small = |v: &[Vec3; 6]| v[1].cross(v[2]).norm() < 1e-3 * (v[1].norm2() + v[2].norm2());
                if !b.hard && !small(x) && !small(y) { assert!(m.angle(k).to_degrees() < 1e-3, "seed {seed}: turn {} at {t} of {b:?}\n{x:?}\n{y:?}\n{c:?}", m.angle(k).to_degrees()); }
            }
        } }
    }
    println!("did {did:?}\nrefused {not:?}");
}

#[test]
fn the_border_of_a_surface_is_pulled_on() {
    let mut c = Cage::sheet(40.0, 40.0, [2, 2]).unwrap();
    c.symmetric(Vec3::ZERO, Vec3::X).unwrap();
    let n = c.net().unwrap();
    let rim: Vec<Edge> = n.edges.iter().zip(&n.beside).filter(|(_, b)| b[1] == u32::MAX).map(|(e, _)| edge(e[0], e[1])).collect();
    assert_eq!(rim.len(), 8);
    let far = |c: &Cage, d: Vec3| c.points.iter().map(|p| p.dot(d)).fold(f64::MIN, f64::max);
    let (w, d) = (far(&c, Vec3::X), far(&c, Vec3::Y));
    // All around, straight on: the corners go out both ways.
    let new = c.pull_edges(&rim, Way::Out(10.0)).unwrap();
    assert_eq!((new.len(), c.faces.len()), (8, 12));
    assert!((far(&c, Vec3::X) - w - 10.0).abs() < 1e-9 && (far(&c, Vec3::Y) - d - 10.0).abs() < 1e-9, "{}", far(&c, Vec3::X));
    // One side only, and its mirror image does the same.
    let right: Vec<Edge> = new.iter().copied().filter(|e| c.points[e.0 as usize].x > w && c.points[e.1 as usize].x > w).collect();
    let more = c.pull_edges(&right, Way::By(Vec3::new(5.0, 0.0, 12.0))).unwrap();
    assert_eq!(more.len(), 2 * right.len());
    assert!((far(&c, Vec3::X) - w - 15.0).abs() < 1e-9 && (far(&c, -Vec3::X) - w - 15.0).abs() < 1e-9 && (far(&c, Vec3::Z) - 12.0).abs() < 1e-9);
    let inner = c.edges().into_iter().find(|e| { let n = c.net().unwrap(); n.beside[n.edge(e.0, e.1).unwrap() as usize][1] != u32::MAX }).unwrap();
    assert!(c.pull_edges(&[inner], Way::Out(1.0)).unwrap_err().why.contains("both sides"));
}
