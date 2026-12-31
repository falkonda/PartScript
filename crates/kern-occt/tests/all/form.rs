//! Solids out of cages.
use kern_form::Net;
use kern_form::skin::skin;
use kern_math::Vec3;
use kern_occt::{Body, Occt, form};
use kern_script::Kernel;
use kern_script::kernel::{BoolOp, Ctx, Format, Part};

type Cage = (Vec<Vec3>, Vec<Vec<u32>>);
const BOX: [[u32; 4]; 6] = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
fn cube(s: Vec3) -> Cage { ((0..8).map(|i| Vec3::new(f64::from(i & 1) * s.x, f64::from(i >> 1 & 1) * s.y, f64::from(i >> 2 & 1) * s.z)).collect(), BOX.iter().map(|f| f.to_vec()).collect()) }
/// A block with an arm pulled out of it: three, four, five and six faces meet somewhere.
fn arm() -> Cage {
    let mut p: Vec<Vec3> = (0..18).map(|i| Vec3::new(f64::from(i % 3), f64::from(i / 3 % 3), f64::from(i / 9)) * 25.0).collect();
    let k = |x: u32, y: u32, z: u32| z * 9 + y * 3 + x;
    let mut f = vec![];
    for x in 0..2 { for y in 0..2 { f.push(vec![k(x, y, 0), k(x, y + 1, 0), k(x + 1, y + 1, 0), k(x + 1, y, 0)]); if (x, y) != (1, 1) { f.push(vec![k(x, y, 1), k(x + 1, y, 1), k(x + 1, y + 1, 1), k(x, y + 1, 1)]); } } }
    for a in 0..2 { f.push(vec![k(a, 0, 0), k(a + 1, 0, 0), k(a + 1, 0, 1), k(a, 0, 1)]); f.push(vec![k(a + 1, 2, 0), k(a, 2, 0), k(a, 2, 1), k(a + 1, 2, 1)]); f.push(vec![k(2, a, 0), k(2, a + 1, 0), k(2, a + 1, 1), k(2, a, 1)]); f.push(vec![k(0, a + 1, 0), k(0, a, 0), k(0, a, 1), k(0, a + 1, 1)]); }
    let low = [k(1, 1, 1), k(2, 1, 1), k(2, 2, 1), k(1, 2, 1)];
    for q in low { p.push(p[q as usize] + Vec3::new(3.0, 5.0, 40.0)); }
    for i in 0..4u32 { let j = (i + 1) % 4; f.push(vec![low[i as usize], low[j as usize], 18 + j, 18 + i]); }
    f.push(vec![18, 19, 20, 21]);
    (p, f)
}

fn made(c: &Cage, sharp: &[(u32, u32, f64)]) -> Body {
    let n = Net::new(c.0.len(), &c.1, sharp, &[]).unwrap();
    let t = std::time::Instant::now();
    let s = skin(&n, &c.0, 0.005).unwrap();
    let t1 = t.elapsed();
    let b = form(&Ctx::new(1, Default::default()), &s, &c.0).unwrap();
    let t2 = t.elapsed();
    let bad = Occt.check(&b).unwrap();
    let m = Occt.mass(&b).unwrap();
    println!("skin {t1:?} solid {:?} check and mass {:?}: {} faces {} edges volume {:.6} {bad:?}", t2 - t1, t.elapsed() - t2, b.parts.faces.len(), b.parts.edges.len(), m.volume);
    assert!(bad.is_empty() && !b.sheet, "{bad:?}");
    b
}
fn step(b: &Body) -> f64 {
    let bytes = Occt.write(&Ctx::new(0, Default::default()), Format::Step, &[Part { name: "form", bodies: std::slice::from_ref(b) }]).unwrap();
    let back = Occt.read(&Ctx::new(0, Default::default()), &bytes).unwrap();
    assert_eq!(back.len(), 1);
    assert!(Occt.check(&back[0]).unwrap().is_empty());
    let (a, z) = (Occt.mass(b).unwrap().volume, Occt.mass(&back[0]).unwrap().volume);
    println!("step {} kB, volume off by {:.1e}", bytes.len() / 1000, (a - z).abs() / a);
    (a - z).abs() / a
}

#[test]
fn closed_solids() {
    let v = Vec3::new(40.0, 40.0, 40.0);
    for (c, s) in [(cube(v), vec![]), (cube(v), vec![(4, 5, 99.0), (5, 7, 99.0), (7, 6, 99.0), (6, 4, 99.0)]), (arm(), vec![]), (cube(v), vec![(0, 1, 99.0)]), (cube(v), vec![(0, 1, 1.5), (4, 5, 2.0)])] {
        let b = made(&c, &s);
        assert!(step(&b) < 1e-6);
    }
}
#[test]
fn takes_what_any_solid_takes() {
    let b = made(&cube(Vec3::new(80.0, 50.0, 40.0)), &[]);
    let cx = Ctx::new(2, Default::default());
    let t = std::time::Instant::now();
    let hole = Occt.cylinder(&cx, &kern_math::Frame::from_z(Vec3::new(40.0, 25.0, -10.0), Vec3::Z).unwrap(), 6.0, 80.0).unwrap();
    let cut = Occt.boolean(&cx, BoolOp::Difference, &[&b], &[&hole]).unwrap();
    println!("hole {:?} {:?}", t.elapsed(), Occt.check(&cut[0]).unwrap());
    let rims: Vec<usize> = cut[0].edges().unwrap().iter().enumerate().filter(|(_, e)| e.bend == kern_script::kernel::Bend::Convex).map(|e| e.0).collect();
    println!("{} rims", rims.len());
    let t = std::time::Instant::now();
    let r = Occt.fillet(&cx, &cut[0], &rims.iter().map(|e| (*e, 1.5)).collect::<Vec<_>>());
    println!("fillet {:?} {:?}", t.elapsed(), r.as_ref().map(|b| Occt.check(b).unwrap()).map_err(|e| e.message.clone()));
    let t = std::time::Instant::now();
    let r = Occt.shell(&cx, &b, &[], 2.0);
    println!("shell {:?} {:?}", t.elapsed(), r.as_ref().map(|b| (Occt.check(b).unwrap(), Occt.mass(b).unwrap().volume)).map_err(|e| e.message.clone()));
}
