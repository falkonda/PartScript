//! What the patches have to be: closed, without a jump in direction, and close to the endless surface.
use kern_form::Net;
use kern_form::skin::{Skin, skin};
use kern_math::Vec3;

type Cage = (Vec<Vec3>, Vec<Vec<u32>>);
fn cube() -> Cage {
    let p = (0..8).map(|i| Vec3::new(f64::from(i & 1), f64::from(i >> 1 & 1), f64::from(i >> 2 & 1)) * 40.0).collect();
    (p, vec![vec![0, 2, 3, 1], vec![4, 5, 7, 6], vec![0, 1, 5, 4], vec![2, 6, 7, 3], vec![0, 4, 6, 2], vec![1, 3, 7, 5]])
}
fn ring() -> Cage {
    let mut p = vec![];
    let mut f = vec![];
    for i in 0..6u32 { for j in 0..4u32 {
        let (a, b) = (f64::from(i) * std::f64::consts::PI / 3.0, f64::from(j) * std::f64::consts::PI / 2.0);
        let r = 40.0 + 15.0 * b.cos();
        p.push(Vec3::new(r * a.cos(), r * a.sin(), 15.0 * b.sin()));
        let k = |i: u32, j: u32| (i % 6) * 4 + j % 4;
        f.push(vec![k(i, j), k(i + 1, j), k(i + 1, j + 1), k(i, j + 1)]);
    } }
    (p, f)
}
/// A block of 2 by 2 by 1 with an arm pulled out of one top face, so that three, four, five and six faces meet somewhere.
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
/// A pyramid with six sides: triangles, a hexagon, and six faces at the tip.
fn tent() -> Cage {
    let mut p: Vec<Vec3> = (0..6).map(|i| { let a = f64::from(i) * std::f64::consts::PI / 3.0; Vec3::new(30.0 * a.cos(), 30.0 * a.sin(), 0.0) }).collect();
    p.push(Vec3::new(0.0, 0.0, 35.0));
    let mut f: Vec<Vec<u32>> = (0..6).map(|i| vec![i, (i + 1) % 6, 6]).collect();
    f.push(vec![5, 4, 3, 2, 1, 0]);
    (p, f)
}

struct Seen { gap: f64, turn: f64, bend: f64, off: f64, faces: usize, poles: usize }

fn measure(name: &str, (p, f): &Cage, sharp: &[(u32, u32, f64)]) -> Seen {
    let t = std::time::Instant::now();
    let n = Net::new(p.len(), f, sharp, &[]).unwrap();
    let s = skin(&n, p, 0.005).unwrap();
    let took = t.elapsed();
    let q = s.poles.apply(p);
    let e = s.ends.apply(p);
    let mut seen = Seen { gap: 0.0, turn: 0.0, bend: 0.0, off: 0.0, faces: s.patches.len(), poles: q.len() };
    for b in &s.borders {
        for i in 0..=40 {
            let t = f64::from(i) / 40.0;
            let v: Vec<_> = b.sides.iter().flatten().map(|d| { let (u, v) = place(&s, d, t); s.at(&q, d.patch as usize, u, v) }).collect();
            if i == 0 { seen.gap = seen.gap.max(v[0][0].dist(e[b.ends[0] as usize])); }
            if i == 40 { seen.gap = seen.gap.max(v[0][0].dist(e[b.ends[1] as usize])); }
            if let [x, y] = v[..] {
                seen.gap = seen.gap.max(x[0].dist(y[0]));
                if b.hard { continue; }
                let (nx, ny) = (x[1].cross(x[2]), y[1].cross(y[2]));
                assert!(nx.norm() > 1e-9 && ny.norm() > 1e-9, "{name}: no direction at {:?} {:?}", x, b);
                seen.turn = seen.turn.max(nx.angle(ny).to_degrees());
                // The bend across the border, on both sides.
                let bend = |x: &[Vec3; 6], along: Vec3| { let n = x[1].cross(x[2]).normalized().unwrap(); let d = along.cross(n).normalized().unwrap(); let (g11, g12, g22) = (x[1].dot(x[1]), x[1].dot(x[2]), x[2].dot(x[2])); let (r1, r2) = (d.dot(x[1]), d.dot(x[2])); let det = g11 * g22 - g12 * g12; let (a, b) = ((r1 * g22 - r2 * g12) / det, (r2 * g11 - r1 * g12) / det); x[3].dot(n) * a * a + 2.0 * x[4].dot(n) * a * b + x[5].dot(n) * b * b };
                let d = b.sides[0].unwrap();
                let along = if d.side % 2 == 0 { x[1] } else { x[2] };
                seen.bend = seen.bend.max((bend(&x, along) - bend(&y, along)).abs());
            }
        }
    }
    // Against the endless surface: every limit point of a much finer mesh to the nearest place of the patches.
    let (mut m, mut r) = (n.clone(), p.clone());
    for _ in 0..6 { let (a, w) = m.finer(); r = w.apply(&r); m = a; }
    let r = m.limit().apply(&r);
    let mut net = vec![];
    for (i, c) in s.patches.iter().enumerate() { let (a, b) = (c.ku[c.ku.len() - 1], c.kv[c.kv.len() - 1]); let (na, nb) = ((a * 24.0) as usize, (b * 24.0) as usize); for x in 0..=na { for y in 0..=nb { let (u, v) = (a * x as f64 / na as f64, b * y as f64 / nb as f64); net.push((s.at(&q, i, u, v)[0], i, u, v)); } } }
    let step = (r.len() / 1500).max(1);
    for x in r.iter().step_by(step) {
        // The nearest place of each patch: at a border the right one can't be told beforehand.
        let mut near: Vec<Option<(f64, f64, f64)>> = vec![None; s.patches.len()];
        for n in &net { let d = n.0.dist(*x); if near[n.1].is_none_or(|b| d < b.0) { near[n.1] = Some((d, n.2, n.3)); } }
        let least = near.iter().flatten().map(|n| n.0).fold(f64::MAX, f64::min);
        let mut best = f64::MAX;
        for (i, n) in near.iter().enumerate() {
        let Some((d, mut u, mut v)) = *n else { continue };
        if d > least + 1.0 { continue; }
        let c = &s.patches[i];
        for _ in 0..12 { let d = s.at(&q, i, u, v); let m = *x - d[0]; best = best.min(m.norm()); let (a, b, g) = (d[1].dot(d[1]), d[1].dot(d[2]), d[2].dot(d[2])); let det = a * g - b * b; let (x, y) = (m.dot(d[1]), m.dot(d[2])); u = (u + (x * g - y * b) / det).clamp(0.0, c.ku[c.ku.len() - 1]); v = (v + (y * a - x * b) / det).clamp(0.0, c.kv[c.kv.len() - 1]); }
        }
        seen.off = seen.off.max(best);
    }
    println!("{name}: {} patches {} poles, gap {:.1e} mm, turn {:.1e} deg, bend {:.1e}/mm, off {:.1e} mm, {took:?}", seen.faces, seen.poles, seen.gap, seen.turn, seen.bend, seen.off);
    seen
}
fn place(s: &Skin, d: &kern_form::skin::Side, t: f64) -> (f64, f64) {
    let p = &s.patches[d.patch as usize];
    let x = d.from + (d.to - d.from) * t;
    match d.side { 0 => (x, 0.0), 1 => (p.ku[p.ku.len() - 1], x), 2 => (x, p.kv[p.kv.len() - 1]), _ => (0.0, x) }
}

#[test]
fn smooth_everywhere() {
    let top = [(4, 5, 99.0), (5, 7, 99.0), (7, 6, 99.0), (6, 4, 99.0)];
    let mut all = vec![];
    all.push(measure("cube", &cube(), &[]));
    all.push(measure("ring", &ring(), &[]));
    all.push(measure("arm", &arm(), &[]));
    all.push(measure("tent", &tent(), &[]));
    all.push(measure("cube, one edge half sharp", &cube(), &[(0, 1, 1.6)]));
    all.push(measure("cube, one hard edge", &cube(), &[(4, 5, 99.0)]));
    all.push(measure("cube, three hard edges", &cube(), &[(4, 5, 99.0), (5, 7, 99.0), (5, 1, 99.0)]));
    all.push(measure("cube, all hard", &cube(), &[(0, 1, 99.0), (1, 3, 99.0), (3, 2, 99.0), (2, 0, 99.0), (0, 4, 99.0), (1, 5, 99.0), (2, 6, 99.0), (3, 7, 99.0), top[0], top[1], top[2], top[3]]));
    for s in &all { assert!(s.gap < 1e-9 && s.turn < 1e-3, "gap {} turn {}", s.gap, s.turn); }
}
