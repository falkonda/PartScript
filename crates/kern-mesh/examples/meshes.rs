//! What the tools make of real files: `cargo run --release -p kern-mesh --example meshes -- repair files…`, or `reduce COUNT files…`, or
//! `reduce 0.1% files…` for no farther off than that part of the size.
//! One line for each, and the sum of them.
use kern_math::Vec3;
use kern_mesh::{Mesh, Goal, Kind, No, Ways, check, never, read, reduce, repair};
use std::time::Instant;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (what, rest) = a.split_first().expect("check, repair or reduce");
    let (goal, files) = if what == "reduce" { (rest[0].as_str(), &rest[1..]) } else { ("", rest) };
    let (mut good, mut told, mut bad) = (0, 0, 0);
    for f in files {
        let name = f.rsplit('/').next().unwrap();
        let Some(kind) = f.rsplit('.').next().and_then(Kind::of) else { continue };
        let m = if name == "ball.stl" { ball(500) } else { match read(kind, &std::fs::read(f).unwrap()) { Ok(r) => r.whole(1.0), Err(e) => { println!("{name}: {e}"); told += 1; continue; } } };
        let t = Instant::now();
        if what == "check" { let c = check(&m, &never).unwrap(); println!("{name}: {} triangles, {} pairs cross, {:.2} s. {}", m.t.len(), c.pairs, t.elapsed().as_secs_f64(), c.words().join(", ")); continue; }
        if what == "reduce" {
            let goal = match goal.strip_suffix("%") { Some(p) => Goal::Off(p.parse::<f64>().unwrap() / 100.0 * m.size()), None => Goal::Count(goal.parse().unwrap()) };
            match reduce(&m, goal, &never) {
                Ok(l) => { let s = t.elapsed().as_secs_f64(); let c = check(&l.mesh, &never).unwrap(); println!("{name}: {} to {} triangles in {s:.2} s, off by {:.4} at most and {:.4} on average, of {:.1}. {}", m.t.len(), l.mesh.t.len(), l.off.most, l.off.mean, m.size(), c.words().join(", ")); }
                Err(e) => println!("{name}: {e}"),
            }
            continue;
        }
        match repair(&m, &Ways::default(), &never) {
            Ok(d) => {
                let s = t.elapsed().as_secs_f64();
                let fine = d.after.fine();
                if fine { good += 1; } else { bad += 1; }
                println!("{name}: {} {} triangles, {} left out, {} holes closed, {} thin, volume {:.5e} to {:.5e}, off {:.2e} of the size, {s:.2} s. Before: {}. After: {}", if fine { "GOOD" } else { "BAD" }, d.mesh.t.len(), d.loose, d.holes, d.thin, d.before.volume, d.after.volume, d.off / m.size(), d.before.words().join(", "), d.after.words().join(", "));
            }
            Err(No::Because(e)) => { told += 1; println!("{name}: TOLD {e}"); }
            Err(No::Stopped) => {}
        }
    }
    if what == "repair" { println!("{good} good, {bad} not wholly, {told} told why not"); }
}
/// A ball with waves on it, of 4 n (n - 1) triangles: what `ball.stl` means.
fn ball(n: usize) -> Mesh {
    let (tau, w) = (std::f64::consts::TAU, 2 * n);
    let r = |a: f64, b: f64| 50.0 + 3.0 * (7.0 * a).sin() * (6.0 * b).sin() + 0.6 * (31.0 * a).sin() * (29.0 * b).cos();
    let mut m = Mesh { p: vec![Vec3::Z * 50.0], t: vec![] };
    for i in 1..n { for j in 0..w { let (b, a) = (std::f64::consts::PI * i as f64 / n as f64, tau * j as f64 / w as f64); m.p.push(Vec3::new(b.sin() * a.cos(), b.sin() * a.sin(), b.cos()) * r(a, b)); } }
    m.p.push(Vec3::Z * -50.0);
    let at = |i: usize, j: usize| (1 + (i - 1) * w + j % w) as u32;
    let end = m.p.len() as u32 - 1;
    for j in 0..w { m.t.push([0, at(1, j), at(1, j + 1)]); m.t.push([at(n - 1, j + 1), at(n - 1, j), end]); }
    for i in 1..n - 1 { for j in 0..w { m.t.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]); m.t.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]); } }
    m
}
