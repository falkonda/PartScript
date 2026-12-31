//! What the tools make of real files: `cargo run --release -p kern-mesh --example meshes -- repair files…`, or `reduce COUNT files…`.
//! One line for each, and the sum of them.
use kern_mesh::{Goal, Kind, No, Ways, check, never, read, reduce, repair};
use std::time::Instant;

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (what, rest) = a.split_first().expect("repair or reduce");
    let (count, files) = if what == "reduce" { (rest[0].parse().unwrap(), &rest[1..]) } else { (0, rest) };
    let (mut good, mut told, mut bad) = (0, 0, 0);
    for f in files {
        let name = f.rsplit('/').next().unwrap();
        let Some(kind) = f.rsplit('.').next().and_then(Kind::of) else { continue };
        let m = match read(kind, &std::fs::read(f).unwrap()) { Ok(r) => r.whole(1.0), Err(e) => { println!("{name}: {e}"); told += 1; continue; } };
        let t = Instant::now();
        if what == "reduce" {
            match reduce(&m, Goal::Count(count), &never) {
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
