//! Large parts, timed: `large holes 30` for a plate with 30 x 30 holes, `large boxes 200` for so many joined one by one.
use kern_math::{Frame, Transform, Vec3};
use kern_occt::show::{Fine, show};
use kern_occt::Occt;
use kern_script::Kernel;
use kern_script::kernel::{BoolOp, Cancel, Ctx};
use std::time::Instant;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let n: usize = a.get(2).and_then(|n| n.parse().ok()).unwrap_or(30);
    let cx = |f| Ctx::new(f, Cancel::default());
    let ms = |t: Instant| t.elapsed().as_secs_f64() * 1e3;
    let up = |x: f64, y: f64, z: f64| Transform::translation(Vec3::new(x, y, z));
    let frame = Frame::WORLD;
    let t = Instant::now();
    let b = if a.get(1).is_some_and(|k| k == "boxes") {
        let mut b = Occt.cuboid(&cx(1), &frame, Vec3::new(300.0, 200.0, 6.0)).unwrap();
        for i in 0..n {
            let s = Occt.cuboid(&cx(i as u32 + 2), &frame, Vec3::new(8.0, 8.0, 8.0 + (i % 5) as f64)).unwrap();
            let s = Occt.transform(&cx(i as u32 + 2), &s, &up((i % 20) as f64 * 14.0 + 13.0, (i / 20) as f64 * 18.0 + 15.0, 0.0), &[(i as u32 + 2, i as u32 + 2)]).unwrap();
            b = Occt.boolean(&cx(i as u32 + 2), BoolOp::Union, &[&b], &[&s]).unwrap().remove(0);
        }
        b
    } else {
        let b = Occt.cuboid(&cx(1), &frame, Vec3::new(320.0, 320.0, 6.0)).unwrap();
        let h = Occt.cylinder(&cx(2), &frame, 2.5, 20.0).unwrap();
        let l: Vec<_> = (0..n * n).map(|i| Occt.transform(&cx(2), &h, &up((i % n) as f64 * 10.0 + 10.0, (i / n) as f64 * 10.0 + 10.0, -5.0), &[(2, 2)]).unwrap()).collect();
        Occt.boolean(&cx(3), BoolOp::Difference, &[&b], &l.iter().collect::<Vec<_>>()).unwrap().remove(0)
    };
    println!("made   {:8.1} ms, volume {:.9}, {} faces, {} edges", ms(t), Occt.mass(&b).unwrap().volume, Occt.faces(&b).unwrap().len(), Occt.edges(&b).unwrap().len());
    let t = Instant::now();
    let s = show(&b, Fine { chord: 0.113, turn: 0.1, small: 0.0 }).unwrap();
    println!("shown  {:8.1} ms, {} triangles", ms(t), s.tri.len());
}
