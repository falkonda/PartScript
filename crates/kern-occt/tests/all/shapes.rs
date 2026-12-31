//! What people shape by hand: a mouse, a handle, a controller and a helmet, from the scripts in `examples/`.
use kern_occt::{Body, Occt};
use kern_script::kernel::{Ctx, Format, Part};
use kern_script::{Kernel, Options, Runner};

fn shape(name: &str) {
    let src = std::fs::read_to_string(format!("{}/../../examples/{name}.kern", env!("CARGO_MANIFEST_DIR"))).unwrap();
    let t = std::time::Instant::now();
    let r = Runner::new(Occt).run(&src, &Options::default());
    assert!(r.errors.is_empty(), "{name}: {r}");
    let took = t.elapsed();
    // The body at the end of the script is closed and sound, and the same after a trip through STEP.
    let end: &Body = &r.bodies.last().unwrap().1[0];
    assert!(!end.sheet && Occt.check(end).unwrap().is_empty(), "{name}");
    let file = Occt.write(&Ctx::new(0, Default::default()), Format::Step, &[Part { name, bodies: std::slice::from_ref(end) }]).unwrap();
    let back = Occt.read(&Ctx::new(0, Default::default()), &file).unwrap();
    assert_eq!(back.len(), 1, "{name}");
    assert!(Occt.check(&back[0]).unwrap().is_empty(), "{name}");
    let (a, b) = (Occt.mass(end).unwrap().volume, Occt.mass(&back[0]).unwrap().volume);
    assert!((a - b).abs() < 1e-6 * a, "{name}: {a} {b}");
    // The skin that it is made of.
    let (_, c) = &r.forms[0];
    let n = c.check().unwrap();
    let s = kern_form::skin::skin(&n, &c.points, 0.005).unwrap();
    let (m, off, tight) = (s.meet(&c.points), s.off(&n, &c.points, 1500), s.tightest(&c.points));
    println!("{name}: {} faces of the cage, {} patches, {took:?}; gap {:.1e} mm, turn {:.1e} deg, curvature jumps by {:.1e}/mm at most, off by {off:.1e} mm, smallest radii {:.1} and {:.1} mm, volume {a:.1}, through STEP {:.0e}", c.faces.len(), s.patches.len(), m.gap, m.turn, m.bend, tight[0], tight[1], (a - b).abs() / a);
    assert!(m.gap < 1e-9 && m.turn < 1e-3 && off < 0.01, "{name}: {m:?} {off}");
}

#[test]
fn a_mouse() { shape("mouse"); }
#[test]
fn a_handle() { shape("handle"); }
#[test]
fn a_controller() { shape("controller"); }
#[test]
fn a_helmet() { shape("helmet"); }
