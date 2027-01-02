//! Faces tilted to both sides of a parting line: against bodies built in another way, and with every angle measured.
use crate::common::*;
use kern_math::{Frame, Vec3};
use kern_occt::{Body, Occt};
use kern_script::Kernel;
use kern_script::kernel::{By, Cancel, Ctx, FaceKind, Parting};

fn cx() -> Ctx { Ctx::new(77, Cancel::new()) }
fn the(src: &str) -> Body { let mut v = bodies(src, "b"); assert_eq!(v.len(), 1, "{src}"); v.remove(0) }
fn flat(z: f64) -> By<'static, Body> { By::Plane(Frame::from_z(Vec3::Z * z, Vec3::Z).unwrap()) }
fn upright(b: &Body) -> Vec<usize> {
    Occt.faces(b).unwrap().iter().enumerate().filter(|(_, f)| match f.kind { FaceKind::Flat { normal, .. } => normal.z.abs() < 1e-6, FaceKind::Cylinder { axis, .. } => axis.z.abs() > 1.0 - 1e-6, _ => false }).map(|x| x.0).collect()
}
fn how<'a>(by: By<'a, Body>, above: f64, below: f64) -> Parting<'a, Body> { Parting { by, pull: Vec3::Z, above: f64::to_radians(above), below: f64::to_radians(below), level: None, ledges: None } }
fn parted(b: &Body, h: &Parting<'_, Body>, what: &str) -> (Body, Vec<String>) {
    let cx = cx();
    let n = Occt.part(&cx, b, &upright(b), h).unwrap_or_else(|e| panic!("{what}: {} ({:?})", e.message, e.hint));
    assert!(Occt.check(&n).unwrap().is_empty(), "{what}: {:?}", Occt.check(&n));
    (n, cx.remarks().into_iter().map(|r| r.0).collect())
}
/// Every side face has its angle to the pull direction: how many there are on each side.
fn angles(n: &Body, above: f64, below: f64, what: &str) -> [usize; 2] {
    let mut count = [0; 2];
    for f in Occt.faces(n).unwrap() {
        let (x, r) = match f.kind { FaceKind::Flat { normal, .. } if normal.z.abs() < 0.5 => (normal.z.asin(), true), FaceKind::Cone { half_angle, .. } => (half_angle.abs(), false), _ => continue };
        let x = x.to_degrees();
        // what a jump of the line leaves stands upright
        if x.abs() < 1e-7 && f.mid.x.abs() < 1e-6 && f.bounds.size().x < 1e-6 { continue; }
        let near = |y: f64| (if r { x } else { x.abs() } - y).abs() < 1e-7;
        if near(above) { count[0] += 1 } else if near(if r { -below } else { below }) { count[1] += 1 } else { panic!("{what}: a face of {x} degrees at {:?}", f.mid) }
    }
    count
}

#[test]
fn a_level_line_stays() {
    let head = "k=tan(3)\nj=tan(5)\ndef tub(w,d,a,z0,z1):\n return loft(rect(w-2*a*z0,d-2*a*z0).at(z=z0),rect(w-2*a*z1,d-2*a*z1).at(z=z1),ruled=True)\n";
    for (src, other, sides) in [
        ("b=box(60,40,20)", "b=tub(60,40,k,0,12).at(z=8)+tub(60-16*j,40-16*j,-j,0,8)", [4, 4]),
        ("b=cylinder(10,20)", "b=cone(10,10-12*k,12).at(z=8)+cone(10-8*j,10,8)", [1, 1]),
        ("b=box(60,40,20)-cylinder(5,20)", "b=tub(60,40,k,0,12).at(z=8)+tub(60-16*j,40-16*j,-j,0,8)-cone(5,5+12*k,12).at(z=8)-cone(5+8*j,5,8)", [5, 5]),
    ] {
        let (n, said) = parted(&the(src), &how(flat(8.0), 3.0, 5.0), src);
        let (a, b) = (Occt.mass(&n).unwrap(), mass(&format!("{head}{other}")));
        near(a.volume, b.volume, 1e-9, src);
        near(a.area, b.area, 1e-9, src);
        assert_eq!(angles(&n, 3.0, 5.0, src), sides, "{src}");
        assert!(said.is_empty(), "{said:?}");
    }
    // rounds between the walls turn too, and one side alone may
    let b = the("b=box(60,40,20)\nb.fillet(5,Z)");
    assert_eq!(angles(&parted(&b, &how(flat(8.0), 2.0, 1.0), "rounds").0, 2.0, 1.0, "rounds"), [8, 8]);
    assert_eq!(angles(&parted(&b, &how(flat(8.0), 2.0, 0.0), "one side").0, 2.0, 0.0, "one side")[0], 8);
}

#[test]
fn a_slanted_line_stays_and_a_stepped_one_gets_ledges() {
    let b = the("b=box(60,40,20)");
    let s = the("b=path([-50,-50,4],[50,-50,16]).extrude([0,100,0])");
    let by = By::Faces(&s, &[0]);
    let (n, said) = parted(&b, &how(by, 3.0, 5.0), "slanted");
    assert_eq!(angles(&n, 3.0, 5.0, "slanted"), [4, 4]);
    assert!(said.is_empty(), "{said:?}");
    // the line is where it was
    near(Occt.faces(&n).unwrap().iter().map(|f| f.bounds.max.x).fold(0.0, f64::max), 30.0, 1e-9, "the widest place");
    let steps = the("b=path([-50,-50,6],[-5,-50,6],[5,-50,14],[50,-50,14]).extrude([0,100,0])");
    let all: Vec<usize> = (0..Occt.faces(&steps).unwrap().len()).collect();
    let (n, said) = parted(&b, &how(By::Faces(&steps, &all), 3.0, 5.0), "steps");
    println!("{said:?}");
    assert_eq!(said.len(), 1);
    angles(&n, 3.0, 5.0, "steps");
    let jump = the("b=path([-50,-50,6],[0,-50,6],[0,-50,14],[50,-50,14]).extrude([0,100,0])");
    let all: Vec<usize> = (0..Occt.faces(&jump).unwrap().len()).collect();
    for src in ["b=box(60,40,20)", "b=box(60,40,20)\nb.fillet(5,Z)", "b=cylinder(20,20)", "b=box(60,40,20)-cylinder(5,20).at(15,0,0)"] {
        let (n, said) = parted(&the(src), &how(By::Faces(&jump, &all), 3.0, 5.0), src);
        assert_eq!(said.len(), 1, "{src}");
        angles(&n, 3.0, 5.0, src);
    }
}
