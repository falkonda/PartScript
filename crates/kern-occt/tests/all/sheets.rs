//! Surfaces in scripts: lines that are pulled, turned and carried along, faces of bodies, and how they become solid.
use crate::common::bodies;
use kern_occt::Occt;
use kern_script::{Kernel, Options, Runner};
use std::f64::consts::PI;

fn volume(src: &str) -> f64 {
    let v = bodies(&format!("b={src}"), "b");
    for b in &v { assert!(Occt.check(b).unwrap().is_empty(), "{src}"); }
    v.iter().map(|b| Occt.mass(b).unwrap().volume).sum()
}

fn size(src: &str) -> [f64; 3] { let s = Occt.bounds(&bodies(&format!("b={src}"), "b")[0]).unwrap().size(); [s.x, s.y, s.z] }

fn is(src: &str, want: f64) { let v = volume(src); assert!((v - want).abs() < 1e-6 * want, "{src}: {v} instead of {want}"); }

fn wrong(src: &str) -> String { Runner::new(Occt).run(&format!("s=circle(20).outline().extrude(10)\nb={src}\nprint(b)"), &Options::default()).errors.iter().map(|d| d.to_string()).collect::<Vec<_>>().join("; ") }

#[test]
fn an_outline_gets_thicker_outwards() {
    let c = "circle(10).outline()";
    let m = "circle(10).outline().mirror(X)";
    for l in [c, m] {
        for s in [format!("{l}.extrude(10)"), format!("{l}.extrude(-10)"), format!("{l}.sweep(path([0,0,0],[0,0,10]))"), format!("{l}.sweep(path([0,0,0],[0,0,-10]))"), format!("loft({l},{l}.at(0,0,10))"), format!("loft({l},{l}.at(0,0,-10))")] {
            is(&format!("{s}.thicken(1)"), 210.0 * PI);
            is(&format!("{s}.thicken(-1)"), 190.0 * PI);
            is(&format!("{s}.thicken(2,center=True)"), 400.0 * PI);
        }
        let ring = |r: f64| PI * PI * 2.0 * 30.0 * r * r;
        for deg in [360.0, 90.0, -90.0] { is(&format!("{l}.at(30,0).revolve({deg}).thicken(1)"), (ring(11.0) - ring(10.0)) * f64::abs(deg) / 360.0); }
    }
    assert_eq!(size("circle(10).surface().thicken(1)"), [20.0, 20.0, 1.0]);
}

#[test]
fn closed_surfaces_are_solid() {
    is("sew(rect(20,20).outline().extrude(10),rect(20,20).surface(),rect(20,20).surface().at(0,0,10))", 4000.0);
    is("sew(ellipse(20,10).outline().extrude(5),ellipse(20,10).surface(),ellipse(20,10).surface().at(0,0,5))", 1000.0 * PI);
    is("sew(path([0,0],[20,0],[20,10]).revolve(),circle(20).surface().at(0,0,10)).hole(4)", (4000.0 - 40.0) * PI);
    is("sew(rect(40,30).outline().extrude(20),rect(40,30).surface()).thicken(2)", 44.0 * 34.0 * 22.0 - 24000.0);
    // The first surface says where the front is.
    is("sew(rect(40,30).surface(),rect(40,30).outline().extrude(20)).thicken(2)", 24000.0 - 36.0 * 26.0 * 18.0);
}

#[test]
fn faces_of_a_body_become_a_surface() {
    is("box(9,9,9).faces(top,left).surface().thicken(1)", (10.0 * 10.0 - 81.0) * 9.0);
    is("box(9,9,9).faces(top,left).surface().remove(top).thicken(1)", 81.0);
    is("(box(20,20,20)-cylinder(4,20)).faces(top).surface().thicken(2)", 2.0 * (400.0 - 16.0 * PI));
}

#[test]
fn outlines_with_holes_are_lists() {
    let v = bodies("s=(rect(20,20)-circle(4)).outline()\nb=s[1].extrude(3)", "b");
    assert!((Occt.mass(&v[0]).unwrap().area - 24.0 * PI).abs() < 1e-9);
}

#[test]
fn what_surfaces_cannot_do_is_said() {
    for (s, say) in [
        ("box(9,9,9).thicken(1)", "only a surface can get a thickness"),
        ("s+box(5,5,5)", "surfaces are not joined with solids"),
        ("box(50,50,50)-s", "a surface cannot cut or be joined"),
        ("s.fillet(1)", "a surface has no inside to work on"),
        ("s.shell(1)", "a surface has no inside to work on"),
        ("s.hole(3)", "a surface has no material to drill"),
        ("s.thicken(-40)", "the surface is bent too tightly"),
        ("s.thicken(0)", "the thickness is zero"),
        ("sew(s,s.at(100,0))", "no two of the surfaces meet in an edge"),
        ("sew(s,box(3,3,3))", "number 2 is solid"),
        ("loft(circle(3),path([0,0],[1,1]))", "loft got shapes and paths"),
        ("path([0,0,0],[0,0,9]).extrude(5)", "the line runs along the direction it is pulled in"),
        ("path([0,0],[5,5]).extrude(0)", "the extrusion has no height"),
        ("path([-5,0],[5,5]).revolve()", "the line crosses the axis it turns about"),
    ] { let w = wrong(s); assert!(w.contains(say), "{s}: {w}"); }
}
