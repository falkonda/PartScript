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
        ("s.offset(-20)", "a round or pin is used up"),
        ("s.extend(0)", "the length is zero"),
        ("box(9,9,9).extend(3)", "only a surface can be extended"),
        ("sew(s,circle(20).surface()).extend(3,round)", "is not open"),
        ("box(9,9,9).split(s.at(100,0))", "the surface does not cut the body in two"),
        ("box(90,90,90).split(s)", "the surface ends inside the body"),
    ] { let w = wrong(s); assert!(w.contains(say), "{s}: {w}"); }
}

/// Faces whose rims run in different planes: walls stand square where they can, and lean over where they would not meet.
#[test]
fn covers_of_several_faces() {
    // By hand: the layers over the flat, the round and the slanted parts.
    let round = "case=box(60,40,30)\ncase.fillet(8,Z)\n";
    let of = |head: &str, s: &str| { let v = bodies(&format!("{head}b={s}"), "b"); for b in &v { assert!(Occt.check(b).unwrap().is_empty(), "{s}"); } v.iter().map(|b| Occt.mass(b).unwrap().volume).sum::<f64>() };
    let near = |v: f64, want: f64| assert!((v - want).abs() < 1e-6 * want, "{v} instead of {want}");
    let top = 2400.0 - (4.0 - PI) * 64.0;
    near(of(round, "case.faces(top or round).surface().thicken(1.5)"), 1.5 * top + PI * (9.5 * 9.5 - 64.0) * 31.5);
    let step = "a=box(20,20,20)-box([5,5,5],[30,30,40])\n";
    near(of(step, "a.faces(not bottom).surface().thicken(1)"), 22.0 * 22.0 * 21.0 - 375.0 - 7625.0);
    near(of(step, "a.faces(not bottom).surface().thicken(-1)"), 7625.0 - (18.0 * 18.0 * 19.0 - 5.0 * 5.0 * 15.0));
    let slanted = "a=poly([0,0],[30,0],[40,20],[0,25]).extrude(20)\n";
    near(of(slanted, "a.faces(top or left).surface().thicken(2)"), 1600.0 + 25.0 * 2.0 * 22.0);
    // The rest only has to be sound, and as thick as said over every face, which the kernel checks itself.
    let halves = [("cylinder(20,20)-box([5,-30,-1],[30,30,40])", ["top or right", "right or round"]), ("cone(20,10,20)-box([5,-30,-1],[30,30,40])", ["cone or right", "top or cone"]), ("sphere(20)-box([5,-30,-30],[30,30,40])-box([-30,-30,-30],[30,30,0])", ["sphere or right", "right"])];
    for (body, faces) in halves { for f in faces { for t in ["1", "-1", "1,center=True"] {
        let head = format!("a={body}\n");
        let (v, area) = (of(&head, &format!("a.faces({f}).surface().thicken({t})")), { let b = bodies(&format!("{head}b=a.faces({f}).surface()"), "b"); Occt.mass(&b[0]).unwrap().area });
        assert!((v / area - 1.0).abs() < 0.12, "{body} {f} {t}: {v} over {area}");
    } } }
    for t in ["1.5", "-1.5", "3,center=True"] { of(round, &format!("case.faces(top or round).surface().thicken({t})")); of(slanted, &format!("a.faces(top or left).surface().thicken({t})")); }
}

#[test]
fn free_covers_get_a_thickness() {
    for s in ["path([0,0],spline([20,8],[40,-5],[60,10])).extrude(30)", "loft(path([0,0,0],[40,0,0]),path([0,30,10],[40,30,-5]),path([0,60,0],[40,60,8]))"] {
        let area = Occt.mass(&bodies(&format!("b={s}"), "b")[0]).unwrap().area;
        for t in ["1.5", "-1.5", "1.5,center=True"] { let v = volume(&format!("{s}.thicken({t})")); assert!((v / area / 1.5 - 1.0).abs() < 0.01, "{s} {t}: {v}"); }
    }
}

fn area(src: &str) -> f64 { bodies(&format!("b={src}"), "b").iter().map(|b| { assert!(b.sheet && Occt.check(b).unwrap().is_empty(), "{src}"); Occt.mass(b).unwrap().area }).sum() }

#[test]
fn surfaces_are_moved_and_made_larger() {
    let near = |s: &str, want: f64| { let v = area(s); assert!((v - want).abs() < 1e-6 * want, "{s}: {v} instead of {want}"); };
    near("circle(10).outline().extrude(20).offset(2)", 480.0 * PI);
    near("circle(10).outline().extrude(20).offset(-2)", 320.0 * PI);
    near("circle(10).outline().extrude(20).extend(5)", 600.0 * PI);
    near("circle(10).outline().extrude(20).extend(5,top)", 500.0 * PI);
    near("rect(30,20).surface().extend(-5)", 200.0);
    // a box without its lid is moved with its corners, and its rim goes up
    near("box(20,20,20).faces(not top).surface().offset(1)", 22.0 * 22.0 + 4.0 * 22.0 * 21.0);
    near("box(20,20,20).faces(not top).surface().extend(10,top)", 400.0 + 4.0 * 20.0 * 30.0);
}

#[test]
fn a_surface_splits() {
    let s = "wave=path([-40,-30,10],spline([-10,-30,20],[10,-30,5],[40,-30,15])).extrude([0,60,0])\nlower,upper=(box(60,40,30)-cylinder(8,40)).split(wave)";
    let v = |n: &str| bodies(s, n).iter().map(|b| { assert!(Occt.check(b).unwrap().is_empty()); Occt.mass(b).unwrap().volume }).sum::<f64>();
    let want = 60.0 * 40.0 * 30.0 - 64.0 * PI * 30.0;
    assert!((v("lower") + v("upper") - want).abs() < 1e-6 * want && v("lower") < 0.6 * want && v("lower") > 0.3 * want);
    is("box(20,20,20).split(rect(1,1).at(0,0,5))[0]", 2000.0);
    is("box(20,20,20).split(box(40,40,40).at(0,0,8).faces(bottom))[1]", 400.0 * 8.0);
    assert!((area("circle(10).surface().split(path([0,-20],[0,20]).extrude(5,center=True))[0]") - 50.0 * PI).abs() < 1e-6);
}

/// A wall made of several free faces cuts: each of its faces has to be asked where it is met, or some seem to look the other way.
#[test]
fn a_closed_wall_of_free_curves_cuts() {
    let ring = "path([58,0,-9],spline([44,26,-9],[8,30,-9],[-34,27,-9],[-54,0,-9]),spline([-34,-27,-9],[8,-30,-9],[44,-26,-9],[58,0,-9]))";
    let ways = [("", 1.0), (".rotate(Z,77)", 1.0), (".rotate(Z,200).scale(0.3)", 0.09), (".mirror(X)", 1.0)];
    let want = Occt.mass(&bodies(&format!("s={ring}.extrude([0,0,1])\nb=patch(s.edges(bottom))"), "b")[0]).unwrap().area;
    for (turn, k) in ways {
        for (what, plate) in [("flat", "rect(400,300).surface()"), ("curved", "path([-200,0,0],spline([-60,0,14],[60,0,2],[200,0,9])).extrude([0,300,0],center=True)")] {
            let v = bodies(&format!("w={ring}.extrude([0,0,60]){turn}\nx,y={plate}.split(w)\nb=[x,y]"), "b");
            let mut a: Vec<f64> = v.iter().map(|b| Occt.mass(b).unwrap().area).collect();
            a.sort_by(f64::total_cmp);
            assert_eq!(a.len(), 2, "{what} {turn}");
            if what == "flat" { assert!((a[0] - want * k).abs() < 1e-6 * want * k && (a[0] + a[1] - 120000.0).abs() < 1e-3, "{turn}: {a:?} instead of {}", want * k); } else { assert!(a[0] > want * k && a[0] < 1.1 * want * k, "{turn}: {a:?}"); }
        }
    }
}
