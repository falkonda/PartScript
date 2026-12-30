//! It does not matter how a body was made. A circle pulled upwards gets a wall whose axes are mirrored, and so do all
//! faces of a mirrored body. What comes after must be the same as for the plain body.
use crate::common::*;
use kern_occt::Occt;
use kern_script::kernel::Kernel;

/// Volume, area and number of faces.
fn made(src: &str) -> (f64, f64, usize) {
    let m = mass(src);
    (m.volume, m.area, bodies(src, "b").iter().map(|b| Occt.faces(b).unwrap().len()).sum())
}

fn same(got: &str, want: &str, faces: bool) {
    let (a, b) = (made(got), made(want));
    near(a.0, b.0, 1e-7, &format!("volume of\n{got}\nas\n{want}"));
    near(a.1, b.1, 1e-6, &format!("area of\n{got}\nas\n{want}"));
    assert!(!faces || a.2 == b.2, "{} faces instead of {} in\n{got}\nas\n{want}", a.2, b.2);
}

#[test]
fn a_rod_made_in_any_way() {
    let ways = ["circle(10).extrude(20)", "circle(10).extrude(-20).at(z=20)", "circle(10).extrude(20,center=True).at(z=10)", "rect(10,20).at(5,10).revolve(axis=Y).rotate(X,90)", "cylinder(10,20).mirror(X)", "circle(10).extrude(20).mirror(Z).at(z=20)"];
    let then = ["", "b.fillet(3)", "b.fillet(0.2,top)", "b.fillet(9.5,bottom)", "b.chamfer(2)", "b.chamfer(1,bottom)", "b.shell(1,top)", "b.shell(1,top,bottom)", "b.draft(3)", "b=b-cylinder(4,40).at(z=-10)\nb.fillet(1,top)", "b=b+box(8,8,30)\nb.fillet(1,circle)"];
    let mut cases = vec![];
    for w in ways { for t in then { cases.push((format!("b={w}\n{t}"), format!("b=cylinder(10,20)\n{t}"))); } }
    all(&cases, |(got, want)| same(got, want, true));
}

#[test]
fn a_mirrored_body_is_like_the_plain_one() {
    let bodies = [
        "poly([0,0],[40,0],[40,12],[12,12],[12,30],[0,30]).extrude(15)",
        "poly([0,0],[40,0],[0,25]).extrude(15)",
        "box(50,30,10)-cylinder(5,10).at(12,3,0)",
        "cylinder(10,30)&box(40,40,40).at(20,0,0)",
        "cone(10,6,20)",
        "poly([0,0],[30,0],arc([40,10],[30,20]),[0,20]).extrude(12)",
    ];
    let then = ["b.fillet(1,top)", "b.fillet(1.5,along(Z))", "b.chamfer(1,bottom)", "b.chamfer(1,along(Z))", "b.shell(1,top)", "b.draft(2)", "b.offset(0.7)"];
    let mut cases = vec![];
    for b in bodies { for t in then { for a in ["X", "Y", "Z"] {
        // Not every tool fits every body; what fits the plain one must fit the mirrored one.
        let turned = if a == "Z" { t.replace("top", "low").replace("bottom", "top").replace("low", "bottom").replace("draft(2)", "draft(-2)") } else { t.to_string() };
        cases.push((format!("b=({b}).mirror({a})\n{turned}"), format!("b={b}\n{t}")));
    } } }
    let fits = |src: &str| run(src).ok();
    let tried = std::sync::atomic::AtomicUsize::new(0);
    all(&cases, |(got, want)| if fits(want) { tried.fetch_add(1, std::sync::atomic::Ordering::Relaxed); same(got, want, true) });
    let n = tried.into_inner();
    assert!(n * 10 > cases.len() * 8, "only {n} of {} fit at all", cases.len());
}

#[test]
fn all_edges_of_a_mirrored_l() {
    let l = "poly([0,0],[40,0],[40,12],[12,12],[12,30],[0,30]).extrude(15)";
    all(&["X", "Y", "Z"], |a| for t in ["b.fillet(2)", "b.chamfer(2)"] { same(&format!("b={l}.mirror({a})\n{t}"), &format!("b={l}\n{t}"), true) });
}

#[test]
fn a_hollow_in_a_mirrored_body_stays() {
    let big = ["box(40,20,10)", "circle(12).extrude(10)", "box(40,20,10)-cylinder(3,10).at(14,0,0)"];
    let small = ["box(4,4,4).at(3,1,3)", "cylinder(2,4).at(3,1,3)", "circle(2).extrude(4).at(3,1,3)"];
    let mut cases = vec![];
    for b in big { for s in small {
        let want = format!("b=({b})-({s})");
        for got in [format!("b=({b}).mirror(X).mirror(X)-({s})"), format!("b=(({b}).mirror(X)-({s}).mirror(X))"), format!("b=({b})-({s}).mirror(X).mirror(X)"), format!("b=(({b})-({s})).mirror(Z)")] { cases.push((got, want.clone())); }
    } }
    // A mirrored body as the tool.
    for t in ["box(40,20,10)", "poly([0,0],[30,0],[30,12],[12,12],[12,30],[0,30]).extrude(15)", "circle(9).extrude(12)"] {
        cases.push((format!("b=box(90,90,60,center=True)-({t}).mirror(X)"), format!("b=box(90,90,60,center=True)-({t})")));
        cases.push((format!("b=box(90,90,60,center=True).mirror(Y)-({t})"), format!("b=box(90,90,60,center=True)-({t})")));
    }
    all(&cases, |(got, want)| same(got, want, true));
}

/// One half and its mirror image are the whole body again, with the faces that it had.
#[test]
fn a_half_and_its_mirror_image() {
    let bodies = [
        "box(40,40,10)-cylinder(8,10)", "cylinder(10,30)", "circle(10).extrude(30)", "slot(40,20).extrude(12)", "cone(10,5,20)", "box(40,20,5)+cylinder(6,20)",
        "box(40,20,20)-box(28,30,20).at(z=5)", "cylinder(10,50,center=True)+cylinder(6,50,center=True).rotate(Y,90)",
    ];
    let then = ["", "b.fillet(1,top)", "b.shell(1.2,top)", "b=b-cylinder(2.5,80,center=True).rotate(X,90).at(z=6)"];
    let mut cases = vec![];
    for b in bodies { for t in then {
        let half = |x: i32| format!("w={b}\nh=w&box(200,200,200,center=True).at({x},0,0)\n");
        for got in [format!("{}b=h+h.mirror(X)\n{t}", half(100)), format!("{}b=h.mirror(X)+h\n{t}", half(-100))] { cases.push((got, format!("b={b}\n{t}"))); }
    } }
    all(&cases, |(got, want)| same(got, want, true));
}

/// The body as another program may write it: the directions from which the walls of its holes count their angles are turned round.
fn counted_from_the_other_side(b: &kern_occt::Body) -> kern_occt::Body {
    let cx = kern_script::kernel::Ctx::new(1, Default::default());
    let bytes = Occt.write(&cx, kern_script::kernel::Format::Step, &[kern_script::kernel::Part { name: "b", bodies: std::slice::from_ref(b) }]).unwrap();
    let mut lines: Vec<String> = String::from_utf8(bytes).unwrap().lines().map(String::from).collect();
    let numbers = |l: &str| l.split('=').nth(1).unwrap().split('#').skip(1).map(|n| n.split(|c: char| !c.is_ascii_digit()).next().unwrap().parse::<usize>().unwrap()).collect::<Vec<_>>();
    let walls: Vec<usize> = lines.iter().filter(|l| l.contains("CYLINDRICAL_SURFACE")).map(|l| numbers(l)[0]).collect();
    assert!(!walls.is_empty());
    for w in walls {
        let at = |n: usize, lines: &[String]| lines.iter().position(|l| l.starts_with(&format!("#{n} ="))).unwrap();
        let x = *numbers(&lines[at(w, &lines)]).last().unwrap();
        let i = at(x, &lines);
        if !lines[i].contains("(1.0,0.,0.)") { continue; }
        lines[i] = lines[i].replace("(1.0,0.,0.)", "(-1.0,0.,0.)");
    }
    Occt.read(&cx, lines.join("\n").as_bytes()).unwrap().remove(0)
}

#[test]
fn a_shared_hole_counted_from_the_other_side() {
    use kern_script::kernel::BoolOp::*;
    let cx = kern_script::kernel::Ctx::new(1, Default::default());
    let ways = ["cylinder(4,10)", "circle(4).extrude(10)", "circle(4).extrude(-10).at(z=10)", "cylinder(4,10).mirror(Z).at(z=10)"];
    for (k, w) in ways.iter().flat_map(|a| ways.map(|b| (*a, b))) {
        let a = bodies(&format!("b=box(40,30,10)-{k}"), "b").remove(0);
        let c = bodies(&format!("b=box(40,30,10)+box(5,5,20).at(15,10,0)-box(5,5,5).at(-15,10,0)-{w}"), "b").remove(0);
        let whole = a.mass().unwrap().volume;
        for turned in [counted_from_the_other_side(&a), a] {
            near(turned.mass().unwrap().volume, whole, 1e-9, "turned");
            for (op, x, y, volume) in [(Difference, &c, &turned, 250.0), (Difference, &turned, &c, 125.0), (Union, &turned, &c, whole + 250.0)] {
                let l = Occt.boolean(&cx, op, &[x], &[y]).unwrap_or_else(|e| panic!("{op:?} of {k} and {w}: {e:?}"));
                near(l.iter().map(|b| b.mass().unwrap().volume).sum(), volume, 1e-6, &format!("{op:?} of {k} and {w}"));
            }
        }
    }
}

#[test]
fn an_edge_that_ends_inside_a_face() {
    // One flank of the wedge begins at the wall of the block and goes on inside it, and its rims lie in the bottom and top.
    let wedge = "poly([-3,-3],[0,0],[3,-3]).extrude(4).rotate(Y,90).at(X0,0,3)";
    for x in ["-4", "3", "-10", "8"] {
        let src = format!("a=box(20,20,6)-cylinder(9,6).at(0,-12,0)\nw={}\nb=a+w", wedge.replace("X0", x));
        let (b, both) = (mass(&src).volume, mass(&format!("{src}\nb=a&w")).volume);
        near(b, mass(&src.replace("b=a+w", "b=a+box(1,1,1).at(0,0,1)")).volume + 36.0 - both, 1e-6, &src);
    }
}
