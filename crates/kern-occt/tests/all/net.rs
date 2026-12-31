//! Surfaces between lines: blends, skins and nets that go over into the faces beside them. Every join is measured, and where a shape is
//! known the surface has to be that one.
use crate::common::{all, bodies, run};
use kern_occt::Occt;
use kern_script::Kernel;

/// What a script prints, all numbers of it.
pub fn numbers(src: &str) -> Vec<f64> {
    let r = run(src);
    assert!(r.ok() && r.warnings.is_empty(), "{src}\n{r}");
    r.output.iter().flat_map(|o| o.1.split(|c: char| !(c.is_ascii_alphanumeric() || "+-.".contains(c))).filter(|s| !s.is_empty()).map(|s| s.parse().unwrap_or_else(|_| panic!("{src}: {}", o.1))).collect::<Vec<f64>>()).collect()
}
pub fn wrong(src: &str) -> String { run(&format!("{src}\nprint(c)")).errors.iter().map(|d| d.to_string()).collect::<Vec<_>>().join("\n") }

/// The joins at `edges` of the surface `c`, as good as `level` asks: gap below 1 µm, angle below 0.05°, jump of the bend below 1 %.
pub fn joined(src: &str, edges: &[&str], level: usize) {
    for b in bodies(&format!("{src}\nb=c"), "b") { let bad = Occt.check(&b).unwrap(); assert!(bad.is_empty(), "{src}: {bad:?}"); }
    for e in edges {
        let q = numbers(&format!("{src}\nprint(seam({e},to=c))"));
        assert!(q[0] < 1e-3 && (level < 1 || q[1] < 0.05) && (level < 2 || q[2] < 1.0), "{src}\n{e}: {q:?}");
    }
}
const JOINS: [&str; 3] = ["touch", "tangent", "curvature"];

const SHEETS: &str = "a=path([-40,0,0],arc([-28,0,3],[-20,0,8])).extrude([0,30,0])\nb=path([10,0,20],arc([18,0,21],[30,0,18])).extrude([0,30,0])\n";

#[test]
fn from_edge_to_edge() {
    let tubes = "a=circle(20).outline().extrude(30)\nb=circle(12).outline().extrude(30).rotate(Y,30).at(10,5,55)\n";
    let square = "a=rect(40,40).outline().extrude(20)\nb=circle(10).outline().extrude(20).at(0,0,50)\n";
    let two = "a=rect(40,40).outline().extrude(20)\np=rect(20,30).outline()\nb=loft(p,p.rotate(Z,10).at(0,0,20)).at(5,0,50)\n";
    let solid = "a=box(50,50,10)\nb=cylinder(8,10).at(0,0,30)\n";
    let list = [
        (SHEETS, "a.edges(near(-20,15,8))", "b.edges(near(10,15,20))"), (tubes, "a.edges(top)", "b.edges(near(10,5,55))"),
        (square, "a.edges(top)", "b.edges(bottom)"), (two, "a.edges(top)", "b.edges(bottom)"), (solid, "a.edges(top)", "b.edges(bottom)"),
        ("a=sphere(20).faces(all).surface().split(Z,10)[0]\nb=sphere(9).faces(all).surface().split(Z,-3)[1].at(4,3,50)\n", "a", "b"),
    ];
    let all_of = list.iter().flat_map(|l| (0..3).map(move |j| (l, j))).collect::<Vec<_>>();
    all(&all_of, |((src, a, b), j)| {
        joined(&format!("{src}c=blend({a},{b},join=\"{}\")", JOINS[*j]), &[a, b], *j);
        // Small, large, and each edge in its own way.
        for k in [0.05, 30.0] { joined(&format!("{src}a=a.scale({k})\nb=b.scale({k})\nc=blend({},{},join=\"{}\")", grown(a, k), grown(b, k), JOINS[*j]), &[&grown(a, k), &grown(b, k)], *j); }
        joined(&format!("{src}c=blend({a},{b},join=[\"touch\",\"{}\"])", JOINS[*j]), &[b], *j);
    });
}
fn grown(e: &str, k: f64) -> String {
    let Some(i) = e.find("near(") else { return e.into() };
    let n: Vec<String> = e[i + 5..].trim_end_matches(')').split(',').map(|x| (x.parse::<f64>().unwrap() * k).to_string()).collect();
    format!("{}near({}))", &e[..i], n.join(","))
}

#[test]
fn a_missing_piece_comes_back() {
    // Between two ends of one tube there is that tube, and a third of a cylinder or a zone of a ball comes back nearly.
    let q = numbers("a=circle(20).outline().extrude(20)\nprint(blend(a.edges(top),a.at(0,0,50).edges(bottom)).area/(1200*pi))");
    assert!((q[0] - 1.0).abs() < 1e-9, "{q:?}");
    let p = |t: f64| format!("[{},{}]", 20.0 * t.to_radians().cos(), 20.0 * t.to_radians().sin());
    let z = |t: f64| format!("Z,near({},{},15)", 20.0 * t.to_radians().cos(), 20.0 * t.to_radians().sin());
    for (j, part) in [("tangent", 2e-3), ("curvature", 2e-5)] {
        let q = numbers(&format!("a=path({},arc({},{})).extrude(30)\nb=path({},arc({},{})).extrude(30)\nprint(blend(a.edges({}),b.edges({}),join=\"{j}\").area/(200*pi))", p(0.0), p(30.0), p(60.0), p(120.0), p(150.0), p(180.0), z(60.0), z(120.0)));
        assert!((q[0] - 1.0).abs() < part, "{j}: {q:?}");
        let q = numbers(&format!("s=sphere(20).faces(all).surface()\nprint(blend(s.split(Z,10)[1].edges(z=10),s.split(Z,-5)[0].edges(z=-5),join=\"{j}\").area/(600*pi))"));
        assert!((q[0] - 1.0).abs() < part, "{j}: {q:?}");
    }
}

const TOWER: &str = "a=circle(20).outline().extrude(20)\nb=circle(10).outline().extrude(20).at(0,0,80)\n";

#[test]
fn through_lines_and_guides() {
    joined(&format!("{TOWER}c=blend(a.edges(top),circle(26).outline().at(0,0,50),b.edges(bottom))"), &["a.edges(top)", "b.edges(bottom)"], 2);
    let g = "g=[path([20,0,20],nurbs([20,0,32],[28,0,50],[10,0,68],[10,0,80])),path([-20,0,20],nurbs([-20,0,40],[-15,0,50],[-10,0,60],[-10,0,80]))]\n";
    joined(&format!("{TOWER}{g}c=blend(a.edges(top),b.edges(bottom),along=g,join=\"tangent\")"), &["a.edges(top)", "b.edges(bottom)"], 1);
    // Its lines lie in it: those are the widest places.
    let q = numbers(&format!("{TOWER}{g}c=blend(a.edges(top),b.edges(bottom),along=g,join=\"tangent\")\nprint(c.box[1][0])"));
    assert!(q[0] > 20.0, "{q:?}");
    // The first line is the third one here: their order does not matter with a line that crosses them.
    let net = "p=[path([0,y,0],spline([15,y,6+y/10],[40,y,0])) for y in [0,20,40]]\ng=[path([0,0,0],[0,40,0]),path([40,40,0],[40,0,0])]\n";
    let (x, y) = (numbers(&format!("{net}print(blend(p,along=g).area)")), numbers(&format!("{net}print(blend(p[1],p[0],p[2],along=[g[1],g[0]]).area)")));
    assert!((x[0] - y[0]).abs() < 1e-3 && x[0] > 1600.0, "{x:?} {y:?}");
}

/// A piece out of a wavy sheet, whose four edges ask for everything at once.
#[test]
fn a_hole_with_four_edges() {
    let src = "w=path([-60,-60,10],spline([-20,-60,20],[20,-60,5],[60,-60,15])).extrude([0,120,0])\nh=w-box(60,60,100,center=True)\ne=[h.edges(near(-30,0,17)),h.edges(near(30,0,5)),h.edges(near(0,-30,12)),h.edges(near(0,30,12))]\n";
    let e = ["e[0]", "e[1]", "e[2]", "e[3]"];
    for (j, join) in JOINS.iter().enumerate() {
        let c = format!("{src}c=blend(e[0],e[1],along=[e[2],e[3]],join=\"{join}\")");
        joined(&c, &e, j);
        let q = numbers(&format!("{c}\nprint(c.area/(w.area-h.area))"));
        assert!((q[0] - 1.0).abs() < 1e-5, "{join}: {q:?}");
        joined(&format!("{src}c=patch(e,join=\"{join}\")"), &e, j);
    }
}

#[test]
fn a_patch_bends_like_its_neighbours() {
    for (src, e) in [("a=sphere(20).faces(all).surface().split(Z,10)[0]", "a"), ("a=circle(10).outline().extrude(20)", "a.edges(top)"), ("a=cone(20,12,15).faces(not flat).surface()", "a.edges(top)")] {
        for (j, join) in JOINS.iter().enumerate() { joined(&format!("{src}\nc=patch({e},join=\"{join}\")"), &[e], j); }
    }
    // The top of a ball, which bends the same everywhere, comes back nearly.
    let q = numbers("a=sphere(20).faces(all).surface().split(Z,10)[0]\nprint(patch(a,join=\"curvature\").box[1][2])");
    assert!((q[0] - 20.0).abs() < 1.0, "{q:?}");
}

#[test]
fn what_cannot_be_is_said() {
    for (src, say) in [
        ("c=blend(path([0,0],[10,0]))", "at least two lines"),
        ("c=blend(circle(5).outline(),path([0,0,9],[5,0,9]))", "closed and some are not"),
        ("c=blend(path([0,0],[10,0]),path([0,0,9],[5,0,9]),join=\"round\")", "there is no join"),
        ("c=blend(path([0,0,0],[10,0,0]),path([0,9,0],[10,9,0]),along=[path([5,0,1],[5,9,1])])", "do not meet"),
        ("c=blend(path([0,0,0],[10,0,0]),path([0,0,0],[10,0,0]))", "same place"),
    ] { let w = wrong(src); assert!(w.contains(say), "{src}: {w}"); }
}

#[test]
fn an_edge_follows_another() {
    let sheets = "a=path([-40,0,0],arc([-28,0,3],[-20,0,8])).extrude([0,30,0])\nb=path([-18,0,10],arc([8,0,25],[30,0,18])).extrude([0,30,0])\n";
    let long = "a=path([-40,0,0],arc([-28,0,3],[-20,0,8])).extrude([0,100,0])\nb=loft([path([-18,y,10+y/20],spline([0,y,16+y/10],[30,y,8])) for y in [20,45,80]])\n";
    let tubes = "a=circle(20).outline().extrude(30)\nb=circle(18).outline().extrude(30).at(1,0,33)\n";
    let ball = "a=circle(20).outline().extrude(30)\nb=sphere(19).faces(all).surface().split(Z,5)[1].at(0,0,27)\n";
    let list = [(sheets, "a.edges(near(-20,15,8))", "near(-18,15,10)"), (long, "a.edges(near(-20,50,8))", "near(-18,50,12)"), (tubes, "a.edges(top)", "bottom"), (ball, "a.edges(top)", "z=32")];
    all(&list.iter().flat_map(|l| (0..3).map(move |j| (l, j))).collect::<Vec<_>>(), |((src, e, own), j)| {
        for reach in ["", ",reach=0.4"] {
            let c = format!("{src}c=b.match({e},{own},join=\"{}\"{reach})", JOINS[*j]);
            for b in bodies(&format!("{c}\nb=c"), "b") { assert!(Occt.check(&b).unwrap().is_empty(), "{c}"); }
            // Seen from the new edge, as the other one may be longer.
            let at = if e.contains("top") { "z=30".into() } else { e.split("edges(").nth(1).unwrap().trim_end_matches(')').to_string() + ")" };
            let q = numbers(&format!("{c}\nprint(seam(c.edges({at}),to={e}))"));
            assert!(q[0] < 1e-3 && (*j < 1 || q[1] < 0.05) && (*j < 2 || q[2] < 1.0), "{c}: {q:?}");
        }
    });
    // The far end stays where it was, and as it was.
    let q = numbers(&format!("{sheets}c=b.match(a.edges(near(-20,15,8)),near(-18,15,10))\nprint(c.box[1],b.box[1])"));
    assert!((q[0] - q[3]).abs() < 1e-6, "{q:?}");
    // A line without a surface.
    numbers(&format!("{sheets}c=b.match(path([-20,0,8],spline([-19,15,11],[-20,30,8])),near(-18,15,10))\nprint(c.area)"));
    for (src, say) in [
        (format!("{long}s=sew(b,b.mirror(Y,[0,20,0]))\nc=s.match(a.edges(near(-20,50,8)),near(-18,50,12))"), "tear off"),
        ("a=box(9,9,9)\nc=a.match(a.edges(top),bottom)".into(), "only a surface"),
        (format!("{tubes}c=b.match(path([0,0],[9,0]),bottom)"), "closed and the other is not"),
        ("a=circle(9).surface()\nc=a.match(path([0,0],[9,0]),all)".into(), "four sides"),
    ] { let w = wrong(&src); assert!(w.contains(say), "{src}: {w}"); }
}

#[test]
fn trimmed_surfaces_get_their_outline_back() {
    let q = numbers("w=path([-60,-60,10],spline([-20,-60,20],[20,-60,5],[60,-60,15])).extrude([0,120,0])\nh=w-box(60,60,100,center=True)-cylinder(5,100,center=True).at(45,45,0)\nr=w-(box(500,500,100,center=True)-cylinder(40,100,center=True))\n# a pulled line has no end of its own: it reaches as far as the disc did\nprint(w.area,h.untrim().area,r.untrim().area,h.untrim(near(-30,0,17)).area-h.area)");
    assert!((q[1] / q[0] - 1.0).abs() < 1e-6 && (q[2] / q[0] - 80.0 / 120.0).abs() < 1e-5 && q[3] > 3600.0 && q[3] < 4200.0, "{q:?}");
    let q = numbers("p=rect(50,40).surface()-circle(8).extrude(10,center=True)\nt=circle(20).outline().extrude(60)-cylinder(8,100,center=True).rotate(Y,90).at(0,0,30)\nprint(p.untrim().area,p.untrim(r=8).area,t.untrim().area/(2400*pi))");
    assert!((q[0] - 2000.0).abs() < 1e-3 && (q[1] - 2000.0).abs() < 1e-3 && (q[2] - 1.0).abs() < 1e-5, "{q:?}");
    assert!(wrong("a=box(9,9,9)\nc=a.untrim()").contains("only a surface"));
}

#[test]
fn a_patch_through_a_line() {
    let t = "t=circle(20).outline().extrude(20)\n";
    let q = numbers(&format!("{t}d=patch(t.edges(top),join=\"tangent\",through=path([-8,0,34],spline([0,2,35],[8,0,34])))\nprint(d.box[1][2],seam(t.edges(top),to=d))"));
    assert!(q[0] > 34.999 && q[0] < 36.0 && q[1] < 1e-3 && q[2] < 0.05, "{q:?}");
    // One that leaves the edge flat cannot lie in a patch that has to stand upright there.
    let w = wrong(&format!("{t}c=patch(t.edges(top),join=\"tangent\",through=path([-20,0,20],spline([-10,0,30],[5,0,34],[20,0,20])))"));
    assert!(w.contains("no smooth surface"), "{w}");
}
