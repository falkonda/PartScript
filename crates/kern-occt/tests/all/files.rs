//! Bodies written and read again, and the triangles of a mesh.
use crate::common::*;
use kern_occt::Occt;
use kern_script::{Kernel, Options, Runner};
use std::collections::HashMap;

const PARTS: [&str; 10] = [
    // A free curve that closes, turned: the wall was missing, as both of its ends are one place.
    "b=poly([13,-5],spline([12,-2],[8,-3],[9,-7],[12,-7],[13,-5])).on(XZ).revolve(90,axis=X)",
    "b=box(60,40,20)\nb.fillet(5,Z)\nb.shell(2,top)",
    "b=box(30,30,10)\nb.hole(4,csink=[8,90])\nb.chamfer(1,top,outer)",
    "b=sphere(10)-cylinder(3,30).at(0,0,-15)",
    "b=torus(10,3)&box(30,30,30)",
    "b=cone(10,0,20)+sphere(4).at(0,0,18)",
    "b=loft(rect(20,20),circle(8).at(0,0,30))",
    "b=circle(1).sweep(helix(10,5,2))",
    "b=box(20,20,20)\nb.fillet(3)",
    "b=box(20,20,20)\nb.shell(2)",
];

#[test]
fn step_files_give_the_same_body_back() {
    all(&PARTS, |src| {
        let r = Runner::new(Occt).run(&format!("{src}\nexport(b,\"b.step\")"), &Options::default());
        assert!(r.ok(), "{src}\n{r}");
        let mut opt = Options::default();
        opt.inputs.insert("b.step".into(), r.exports[0].bytes.clone().into());
        let back = Runner::new(Occt).run("b=load(\"b.step\")\nb", &opt);
        assert!(back.ok(), "{src}\n{back}");
        let (want, got) = (run(&format!("{src}\nb")).to_string(), back.to_string());
        assert_eq!(got, want, "{src}");
    });
}

/// After a cut a bore could be written as the outer bound of a face, which is its outline.
#[test]
fn the_outline_of_a_face_is_its_outer_bound() {
    const CORNERS: [&str; 4] = ["0,-11,0", "0,11,0", "0,-11,14", "0,11,14"];
    // Cut across, so that the edges of the end faces are in no order.
    all(&[0b0111, 0b1011, 0b1101, 0b1110, 0b1111], |set| {
        let cuts: String = (0..4).filter(|k| set >> k & 1 == 1).map(|k| format!("b-=box(42,9,7).at({})\n", CORNERS[k])).collect();
        let src = format!("b=box(40,30,20)\n{cuts}b-=[cylinder(r,42,center=True,axis=X).at(0,y,z) for r,y,z in [[2,-4,5],[1.7,4,5],[3,0,13]]]\nb=b&box(90,90,90).at(42,0,-5)\nexport(b,\"b.step\")");
        let r = Runner::new(Occt).run(&src, &Options::default());
        assert!(r.ok(), "{src}\n{r}");
        let text = String::from_utf8(r.exports[0].bytes.clone()).unwrap();
        let edges = |bound: &str| {
            let id = bound.split(',').nth(1).unwrap();
            let edge_loop = text.lines().find(|l| l.split('=').next().unwrap().trim() == id).unwrap();
            edge_loop.matches('#').count() - 1
        };
        let bounds = |kind: &str| text.lines().filter(|l| l.contains(kind)).map(edges).collect::<Vec<_>>();
        assert!(bounds("FACE_OUTER_BOUND(").iter().all(|n| *n >= 4), "{src}\n{:?}", bounds("FACE_OUTER_BOUND("));
        assert_eq!(bounds("FACE_BOUND("), [1; 6], "{src}: three bores in both ends");
    });
}

/// The tube of a ring that is wider than the ring closes to a lens around the axis. There its normal turned the wrong way, so
/// that a dome was seen from inside and its volume was wrong.
#[test]
fn a_dome_from_a_wide_ring_looks_outwards() {
    let step = "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;
#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n#2=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));\n#3=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#1,'distance_accuracy_value','');\n#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('',''));
#6=CARTESIAN_POINT('',(0.,0.,0.));\n#7=DIRECTION('',(0.,0.,1.));\n#8=DIRECTION('',(1.,0.,0.));\n#9=DIRECTION('',(0.,0.,-1.));\n#10=DIRECTION('',(-1.,0.,0.));\n#11=DIRECTION('',(0.,-1.,0.));
#12=AXIS2_PLACEMENT_3D('',#6,#7,#8);\n#13=AXIS2_PLACEMENT_3D('',#6,#9,#8);\n#14=AXIS2_PLACEMENT_3D('',#6,#7,#10);\n#15=CARTESIAN_POINT('',(-1.,0.,0.));\n#16=AXIS2_PLACEMENT_3D('',#15,#11,#8);
#17=CARTESIAN_POINT('',(3.,0.,0.));\n#18=CARTESIAN_POINT('',(0.,0.,3.872983346207417));\n#19=VERTEX_POINT('',#17);\n#20=VERTEX_POINT('',#18);
#21=CIRCLE('',#12,3.);\n#22=CIRCLE('',#16,4.);\n#23=EDGE_CURVE('',#19,#19,#21,.T.);\n#24=EDGE_CURVE('',#19,#20,#22,.T.);
#25=ORIENTED_EDGE('',*,*,#23,.T.);\n#26=ORIENTED_EDGE('',*,*,#24,.T.);\n#27=ORIENTED_EDGE('',*,*,#24,.F.);\n#28=EDGE_LOOP('',(#25,#26,#27));\n#29=FACE_OUTER_BOUND('',#28,.T.);
#30=DEGENERATE_TOROIDAL_SURFACE('',#14,1.,4.,.F.);\n#31=ADVANCED_FACE('',(#29),#30,.F.);
#32=ORIENTED_EDGE('',*,*,#23,.F.);\n#33=EDGE_LOOP('',(#32));\n#34=FACE_OUTER_BOUND('',#33,.T.);\n#35=PLANE('',#13);\n#36=ADVANCED_FACE('',(#34),#35,.T.);
#37=CLOSED_SHELL('',(#31,#36));\n#38=MANIFOLD_SOLID_BREP('',#37);\n#39=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#38),#5);\nENDSEC;\nEND-ISO-10303-21;\n";
    let l = Occt.read(&kern_script::kernel::Ctx::new(0, Default::default()), step.as_bytes()).unwrap_or_else(|e| panic!("{}", e.message));
    assert_eq!(l.len(), 1);
    let h = 15f64.sqrt();
    near(l[0].mass().unwrap().volume, std::f64::consts::PI * (17.0 * h - h * h * h / 3.0 - h - 16.0 * (h / 4.0).asin()), 1e-6, "volume");
    let s = kern_occt::show::show(&l[0], kern_occt::show::Fine { chord: 0.01, turn: 0.2, small: 0.0 }).unwrap_or_else(|e| panic!("{}", e.message));
    // From a place inside every point is seen from behind.
    assert!(s.at.iter().zip(&s.out).all(|(p, n)| (*p - kern_math::Vec3::new(0.0, 0.0, 1.0)).dot(*n) > 0.0));
}

#[test]
fn meshes_are_closed_and_close_to_the_body() {
    all(&PARTS, |src| {
        let r = Runner::new(Occt).run(&format!("{src}\nexport(b,\"b.stl\")"), &Options::default());
        assert!(r.ok(), "{src}\n{r}");
        let b = &r.exports[0].bytes;
        let n = u32::from_le_bytes(b[80..84].try_into().unwrap()) as usize;
        assert_eq!(b.len(), 84 + 50 * n, "{src}");
        let at = |t: usize, k: usize| -> [f32; 3] { std::array::from_fn(|i| f32::from_le_bytes(b[84 + 50 * t + 12 + 12 * k + 4 * i..][..4].try_into().unwrap())) };
        let mut sides: HashMap<([u32; 3], [u32; 3]), i32> = HashMap::new();
        let mut six = 0.0;
        for t in 0..n {
            let p = [at(t, 0), at(t, 1), at(t, 2)];
            let [a, b, c] = p.map(|p| p.map(f64::from));
            six += a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
            let k = p.map(|p| p.map(|x| (x + 0.0).to_bits()));
            for i in 0..3 { let (a, b) = (k[i], k[(i + 1) % 3]); if a < b { *sides.entry((a, b)).or_default() += 1; } else { *sides.entry((b, a)).or_default() -= 1; } }
        }
        assert!(sides.values().all(|s| *s == 0), "{src}: {} open sides", sides.values().filter(|s| **s != 0).count());
        near(six / 6.0, volume(src), 0.015, src);
    });
}

#[test]
fn several_parts_keep_their_names() {
    let r = Runner::new(Occt).run("base=box(20,20,5)\nlid=box(20,20,2).at(0,0,10)\nexport([base,lid],\"set.step\")", &Options::default());
    let text = String::from_utf8(r.exports[0].bytes.clone()).unwrap();
    assert!(text.contains("'base'") && text.contains("'lid'"), "{text}");
}

#[test]
fn a_broken_file_is_an_error() {
    for bytes in [&b""[..], b"hello", b"ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n"] {
        let mut opt = Options::default();
        opt.inputs.insert("b.step".into(), bytes.into());
        let r = Runner::new(Occt).run("b=load(\"b.step\")\nb", &opt);
        assert!(!r.ok(), "{r}");
    }
}

/// An extruded round shape has one circle in two places; both rims have to stay where they are, also after a move or a join.
#[test]
fn round_walls_are_whole_in_print_files() {
    const ROUND: [&str; 12] = [
        "b=circle(30).extrude(16)", "b=circle(30).extrude(16).at(z=5)", "b=circle(30).extrude(-16)", "b=circle(30).at(1,0).extrude(16)",
        "b=circle(30).extrude(16)+cylinder(38,5)", "b=circle(38).extrude(5)+circle(30).extrude(16)", "b=cylinder(38,16)-circle(33).extrude(16)",
        "b=slot(40,10).extrude(5).rotate(X,30).at(7,8,9)", "b=ellipse(30,20).extrude(5).mirror(X)", "b=rect(30,30,r=5).extrude(16).scale(2)",
        "b=box(80,80,5)-circle(3).extrude(5).at([[0,0,0],[20,20,0]])", "b=(circle(9)-circle(4)).on(XZ).extrude(12)+box(30,4,30)",
    ];
    all(&ROUND, |src| {
        let r = Runner::new(Occt).run(&format!("{src}\nexport(b,\"b.stl\")"), &Options::default());
        assert!(r.ok(), "{src}\n{r}");
        let b = &r.exports[0].bytes;
        let at = |t: usize, k: usize| -> [f64; 3] { std::array::from_fn(|i| f32::from_le_bytes(b[84 + 50 * t + 12 + 12 * k + 4 * i..][..4].try_into().unwrap()).into()) };
        let mut six = 0.0;
        for t in 0..(b.len() - 84) / 50 { let [a, b, c] = [at(t, 0), at(t, 1), at(t, 2)]; six += a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0]); }
        near(six / 6.0, volume(src), 0.005, src);
    });
}

#[test]
fn a_picture_shows_every_part() {
    let r = Runner::new(Occt).run("a=box(20,20,5)\nb=cylinder(5,9).at(0,0,8)\nexport([a,b],\"look.png\")\nexport(a,\"a.png\")", &Options::default());
    assert!(r.ok(), "{r}");
    let [both, one] = &r.exports[..] else { panic!("{r}") };
    for f in [both, one] { assert!(f.bytes.starts_with(b"\x89PNG\r\n\x1a\n") && f.bytes[16..24] == [0, 0, 3, 232, 0, 0, 3, 32], "{}", f.name); }
    assert_ne!(both.bytes, one.bytes);
}

/// A print file has 24 bits for each number, so far from the origin a thin part gets other sizes in it.
#[test]
fn small_parts_far_from_the_origin_can_be_printed() {
    all(&["b=box([197.75,-27.2,-330.3],[198.02,-24.6,-329.7])", "b=box(0.2,3,0.5).at(900,-700,400)", "b=box(4,4,0.2).at(500,0,500)-cylinder(0.4,1).at(500,0,499.6)"], |src| {
        let r = Runner::new(Occt).run(&format!("{src}\nexport(b,\"b.stl\")"), &Options::default());
        assert!(r.ok(), "{src}\n{r}");
    });
}

#[test]
fn blender_gets_named_parts() {
    let r = Runner::new(Occt).run("base=circle(20).extrude(5)\nlid=[box(20,20,2).at(0,0,10),sphere(4).at(40)]\nexport([base,lid],\"set.glb\")", &Options::default());
    assert!(r.ok(), "{r}");
    let f = &r.exports[0].bytes;
    let text = String::from_utf8_lossy(f);
    assert!(f.starts_with(b"glTF") && text.contains(r#"{"name":"base","mesh":0},{"name":"lid_1","mesh":1},{"name":"lid_2","mesh":2}"#), "{text}");
}

/// What is exported, and the names of its parts.
#[test]
fn parts_are_named_after_their_variables() {
    let cases = [
        ("a", "a"), ("a.at(3)", "a"), ("box(1,1,1)", "part"), ("l", "l_1 l_2"), ("[a,b]", "a b"), ("[a,l,box(1,1,1)]", "a l_1 l_2 part_4"),
        ("l+[a,b.at(9)]", "l_1 l_2 a b"), ("[a]+l", "a l_1 l_2"), ("l+[a]+[b]", "l_1 l_2 a b"), ("l+l", "part_1 part_2 part_3 part_4"),
    ];
    for (what, want) in cases {
        let r = Runner::new(Occt).run(&format!("a=box(20,20,5)\nb=box(9,9,9)\nl=[a.at(50),b.at(80)]\nexport({what},\"set.glb\")"), &Options::default());
        assert!(r.ok(), "{what}\n{r}");
        let text = String::from_utf8_lossy(&r.exports[0].bytes).into_owned();
        let nodes = text.split("\"nodes\":[").nth(2).and_then(|t| t.split(']').next()).unwrap();
        let names: Vec<&str> = nodes.split("\"name\":\"").skip(1).filter_map(|t| t.split('"').next()).collect();
        assert_eq!(names.join(" "), want, "{what}");
    }
}

/// The archive itself is tested where it is written.
#[test]
fn slicers_get_named_parts() {
    let r = Runner::new(Occt).run("base=circle(20).extrude(5)\nlid=[box(20,20,2).at(0,0,10),sphere(4).at(40)]\nexport([base,lid],\"set.3mf\")\nexport(base,\"base.3mf\")", &Options::default());
    assert!(r.ok(), "{r}");
    for f in &r.exports { assert!(f.bytes.starts_with(b"PK\x03\x04") && f.bytes.len() > 1000, "{}", f.name); }
    assert!(r.exports[0].bytes.len() > r.exports[1].bytes.len());
}

/// Two boxes and a ball of another program, the way it would write them.
fn three() -> String {
    let r = Runner::new(Occt).run("export([box(1,2,3),box(5,5,5).at(20),sphere(4).at(40)],\"b.step\")", &Options::default());
    assert!(r.ok(), "{r}");
    String::from_utf8(r.exports[0].bytes.clone()).unwrap()
}

#[test]
fn what_cannot_be_read_is_told_and_the_rest_comes() {
    use kern_occt::file::{Lost, bodies, read};
    use kern_script::Kernel;
    let cx = || kern_script::kernel::Ctx::new(0, Default::default());
    let text = three();
    let all = read(&cx(), text.as_bytes(), &|_, _| {}).unwrap();
    assert_eq!((all.pieces.iter().map(|p| p.nth).collect::<Vec<_>>(), all.lost.len()), (vec![0, 1, 2], 0));
    // one plane of the first box is gone
    let holed = text.replacen("PLANE(", "NOTHING(", 1);
    let r = read(&cx(), holed.as_bytes(), &|_, _| {}).unwrap();
    assert_eq!(r.lost, [Lost { nth: 0, solid: true, faces: Some(1) }]);
    let whole: Vec<f64> = r.pieces.iter().filter(|p| p.nth > 0).map(|p| Occt.mass(&p.body).unwrap().volume).collect();
    assert_eq!(whole.len(), 2);
    near(whole[0], 125.0, 1e-9, "the second box");
    let c = cx();
    bodies(&c, holed.as_bytes()).unwrap();
    assert!(c.remarks().iter().any(|r| r.0.contains("1 solid of the STEP file is without some faces")), "{:?}", c.remarks());
    // all of the ball is gone
    let gone = text.replace("SPHERICAL_SURFACE(", "NOTHING(");
    let r = read(&cx(), gone.as_bytes(), &|_, _| {}).unwrap();
    assert_eq!((r.pieces.iter().map(|p| p.nth).collect::<Vec<_>>(), &r.lost[..]), (vec![0, 1], &[Lost { nth: 2, solid: true, faces: None }][..]));
}

#[test]
fn reading_tells_how_far_it_is_and_can_be_stopped() {
    use kern_script::kernel::{Cancel, Ctx, ErrorKind};
    let text = three();
    let last = std::sync::Mutex::new((0, 0));
    kern_occt::file::read(&Ctx::new(0, Cancel::default()), text.as_bytes(), &|done, of| { let mut l = last.lock().unwrap(); if done >= l.0 { *l = (done, of); } }).unwrap();
    let last = *last.lock().unwrap();
    assert!(last.0 == last.1 && last.1 >= 3, "{last:?}");
    let stop = Cancel::default();
    stop.cancel();
    let e = kern_occt::file::read(&Ctx::new(0, stop), text.as_bytes(), &|_, _| {}).err().unwrap();
    assert_eq!(e.kind, ErrorKind::Cancelled);
}

#[test]
fn bodies_are_seen_while_the_file_is_read() {
    use kern_math::{Aabb3, Transform};
    use kern_occt::{Body, file::Eyes};
    use std::sync::Mutex;
    #[derive(Default)]
    struct Look { all: Mutex<Option<(Aabb3, usize)>>, met: Mutex<Vec<(usize, u64)>> }
    impl Eyes for Look {
        fn begins(&self, reach: Aabb3, faces: usize) { *self.all.lock().unwrap() = Some((reach, faces)); }
        fn ready(&self, body: &Body, places: &[(usize, Transform)]) { self.met.lock().unwrap().extend(places.iter().map(|p| { assert_eq!(p.1, Transform::IDENTITY); (p.0, body.id()) })); }
    }
    let look = Look::default();
    let r = kern_occt::file::read(&kern_script::kernel::Ctx::new(0, Default::default()), three().as_bytes(), &look).unwrap();
    let (reach, faces) = look.all.into_inner().unwrap().unwrap();
    // a ball has no corners but its poles
    assert!(faces == 13 && (reach.size().x - 40.5).abs() < 5.0 && reach.size().z > 4.9, "{faces} {reach:?}");
    let mut met = look.met.into_inner().unwrap();
    met.sort_unstable();
    assert_eq!(met, r.pieces.iter().map(|p| (p.nth, p.body.id())).collect::<Vec<_>>());
}

/// Half a ball in two pieces whose edges are splines from pole to pole, as some programs write them. At a pole every turn round the
/// axis is the same point: the edges went round it by up to a thousand million turns, and to weigh the part took all memory there is.
#[test]
fn edges_that_run_into_the_pole_of_a_ball_do_not_turn_round_it() {
    use std::fmt::Write;
    // (away from the axis, along it), as a public example has them
    let arc = [(0.0, -12.7), (1.540629909, -12.7), (4.742783297, -12.110249304), (8.971180957, -9.457699738), (11.976165926, -5.205256067), (13.065677286, 0.0),
        (11.976165926, 5.205256067), (8.971180957, 9.457699738), (4.742783297, 12.110249304), (1.540629909, 12.7), (0.0, 12.7)];
    let rough = [(0.0, -12.7), (1.651768787, -12.7), (4.991462284, -12.038731482), (9.212751514, -9.214036789), (12.039107209, -4.986593645), (13.03044138, 9.954e-6),
        (12.039102089, 4.986615749), (9.212734553, 9.214059526), (4.991441647, 12.038738622), (1.651757741, 12.7), (0.0, 12.7)];
    let knots = ["0.,0.116593576411525,0.24010687077535,0.368703409012711,0.5,0.631296590987289,0.75989312922465,0.883406423588475,1.",
        "0.,0.125000325430504,0.250000385043143,0.375000304875805,0.500000186355838,0.625000154096977,0.750000277779834,0.875000510451675,1."];
    let mut d = String::from("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;
#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n#2=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));\n#3=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-3),#1,'distance_accuracy_value','');\n#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('',''));
#6=CARTESIAN_POINT('',(0.,0.,0.));\n#7=DIRECTION('',(0.,0.,-1.));\n#8=DIRECTION('',(0.877582561890374,-0.479425538604201,0.));\n#9=AXIS2_PLACEMENT_3D('',#6,#7,#8);\n#10=SPHERICAL_SURFACE('',#9,12.7);
#11=DIRECTION('',(0.,1.,0.));\n#12=DIRECTION('',(1.,0.,0.));\n#13=AXIS2_PLACEMENT_3D('',#6,#11,#12);\n#14=PLANE('',#13);
#15=CARTESIAN_POINT('',(6.8E-16,0.,-12.7));\n#16=CARTESIAN_POINT('',(-1.8E-14,0.,12.7));\n#17=VERTEX_POINT('',#15);\n#18=VERTEX_POINT('',#16);\n");
    for (k, (side, line, knots)) in [((0.877582561890374, -0.479425538604201), arc, knots[0]), ((1.0, 0.0), rough, knots[1]), ((-1.0, 0.0), rough, knots[1])].into_iter().enumerate() {
        let n = 100 * (k + 1);
        for (i, (r, z)) in line.into_iter().enumerate() { writeln!(d, "#{}=CARTESIAN_POINT('',({:?},{:?},{z:?}));", n + i, r * side.0, r * side.1).unwrap(); }
        let inner: String = (1..10).map(|i| format!("#{},", n + i)).collect();
        writeln!(d, "#{}=B_SPLINE_CURVE_WITH_KNOTS('',3,(#15,{inner}#16),.UNSPECIFIED.,.F.,.U.,(4,1,1,1,1,1,1,1,4),({knots}),.UNSPECIFIED.);\n#{}=EDGE_CURVE('',#17,#18,#{},.T.);", n + 20, n + 21, n + 20).unwrap();
    }
    let mut faces = Vec::new();
    for (k, (on, there, back)) in [(10, 221, 121), (10, 121, 321), (14, 321, 221)].into_iter().enumerate() {
        let n = 400 + 10 * k;
        writeln!(d, "#{n}=ORIENTED_EDGE('',*,*,#{there},.T.);\n#{}=ORIENTED_EDGE('',*,*,#{back},.F.);\n#{}=EDGE_LOOP('',(#{n},#{}));\n#{}=FACE_OUTER_BOUND('',#{},.T.);\n#{}=ADVANCED_FACE('',(#{}),#{on},.T.);",
            n + 1, n + 2, n + 1, n + 3, n + 2, n + 4, n + 3).unwrap();
        faces.push(format!("#{}", n + 4));
    }
    writeln!(d, "#500=CLOSED_SHELL('',({}));\n#501=MANIFOLD_SOLID_BREP('',#500);\n#502=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#501),#5);\nENDSEC;\nEND-ISO-10303-21;", faces.join(",")).unwrap();
    if let Some(f) = std::env::var_os("KEEP") { std::fs::write(f, &d).unwrap() }
    let l = Occt.read(&kern_script::kernel::Ctx::new(0, Default::default()), d.as_bytes()).unwrap_or_else(|e| panic!("{}", e.message));
    assert_eq!(l.len(), 1);
    let m = l[0].mass().unwrap();
    near(m.volume, std::f64::consts::TAU / 3.0 * 12.7f64.powi(3), 1e-3, "volume");
    near(m.area, 3.0 * std::f64::consts::PI * 12.7 * 12.7, 1e-3, "area");
    assert_eq!(Occt.check(&l[0]).unwrap(), Vec::<String>::new());
}

/// Sizes that nothing has: the search for a point on such an edge had no end. What names one is left out or read for what it says.
#[test]
fn numbers_without_measure_in_a_file_are_answered_soon() {
    let file = |src: &str| {
        let r = Runner::new(Occt).run(&format!("{src}\nexport(b,\"b.step\")"), &Options::default());
        String::from_utf8(r.exports[0].bytes.clone()).unwrap()
    };
    let read = |text: &str| Occt.read(&kern_script::kernel::Ctx::new(0, Default::default()), text.as_bytes());
    let (ball, block) = (file("b=sphere(10)-cylinder(3,30).at(0,0,-15)"), file("b=loft(rect(20,20),circle(8).at(0,0,30))"));
    let t = std::time::Instant::now();
    for wild in ["1.E+999", "1.E+300", "-1.E+30", "1.E+14"] {
        // the radius of the bore
        let text = ball.replace(",3.);", &format!(",{wild});")).replace(",3.0);", &format!(",{wild});"));
        assert_ne!(text, ball);
        assert!(read(&text).map_or(true, |l| l.is_empty()), "a radius of {wild}");
        // one place
        let at = block.find("-5.6568542494923").unwrap();
        let text = format!("{}{wild}{}", &block[..at], &block[at + block[at..].find([',', ')']).unwrap()..]);
        assert!(read(&text).map_or(true, |l| l.iter().all(|b| Occt.faces(b).unwrap().len() < 7)), "a place at {wild}");
    }
    // a direction says only where to, however long it is
    let long = ball.replace("DIRECTION('',(0.,0.,1.0))", "DIRECTION('',(0.,0.,1.E+300))");
    assert_ne!(long, ball);
    near(read(&long).unwrap()[0].mass().unwrap().volume, read(&ball).unwrap()[0].mass().unwrap().volume, 1e-9, "volume");
    assert!(t.elapsed().as_secs() < 60, "{:?}", t.elapsed());
}

/// A wall around a free form whose knots go on beyond its ends, as some programs write what closes, and whose rims begin elsewhere than it
/// does. The wall came inside out, and a public example weighed 2 % too much.
#[test]
fn a_closed_wall_with_knots_beyond_its_ends() {
    use std::fmt::Write;
    let ring = [(10.0, 0.0), (8.0, 9.0), (0.0, 7.0), (-6.0, 8.0), (-11.0, 0.0), (-7.0, -8.0), (0.0, -12.0), (9.0, -7.0)];
    let (all, ones) = ((-3..=11).map(|k| format!("{k}.")).collect::<Vec<_>>().join(","), ["1"; 15].join(","));
    for from in [0, 3, 6] {
        let mut d = String::from("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;
#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n#2=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));\n#3=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-3),#1,'distance_accuracy_value','');\n#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('',''));
#6=CARTESIAN_POINT('',(0.,0.,0.));\n#7=CARTESIAN_POINT('',(0.,0.,20.));\n#8=DIRECTION('',(0.,0.,1.));\n#9=DIRECTION('',(0.,0.,-1.));\n#10=DIRECTION('',(1.,0.,0.));
#11=AXIS2_PLACEMENT_3D('',#6,#9,#10);\n#12=AXIS2_PLACEMENT_3D('',#7,#8,#10);\n#13=PLANE('',#11);\n#14=PLANE('',#12);\n");
        let eleven = |n: usize, r: usize| (0..11).map(|i| format!("#{}", n + (i + r) % 8)).collect::<Vec<_>>().join(",");
        for (n, z, r) in [(100, 0.0, 0), (200, 20.0, from)] {
            for (i, (x, y)) in ring.iter().enumerate() { writeln!(d, "#{}=CARTESIAN_POINT('',({x:?},{y:?},{z:?}));", n + i).unwrap(); }
            // where the rim begins
            let p = [0, 1, 2].map(|i| ring[(i + r) % 8]);
            writeln!(d, "#{}=CARTESIAN_POINT('',({:?},{:?},{z:?}));\n#{}=VERTEX_POINT('',#{});", n + 10, (p[0].0 + 4.0 * p[1].0 + p[2].0) / 6.0, (p[0].1 + 4.0 * p[1].1 + p[2].1) / 6.0, n + 11, n + 10).unwrap();
            writeln!(d, "#{}=B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.UNSPECIFIED.,.T.,.F.,({ones}),({all}),.UNSPECIFIED.);\n#{}=EDGE_CURVE('',#{},#{},#{},.T.);", n + 12, eleven(n, r), n + 13, n + 11, n + 11, n + 12).unwrap();
            writeln!(d, "#{}=ORIENTED_EDGE('',*,*,#{},.T.);\n#{}=ORIENTED_EDGE('',*,*,#{},.F.);\n#{}=EDGE_LOOP('',(#{}));\n#{}=EDGE_LOOP('',(#{}));", n + 14, n + 13, n + 15, n + 13, n + 16, n + 14, n + 17, n + 15).unwrap();
        }
        writeln!(d, "#300=B_SPLINE_SURFACE_WITH_KNOTS('',3,1,({}),.UNSPECIFIED.,.T.,.F.,.F.,({ones}),(2,2),({all}),(0.,1.),.UNSPECIFIED.);", (0..11).map(|i| format!("(#{},#{})", 100 + i % 8, 200 + i % 8)).collect::<Vec<_>>().join(",")).unwrap();
        writeln!(d, "#301=FACE_BOUND('',#116,.T.);\n#302=FACE_BOUND('',#217,.T.);\n#303=ADVANCED_FACE('',(#301,#302),#300,.T.);\n#304=FACE_OUTER_BOUND('',#117,.T.);\n#305=ADVANCED_FACE('',(#304),#13,.T.);\n#306=FACE_OUTER_BOUND('',#216,.T.);\n#307=ADVANCED_FACE('',(#306),#14,.T.);
#308=CLOSED_SHELL('',(#303,#305,#307));\n#309=MANIFOLD_SOLID_BREP('',#308);\n#310=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#309),#5);\nENDSEC;\nEND-ISO-10303-21;").unwrap();
        let l = Occt.read(&kern_script::kernel::Ctx::new(0, Default::default()), d.as_bytes()).unwrap_or_else(|e| panic!("{}", e.message));
        assert_eq!(l.len(), 1);
        assert_eq!(Occt.check(&l[0]).unwrap(), Vec::<String>::new(), "a rim from {from}");
        let lid = Occt.faces(&l[0]).unwrap().iter().find(|f| matches!(f.kind, kern_script::kernel::FaceKind::Flat { .. })).unwrap().area;
        near(l[0].mass().unwrap().volume, 20.0 * lid, 1e-7, "volume");
    }
}
