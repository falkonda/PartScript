//! A hole through a stack of plates that were joined is one face again, wherever the lines of its parts begin.
use kern_math::{Frame, Vec3};
use kern_occt::{Body, Occt};
use kern_script::kernel::*;

#[test]
fn a_hole_through_a_stack_is_one_face() {
    let cx = Ctx::new(1, Default::default());
    let v = Vec3::new;
    let across = Occt.cylinder(&cx, &Frame::new(v(15.0, 15.0, 2.5), Vec3::X, Vec3::Z).unwrap(), 0.7, 30.0).unwrap();
    // where the lines of the lower, the middle and the upper part begin
    for [x, y, z] in [[0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 1.0, 2.0], [2.0, 0.0, 1.0], [3.0, 3.0, -1.0]] {
        for (hole, cone, round) in [(false, false, false), (false, true, false), (true, false, false), (true, true, false), (false, false, true), (true, false, true)] {
            let plate = |x: f64, low: f64, high: f64| -> Body {
                let b = Occt.cuboid(&cx, &Frame::WORLD.with_origin(v(0.0, 0.0, low)), v(30.0, 30.0, high - low)).unwrap();
                let f = Frame::new(v(15.0, 15.0, -1.0), Vec3::Z, v(x.cos(), x.sin(), 0.0)).unwrap();
                let c = if cone { Occt.cone(&cx, &f, 4.0, 6.0, 9.0) } else { Occt.cylinder(&cx, &f, 4.0, 9.0) }.unwrap();
                let both = [&c, &across];
                let b = Occt.boolean(&cx, BoolOp::Difference, &[&b], if hole { &both } else { &both[..1] }).unwrap().remove(0);
                // the line of the round begins where that of the hole does, so the edge has to end there
                let rims: Vec<(usize, f64)> = b.edges().unwrap().iter().enumerate().filter(|(_, e)| round && matches!(e.kind, EdgeKind::Circle { r, .. } if r == 4.0) && (e.mid.z < 1e-9 || e.mid.z > 7.0 - 1e-9)).map(|(i, _)| (i, 0.3)).collect();
                if rims.is_empty() { b } else { Occt.fillet(&cx, &b, &rims).unwrap() }
            };
            let (parts, whole) = ([plate(x, 0.0, 2.0), plate(y, 2.0, 3.5), plate(z, 3.5, 7.0)], plate(x, 0.0, 7.0));
            let one = Occt.boolean(&cx, BoolOp::Union, &parts.iter().collect::<Vec<_>>(), &[]).unwrap();
            let what = format!("lines at {x} {y} {z}, a hole across {hole}, a cone {cone}, rounded {round}");
            assert_eq!(one.len(), 1, "{what}");
            let one = &one[0];
            assert_eq!(one.faces().unwrap().len(), whole.faces().unwrap().len(), "{what}");
            let (m, n) = (one.mass().unwrap(), whole.mass().unwrap());
            assert!((m.volume - n.volume).abs() < 1e-6 && (m.area - n.area).abs() < 1e-6, "{what}: {m:?} {n:?}");
            assert!(Occt.check(one).unwrap().is_empty(), "{what}");
        }
    }
}

/// A round bar with a step at its foot, written without the line that opens its round face. Its upper rim begins where the lower
/// one has no corner.
fn bar(places: &[f64]) -> String {
    let mut all: Vec<String> = [
        "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))", "(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))", "(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())",
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#1,'distance_accuracy_value','')", "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#4)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('',''))",
    ].map(String::from).to_vec();
    let mut put = |s: String| { all.push(s); format!("#{}", all.len()) };
    let (up, out, back) = (put("DIRECTION('',(0.,0.,1.))".into()), put("DIRECTION('',(1.,0.,0.))".into()), put("DIRECTION('',(0.,-1.,0.))".into()));
    let mut point = |x: f64, y: f64, z: f64| put(format!("CARTESIAN_POINT('',({x:?},{y:?},{z:?}))"));
    let corners = [point(0.0, 3.0, 0.0), point(0.0, -3.0, 0.0), point(0.0, 3.0, 2.0), point(0.0, -3.0, 2.0), point(3.0 * 0.2f64.cos(), 3.0 * 0.2f64.sin(), 8.0)];
    let middles = [point(0.0, 0.0, 0.0), point(0.0, 0.0, 2.0), point(0.0, 0.0, 8.0)];
    let v = corners.clone().map(|p| put(format!("VERTEX_POINT('',{p})")));
    let level = middles.clone().map(|p| put(format!("AXIS2_PLACEMENT_3D('',{p},{up},{out})")));
    let upright = put(format!("AXIS2_PLACEMENT_3D('',{},{out},{up})", middles[0]));
    let flat = [&level[0], &level[1], &level[2], &upright].map(|a| put(format!("PLANE('',{a})")));
    let circles = level.clone().map(|a| put(format!("CIRCLE('',{a},3.)")));
    let mut line = |p: &str, d: &str| { let w = put(format!("VECTOR('',{d},1.)")); put(format!("LINE('',{p},{w})")) };
    let lines = [line(&corners[0], &up), line(&corners[1], &up), line(&corners[0], &back), line(&corners[2], &back)];
    let mut edge = |a: usize, b: usize, c: &str| put(format!("EDGE_CURVE('',{},{},{c},.T.)", v[a], v[b]));
    let e = [edge(0, 1, &circles[0]), edge(3, 2, &circles[1]), edge(4, 4, &circles[2]), edge(0, 2, &lines[0]), edge(1, 3, &lines[1]), edge(0, 1, &lines[2]), edge(2, 3, &lines[3])];
    let mut border = |l: &[(usize, bool)]| {
        let l: Vec<String> = l.iter().map(|(i, on)| put(format!("ORIENTED_EDGE('',*,*,{},{})", e[*i], if *on { ".T." } else { ".F." }))).collect();
        let l = put(format!("EDGE_LOOP('',({}))", l.join(",")));
        put(format!("FACE_BOUND('',{l},.T.)"))
    };
    let wall = [border(&[(0, true), (4, true), (1, true), (3, false)]), border(&[(2, false)])].join(",");
    let rest = [border(&[(0, false), (5, true)]), border(&[(1, false), (6, false)]), border(&[(2, true)]), border(&[(5, false), (3, true), (6, true), (4, false)])];
    let round = put(format!("CYLINDRICAL_SURFACE('',{},3.)", level[0]));
    let mut faces = vec![put(format!("ADVANCED_FACE('',({wall}),{round},.T.)"))];
    for (i, b) in rest.iter().enumerate() { faces.push(put(format!("ADVANCED_FACE('',({b}),{},{})", flat[i], if i < 2 { ".F." } else { ".T." }))); }
    let shell = put(format!("CLOSED_SHELL('',({}))", faces.join(",")));
    let solid = put(format!("MANIFOLD_SOLID_BREP('',{shell})"));
    let mut shape = put(format!("ADVANCED_BREP_SHAPE_REPRESENTATION('',({solid}),#5)"));
    if !places.is_empty() {
        let map = put(format!("REPRESENTATION_MAP({},{shape})", level[0]));
        let items: Vec<String> = places.iter().map(|x| {
            let p = put(format!("CARTESIAN_POINT('',({x:?},0.,0.))"));
            let a = put(format!("AXIS2_PLACEMENT_3D('',{p},{up},{out})"));
            put(format!("MAPPED_ITEM('',{map},{a})"))
        }).collect();
        shape = put(format!("SHAPE_REPRESENTATION('',({}),#5)", items.join(",")));
    }
    let app = put("APPLICATION_CONTEXT('')".into());
    let about = put(format!("PRODUCT_CONTEXT('',{app},'mechanical')"));
    let part = put(format!("PRODUCT('a','a','',({about}))"));
    let made = put(format!("PRODUCT_DEFINITION_FORMATION('','',{part})"));
    let about = put(format!("PRODUCT_DEFINITION_CONTEXT('part definition',{app},'design')"));
    let part = put(format!("PRODUCT_DEFINITION('','',{made},{about})"));
    let part = put(format!("PRODUCT_DEFINITION_SHAPE('','',{part})"));
    put(format!("SHAPE_DEFINITION_REPRESENTATION({part},{shape})"));
    let data: String = all.iter().enumerate().map(|(i, s)| format!("#{}={s};\n", i + 1)).collect();
    format!("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));\nENDSEC;\nDATA;\n{data}ENDSEC;\nEND-ISO-10303-21;\n")
}

/// Reading takes a line between two corners then, which runs aslant around the bar here. A cut across such a line can lose what lies
/// on the other side of it.
#[test]
fn a_round_face_without_a_line_gets_one_straight_up() {
    let cx = Ctx::new(1, Default::default());
    for places in [&[][..], &[0.0, 10.0, 20.0]] {
        let all = Occt.read(&cx, bar(places).as_bytes()).unwrap();
        assert_eq!(all.len(), places.len().max(1));
        for (i, b) in all.iter().enumerate() {
            let x = places.get(i).copied().unwrap_or(0.0);
            // The rim is one circle still.
            assert_eq!((b.faces().unwrap().len(), b.edges().unwrap().len()), (5, 7));
            assert!(Occt.check(b).unwrap().is_empty());
            let c = b.bounds().unwrap();
            assert!((c.min.x + 3.0 - x).abs() < 1e-4 && (c.max.x - 3.0 - x).abs() < 1e-4, "{c:?}");
            for (low, high) in [(-1.0, 3.0), (-1.0, 1.0), (2.5, 6.0), (0.5, 7.5), (1.0, 9.0), (5.0, 9.0)] {
                let slab = Occt.cuboid(&cx, &Frame::WORLD.with_origin(Vec3::new(x - 5.0, -5.0, low)), Vec3::new(10.0, 10.0, high - low)).unwrap();
                let volume = |op| Occt.boolean(&cx, op, &[b], &[&slab]).unwrap().iter().map(|b| b.mass().unwrap().volume).sum::<f64>() / (4.5 * std::f64::consts::PI);
                let part = |foot: f64| f64::min(high, 8.0) - low.max(foot).min(high);
                let inside = part(0.0) + part(2.0);
                let (a, c) = (volume(BoolOp::Intersection), volume(BoolOp::Difference));
                assert!((a - inside).abs() < 1e-6 && (c - 14.0 + inside).abs() < 1e-6, "{low} to {high}: {a} and {c}, not {inside}");
            }
        }
    }
}
