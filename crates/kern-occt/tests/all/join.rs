//! How faces meet along edges, against joins whose gap, angle and jump of the bend are known by formula.
use crate::common::run;

/// Gap in mm, angle in degrees and jump in percent, as the script prints them.
pub fn seam(src: &str) -> [f64; 3] {
    let r = run(src);
    assert!(r.ok() && r.warnings.is_empty(), "{src}\n{r}");
    let s = r.output.last().unwrap_or_else(|| panic!("{src} prints nothing")).1.trim_matches(['[', ']']).to_string();
    let v: Vec<f64> = s.split(',').map(|x| x.trim().parse().unwrap_or_else(|_| panic!("{src}: {s}"))).collect();
    [v[0], v[1], v[2]]
}

/// Lines drawn in x and y and pulled along z meet in upright edges, bodies beside each other in `a` and `b`.
const KNOWN: &[(&str, &str, [f64; 3])] = &[
    ("two halves of a plane", "a=path([0,0],[20,0]).extrude(30)\nb=path([20,0],[45,0]).extrude(30)", [0.0, 0.0, 0.0]),
    ("planes at 30°", "a=path([0,0],[20,0]).extrude(30)\nb=path([20,0],[20+20*cos(30),20*sin(30)]).extrude(30)", [0.0, 30.0, 0.0]),
    ("a plane and a round of 10", "a=path([0,0],[20,0]).extrude(30)\nb=path([20,0],arc([20+10*sin(40),10-10*cos(40)],[30,10])).extrude(30)", [0.0, 0.0, 100.0]),
    ("rounds of 20 and 30, both to the left", "a=path([-20,20],arc([-20*sin(45),20-20*cos(45)],[0,0])).extrude(30)\nb=path([0,0],arc([30*sin(20),30-30*cos(20)],[30*sin(50),30-30*cos(50)])).extrude(30)", [0.0, 0.0, 100.0 / 3.0]),
    ("rounds of 20 and 30 to different sides", "a=path([-20,20],arc([-20*sin(45),20-20*cos(45)],[0,0])).extrude(30)\nb=path([0,0],arc([30*sin(20),30*cos(20)-30],[30*sin(50),30*cos(50)-30])).extrude(30)", [0.0, 0.0, 500.0 / 3.0]),
    ("a tube and a half ball on it", "a=circle(20).outline().extrude(30)\nb=path([20,30],arc([20*cos(45),30+20*sin(45)],[0,50])).revolve()", [0.0, 0.0, 100.0]),
    ("rings with sections of 10 and 25", "a=path([40,0],arc([30+10*cos(45),10*sin(45)],[30,10])).revolve()\nb=path([30,10],arc([30-25*sin(20),25*cos(20)-15],[30-25*sin(40),25*cos(40)-15])).revolve()", [0.0, 0.0, 60.0]),
    ("an ellipse and the round of its end", "a=path([20,0],ellipse_arc([0,0],[20,0],[0,10],[0,10])).extrude(30)\nb=path([20,0],arc([15+5*cos(30),-5*sin(30)],[15,-5])).extrude(30)", [0.0, 0.0, 0.0]),
    ("an ellipse and a round of 6", "a=path([20,0],ellipse_arc([0,0],[20,0],[0,10],[0,10])).extrude(30)\nb=path([20,0],arc([14+6*cos(30),-6*sin(30)],[14,-6])).extrude(30)", [0.0, 0.0, 100.0 / 6.0]),
    ("a step of 0.02", "a=path([0,0],[20,0]).extrude(30)\nb=path([20,0.02],[45,0.02]).extrude(30)", [0.02, 0.0, 0.0]),
    ("0.004 apart, 0.3° turned, a round of 50 and one of 40", "a=path([-50*sin(30),50-50*cos(30)],arc([-50*sin(15),50-50*cos(15)],[0,0])).extrude(30)\nb=path([0,0],arc([40*sin(15),40-40*cos(15)],[40*sin(30),40-40*cos(30)])).extrude(30).rotate(Z,0.3).at(0,-0.004,0)", [0.004, 0.3, 20.0]),
];

#[test]
fn joins_known_by_formula() {
    let bad = std::sync::Mutex::new(vec![]);
    crate::common::all(KNOWN, |(what, src, want)| {
        // From one surface square to the other it is a little shorter than between their edges, where they stand at an angle.
        let ok = |how: &str, src: String, k: f64| {
            let is = seam(&src);
            if (is[0] - want[0] * k).abs() > 1e-7 * k.max(1.0) + 2e-5 * want[0] * k || (is[1] - want[1]).abs() > 1e-5 + 2e-4 * want[1] || (is[2] - want[2]).abs() > 1e-3 { bad.lock().unwrap().push(format!("{what}, {how}: {is:?} instead of {want:?}")); }
        };
        let at = match what { w if w.contains("half ball") => "near(20,0,30)", w if w.contains("rings") => "near(30,0,10)", w if w.contains("sides") => "Z,near(0,0,15.1)", w if w.contains("0.004") || w.contains("30,") => "Z,near(0,0,15)", _ => "Z,near(20,0,15)" };
        ok("side by side", format!("{src}\nprint(seam(a.edges({at}),to=b))"), 1.0);
        ok("the other way", format!("{src}\nprint(seam(b.edges({at}),to=a))"), 1.0);
        // Joined, wherever they stand, at other sizes too.
        for (how, turn, k) in [("sewn", "", 1.0), ("turned", ".rotate([1,2,3],37).at(70,-20,11)", 1.0), ("mirrored", ".mirror([1,2,0])", 1.0), ("small", ".scale(0.05)", 0.05), ("large", ".scale(40)", 40.0)] {
            // Two pieces of one plane become one face.
            if what.contains("halves") { continue; }
            ok(how, format!("{src}\nc=sew(a{turn},b{turn},gap={})\nprint(seam(c))", 0.05 * k), k);
        }
    });
    let bad = bad.into_inner().unwrap();
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// The bending of the body at every corner of its triangles, against what is known by formula.
#[test]
fn bows_known_by_formula() {
    use kern_occt::show::{Fine, bows, show};
    let fine = Fine { chord: 0.02, turn: 0.1, small: 0.0 };
    for (src, want) in [
        ("b=sphere(10)", vec![[0.1, 0.1]]),
        ("b=cylinder(10,30)", vec![[0.1, 0.0], [0.0, 0.0]]),
        ("b=box(40,40,20)-cylinder(10,60)", vec![[0.0, 0.0], [0.0, -0.1]]),
        ("b=box(10,10,10).rotate(X,30).at(3,2,1)", vec![[0.0, 0.0]]),
    ] {
        let b = &crate::common::bodies(src, "b")[0];
        let (s, k) = (show(b, fine).unwrap(), bows(b, fine).unwrap());
        assert_eq!(s.at.len(), k.len(), "{src}");
        for (p, k) in s.at.iter().zip(&k) { assert!(want.iter().any(|w| (w[0] - k[0]).abs() < 1e-7 && (w[1] - k[1]).abs() < 1e-7), "{src} at {p:?}: {k:?}"); }
        for w in want { assert!(k.iter().any(|k| (w[0] - k[0]).abs() < 1e-7 && (w[1] - k[1]).abs() < 1e-7), "{src}: no {w:?}"); }
    }
    // a ring of 30 with a section of 10: 1/10 one way, cos / (30 + 10 cos) the other
    let b = &crate::common::bodies("b=circle(10).at(30,0).revolve()", "b")[0];
    let (s, k) = (show(b, fine).unwrap(), bows(b, fine).unwrap());
    for (p, k) in s.at.iter().zip(&k) {
        let r = p.x.hypot(p.y);
        let w = (r - 30.0) / 10.0 / r;
        assert!((k[0] - 0.1).abs() < 1e-7 && (k[1] - w).abs() < 1e-7, "{p:?}: {k:?}, want {w}");
    }
}
