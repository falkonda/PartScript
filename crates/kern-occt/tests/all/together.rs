//! Parts put together by their faces.
use crate::common::*;

#[test]
fn parts_lie_face_to_face() {
    let cases = [
        // Only moved, though its bottom is not at z=0.
        ("print(box(10,6,4).at(3,3,7).on(b,top,by=bottom).box)", "[[-5,-3,10],[5,3,14]]"),
        ("print(box(10,6,4).on(b,top,by=bottom,gap=0.5).box)", "[[-5,-3,10.5],[5,3,14.5]]"),
        ("print(box(10,6,4).on(b,right,by=left).box)", "[[20,-3,3],[30,3,7]]"),
        // Its top comes to lie on the top.
        ("c=cone(4,2,6).on(b,top,by=top)\nprint(c.box,c.faces(top).count)", "[[-4,-4,10],[4,4,16]] 1"),
        ("print(box(2,2,4).on(b,gap=-1).box)", "[[-1,-1,9],[1,1,13]]"),
        ("print([box(2,2,4),box(4,4,1)][1].on(b.faces(right),by=top).box)", "[[20,-2,3],[21,2,7]]"),
        ("print(rect(2,2).on(b,top,gap=2).extrude(1).box)", "[[-1,-1,12],[1,1,13]]"),
    ];
    all(&cases, |(src, want)| { let r = run(&format!("b=box(40,30,10)\n{src}")); assert!(r.ok() && r.output[0].1 == *want, "{src}: {r}"); });
}

#[test]
fn a_hole_takes_a_part_at_its_mouth() {
    let cases = [
        ("b.hole(4,at=grid(2,2,20))\np=cylinder(1,3).on(b,concave)\nprint(p.solids,p.box)", "4 [[-11,-11,10],[11,11,13]]"),
        ("b.hole(4)\nprint(circle(1).on(b,concave).extrude(2).box)", "[[-1,-1,10],[1,1,12]]"),
        // A blind hole from below, and one at an angle.
        ("b.hole(4,depth=5,on=bottom)\nprint(cylinder(1,3).on(b,round).box)", "[[-1,-1,-3],[1,1,0]]"),
        ("b.hole(4,on=right,depth=5)\nc=b.rotate(Y,30)\nprint(dist(cylinder(1,3).on(c,round),cylinder(1,3).on(b,round).rotate(Y,30)),cylinder(1,3).on(c,round).volume)", "0 9.42478"),
        // The step of a counterbore, its rim, and the wide end of a countersink.
        ("b.hole(4,cbore=[8,3])\nprint(cylinder(1,1).on(b,round,d=4).box,cylinder(1,1).on(b,round,d=8).box)", "[[-1,-1,7],[1,1,8]] [[-1,-1,10],[1,1,11]]"),
        ("b.hole(4,csink=[8,90])\nprint(cylinder(1,1).on(b,cone).box)", "[[-1,-1,10],[1,1,11]]"),
        // The free end of a pin.
        ("b+=cylinder(3,5).at(z=10)\nprint(cylinder(1,1).on(b,round).box)", "[[-1,-1,15],[1,1,16]]"),
    ];
    all(&cases, |(src, want)| { let r = run(&format!("b=box(40,30,10)\n{src}")); assert!(r.ok() && r.output[0].1 == *want, "{src}: {r}"); });
}

#[test]
fn what_does_not_fit_is_explained() {
    let cases = [
        ("b.hole(4,cbore=[8,3])\ncylinder(1,1).on(b,round)", "around the same axis"),
        ("b.fillet(2,Z)\ncylinder(1,1).on(b,round)", "no round end that is open"),
        ("b.hole(4)\ncylinder(1,1).on(b,round or top)", "other faces too"),
        ("cylinder(1,1).on(b,top,by=round)", "by= is a curved face"),
        ("cylinder(1,1).on(XZ,by=top)", "by= needs a body"),
        ("b.hole(4,at=[[-10,0],[10,0]])\ncircle(1).on(b,concave)", "matches 2 holes"),
        ("circle(1).on(b,by=top)", "by= is for bodies"),
    ];
    all(&cases, |(src, want)| { let r = run(&format!("b=box(40,30,10)\n{src}")); assert!(!r.ok() && r.to_string().contains(want), "{src}: {r}"); });
}

/// Volumes against the same thing cut by hand.
#[test]
fn holes_start_on_round_places_too() {
    let cases = [
        ("b=sphere(20)", "b.hole(5)", "cylinder(2.5,60,center=True)"),
        ("b=sphere(20)", "b.hole(5,depth=8)", "cylinder(2.5,30).at(z=12)"),
        ("b=sphere(20)", "b.hole(4,on=right,cbore=[8,3])", "[cylinder(2,60,axis=X,center=True),cylinder(4,30,axis=X).at(17)]"),
        ("b=cylinder(10,60,axis=X).at(-30)", "b.hole(4,at=[[-20,0],[20,3]],on=front,depth=5)", "[cylinder(2,30,axis=-Y).at(-20,-5,0),cylinder(2,30,axis=-Y).at(20,-(100-9)**0.5+5,3)]"),
        ("b=cylinder(10,60)", "b.hole(4,at=[0,30],on=front,csink=[8,90])", "[cylinder(2,60,axis=Y,center=True).at(z=30),cone(2,4,2).rotate(X,90).at(0,-8,30),cylinder(4,20,axis=-Y).at(0,-10,30)]"),
    ];
    all(&cases, |(b, hole, by_hand)| {
        let r = run(&format!("{b}\nc=b-{by_hand}\n{hole}\nprint(b.valid,abs(b.volume/c.volume-1)<1e-6,b.volume,c.volume)"));
        assert!(r.ok() && r.output[0].1.starts_with("True True"), "{hole}: {r}");
    });
}

/// A twist keeps every level, so the volume stays that of the straight one.
#[test]
fn a_twisted_shape_keeps_its_volume() {
    let cases = [("rect(20,20,r=3)", "30,twist=90"), ("rect(20,8)-circle(2)", "30,twist=-200"), ("rect(20,20)-circle(3).at(5,0)", "20,twist=45,center=True"), ("gear(2,20)", "12,twist=15"), ("circle(4).at(6,0)", "40,twist=720,at=[0,0]"), ("circle(4).at(6,0)", "10,twist=90"), ("circle(5)-ellipse(2,1)", "10,twist=90"), ("poly([0,0],[9,0],[0,9])", "20,twist=120"), ("circle(5)", "10,twist=30"), ("rect(20,20).on(YZ)", "10,twist=30")];
    all(&cases, |(s, how)| {
        let r = run(&format!("a={s}\nb=a.extrude({how})\nc=a.extrude({})\nprint(b.valid,abs(b.volume/c.volume-1)<2e-5,b.volume/c.volume-1)", how.split(',').next().unwrap()));
        assert!(r.ok() && r.output[0].1.starts_with("True True"), "{s} {how}: {r}");
    });
}

/// A twisted bar and its mirror image become parallel towards the end where they meet. The line between two of their faces ended a thousandth
/// of a millimetre before it, and a whole piece stayed where it had to go: 6,933 mm³ in one order, 6,684 in the other, and nothing at all
/// for what they share.
#[test]
fn a_twisted_bar_and_its_mirror_image_add_up() {
    for (w, h, turn) in [(16, 16, 30), (16, 28, 120), (5, 20, 175)] {
        let text = format!("a=box(30,{w},{h}).twist({turn},axis=X)\nb=a.mirror(Y)\nc=a+b\nd=b+a\ne=a&b\nf=a-b\ng=b-a");
        let r = run(&text);
        assert!(r.ok(), "{r}");
        let v = |n: &str| r.bodies.iter().find(|b| b.0 == n).unwrap().1.iter().map(|b| b.mass().unwrap().volume).sum::<f64>();
        let (a, both) = (v("a"), v("e"));
        assert!(both > 0.1 * a);
        for (n, should) in [("b", a), ("c", 2.0 * a - both), ("d", 2.0 * a - both), ("f", a - both), ("g", a - both)] { assert!((v(n) - should).abs() < 1e-4 * a, "{text}\n{n} is {} and not {should}", v(n)); }
    }
}

/// What the kernel gets wrong all the same is refused, and never handed out: these two share two thirds of each other, and nothing was said
/// to be left.
#[test]
fn a_wrong_piece_is_never_handed_out() {
    let r = run("a=cylinder(d=20,h=30).at(5,0,0).twist(90,axis=X)\nb=a.mirror(Y)\nc=a&b");
    if let Some(c) = r.bodies.iter().find(|b| b.0 == "c") { let v: f64 = c.1.iter().map(|b| b.mass().unwrap().volume).sum(); assert!(v > 3000.0, "{v}"); }
    assert!(!r.to_string().contains("do not overlap"), "{r}");
}

/// A hole that breaks through a side parts the edge above it. Rounds and chamfers went on along the whole of it only up to a size, and then
/// stopped after the chosen side without a word. Made before the hole or after it, the part has to be the same.
#[test]
fn a_gap_in_an_edge_stops_no_round() {
    let cases: Vec<(&str, f64)> = ["fillet", "chamfer"].into_iter().flat_map(|c| [0.5, 1.0, 1.5, 1.9, 2.0].map(|r| (c, r))).collect();
    all(&cases, |(call, r)| {
        let part = "b=rect(36,20,r=2).extrude(25)\n";
        let (hole, edge) = ("b-=cylinder(d=8,h=30).at(-6,-13,0)\n", format!("b.{call}({r},near(18,0,25))\n"));
        let v = |s: &str| { let r = run(s); assert!(r.ok() && !r.to_string().contains("only the chosen"), "{s}\n{r}"); r.bodies[0].1.iter().map(|b| b.mass().unwrap().volume).sum::<f64>() };
        let (a, b) = (v(&format!("{part}{edge}{hole}")), v(&format!("{part}{hole}{edge}")));
        assert!((a - b).abs() < 1e-3, "{call} {r}: {a} and {b}");
    });
    let r = run("b=rect(36,20,r=2).extrude(25)\nb-=cylinder(d=8,h=30).at(-6,-13,0)\nb.fillet(4,near(18,0,25))");
    assert!(r.ok() && r.to_string().contains("only the chosen edges were rounded"), "{r}");
}

/// The same in a round edge. A notch in a round foot was filled up inside and made wide on the other side of the foot, by 25 mm³ of
/// 300, and a chamfer on a round end stopped straight across before a hole.
#[test]
fn a_gap_in_a_round_edge_stops_no_round() {
    let foot = "b=box(60,50,5).at(z=-5)+circle(16).extrude(18)\n";
    let notch = "w=box(5,5,60).rotate(Z,45).at(0,-13,-5)\n";
    let (two, far) = ("w=box(5,5,60).rotate(Z,45).at(0,-13,-5)+box(5,5,60).rotate(Z,45).at(0,13,-5)\n", "w=box(5,5,60).rotate(Z,45).at(0,-13,-5)+box(5,5,60).rotate(Z,45).at(13,0,-5)\n");
    let (slot, hole) = ("b=slot(40,20).extrude(18)\n", "w=cylinder(d=8,h=60).at(-15.3,9.6,-5)\n");
    let mut cases = vec![];
    for r in [0.5, 1.5, 2.9] {
        for w in [notch, two, far] { cases.push((foot, w, "fillet", r, "concave")); }
        cases.push((slot, hole, "chamfer", r, "top"));
        cases.push((slot, hole, "fillet", r, "top"));
    }
    all(&cases, |(part, w, call, r, edge)| {
        let v = |s: &str| { let r = run(s); assert!(r.ok() && !r.to_string().contains("only the chosen"), "{s}\n{r}"); r.bodies[0].1.iter().map(|b| b.mass().unwrap().volume).sum::<f64>() };
        let (a, b) = (v(&format!("{part}{w}b.{call}({r},{edge})\nb-=w\n")), v(&format!("{part}{w}b-=w\nb.{call}({r},{edge} and not w)\n")));
        assert!((a - b).abs() < 1e-3, "{w}{call} {r}: {a} and {b}");
    });
}

/// The flat side of a rod that lies half in the end of a disc touched the corner where the seam of the disc begins. The port lost the line
/// between the two, and the cut took nothing away, without a word.
#[test]
fn a_rod_at_the_seam_of_a_disc_cuts_on_both_sides() {
    let rods: Vec<(f64, f64, &str)> = [2.0, 5.0, 6.0, 10.0].into_iter().flat_map(|d| [1.0, -1.0].into_iter().flat_map(move |s| ["X", "Y"].map(|a| (d, s, a)))).collect();
    all(&rods, |&(d, s, along)| {
        let turn = if along == "X" { format!("rotate(Y,90).at(-40,{},0)", s * d / 2.0) } else { format!("rotate(X,90).at({},40,0)", s * d / 2.0) };
        let v = |what: &str| { let r = run(&format!("b=circle(16).extrude(18){what}cylinder(d={d},h=80).{turn}")); assert!(r.ok(), "{r}"); r.bodies.last().unwrap().1.iter().map(|b| b.mass().unwrap().volume).sum::<f64>() };
        let n = 20_000;
        let shared = (0..n).map(|i| {
            let a = std::f64::consts::PI * (f64::from(i) + 0.5) / f64::from(n);
            let y = 0.5 * d * (1.0 + a.cos());
            2.0 * (256.0 - y * y).sqrt() * (0.5 * d * a.sin()).powi(2) * std::f64::consts::PI / f64::from(n)
        }).sum::<f64>();
        let whole = std::f64::consts::PI * 256.0 * 18.0;
        assert!((v("&") - shared).abs() < 1e-3 && (v("-") - (whole - shared)).abs() < 1e-3, "{d} {s} {along}");
    });
}

/// A rod whose side passes the pole of a ball by less than a thousandth of a millimetre cut nothing, without a word.
#[test]
fn a_rod_beside_the_pole_of_a_ball_goes_through() {
    all(&[3.000001, 3.00001, 3.0001, 3.001, 3.01, 2.999, 2.99], |&y: &f64| {
        let v = |what: &str| { let r = run(&format!("b=sphere(10){what}cylinder(d=6,h=40).at(0,{y},-20)")); assert!(r.ok(), "{y}: {r}"); r.bodies.last().unwrap().1.iter().map(|b| b.mass().unwrap().volume).sum::<f64>() };
        let (rings, round) = (1000, 400);
        let shared = (0..rings * round).map(|n| {
            let (p, a) = (3.0 * ((f64::from(n / round) + 0.5) / f64::from(rings)).sqrt(), std::f64::consts::TAU * (f64::from(n % round) + 0.5) / f64::from(round));
            2.0 * (100.0 - (p * a.cos()).powi(2) - (y + p * a.sin()).powi(2)).sqrt()
        }).sum::<f64>() * std::f64::consts::PI * 9.0 / f64::from(rings * round);
        let whole = 4000.0 / 3.0 * std::f64::consts::PI;
        assert!((v("&") - shared).abs() < 2e-3 && (v("-") - (whole - shared)).abs() < 2e-3, "{y}: {} {shared} {}", v("&"), v("-"));
    });
}

/// Where the kernel lost the line between two faces, the part is refused, or right.
#[test]
fn a_lost_line_is_never_passed_over() {
    all(&[("4.5+0.0000001", 90), ("4.5+0.0003", 37), ("1+0.0000003", 90)], |&(x, turn): &(&str, i32)| {
        let r = run(&format!("b=sphere(10)&cylinder(d={},h=40).at({x},0,-20).rotate(Z,{turn})", 2 * x[..1].parse::<i32>().unwrap() + i32::from(x.starts_with("4.5"))));
        assert!(!r.ok() || r.bodies.last().unwrap().1.iter().map(|b| b.mass().unwrap().volume).sum::<f64>() > 20.0, "{x} {turn}: {r}");
    });
}

/// Everything two bodies can be together, with a round rod in them that is twisted, and with the same rod plain. A twist does not change a
/// round rod, and the plain one is an exact cylinder.
#[track_caller]
fn twisted_as_plain(twisted: &str, plain: &str) {
    for how in ["a&b", "a+b", "a-b", "b-a"] {
        let v = |bodies: &str| { let r = run(&format!("def rod(r,h,t):\n  return circle(r).extrude(h,twist=t,center=True)\n{bodies}\nc={how}")); assert!(r.ok(), "{bodies} {how}: {r}"); r.bodies.iter().find(|b| b.0 == "c").unwrap().1.iter().map(|b| b.mass().unwrap().volume).sum::<f64>() };
        let (is, should) = (v(twisted), v(plain));
        assert!((is - should).abs() < 1e-5 * should.max(100.0), "{twisted} {how}: {is}, not {should}");
    }
}

/// A piece of 0.02 mm of the line between the two was forgotten where another one was parted at the seam of the cone. The union was two
/// bodies that lay in each other, with a word about bodies that do not touch.
#[test]
fn a_cone_and_a_twisted_rod() {
    all(&[60, 80, 90, 180, 270], |t| {
        let with = |t: i32| format!("a=cone(10,5,18).at(z=-9)\nb=rod(8,20,{t}).at(0,5,3)");
        twisted_as_plain(&with(*t), &with(0));
    });
}

/// Rods of the same size whose axes meet touch in two places, where two lines cross. Near them pieces of the lines were missing, or one
/// turned off into the other: some bodies were up to 1 % off without a word, others were refused.
#[test]
fn twisted_rods_of_one_size_cross() {
    let pairs = [
        (3, (23, 157), (33, -177), "X,90", -3), (2, (31, -198), (26, -111), "[0.13,0.83,0.02],89", 0), (7, (27, -131), (24, 15), "[-0.72,0.87,-0.28],162", 3),
        (8, (26, 191), (34, -10), "X,30", 0), (4, (22, -161), (31, 180), "X,60", 1), (8, (20, 90), (20, 90), "[1,2,3],37", 7),
    ];
    all(&pairs, |(r, a, b, turn, z)| {
        let with = |t: i32, u: i32| format!("a=rod({r},{},{t})\nb=rod({r},{},{u}).rotate({turn}).at(0,0,{z})", a.0, b.0);
        twisted_as_plain(&with(a.1, b.1), &with(0, 0));
    });
}

/// Lines that come back to the place where two bodies touch: a ring and a cut ball inside of it, and a waisted shape with itself on its side,
/// whose seam passes the place at a tenth of a millimetre. The place has to end each line, and pieces up to the seam have to stay.
#[test]
fn bodies_that_touch_and_cross() {
    let cases = [
        ("torus(11,4)", "(sphere(9)-box(30,30,30).at(15,15,0)).at(6,0,0)", 728.7083),
        ("loft(circle(9).at(0,0,-9),circle(5),circle(8).at(0,0,9))", "a.rotate(X,90)", 821.1060),
    ];
    all(&cases, |(a, b, shared)| {
        let r = run(&format!("a={a}\nb={b}\nc=(a&b).volume\nprint(c,(a+b).volume+c-a.volume-b.volume,(a-b).volume+c-a.volume,(b-a).volume+c-b.volume)"));
        assert!(r.ok(), "{a}: {r}");
        let v: Vec<f64> = r.output[0].1.split_whitespace().map(|x| x.parse().unwrap()).collect();
        assert!((v[0] - shared).abs() < 1e-2 && v[1..].iter().all(|x| x.abs() < 1e-2), "{a}: {v:?}");
    });
}
