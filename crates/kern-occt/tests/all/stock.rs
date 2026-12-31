//! Threads, screws, nuts and gears.
use crate::common::*;
use std::f64::consts::PI;

/// The volume of a threaded rod with flat ends: every level of it is the same figure, only turned.
fn rod(r: f64, p: f64, depth: f64, h: f64) -> f64 {
    let t = 30f64.to_radians().tan();
    // The groove is `w` wide at the radius `x`.
    let w = |x: f64| 0.875 * p - 2.0 * (r - x) * t;
    let groove: f64 = GAUSS.iter().map(|(g, a)| { let x = r - depth * g; a * depth * 2.0 * PI * x * w(x) }).sum();
    PI * r * r * h - groove * h / p
}

#[test]
fn threads_have_the_volume_of_their_form() {
    let deep = |p: f64| 0.75f64.sqrt() * p * 5.0 / 8.0;
    let mut cases = vec![];
    for (size, d, p) in [("\"M3\"", 3.0, 0.5), ("\"M8\"", 8.0, 1.25), ("\"M8x1\"", 8.0, 1.0), ("\"M20\"", 20.0, 2.5)] {
        for h in [1.7 * p, 10.0 * p, 13.37] { cases.push((format!("b=thread({size},{h},inner=True)"), rod(d / 2.0, p, deep(p), h))); }
    }
    // Long ones are put together from pieces.
    for (h, inner) in [(50.0, "True"), (51.3, "True")] { cases.push((format!("b=thread(\"M8\",{h},inner={inner})"), rod(4.0, 1.25, deep(1.25), h))); }
    cases.push(("b=thread(30,12,pitch=2,inner=True)".into(), rod(15.0, 2.0, deep(2.0), 12.0)));
    cases.push(("b=thread(\"M10\",20,inner=True,gap=0.2)".into(), rod(5.2, 1.5, deep(1.5), 20.0)));
    all(&cases, |(src, want)| { let v = volume(src); assert!((v / want - 1.0).abs() < 1e-7, "{src}: {v}, not {want}"); });
}

#[test]
fn all_sizes_of_screws_and_nuts_are_sound() {
    let mut cases = vec![];
    for s in ["M1.6", "M2", "M2.5", "M3", "M4", "M5", "M6", "M8", "M10", "M12", "M14", "M16", "M20", "M24"] {
        let long = 3.3 * s[1..].parse::<f64>().unwrap();
        cases.push(format!("b=nut(\"{s}\")"));
        cases.push(format!("b=thread(\"{s}\",{long})"));
        cases.push(format!("b=nut(\"{s}\",gap=0.05)"));
        for h in ["socket", "hex", "flat"] {
            if h != "flat" || !["M1.6", "M14", "M24"].contains(&s) { cases.push(format!("b=screw(\"{s}\",{long},head=\"{h}\")")); }
        }
    }
    all(&cases, |src| {
        let m = mass(src);
        // The thread takes about a quarter at most of the plain body away, or for a nut adds to its bore.
        let plain = mass(&if src.contains("thread") { src.replace("thread(\"M", "cylinder(d=").replace("\",", ",h=") } else { src.replace(")", ",plain=True)") });
        let share = m.volume / plain.volume;
        assert!(if src.contains("nut") { (0.8..1.0).contains(&share) } else { (0.74..1.0).contains(&share) }, "{src}: {share}");
    });
}

/// A screw in its nut: they touch nowhere if the nut has a gap, and never share more than a hair.
#[test]
fn a_screw_fits_its_nut() {
    let r = run("s=screw(\"M8\",20,head=\"hex\")\nn=nut(\"M8\",gap=0.1).at(z=-15)\nprint(overlap(s,n)<1e-6,s.solids,n.solids)");
    assert!(r.ok(), "{r}");
    assert_eq!(r.output.iter().map(|o| o.1.as_str()).collect::<Vec<_>>(), ["True 1 1"], "{r}");
}

/// Holes made for a screw take it: it touches nothing, and a sunk head ends at the surface or below.
#[test]
fn screws_fit_their_holes() {
    let mut cases = vec![];
    for s in ["M1.6", "M2", "M2.5", "M3", "M4", "M5", "M6", "M8", "M10", "M12", "M14", "M16", "M20", "M24"] {
        cases.push((s, "socket", "concave,d=SIZE"));
        cases.push((s, "hex", "concave,d=SIZE"));
        if !["M1.6", "M14", "M24"].contains(&s) { cases.push((s, "flat", "cone")); }
    }
    all(&cases, |(s, head, place)| {
        let d: f64 = s[1..].parse().unwrap();
        let place = place.replace("SIZE", &format!("\"{s}\""));
        let r = run(&format!("b=box({0},{0},{1})\nb.hole(\"{s}\",head=\"{head}\")\nc=screw(\"{s}\",{2},head=\"{head}\",plain=True).on(b,{place})\nprint(overlap(b,c)<1e-6,c.box[1][2]<={1}+1e-6,c.solids)", 6.0 * d, 3.0 * d, 2.5 * d));
        assert!(r.ok(), "{s} {head}\n{r}");
        assert_eq!(r.output[0].1, if *head == "hex" { "True False 1" } else { "True True 1" }, "{s} {head}\n{r}");
    });
}

/// Two gears at their distance, one turned by half a tooth: they share nothing.
#[test]
fn gears_mesh() {
    let r = run("\
a=gear(2,20,gap=0.1).extrude(5)
b=gear(2,31,gap=0.1).extrude(5).at(51)
c=gear(2,17,angle=25).extrude(5)
d=gear(2,12,angle=25).rotate(Z,15).rotate(Z,180).extrude(5).at(29)
ring=(circle(66)-gear(2,60,inner=True)).extrude(5)
e=gear(2,20).extrude(5).at(40)
print(overlap(a,b)<1e-6,overlap(c,d)<1e-3,overlap(ring,e)<1e-3)");
    assert!(r.ok(), "{r}");
    assert_eq!(r.output.iter().map(|o| o.1.as_str()).collect::<Vec<_>>(), ["True True True"], "{r}");
}

/// Shifted gears at the distance that `gear_dist` gives touch, but share nothing; a little closer they do. The last pair is a ring.
#[test]
fn shifted_gears_mesh() {
    let cases = [(12, 24, 0.6, 0.36, 20, false), (9, 31, 0.5, 0.0, 20, false), (12, 40, 0.3, -0.3, 20, false), (20, 21, -0.2, 0.7, 25, false), (12, 42, 0.3, 0.5, 20, true), (18, 60, 0.4, 0.0, 20, true)];
    all(&cases, |(z1, z2, x1, x2, angle, ring)| {
        let word = if *ring { "True" } else { "False" };
        // A gap of the second one has to look at the first one.
        let other = if *ring { format!("(circle({z2}+9)-gear(2,{z2},angle={angle},x={x2},inner=True)).extrude(5)") } else { format!("gear(2,{z2},angle={angle},x={x2}).rotate(Z,{}).extrude(5)", if z2 % 2 == 0 { 180.0 / f64::from(*z2) } else { 0.0 }) };
        let away = if *ring { -1.0 } else { 1.0 };
        let r = run(&format!("d=gear_dist(2,{z1},{z2},x1={x1},x2={x2},angle={angle},inner={word})\na=gear(2,{z1},angle={angle},x={x1}).extrude(5)\nb={other}\nprint(overlap(a,b.at({away}*d))<5e-3,overlap(a,b.at({away}*d-0.05))>0.05)"));
        assert!(r.ok(), "{r}");
        assert_eq!(r.output[0].1, "True True", "{z1} {z2} {ring}\n{r}");
    });
}

/// A flat face through the flanks of a thread still breaks the body. Once the kernel can do it, this
/// test and the sentence in the reference can go.
#[test]
fn a_broken_body_in_a_step_file_gets_a_warning() {
    let r = run("b=thread(\"M10\",12)+cylinder(8,3)\nprint(b.valid)\nexport(b,\"b.step\")\nexport(cylinder(8,3),\"c.step\")");
    assert!(r.ok(), "{r}");
    let broken = r.output[0].1 == "False";
    let said: Vec<String> = r.warnings.iter().map(ToString::to_string).filter(|w| w.contains("INVALID")).collect();
    assert_eq!(said.len(), usize::from(broken), "{r}");
    assert!(said.iter().all(|w| w.contains("b.step")), "{r}");
}
