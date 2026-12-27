//! Drawings of bodies on a sheet.
use crate::common::*;

/// The commands of the lines of one kind in an SVG sheet.
fn lines<'a>(svg: &'a str, kind: &str) -> &'a str { svg.split(&format!("<path id=\"{kind}\"")).nth(1).and_then(|s| s.split(" d=\"").nth(1)).and_then(|s| s.split('"').next()).unwrap() }

fn svg(src: &str) -> String {
    let r = run(&format!("{src}\nexport(b,\"b.svg\")"));
    assert!(r.ok(), "{r}");
    String::from_utf8(r.exports[0].bytes.to_vec()).unwrap()
}

/// How long the straight lines are that a path draws.
fn long(path: &str) -> f64 {
    path.split('M').skip(1).map(|p| {
        let v: Vec<[f64; 2]> = p.split('L').map(|q| { let mut n = q.split(' ').map(|n| n.parse().unwrap()); [n.next().unwrap(), n.next().unwrap()] }).collect();
        v.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>()
    }).sum()
}

/// Each edge once in every view, however many lie behind each other. All fits an A4 sheet at 1:1.
#[test]
fn a_box_has_its_outlines_only() {
    let s = svg("b=box(60,40,20)");
    assert!(s.contains("Scale 1:1 ") && s.contains(">60<") && s.contains(">40<") && s.contains(">20<"), "{s}");
    assert_eq!(lines(&s, "hidden"), "");
    // The view from the corner shows three edges of each direction, all of them shorter than they are.
    let z = [1.0, -1.0, 0.9].map(|v: f64| v / 2.81f64.sqrt());
    let slant: f64 = [60.0, 40.0, 20.0].iter().zip(z).map(|(d, z)| 3.0 * d * (1.0 - z * z).sqrt()).sum();
    let flat = 2.0 * ((60.0 + 20.0) + (60.0 + 40.0) + (40.0 + 20.0));
    // The last view is made smaller where there is less room.
    let all = long(lines(&s, "edges"));
    assert!(all > flat + 0.3 * slant && all < flat + slant + 0.1, "{all} {flat} {slant}");
}

#[test]
fn holes_are_hidden_and_have_their_diameter() {
    let s = svg("b=box(60,40,20)\nb.hole(8,at=[[-15,0],[15,0]])");
    assert!(s.contains("2× Ø8"), "{s}");
    // Two lines of each hole in the front, and from the left both holes in one.
    let hidden = long(lines(&s, "hidden"));
    assert!((hidden - 6.0 * 20.0).abs() < 0.1, "{hidden}");
}

#[test]
fn threads_have_no_hidden_lines_and_gears_no_false_diameter() {
    let s = svg("b=thread(\"M8\",10)");
    assert_eq!(lines(&s, "hidden"), "");
    let s = svg("b=gear(2,24).extrude(10)\nb.hole(10)");
    assert!(s.contains("Ø10") && s.matches('Ø').count() == 1, "{s}");
}

#[test]
fn a_sheet_comes_as_pdf_and_dxf() {
    let r = run("b=box(300,200,20)\nb.hole(8)\nc=cylinder(5,50).at(z=20)\nexport([b,c],\"a.pdf\")\nexport(b,\"a.dxf\")\nexport(rect(5,5),\"flat.dxf\")");
    assert!(r.ok() && r.exports.len() == 3, "{r}");
    let pdf = &r.exports[0].bytes;
    // The table at the end says where the objects begin.
    let text: String = pdf.iter().map(|b| *b as char).collect();
    let table: usize = text.rsplit("startxref\n").next().unwrap().lines().next().unwrap().parse().unwrap();
    assert!(text.starts_with("%PDF-1.4") && text[..].chars().skip(table).take(4).eq("xref".chars()));
    for (i, l) in text.chars().skip(table).collect::<String>().lines().skip(3).take(6).enumerate() {
        let at: usize = l[..10].parse().unwrap();
        assert!(pdf[at..].starts_with(format!("{} 0 obj", i + 1).as_bytes()), "{l}");
    }
    let dxf = String::from_utf8(r.exports[1].bytes.to_vec()).unwrap();
    assert!(dxf.contains("%%c8") && dxf.contains("\nHIDDEN\n") && !String::from_utf8_lossy(&r.exports[2].bytes).contains("TEXT"));
    let r = run("export(rect(5,5),\"a.pdf\")");
    assert!(!r.ok());
}
