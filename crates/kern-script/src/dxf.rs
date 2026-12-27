//! DXF files. Written as R12, which every program reads.
use crate::drawing::{Found, Named, Step, follow, plain, steps, through};
use crate::kernel::Seg2;
use crate::shape::{Bad, bad};
use kern_math::{Point2, Vec2};
use std::collections::HashMap;
use std::f64::consts::TAU;
use std::fmt::Write;

pub fn write(parts: &[Named]) -> String {
    let mut o = String::from("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n9\n$MEASUREMENT\n70\n1\n0\nENDSEC\n");
    let _ = write!(o, "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n{}\n", parts.len());
    for (name, _) in parts { let _ = write!(o, "0\nLAYER\n2\n{name}\n70\n0\n62\n7\n6\nCONTINUOUS\n"); }
    o += "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n";
    for (name, shapes) in parts {
        for l in shapes.iter().flatten() {
            if let [Seg2::Circle { center, r, .. }] = &l[..] {
                let _ = write!(o, "0\nCIRCLE\n8\n{name}\n10\n{}\n20\n{}\n40\n{}\n", plain(center.x), plain(center.y), plain(*r));
                continue;
            }
            let _ = write!(o, "0\nPOLYLINE\n8\n{name}\n66\n1\n10\n0\n20\n0\n70\n1\n");
            for s in steps(l) {
                let _ = write!(o, "0\nVERTEX\n8\n{name}\n10\n{}\n20\n{}\n", plain(s.a.x), plain(s.a.y));
                if s.bulge != 0.0 { let _ = write!(o, "42\n{:.12}\n", s.bulge); }
            }
            let _ = write!(o, "0\nSEQEND\n8\n{name}\n");
        }
    }
    o + "0\nENDSEC\n0\nEOF\n"
}

/// One thing of the file: its kind and the values after it.
struct Item<'a> { kind: &'a str, codes: Vec<(i32, &'a str)> }

impl Item<'_> {
    fn text(&self, code: i32) -> Option<&str> { self.codes.iter().find(|c| c.0 == code).map(|c| c.1) }
    fn num(&self, code: i32, other: f64) -> f64 { self.text(code).and_then(|t| t.trim().parse().ok()).filter(|x: &f64| x.is_finite()).unwrap_or(other) }
    fn all(&self, code: i32) -> Vec<f64> { self.codes.iter().filter(|c| c.0 == code).filter_map(|c| c.1.trim().parse().ok()).filter(|x: &f64| x.is_finite()).collect() }
    fn point(&self, code: i32) -> Point2 { Point2::new(self.num(code, 0.0), self.num(code + 10, 0.0)) }
    fn points(&self, code: i32) -> Vec<Point2> { self.all(code).into_iter().zip(self.all(code + 10)).map(|(x, y)| Point2::new(x, y)).collect() }
    fn layer(&self) -> &str { self.text(8).unwrap_or("0") }
}

/// Where a block is put: `p` goes to `x p.x + y p.y + o`.
#[derive(Clone, Copy)]
struct Place { x: Vec2, y: Vec2, o: Vec2 }

impl Place {
    fn at(&self, p: Point2) -> Point2 { self.x * p.x + self.y * p.y + self.o }
    /// The factor of a place that keeps circles round, negative for a mirrored one.
    fn round(&self) -> Option<f64> {
        let (a, b) = (self.x.norm(), self.y.norm());
        ((a - b).abs() < 1e-9 * a && self.x.dot(self.y).abs() < 1e-9 * a * b).then(|| a * self.x.cross(self.y).signum())
    }
}

struct Reader<'a> { blocks: HashMap<&'a str, (Point2, Vec<Item<'a>>)>, layer: Option<&'a str>, found: Found, left: usize }

pub fn read(bytes: &[u8], layer: Option<&str>) -> Result<Found, Bad> {
    if bytes.starts_with(b"AutoCAD Binary DXF") { return bad("this is a binary DXF file", "save it as an ordinary, ASCII one"); }
    let text = String::from_utf8_lossy(bytes);
    let mut lines = text.lines();
    let mut items: Vec<Item<'_>> = vec![Item { kind: "", codes: vec![] }];
    while let (Some(c), Some(v)) = (lines.next(), lines.next()) {
        let Ok(c) = c.trim().parse::<i32>() else { return bad("this is no DXF file", "check the file") };
        if c == 0 { items.push(Item { kind: v.trim(), codes: vec![] }); } else if let Some(i) = items.last_mut() { i.codes.push((c, v.trim())); }
    }
    let (mut section, mut block, mut unit) = ("", None, 1.0);
    let mut r = Reader { blocks: HashMap::new(), layer, found: Found::default(), left: 1_000_000 };
    let mut main: Vec<Item<'_>> = vec![];
    for i in items {
        match i.kind {
            "SECTION" => {
                section = i.codes.iter().find(|c| c.0 == 2).map_or("", |c| c.1);
                if section == "HEADER" && let Some(k) = i.codes.iter().position(|c| *c == (9, "$INSUNITS")) {
                    unit = match i.codes.get(k + 1).and_then(|c| c.1.parse().ok()).unwrap_or(0) { 1 => 25.4, 2 => 304.8, 5 => 10.0, 6 => 1000.0, 8 => 25.4e-6, 9 => 0.0254, 10 => 914.4, 13 => 1e-3, 14 => 100.0, _ => 1.0 };
                }
            }
            "ENDSEC" => section = "",
            "BLOCK" if section == "BLOCKS" => { let name = i.codes.iter().find(|c| c.0 == 2).map_or("", |c| c.1); r.blocks.insert(name, (i.point(10), vec![])); block = Some(name); }
            "ENDBLK" => block = None,
            _ if section == "BLOCKS" => if let Some(b) = block.and_then(|b| r.blocks.get_mut(b)) { b.1.push(i); },
            _ if section == "ENTITIES" => main.push(i),
            _ => {}
        }
    }
    let at = Place { x: Vec2::new(unit, 0.0), y: Vec2::new(0.0, unit), o: Vec2::ZERO };
    let blocks = std::mem::take(&mut r.blocks);
    r.items(&main, &blocks, at, None, 8);
    if r.left == 0 { return bad("the drawing has too many parts", "save only what is needed"); }
    Ok(r.found)
}

impl<'a> Reader<'a> {
    /// `around` is the layer of the block, which its parts on layer 0 take.
    fn items(&mut self, items: &[Item<'a>], blocks: &HashMap<&'a str, (Point2, Vec<Item<'a>>)>, at: Place, around: Option<&str>, deep: u32) {
        let mut i = 0;
        while i < items.len() {
            if self.left == 0 { return; }
            self.left -= 1;
            let e = &items[i];
            i += 1;
            // The corners of an old polyline follow it as things of their own.
            let from = i;
            if e.kind == "POLYLINE" { while i < items.len() && items[i].kind == "VERTEX" { i += 1; } }
            let corners = &items[from..i];
            if matches!(e.kind, "SEQEND" | "ATTRIB" | "VIEWPORT") { continue; }
            let layer = match (e.layer(), around) { ("0", Some(l)) => l, (l, _) => l };
            if !self.found.layers.iter().any(|l| l == layer) { self.found.layers.push(layer.into()); }
            // Drawn from below: x runs the other way.
            let at = if e.num(230, 1.0) < 0.0 && !matches!(e.kind, "LINE" | "ELLIPSE" | "SPLINE") { Place { x: at.x * -1.0, ..at } } else { at };
            if e.kind == "INSERT" {
                let Some((base, inner)) = e.text(2).and_then(|n| blocks.get(n)) else { self.found.skip("INSERT without its block"); continue };
                if deep == 0 { self.found.skip("INSERT in too many others"); continue; }
                let (s, c) = e.num(50, 0.0).to_radians().sin_cos();
                let turn = |v: Vec2| at.x * v.x + at.y * v.y;
                let (x, y) = (turn(Vec2::new(c, s)), turn(Vec2::new(-s, c)));
                let (nx, ny) = (e.num(70, 1.0).clamp(1.0, 1e4) as usize, e.num(71, 1.0).clamp(1.0, 1e4) as usize);
                for k in 0..nx * ny {
                    if self.left == 0 { return; }
                    let o = at.at(e.point(10)) + x * ((k % nx) as f64 * e.num(44, 0.0)) + y * ((k / nx) as f64 * e.num(45, 0.0));
                    let (x, y) = (x * e.num(41, 1.0), y * e.num(42, 1.0));
                    self.items(inner, blocks, Place { x, y, o: o - x * base.x - y * base.y }, Some(layer), deep - 1);
                }
                continue;
            }
            if self.layer.is_some_and(|l| l != layer) { continue; }
            self.item(e, corners, at);
        }
    }

    fn item(&mut self, e: &Item<'_>, corners: &[Item<'_>], at: Place) {
        // An arc keeps its form only where circles stay round.
        let arcs = |s: Step, out: &mut Vec<Step>| {
            if s.bulge == 0.0 { out.push(Step { a: at.at(s.a), b: at.at(s.b), bulge: 0.0 }); } else if let Some(k) = at.round() { out.push(Step { a: at.at(s.a), b: at.at(s.b), bulge: s.bulge * k.signum() }); } else {
                let v = s.b - s.a;
                let c = (s.a + s.b) * 0.5 + Vec2::new(-v.y, v.x) * ((1.0 / s.bulge - s.bulge) / 4.0);
                let (w, turn) = (s.a - c, 4.0 * s.bulge.atan());
                follow(&|t| { let (y, x) = (turn * t).sin_cos(); at.at(c + w * x + Vec2::new(-w.y, w.x) * y) }, 0.0, 1.0, 9, out);
            }
        };
        let mut out = vec![];
        match e.kind {
            "LINE" => { arcs(Step { a: e.point(10), b: e.point(11), bulge: 0.0 }, &mut out); self.found.row(out, false); }
            "CIRCLE" => {
                let (c, r) = (e.point(10), e.num(40, 0.0));
                if let Some(k) = at.round() { self.found.circle(at.at(c), r * k.abs()); return; }
                let w = Vec2::new(r, 0.0);
                for (a, b) in [(c - w, c + w), (c + w, c - w)] { arcs(Step { a, b, bulge: 1.0 }, &mut out); }
                self.found.row(out, true);
            }
            "ARC" => {
                let (c, r, a) = (e.point(10), e.num(40, 0.0), e.num(50, 0.0).to_radians());
                let turn = match (e.num(51, 360.0).to_radians() - a).rem_euclid(TAU) { t if t < 1e-9 => TAU, t => t };
                let p = |t: f64| { let (y, x) = (a + turn * t).sin_cos(); c + Vec2::new(x, y) * r };
                for i in 0..2 { arcs(Step { a: p(f64::from(i) / 2.0), b: p(f64::from(i + 1) / 2.0), bulge: (turn / 8.0).tan() }, &mut out); }
                self.found.row(out, false);
            }
            "LWPOLYLINE" | "POLYLINE" => {
                let flags = e.num(70, 0.0) as i32;
                let p: Vec<(Point2, f64)> = if e.kind == "POLYLINE" {
                    if flags & (16 | 64) != 0 { self.found.skip("mesh"); return; }
                    // 16 marks the control points of a curve, beside the points on it.
                    corners.iter().filter(|v| v.num(70, 0.0) as i32 & 16 == 0).map(|v| (v.point(10), v.num(42, 0.0))).collect()
                } else {
                    let mut p: Vec<(Point2, f64)> = vec![];
                    for (c, v) in &e.codes {
                        let Ok(v) = v.trim().parse::<f64>() else { continue };
                        match (c, p.last_mut()) { (10, _) => p.push((Point2::new(v, 0.0), 0.0)), (20, Some(l)) => l.0.y = v, (42, Some(l)) => l.1 = v, _ => {} }
                    }
                    p
                };
                if p.len() < 2 { return; }
                let close = flags & 1 != 0;
                for i in 0..if close { p.len() } else { p.len() - 1 } {
                    let (a, b) = (p[i], p[(i + 1) % p.len()].0);
                    if a.0 != b { arcs(Step { a: a.0, b, bulge: if a.1.abs() < 1e-9 { 0.0 } else { a.1 } }, &mut out); }
                }
                self.found.row(out, close);
            }
            "ELLIPSE" => {
                let (c, a) = (e.point(10), e.point(11));
                let b = Vec2::new(-a.y, a.x) * (e.num(40, 1.0) * if e.num(230, 1.0) < 0.0 { -1.0 } else { 1.0 });
                let from = e.num(41, 0.0);
                let turn = match (e.num(42, TAU) - from).rem_euclid(TAU) { t if t < 1e-9 || TAU - t < 1e-6 => TAU, t => t };
                let whole = turn == TAU;
                let f = |t: f64| { let (y, x) = (from + turn * t).sin_cos(); at.at(c + a * x + b * y) };
                if whole && at.round().is_some() && b.norm() > 1e-9 { let g = |v: Vec2| at.x * v.x + at.y * v.y; self.found.loops.push(vec![Seg2::Ellipse { center: at.at(c), a: g(a), b: g(b) }]); return; }
                for i in 0..4 { follow(&f, f64::from(i) / 4.0, f64::from(i + 1) / 4.0, 9, &mut out); }
                self.found.row(out, whole);
            }
            "SPLINE" => match spline(e, &at) { Some((s, close)) => self.found.row(s, close), None => self.found.skip("SPLINE that can't be read") },
            "POINT" => {}
            k => self.found.skip(k),
        }
    }
}

/// A spline by its poles, weights and knots, or only by points that it goes through.
fn spline(e: &Item<'_>, at: &Place) -> Option<(Vec<Step>, bool)> {
    let close = e.num(70, 0.0) as i32 & 1 != 0;
    let (p, k, d) = (e.points(10), e.all(40), e.num(71, 3.0) as usize);
    let mut out = vec![];
    if p.is_empty() {
        let q: Vec<Point2> = e.points(11).into_iter().map(|p| at.at(p)).collect();
        if q.len() < 2 { return None; }
        let r = crate::flat::rough(&Seg2::Spline(q));
        out.extend(r.windows(3).step_by(2).map(|p| Step { a: p[0], b: p[2], bulge: through(p[0], p[1], p[2]) }));
        if r.len() == 2 { out.push(Step { a: r[0], b: r[1], bulge: 0.0 }); }
        return Some((out, close));
    }
    if !(1..=10).contains(&d) || p.len() <= d || k.len() != p.len() + d + 1 || k.windows(2).any(|k| k[0] > k[1]) { return None; }
    let mut w = e.all(41);
    if w.len() != p.len() { w = vec![1.0; p.len()]; }
    for i in d..p.len() {
        if k[i + 1] - k[i] < 1e-12 { continue; }
        // De Boor's scheme on the poles times their weights.
        let f = |t: f64| {
            let u = k[i] + (k[i + 1] - k[i]) * t;
            let mut q: Vec<(Vec2, f64)> = (i - d..=i).map(|j| (p[j] * w[j], w[j])).collect();
            for r in 1..=d { for j in (r..=d).rev() { let (a, b) = (k[i - d + j], k[i + 1 + j - r]); let s = (u - a) / (b - a); q[j] = (q[j - 1].0 * (1.0 - s) + q[j].0 * s, q[j - 1].1 * (1.0 - s) + q[j].1 * s); } }
            at.at(q[d].0 * (1.0 / q[d].1))
        };
        if d == 1 { out.push(Step { a: f(0.0), b: f(1.0), bulge: 0.0 }); } else { for h in 0..2 { follow(&f, f64::from(h) / 2.0, f64::from(h + 1) / 2.0, 8, &mut out); } }
    }
    out.iter().all(|s| s.b.x.is_finite() && s.b.y.is_finite()).then_some((out, close))
}

#[cfg(test)]
mod tests {
    use crate::drawing::{Kind, read};
    use crate::shape::signed_area;
    use std::f64::consts::PI;

    fn dxf(unit: u32, blocks: &str, body: &str) -> Vec<u8> { format!("0 SECTION 2 HEADER 9 $INSUNITS 70 {unit} 0 ENDSEC 0 SECTION 2 BLOCKS {blocks} 0 ENDSEC 0 SECTION 2 ENTITIES {body} 0 ENDSEC 0 EOF").split_whitespace().map(|w| format!("{w}\r\n")).collect::<String>().into_bytes() }
    fn area(b: &[u8], layer: Option<&str>) -> (f64, usize, Vec<String>) {
        let r = read(Kind::Dxf, b, layer).unwrap();
        (r.shapes.iter().map(|(o, h)| signed_area(o) + h.iter().map(|l| signed_area(l)).sum::<f64>()).sum(), r.shapes.len(), r.notes)
    }

    #[test]
    fn every_kind_of_line_is_read() {
        let near = |a: f64, b: f64| assert!((a - b).abs() < 2e-3 * b.abs().max(1.0), "{a}, not {b}");
        // Half a circle and a line, in inches.
        near(area(&dxf(1, "", "0 ARC 8 a 10 0 20 0 40 1 50 0 51 180 0 LINE 8 a 10 -1 20 0 11 1 21 0"), None).0, PI / 2.0 * 645.16);
        // A half turn as a bulge, in a new and in an old polyline.
        near(area(&dxf(4, "", "0 LWPOLYLINE 8 a 90 2 70 1 10 0 20 0 42 1 10 10 20 0"), None).0, PI * 12.5);
        near(area(&dxf(4, "", "0 POLYLINE 8 a 66 1 70 1 0 VERTEX 8 a 10 0 20 0 42 1 0 VERTEX 8 a 10 10 20 0 0 SEQEND 0 CIRCLE 8 a 10 5 20 -2 40 1"), None).0, PI * 11.5);
        near(area(&dxf(4, "", "0 ELLIPSE 8 a 10 0 20 0 11 10 21 0 40 0.5 41 0 42 6.283185307 0 TEXT 8 a 1 hello"), None).0, PI * 50.0);
        near(area(&dxf(4, "", "0 ELLIPSE 8 a 10 0 20 0 11 10 21 0 40 0.5 41 0 42 3.141592654 0 LINE 10 -10 20 0 11 10 21 0"), None).0, PI * 25.0);
        // A quarter of a circle as a rational curve, and a parabola.
        near(area(&dxf(4, "", "0 SPLINE 8 a 70 12 71 2 40 0 40 0 40 0 40 1 40 1 40 1 10 10 20 0 41 1 10 10 20 10 41 0.70710678118 10 0 20 10 41 1 0 LWPOLYLINE 70 0 10 0 20 10 10 0 20 0 10 10 20 0"), None).0, PI * 25.0);
        near(area(&dxf(4, "", "0 SPLINE 8 a 71 2 40 0 40 0 40 0 40 1 40 1 40 1 10 0 20 0 10 5 20 10 10 10 20 0 0 LINE 10 0 20 0 11 10 21 0"), None).0, 100.0 / 3.0);
    }

    #[test]
    fn blocks_layers_and_leftovers() {
        let b = "0 BLOCK 8 0 2 hole 10 1 20 0 0 CIRCLE 8 0 10 1 20 0 40 1 0 ENDBLK";
        // Four copies in two rows, twice as wide as high.
        let f = dxf(4, b, "0 INSERT 8 cut 2 hole 10 0 20 0 41 2 42 1 70 2 71 2 44 10 45 10 0 LWPOLYLINE 8 edge 70 1 10 -9 20 -9 10 30 20 -9 10 30 20 30 10 -9 20 30 0 MTEXT 8 edge 1 x 0 LINE 8 edge 10 50 20 50 11 60 21 50");
        let (a, n, notes) = area(&f, None);
        assert!((a - (39.0 * 39.0 - 8.0 * PI)).abs() < 0.05 && n == 1, "{a}");
        assert_eq!(notes, ["1 open line was left out, the first starts at [50,50]", "left out: 1 MTEXT"]);
        assert!((area(&f, Some("cut")).0 - 8.0 * PI).abs() < 0.05);
        let Err(e) = read(Kind::Dxf, &f, Some("fold")) else { panic!() };
        assert_eq!(e, ("there is no layer \"fold\"".to_string(), "it has \"cut\", \"edge\"".to_string()));
        for junk in [&b"hello\nworld\n"[..], b"", b"0\nSECTION\n2\nENTITIES\n0\nLINE\n", b"0\nSECTION\n2\nENTITIES\n0\nSPLINE\n71\n3\n40\n1\n10\nnan\n"] { assert!(read(Kind::Dxf, junk, None).is_err()); }
        // A block in itself ends.
        assert!(read(Kind::Dxf, &dxf(4, "0 BLOCK 2 a 0 INSERT 2 a 70 100 71 100 0 ENDBLK", "0 INSERT 2 a"), None).is_err());
    }
}
