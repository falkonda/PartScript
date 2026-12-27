//! A sheet of paper with lines and words, and the files it can become: PDF, SVG and DXF.
use crate::drawing::{Step, beside, plain, through};
use kern_math::Point2;
use std::fmt::Write;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Paper { Pdf, Svg, Dxf }

/// What a line stands for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pen { Edge, Hidden, Middle, Size, Frame }

pub const PENS: [Pen; 5] = [Pen::Hidden, Pen::Middle, Pen::Size, Pen::Frame, Pen::Edge];

impl Pen {
    fn name(self) -> &'static str { match self { Pen::Edge => "edges", Pen::Hidden => "hidden", Pen::Middle => "middle", Pen::Size => "sizes", Pen::Frame => "frame" } }
    /// Width of the line and its dashes, in mm.
    fn look(self) -> (f64, &'static [f64]) { match self { Pen::Edge => (0.5, &[]), Pen::Hidden => (0.25, &[2.0, 1.0]), Pen::Middle => (0.18, &[4.0, 1.0, 0.5, 1.0]), Pen::Size => (0.18, &[]), Pen::Frame => (0.35, &[]) } }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum From { Left, Middle, Right }

/// Words at the foot of their first line, `turned` if they run upwards.
#[derive(Clone, Debug)]
pub struct Words { pub at: Point2, pub h: f64, pub text: String, pub from: From, pub turned: bool }

/// In mm, y upwards from the lower left corner.
#[derive(Clone, Debug, Default)]
pub struct Sheet {
    pub size: Point2,
    /// Millimetres on paper for one of the part.
    pub scale: f64,
    pub title: String,
    pub lines: Vec<(Pen, Vec<Step>)>,
    /// Filled, for the heads of arrows.
    pub heads: Vec<[Point2; 3]>,
    pub words: Vec<Words>,
}

/// Lines and arcs that follow points closely spaced along a curve, no further away than `off`.
pub fn fit(p: &[Point2], off: f64) -> Vec<Step> {
    let mut out = vec![];
    pieces(p, off, &mut out);
    out
}

fn pieces(p: &[Point2], off: f64, out: &mut Vec<Step>) {
    let n = p.len();
    if n < 2 { return; }
    let (a, b) = (p[0], p[n - 1]);
    // Where a curve comes back, its ends say nothing about it.
    let long: f64 = p.windows(2).map(|w| w[0].dist(w[1])).sum();
    if n == 2 || a.dist(b) > 0.3 * long {
        let line = Step { a, b, bulge: 0.0 };
        // Nor beyond its ends: a circle seen from its edge runs there and back.
        let (d, l) = ((b - a) / a.dist(b), a.dist(b));
        if p.iter().all(|q| beside(&line, *q) <= off && (-off..=l + off).contains(&(*q - a).dot(d))) { out.push(line); return; }
        // An arc only through enough points, or three corners would be one.
        let arc = Step { a, b, bulge: through(a, p[n / 2], b) };
        if n > 4 && arc.bulge.abs() < 1.5 && p.iter().all(|q| beside(&arc, *q) <= off) { out.push(arc); return; }
    }
    // At the sharpest corner, or else in the middle.
    let turn = |i: usize| { let (u, v) = (p[i] - p[i - 1], p[i + 1] - p[i]); u.cross(v).atan2(u.dot(v)).abs() };
    let k = (1..n - 1).max_by(|i, j| turn(*i).total_cmp(&turn(*j))).filter(|k| turn(*k) > 0.5).unwrap_or(n / 2);
    pieces(&p[..=k], off, out);
    pieces(&p[k..], off, out);
}

pub fn write(kind: Paper, s: &Sheet) -> Vec<u8> { match kind { Paper::Pdf => pdf(s), Paper::Svg => svg(s).into_bytes(), Paper::Dxf => dxf(s).into_bytes() } }

fn short(x: f64) -> String { plain((x * 1e4).round() / 1e4) }

fn svg(s: &Sheet) -> String {
    let p = |v: Point2| format!("{} {}", short(v.x), short(s.size.y - v.y));
    let mut o = format!("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{0}mm\" height=\"{1}mm\" viewBox=\"0 0 {0} {1}\">\n<title>{2}</title>\n<rect width=\"{0}\" height=\"{1}\" fill=\"#fff\"/>\n", plain(s.size.x), plain(s.size.y), clean(&s.title));
    for pen in PENS {
        let (w, dash) = pen.look();
        let _ = write!(o, "<path id=\"{}\" fill=\"none\" stroke=\"#000\" stroke-width=\"{w}\" stroke-linecap=\"round\"", pen.name());
        if !dash.is_empty() { let _ = write!(o, " stroke-dasharray=\"{}\"", dash.iter().map(ToString::to_string).collect::<Vec<_>>().join(" ")); }
        o += " d=\"";
        for l in s.lines.iter().filter(|l| l.0 == pen).map(|l| &l.1) {
            let mut last = None;
            for t in l {
                if last != Some(t.a) { let _ = write!(o, "M{}", p(t.a)); }
                if t.bulge == 0.0 { let _ = write!(o, "L{}", p(t.b)); } else {
                    let r = short(radius(t));
                    let _ = write!(o, "A{r} {r} 0 {} {} {}", u8::from(t.bulge.abs() > 1.0), u8::from(t.bulge < 0.0), p(t.b));
                }
                last = Some(t.b);
            }
        }
        o += "\"/>\n";
    }
    if !s.heads.is_empty() { let _ = writeln!(o, "<path d=\"{}\"/>", s.heads.iter().map(|h| format!("M{}L{}L{}Z", p(h[0]), p(h[1]), p(h[2]))).collect::<String>()); }
    o += "<g font-family=\"Helvetica,Arial,sans-serif\">\n";
    for w in &s.words {
        // Letters are as high as asked, and a font counts the room around them too.
        let _ = write!(o, "<text font-size=\"{}\" text-anchor=\"{}\"", short(w.h / 0.72), match w.from { From::Left => "start", From::Middle => "middle", From::Right => "end" });
        let _ = if w.turned { write!(o, " transform=\"translate({}) rotate(-90)\"", p(w.at)) } else { write!(o, " x=\"{}\" y=\"{}\"", short(w.at.x), short(s.size.y - w.at.y)) };
        let _ = writeln!(o, ">{}</text>", clean(&w.text));
    }
    o + "</g>\n</svg>\n"
}

fn clean(s: &str) -> String { s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;") }

fn radius(s: &Step) -> f64 { let t = s.bulge.abs(); s.a.dist(s.b) * (t + 1.0 / t) / 4.0 }

/// In the size of the part, so that whoever measures in the file finds its sizes.
fn dxf(s: &Sheet) -> String {
    let k = 1.0 / s.scale;
    let mut o = String::from("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n9\n$MEASUREMENT\n70\n1\n9\n$LTSCALE\n40\n");
    let _ = write!(o, "{}\n0\nENDSEC\n0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n3\n0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid\n72\n65\n73\n0\n40\n0\n", plain(k));
    for (name, dash) in [("HIDDEN", Pen::Hidden.look().1), ("CENTER", Pen::Middle.look().1)] {
        let _ = write!(o, "0\nLTYPE\n2\n{name}\n70\n0\n3\n{name}\n72\n65\n73\n{}\n40\n{}\n", dash.len(), dash.iter().sum::<f64>());
        for (i, d) in dash.iter().enumerate() { let _ = write!(o, "49\n{}\n", if i % 2 == 0 { *d } else { -*d }); }
    }
    let _ = write!(o, "0\nENDTAB\n0\nTABLE\n2\nLAYER\n70\n{}\n", PENS.len());
    for p in PENS { let _ = write!(o, "0\nLAYER\n2\n{}\n70\n0\n62\n7\n6\n{}\n", p.name(), match p { Pen::Hidden => "HIDDEN", Pen::Middle => "CENTER", _ => "CONTINUOUS" }); }
    o += "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n";
    let xy = |code: i32, p: Point2| format!("{code}\n{}\n{}\n{}\n", plain(p.x * k), code + 10, plain(p.y * k));
    for (pen, l) in &s.lines {
        let mut i = 0;
        while i < l.len() {
            let mut j = i + 1;
            while j < l.len() && l[j].a == l[j - 1].b { j += 1; }
            if j == i + 1 && l[i].bulge == 0.0 { let _ = write!(o, "0\nLINE\n8\n{}\n{}{}", pen.name(), xy(10, l[i].a), xy(11, l[i].b)); } else {
                let _ = write!(o, "0\nPOLYLINE\n8\n{}\n66\n1\n10\n0\n20\n0\n70\n0\n", pen.name());
                for t in &l[i..j] { let _ = write!(o, "0\nVERTEX\n8\n{}\n{}42\n{:.12}\n", pen.name(), xy(10, t.a), t.bulge); }
                let _ = write!(o, "0\nVERTEX\n8\n{0}\n{1}0\nSEQEND\n8\n{0}\n", pen.name(), xy(10, l[j - 1].b));
            }
            i = j;
        }
    }
    for h in &s.heads { let _ = write!(o, "0\nSOLID\n8\nsizes\n{}{}{}{}", xy(10, h[0]), xy(11, h[1]), xy(12, h[2]), xy(13, h[2])); }
    for w in &s.words {
        let text: String = w.text.chars().map(|c| match c { 'Ø' => "%%c".into(), '°' => "%%d".into(), '±' => "%%p".into(), '×' => "x".into(), c if c.is_ascii() && c != '%' => c.to_string(), _ => "?".to_string() }).collect();
        let _ = write!(o, "0\nTEXT\n8\nsizes\n{}40\n{}\n1\n{text}\n50\n{}\n72\n{}\n{}", xy(10, w.at), plain(w.h * k), if w.turned { 90 } else { 0 }, match w.from { From::Left => 0, From::Middle => 1, From::Right => 2 }, xy(11, w.at));
    }
    o + "0\nENDSEC\n0\nEOF\n"
}

/// Widths of Helvetica for the characters 32 to 126, in thousandths of its size.
const WIDE: [u16; 95] = [
    278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278, 556, 556, 556, 556, 556, 556, 556, 556, 556, 556, 278, 278, 584, 584, 584, 556, 1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556,
    833, 722, 778, 667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469, 556, 333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500, 222, 833, 556, 556, 556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334,
    260, 334, 584,
];

/// How long words of the height `h` are.
pub fn wide(text: &str, h: f64) -> f64 { text.chars().map(|c| f64::from((c as usize).checked_sub(32).and_then(|i| WIDE.get(i)).copied().unwrap_or(if c == 'Ø' { 778 } else { 584 }))).sum::<f64>() / 1000.0 * h / 0.718 }

fn pdf(s: &Sheet) -> Vec<u8> {
    let p = |v: Point2| format!("{} {}", short(v.x), short(v.y));
    // Drawn in mm.
    let mut o = String::from("2.834645669 0 0 2.834645669 0 0 cm 1 J 1 j\n");
    for pen in PENS {
        let (w, dash) = pen.look();
        let _ = writeln!(o, "{w} w [{}] 0 d", dash.iter().map(ToString::to_string).collect::<Vec<_>>().join(" "));
        for l in s.lines.iter().filter(|l| l.0 == pen).map(|l| &l.1) {
            let mut last = None;
            for t in l {
                if last != Some(t.a) { let _ = writeln!(o, "{} m", p(t.a)); }
                if t.bulge == 0.0 { let _ = writeln!(o, "{} l", p(t.b)); } else {
                    // Bows of at most a quarter of a circle each.
                    let v = t.b - t.a;
                    let c = (t.a + t.b) * 0.5 + Point2::new(-v.y, v.x) * ((1.0 / t.bulge - t.bulge) / 4.0);
                    let turn = 4.0 * t.bulge.atan();
                    let n = (turn.abs() / 1.6).ceil().max(1.0);
                    let (q, k) = (turn / n, 4.0 / 3.0 * (turn / n / 4.0).tan());
                    let at = |i: f64| { let (y, x) = (q * i).sin_cos(); let w = t.a - c; Point2::new(w.x * x - w.y * y, w.x * y + w.y * x) };
                    for i in 0..n as usize {
                        let (a, b) = (at(i as f64), at(i as f64 + 1.0));
                        let _ = writeln!(o, "{} {} {} c", p(c + a + Point2::new(-a.y, a.x) * k), p(c + b - Point2::new(-b.y, b.x) * k), p(c + b));
                    }
                }
                last = Some(t.b);
            }
            o += "S\n";
        }
    }
    for h in &s.heads { let _ = writeln!(o, "{} m {} l {} l f", p(h[0]), p(h[1]), p(h[2])); }
    let mut out: Vec<u8> = o.into_bytes();
    for w in &s.words {
        let back = match w.from { From::Left => 0.0, From::Middle => 0.5, From::Right => 1.0 } * wide(&w.text, w.h);
        let (at, m) = if w.turned { (w.at - Point2::new(0.0, back), "0 1 -1 0") } else { (w.at - Point2::new(back, 0.0), "1 0 0 1") };
        out.extend(format!("BT /F {} Tf {m} {} Tm (", short(w.h / 0.718), p(at)).bytes());
        // Latin letters have one byte each in this font.
        for c in w.text.chars() { match c { '(' | ')' | '\\' => out.extend([b'\\', c as u8]), c if (32..127).contains(&(c as u32)) || (160..256).contains(&(c as u32)) => out.push(c as u8), _ => out.push(b'?') } }
        out.extend(b") Tj ET\n");
    }
    let mut f: Vec<u8> = b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n".to_vec();
    let mut at = vec![];
    let title: String = s.title.chars().filter(|c| c.is_ascii_alphanumeric() || " ._-".contains(*c)).collect();
    let k = 72.0 / 25.4;
    let objects: [Vec<u8>; 6] = [
        b"<</Type/Catalog/Pages 2 0 R>>".to_vec(),
        b"<</Type/Pages/Kids[3 0 R]/Count 1>>".to_vec(),
        format!("<</Type/Page/Parent 2 0 R/MediaBox[0 0 {} {}]/Contents 5 0 R/Resources<</Font<</F 4 0 R>>>>>>", short(s.size.x * k), short(s.size.y * k)).into_bytes(),
        b"<</Type/Font/Subtype/Type1/BaseFont/Helvetica/Encoding/WinAnsiEncoding>>".to_vec(),
        [format!("<</Length {}>>stream\n", out.len()).as_bytes(), &out, b"\nendstream"].concat(),
        format!("<</Title({title})/Producer(PartScript)>>").into_bytes(),
    ];
    for (i, b) in objects.iter().enumerate() {
        at.push(f.len());
        f.extend(format!("{} 0 obj\n", i + 1).bytes());
        f.extend(b);
        f.extend(b"\nendobj\n");
    }
    let table = f.len();
    f.extend(format!("xref\n0 {}\n0000000000 65535 f \n", at.len() + 1).bytes());
    for a in &at { f.extend(format!("{a:010} 00000 n \n").bytes()); }
    f.extend(format!("trailer\n<</Size {}/Root 1 0 R/Info 6 0 R>>\nstartxref\n{table}\n%%EOF\n", at.len() + 1).bytes());
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn points_become_lines_and_arcs() {
        let circle: Vec<Point2> = (0..=64).map(|i| { let (y, x) = (f64::from(i) / 64.0 * std::f64::consts::TAU).sin_cos(); Point2::new(x, y) * 10.0 }).collect();
        let s = fit(&circle, 1e-6);
        assert_eq!(s.len(), 2, "{s:?}");
        assert!(s.iter().all(|s| (radius(s) - 10.0).abs() < 1e-9));
        let mut row: Vec<Point2> = (0..=5).map(|i| Point2::new(f64::from(i), 0.0)).collect();
        row.extend((1..=5).map(|i| Point2::new(5.0, f64::from(i))));
        assert_eq!(fit(&row, 1e-6).len(), 2);
        // A circle from its edge: from the middle to one end, back to the other one, and to the middle.
        let edge: Vec<Point2> = circle.iter().map(|p| Point2::new(p.y, 0.0)).collect();
        let s = fit(&edge[..60], 1e-6);
        assert!(s.iter().any(|s| (s.a.x.max(s.b.x) - 10.0).abs() < 1e-9) && s.iter().any(|s| (s.a.x.min(s.b.x) + 10.0).abs() < 1e-9), "{s:?}");
    }
}
