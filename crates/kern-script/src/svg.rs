//! SVG files. y runs down there, so it is turned over; the origin stays where it is.
use crate::drawing::{Found, Named, Step, follow, plain, steps};
use crate::flat;
use crate::kernel::Seg2;
use crate::shape::{Bad, bad};
use kern_math::{Point2, Vec2};
use std::f64::consts::{PI, TAU};
use std::fmt::Write;

pub fn write(parts: &[Named]) -> String {
    let all = || parts.iter().flat_map(|p| p.1.iter().flatten().flatten()).map(flat::bounds);
    let (lo, hi) = all().reduce(|a, b| (a.0.min(b.0), a.1.max(b.1))).unwrap_or_default();
    // Room for the line itself.
    let (lo, hi) = (lo - Vec2::new(0.1, 0.1), hi + Vec2::new(0.1, 0.1));
    let size = hi - lo;
    let short = |x: f64| plain((x * 1e3).round() / 1e3);
    let mut o = format!("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{0}mm\" height=\"{1}mm\" viewBox=\"{2} {3} {0} {1}\" fill=\"none\" stroke=\"#000\" stroke-width=\"0.1\">\n", short(size.x), short(size.y), short(lo.x), short(-hi.y));
    let p = |v: Point2| format!("{} {}", plain(v.x), plain(-v.y));
    for (name, shapes) in parts {
        let _ = writeln!(o, "<g id=\"{name}\">");
        for s in shapes {
            o += "<path d=\"";
            for l in s {
                let v = steps(l);
                let _ = write!(o, "M{}", p(v[0].a));
                for s in &v {
                    if s.bulge == 0.0 { let _ = write!(o, "L{}", p(s.b)); } else {
                        let r = plain(s.a.dist(s.b) * (s.bulge.abs() + 1.0 / s.bulge.abs()) / 4.0);
                        let _ = write!(o, "A{r} {r} 0 {} {} {}", u8::from(s.bulge.abs() > 1.0), u8::from(s.bulge < 0.0), p(s.b));
                    }
                }
                o.push('Z');
            }
            o += "\"/>\n";
        }
        o += "</g>\n";
    }
    o + "</svg>\n"
}

/// `(x, y)` goes to `(a x + c y + e, b x + d y + f)`.
#[derive(Clone, Copy)]
struct Place([f64; 6]);

impl Place {
    fn at(&self, p: Point2) -> Point2 { let m = self.0; Point2::new(m[0] * p.x + m[2] * p.y + m[4], m[1] * p.x + m[3] * p.y + m[5]) }
    /// First `o`, then this.
    fn after(&self, o: &Place) -> Place {
        let (m, n) = (self.0, o.0);
        Place([m[0] * n[0] + m[2] * n[1], m[1] * n[0] + m[3] * n[1], m[0] * n[2] + m[2] * n[3], m[1] * n[2] + m[3] * n[3], m[0] * n[4] + m[2] * n[5] + m[4], m[1] * n[4] + m[3] * n[5] + m[5]])
    }
    fn round(&self) -> Option<f64> {
        let (x, y) = (Vec2::new(self.0[0], self.0[1]), Vec2::new(self.0[2], self.0[3]));
        let (a, b) = (x.norm(), y.norm());
        ((a - b).abs() < 1e-9 * a && x.dot(y).abs() < 1e-9 * a * b).then(|| a * x.cross(y).signum())
    }
}

/// The numbers at the start of a text, which may stand close together as in `1-2.5.5`.
struct Numbers<'a>(&'a [u8], usize);

impl Numbers<'_> {
    fn space(&mut self) { while self.0.get(self.1).is_some_and(|c| c.is_ascii_whitespace() || *c == b',') { self.1 += 1; } }
    fn next(&mut self) -> Option<f64> {
        self.space();
        let (s, from) = (self.0, self.1);
        let mut i = from;
        let digits = |i: &mut usize| { let a = *i; while s.get(*i).is_some_and(u8::is_ascii_digit) { *i += 1; } *i > a };
        if matches!(s.get(i), Some(b'+' | b'-')) { i += 1; }
        let whole = digits(&mut i);
        let part = s.get(i) == Some(&b'.') && { i += 1; digits(&mut i) };
        if !whole && !part { return None; }
        if matches!(s.get(i), Some(b'e' | b'E')) { let mut j = i + 1; if matches!(s.get(j), Some(b'+' | b'-')) { j += 1; } if digits(&mut j) { i = j; } }
        self.1 = i;
        std::str::from_utf8(&s[from..i]).ok()?.parse().ok().filter(|x: &f64| x.is_finite())
    }
    /// A 0 or 1, which needs no room after it.
    fn flag(&mut self) -> Option<bool> { self.space(); let c = *self.0.get(self.1)?; self.1 += 1; match c { b'0' => Some(false), b'1' => Some(true), _ => None } }
    fn point(&mut self) -> Option<Point2> { Some(Point2::new(self.next()?, self.next()?)) }
}

fn numbers(s: &str) -> Vec<f64> { let mut n = Numbers(s.as_bytes(), 0); std::iter::from_fn(|| n.next()).collect() }

/// A length in units of the drawing, 96 to the inch.
fn length(s: &str) -> Option<f64> {
    let mut n = Numbers(s.as_bytes(), 0);
    let x = n.next()?;
    Some(x * match s[n.1..].trim() { "" | "px" => 1.0, "mm" => 96.0 / 25.4, "cm" => 960.0 / 25.4, "in" => 96.0, "pt" => 96.0 / 72.0, "pc" => 16.0, "Q" => 24.0 / 25.4, _ => return None })
}

fn transform(s: &str) -> Place {
    let mut all = Place([1.0, 0.0, 0.0, 1.0, 0.0, 0.0]);
    for t in s.split(')') {
        let Some((name, v)) = t.split_once('(') else { continue };
        let v = numbers(v);
        let n = |i: usize, other: f64| v.get(i).copied().unwrap_or(other);
        let one = match name.trim_matches(|c: char| c == ',' || c.is_whitespace()) {
            "matrix" if v.len() == 6 => [v[0], v[1], v[2], v[3], v[4], v[5]],
            "translate" => [1.0, 0.0, 0.0, 1.0, n(0, 0.0), n(1, 0.0)],
            "scale" => [n(0, 1.0), 0.0, 0.0, n(1, n(0, 1.0)), 0.0, 0.0],
            "rotate" => { let ((s, c), x, y) = (n(0, 0.0).to_radians().sin_cos(), n(1, 0.0), n(2, 0.0)); [c, s, -s, c, x - c * x + s * y, y - s * x - c * y] }
            "skewX" => [1.0, 0.0, n(0, 0.0).to_radians().tan(), 1.0, 0.0, 0.0],
            "skewY" => [1.0, n(0, 0.0).to_radians().tan(), 0.0, 1.0, 0.0, 0.0],
            _ => continue,
        };
        all = all.after(&Place(one));
    }
    all
}

/// A tag: its name without what stands before a colon, and its attributes.
struct Tag<'a> { name: &'a str, attrs: Vec<(&'a str, &'a str)>, end: bool, alone: bool }

impl Tag<'_> {
    fn get(&self, name: &str) -> Option<&str> { self.attrs.iter().find(|a| a.0 == name).map(|a| a.1) }
    fn num(&self, name: &str) -> f64 { self.get(name).and_then(length).unwrap_or(0.0) }
    /// From `style="..."`, or an attribute of its own.
    fn style(&self, name: &str) -> Option<&str> { self.get("style").and_then(|s| s.split(';').filter_map(|p| p.split_once(':')).find(|p| p.0.trim() == name).map(|p| p.1.trim())).or_else(|| self.get(name)) }
}

/// The tags of a text, without what stands between them.
fn tags(s: &str) -> Vec<Tag<'_>> {
    let mut out = vec![];
    let mut at = 0;
    while let Some(i) = s[at..].find('<') {
        let t = &s[at + i + 1..];
        let skip = |open: &str, close: &str| t.starts_with(open).then(|| t.find(close).map_or(t.len(), |e| e + close.len()));
        if let Some(n) = skip("!--", "-->").or_else(|| skip("![CDATA[", "]]>")).or_else(|| skip("?", "?>")).or_else(|| skip("!", ">")) { at += i + 1 + n; continue; }
        let b = t.as_bytes();
        let mut j = usize::from(b.first() == Some(&b'/'));
        let end = j == 1;
        let word = |j: &mut usize| { let a = *j; while b.get(*j).is_some_and(|c| !c.is_ascii_whitespace() && !matches!(c, b'=' | b'>' | b'/')) { *j += 1; } t[a..*j].rsplit(':').next().unwrap_or("") };
        let blank = |j: &mut usize| while b.get(*j).is_some_and(u8::is_ascii_whitespace) { *j += 1; };
        let name = word(&mut j);
        let (mut attrs, mut alone) = (vec![], false);
        loop {
            blank(&mut j);
            match b.get(j) {
                None => break,
                Some(b'>') => { j += 1; break; }
                Some(b'/') => { alone = b.get(j + 1) == Some(&b'>'); j += 1; }
                Some(b'=') => j += 1,
                Some(_) => {
                    let key = word(&mut j);
                    blank(&mut j);
                    if b.get(j) != Some(&b'=') { continue; }
                    j += 1;
                    blank(&mut j);
                    let Some(q @ (b'"' | b'\'')) = b.get(j) else { continue };
                    let e = t[j + 1..].find(char::from(*q)).map_or(t.len(), |e| e + j + 1);
                    attrs.push((key, &t[j + 1..e]));
                    j = (e + 1).min(t.len());
                }
            }
        }
        out.push(Tag { name, attrs, end, alone });
        at += i + 1 + j;
    }
    out
}

/// What goes for everything inside a group.
struct Group<'a> { name: &'a str, at: Place, filled: bool, hidden: bool, chosen: bool }

pub fn read(bytes: &[u8], layer: Option<&str>) -> Result<Found, Bad> {
    let text = String::from_utf8_lossy(bytes);
    let tags = tags(&text);
    let Some(root) = tags.iter().find(|t| t.name == "svg" && !t.end) else { return bad("this is no SVG file", "check the file") };
    let mut found = Found::default();
    let view = root.get("viewBox").map(numbers).filter(|v| v.len() == 4 && v[2] > 0.0 && v[3] > 0.0);
    let (w, h) = (root.get("width").and_then(length), root.get("height").and_then(length));
    // Both ways alike, as programs show it.
    let k = 25.4 / 96.0 * match (view, w, h) { (Some(v), Some(w), Some(h)) => (w / v[2]).min(h / v[3]), (Some(v), Some(w), None) => w / v[2], (Some(v), None, Some(h)) => h / v[3], _ => 1.0 };
    let mut stack: Vec<Group<'_>> = vec![];
    let start = Group { name: "", at: Place([k, 0.0, 0.0, -k, 0.0, 0.0]), filled: true, hidden: false, chosen: layer.is_none() };
    for t in &tags {
        if t.end { if let Some(i) = stack.iter().rposition(|g| g.name == t.name) { stack.truncate(i); } continue; }
        let up = stack.last().unwrap_or(&start);
        let names = || [t.get("id"), t.get("label")].into_iter().flatten();
        found.layers.extend(names().filter(|_| t.name == "g").map(String::from));
        let g = Group {
            name: t.name,
            at: t.get("transform").map_or(up.at, |s| up.at.after(&transform(s))),
            filled: t.style("fill").map_or(up.filled, |f| f != "none"),
            hidden: up.hidden || t.style("display") == Some("none") || matches!(t.name, "defs" | "clipPath" | "mask" | "symbol" | "pattern" | "marker" | "style" | "script" | "metadata" | "title" | "desc"),
            chosen: up.chosen || names().any(|n| layer == Some(n)),
        };
        if !g.hidden && g.chosen { draw(t, &g, &mut found); }
        if !t.alone { if stack.len() >= 1000 { return bad("the groups of the drawing are nested too deep", "save it again without groups"); } stack.push(g); }
    }
    Ok(found)
}

fn draw(t: &Tag<'_>, g: &Group<'_>, found: &mut Found) {
    let mut pen = Pen { at: g.at, filled: g.filled, now: Point2::ZERO, start: Point2::ZERO, row: vec![], found };
    match t.name {
        "path" => { if pen.path(t.get("d").unwrap_or("")).is_none() { pen.found.skip("path with a mistake"); } }
        "rect" => {
            let (x, y, w, h) = (t.num("x"), t.num("y"), t.num("width"), t.num("height"));
            if w <= 0.0 || h <= 0.0 { return; }
            let (rx, ry) = (t.get("rx").and_then(length), t.get("ry").and_then(length));
            let (rx, ry) = (rx.or(ry).unwrap_or(0.0).clamp(0.0, w / 2.0), ry.or(rx).unwrap_or(0.0).clamp(0.0, h / 2.0));
            pen.go(Point2::new(x + rx, y));
            for (dx, dy, a, b) in [(w, 0.0, 0.0, ry), (w, h, -rx, 0.0), (0.0, h, 0.0, -ry), (0.0, 0.0, rx, 0.0)] {
                let c = Point2::new(x + dx, y + dy);
                // To the start of the corner, then around it.
                pen.line(c - if a == 0.0 { Vec2::new(rx * b.signum(), 0.0) } else { Vec2::new(0.0, -ry * a.signum()) });
                if rx > 0.0 && ry > 0.0 { pen.arc(rx, ry, 0.0, false, true, c + Vec2::new(a, b)); }
            }
            pen.end(true);
        }
        "circle" | "ellipse" => {
            let (c, r) = (Point2::new(t.num("cx"), t.num("cy")), t.num("r"));
            let (rx, ry) = if t.name == "circle" { (r, r) } else { (t.num("rx"), t.num("ry")) };
            if rx <= 0.0 || ry <= 0.0 { return; }
            match g.at.round() {
                Some(k) if rx == ry => pen.found.circle(g.at.at(c), rx * k.abs()),
                Some(k) => { let o = g.at.at(c); pen.found.loops.push(vec![Seg2::Ellipse { center: o, a: g.at.at(c + Vec2::new(rx, 0.0)) - o, b: (g.at.at(c + Vec2::new(0.0, ry)) - o) * k.signum() }]); }
                None => { let v = Vec2::new(rx, 0.0); pen.go(c - v); pen.arc(rx, ry, 0.0, false, true, c + v); pen.arc(rx, ry, 0.0, false, true, c - v); pen.end(true); }
            }
        }
        "line" => { pen.go(Point2::new(t.num("x1"), t.num("y1"))); pen.line(Point2::new(t.num("x2"), t.num("y2"))); pen.filled = false; pen.end(false); }
        "polyline" | "polygon" => {
            let mut n = Numbers(t.get("points").unwrap_or("").as_bytes(), 0);
            let Some(p) = n.point() else { return };
            pen.go(p);
            while let Some(p) = n.point() { pen.line(p); }
            pen.end(t.name == "polygon");
        }
        "text" | "image" | "use" | "foreignObject" => pen.found.skip(t.name),
        _ => {}
    }
}

/// Draws like the commands of a path.
struct Pen<'a> { at: Place, filled: bool, now: Point2, start: Point2, row: Vec<Step>, found: &'a mut Found }

impl Pen<'_> {
    fn go(&mut self, p: Point2) { self.end(false); (self.now, self.start) = (p, p); }
    /// What is filled is closed, even if the last line is missing.
    fn end(&mut self, close: bool) { let r = std::mem::take(&mut self.row); let close = close || self.filled && r.len() > 1; self.found.row(r, close); }
    fn line(&mut self, p: Point2) { self.row.push(Step { a: self.at.at(self.now), b: self.at.at(p), bulge: 0.0 }); self.now = p; }
    fn curve(&mut self, c: Point2, d: Point2, p: Point2) {
        let (a, at) = (self.now, self.at);
        let f = |t: f64| { let u = 1.0 - t; at.at(a * (u * u * u) + c * (3.0 * u * u * t) + d * (3.0 * u * t * t) + p * (t * t * t)) };
        for i in 0..2 { follow(&f, f64::from(i) / 2.0, f64::from(i + 1) / 2.0, 8, &mut self.row); }
        self.now = p;
    }
    fn arc(&mut self, rx: f64, ry: f64, tilt: f64, large: bool, right: bool, p: Point2) {
        let (a, at) = (self.now, self.at);
        let (mut rx, mut ry) = (rx.abs(), ry.abs());
        if a == p { return; }
        if rx < 1e-12 || ry < 1e-12 { self.line(p); return; }
        // The middle, where the ellipse is a circle of radius 1.
        let (s, c) = tilt.to_radians().sin_cos();
        let to = |v: Vec2, rx: f64, ry: f64| Vec2::new((c * v.x + s * v.y) / rx, (c * v.y - s * v.x) / ry);
        let half = to(a - p, rx, ry).norm() / 2.0;
        if half > 1.0 { rx *= half; ry *= half; }
        let (u, v) = (to(a, rx, ry), to(p, rx, ry));
        let w = v - u;
        let off = (1.0 / w.norm2() - 0.25).max(0.0).sqrt() * if large == right { -1.0 } else { 1.0 };
        let m = (u + v) * 0.5 + Vec2::new(-w.y, w.x) * off;
        let from = (u - m).y.atan2((u - m).x);
        let mut turn = (v - m).y.atan2((v - m).x) - from;
        if right { turn = turn.rem_euclid(TAU); } else { turn = -(-turn).rem_euclid(TAU); }
        let f = |t: f64| { if t == 0.0 { return at.at(a); } if t == 1.0 { return at.at(p); } let (y, x) = (from + turn * t).sin_cos(); let q = m + Vec2::new(x, y); at.at(Vec2::new(c * q.x * rx - s * q.y * ry, s * q.x * rx + c * q.y * ry)) };
        let n = if turn.abs() > 0.9 * PI { 2 } else { 1 };
        for i in 0..n {
            let (t0, t1) = (f64::from(i) / f64::from(n), f64::from(i + 1) / f64::from(n));
            match at.round() {
                Some(k) if (rx - ry).abs() < 1e-9 * rx => self.row.push(Step { a: f(t0), b: f(t1), bulge: (turn / 4.0 / f64::from(n)).tan() * k.signum() }),
                _ => follow(&f, t0, t1, 9, &mut self.row),
            }
        }
        self.now = p;
    }

    /// `None` if there is a mistake; what comes before it is drawn.
    fn path(&mut self, d: &str) -> Option<()> {
        let mut n = Numbers(d.as_bytes(), 0);
        let mut cmd = 0u8;
        // The last control point, for curves that go on smoothly.
        let mut last = (0u8, Point2::ZERO);
        let done = loop {
            n.space();
            match d.as_bytes().get(n.1) {
                None => break Some(()),
                Some(c) if c.is_ascii_alphabetic() => { cmd = *c; n.1 += 1; }
                Some(_) if cmd == 0 || cmd.eq_ignore_ascii_case(&b'z') => break None,
                Some(_) => cmd = match cmd { b'M' => b'L', b'm' => b'l', c => c },
            }
            let o = if cmd.is_ascii_lowercase() { self.now } else { Point2::ZERO };
            let (up, mirror) = (cmd.to_ascii_uppercase(), self.now * 2.0 - last.1);
            let mut held = (up, self.now);
            let ok = (|| {
                match up {
                    b'M' => { let p = n.point()? + o; self.go(p); }
                    b'L' => { let p = n.point()? + o; self.line(p); }
                    b'H' => { let x = n.next()?; self.line(Point2::new(x + o.x, self.now.y)); }
                    b'V' => { let y = n.next()?; self.line(Point2::new(self.now.x, y + o.y)); }
                    b'C' => { let (c, e, p) = (n.point()? + o, n.point()? + o, n.point()? + o); self.curve(c, e, p); held = (b'C', e); }
                    b'S' => { let c = if last.0 == b'C' { mirror } else { self.now }; let (e, p) = (n.point()? + o, n.point()? + o); self.curve(c, e, p); held = (b'C', e); }
                    b'Q' | b'T' => {
                        let c = if up == b'Q' { n.point()? + o } else if last.0 == b'Q' { mirror } else { self.now };
                        let (a, p) = (self.now, n.point()? + o);
                        self.curve(a + (c - a) * (2.0 / 3.0), p + (c - p) * (2.0 / 3.0), p);
                        held = (b'Q', c);
                    }
                    b'A' => { let (rx, ry, tilt, l, r) = (n.next()?, n.next()?, n.next()?, n.flag()?, n.flag()?); let p = n.point()? + o; self.arc(rx, ry, tilt, l, r, p); }
                    b'Z' => { let s = self.start; self.end(true); self.now = s; }
                    _ => return None,
                }
                Some(())
            })();
            if ok.is_none() { break None; }
            last = held;
        };
        self.end(false);
        done
    }
}

#[cfg(test)]
mod tests {
    use crate::drawing::{Kind, read};
    use crate::flat;
    use crate::shape::signed_area;
    use std::f64::consts::PI;

    /// Area in square mm, left lower corner and what was said.
    fn go(size: &str, body: &str, layer: Option<&str>) -> (f64, [f64; 2], String) {
        let f = format!("<?xml version='1.0'?><!DOCTYPE svg [ <!-- < --> ]><svg xmlns=\"http://www.w3.org/2000/svg\" {size}><title>a > b</title>{body}</svg>");
        let r = read(Kind::Svg, f.as_bytes(), layer).unwrap();
        let lo = r.shapes.iter().flat_map(|s| &s.0).map(|s| flat::bounds(s).0).reduce(|a, b| a.min(b)).unwrap();
        (r.shapes.iter().map(|(o, h)| signed_area(o) + h.iter().map(|l| signed_area(l)).sum::<f64>()).sum(), [lo.x, lo.y], r.notes.join("; "))
    }

    #[test]
    fn every_kind_of_shape_is_read() {
        let mm = "width='100mm' height='50mm' viewBox='0 0 100 50'";
        let cases = [
            ("<rect x='1' y='2' width='10' height='5'/>", 50.0),
            ("<rect width='10' height='6' rx='2'/>", 60.0 - (4.0 - PI) * 4.0),
            ("<rect width='10' height='6' rx='3' ry='1'/>", 60.0 - (4.0 - PI) * 3.0),
            ("<circle cx='5' cy='5' r='3'/><circle cx='5' cy='5' r='2'/>", 5.0 * PI),
            ("<ellipse rx='4' ry='2'/>", 8.0 * PI),
            ("<ellipse rx='4' ry='2' transform='rotate(30) skewX(20)'/>", 8.0 * PI),
            ("<circle r='4' transform='scale(1 .5)'/>", 8.0 * PI),
            ("<g transform='translate(5,5) scale(2)'><polygon points='0,0 4,0 4,3'/></g>", 24.0),
            ("<path d='M0 0h10v10H0z m2,2 v2h2v-2z'/>", 96.0),
            // An open one that is filled, numbers close together, and flags without room.
            ("<path d='M0 0L10-0L10 10'/>", 50.0),
            ("<path d='M10 0a5 5 0 1110 0 5 5 0 01-10 0'/>", 25.0 * PI),
            ("<path d='M0,0C0,10 10,10 10,0z'/>", 60.0),
            ("<path d='M0 0Q5 10 10 0z'/>", 100.0 / 3.0),
            // Lines without a filling that meet.
            ("<g style='fill:none;stroke:red'><path d='M0 0H8'/><path d='M8 6V0'/><line x1='0' y1='0' x2='8' y2='6'/></g>", 24.0),
            ("<defs><rect width='50' height='50'/></defs><!-- <rect/> --><g display='none'><rect width='9' height='9'/></g><rect width='2' height='2'/>", 4.0),
        ];
        for (body, want) in cases {
            let (a, _, said) = go(mm, body, None);
            assert!((a - want).abs() < 4e-3 * want && said.is_empty(), "{body}: {a}, not {want}; {said}");
        }
    }

    #[test]
    fn sizes_places_and_layers() {
        let r = "<g id='cut'><rect x='10' y='20' width='10' height='5'/></g><g id='fold' label='Fold'><rect width='1' height='1'/><text>hi</text></g>";
        let near = |a: (f64, [f64; 2], String), want: (f64, [f64; 2])| assert!((a.0 - want.0).abs() < 1e-6 && (a.1[0] - want.1[0]).abs() < 1e-5 && (a.1[1] - want.1[1]).abs() < 1e-5, "{a:?}, not {want:?}");
        near(go("width='100mm' height='50mm' viewBox='0 0 100 50'", r, Some("cut")), (50.0, [10.0, -25.0]));
        near(go("width='2in' height='1in' viewBox='0 0 50.8 25.4'", r, Some("cut")), (50.0, [10.0, -25.0]));
        let k = 25.4 / 96.0;
        near(go("", r, Some("cut")), (50.0 * k * k, [10.0 * k, -25.0 * k]));
        assert_eq!(go("", r, Some("Fold")).2, "left out: 1 text");
        assert!(read(Kind::Svg, b"<svg><rect width='1' height='1'/></svg>", Some("x")).is_err());
        for junk in ["", "<svg", "<svg><path d='M0 0L", "<svg><path d='1 2'/></svg>", "<svg a=>", "<svg><rect width='1e999' height='5'/></svg>", "<svg></g></svg>"] { assert!(read(Kind::Svg, junk.as_bytes(), None).is_err(), "{junk}"); }
    }
}
