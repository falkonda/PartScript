//! Text as outlines of lines and arcs, from TrueType fonts. A font can come from anywhere, so nothing
//! in it is trusted: every read may fail.
use crate::flat::{self, Loop};
use crate::kernel::{BoolOp, Seg2};
use crate::shape::{Bad, bad, reversed, signed_area};
use kern_math::{Point2, Vec2};

static OWN: &[u8] = include_bytes!("../font/DejaVuSans-Bold.ttf");

/// Side by side from the left, letters without their place in a line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Align { Left, Center, Right }

struct Font<'a> {
    data: &'a [u8],
    glyf: usize,
    loca: usize,
    long: bool,
    glyphs: usize,
    cmap: (usize, u16),
    hmtx: usize,
    /// Glyphs with a width of their own.
    widths: usize,
    /// Start and number of the pairs that move closer or apart.
    kern: Option<(usize, usize)>,
}

/// A point of an outline in units of the font, and whether the outline goes through it.
type Node = (Vec2, bool);

impl<'a> Font<'a> {
    fn u16(&self, at: usize) -> Option<u16> { let b = self.data.get(at..at.checked_add(2)?)?; Some(u16::from_be_bytes([b[0], b[1]])) }
    fn i16(&self, at: usize) -> Option<f64> { Some(f64::from(self.u16(at)? as i16)) }
    fn u32(&self, at: usize) -> Option<usize> { Some(usize::from(self.u16(at)?) << 16 | usize::from(self.u16(at + 2)?)) }

    fn read(data: &'a [u8]) -> Option<Font<'a>> {
        let mut f = Font { data, glyf: 0, loca: 0, long: false, glyphs: 0, cmap: (0, 0), hmtx: 0, widths: 0, kern: None };
        let n = usize::from(f.u16(4)?);
        let find = |tag: &[u8; 4]| (0..n).map(|i| 12 + 16 * i).find(|at| data.get(*at..at + 4) == Some(tag)).and_then(|at| f.u32(at + 8));
        let (head, maxp, hhea, cmap) = (find(b"head")?, find(b"maxp")?, find(b"hhea")?, find(b"cmap")?);
        let (glyf, loca, hmtx, kern) = (find(b"glyf")?, find(b"loca")?, find(b"hmtx")?, find(b"kern"));
        let tables = (0..usize::from(f.u16(cmap + 2)?)).filter_map(|i| {
            let at = cmap + 4 + 8 * i;
            let (host, sub) = (f.u16(at)?, cmap + f.u32(at + 4)?);
            let kind = f.u16(sub)?;
            // Tables by Unicode; 3.0 is for fonts of signs.
            ((host == 0 || host == 3 && matches!(f.u16(at + 2)?, 1 | 10)) && matches!(kind, 4 | 12)).then_some((sub, kind))
        });
        let best = tables.max_by_key(|t| t.1)?;
        let pairs = kern.filter(|k| f.u16(*k) == Some(0) && f.u16(k + 8).is_some_and(|c| c & 0xff07 == 1)).and_then(|k| Some((k + 18, usize::from(f.u16(k + 10)?))));
        (f.glyf, f.loca, f.hmtx, f.kern, f.cmap) = (glyf, loca, hmtx, pairs, best);
        (f.long, f.glyphs, f.widths) = (f.u16(head + 50)? != 0, usize::from(f.u16(maxp + 4)?), usize::from(f.u16(hhea + 34)?));
        (f.widths > 0).then_some(f)
    }

    /// The glyph of a character. 0 is the box for a missing one.
    fn glyph(&self, c: char) -> Option<usize> {
        let (at, kind) = self.cmap;
        let c = c as usize;
        let g = if kind == 12 {
            let g = (0..self.u32(at + 12)?.min(self.data.len() / 12)).map(|i| at + 16 + 12 * i).find(|g| self.u32(*g).is_some_and(|a| a <= c) && self.u32(g + 4).is_some_and(|b| c <= b))?;
            self.u32(g + 8)? + (c - self.u32(g)?)
        } else {
            let two = usize::from(self.u16(at + 6)?);
            let i = (0..two / 2).find(|i| self.u16(at + 14 + 2 * i).is_some_and(|end| c <= usize::from(end)))?;
            let start = at + 16 + two + 2 * i;
            let first = usize::from(self.u16(start)?);
            if c < first { return None; }
            let (shift, range) = (usize::from(self.u16(start + two)?), usize::from(self.u16(start + 2 * two)?));
            if range == 0 { (c + shift) & 0xffff } else {
                match usize::from(self.u16(start + 2 * two + range + 2 * (c - first))?) { 0 => 0, g => (g + shift) & 0xffff }
            }
        };
        (g > 0 && g < self.glyphs).then_some(g)
    }

    fn width(&self, g: usize) -> Option<f64> { Some(f64::from(self.u16(self.hmtx + 4 * g.min(self.widths - 1))?)) }

    /// How much closer or further apart two letters stand.
    fn pair(&self, a: usize, b: usize) -> f64 {
        let Some((at, n)) = self.kern else { return 0.0 };
        let key = a << 16 | b;
        let (mut lo, mut hi) = (0, n);
        while lo < hi {
            let mid = (lo + hi) / 2;
            match self.u32(at + 6 * mid) { Some(k) if k == key => return self.i16(at + 6 * mid + 4).unwrap_or(0.0), Some(k) if k < key => lo = mid + 1, _ => hi = mid }
        }
        0.0
    }

    /// Adds the closed outlines of a glyph. `left` counts the parts that it may still have.
    fn outlines(&self, g: usize, left: &mut usize, out: &mut Vec<Vec<Node>>) -> Option<()> {
        *left = left.checked_sub(1)?;
        if g >= self.glyphs { return None; }
        let place = |i: usize| if self.long { self.u32(self.loca + 4 * i) } else { Some(2 * usize::from(self.u16(self.loca + 2 * i)?)) };
        let (from, to) = (place(g)?, place(g + 1)?);
        if from == to { return Some(()); }
        let at = self.glyf + from;
        let n = self.i16(at)?;
        if n < 0.0 { return self.parts(at + 10, left, out); }
        let n = n as usize;
        if n == 0 { return Some(()); }
        let ends: Vec<usize> = (0..n).map(|i| self.u16(at + 10 + 2 * i).map(usize::from)).collect::<Option<_>>()?;
        let total = ends.last()? + 1;
        let mut p = at + 10 + 2 * n;
        p += 2 + usize::from(self.u16(p)?);
        let byte = |p: &mut usize| { let b = *self.data.get(*p)?; *p += 1; Some(b) };
        let mut flags = Vec::with_capacity(total);
        while flags.len() < total {
            let f = byte(&mut p)?;
            let again = if f & 8 != 0 { usize::from(byte(&mut p)?) } else { 0 };
            flags.extend(std::iter::repeat_n(f, 1 + again));
        }
        let mut axis = |short: u8, same: u8| {
            let mut v = 0.0;
            flags[..total].iter().map(|f| {
                if f & short != 0 { let d = f64::from(byte(&mut p)?); v += if f & same != 0 { d } else { -d }; } else if f & same == 0 { v += self.i16(p)?; p += 2; }
                Some(v)
            }).collect::<Option<Vec<f64>>>()
        };
        let (x, y) = (axis(2, 16)?, axis(4, 32)?);
        let mut start = 0;
        for e in ends {
            if e < start || e >= total { return None; }
            out.push((start..=e).map(|i| (Vec2::new(x[i], y[i]), flags[i] & 1 != 0)).collect());
            start = e + 1;
        }
        Some(())
    }

    /// A glyph that is put together from others, such as a letter and its accent.
    fn parts(&self, mut p: usize, left: &mut usize, out: &mut Vec<Vec<Node>>) -> Option<()> {
        loop {
            let (f, g) = (self.u16(p)?, usize::from(self.u16(p + 2)?));
            p += 4;
            let d = if f & 1 != 0 { p += 4; Vec2::new(self.i16(p - 4)?, self.i16(p - 2)?) } else { let b = self.u16(p)?.to_be_bytes(); p += 2; Vec2::new(f64::from(b[0] as i8), f64::from(b[1] as i8)) };
            // Placed by two points that meet: hardly any font does that.
            if f & 2 == 0 { return None; }
            let mut k = || { p += 2; Some(self.i16(p - 2)? / 16384.0) };
            let (a, b, c, e) = if f & 8 != 0 { let s = k()?; (s, 0.0, 0.0, s) } else if f & 0x40 != 0 { (k()?, 0.0, 0.0, k()?) } else if f & 0x80 != 0 { (k()?, k()?, k()?, k()?) } else { (1.0, 0.0, 0.0, 1.0) };
            let first = out.len();
            self.outlines(g, left, out)?;
            for n in out[first..].iter_mut().flatten() { n.0 = Vec2::new(a * n.0.x + c * n.0.y, b * n.0.x + e * n.0.y) + d; }
            if f & 0x20 == 0 { return Some(()); }
        }
    }
}

/// A bow from `a` to `b` that leaves towards `c` and arrives from there, as two arcs that go over into
/// each other smoothly, and as more of them where two are further off than `off`.
fn bow(a: Point2, c: Point2, b: Point2, off: f64, deep: u32, out: &mut Loop) {
    let (v, s, e) = (b - a, c - a, b - c);
    let (ls, le, lv) = (s.norm(), e.norm(), v.norm());
    if lv < 1e-9 { return; }
    // How far the bow is from the straight line at its middle.
    if ls < 1e-9 || le < 1e-9 || (v.cross(s) / lv).abs() / 2.0 < off / 10.0 { out.push(Seg2::Line { a, b }); return; }
    let (s, e) = (s * (1.0 / ls), e * (1.0 / le));
    let at = |t: f64| { let u = 1.0 - t; a * (u * u) + c * (2.0 * u * t) + b * (t * t) };
    let two = || {
        let (k, q) = (2.0 * (1.0 - s.dot(e)), v.dot(s + e));
        if k < 1e-9 { return None; }
        let d = ((q * q + k * v.dot(v)).sqrt() - q) / k;
        let m = (a + s * d + b - e * d) * 0.5;
        // Through `p` and `m`, with the heading `h` at `p`.
        let arc = |p: Point2, h: Vec2| { let (n, w) = (Vec2::new(-h.y, h.x), m - p); let r = w.dot(w) / (2.0 * n.dot(w)); r.is_finite().then(|| (p + n * r, r)) };
        let ((c1, r1), (c2, r2)) = (arc(a, s)?, arc(b, e)?);
        if r1 * r2 <= 0.0 || r1.abs().max(r2.abs()) > 1e4 * lv { return None; }
        let far = (1..16).map(|i| { let p = at(f64::from(i) / 16.0); let near = if (m - a).dot(s + e) > (p - a).dot(s + e) { p.dist(c1) - r1.abs() } else { p.dist(c2) - r2.abs() }; near.abs() }).fold(0.0, f64::max);
        Some((m, c1, c2, r1 > 0.0, far))
    };
    match two() {
        Some((m, c1, c2, ccw, far)) if far <= off || deep == 0 => out.extend([Seg2::Arc { a, b: m, center: c1, ccw }, Seg2::Arc { a: m, b, center: c2, ccw }]),
        None if deep == 0 => out.push(Seg2::Line { a, b }),
        _ => { let m = at(0.5); bow(a, (a + c) * 0.5, m, off, deep - 1, out); bow(m, (c + b) * 0.5, b, off, deep - 1, out); }
    }
}

/// A closed outline of a glyph, `k` times as large.
fn traced(nodes: &[Node], k: f64, off: f64) -> Loop {
    // Between two points beside the outline lies one on it.
    let mut n: Vec<Node> = vec![];
    for (i, (p, on)) in nodes.iter().enumerate() {
        let (q, was) = nodes[(i + nodes.len() - 1) % nodes.len()];
        if !on && !was { n.push(((*p + q) * 0.5 * k, true)); }
        n.push((*p * k, *on));
    }
    let Some(first) = n.iter().position(|p| p.1) else { return vec![] };
    n.rotate_left(first);
    let mut out = vec![];
    let mut i = 0;
    while i < n.len() {
        let (a, next) = (n[i].0, n[(i + 1) % n.len()]);
        if next.1 { if a.dist(next.0) > 1e-9 { out.push(Seg2::Line { a, b: next.0 }); } i += 1; } else { bow(a, next.0, n[(i + 2) % n.len()].0, off, 5, &mut out); i += 2; }
    }
    out
}

/// The outlines of one glyph: those with material turn left, holes turn right.
fn drawn(f: &Font<'_>, g: usize, k: f64, off: f64) -> Result<Option<Vec<Loop>>, Bad> {
    let mut nodes = vec![];
    if f.outlines(g, &mut 64, &mut nodes).is_none() { return Ok(None); }
    let mut loops: Vec<Loop> = nodes.iter().map(|n| traced(n, k, off)).filter(|l| l.len() > 1 && signed_area(l).abs() > 1e-9).collect();
    // The other way round in most fonts. The largest one is an outline with material.
    let Some(big) = loops.iter().map(|l| signed_area(l)).max_by(|a, b| a.abs().total_cmp(&b.abs())) else { return Ok(Some(vec![])) };
    if big < 0.0 { for l in &mut loops { *l = reversed(l); } }
    let (solid, holes): (Vec<Loop>, Vec<Loop>) = loops.into_iter().partition(|l| signed_area(l) > 0.0);
    let solid = flat::gather(solid.into_iter().map(|l| vec![l]).collect())?;
    if holes.is_empty() { return Ok(Some(solid)); }
    let holes = flat::gather(holes.iter().map(|l| vec![reversed(l)]).collect())?;
    Ok(Some(flat::combine(&solid, &holes, BoolOp::Difference)?.0))
}

fn moved(l: &Loop, d: Vec2) -> Loop {
    l.iter().map(|s| match s {
        Seg2::Line { a, b } => Seg2::Line { a: *a + d, b: *b + d },
        Seg2::Arc { a, b, center, ccw } => Seg2::Arc { a: *a + d, b: *b + d, center: *center + d, ccw: *ccw },
        Seg2::Circle { center, r, ccw } => Seg2::Circle { center: *center + d, r: *r, ccw: *ccw },
        Seg2::Spline(p) => Seg2::Spline(p.iter().map(|p| *p + d).collect()),
        Seg2::Ellipse { center, a, b } => Seg2::Ellipse { center: *center + d, a: *a, b: *b },
        Seg2::Nurbs(c) => Seg2::Nurbs(c.map(|p| p + d)),
        Seg2::EllipseArc { a, b, center, u, v } => Seg2::EllipseArc { a: *a + d, b: *b + d, center: *center + d, u: *u, v: *v },
    }).collect()
}

/// The outlines of a text, each with its holes. Capital letters are `h` high, and the middle between
/// the foot of the last line and the head of the first one is at y=0.
pub fn outlines(text: &str, h: f64, font: Option<&[u8]>, align: Align, gap: f64) -> Result<Vec<(Loop, Vec<Loop>)>, Bad> {
    let broken = || ("the font cannot be read".to_string(), "use a TrueType font, a .ttf file with outlines".to_string());
    let f = Font::read(font.unwrap_or(OWN)).ok_or_else(broken)?;
    let off = 0.001 * h;
    let mut capital = vec![];
    f.glyph('H').and_then(|g| f.outlines(g, &mut 64, &mut capital)).ok_or_else(broken)?;
    let tall = capital.iter().flatten().map(|n| n.0.y).fold(0.0, f64::max);
    if tall < 1.0 { return Err(broken()); }
    let k = h / tall;
    let lines: Vec<&str> = text.lines().collect();
    let pitch = 1.6 * h;
    let mut known: std::collections::HashMap<usize, Vec<Loop>> = std::collections::HashMap::new();
    let mut out = vec![];
    for (i, line) in lines.iter().enumerate() {
        let y = (lines.len() as f64 - 1.0) * pitch / 2.0 - h / 2.0 - i as f64 * pitch;
        let (mut x, mut last, mut row) = (0.0, None, vec![]);
        for c in line.chars() {
            // These join or change their letters, which takes far more than putting them in a row.
            if matches!(c as u32, 0x590..=0x8ff | 0x900..=0xdff | 0xe31..=0xe4e | 0xeb1..=0xece | 0xf00..=0x109f | 0x1780..=0x18af | 0xfb1d..=0xfdff | 0xfe70..=0xfeff) { return bad(format!("text cannot write `{c}` yet"), "use Latin, Greek or Cyrillic letters, or scripts whose letters stand side by side"); }
            let c = if c == '\t' || c == '\u{a0}' { ' ' } else { c };
            let Some(g) = f.glyph(c) else { return bad(format!("the font has no `{c}`"), "leave it out, or give another font: text(\"...\",8,font=\"my.ttf\")") };
            if let Some(l) = last { x += k * f.pair(l, g) + gap; }
            if !known.contains_key(&g) { known.insert(g, drawn(&f, g, k, off)?.ok_or_else(broken)?); }
            row.extend(known[&g].iter().map(|l| moved(l, Vec2::new(x, y))));
            x += k * f.width(g).ok_or_else(broken)?;
            last = Some(g);
        }
        // Placed by what is seen, not by the room around the letters.
        let (lo, hi) = row.iter().flatten().map(flat::bounds).fold((f64::MAX, f64::MIN), |(l, h), b| (l.min(b.0.x), h.max(b.1.x)));
        if row.is_empty() { continue; }
        let d = Vec2::new(-match align { Align::Left => lo, Align::Center => (lo + hi) / 2.0, Align::Right => hi }, 0.0);
        out.extend(row.iter().map(|l| moved(l, d)));
    }
    if out.is_empty() { return bad("the text has nothing to see", "text(\"M8\",10)"); }
    Ok(flat::regions(out))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::seg_ends;

    fn area(t: &str, h: f64) -> f64 { outlines(t, h, None, Align::Center, 0.0).unwrap().iter().map(|(o, i)| signed_area(o) + i.iter().map(|l| signed_area(l)).sum::<f64>()).sum() }

    /// The area under the bows of the font itself, by formula.
    fn exact(c: char, h: f64) -> f64 {
        let f = Font::read(OWN).unwrap();
        let mut n = vec![];
        f.outlines(f.glyph(c).unwrap(), &mut 64, &mut n).unwrap();
        let k = h / 1493.0;
        -n.iter().map(|l| {
            let mut p: Vec<Node> = vec![];
            for i in 0..l.len() { let q = l[(i + l.len() - 1) % l.len()]; if !l[i].1 && !q.1 { p.push(((l[i].0 + q.0) * 0.5, true)); } p.push(l[i]); }
            let s = p.iter().position(|p| p.1).unwrap();
            p.rotate_left(s);
            (0..p.len()).filter(|i| p[*i].1).map(|i| { let (a, c, b) = (p[i].0, p[(i + 1) % p.len()], p[(i + 2) % p.len()].0); if c.1 { a.cross(c.0) / 2.0 } else { (a.cross(c.0) * 2.0 + c.0.cross(b) * 2.0 + a.cross(b)) / 6.0 } }).sum::<f64>()
        }).sum::<f64>() * k * k
    }

    #[test]
    fn letters_have_the_area_of_the_font() {
        for c in "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789&@%ßéΩЖ!?+-/".chars() {
            let (a, b) = (area(&c.to_string(), 10.0), exact(c, 10.0));
            assert!((a / b - 1.0).abs() < 2e-3, "{c}: {a}, not {b}");
        }
    }

    #[test]
    fn letters_close_and_stand_where_they_should() {
        let r = outlines("B8g\nLong", 10.0, None, Align::Left, 0.0).unwrap();
        assert_eq!(r.iter().map(|r| r.1.len()).collect::<Vec<_>>().len(), 7);
        assert_eq!(r.iter().map(|r| r.1.len()).sum::<usize>(), 2 + 2 + 1 + 1 + 1);
        for l in r.iter().flat_map(|(o, i)| std::iter::once(o).chain(i)) { for i in 0..l.len() { assert_eq!(seg_ends(&l[i]).unwrap().1, seg_ends(&l[(i + 1) % l.len()]).unwrap().0); } }
        let edge = |r: &[(Loop, Vec<Loop>)]| r.iter().flat_map(|r| &r.0).map(flat::bounds).fold((f64::MAX, f64::MIN, f64::MIN), |a, b| (a.0.min(b.0.x), a.1.max(b.1.x), a.2.max(b.1.y)));
        assert!(edge(&r).0.abs() < 1e-5);
        let h = edge(&outlines("H", 10.0, None, Align::Center, 0.0).unwrap());
        assert!((h.0 + h.1).abs() < 1e-9 && (h.2 - 5.0).abs() < 1e-5, "{h:?}");
        // A and V move closer, and a gap puts them apart.
        let wide = |t: &str, gap: f64| { let e = edge(&outlines(t, 10.0, None, Align::Center, gap).unwrap()); e.1 - e.0 };
        assert!(wide("AV", 0.0) < wide("AA", 0.0) - 0.5 && (wide("AV", 2.0) - wide("AV", 0.0) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn broken_fonts_are_errors() {
        assert!(outlines("A", 5.0, Some(b"OTTO"), Align::Center, 0.0).is_err());
        assert!(outlines("a\u{645}", 5.0, None, Align::Center, 0.0).is_err());
        assert!(outlines(" \n ", 5.0, None, Align::Center, 0.0).is_err());
        // Cut off or with wrong bytes at many places: an error or a strange letter, never a crash.
        for i in 0..400 {
            let mut f = OWN.to_vec();
            if i % 2 == 0 { f.truncate(i * i * 4); } else { let mut x = i * 7919; while x < f.len() { f[x] ^= (x % 251) as u8; x += 1 + 40 * i; } }
            let _ = outlines("Aé8", 5.0, Some(&f), Align::Center, 0.0);
        }
    }
}
