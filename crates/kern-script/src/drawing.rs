//! Flat drawings, DXF and SVG: 2D shapes out, and outlines in. Both know only lines and arcs here;
//! what is freer is followed by arcs.
use crate::flat::{self, Flat, Loop, NEAR};
use crate::kernel::Seg2;
use crate::shape::{Bad, bad, reversed, signed_area};
use crate::{dxf, svg};
use kern_math::{Point2, Vec2};
use std::collections::HashMap;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind { Dxf, Svg }

pub fn kind(file: &str) -> Option<Kind> {
    match file.rsplit_once('.')?.1.to_ascii_lowercase().as_str() { "dxf" => Some(Kind::Dxf), "svg" => Some(Kind::Svg), _ => None }
}

/// How far arcs may be from the curve that they stand for, in mm.
const OFF: f64 = 1e-3;
/// Ends this close belong together, in mm.
const GAP: f64 = 0.01;

/// A line or an arc to `b`. The bulge is the tangent of a quarter of its angle, positive to the left,
/// as in DXF.
#[derive(Clone, Copy, Debug)]
pub struct Step { pub a: Point2, pub b: Point2, pub bulge: f64 }

/// What a file holds, before it is known what goes together.
#[derive(Default)]
pub struct Found {
    pub loops: Vec<Loop>,
    pub open: Vec<Vec<Step>>,
    /// Kinds of things that were left out, and how many.
    pub skipped: HashMap<String, usize>,
    /// The layers or groups that exist.
    pub layers: Vec<String>,
}

impl Found {
    pub fn skip(&mut self, what: &str) { *self.skipped.entry(what.into()).or_default() += 1; }
    /// A closed row of steps, or an open one.
    pub fn row(&mut self, steps: Vec<Step>, close: bool) {
        let steps: Vec<Step> = steps.into_iter().filter(|s| s.a.dist(s.b) > NEAR).collect();
        let (Some(a), Some(b)) = (steps.first(), steps.last()) else { return };
        let (from, to) = (a.a, b.b);
        if close || from.dist(to) < GAP { self.loops.extend(closed(steps)); } else { self.open.push(steps); }
    }
    pub fn circle(&mut self, center: Point2, r: f64) { if r > NEAR { self.loops.push(vec![Seg2::Circle { center, r, ccw: true }]); } }
}

/// The bulge of the arc from `a` through `m` to `b`, or 0 for a straight line.
pub fn through(a: Point2, m: Point2, b: Point2) -> f64 {
    let (u, v) = (m - a, b - m);
    let turn = u.cross(v).atan2(u.dot(v));
    let t = (turn / 2.0).tan();
    if a.dist(b) * t.abs() / 2.0 < 1e-7 { 0.0 } else { t }
}

fn side(s: &Step) -> Seg2 {
    if s.bulge == 0.0 { return Seg2::Line { a: s.a, b: s.b }; }
    let v = s.b - s.a;
    let off = (1.0 / s.bulge - s.bulge) / 4.0;
    Seg2::Arc { a: s.a, b: s.b, center: (s.a + s.b) * 0.5 + Vec2::new(-v.y, v.x) * off, ccw: s.bulge > 0.0 }
}

/// How far `p` is from the line or arc.
pub fn beside(s: &Step, p: Point2) -> f64 {
    match side(s) { Seg2::Arc { a, center, .. } => (p.dist(center) - a.dist(center)).abs(), _ => { let v = s.b - s.a; (p - s.a).cross(v).abs() / v.norm().max(NEAR) } }
}

/// Follows a curve from the share `t0` to `t1` with arcs.
pub fn follow(f: &dyn Fn(f64) -> Point2, t0: f64, t1: f64, deep: u32, out: &mut Vec<Step>) {
    let at = |t: f64| f(t0 + (t1 - t0) * t);
    let (a, b) = (at(0.0), at(1.0));
    let s = Step { a, b, bulge: through(a, at(0.5), b) };
    if deep == 0 || a.dist(b) > NEAR && s.bulge.abs() < 1.0 && [0.13, 0.25, 0.37, 0.5, 0.63, 0.75, 0.87].iter().all(|t| beside(&s, at(*t)) < OFF) { out.push(s); return; }
    let m = f64::midpoint(t0, t1);
    follow(f, t0, m, deep - 1, out);
    follow(f, m, t1, deep - 1, out);
}

/// A loop whose steps start where the one before ends.
fn closed(mut steps: Vec<Step>) -> Option<Loop> {
    let n = steps.len();
    let (first, last) = (steps[0].a, steps[n - 1].b);
    if first.dist(last) > GAP { steps.push(Step { a: last, b: first, bulge: 0.0 }); } else if n > 1 { steps[n - 1].b = first; } else { return None; }
    for i in 1..steps.len() { steps[i].a = steps[i - 1].b; }
    steps.retain(|s| s.a != s.b);
    let l: Loop = steps.iter().map(side).collect();
    (l.len() > 1 && signed_area(&l).abs() > 1e-9).then_some(l)
}

/// Puts open pieces together at their ends. What stays open is given back.
fn chained(open: Vec<Vec<Step>>) -> (Vec<Loop>, Vec<Vec<Step>>) {
    let back = |s: &[Step]| s.iter().rev().map(|s| Step { a: s.b, b: s.a, bulge: -s.bulge }).collect::<Vec<_>>();
    let cell = |p: Point2| ((p.x / GAP).floor() as i64, (p.y / GAP).floor() as i64);
    let mut at: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let mut rows: Vec<Option<Vec<Step>>> = vec![];
    for s in open {
        let (a, b) = (s[0].a, s[s.len() - 1].b);
        // The same line drawn twice.
        let twin = |i: &usize| rows[*i].as_ref().is_some_and(|r| r.len() == s.len() && [r.clone(), back(r)].iter().any(|r| r.iter().zip(&s).all(|(x, y)| x.a.dist(y.a) < NEAR && x.b.dist(y.b) < NEAR && (x.bulge - y.bulge).abs() < 1e-6)));
        if at.get(&cell(a)).into_iter().chain(at.get(&cell(b))).flatten().any(twin) { continue; }
        for p in [a, b] { at.entry(cell(p)).or_default().push(rows.len()); }
        rows.push(Some(s));
    }
    let (mut loops, mut rest) = (vec![], vec![]);
    for i in 0..rows.len() {
        let Some(mut row) = rows[i].take() else { continue };
        // On from the end, then from the start.
        for _ in 0..2 {
            loop {
                let end = row[row.len() - 1].b;
                if row.len() > 1 && end.dist(row[0].a) < GAP { break; }
                let (x, y) = cell(end);
                let near = (x - 1..=x + 1).flat_map(|x| (y - 1..=y + 1).map(move |y| (x, y))).filter_map(|c| at.get(&c)).flatten();
                let next = near.filter_map(|j| { let r = rows[*j].as_ref()?; let d = end.dist(r[0].a).min(end.dist(r[r.len() - 1].b)); (d < GAP).then_some((*j, d)) }).min_by(|a, b| a.1.total_cmp(&b.1));
                let Some(next) = next.and_then(|n| rows[n.0].take()) else { break };
                row.extend(if end.dist(next[0].a) < GAP { next } else { back(&next) });
            }
            if row[row.len() - 1].b.dist(row[0].a) < GAP { break; }
            row = back(&row);
        }
        if row.len() > 1 && row[row.len() - 1].b.dist(row[0].a) < GAP { loops.extend(closed(row)); } else { rest.push(row); }
    }
    (loops, rest)
}

/// What a drawing gives: outlines with their holes, and what to say about the rest.
pub struct Drawing { pub shapes: Vec<(Loop, Vec<Loop>)>, pub notes: Vec<String> }

pub fn read(kind: Kind, bytes: &[u8], layer: Option<&str>) -> Result<Drawing, Bad> {
    let mut f = match kind { Kind::Dxf => dxf::read(bytes, layer)?, Kind::Svg => svg::read(bytes, layer)? };
    let (more, rest) = chained(std::mem::take(&mut f.open));
    f.loops.extend(more);
    let mut notes = vec![];
    if !rest.is_empty() {
        let p = rest[0][0].a;
        notes.push(format!("{} open {} left out, the first starts at {}", rest.len(), if rest.len() == 1 { "line was" } else { "lines were" }, crate::shape::show(p)));
    }
    if !f.skipped.is_empty() {
        let mut v: Vec<_> = f.skipped.iter().map(|(k, n)| format!("{n} {k}")).collect();
        v.sort();
        notes.push(format!("left out: {}", v.join(", ")));
    }
    if f.loops.is_empty() {
        if let Some(l) = layer && !f.layers.iter().any(|x| x == l) {
            f.layers.sort();
            f.layers.dedup();
            return bad(format!("there is no layer \"{l}\""), format!("it has {}", f.layers.iter().take(12).map(|l| format!("\"{l}\"")).collect::<Vec<_>>().join(", ")));
        }
        return bad(format!("the drawing has no closed outline{}", notes.iter().map(|n| format!("; {n}")).collect::<String>()), "close the outlines in the program that made it");
    }
    if f.loops.iter().flatten().any(|s| { let b = flat::bounds(s); ![b.0.x, b.0.y, b.1.x, b.1.y].iter().all(|v| v.abs() < 1e7) }) { return bad("the drawing is larger than 10 km", "check its units"); }
    Ok(Drawing { shapes: nested(f.loops), notes })
}

/// Outlines with their holes. If a piece stays open, its ends; `None` if there is nothing at all.
#[allow(clippy::type_complexity)]
pub fn closed_only(mut f: Found) -> Result<Vec<(Loop, Vec<Loop>)>, Option<(Point2, Point2)>> {
    let (more, rest) = chained(std::mem::take(&mut f.open));
    if let Some(r) = rest.first() { return Err(Some((r[0].a, r[r.len() - 1].b))); }
    f.loops.extend(more);
    if f.loops.is_empty() { Err(None) } else { Ok(nested(f.loops)) }
}

/// An outline in another one is a hole, and one in a hole is an outline again.
fn nested(loops: Vec<Loop>) -> Vec<(Loop, Vec<Loop>)> {
    let loops: Vec<Loop> = loops.into_iter().map(|l| if signed_area(&l) < 0.0 { reversed(&l) } else { l }).collect();
    let boxes: Vec<flat::Box2> = loops.iter().map(|l| l.iter().map(flat::bounds).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1))).unwrap_or_default()).collect();
    let flats: Vec<Flat<'_>> = loops.iter().map(|l| Flat::new(std::slice::from_ref(l))).collect();
    let deep = |i: usize| {
        let (p, b) = (flat::point(&loops[i][0], 0.5), &boxes[i]);
        (0..loops.len()).filter(|j| { let o = &boxes[*j]; *j != i && o.0.x <= b.0.x && o.0.y <= b.0.y && o.1.x >= b.1.x && o.1.y >= b.1.y && flats[*j].holds(p) }).count()
    };
    let holes: Vec<bool> = (0..loops.len()).map(|i| deep(i) % 2 == 1).collect();
    drop(flats);
    flat::regions(loops.into_iter().zip(holes).map(|(l, h)| if h { reversed(&l) } else { l }).collect())
}

/// Shapes under a name each: every shape is its outlines.
pub type Named = (String, Vec<Vec<Loop>>);

pub fn write(kind: Kind, parts: &[Named]) -> Vec<u8> { match kind { Kind::Dxf => dxf::write(parts), Kind::Svg => svg::write(parts) }.into_bytes() }

/// The sides of a loop as steps, free ones followed by arcs. A circle gives two.
pub fn steps(l: &Loop) -> Vec<Step> {
    let mut out = vec![];
    for s in l {
        match (s, flat::round(s)) {
            (_, Some((.., turn))) => {
                let n = if turn.abs() > 0.9 * PI { 2 } else { 1 };
                for i in 0..n { out.push(Step { a: flat::point(s, f64::from(i) / f64::from(n)), b: flat::point(s, f64::from(i + 1) / f64::from(n)), bulge: (turn / 4.0 / f64::from(n)).tan() }); }
                // To the last digit, so that the outline closes.
                if let Some((a, b)) = crate::shape::seg_ends(s) { let k = out.len(); out[k - n as usize].a = a; out[k - 1].b = b; }
            }
            (Seg2::Line { a, b }, _) => out.push(Step { a: *a, b: *b, bulge: 0.0 }),
            _ => { let p = flat::rough(s); out.extend(p.windows(3).step_by(2).map(|p| Step { a: p[0], b: p[2], bulge: through(p[0], p[1], p[2]) })); if p.len() == 2 { out.push(Step { a: p[0], b: p[1], bulge: 0.0 }); } }
        }
    }
    let n = out.len();
    if n > 1 { out[n - 1].b = out[0].a; }
    out
}

/// A number for a file: as short as it can be at a millionth of a millimetre.
pub fn plain(x: f64) -> String {
    let s = format!("{x:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape;

    fn area(s: &[(Loop, Vec<Loop>)]) -> f64 { s.iter().map(|(o, h)| signed_area(o) + h.iter().map(|l| signed_area(l)).sum::<f64>()).sum() }

    /// What is written comes back, in both formats, at the same place.
    #[test]
    fn drawings_come_back() {
        let plate = {
            let mut p = shape::rect(40.0, 30.0, 5.0).unwrap();
            p.holes = vec![reversed(&shape::circle(4.0).unwrap().outer), reversed(&shape::slot(3.0, 20.0).unwrap().outer.iter().map(|s| match s { Seg2::Line { a, b } => Seg2::Line { a: *a + Vec2::new(12.0, 0.0), b: *b + Vec2::new(12.0, 0.0) }, Seg2::Arc { a, b, center, ccw } => Seg2::Arc { a: *a + Vec2::new(12.0, 0.0), b: *b + Vec2::new(12.0, 0.0), center: *center + Vec2::new(12.0, 0.0), ccw: *ccw }, s => s.clone() }).collect::<Vec<_>>())];
            p
        };
        let gear = crate::stock::gear(2.0, 20, 20.0, false, 0.1, 0.0).unwrap();
        let oval = shape::ellipse(30.0, 10.0).unwrap();
        for (p, off) in [(&plate, 1e-7), (&gear, 1e-6), (&oval, 1e-6)] {
            let loops: Vec<Loop> = std::iter::once(&p.outer).chain(&p.holes).cloned().collect();
            let want: f64 = loops.iter().map(|l| signed_area(&closed(steps(l)).unwrap())).sum();
            for k in [Kind::Dxf, Kind::Svg] {
                let r = read(k, &write(k, &[("cut".into(), vec![loops.clone()])]), Some("cut")).unwrap();
                assert!(r.notes.is_empty() && r.shapes.len() == 1 && r.shapes[0].1.len() == p.holes.len(), "{k:?} {:?}", r.notes);
                assert!((area(&r.shapes) / want - 1.0).abs() < off, "{k:?}: {} {want}", area(&r.shapes));
                let b = |l: &Loop| l.iter().map(flat::bounds).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1))).unwrap();
                assert!(b(&loops[0]).0.dist(b(&r.shapes[0].0).0) < 1e-3 && b(&loops[0]).1.dist(b(&r.shapes[0].0).1) < 1e-3);
            }
        }
    }

    #[test]
    fn loose_lines_find_together() {
        let p = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]].map(|p| Point2::new(p[0], p[1]));
        let l = |i: usize, j: usize| vec![Step { a: p[i], b: p[j] + Vec2::new(0.002, 0.0), bulge: 0.0 }];
        // Any order and direction, one of them twice, and a line that belongs to nothing.
        let (loops, rest) = chained(vec![l(2, 1), l(0, 1), l(3, 0), l(3, 0), l(3, 2), vec![Step { a: p[2] * 3.0, b: p[2] * 4.0, bulge: 0.0 }]]);
        assert_eq!((loops.len(), rest.len()), (1, 1));
        assert!((signed_area(&loops[0]).abs() - 100.0).abs() < 0.1);
    }
}
