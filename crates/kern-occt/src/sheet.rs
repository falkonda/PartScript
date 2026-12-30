//! A drawing of bodies on a sheet: three views, hidden lines, sizes and diameters. Lines come from the
//! triangles of the bodies, so every body that has a picture has a drawing too.
use crate::body::Body;
use crate::fail::Res;
use crate::show::{Fine, Shown, Sits, show};
use kern_math::{Point2, Vec2, Vec3};
use kern_script::Step;
use kern_script::sheet::{From, Pen, Sheet, Words, fit, wide};
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};

/// From where a view is drawn: right and up on paper, and towards the eye.
#[derive(Clone, Copy)]
struct Eye { x: Vec3, y: Vec3, z: Vec3 }

impl Eye {
    fn new(y: Vec3, z: Vec3) -> Eye { Eye { x: y.cross(z), y, z } }
    fn at(&self, p: Vec3) -> Vec3 { Vec3::new(p.dot(self.x), p.dot(self.y), p.dot(self.z)) }
}

fn flat(p: Vec3) -> Point2 { Point2::new(p.x, p.y) }

/// Triangles as the eye sees them, sorted into the squares of a grid.
struct Cover { tri: Vec<[Vec3; 3]>, grid: Vec<Vec<u32>>, lo: Point2, step: f64, n: usize, eps: f64 }

impl Cover {
    fn new(all: &[Shown], eye: &Eye, size: f64) -> Cover {
        let tri: Vec<[Vec3; 3]> = all.iter().flat_map(|s| s.tri.iter().map(|t| t.map(|i| eye.at(s.at[i as usize])))).collect();
        let lo = tri.iter().flatten().map(|p| flat(*p)).reduce(Point2::min).unwrap_or_default();
        let hi = tri.iter().flatten().map(|p| flat(*p)).reduce(Point2::max).unwrap_or_default();
        let n = ((tri.len() as f64).sqrt() as usize).clamp(8, 400);
        let step = ((hi - lo).x.max((hi - lo).y) / n as f64).max(1e-9) * 1.0001;
        let mut c = Cover { tri, grid: vec![vec![]; n * n], lo, step, n, eps: 1e-7 * size };
        for (i, t) in c.tri.iter().enumerate() {
            let (a, b) = (c.cell(flat(t[0]).min(flat(t[1])).min(flat(t[2]))), c.cell(flat(t[0]).max(flat(t[1])).max(flat(t[2]))));
            for y in a.1..=b.1 { for x in a.0..=b.0 { c.grid[y * n + x].push(i as u32); } }
        }
        c
    }
    fn cell(&self, p: Point2) -> (usize, usize) { let f = |v: f64| ((v / self.step).max(0.0) as usize).min(self.n - 1); (f(p.x - self.lo.x), f(p.y - self.lo.y)) }
    /// Whether nothing stands between the eye and a point.
    fn sees(&self, p: Vec3) -> bool {
        let q = flat(p);
        let (x, y) = self.cell(q);
        !self.grid[y * self.n + x].iter().any(|i| {
            let [a, b, c] = self.tri[*i as usize];
            if a.z.max(b.z).max(c.z) <= p.z + self.eps { return false; }
            let (u, v, w) = (flat(b) - flat(a), flat(c) - flat(a), q - flat(a));
            let d = u.cross(v);
            // Seen from its edge it covers nothing.
            if d.abs() < 1e-14 { return false; }
            let (s, t) = (w.cross(v) / d, u.cross(w) / d);
            s >= 0.0 && t >= 0.0 && s + t <= 1.0 && a.z + s * (b.z - a.z) + t * (c.z - a.z) > p.z + self.eps
        })
    }
}

/// A line on a body, with the way out of the material at each of its points.
type Trail = Vec<(Vec3, Vec3)>;

/// Faces that wind around like a thread. Their hidden lines would only fill the drawing with dashes.
fn winding(s: &Shown) -> HashSet<usize> {
    s.edges.iter().filter(|e| {
        let d: Vec<Vec3> = e.pts.windows(2).filter_map(|w| (w[1] - w[0]).normalized()).collect();
        let turn: f64 = d.windows(2).map(|w| w[0].cross(w[1]).norm().atan2(w[0].dot(w[1]))).sum();
        turn > 5.0 && e.pts[0].dist(e.pts[e.pts.len() - 1]) > 1e-3
    }).flat_map(|e| e.faces).collect()
}

fn key(p: Vec3) -> [i64; 3] { [p.x, p.y, p.z].map(|v| ((v + 0.000_37) * 1e5).round() as i64) }

/// The edges where faces meet at an angle.
fn edges(s: &Shown, wound: &HashSet<usize>) -> Vec<(bool, Trail)> {
    let mut out: HashMap<(usize, [i64; 3]), Vec3> = HashMap::new();
    for ((p, n), f) in s.at.iter().zip(&s.out).zip(&s.face) { out.entry((*f as usize, key(*p))).or_insert(*n); }
    s.edges.iter().filter(|e| e.sharp && e.pts.len() > 1).map(|e| (e.faces.iter().any(|f| wound.contains(f)), e.pts.iter().map(|p| {
        let n = e.faces.map(|f| out.get(&(f, key(*p))).copied().unwrap_or(s.faces[f].out));
        (*p, (n[0] + n[1]).normalized().unwrap_or(n[0]))
    }).collect())).collect()
}

/// Where round faces turn away from the eye.
fn rims(s: &Shown, wound: &HashSet<usize>, eye: &Eye) -> Vec<(bool, Trail)> {
    let mut parts: HashMap<u32, Vec<[(Vec3, Vec3); 2]>> = HashMap::new();
    for t in &s.tri {
        let f = s.face[t[0] as usize];
        if matches!(s.faces[f as usize].sits, Sits::Plane { .. }) { continue; }
        let c = t.map(|i| (s.at[i as usize], s.out[i as usize], s.out[i as usize].dot(eye.z)));
        let up = c.map(|c| c.2 > 1e-9);
        if up[0] == up[1] && up[1] == up[2] { continue; }
        let mut ends = vec![];
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            if up[i] == up[j] { continue; }
            // The same way round from both sides, so that neighbours meet in one point.
            let (a, b) = if up[i] { (c[i], c[j]) } else { (c[j], c[i]) };
            let k = (a.2 / (a.2 - b.2)).clamp(0.0, 1.0);
            ends.push((a.0.lerp(b.0, k), a.1.lerp(b.1, k).normalized().unwrap_or(a.1)));
        }
        if let [a, b] = ends[..] && a.0.dist(b.0) > 1e-7 { parts.entry(f).or_default().push([a, b]); }
    }
    let mut faces: Vec<_> = parts.into_iter().collect();
    faces.sort_by_key(|f| f.0);
    faces.into_iter().flat_map(|(f, p)| strung(p).into_iter().map(move |t| (wound.contains(&(f as usize)), t))).collect()
}

/// Short pieces put together at their ends.
fn strung(parts: Vec<[(Vec3, Vec3); 2]>) -> Vec<Trail> {
    let mut at: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, p) in parts.iter().enumerate() { for e in p { at.entry(key(e.0)).or_default().push(i); } }
    let mut used = vec![false; parts.len()];
    let mut out = vec![];
    for i in 0..parts.len() {
        if used[i] { continue; }
        used[i] = true;
        let mut row = std::collections::VecDeque::from(parts[i]);
        for back in [false, true] {
            loop {
                let end = key(if back { row[0].0 } else { row[row.len() - 1].0 });
                let Some(j) = at.get(&end).into_iter().flatten().copied().find(|j| !used[*j]) else { break };
                used[j] = true;
                let next = if key(parts[j][0].0) == end { parts[j][1] } else { parts[j][0] };
                if back { row.push_front(next); } else { row.push_back(next); }
            }
        }
        out.push(row.into());
    }
    out
}

/// The faces of a body that wind around, and its edges.
type Ready = (HashSet<usize>, Vec<(bool, Trail)>);

/// The lines of a view in the size of the bodies: seen ones and hidden ones.
fn lines(all: &[Shown], ready: &[Ready], eye: &Eye, size: f64, scale: f64, hidden: bool) -> (Vec<Vec<Step>>, Vec<Vec<Step>>) {
    let cover = Cover::new(all, eye, size);
    let away = 6e-4 * size;
    let sees = |p: (Vec3, Vec3)| cover.sees(eye.at(p.0 + p.1 * away));
    let step = size / 250.0;
    let trails: Vec<(bool, Trail)> = ready.iter().flat_map(|r| r.1.iter().cloned()).chain(all.iter().zip(ready).flat_map(|(s, r)| rims(s, &r.0, eye))).collect();
    let runs: Vec<(bool, Vec<Point2>)> = trails.par_iter().flat_map_iter(|(wound, t)| {
        let mut out: Vec<(bool, Vec<Point2>)> = vec![];
        let put = |out: &mut Vec<(bool, Vec<Point2>)>, seen: bool, a: Vec3, b: Vec3| {
            let (a, b) = (flat(eye.at(a)), flat(eye.at(b)));
            match out.last_mut() { Some(l) if l.0 == seen && l.1.last() == Some(&a) => l.1.push(b), _ => out.push((seen, vec![a, b])) }
        };
        for w in t.windows(2) {
            let at = |k: f64| (w[0].0.lerp(w[1].0, k), w[0].1.lerp(w[1].1, k));
            let n = (w[0].0.dist(w[1].0) / step).ceil().max(1.0) as usize;
            // Asked in the middle of each piece: at its ends other faces begin.
            let seen: Vec<bool> = (0..n).map(|i| sees(at((i as f64 + 0.5) / n as f64))).collect();
            let mut from = 0.0;
            for i in 0..n {
                let to = if i + 1 == n { 1.0 } else if seen[i] == seen[i + 1] { continue } else {
                    let (mut a, mut b) = ((i as f64 + 0.5) / n as f64, (i as f64 + 1.5) / n as f64);
                    for _ in 0..16 { let m = f64::midpoint(a, b); if sees(at(m)) == seen[i] { a = m } else { b = m } }
                    f64::midpoint(a, b)
                };
                put(&mut out, seen[i], at(from).0, at(to).0);
                from = to;
            }
        }
        out.retain(|r| r.0 || !wound);
        out
    }).collect();
    // A circle seen from its edge runs there and back: cut where it turns, or its dashes fill each other's gaps.
    let mut runs: Vec<(bool, Vec<Point2>)> = runs.into_iter().flat_map(|(seen, mut p)| {
        p.dedup_by(|a, b| a.dist(*b) < 1e-9 * size);
        let back = |i: usize| { let (u, v) = (p[i] - p[i - 1], p[i + 1] - p[i]); u.cross(v).atan2(u.dot(v)).abs() > 3.0 };
        let mut cuts = vec![0];
        cuts.extend((1..p.len().saturating_sub(1)).filter(|i| back(*i)));
        cuts.push(p.len() - 1);
        cuts.windows(2).map(|c| (seen, p[c[0]..=c[1]].to_vec())).collect::<Vec<_>>()
    }).collect();
    // What lies on a line that is there already is left out, seen ones and long ones first.
    let long = |p: &[Point2]| p.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>();
    runs.retain(|r| (hidden || r.0) && long(&r.1) * scale > 0.05);
    runs.sort_by(|a, b| b.0.cmp(&a.0).then(long(&b.1).total_cmp(&long(&a.1))));
    let cell = 0.06 / scale;
    let mut taken: HashSet<(i64, i64)> = HashSet::new();
    let mut out = (vec![], vec![]);
    for (seen, p) in runs {
        let near = |q: Point2| ((q.x / cell).floor() as i64, (q.y / cell).floor() as i64);
        let mut fine: Vec<Point2> = vec![p[0]];
        for w in p.windows(2) { let n = (w[0].dist(w[1]) / cell * 2.0).ceil().clamp(1.0, 50_000.0) as usize; fine.extend((1..=n).map(|i| if i == n { w[1] } else { w[0].lerp(w[1], i as f64 / n as f64) })); }
        let free: Vec<bool> = fine.iter().map(|q| { let (x, y) = near(*q); !(x - 1..=x + 1).any(|x| (y - 1..=y + 1).any(|y| taken.contains(&(x, y)))) }).collect();
        // Crossing another line is no reason to stop.
        let gap = 32;
        let mut keep = vec![true; fine.len()];
        let mut i = 0;
        while i < fine.len() { let mut j = i; while j < fine.len() && free[j] == free[i] { j += 1; } if !free[i] && (j - i > gap || i == 0 && j == fine.len()) { keep[i..j].fill(false); } i = j; }
        // Up to the line that goes on from there.
        let kept = keep.clone();
        for (i, k) in keep.iter_mut().enumerate() { *k = *k || kept[i.saturating_sub(5)..(i + 6).min(kept.len())].contains(&true); }
        taken.extend(fine.iter().map(|q| near(*q)));
        if keep.iter().all(|k| *k) { let s = fit(&p, 0.02 / scale); if seen { out.0.push(s) } else { out.1.push(s) } continue; }
        let mut i = 0;
        while i < fine.len() {
            let mut j = i;
            while j < fine.len() && keep[j] == keep[i] { j += 1; }
            if keep[i] && j - i > 3 { let s = fit(&fine[i..j], 0.02 / scale); if seen { out.0.push(s) } else { out.1.push(s) } }
            i = j;
        }
    }
    out
}

/// Whole round faces that a view sees from their end: middle and radius, and whether it is a hole.
fn rounds(all: &[Shown], eye: &Eye) -> Vec<(Point2, f64, bool)> {
    let mut found: HashMap<([i64; 3], bool), (Point2, f64, HashSet<u16>)> = HashMap::new();
    for s in all {
        for (i, f) in s.faces.iter().enumerate() {
            let Sits::Cylinder { o, axis, r } = f.sits else { continue };
            if axis.cross(eye.z).norm() > 1e-6 { continue; }
            let c = flat(eye.at(o));
            let e = found.entry((key(Vec3::new(c.x, c.y, r)), f.hollow)).or_insert_with(|| (c, r, HashSet::new()));
            // Which parts of the round it covers, in steps of 2 degrees.
            for t in s.tri.iter().filter(|t| s.face[t[0] as usize] as usize == i) {
                let a = t.map(|i| { let v = flat(eye.at(s.at[i as usize])) - c; v.y.atan2(v.x) });
                for k in 1..3 { let d = (a[k] - a[0] + 3.0 * std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI; for j in 0..=16 { e.2.insert((((a[0] + d * f64::from(j) / 16.0).to_degrees().rem_euclid(360.0) / 2.0) as u16).min(179)); } }
            }
        }
    }
    let mut v: Vec<_> = found.into_iter().filter(|f| f.1.2.len() == 180).map(|((_, hollow), (c, r, _))| (c, r, hollow)).collect();
    v.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.x.total_cmp(&b.0.x)).then(a.0.y.total_cmp(&b.0.y)));
    v
}

fn number(x: f64) -> String { let s = format!("{x:.2}"); s.trim_end_matches('0').trim_end_matches('.').into() }

const SCALES: [f64; 18] = [50.0, 20.0, 10.0, 5.0, 2.0, 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.002, 0.001, 0.0005, 0.0002, 0.0001];
/// Height of the figures.
const H: f64 = 3.5;
/// Room for sizes beside a view, for diameters right of it, and between the rows.
const SIDE: f64 = 14.0;
const LABELS: f64 = 34.0;
const ROW: f64 = 24.0;

/// Draws on paper what belongs to one place of the sheet.
struct Board { sheet: Sheet }

impl Board {
    fn line(&mut self, pen: Pen, a: Point2, b: Point2) { self.sheet.lines.push((pen, vec![Step { a, b, bulge: 0.0 }])); }
    fn words(&mut self, at: Point2, h: f64, text: String, from: From, turned: bool) { self.sheet.words.push(Words { at, h, text, from, turned }); }
    /// The head of an arrow that ends at `p` and comes along `d`.
    fn head(&mut self, p: Point2, d: Vec2) { let (d, n) = (d * 3.0, Vec2::new(-d.y, d.x) * 0.5); self.sheet.heads.push([p, p - d + n, p - d - n]); }

    /// A size between two points, `off` to the left of the way from the first to the second.
    fn size(&mut self, a: Point2, b: Point2, off: f64, text: String) {
        let Some(d) = (b - a).normalized() else { return };
        let n = Vec2::new(-d.y, d.x);
        let (p, q) = (a + n * off, b + n * off);
        for (from, to) in [(a, p), (b, q)] { self.line(Pen::Size, from + n * 1.0, to + n * 1.5); }
        let upright = d.y.abs() > 0.5;
        // Arrows from outside where there is no room between.
        if a.dist(b) > 9.0 { self.line(Pen::Size, p, q); self.head(p, -d); self.head(q, d); } else { self.line(Pen::Size, p - d * 6.0, q + d * 6.0); self.head(p, d); self.head(q, -d); }
        let m = (p + q) * 0.5;
        if a.dist(b) > wide(&text, H) + 1.0 { self.words(if upright { m - Vec2::new(1.0, 0.0) } else { m + Vec2::new(0.0, 1.0) }, H, text, From::Middle, upright); } else if upright { let long = wide(&text, H) / 2.0; self.words(m + Vec2::new(H / 2.0, a.dist(b) / 2.0 + 7.0 + long), H, text, From::Middle, true); } else { self.words(q + d * 7.0 * d.x.signum() + Vec2::new(0.0, -H / 2.0), H, text, From::Left, false); }
    }
}

pub fn sheet(parts: &[(&str, &[Body])]) -> Res<Sheet> {
    let bodies: Vec<&Body> = parts.iter().flat_map(|p| p.1).collect();
    let mut b = bodies[0].bounds()?;
    for o in &bodies { b = b.union(o.bounds()?); }
    let size = b.size().norm();
    let all: Vec<Shown> = bodies.par_iter().map(|b| show(b, Fine { chord: 1e-4 * size, turn: 0.07, small: 0.0 })).collect::<Res<_>>()?;
    let ready: Vec<Ready> = all.par_iter().map(|s| { let w = winding(s); let e = edges(s, &w); (w, e) }).collect();
    let d = b.size();
    let eyes = [Eye::new(Vec3::Z, -Vec3::Y), Eye::new(Vec3::Y, Vec3::Z), Eye::new(Vec3::Z, -Vec3::X)];
    let slant = { let z = Vec3::new(1.0, -1.0, 0.9).normalized().unwrap_or(Vec3::Z); Eye::new((Vec3::Z - z * z.z).normalized().unwrap_or(Vec3::Z), z) };
    let extent = |e: &Eye| {
        let c: Vec<Point2> = all.iter().flat_map(|s| &s.at).map(|p| flat(e.at(*p))).collect();
        (c.iter().copied().reduce(Point2::min).unwrap_or_default(), c.iter().copied().reduce(Point2::max).unwrap_or_default())
    };
    // The front, below it the view from above, right of it the one from the left: first angle.
    let wants = |s: f64| (SIDE + d.x * s + LABELS + SIDE + (d.y * s).max(40.0) + LABELS, d.z * s + ROW + (d.y * s).max(40.0) + 6.0);
    let room = |w: f64, h: f64| (w - 20.0, h - 20.0 - 12.0);
    let fits = |(w, h): (f64, f64)| SCALES.into_iter().find(|s| { let (a, b) = wants(*s); let (c, d) = room(w, h); a <= c && b <= d });
    let (a4, a3) = (Point2::new(297.0, 210.0), Point2::new(420.0, 297.0));
    let (small, large) = (fits((a4.x, a4.y)), fits((a3.x, a3.y)));
    let (paper, k) = match (small, large) { (Some(s), l) if s >= 1.0 || l <= Some(s) => (a4, s), (_, Some(l)) => (a3, l), (Some(s), None) => (a4, s), (None, None) => (a3, SCALES[SCALES.len() - 1]) };
    let name = parts.iter().map(|p| p.0).collect::<Vec<_>>().join(", ");
    let mut o = Board { sheet: Sheet { size: paper, scale: k, title: name.clone(), ..Sheet::default() } };

    // Frame and title.
    let (lo, hi) = (Point2::new(10.0, 10.0), paper - Point2::new(10.0, 10.0));
    for (a, b) in [((lo.x, lo.y), (hi.x, lo.y)), ((hi.x, lo.y), (hi.x, hi.y)), ((hi.x, hi.y), (lo.x, hi.y)), ((lo.x, hi.y), (lo.x, lo.y)), ((lo.x, lo.y + 12.0), (hi.x, lo.y + 12.0))] { o.line(Pen::Frame, Point2::new(a.0, a.1), Point2::new(b.0, b.1)); }
    let ratio = if k >= 1.0 { format!("{}:1", number(k)) } else { format!("1:{}", number(1.0 / k)) };
    let facts = format!("Scale {ratio}    mm    first angle    {}", if paper.x < 300.0 { "A4" } else { "A3" });
    let left = hi.x - 6.0 - wide(&facts, 3.0) - lo.x - 10.0;
    let mut name = name;
    while wide(&name, 5.0) > left && name.pop().is_some() {}
    o.words(lo + Point2::new(4.0, 3.5), 5.0, name, From::Left, false);
    o.words(Point2::new(hi.x - 4.0, lo.y + 4.5), 3.0, facts, From::Right, false);

    let (w, h) = wants(k);
    let (rw, rh) = room(paper.x, paper.y);
    let corner = Point2::new(lo.x + (rw - w).max(0.0) / 2.0 + SIDE, hi.y - (rh - h).max(0.0) / 2.0 - 4.0);
    let second = corner.x + d.x * k + LABELS + SIDE;
    // The upper left corner of each view.
    let places = [corner, Point2::new(corner.x, corner.y - d.z * k - ROW), Point2::new(second, corner.y)];
    let drawn: Vec<_> = eyes.par_iter().map(|e| lines(&all, &ready, e, size, k, true)).collect();
    let mut told: Vec<(i64, bool)> = vec![];
    for ((eye, place), (seen, hidden)) in eyes.iter().zip(places).zip(drawn) {
        let (a, b) = extent(eye);
        let to = |p: Point2| Point2::new(place.x + (p.x - a.x) * k, place.y + (p.y - b.y) * k);
        for (pen, l) in seen.into_iter().map(|l| (Pen::Edge, l)).chain(hidden.into_iter().map(|l| (Pen::Hidden, l))) { o.sheet.lines.push((pen, l.into_iter().map(|s| Step { a: to(s.a), b: to(s.b), bulge: s.bulge }).collect())); }
        let r = rounds(&all, eye);
        for (c, r, _) in &r { let e = r * k + 2.0; let c = to(*c); if r * k > 0.6 { o.line(Pen::Middle, c - Vec2::new(e, 0.0), c + Vec2::new(e, 0.0)); o.line(Pen::Middle, c - Vec2::new(0.0, e), c + Vec2::new(0.0, e)); } }
        // One arrow for all of the same diameter, at the one furthest right.
        let mut labels: Vec<(Point2, f64, String)> = vec![];
        for one in r.chunk_by(|a, b| (a.1 - b.1).abs() < 1e-4) {
            for hollow in [true, false] {
                let same: Vec<_> = one.iter().filter(|o| o.2 == hollow).collect();
                let Some(c) = same.iter().max_by(|a, b| a.0.x.total_cmp(&b.0.x).then(a.0.y.total_cmp(&b.0.y))) else { continue };
                let what = ((c.1 * 1e4).round() as i64, hollow);
                if told.contains(&what) { continue; }
                told.push(what);
                let text = format!("{}Ø{}", if same.len() > 1 { format!("{}× ", same.len()) } else { String::new() }, number(2.0 * c.1));
                // A screw in its nut has the same size twice.
                if labels.iter().any(|l| l.2 == text && l.0.dist(to(c.0)) < 0.1) { continue; }
                labels.push((to(c.0), c.1 * k, text));
            }
        }
        labels.sort_by(|a, b| (b.0.y + b.1 * 0.7).total_cmp(&(a.0.y + a.1 * 0.7)));
        let x = to(b).x + 9.0;
        let mut y = to(b).y + 4.0;
        // Not more than there is room for.
        let most = 1 + (((b.y - a.y) * k + 12.0) / 6.0) as usize;
        for (c, r, text) in labels.into_iter().take(most) {
            y = (c.y + r * 0.7).min(y);
            let end = Point2::new(x, y);
            let Some(dir) = (end - c).normalized() else { continue };
            let rim = c + dir * r;
            o.line(Pen::Size, rim, end);
            o.line(Pen::Size, end, end + Vec2::new(wide(&text, H) + 1.0, 0.0));
            o.head(rim, -dir);
            o.words(end + Vec2::new(0.5, 0.8), H, text, From::Left, false);
            y -= 6.0;
        }
    }
    let at = |i: usize, w: f64, h: f64| (places[i] + Point2::new(0.0, -h * k), places[i] + Point2::new(w * k, -h * k), places[i]);
    let (a, b, c) = at(0, d.x, d.z);
    o.size(a, b, -10.0, number(d.x));
    o.size(a, c, 8.0, number(d.z));
    let (a, _, c) = at(1, d.x, d.y);
    o.size(a, c, 8.0, number(d.y));

    // A view from a corner in the room that is left, as large as it fits, but not larger than the others.
    let (a, b) = extent(&slant);
    let (from, to) = (Point2::new(second - SIDE, lo.y + 12.0 + 6.0), Point2::new(hi.x - 6.0, places[1].y));
    let s = ((to.x - from.x) / (b.x - a.x)).min((to.y - from.y) / (b.y - a.y)).min(k);
    if s > 0.0 && s.is_finite() {
        let (seen, _) = lines(&all, &ready, &slant, size, s, false);
        let m = (from + to) * 0.5 - (a + b) * 0.5 * s;
        for l in seen { o.sheet.lines.push((Pen::Edge, l.into_iter().map(|t| Step { a: m + t.a * s, b: m + t.b * s, bulge: t.bulge }).collect())); }
    }
    Ok(o.sheet)
}
