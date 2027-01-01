//! One click that makes a mesh fit to be printed, cut and joined.
//!
//! First what touches the triangles only a little: corners that nearly meet, doubled and turned triangles, small gaps, holes. Then, only if triangles
//! run through each other, everything is cut where they meet, and what has material on both sides goes. In the end the result is looked at like any
//! other mesh: what is still wrong is told, never hidden.
use crate::check::{DIRT, Report, check, edges};
use crate::near::{Tree, from};
use crate::{Mesh, No, Res, Stop, cut, go};
use kern_math::{Aabb3, Vec3};
use rayon::prelude::*;
use std::collections::HashMap;

/// What to do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ways {
    /// Close holes that are no wider than this. None closes all of them, 0 leaves them open.
    pub holes: Option<f64>,
    /// Leave out bits that are smaller than a hundredth of the whole.
    pub loose: bool,
}
impl Default for Ways { fn default() -> Self { Self { holes: None, loose: true } } }

/// What was done.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mended {
    pub mesh: Mesh,
    /// What was wrong before.
    pub before: Report,
    /// What still is.
    pub after: Report,
    pub holes: usize,
    pub loose: usize,
    /// Skins without an inside that are left out, because there is something with an inside beside them.
    pub thin: usize,
    /// How far the new skin lies from the old one at most, but for the places that were holes.
    pub off: f64,
}

/// More pairs of triangles that run through each other than this are left as they are: cutting them apart would take many minutes and more memory
/// than a computer has. A bad scan has a hundred to fifty thousand of them. 150,000 took three minutes, and one file with 250,000 did not end within fifteen.
pub const KNOT: usize = 200_000;

type V3 = [f64; 3];
fn raw(m: &Mesh) -> meshrepair::Mesh { meshrepair::Mesh { vertices: m.p.iter().map(|p| [p.x, p.y, p.z]).collect(), triangles: m.t.clone() } }
fn cooked(m: meshrepair::Mesh) -> Mesh { Mesh { p: m.vertices.into_iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(), t: m.triangles } }

pub fn repair(m: &Mesh, ways: &Ways, stop: Stop<'_>) -> Res<Mended> {
    if m.p.iter().any(|p| !p.is_finite()) { return repair(&Mesh { p: m.p.iter().map(|p| if p.is_finite() { *p } else { Vec3::ZERO }).collect(), t: m.t.iter().copied().filter(|t| t.iter().all(|c| m.at(*c).is_finite())).collect() }, ways, stop); }
    let start = m.joined();
    if start.is_empty() { return Err(No::why("there are no triangles in it")); }
    let before = check(&start, stop)?;
    if before.fine() && (!ways.loose || without_dirt(&start).1 == 0) { return Ok(Mended { mesh: start, after: before.clone(), before, ..Mended::default() }); }
    // First only corners that are the same to the last digit are one: joining more tears fine lines. If something is left then, a mesh that
    // somebody rounded may come out better the other way.
    let one = tried(&start, before.clone(), ways, &[-1.0, 0.0, 1e-5, 1e-4, 4e-4], stop);
    let all = ways.holes.is_none();
    let wrong = |d: &Mended| { let r = &d.after; (all && !r.closed, r.crossing + r.crowded + r.doubled + r.empty + r.turned + if all { r.holes } else { 0 }) };
    match &one { Err(No::Stopped) => return one, Ok(d) if wrong(d).1 == 0 => return one, _ => {} }
    let two = match tried(&start, before, ways, &[0.0, 1e-5, 1e-4, 4e-4], stop) { Err(No::Stopped) => return Err(No::Stopped), r => r };
    match (one, two) { (Ok(a), Ok(b)) => Ok(if wrong(&b) < wrong(&a) { b } else { a }), (Ok(a), _) | (_, Ok(a)) => Ok(a), (e, _) => e }
}
fn tried(start: &Mesh, before: Report, ways: &Ways, welds: &[f64], stop: Stop<'_>) -> Res<Mended> {
    let mut d = Mended { before, ..Mended::default() };
    let (mut now, loose) = if ways.loose { without_dirt(start) } else { (start.clone(), 0) };
    d.loose = loose;
    let size = now.size();

    let limit = ways.holes.unwrap_or(f64::INFINITY);
    let mut best: Option<Mesh> = None;
    let mut holes = 0;
    for weld in welds.iter().copied() {
        go(stop)?;
        let o = meshrepair::Options { fill_holes: false, weld_tolerance: weld * size, remove_t_vertex_by_flip: true, remove_non_manifold_vertex: false, ..meshrepair::Options::print_ready() };
        let mut x = cooked(meshrepair::repair(&raw(&now), &o).0);
        if x.is_empty() { continue; }
        let left = holes_of(&x);
        // corners farther apart become one only if that closes something, and nothing else is lost
        if best.is_none() || left == 0 || left * if weld > 0.0 { 4 } else { 1 } < holes { if best.is_some() && x.t.len() * 10 < now.t.len() * 9 { continue; } holes = left; best = Some(std::mem::take(&mut x)); }
        if holes == 0 { break; }
    }
    let Some(mut tidy) = best else { return Err(No::why("all of its triangles are only lines")) };
    let mut caps = Mesh::default();
    if holes > 0 && limit > 0.0 {
        // a lid can close one hole and leave the rim of another, where several met
        for _ in 0..3 {
            let (closed, new, count) = filled(&tidy, limit, true);
            d.holes += count;
            let n = caps.p.len() as u32;
            caps.p.extend(new.p); caps.t.extend(new.t.iter().map(|t| t.map(|c| c + n)));
            tidy = closed;
            if count == 0 || tidy.is_closed() { break; }
        }
    }
    go(stop)?;
    // things without any inside, such as a sheet with its back closed by the same triangles
    if tidy.is_closed() {
        (tidy, d.thin) = without_thin(tidy);
        if tidy.is_empty() { return Err(No::why("it is only a skin without an inside, such as a sheet or a cloth. Give it a thickness instead")); }
        tidy = outward(tidy);
        now = tidy;
        let grade = |m: &Mesh, r: &Report| [r.crossing, r.crowded + r.doubled + usize::from(!cut::strict(m)), r.empty];
        let first = check(&now, stop)?;
        let (mut top, mut score) = (now.clone(), grade(&now, &first));
        for round in 0..8 {
            if score == [0; 3] || first.pairs > KNOT { break; }
            let mut x = without_slivers(&now, 1e-7 * size);
            if score[0] > 0 || round > 0 && (round % 3 == 0 || score[2] > 0) {
                // what was cut has corners that no longer lie where they should to the last digit; on a grid they do again
                let k = [0.0, 0.0, 1e-9, 1e-8, 1e-7, 1e-6, 3e-6, 1e-5][round];
                if k > 0.0 { x = snapped(&x, k * size); }
                x = match cut::rebuilt(&x, true, stop) { Err(No::Stopped) => return Err(No::Stopped), Err(_) => break, Ok(x) => x };
            }

            x = without_slivers(&x, 1e-9 * size * 4.0f64.powi(round as i32));
            // bodies that touch each other in a line only come apart a little
            let mut r = check(&x, stop)?;
            if r.crossing == 0 && r.crowded + r.doubled > 0 { x = cooked(meshrepair::repair(&raw(&x), &meshrepair::Options { fill_holes: false, weld_tolerance: -1.0, ..meshrepair::Options::print_ready() }).0); r = check(&x, stop)?; }
            if x.is_empty() || !x.is_closed() { break; }
            let s = grade(&x, &r);
            if s < score { (top, score) = (x.clone(), s); }
            now = x;
        }
        now = top;
        // cutting can leave crumbs
        if ways.loose { let (x, _) = without_dirt(&now); now = x; }
    } else { now = tidy; }

    d.after = check(&now, stop)?;
    d.off = { let mut old = start.clone(); let n = old.p.len() as u32; old.p.extend(&caps.p); old.t.extend(caps.t.iter().map(|t| t.map(|c| c + n))); from(&now, &Tree::new(&old)).most };
    d.mesh = now;
    Ok(d)
}

fn holes_of(m: &Mesh) -> usize { edges(m).chunk_by(|x, y| (x.a, x.b) == (y.a, y.b)).filter(|c| c.iter().map(|s| if s.back { -1i32 } else { 1 }).sum::<i32>() != 0).count() }
/// Corners on a grid.
fn snapped(m: &Mesh, d: f64) -> Mesh { Mesh { p: m.p.iter().map(|p| Vec3::new((p.x / d).round() * d, (p.y / d).round() * d, (p.z / d).round() * d)).collect(), t: m.t.clone() }.joined() }

/// Leaves out what is much smaller than the rest, but only bits that hold next to nothing together.
fn without_dirt(m: &Mesh) -> (Mesh, usize) {
    let (of, n) = m.pieces();
    if n < 2 { return (m.clone(), 0); }
    let mut b = vec![Aabb3::EMPTY; n];
    for (t, k) in m.t.iter().zip(&of) { for c in t { b[*k as usize] = b[*k as usize].include(m.at(*c)); } }
    let size = m.size();
    let small: Vec<bool> = b.iter().map(|b| b.size().norm() < DIRT * size).collect();
    let count = small.iter().filter(|s| **s).count();
    // many small things beside each other are meant, such as the grains of a texture. A soup whose triangles all lie apart is not dirt either
    let gone = of.iter().filter(|k| small[**k as usize]).count();
    if count == 0 || count == n || gone * 10 > m.t.len() { return (m.clone(), 0); }
    (m.only(m.t.iter().zip(&of).filter(|(_, k)| !small[**k as usize]).map(|(t, _)| *t)), count)
}
/// Closed pieces that hold nothing, beside others that do.
fn without_thin(m: Mesh) -> (Mesh, usize) {
    let (of, n) = m.pieces();
    let o = m.p.first().copied().unwrap_or(Vec3::ZERO);
    let mut s = vec![(0.0f64, 0.0f64); n];
    for (t, k) in of.iter().enumerate() { let [a, b, c] = m.corners(t).map(|p| p - o); let s = &mut s[*k as usize]; s.0 += a.dot(b.cross(c)) / 6.0; s.1 += (b - a).cross(c - a).norm() / 2.0; }
    let thin: Vec<bool> = s.iter().map(|(v, a)| v.abs() <= 1e-6 * a * a.sqrt()).collect();
    let count = thin.iter().filter(|t| **t).count();
    if count == 0 { return (m, 0); }
    (m.only(m.t.iter().zip(&of).filter(|(_, k)| !thin[**k as usize]).map(|(t, _)| *t)), count)
}
/// A piece that is inside out faces outward, unless it is the hollow of another one.
fn outward(m: Mesh) -> Mesh {
    let l = m.apart();
    let v: Vec<f64> = l.iter().map(Mesh::volume).collect();
    if v.iter().all(|v| *v > 0.0) { return m; }
    let boxes: Vec<Aabb3> = l.iter().map(Mesh::bounds).collect();
    let turn: Vec<bool> = (0..l.len()).into_par_iter().map(|i| v[i] < 0.0 && !(0..l.len()).any(|j| j != i && v[j] > -v[i] && boxes[j].contains(boxes[i].min) && boxes[j].contains(boxes[i].max) && Tree::new(&l[j]).inside(l[i].p[0]))).collect();
    let l: Vec<Mesh> = l.into_iter().zip(turn).map(|(m, t)| if t { m.turned() } else { m }).collect();
    Mesh::together(&l)
}

/// Closes every hole that is not wider than `most`. Gives the mesh, the new triangles alone, and how many holes there were.
fn filled(m: &Mesh, most: f64, first: bool) -> (Mesh, Mesh, usize) {
    // directed edges that have no partner; a cap runs along them the other way
    let mut out: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut known: std::collections::HashSet<(u32, u32)> = Default::default();
    for c in edges(m).chunk_by(|x, y| (x.a, x.b) == (y.a, y.b)) {
        known.insert((c[0].a, c[0].b));
        let n: i32 = c.iter().map(|s| if s.back { -1 } else { 1 }).sum();
        for _ in 0..n.abs() { let (a, b) = if n > 0 { (c[0].b, c[0].a) } else { (c[0].a, c[0].b) }; out.entry(a).or_default().push(b); }
    }
    let mut starts: Vec<u32> = out.keys().copied().collect();
    starts.sort_unstable();
    let mut loops: Vec<Vec<u32>> = vec![];
    for s in starts {
        while out.get(&s).is_some_and(|l| !l.is_empty()) {
            let mut way = vec![s];
            let mut at: HashMap<u32, usize> = HashMap::from([(s, 0)]);
            while let Some(&c) = way.last() {
                let Some(l) = out.get_mut(&c).filter(|l| !l.is_empty()) else { break };
                // of several ways on, the one that turns off the least from the gap: the nearest corner
                let k = (0..l.len()).min_by(|x, y| m.at(l[*x]).dist(m.at(c)).total_cmp(&m.at(l[*y]).dist(m.at(c))).then(l[*x].cmp(&l[*y]))).unwrap_or(0);
                let n = l.swap_remove(k);
                if let Some(&i) = at.get(&n) { for c in &way[i + 1..] { at.remove(c); } let ring: Vec<u32> = way.drain(i + 1..).collect(); let mut r = vec![n]; r.extend(ring); loops.push(r); if i == 0 && out.get(&s).is_none_or(Vec::is_empty) { break; } } else { at.insert(n, way.len()); way.push(n); }
            }
        }
    }
    loops.retain(|l| l.len() > 1);
    let wide = |l: &[u32]| Aabb3::from_points(l.iter().map(|c| m.at(*c))).size().norm();
    let done: Vec<&Vec<u32>> = loops.iter().filter(|l| wide(l) <= most).collect();
    let mut all = m.clone();
    let mut new = Mesh::default();
    // holes in one plane, one inside of the other, are the end of a tube: closed one by one the bore would be gone. Bridged first
    let (strips, left, turn) = walls(m, &known, done.iter().map(|l| l.as_slice()).collect());
    if first && !turn.is_empty() {
        // the inner skin of a wall looks the other way than the outer one. While both were apart nobody could know
        let of = m.pieces().0;
        let t = m.t.iter().zip(&of).map(|(t, k)| if turn[*k as usize] { [t[0], t[2], t[1]] } else { *t }).collect();
        return filled(&Mesh { p: m.p.clone(), t }, most, false);
    }
    all.t.extend(strips);
    let rings = bridged(m, left);
    for l in &rings {
        if l.len() < 3 { continue; }
        let pts: Vec<V3> = l.iter().map(|c| { let p = m.at(*c); [p.x, p.y, p.z] }).collect();
        let n = l.len();
        // a chord that is an edge already would have more than two triangles
        let free = |i: usize, j: usize| { let (a, b) = (l[i].min(l[j]), l[i].max(l[j])); a != b && ((i + 1) % n == j || (j + 1) % n == i || !known.contains(&(a, b))) };
        let (t, mid) = match if n > 200 { flat(m, l) } else { None } { Some(t) => (t, None), None if n > 600 => fan(&pts), None => meshrepair::holes::triangulate_with(&pts, &free, 0.0) };
        let extra = all.p.len() as u32;
        if let Some(c) = mid { all.p.push(Vec3::new(c[0], c[1], c[2])); }
        let name = |k: usize| if k < n { l[k] } else { extra };
        for t in t { let t = t.map(name); if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] { continue; } all.t.push(t); }
    }
    new.p = all.p.clone();
    new.t = all.t[m.t.len()..].to_vec();
    let count = done.len();
    (all, new.packed(), count)
}
/// The open ends of walls: two rims that run beside each other, one of the outer and one of the inner skin. A strip from one to the other closes
/// the wall. A cap on each of them would fill the whole inside and run through everything on its way. Gives the strips, the rims that
/// are left, and which pieces have to be turned inside out first, if there are any.
fn walls<'a>(m: &Mesh, known: &std::collections::HashSet<(u32, u32)>, rims: Vec<&'a [u32]>) -> (Vec<[u32; 3]>, Vec<&'a [u32]>, Vec<bool>) {
    struct Rim { b: Aabb3, n: Vec3 }
    let around = |l: &[u32]| { let o = m.at(l[0]); (1..l.len()).fold(Vec3::ZERO, |s, k| s + (m.at(l[k]) - o).cross(m.at(l[(k + 1) % l.len()]) - o)).normalized().unwrap_or(Vec3::ZERO) };
    let about: Vec<Rim> = rims.iter().map(|l| Rim { b: Aabb3::from_points(l.iter().map(|c| m.at(*c))), n: around(l) }).collect();
    let mut order: Vec<usize> = (0..rims.len()).filter(|i| rims[*i].len() >= 8).collect();
    order.sort_by(|x, y| about[*y].b.size().norm().total_cmp(&about[*x].b.size().norm()));
    if order.len() > 2000 { return (vec![], rims, vec![]); }
    // where the skin goes from a rim: the third corner of the triangle at each of its edges
    let mut third: HashMap<(u32, u32), u32> = HashMap::new();
    let mut piece: Vec<u32> = vec![];
    let mut turn: Vec<Option<bool>> = vec![];
    let mut gone = vec![false; rims.len()];
    let mut out = vec![];
    for (k, &i) in order.iter().enumerate() {
        if gone[i] { continue; }
        let (a, wide) = (rims[i], about[i].b.size().norm());
        // how far each corner of one is from the nearest of the other
        let far = |a: &[u32], b: &[u32]| a.iter().map(|x| b.iter().map(|y| m.at(*x).dist(m.at(*y))).fold(f64::INFINITY, f64::min)).fold(0.0, f64::max);
        let near = order[k + 1..].iter().copied().filter(|&j| !gone[j] && about[j].b.size().norm() > 0.5 * wide && about[j].b.center().dist(about[i].b.center()) < 0.25 * wide && about[j].n.dot(about[i].n).abs() > 0.5 && a.len() * rims[j].len() < 50_000_000)
            .map(|j| (far(a, rims[j]).max(far(rims[j], a)), j)).min_by(|x, y| x.0.total_cmp(&y.0));
        let Some((_, j)) = near.filter(|n| n.0 < 0.25 * wide) else { continue };
        let b = rims[j];
        if third.is_empty() {
            let (of, n) = m.pieces();
            (piece, turn) = (vec![0; m.p.len()], vec![None; n]);
            for (t, k) in m.t.iter().zip(&of) { for c in t { piece[*c as usize] = *k; } }
            let ends: std::collections::HashSet<u32> = rims.iter().flat_map(|l| l.iter().copied()).collect();
            for t in &m.t { for e in 0..3 { let (u, v) = (t[e], t[(e + 1) % 3]); if ends.contains(&u) && ends.contains(&v) { third.insert((v, u), t[(e + 2) % 3]); } } }
        }
        // the skin of a wall goes away beside the other rim. A short piece of a tube goes right to it, and is closed by two lids
        let beside = |a: &[u32], b: &[u32]| {
            let step = (a.len() / 200).max(1);
            let l: Vec<f64> = (0..a.len()).step_by(step).filter_map(|k| {
                let (u, v) = (a[k], a[(k + 1) % a.len()]);
                let p = (m.at(u) + m.at(v)) * 0.5;
                let (skin, q) = (m.at(*third.get(&(u, v))?) - p, b.iter().map(|c| m.at(*c)).min_by(|x, y| x.dist(p).total_cmp(&y.dist(p)))? - p);
                let along = (m.at(v) - m.at(u)).normalized()?;
                Some((skin - along * skin.dot(along)).normalized()?.dot((q - along * q.dot(along)).normalized()?))
            }).collect();
            l.len() > 2 && l.iter().sum::<f64>() / (l.len() as f64) < 0.5
        };
        if !beside(a, b) || !beside(b, a) { continue; }
        let same = about[j].n.dot(about[i].n) > 0.0;
        let (p, q) = (piece[a[0] as usize] as usize, piece[b[0] as usize] as usize);
        if p == q && same { continue; }
        if p != q {
            let (x, y) = (turn[p], turn[q]);
            let (x, y) = match (x, y) { (Some(x), Some(y)) if (x != y) != same => continue, (Some(x), _) => (x, x != same), (None, Some(y)) => (y != same, y), (None, None) => (false, same) };
            (turn[p], turn[q]) = (Some(x), Some(y));
        }
        if same { (gone[i], gone[j]) = (true, true); continue; }
        let Some(strip) = strip(m, known, a, b) else { continue };
        out.extend(strip);
        (gone[i], gone[j]) = (true, true);
    }
    let turn: Vec<bool> = if turn.contains(&Some(true)) { turn.iter().map(|t| *t == Some(true)).collect() } else { vec![] };
    (out, rims.iter().zip(&gone).filter(|x| !*x.1).map(|x| *x.0).collect(), turn)
}
/// Triangles between two rims that run against each other, always over the shorter way. None if they would need an edge that is there already.
fn strip(m: &Mesh, known: &std::collections::HashSet<(u32, u32)>, a: &[u32], b: &[u32]) -> Option<Vec<[u32; 3]>> {
    let (n, k) = (a.len(), b.len());
    let first = (0..k).min_by(|x, y| m.at(b[*x]).dist(m.at(a[0])).total_cmp(&m.at(b[*y]).dist(m.at(a[0]))))?;
    let (at, by) = (|i: usize| a[i % n], |j: usize| b[(first + k - j % k) % k]);
    let (mut i, mut j) = (0, 0);
    let mut out = Vec::with_capacity(n + k);
    while i < n || j < k {
        let on = j == k || i < n && m.at(at(i + 1)).dist(m.at(by(j))) <= m.at(at(i)).dist(m.at(by(j + 1)));
        if on { out.push([at(i), at(i + 1), by(j)]); i += 1; } else { out.push([at(i), by(j + 1), by(j)]); j += 1; }
        let (x, y) = (at(i), by(j));
        if x == y || known.contains(&(x.min(y), x.max(y))) { return None; }
    }
    Some(out)
}
/// A long rim that lies almost in a plane, such as the outline of a letter.
fn flat(m: &Mesh, l: &[u32]) -> Option<Vec<[usize; 3]>> {
    let p: Vec<Vec3> = l.iter().map(|c| m.at(*c)).collect();
    let o = p[0];
    let n = (1..p.len()).fold(Vec3::ZERO, |s, k| s + (p[k] - o).cross(p[(k + 1) % p.len()] - o)).normalized()?;
    let size = Aabb3::from_points(p.iter().copied()).size().norm();
    let h: Vec<f64> = p.iter().map(|p| (*p - o).dot(n)).collect();
    if h.iter().fold(0.0, |a: f64, b| a.max(*b)) - h.iter().fold(0.0, |a: f64, b| a.min(*b)) > 0.05 * size { return None; }
    let x = n.any_perp()?;
    let y = n.cross(x);
    let q = p.iter().map(|p| manifold_rust::linalg::Vec2::new((*p - o).dot(x), (*p - o).dot(y))).collect();
    let t = manifold_rust::polygon::triangulate(&vec![q], -1.0, false);
    (t.len() == l.len() - 2).then(|| t.iter().map(|t| [t[0] as usize, t[1] as usize, t[2] as usize]).collect())
}
/// For a very long rim: strips from both sides that close towards the middle, always along the shorter way over.
fn fan(p: &[V3]) -> (Vec<[usize; 3]>, Option<V3>) {
    let n = p.len();
    let d = |i: usize, j: usize| { let (a, b) = (p[i % n], p[j % n]); (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2) };
    // begin at the end of the longest way through
    let far = (0..n).max_by(|a, b| d(0, *a).total_cmp(&d(0, *b))).unwrap_or(0);
    let (mut i, mut j) = (far + 1, far + n - 1);
    let mut t = vec![[far % n, i % n, j % n]];
    while j - i > 1 { if d(i + 1, j) <= d(i, j - 1) { t.push([i % n, (i + 1) % n, j % n]); i += 1; } else { t.push([i % n, (j - 1) % n, j % n]); j -= 1; } }
    (t, None)
}
/// Rims in one plane of which one lies in the other become one rim, led over and back along the shortest way between them.
fn bridged(m: &Mesh, l: Vec<&[u32]>) -> Vec<Vec<u32>> {
    let around = |l: &[u32]| { let o = m.at(l[0]); (1..l.len()).fold(Vec3::ZERO, |s, k| s + (m.at(l[k]) - o).cross(m.at(l[(k + 1) % l.len()]) - o)) };
    struct Rim { l: Vec<u32>, n: Vec3, area: f64, d: f64, b: Aabb3, flat: bool }
    let mut rims: Vec<Rim> = l.into_iter().map(|l| { let a = around(l); let n = a.normalized().unwrap_or(Vec3::ZERO); let d = m.at(l[0]).dot(n); let b = Aabb3::from_points(l.iter().map(|c| m.at(*c))); let flat = l.iter().all(|c| (m.at(*c).dot(n) - d).abs() <= 1e-3 * b.size().norm()); Rim { l: l.to_vec(), n, area: a.norm() / 2.0, d, b, flat } }).collect();
    rims.sort_by(|x, y| y.area.total_cmp(&x.area));
    let mut host: Vec<Option<usize>> = vec![None; rims.len()];
    for i in 0..rims.len() {
        let r = &rims[i];
        if !r.flat || rims.len() > 3000 { continue; }
        // a rim inside of another one runs the other way around
        host[i] = (0..i).rev().find(|j| { let o = &rims[*j]; host[*j].is_none() && o.flat && o.n.dot(r.n) < -0.999 && (o.d + r.d).abs() <= 1e-3 * o.b.size().norm() && within(m, &o.l, o.n, m.at(r.l[0])) });
    }
    let mut out: Vec<Vec<u32>> = vec![];
    for i in 0..rims.len() {
        if host[i].is_some() { continue; }
        let mut ring = rims[i].l.clone();
        for k in 0..rims.len() {
            if host[k] != Some(i) { continue; }
            let hole = &rims[k].l;
            let Some((_, a, b)) = ring.iter().enumerate().flat_map(|(a, x)| hole.iter().enumerate().map(move |(b, y)| (m.at(*x).dist(m.at(*y)), a, b))).min_by(|x, y| x.0.total_cmp(&y.0)) else { continue };
            let mut way: Vec<u32> = ring[..=a].to_vec();
            way.extend(hole[b..].iter().chain(&hole[..=b]));
            way.extend(&ring[a..]);
            ring = way;
        }
        out.push(ring);
    }
    out
}
fn within(m: &Mesh, l: &[u32], n: Vec3, p: Vec3) -> bool {
    let x = n.any_perp().unwrap_or(Vec3::X);
    let y = n.cross(x);
    let at = |q: Vec3| ((q - p).dot(x), (q - p).dot(y));
    (0..l.len()).filter(|k| { let (a, b) = (at(m.at(l[*k])), at(m.at(l[(k + 1) % l.len()]))); (a.1 > 0.0) != (b.1 > 0.0) && a.0 + (b.0 - a.0) * a.1 / (a.1 - b.1) > 0.0 }).count() % 2 == 1
}

/// Triangles as thin as a line, less high than `d`, go: a corner beside another one joins it, and one beside a long edge takes the edge over to the
/// other side of it. The skin moves by no more than `d`.
fn without_slivers(m: &Mesh, d: f64) -> Mesh {
    let mut m = m.clone();
    for _ in 0..12 {
        let long = |t: usize| { let c = m.corners(t); (0..3).map(|k| (c[k].dist(c[(k + 1) % 3]), k)).max_by(|x, y| x.0.total_cmp(&y.0)).unwrap_or((0.0, 0)) };
        let thin: Vec<usize> = (0..m.t.len()).into_par_iter().filter(|t| m.across(*t).norm() <= d * long(*t).0).collect();
        if thin.is_empty() { break; }
        let e = edges(&m);
        let known = |a: u32, b: u32| { let k = (a.min(b), a.max(b)); let i = e.partition_point(|s| (s.a, s.b) < k); e[i..].iter().take_while(move |s| (s.a, s.b) == k) };
        let mut to: Vec<u32> = (0..m.p.len() as u32).collect();
        let mut used = vec![false; m.t.len()];
        let (mut joins, mut turns) = (0, vec![]);
        for t in thin {
            if used[t] { continue; }
            let k = long(t).1;
            let [a, b, c] = [m.t[t][k], m.t[t][(k + 1) % 3], m.t[t][(k + 2) % 3]];
            let end = if m.at(a).dist(m.at(c)) < m.at(b).dist(m.at(c)) { a } else { b };
            if m.at(end).dist(m.at(c)) <= 2.0 * d { crate::join(&mut to, c, end); joins += 1; continue; }
            let l: Vec<u32> = known(a, b).map(|s| s.t).collect();
            let [x, y] = l[..] else { continue };
            let o = if x as usize == t { y as usize } else { x as usize };
            let Some(q) = m.t[o].iter().copied().find(|v| *v != a && *v != b) else { continue };
            if used[o] || o == t || q == c || known(c, q).next().is_some() { continue; }
            used[t] = true; used[o] = true;
            turns.push((t, [c, a, q])); turns.push((o, [c, q, b]));
        }
        if joins == 0 && turns.is_empty() { break; }
        for (t, f) in turns { m.t[t] = f; }
        if joins > 0 {
            for f in &mut m.t { *f = f.map(|c| crate::root(&mut to, c)); }
            m.t.retain(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]);
            m.t = paired(&m.t);
        }
    }
    m.packed()
}
/// Two triangles on the same corners that look away from each other are nothing.
fn paired(t: &[[u32; 3]]) -> Vec<[u32; 3]> {
    let key = |t: &[u32; 3]| { let k = (0..3).min_by_key(|k| t[*k]).unwrap_or(0); let r = [t[k], t[(k + 1) % 3], t[(k + 2) % 3]]; if r[1] < r[2] { (r, 1i32) } else { ([r[0], r[2], r[1]], -1) } };
    let mut l: Vec<([u32; 3], i32, usize)> = t.iter().enumerate().map(|(i, t)| { let k = key(t); (k.0, k.1, i) }).collect();
    l.sort_unstable();
    let mut keep: Vec<usize> = vec![];
    for c in l.chunk_by(|a, b| a.0 == b.0) { let s: i32 = c.iter().map(|x| x.1).sum(); keep.extend(c.iter().filter(|x| x.1 == s.signum()).take(s.unsigned_abs() as usize).map(|x| x.2)); }
    keep.sort_unstable();
    keep.into_iter().map(|i| t[i]).collect()
}
