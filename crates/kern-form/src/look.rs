//! What there is to know about a form before it becomes a solid: whether it runs through itself, and how evenly its patches meet.
use crate::cage::{Cage, Done, Trouble};
use crate::skin::Skin;
use crate::view::{Shown, View};
use kern_math::Vec3;
use std::collections::HashMap;

/// How the patches of a skin meet away from hard edges.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Meet { /// The largest gap, in mm.
    pub gap: f64, /// The largest jump in direction, in degrees.
    pub turn: f64, /// The largest jump in curvature, in 1/mm.
    pub bend: f64 }

impl Skin {
    pub fn meet(&self, points: &[Vec3]) -> Meet {
        let q = self.poles.apply(points);
        let mut m = Meet::default();
        for b in &self.borders {
            let [Some(x), Some(y)] = b.sides else { continue };
            for i in 0..=16 {
                let t = f64::from(i) / 16.0;
                let at = |d: &crate::skin::Side| { let p = &self.patches[d.patch as usize]; let x = d.from + (d.to - d.from) * t; let (u, v) = match d.side { 0 => (x, 0.0), 1 => (p.ku[p.ku.len() - 1], x), 2 => (x, p.kv[p.kv.len() - 1]), _ => (0.0, x) }; self.at(&q, d.patch as usize, u, v) };
                let (a, b2) = (at(&x), at(&y));
                m.gap = m.gap.max(a[0].dist(b2[0]));
                if b.hard { continue; }
                // Where both directions fall together there is nothing to compare.
                let small = |v: &[Vec3; 6]| v[1].cross(v[2]).norm() < 1e-4 * (v[1].norm2() + v[2].norm2());
                if small(&a) || small(&b2) { continue; }
                m.turn = m.turn.max(a[1].cross(a[2]).angle(b2[1].cross(b2[2])).to_degrees());
                let along = if x.side % 2 == 0 { a[1] } else { a[2] };
                m.bend = m.bend.max((bend(&a, along) - bend(&b2, along)).abs());
            }
        }
        m
    }
    /// How far the skin lies from the endless soft surface of its cage at most, in mm, looked at in about `places` places.
    pub fn off(&self, n: &crate::net::Net, points: &[Vec3], places: usize) -> f64 {
        let q = self.poles.apply(points);
        let (mut m, mut r) = (n.clone(), points.to_vec());
        while m.faces() < 20_000 { let (a, w) = m.finer(); r = w.apply(&r); m = a; }
        let r = m.limit().apply(&r);
        let ends = |i: usize| { let c = &self.patches[i]; (c.ku[c.ku.len() - 1], c.kv[c.kv.len() - 1]) };
        let net: Vec<Vec<(Vec3, f64, f64)>> = (0..self.patches.len()).map(|i| {
            let (a, b) = ends(i);
            let (na, nb) = ((a * 24.0).max(4.0) as usize, (b * 24.0).max(4.0) as usize);
            (0..=na).flat_map(|x| (0..=nb).map(move |y| (a * x as f64 / na as f64, b * y as f64 / nb as f64))).map(|(u, v)| (self.at(&q, i, u, v)[0], u, v)).collect()
        }).collect();
        let far = |x: &Vec3| {
            // The nearest place of each patch: at a border the right one can't be told beforehand.
            let near: Vec<(f64, f64, f64)> = net.iter().map(|l| l.iter().map(|n| (n.0.dist(*x), n.1, n.2)).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap_or((f64::MAX, 0.0, 0.0))).collect();
            let least = near.iter().map(|n| n.0).fold(f64::MAX, f64::min);
            let mut best = least;
            for (i, (d, mut u, mut v)) in near.into_iter().enumerate() {
                if d > 1.5 * least + 0.02 { continue; }
                let (eu, ev) = ends(i);
                for _ in 0..12 {
                    let d = self.at(&q, i, u, v);
                    let m = *x - d[0];
                    best = best.min(m.norm());
                    let (a, b, g) = (d[1].dot(d[1]), d[1].dot(d[2]), d[2].dot(d[2]));
                    let det = a * g - b * b;
                    if det <= 0.0 { break; }
                    let (x, y) = (m.dot(d[1]), m.dot(d[2]));
                    let (p, q) = (u + (x * g - y * b) / det, v + (y * a - x * b) / det);
                    // On a border only the way along it is left.
                    (u, v) = match ((0.0..=eu).contains(&p), (0.0..=ev).contains(&q)) {
                        (true, true) => (p, q),
                        (false, true) => { let p = p.clamp(0.0, eu); (p, (v + (y - (p - u) * b) / g).clamp(0.0, ev)) }
                        (true, false) => { let q = q.clamp(0.0, ev); ((u + (x - (q - v) * b) / a).clamp(0.0, eu), q) }
                        _ => (p.clamp(0.0, eu), q.clamp(0.0, ev)),
                    };
                }
            }
            best
        };
        let some: Vec<Vec3> = r.iter().step_by((r.len() / places.max(1)).max(1)).copied().collect();
        let far = &far;
        std::thread::scope(|s| { let h: Vec<_> = some.chunks(some.len().div_ceil(crate::skin::cores())).map(|c| s.spawn(move || c.iter().map(far).fold(0.0, f64::max))).collect(); h.into_iter().map(|h| h.join().unwrap_or(f64::MAX)).fold(0.0, f64::max) })
    }
    /// The smallest radius of the outward bends and of the hollow ones, in mm: how thick a wall can be, and how far the form can grow.
    pub fn tightest(&self, points: &[Vec3]) -> [f64; 2] {
        let q = self.poles.apply(points);
        let mut k = [0.0f64; 2];
        for (i, c) in self.patches.iter().enumerate() {
            let places = |k: &[f64]| { let mut s: Vec<f64> = k.to_vec(); s.dedup(); let mut o = vec![s[0]]; for w in s.windows(2) { for j in 1..=6 { o.push(w[0] + (w[1] - w[0]) * f64::from(j) / 6.0); } } o };
            let pv = places(&c.kv);
            for u in places(&c.ku) { for v in &pv {
                let x = self.at(&q, i, u, *v);
                let Some(n) = x[1].cross(x[2]).normalized() else { continue };
                let (e, f, g, l, m, r) = (x[1].dot(x[1]), x[1].dot(x[2]), x[2].dot(x[2]), x[3].dot(n), x[4].dot(n), x[5].dot(n));
                let det = e * g - f * f;
                if det < 1e-9 * (e + g) * (e + g) { continue; }
                let (h, w) = ((e * r - 2.0 * f * m + g * l) / (2.0 * det), (l * r - m * m) / det);
                let s = (h * h - w).max(0.0).sqrt();
                k = [k[0].max(s - h), k[1].max(h + s)];
            } }
        }
        k.map(|k| if k > 1e-12 { 1.0 / k } else { f64::INFINITY })
    }
}

/// How much a surface bends square to a direction in it.
fn bend(x: &[Vec3; 6], along: Vec3) -> f64 {
    let Some(n) = x[1].cross(x[2]).normalized() else { return 0.0 };
    let Some(d) = along.cross(n).normalized() else { return 0.0 };
    let (e, f, g) = (x[1].dot(x[1]), x[1].dot(x[2]), x[2].dot(x[2]));
    let (p, q, det) = (d.dot(x[1]), d.dot(x[2]), e * g - f * f);
    let (a, b) = ((p * g - q * f) / det, (q * e - p * f) / det);
    x[3].dot(n) * a * a + 2.0 * x[4].dot(n) * a * b + x[5].dot(n) * b * b
}

impl View {
    /// Two faces of the cage whose soft surfaces run through each other, and where.
    pub fn crossing(&self, s: &Shown) -> Option<(u32, u32, Vec3)> {
        let p = |i: u32| s.at[i as usize];
        let size = self.tris.iter().map(|t| p(t[0]).dist(p(t[1])).max(p(t[0]).dist(p(t[2])))).sum::<f64>() / self.tris.len().max(1) as f64;
        let cell = (1.5 * size).max(1e-9);
        let key = |v: Vec3| [v.x, v.y, v.z].map(|x| (x / cell).floor() as i64);
        let span = |t: &[u32; 3]| { let (a, b, c) = (p(t[0]), p(t[1]), p(t[2])); (key(a.min(b).min(c)), key(a.max(b).max(c))) };
        let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
        for (i, t) in self.tris.iter().enumerate() { let (a, b) = span(t); for x in a[0]..=b[0] { for y in a[1]..=b[1] { for z in a[2]..=b[2] { grid.entry([x, y, z]).or_default().push(i as u32); } } } }
        let mut cells: Vec<&Vec<u32>> = grid.values().filter(|l| l.len() > 1).collect();
        cells.sort_unstable();
        // Where corners lie on each other, such as along a hard edge, triangles are neighbours all the same.
        let same = |a: u32, b: u32| a == b || p(a).dist(p(b)) < 1e-9;
        for l in cells { for (k, i) in l.iter().enumerate() { for j in &l[k + 1..] {
            let (t, u) = (self.tris[*i as usize], self.tris[*j as usize]);
            if t.iter().any(|a| u.iter().any(|b| same(*a, *b))) { continue; }
            for (t, u) in [(t, u), (u, t)] { for e in 0..3 { if let Some(q) = pierced(p(t[e]), p(t[(e + 1) % 3]), [p(u[0]), p(u[1]), p(u[2])]) { return Some((self.faces[*i as usize], self.faces[*j as usize], q)); } } }
        } } }
        None
    }
}

/// Where a straight line between two points goes through a triangle.
fn pierced(a: Vec3, b: Vec3, t: [Vec3; 3]) -> Option<Vec3> {
    let n = (t[1] - t[0]).cross(t[2] - t[0]);
    let (x, y) = ((a - t[0]).dot(n), (b - t[0]).dot(n));
    if x * y >= 0.0 { return None; }
    let q = a + (b - a) * (x / (x - y));
    (0..3).all(|i| (t[(i + 1) % 3] - t[i]).cross(q - t[i]).dot(n) > 0.0).then_some(q)
}

impl Cage {
    /// The box around the soft surface for people to read, without what is left of rounding.
    pub fn extent(&self) -> Done<kern_math::Aabb3> { let b = self.reach()?; let s = b.size().norm(); let r = |v: Vec3| { let c = |x: f64| if x.abs() < 1e-9 * s { 0.0 } else { x }; Vec3::new(c(v.x), c(v.y), c(v.z)) }; Ok(kern_math::Aabb3::from_points([r(b.min), r(b.max)])) }
    /// The parts that do not hang together, each with the numbers its faces have here.
    pub fn islands(&self) -> Vec<(Self, Vec<usize>)> {
        let mut root: Vec<u32> = (0..self.points.len() as u32).collect();
        fn top(r: &mut [u32], mut i: u32) -> u32 { while r[i as usize] != i { r[i as usize] = r[r[i as usize] as usize]; i = r[i as usize]; } i }
        for f in &self.faces { for p in &f[1..] { let (a, b) = (top(&mut root, f[0]), top(&mut root, *p)); root[a.max(b) as usize] = a.min(b); } }
        let mut sets: std::collections::BTreeMap<u32, Vec<usize>> = Default::default();
        for (i, f) in self.faces.iter().enumerate() { sets.entry(top(&mut root, f[0])).or_default().push(i); }
        if sets.len() == 1 { return vec![(self.clone(), (0..self.faces.len()).collect())]; }
        sets.into_values().map(|l| { let mut c = Self { points: self.points.clone(), faces: l.iter().map(|f| self.faces[*f].clone()).collect(), sharp: self.sharp.clone(), mirror: None }; c.tidy(); (c, l) }).collect()
    }
    /// The parts that stay flat, as they lie in one plane within hard edges: their corners, the direction they look to and their area.
    pub fn flats(&self) -> Vec<(Vec<Vec3>, Vec3, f64)> {
        let square = |f: usize| { let f = &self.faces[f]; (0..f.len()).fold(Vec3::ZERO, |s, i| s + self.points[f[i] as usize].cross(self.points[f[(i + 1) % f.len()] as usize])) * 0.5 };
        let mut beside: HashMap<crate::cage::Edge, Vec<usize>> = HashMap::new();
        for (i, f) in self.faces.iter().enumerate() { for k in 0..f.len() { beside.entry(crate::cage::edge(f[k], f[(k + 1) % f.len()])).or_default().push(i); } }
        let size = self.points.iter().map(|p| p.norm()).fold(0.0, f64::max);
        let (mut done, mut out) = (vec![false; self.faces.len()], vec![]);
        for i in 0..self.faces.len() {
            if done[i] { continue; }
            let Some(n) = square(i).normalized() else { continue };
            let o = self.points[self.faces[i][0] as usize];
            let flat = |f: usize| self.faces[f].iter().all(|p| (self.points[*p as usize] - o).dot(n).abs() < 1e-9 * size) && square(f).dot(n) > 0.0;
            if !flat(i) { continue; }
            let (mut todo, mut own, mut hard) = (vec![i], vec![], true);
            done[i] = true;
            while let Some(f) = todo.pop() {
                own.push(f);
                let c = &self.faces[f];
                for k in 0..c.len() {
                    let e = crate::cage::edge(c[k], c[(k + 1) % c.len()]);
                    if self.sharp.get(&e).is_some_and(|s| crate::cage::steps(*s).is_infinite()) { continue; }
                    match beside[&e].iter().find(|g| **g != f) { None => {} Some(g) if flat(*g) => if !std::mem::replace(&mut done[*g], true) { todo.push(*g); }, Some(_) => hard = false }
                }
            }
            if hard { let mut p: Vec<u32> = own.iter().flat_map(|f| self.faces[*f].iter().copied()).collect(); p.sort_unstable(); p.dedup(); out.push((p.iter().map(|p| self.points[*p as usize]).collect(), n, own.iter().map(|f| square(*f).norm()).sum())); }
        }
        out
    }
    /// What the flat faces enclose, less than 0 if they look inward.
    pub fn volume(&self) -> f64 { self.faces.iter().map(|f| (1..f.len() - 1).map(|i| self.points[f[0] as usize].dot(self.points[f[i] as usize].cross(self.points[f[i + 1] as usize])) / 6.0).sum::<f64>()).sum() }
    /// Refuses a form that runs through itself.
    pub fn clear(&self) -> Done<()> {
        let n = self.check()?;
        let v = View::new(&n, &self.points, if self.faces.len() > 400 { 4 } else { 8 }).map_err(|s| self.stuck(&s))?;
        match v.crossing(&v.show(&self.points)) {
            None => Ok(()),
            Some((a, b, p)) => { let r = |x: f64| (x * 10.0).round() / 10.0 + 0.0; Err(Trouble { why: format!("the form runs through itself near [{},{},{}], where its faces {a} and {b} meet", r(p.x), r(p.y), r(p.z)), hint: "move those faces apart".into() }) }
        }
    }
    pub fn stuck(&self, s: &crate::skin::Stuck) -> Trouble {
        match s { crate::skin::Stuck::Crowded(_) => Trouble { why: format!("more than {} faces meet in one point", crate::skin::CROWD), hint: "delete some of the edges there".into() }, crate::skin::Stuck::Deep(f) => Trouble { why: format!("no smooth surface was found at face {f}"), hint: "move its points a little, or make its edges less sharp".into() } }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cage::Way;
    #[test]
    fn finds_what_crosses() {
        let mut c = Cage::block(Vec3::new(40.0, 40.0, 40.0), [2, 2, 2]).unwrap();
        c.clear().unwrap();
        // A finger that goes in at the top and comes out at the bottom.
        let f = (0..c.faces.len()).max_by(|a, b| c.center(*a).dot(Vec3::new(1.0, 1.0, 9.0)).total_cmp(&c.center(*b).dot(Vec3::new(1.0, 1.0, 9.0)))).unwrap();
        c.pull(&[f], Way::By(Vec3::Z * -20.0)).unwrap();
        c.clear().unwrap();
        c.slide(&c.corners_of(&[f]).into_iter().collect::<Vec<_>>(), Vec3::Z * -60.0).unwrap();
        assert!(c.clear().unwrap_err().why.contains("runs through itself"));
        let mut two = Cage::ball(10.0, 1).unwrap();
        two.add(&Cage::ball(10.0, 1).unwrap().moved(&kern_math::Transform::translation(Vec3::X * 30.0)));
        assert_eq!(two.islands().len(), 2);
        two.clear().unwrap();
        for c in [Cage::ring(60.0, 20.0, 8, 4), Cage::tube(20.0, 50.0, 8, 2), Cage::sheet(20.0, 20.0, [3, 3])] { c.unwrap().clear().unwrap(); }
    }
}
