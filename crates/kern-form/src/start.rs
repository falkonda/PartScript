//! Forms to begin with. Their soft shape is as large as one says, not only their cage.
use crate::cage::{Cage, Done, Trouble};
use kern_math::{Aabb3, Vec3};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

fn whole(name: &str, x: f64) -> Done<()> { if x.is_finite() && x > 0.0 { Ok(()) } else { Err(Trouble { why: format!("{name} has to be more than 0"), hint: "give a size in mm".into() }) } }
fn count(name: &str, n: usize, least: usize) -> Done<()> { if (least..=64).contains(&n) { Ok(()) } else { Err(Trouble { why: format!("{name} has to be between {least} and 64"), hint: "a few faces are easiest to shape; loops can be added later".into() }) } }

/// A block of `n` faces along each side, in the box from -1 to 1.
fn lattice(n: [usize; 3]) -> Cage {
    let mut c = Cage::default();
    let mut ids: HashMap<[usize; 3], u32> = HashMap::new();
    let mut id = |c: &mut Cage, k: [usize; 3]| *ids.entry(k).or_insert_with(|| { c.points.push(Vec3::new(2.0 * k[0] as f64 / n[0] as f64 - 1.0, 2.0 * k[1] as f64 / n[1] as f64 - 1.0, 2.0 * k[2] as f64 / n[2] as f64 - 1.0)); c.points.len() as u32 - 1 });
    // Top and bottom, front and back, right and left.
    for (a, b, z) in [(0, 1, 2), (2, 0, 1), (1, 2, 0)] { for far in [true, false] { for j in 0..n[b] { for i in 0..n[a] {
        let mut k = |i: usize, j: usize| { let mut k = [0; 3]; k[a] = i; k[b] = j; k[z] = if far { n[z] } else { 0 }; id(&mut c, k) };
        let mut f = vec![k(i, j), k(i + 1, j), k(i + 1, j + 1), k(i, j + 1)];
        if !far { f.reverse(); }
        c.faces.push(f);
    } } } }
    c
}

impl Cage {
    /// Where the points of the cage end up on the soft surface.
    pub fn landed(&self) -> Done<Vec<Vec3>> {
        let n = self.net()?;
        let (a, w) = n.finer();
        let (b, v) = a.finer();
        Ok(b.limit().apply(&v.apply(&w.apply(&self.points)))[..self.points.len()].to_vec())
    }
    /// The box around the soft surface, near enough to show it.
    pub fn reach(&self) -> Done<Aabb3> {
        let (mut n, mut p) = (self.net()?, self.points.clone());
        for _ in 0..if self.faces.len() > 500 { 2 } else { 3 } { let (f, w) = n.finer(); p = w.apply(&p); n = f; }
        Ok(Aabb3::from_points(n.limit().apply(&p)))
    }
    /// Stretches everything until the soft surface fills a box of this size around the origin. A size of 0 stays 0.
    pub fn fit(&mut self, size: Vec3) -> Done<()> {
        let b = self.reach()?;
        let (o, s) = (b.center(), b.size());
        let k = |a: f64, b: f64| if b > 1e-12 { a / b } else { 1.0 };
        let k = Vec3::new(k(size.x, s.x), k(size.y, s.y), k(size.z, s.z));
        for p in &mut self.points { let d = *p - o; *p = Vec3::new(d.x * k.x, d.y * k.y, d.z * k.z); }
        Ok(())
    }
    /// Moves the points until the soft surface lies on a shape as well as it can. `on` gives the nearest place on that shape.
    pub fn hug(&mut self, on: &dyn Fn(Vec3) -> Vec3) -> Done<()> {
        // Seen at the points, and in the middle of the edges and the faces.
        let (a, w) = self.net()?.finer();
        let (b, v) = a.finer();
        let many = a.points;
        let w = b.limit().after(&v, many).after(&w, self.points.len());
        let mut sum = vec![0.0; self.points.len()];
        for j in 0..many { for (i, k) in w.row(j) { sum[i as usize] += k; } }
        for _ in 0..if self.points.len() > 1000 { 40 } else { 300 } {
            let at = w.apply(&self.points);
            let mut go = vec![Vec3::ZERO; self.points.len()];
            let mut off: f64 = 0.0;
            for (j, p) in at.iter().take(many).enumerate() { let d = on(*p) - *p; off = off.max(d.norm()); for (i, k) in w.row(j) { go[i as usize] += d * k; } }
            for ((p, g), s) in self.points.iter_mut().zip(go).zip(&sum) { if *s > 1e-9 { *p += g * (1.6 / s); } }
            if off < 1e-9 { break; }
        }
        Ok(())
    }

    pub fn block(size: Vec3, n: [usize; 3]) -> Done<Self> {
        for (s, x) in [("the width", size.x), ("the depth", size.y), ("the height", size.z)] { whole(s, x)?; }
        for k in n { count("the number of faces along a side", k, 1)?; }
        let mut c = lattice(n);
        c.fit(size)?;
        Ok(c)
    }
    /// `n` faces between two poles that do not exist: the faces are those of a cube.
    pub fn ball(d: f64, n: usize) -> Done<Self> {
        whole("the diameter", d)?;
        count("the number of faces", n, 1)?;
        let mut c = lattice([n; 3]);
        // Spread evenly instead of crowded at the corners of the cube.
        let e = |x: f64| (x * PI / 4.0).tan();
        let on = |p: Vec3| p.normalized().unwrap_or(Vec3::Z) * (0.5 * d);
        for p in &mut c.points { *p = on(Vec3::new(e(p.x), e(p.y), e(p.z))); }
        c.hug(&on)?;
        Ok(c)
    }
    /// Upright, with `n` faces around, in fours, and `m` along it. Both ends are closed.
    pub fn tube(d: f64, h: f64, n: usize, m: usize) -> Done<Self> {
        whole("the diameter", d)?;
        whole("the height", h)?;
        count("the number of faces along it", m, 1)?;
        count("the number of faces around it", n, 4)?;
        if !n.is_multiple_of(4) { return Err(Trouble { why: "the number of faces around it has to be 4, 8, 12 and so on".into(), hint: "so both ends can be closed with four-sided faces".into() }); }
        let mut c = Self::default();
        let at = |i: usize, j: usize| ((j * n) + i % n) as u32;
        // So that both ends are the same on both sides of the middle, and four faces look to the four sides.
        let turn = if n == 4 { 0.5 } else { 0.0 };
        for j in 0..=m { for i in 0..n { let a = TAU * (i as f64 + turn) / n as f64; c.points.push(Vec3::new(a.cos(), a.sin(), j as f64 / m as f64)); } }
        for j in 0..m { for i in 0..n { c.faces.push(vec![at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]); } }
        c.cover(&(0..n).map(|i| at(i, m)).collect::<Vec<_>>());
        c.cover(&(0..n).rev().map(|i| at(i, 0)).collect::<Vec<_>>());
        c.fit(Vec3::new(d, d, h))?;
        Ok(c)
    }
    /// Lying flat. `d` is from the middle of the tube to the middle of the tube, `t` how thick that is.
    pub fn ring(d: f64, t: f64, n: usize, m: usize) -> Done<Self> {
        whole("the diameter", d)?;
        whole("the thickness", t)?;
        if t >= d { return Err(Trouble { why: "the ring is so thick that it has no hole".into(), hint: "make the thickness smaller than the diameter".into() }); }
        count("the number of faces around it", n, 3)?;
        count("the number of faces around the tube", m, 3)?;
        let mut c = Self::default();
        for i in 0..n { for j in 0..m {
            let ((s, k), (v, u)) = ((TAU * i as f64 / n as f64).sin_cos(), (TAU * (j as f64 + 0.5) / m as f64).sin_cos());
            let r = 0.5 * d + 0.5 * t * u;
            c.points.push(Vec3::new(r * k, r * s, 0.5 * t * v));
            let at = |i: usize, j: usize| ((i % n) * m + j % m) as u32;
            c.faces.push(vec![at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        } }
        c.hug(&|p| { let m = Vec3::new(p.x, p.y, 0.0).normalized().unwrap_or(Vec3::X) * (0.5 * d); m + (p - m).normalized().unwrap_or(Vec3::Z) * (0.5 * t) })?;
        Ok(c)
    }
    /// A flat piece, open all around.
    pub fn sheet(w: f64, d: f64, n: [usize; 2]) -> Done<Self> {
        whole("the width", w)?;
        whole("the depth", d)?;
        for k in n { count("the number of faces along a side", k, 1)?; }
        let mut c = Self::default();
        for j in 0..=n[1] { for i in 0..=n[0] { c.points.push(Vec3::new(w * (i as f64 / n[0] as f64 - 0.5), d * (j as f64 / n[1] as f64 - 0.5), 0.0)); } }
        let at = |i: usize, j: usize| (j * (n[0] + 1) + i) as u32;
        for j in 0..n[1] { for i in 0..n[0] { c.faces.push(vec![at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]); } }
        Ok(c)
    }
    /// A closed run of points in a plane as a flat piece, or `up` thick. The soft rim runs through the points.
    pub fn outline(run: &[Vec3], up: Option<Vec3>) -> Done<Self> {
        if run.len() < 3 { return Err(Trouble { why: "the outline has fewer than three points".into(), hint: "draw a closed shape".into() }); }
        let mut c = Self { points: run.to_vec(), ..Self::default() };
        c.cover(&(0..run.len() as u32).collect::<Vec<_>>());
        if let Some(up) = up {
            let all: Vec<usize> = (0..c.faces.len()).collect();
            if c.faces.iter().enumerate().fold(Vec3::ZERO, |s, (f, _)| s + c.look(f)).dot(up) < 0.0 { c.flip(); }
            c.pull(&all, crate::cage::Way::By(up))?;
        }
        c.check()?;
        Ok(c)
    }
}
