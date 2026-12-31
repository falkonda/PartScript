//! Moves some faces of a solid, each by the same distance along its own normals, while all others stay on their surfaces and
//! follow with their edges. Rounds between a moved face and one that stays go along and keep their radius: where the ball that
//! made them rolls now is worked out from the faces they touch.
use super::*;
use crate::heal::New;

/// How a face goes.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Goes {
    Stays,
    /// Along its own normals.
    Out(f64),
    /// As a whole, and a ring round its axis also grows by so much.
    Along(Vec3, f64),
}

/// The faces that move, with their new surfaces.
pub struct Pushed { net: Net, goes: Vec<Goes>, d: Vec<f64> }

const TAKE: &str = "a chosen face goes over smoothly into others that cannot follow";

/// Away from the axis of a surface at `p`.
pub fn away(a: &Axes, p: Vec3) -> Vec3 { let q = p - a.o; let r = q - a.z * q.dot(a.z); r.normalized().unwrap_or(Vec3::ZERO) }

impl Pushed {
    pub fn of(b: &Body, faces: &[usize], d: f64) -> Res<Self> {
        let n = b.parts.faces.len();
        let mut goes = vec![Goes::Stays; n];
        for f in faces { *goes.get_mut(*f).because("internal error: no such face")? = Goes::Out(d); }
        let far: Vec<f64> = goes.iter().map(|g| if *g == Goes::Stays { 0.0 } else { d }).collect();
        let mut s = Self { net: Net::of(b, &far, &[])?, goes, d: far };
        s.rounds()?;
        // With rounds that go along, all moved faces get their new surfaces at once, as for a draft.
        if s.goes.iter().any(|g| matches!(g, Goes::Along(..))) {
            for i in 0..n { if let Some(new) = s.surface(i)? { let f = &mut s.net.f[i]; if let Goes::Along(t, wider) = s.goes[i] { f.ride = Some((t, wider, f.surf.at)); } f.surf = Surf::of(&Builder.make_face(Some(new), 1e-7))?; f.d = 0.0; f.tilted = true; } }
            s.fits(b)?;
        }
        Ok(s)
    }

    /// The new surface of a face that moves; none for a free-form one.
    fn surface(&self, i: usize) -> Res<Option<HSurface>> {
        let f = &self.net.f[i];
        Ok(match (self.goes[i], f.surf.kind) {
            (Goes::Stays, _) => None,
            (Goes::Out(_), SurfKind::Other) => return Err(KernelError::unsupported("a free-form face beside rounds cannot be moved").hint("move it before rounding its edges")),
            (Goes::Out(_), _) => { if self.net.used_up(i) { return Err(KernelError::failed("a face is used up")); } Some(f.moved()?) }
            (Goes::Along(t, wider), kind) => {
                let kind = if let SurfKind::Torus { major, minor } = kind { if major + wider < TINY { return Err(KernelError::failed("a round is used up")); } SurfKind::Torus { major: major + wider, minor } } else { kind };
                Some(elementary(kind, &Axes { o: f.surf.at.o + t, ..f.surf.at })?)
            }
        })
    }

    /// How far a face goes along `n` at the place `p`.
    fn far(&self, i: usize, p: Vec3, n: Vec3) -> f64 { match self.goes[i] { Goes::Stays => 0.0, Goes::Out(d) => d, Goes::Along(t, wider) => (t + away(&self.net.f[i].surf.at, p) * wider).dot(n) } }

    /// Edges over which two faces go on smoothly: which ones, with places and normals along it.
    fn seams(&self) -> Vec<([usize; 2], Vec<(Vec3, Vec3)>)> {
        self.net.uses().iter().enumerate().filter_map(|(e, u)| {
            let (x, [(f, _), (g, _)]) = (&self.net.e[e], &u[..]) else { return None };
            if f == g || !x.smooth || x.sort != Sort::Real { return None; }
            let c = x.curve.as_ref()?;
            Some(([*f, *g], (0..=8).map(|i| { let s = i as f64 / 8.0; let p = c.d0(c.a + (c.b - c.a) * s); (p, self.net.way_out(*f, e, s, p)) }).collect()))
        }).collect()
    }

    /// Whether a round lies along this edge, or only ends there and goes on into the next one.
    fn lengthwise(&self, i: usize, at: &[(Vec3, Vec3)]) -> bool {
        let a = &self.net.f[i].surf.at;
        let high = |p: Vec3| (p - a.o).dot(a.z);
        match self.net.f[i].surf.kind {
            SurfKind::Cylinder { .. } => at.iter().all(|q| q.1.cross(at[0].1).norm() < 1e-6),
            SurfKind::Torus { .. } => { let wide = |p: Vec3| ((p - a.o) - a.z * high(p)).norm(); at.iter().all(|q| (high(q.0) - high(at[0].0)).abs() < 1e-6 && (wide(q.0) - wide(at[0].0)).abs() < 1e-6) }
            _ => true,
        }
    }

    /// Finds the rounds that have to go along, and how.
    fn rounds(&mut self) -> Res<()> {
        let seams = self.seams();
        let stuck = || KernelError::failed(TAKE).hint("choose those as well, or move the face before rounding its edges");
        for _ in 0..=self.goes.len() {
            // those that no longer meet their neighbour, rounds along edges first and corners after them
            let mut torn: Vec<(u8, usize)> = vec![];
            for ([f, g], at) in &seams {
                if at.iter().all(|(p, n)| (self.far(*f, *p, *n) - self.far(*g, *p, *n)).abs() < 1e-9) { continue; }
                for i in [*f, *g] {
                    if self.goes[i] != Goes::Stays { continue; }
                    let rank = match self.net.f[i].surf.kind { SurfKind::Cylinder { .. } | SurfKind::Torus { .. } if self.lengthwise(i, at) => 0, SurfKind::Sphere { .. } => 1, _ => 2 };
                    torn.push((rank, i));
                }
                if self.goes[*f] != Goes::Stays && self.goes[*g] != Goes::Stays { return Err(stuck()); }
            }
            let Some((rank, i)) = torn.into_iter().min() else { return Ok(()) };
            if rank == 2 { return Err(stuck()); }
            let ring = matches!(self.net.f[i].surf.kind, SurfKind::Torus { .. });
            let a = self.net.f[i].surf.at;
            let mut rows: Vec<([f64; 4], f64)> = vec![];
            for ([f, g], at) in &seams {
                let o = if *f == i { *g } else if *g == i { *f } else { continue };
                if !self.lengthwise(i, at) { continue; }
                for (p, n) in at { rows.push(([n.x, n.y, n.z, if ring { away(&a, *p).dot(*n) } else { 0.0 }], self.far(o, *p, *n))); }
            }
            let x = least(&rows).because(TAKE)?;
            if rows.iter().any(|(r, s)| (r.iter().zip(&x).map(|(a, b)| a * b).sum::<f64>() - s).abs() > 1e-9) { return Err(stuck()); }
            self.goes[i] = Goes::Along(Vec3::new(x[0], x[1], x[2]), x[3]);
        }
        Err(stuck())
    }

    /// Whether the rounds touch their neighbours in the new places too: beside a curved face the way there is only right to begin with.
    fn fits(&self, b: &Body) -> Res<()> {
        let old = Net::of(b, &vec![0.0; self.goes.len()], &[])?;
        for ([f, g], at) in (Self { net: old.clone(), goes: self.goes.clone(), d: vec![] }).seams() {
            for (i, o) in [(f, g), (g, f)] {
                let Goes::Along(t, wider) = self.goes[i] else { continue };
                for (p, _) in &at {
                    let q = *p + t + away(&old.f[i].surf.at, *p) * wider;
                    if self.net.height(o, q, Vec2::ZERO).0.abs() > 1e-7 { return Err(KernelError::failed("a round would lose touch with a face beside it").hint("choose the round as well, or move the face before rounding its edges")); }
                }
            }
        }
        Ok(())
    }

    /// Which faces get another surface.
    pub fn stirred(&self) -> Vec<bool> { self.goes.iter().map(|g| *g != Goes::Stays).collect() }

    /// All moved faces as surfaces without an end, for a body whose faces no longer meet the way they did.
    pub fn news(&self) -> Res<Vec<New>> {
        let along = self.net.f.iter().any(|f| f.tilted);
        (0..self.goes.len()).filter(|i| self.goes[*i] != Goes::Stays).map(|i| {
            let f = &self.net.f[i];
            if matches!(f.surf.kind, SurfKind::Other) { return Err(KernelError::unsupported("a free-form face cannot be moved out of its outline")); }
            let s = if along { elementary(f.surf.kind, &f.surf.at)? } else { if self.net.used_up(i) { return Err(KernelError::failed("a face is used up")); } f.moved()? };
            Ok(New { face: Builder.make_face(Some(s), 1e-7), like: Some(i) })
        }).collect()
    }

    /// The body with its faces moved, as long as they still meet the way they did.
    pub fn body(&self, b: &Body, by: u32) -> Res<Body> {
        debug_assert_eq!(self.d.len(), self.net.f.len());
        let mut m = Moved::of(b, self.net.clone()).map_err(stopped)?;
        let own = self.stirred();
        for (f, s) in m.net.f.iter_mut().zip(&own) { f.tilted = *s; }
        let new = m.body(b, Some(by))?;
        // the faces beside a moved one reach further than before
        let mut near = own.clone();
        for u in m.old.uses() { if let [(f, _), (g, _)] = u[..] && (own[f] || own[g]) { (near[f], near[g]) = (true, true); } }
        match crate::tilt::touching(b, &new, &m, &near)? { Some(p) => Err(KernelError::failed(format!("faces would run into each other near {p}"))), None => Ok(new) }
    }
}

/// What fits all rows best, and of all such answers the shortest.
fn least(rows: &[([f64; 4], f64)]) -> Option<[f64; 4]> {
    let mut x = [0.0; 4];
    // the second time takes away what the small pull towards zero has changed
    for _ in 0..3 {
        let mut m = [[0.0; 5]; 4];
        for (r, s) in rows {
            let miss = s - r.iter().zip(&x).map(|(a, b)| a * b).sum::<f64>();
            for i in 0..4 { for k in 0..4 { m[i][k] += r[i] * r[k]; } m[i][4] += r[i] * miss; }
        }
        for (i, r) in m.iter_mut().enumerate() { r[i] += 1e-9 * rows.len() as f64; }
        for i in 0..4 {
            let p = (i..4).max_by(|a, b| m[*a][i].abs().total_cmp(&m[*b][i].abs()))?;
            m.swap(i, p);
            if !(m[i][i].abs() > 0.0) { return None; }
            for k in 0..4 { if k != i { let q = m[k][i] / m[i][i]; for c in i..5 { m[k][c] -= q * m[i][c]; } } }
        }
        for i in 0..4 { x[i] += m[i][4] / m[i][i]; }
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}
