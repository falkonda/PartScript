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
pub struct Pushed { net: Net, goes: Vec<Goes>, d: Vec<f64>, /// How far along its own normals a round goes that may still go along, or does: its radius changes by that.
    give: Vec<f64>, /// Whether a round may get any radius that fits.
    free: bool }

/// Two faces that go over into each other smoothly and cannot do so after the move.
pub struct Rift(pub [usize; 2]);

/// A body whose faces each move by a distance of their own: as it is, and with the rounds between them in their new places.
pub struct Steered { pub old: Net, pub net: Net }

fn stuck() -> KernelError { KernelError::failed("a chosen face goes over smoothly into others that cannot follow").hint("choose those as well, or move the face before rounding its edges") }

/// Away from the axis of a surface at `p`.
pub fn away(a: &Axes, p: Vec3) -> Vec3 { let q = p - a.o; let r = q - a.z * q.dot(a.z); r.normalized().unwrap_or(Vec3::ZERO) }

impl Pushed {
    pub fn of(b: &Body, faces: &[usize], d: f64) -> Res<Self> {
        let n = b.parts.faces.len();
        let mut goes = vec![Goes::Stays; n];
        for f in faces { *goes.get_mut(*f).because("internal error: no such face")? = Goes::Out(d); }
        let far: Vec<f64> = goes.iter().map(|g| if *g == Goes::Stays { 0.0 } else { d }).collect();
        let mut s = Self { net: Net::of(b, &far, &[])?, goes, d: far, give: vec![0.0; n], free: false };
        s.rounds().map_err(|_| stuck())?;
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
    fn far(&self, i: usize, p: Vec3, n: Vec3) -> f64 { match self.goes[i] { Goes::Stays => self.give[i], Goes::Out(d) => d, Goes::Along(t, wider) => (t + away(&self.net.f[i].surf.at, p) * wider).dot(n) + self.give[i] } }

    /// Edges over which two faces go on smoothly: which ones, with places and normals along it.
    fn seams(&self) -> Vec<([usize; 2], Vec<(Vec3, Vec3)>)> {
        self.net.uses().iter().enumerate().filter_map(|(e, u)| {
            let (x, [(f, _), (g, _)]) = (&self.net.e[e], &u[..]) else { return None };
            if f == g || !x.smooth || x.sort != Sort::Real || self.net.f[*f].open || self.net.f[*g].open { return None; }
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
    fn rounds(&mut self) -> Result<(), Rift> {
        let seams = self.seams();
        for _ in 0..=self.goes.len() {
            // those that no longer meet their neighbour, rounds along straight edges first, those of round ones, which may lie beside them, and corners after them
            let mut torn: Vec<(u8, usize, usize)> = vec![];
            for ([f, g], at) in &seams {
                if at.iter().all(|(p, n)| (self.far(*f, *p, *n) - self.far(*g, *p, *n)).abs() < 1e-9) { continue; }
                for (i, o) in [(*f, *g), (*g, *f)] {
                    if self.goes[i] != Goes::Stays { continue; }
                    let rank = match self.net.f[i].surf.kind { SurfKind::Cylinder { .. } if self.lengthwise(i, at) => 0, SurfKind::Torus { .. } if self.lengthwise(i, at) => 1, SurfKind::Sphere { .. } => 2, _ => 3 };
                    torn.push((rank, i, o));
                }
                if self.goes[*f] != Goes::Stays && self.goes[*g] != Goes::Stays { note("rift", &(f, g, self.goes[*f], self.goes[*g], self.give[*f], self.give[*g], at[0], at[8])); return Err(Rift([*f, *g])); }
            }
            let Some((rank, i, o)) = torn.into_iter().min() else { return Ok(()) };
            if rank == 3 { return Err(Rift([i, o])); }
            let ring = matches!(self.net.f[i].surf.kind, SurfKind::Torus { .. });
            let a = self.net.f[i].surf.at;
            let mut rows: Vec<([f64; 5], f64)> = vec![];
            for ([f, g], at) in &seams {
                let o = if *f == i { *g } else if *g == i { *f } else { continue };
                if !self.lengthwise(i, at) { continue; }
                for (p, n) in at { rows.push(([n.x, n.y, n.z, if ring { away(&a, *p).dot(*n) } else { 0.0 }, 0.0], self.far(o, *p, *n) - self.give[i])); }
            }
            let fits = |rows: &[([f64; 5], f64)]| least(rows).filter(|x| rows.iter().all(|(r, s)| (r.iter().zip(x).map(|(a, b)| a * b).sum::<f64>() - s).abs() < 1e-9));
            let x = fits(&rows).or_else(|| if self.free { rows.iter_mut().for_each(|r| r.0[4] = 1.0); fits(&rows) } else { None }).ok_or_else(|| { note("no place for a round", &(i, o, self.give[i], &rows)); Rift([i, o]) })?;
            self.give[i] += x[4];
            self.goes[i] = Goes::Along(Vec3::new(x[0], x[1], x[2]), x[3]);
        }
        Err(Rift([0, 0]))
    }

    /// Whether the rounds touch their neighbours in the new places too: beside a curved face the way there is only right to begin with.
    fn fits(&self, b: &Body) -> Res<()> {
        let old = Net::of(b, &vec![0.0; self.goes.len()], &[])?;
        if self.parted(&old).is_some() { return Err(KernelError::failed("a round would lose touch with a face beside it").hint("choose the round as well, or move the face before rounding its edges")); }
        Ok(())
    }

    fn parted(&self, old: &Net) -> Option<Rift> {
        let first = Self { net: old.clone(), goes: self.goes.clone(), d: vec![], give: self.give.clone(), free: false };
        for ([f, g], at) in first.seams() {
            for (i, o) in [(f, g), (g, f)] {
                let Goes::Along(t, wider) = self.goes[i] else { continue };
                if self.net.used_up(i) || self.net.used_up(o) { continue; }
                // Where two go along end to end one slides along itself, and the way there said already that they fit.
                if matches!(self.goes[o], Goes::Along(..)) && !(first.lengthwise(i, &at) && first.lengthwise(o, &at)) { continue; }
                for (p, n) in &at {
                    let q = *p + t + away(&old.f[i].surf.at, *p) * wider + *n * self.give[i];
                    if (self.net.height(o, q, Vec2::ZERO).0 - self.net.f[o].d).abs() > 1e-7 { note("a round lost touch", &(i, o)); return Some(Rift([i, o])); }
                }
            }
        }
        None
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

impl Steered {
    /// Each face goes by its `d` along its normals, whatever `open` faces do. A round that nobody chose and that lies between faces which
    /// go differently gets the smaller one of the two radii that they ask for: then it ends before the flat walls begin. In a
    /// corner of three rounds that may leave too little; a `roomy` one has the larger radius, and some of the thinner wall gets thicker.
    pub fn of(net: &Net, d: &[f64], chosen: &[bool], roomy: bool) -> Res<Result<Self, Rift>> {
        let mut old = net.clone();
        for (f, d) in old.f.iter_mut().zip(d) { f.d = *d; }
        if d.iter().zip(&old.f).filter(|x| !x.1.open).all(|x| x.0 == &d[old.f.iter().position(|f| !f.open).unwrap_or(0)]) { return Ok(Ok(Self { net: old.clone(), old })); }
        let mut s = Pushed { net: old.clone(), goes: d.iter().map(|d| Goes::Out(*d)).collect(), d: d.to_vec(), give: d.to_vec(), free: true };
        let slim = s.yielding(chosen, roomy);
        if let Err(r) = s.rounds() { return Ok(Err(r)); }
        // The wall at an opening with a rounded edge is cut straight through: there a round cannot give way.
        let lip = |i: usize| s.net.uses().iter().zip(&s.net.e).any(|(u, e)| e.smooth && u.iter().any(|x| x.0 == i) && u.iter().any(|x| s.net.f[x.0].open));
        if (0..d.len()).any(|i| matches!(s.goes[i], Goes::Along(..)) && lip(i)) { return Err(KernelError::failed("walls of different thickness meet at an opening with rounded edges").hint("round the edges of the opening after the shell, or make the walls beside it equal")); }
        for i in 0..d.len() {
            if s.goes[i] == Goes::Stays || matches!(s.goes[i], Goes::Along(..)) { (old.f[i].d, s.net.f[i].d) = (slim[i], s.give[i]); }
            // a round that is used up becomes an edge wherever it would be
            if s.net.used_up(i) { continue; }
            if let Goes::Along(t, wider) = s.goes[i] {
                let at = s.net.f[i].surf.at;
                let new = s.surface(i)?.because(WHAT)?;
                let f = &mut s.net.f[i];
                f.ride = Some((t, wider, at));
                f.surf = Surf::of(&Builder.make_face(Some(new), 1e-7))?;
            }
        }
        if let Some(r) = s.parted(&old) { return Ok(Err(r)); }
        Ok(Ok(Self { old, net: s.net }))
    }
}

impl Pushed {
    /// Lets rounds go along that lie between other faces, and finds out by how much their radius changes. Gives back how thin the wall
    /// at each of them may become.
    fn yielding(&mut self, chosen: &[bool], roomy: bool) -> Vec<f64> {
        let seams: Vec<([usize; 2], [bool; 2])> = self.seams().into_iter().map(|(f, at)| (f, f.map(|i| self.lengthwise(i, &at)))).collect();
        let n = self.goes.len();
        let round: Vec<bool> = (0..n).map(|i| !chosen[i] && matches!(self.net.f[i].surf.kind, SurfKind::Cylinder { .. } | SurfKind::Torus { .. } | SurfKind::Sphere { .. }) && seams.iter().any(|(f, l)| (0..2).any(|k| f[k] == i && l[k]))).collect();
        let ball = |i: usize| matches!(self.net.f[i].surf.kind, SurfKind::Sphere { .. });
        let side: Vec<f64> = self.net.f.iter().map(|f| f.side).collect();
        // what makes the radius smallest or largest, and the thinnest wall
        let mut give: Vec<Option<(f64, f64)>> = (0..n).map(|i| (!round[i]).then_some((self.give[i], self.give[i]))).collect();
        for _ in 0..n {
            let was = give.clone();
            for (f, l) in &seams {
                for (k, o) in [(0, 1), (1, 0)] {
                    let (i, j) = (f[k], f[o]);
                    // Beside a wall, or end to end with another round.
                    if !round[i] || !(l[k] || round[j] && (!l[o] || ball(j))) { continue; }
                    let Some(y) = give[j] else { continue };
                    give[i] = Some(give[i].map_or(y, |x| (if (side[i] * y.0 < side[i] * x.0) != roomy { y.0 } else { x.0 }, if y.1.abs() < x.1.abs() { y.1 } else { x.1 })));
                }
            }
            if give == was { break; }
        }
        for i in (0..n).filter(|i| round[*i]) { if let Some(g) = give[i] { (self.give[i], self.goes[i]) = (g.0, Goes::Stays); } }
        give.iter().zip(&self.give).map(|(g, d)| g.map_or(*d, |g| g.1)).collect()
    }
}

/// What fits all rows best, and of all such answers the shortest.
fn least(rows: &[([f64; 5], f64)]) -> Option<[f64; 5]> {
    const N: usize = 5;
    let mut x = [0.0; N];
    // the second time takes away what the small pull towards zero has changed
    for _ in 0..3 {
        let mut m = [[0.0; N + 1]; N];
        for (r, s) in rows {
            let miss = s - r.iter().zip(&x).map(|(a, b)| a * b).sum::<f64>();
            for i in 0..N { for k in 0..N { m[i][k] += r[i] * r[k]; } m[i][N] += r[i] * miss; }
        }
        for (i, r) in m.iter_mut().enumerate() { r[i] += 1e-9 * rows.len() as f64; }
        for i in 0..N {
            let p = (i..N).max_by(|a, b| m[*a][i].abs().total_cmp(&m[*b][i].abs()))?;
            m.swap(i, p);
            if !(m[i][i].abs() > 0.0) { return None; }
            for k in 0..N { if k != i { let q = m[k][i] / m[i][i]; for c in i..=N { m[k][c] -= q * m[i][c]; } } }
        }
        for i in 0..N { x[i] += m[i][N] / m[i][i]; }
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}
