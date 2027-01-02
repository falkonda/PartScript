//! Hollows a body: every face gets a wall of its own thickness, inwards, outwards or to both sides, and rims close the walls around
//! the openings.
//!
//! Where faces with different walls go over into each other by a round, the round on the other side gets the smaller one of the two
//! radii that the walls ask for, and moves to where it touches both. So each wall is as thick as asked as far as its flat part goes.
//! What goes over smoothly in another way gets one wall.
use super::push::{Rift, Steered};
use super::*;
use kern_script::kernel::{Wall, Walls};

/// The walls of `w`, and what was done with them that nobody asked for.
pub fn hollow(cx: &Ctx, b: &Body, w: &Walls) -> Res<(Body, Vec<String>)> {
    // Old edges may get a place on new faces: work on a copy.
    let copy = occt_brepbuilder2::modifier::Copy::new(&b.shape, false).because(WHAT)?.shape().because(WHAT)?.clone();
    let parts = Parts::of(&copy);
    if parts.faces.len() != b.parts.faces.len() || parts.edges.len() != b.parts.edges.len() { return Err(KernelError::failed(WHAT)); }
    let b = &Body::new(copy, parts, b.face_tags.clone(), b.edge_tags.clone());
    let open: Vec<bool> = (0..b.parts.faces.len()).map(|i| w.open.contains(&i)).collect();
    let mut said = vec![];
    let (walls, [inn, out]) = sides(b, w, &mut said)?;
    let (any_in, any_out) = (walls.iter().zip(&open).any(|(w, o)| !o && w.inside > 0.0), walls.iter().zip(&open).any(|(w, o)| !o && w.outside > 0.0));
    if walls.iter().zip(&open).any(|(w, o)| !o && !(w.inside + w.outside > TINY)) { return Err(KernelError::failed("a wall without any thickness").hint("open this face instead")); }
    let made = |on: bool, (ways, lost): Ways| -> Res<Option<Moved>> {
        if !on { return Ok(None); }
        let one = |s: Steered| -> Res<Option<Moved>> {
            let m = Moved::with(b, s.old, s.net).map_err(stopped)?;
            match m.crowded(b)? { Some(p) => Err(KernelError::failed(format!("the walls would meet near {}", say(p)))), None => Ok(Some(m)) }
        };
        let mut why = lost;
        for s in ways { match one(s) { Err(e) if why.is_none() => why = Some(e), Err(_) => {} r => return r } }
        Err(why.unwrap_or_else(|| KernelError::failed(WHAT)))
    };
    let (inn, out) = (made(any_in, inn)?, made(any_out, out)?);
    let own: Tags = smallvec![cx.feature];
    let (mut faces, mut edges): (Vec<(Shape, Tags)>, Vec<(Edge, Tags)>) = (vec![], vec![]);
    // The outer skin keeps the names of the faces, the inner one belongs to this step.
    let mut skin = |m: &Option<Moved>, inner: bool| {
        let way = |turned: bool| if turned != inner { Orientation::Reversed } else { Orientation::Forward };
        match m {
            Some(m) => for (i, f) in m.faces.iter().enumerate() { if let Some(f) = f && !open[i] { faces.push((f.oriented(way(m.net.f[i].turned)).into_shape(), if inner { own.clone() } else { b.face_tags[i].clone() })); } }
            None => for (i, f) in b.parts.faces.iter().enumerate() { if !open[i] { faces.push((f.oriented(way(f.as_shape().orientation() == Orientation::Reversed)).into_shape(), if inner { own.clone() } else { b.face_tags[i].clone() })); } }
        }
    };
    skin(&out, false);
    skin(&inn, true);
    edges.extend(b.parts.edges.iter().zip(&b.edge_tags).map(|(e, t)| (e.edge.clone(), if out.is_none() { t.clone() } else { own.clone() })));
    let known = b.parts.edge_index();
    for (m, outer) in [(&out, true), (&inn, false)] {
        let Some(m) = m else { continue };
        edges.extend(m.edges.iter().zip(&m.net.e).filter_map(|(x, e)| Some((x.as_ref()?, e))).filter(|(x, _)| known.get(x.edge.as_shape()).is_none()).map(|(x, e)| (x.edge.clone(), if outer { e.tags.clone() } else { own.clone() })));
        let mut r = Rims { m, b, old: &m.old, outer, ties: HashMap::new(), faces: vec![] };
        for f in w.open { r.around(*f)?; }
        faces.extend(r.faces.into_iter().map(|f| (f, own.clone())));
        edges.extend(r.ties.into_values().map(|e| (e, own.clone())));
    }
    Ok((solid(faces, edges)?, said))
}

/// Ways to move one side of the walls, the best first, and why an even better one had to be left out.
type Ways = (Vec<Steered>, Option<KernelError>);

/// How thick each wall becomes, and the ways to move both sides of them, those of the inner one first, the best way first.
fn sides(b: &Body, w: &Walls, said: &mut Vec<String>) -> Res<(Vec<Wall>, [Ways; 2])> {
    let n = b.parts.faces.len();
    // Which of the chosen walls a face has; none for the one of all others.
    let mut of: Vec<Option<usize>> = vec![None; n];
    for (k, (f, _)) in w.own.iter().enumerate() { *of.get_mut(*f).because("internal error: no such face")? = Some(k); }
    let first = of.clone();
    let chosen: Vec<bool> = first.iter().map(|k| k.is_some()).collect();
    let net = Net::of(b, &vec![0.0; n], w.open)?;
    for _ in 0..=n {
        let each: Vec<Wall> = of.iter().enumerate().map(|(i, k)| if w.open.contains(&i) { Wall::default() } else { k.map_or(w.wall, |k| w.own[k].1) }).collect();
        let side = |s: f64, d: fn(&Wall) -> f64| -> Res<Result<Ways, Rift>> {
            let d: Vec<f64> = each.iter().map(|w| s * d(w)).collect();
            let (mut ways, mut rift, mut why) = (vec![], None, None);
            for roomy in [false, true] {
                if roomy && of.iter().all(|k| k.is_none()) { break; }
                match Steered::of(&net, &d, &chosen, roomy) { Ok(Ok(s)) => ways.push(s), Ok(Err(r)) => { rift.get_or_insert(r); } Err(e) => { why.get_or_insert(e); } }
            }
            match (ways.is_empty(), rift, why) { (false, _, e) => Ok(Ok((ways, e))), (_, Some(r), _) => Ok(Err(r)), (_, _, Some(e)) => Err(e), _ => Err(KernelError::failed(WHAT)) }
        };
        let (x, y) = match (side(-1.0, |w| w.inside)?, side(1.0, |w| w.outside)?) { (Ok(x), Ok(y)) => (x, y), (Err(Rift([f, g])), _) | (_, Err(Rift([f, g]))) => {
            let at = |f: usize| b.faces().map(|i| say(i[f].mid)).unwrap_or_default();
            match (of[f], of[g]) {
                (Some(k), None) => of[g] = Some(k),
                (None, Some(k)) => of[f] = Some(k),
                (Some(a), Some(c)) if w.own[a].1 != w.own[c].1 => return Err(KernelError::failed(format!("the faces at {} and {} go over into each other smoothly, so they need the same wall", at(f), at(g))).hint("give both the same thickness")),
                _ => return Err(KernelError::failed(format!("the round at {} has no place between walls of this thickness", at(f))).hint("round the edges after the shell")),
            }
            continue;
        } };
        let more = of.iter().zip(&first).filter(|(a, b)| a != b).count();
        if more > 0 { said.push(format!("{} got the wall of a chosen one too, because {} without an edge", if more == 1 { "1 more face".into() } else { format!("{more} more faces") }, if more == 1 { "it goes on from there" } else { "they go on from there" })); }
        return Ok((each, [x, y]));
    }
    Err(KernelError::failed(WHAT))
}

/// The faces that close the wall around an opening.
struct Rims<'a> { m: &'a Moved, b: &'a Body, old: &'a Net, /// The moved faces are the outer ones.
    outer: bool, /// Edges from old to new corners, by old and new corner.
    ties: HashMap<(usize, usize), Edge>, faces: Vec<Shape> }

impl<'a> Rims<'a> {
    fn old_edge(&self, e: usize) -> Res<&'a Edge> { Ok(&self.b.parts.edges[self.old.e[e].old.because("an opening has a seam")?].edge) }

    fn old_corner(&self, v: usize) -> Res<Vertex> {
        for (i, e) in self.old.e.iter().enumerate() { if e.old.is_some() && (e.a == v || e.b == v) { let (a, b) = top_exp::vertices(self.old_edge(i)?, false); return Ok(if e.a == v { a } else { b }); } }
        Err(KernelError::failed("an opening has a loose corner"))
    }

    /// The edge from an old corner to its new place.
    fn tie(&mut self, v: usize) -> Res<Edge> {
        let r = self.m.net.root(v);
        if let Some(e) = self.ties.get(&(v, r)) { return Ok(e.clone()); }
        let (a, b) = (self.old_corner(v)?, self.m.corners[r].clone().because("an opening has lost a corner")?);
        let (p, q) = (self.old.v[v].0, self.m.q[r]);
        let e = profile::edge(profile::line(p, q)?, &a, &b, 0.0, p.dist(q))?;
        self.ties.insert((v, r), e.clone());
        Ok(e)
    }

    fn around(&mut self, f: usize) -> Res<()> {
        let uses = self.old.uses();
        let loops = self.old.f[f].loops.clone();
        if loops.len() != self.m.net.f[f].loops.len() { return Err(KernelError::failed("something that stands in an opening would come loose")); }
        for l in loops {
            let new = self.m.net.f[f].loops.iter().find(|n| n.id == l.id).because("an opening has lost an outline")?.run.clone();
            let kept = new.iter().all(|(e, _)| self.m.edges[*e].as_ref().is_some_and(|m| self.b.parts.edges.iter().any(|x| x.edge.as_shape().is_same(m.edge.as_shape()))));
            if kept { continue; }
            let wide: Vec<bool> = l.run.iter().map(|(e, _)| uses[*e].iter().any(|u| u.0 != f && self.old.f[u.0].open)).collect();
            // A round at the opening that is thicker than the wall.
            let soft: Vec<bool> = l.run.iter().map(|(e, _)| self.old.e[*e].smooth && new.iter().any(|n| n.0 == *e)).collect();
            if soft.iter().all(|s| *s) { if wide.contains(&true) { return Err(KernelError::failed("two openings go over into each other")); } self.straight(f, &l.run)?; continue; }
            if soft.contains(&true) { return Err(KernelError::unsupported("an opening has both rounded and sharp edges").hint("round all edges of the opening or none")); }
            let (made, was): (&Moved, &Net) = (self.m, self.old);
            let kept_edges = &self.b.parts.edges;
            let old = |r: &Turned| -> Res<Edge> { Ok(turned(&kept_edges[was.e[r.0].old.because("an opening has a seam")?].edge, r.1)) };
            let fresh = |r: &Turned| -> Res<Edge> { Ok(turned(&made.edges[r.0].as_ref().because("an opening has lost an edge")?.edge, !r.1)) };
            if !wide.contains(&true) {
                let (a, b) = (l.run.iter().map(old).collect::<Res<Vec<_>>>()?, new.iter().rev().map(fresh).collect::<Res<Vec<_>>>()?);
                self.flat(f, if l.outer != self.outer { vec![a, b] } else { vec![b, a] })?;
                continue;
            }
            if !matches!(self.old.f[f].surf.kind, SurfKind::Plane) { return Err(KernelError::unsupported("openings side by side must be flat").hint("open them one after the other")); }
            // Between two neighbouring openings the wall ends in a band along the remaining edges.
            let n = l.run.len();
            for i in (0..n).filter(|i| !wide[*i] && wide[(i + n - 1) % n]) {
                let len = (0..n).take_while(|k| !wide[(i + k) % n]).count();
                let part: Vec<Turned> = (0..len).map(|k| l.run[(i + k) % n]).collect();
                let (before, after) = (l.run[(i + n - 1) % n].0, l.run[(i + len) % n].0);
                let (Some(x), Some(_)) = (new.iter().position(|r| r.0 == before), new.iter().position(|r| r.0 == after)) else { return Err(KernelError::failed("the edge between two openings is used up")) };
                let inner: Vec<Turned> = (1..new.len()).map(|k| new[(x + k) % new.len()]).take_while(|r| r.0 != after).collect();
                let end = |r: &Turned, last: bool| { let e = &self.old.e[r.0]; if r.1 != last { e.b } else { e.a } };
                let (v, w) = (end(&part[0], false), end(&part[len - 1], true));
                let mut e: Vec<Edge> = part.iter().map(old).collect::<Res<_>>()?;
                let back: Vec<Edge> = inner.iter().rev().map(fresh).collect::<Res<_>>()?;
                e.push(self.tie(w)?);
                e.extend(back);
                e.push(turned(&self.tie(v)?, true));
                self.flat(f, vec![e])?;
            }
        }
        Ok(())
    }

    /// A rim in the surface of the opening.
    fn flat(&mut self, f: usize, wires: Vec<Vec<Edge>>) -> Res<()> {
        let (s, l) = bt::surface(&self.b.parts.faces[f]);
        let face = Builder.make_face_loc(s, &l, 1e-7);
        for w in wires {
            let w = profile::close(&if self.outer { w.iter().rev().map(|e| turned(e, e.as_shape().orientation() != Orientation::Reversed)).collect() } else { w })?;
            Builder.add(face.as_shape(), w.as_shape()).because(WHAT)?;
        }
        self.faces.push(face.oriented(if self.old.f[f].turned { Orientation::Reversed } else { Orientation::Forward }).into_shape());
        Ok(())
    }

    /// Where a round goes over into the opening the wall is cut straight through.
    fn straight(&mut self, f: usize, run: &[Turned]) -> Res<()> {
        let old = self.old;
        let x = &old.f[f];
        if !matches!(x.surf.kind, SurfKind::Plane) { return Err(KernelError::unsupported("an opening with rounded edges must be flat")); }
        let (up, back) = (x.out, x.turned);
        for (e, t) in run {
            let edge = self.old_edge(*e)?.clone();
            let made = self.m.edges[*e].clone().because("an opening has lost an edge")?;
            let c = self.old.e[*e].curve.clone().because(WHAT)?;
            let (a, b) = (self.old.e[*e].a, self.old.e[*e].b);
            let (ta, tb) = (self.tie(a)?, self.tie(b)?);
            // As walked with the opening on the left.
            let against = *t != back;
            let (p, d) = c.d1(c.a);
            let d = if against { -d } else { d };
            let deep = self.old.v[a].0.dist(self.m.q[self.m.net.root(a)]);
            // The edge at the top end of the wall comes first. A tie runs from the old edge to the new one.
            let rises = self.outer;
            let (start, end) = if against { (&tb, &ta) } else { (&ta, &tb) };
            let (first, other) = if rises { (&made.edge, &edge) } else { (&edge, &made.edge) };
            let mut wire = vec![turned(first, against), turned(end, rises), turned(other, !against), turned(start, !rises)];
            match c.kind {
                CurveKind::Line { .. } => {
                    let n = up.cross(d).normalized().because(WHAT)?;
                    let s: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::new(pnt(p), dir(n)?, dir(d)?).because(WHAT)?)));
                    let face = Builder.make_face(Some(s), 1e-7);
                    Builder.add(face.as_shape(), profile::close(&wire)?.as_shape()).because(WHAT)?;
                    self.faces.push(face.into_shape());
                }
                CurveKind::Circle { at, r } => {
                    // Height 0 at the opening, growing into the part.
                    let z = -up;
                    let top = if rises { at.o + up * deep } else { at.o };
                    let s: HSurface = Arc::new(Surface::Cylinder(CylindricalSurface::new(Ax3::new(pnt(top), dir(z)?, dir(p - at.o)?).because(WHAT)?, r).because(WHAT)?));
                    let face = Builder.make_face(Some(s.clone()), 1e-7);
                    let zero = Location::default();
                    let sign = if at.x.cross(at.y).dot(z) > 0.0 { 1.0 } else { -1.0 };
                    let line = |u: f64, v: f64, x: f64, y: f64| -> Res<HCurve2d> { Ok(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(u, v), Dir2d::new(x, y).because(WHAT)?)))) };
                    let (high, low, way) = if rises { (deep, 0.0, -1.0) } else { (0.0, deep, 1.0) };
                    for (e, c0, v) in [(&edge, c.a, high), (&made.edge, made.c.a, low)] {
                        let len = c.b - c.a;
                        Builder.update_edge_pcurve(e, Some(line(-sign * c0, v, sign, 0.0)?), Some(&s), &zero, 1e-7).because(WHAT)?;
                        Builder.range_on_surface(e, Some(&s), &zero, c0, c0 + len).because(WHAT)?;
                    }
                    let u = sign * (c.b - c.a);
                    let outside = up.cross(d).dot(p - at.o) > 0.0;
                    if a == b {
                        // Which side of the seam comes first follows from the way the edge runs.
                        let low = u.min(0.0);
                        let (hi, lo) = (line(low + TAU, high, 0.0, way)?, line(low, high, 0.0, way)?);
                        let (hi, lo) = if rises { (lo, hi) } else { (hi, lo) };
                        Builder.update_edge_pcurves(&ta, Some(hi), Some(lo), Some(&s), &zero, 1e-7).because(WHAT)?;
                    } else {
                        for (e, u) in [(&ta, 0.0), (&tb, u)] { Builder.update_edge_pcurve(e, Some(line(u, high, 0.0, way)?), Some(&s), &zero, 1e-7).because(WHAT)?; }
                    }
                    for e in [&ta, &tb] { Builder.range_on_surface(e, Some(&s), &zero, 0.0, deep).because(WHAT)?; }
                    // In a face turned forward the loop runs the other way if the outside is at the axis.
                    if !outside { wire = wire.iter().rev().map(|e| turned(e, e.as_shape().orientation() != Orientation::Reversed)).collect(); }
                    Builder.add(face.as_shape(), profile::close(&wire)?.as_shape()).because(WHAT)?;
                    self.faces.push(face.oriented(if outside { Orientation::Forward } else { Orientation::Reversed }).into_shape());
                }
                _ => return Err(KernelError::unsupported("a rounded opening with free-form edges").hint("round the opening after making the shell")),
            }
        }
        Ok(())
    }
}
