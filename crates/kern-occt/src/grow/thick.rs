//! Fills the room between two likenesses of a surface. Both are moved copies of it, and along each rim stands a wall square to
//! the surface. These walls are exact, so all corners are where walls and faces really meet, however the rims run.
use super::*;
use crate::body::compound;
use crate::fail::Res;

/// The wall along a rim.
struct Wall { surf: Surf, face: Face, /// It is the curve's own parameter that runs along it.
    own: bool }

/// From one place to another in the parameters of a face.
fn straight(p: Vec2, q: Vec2) -> Res<(HCurve2d, f64)> {
    let l = p.dist(q);
    let d = (q - p).normalized().because(WHAT)?;
    Ok((Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(p.x, p.y), Dir2d::new(d.x, d.y).because(WHAT)?))), l))
}

/// What happens where four faces of the solid no longer meet in one point: the corner becomes two, in the nearer or the other way, or
/// the walls lean over until they meet.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Way { Near, Other, Lean }

/// Where a corner of the rims ends up behind and before the sheet, if its walls have to go there.
type Tie = Option<(Vec3, Vec3)>;

/// The wall over a rim between the likenesses at `back` behind and `front` before it, reaching further on both sides. All of its lines
/// stand on the curve along `n`, but for the ends that are tied: there the wall leans over evenly to the place of the corner.
fn wall(c: &Curve, n: &dyn Fn(f64) -> Option<Vec3>, (front, back): (f64, f64), ties: [Tie; 2]) -> Res<Wall> {
    let room = 1.5 * front.abs().max(back.abs());
    let at = |k: usize| c.a + (c.b - c.a) * k as f64 / 16.0;
    let v: Vec<(Vec3, Vec3, Vec3)> = (0..=16).map(|k| { let (p, d) = c.d1(at(k)); let n = n(at(k))?; Some((p, n, d.cross(n).normalized()?)) }).collect::<Option<_>>().because("a rim has no direction")?;
    let (o, n0, m0) = v[0];
    let made = |kind: SurfKind, a: &Axes| -> Res<Wall> { let face = Builder.make_face(Some(elementary(kind, a)?), 1e-7); Ok(Wall { surf: Surf::of(&face)?, face, own: false }) };
    let size = v.iter().map(|x| x.0.dist(o)).fold(0.0, f64::max);
    let held = |ok: &dyn Fn(Vec3) -> bool| ties.iter().flatten().all(|(p, q)| ok(*p) && ok(*q));
    if held(&|p| (p - o).dot(m0).abs() < 1e-9 * (1.0 + size)) && v.iter().all(|x| x.2.cross(m0).norm() < 1e-9 && ((x.0 - o).dot(m0)).abs() < 1e-9 * (1.0 + size)) { return made(SurfKind::Plane, &Axes { o, x: n0.cross(m0), y: n0, z: m0 }.right()); }
    if let CurveKind::Circle { at, r } = c.kind && ties == [None, None] {
        let lean = |x: &(Vec3, Vec3, Vec3)| { let e = (x.0 - at.o) / r; (x.1.dot(e), x.1.dot(at.z)) };
        let (s, k) = lean(&v[0]);
        if v.iter().all(|x| { let (a, b) = lean(x); (a - s).abs() < 1e-9 && (b - k).abs() < 1e-9 && (a.hypot(b) - 1.0).abs() < 1e-9 }) {
            if s.abs() < 1e-9 { return made(SurfKind::Cylinder { r }, &at); }
            let g = k.signum();
            return made(SurfKind::Cone { r, sin: s * g, cos: k * g }, &at);
        }
    }
    // How far the corners are off the square wall.
    let off = |k: usize| -> Option<(Vec3, Vec3)> { let Some((lo, hi)) = ties[k] else { return Some((Vec3::ZERO, Vec3::ZERO)) }; let t = [c.a, c.b][k]; let (p, n) = (c.d0(t), n(t)?); Some((lo - (p - n * back), hi - (p + n * front))) };
    let (first, last) = (off(0).because(WHAT)?, off(1).because(WHAT)?);
    let point = |us: &[f64], vs: &[f64]| -> Option<Vec<Vec3>> {
        let mut out = vec![];
        for u in us {
            let (p, n, s) = (c.d0(*u), n(*u)?, (*u - c.a) / (c.b - c.a));
            let (lo, hi) = (first.0 * (1.0 - s) + last.0 * s, first.1 * (1.0 - s) + last.1 * s);
            out.extend(vs.iter().map(|v| p + n * *v + lo + (hi - lo) * ((*v + back) / (front + back))));
        }
        Some(out)
    };
    let s = fit::surface(&c.breaks(), &[-room, room], CLOSE, point).because("a rim is too wavy")?;
    let n = fit::DEGREE as i32;
    let made = BSplineSurface::new(&s.poles.iter().map(|p| pnt(*p)).collect::<Vec<_>>(), s.across, &s.u.at, &s.v.at, &s.u.times, &s.v.times, n, n, false, false).because(WHAT)?;
    let face = Builder.make_face(Some(Arc::new(Surface::BSpline(made))), 1e-7);
    Ok(Wall { surf: Surf::of(&face)?, face, own: true })
}

impl Axes { fn right(self) -> Self { Self { y: self.z.cross(self.x), ..self } } }

/// The solid between the likeness of a sheet `front` before and `back` behind it. Its faces all look to the same side. The walls belong to the feature `by`.
/// The walls stand square to the sheet, but for `Way::Lean`.
pub fn thick(sheet: &Body, front: f64, back: f64, way: Way, by: u32) -> Res<Body> {
    let (front, back) = if front < -back { (-back, -front) } else { (front, back) };
    let (m, b) = moved(sheet, front, back, &[], way, by)?;
    m.body(&b, None)
}

/// The likeness of a sheet at `d` before it, as a sheet that looks the same way. Its rims `more` go on by so much, square to the rim, or
/// back where that is negative. Without `d` it stays on its own surfaces. With it comes the room between both, as a check, and how
/// thick that is before and behind.
pub fn likeness(sheet: &Body, d: f64, more: &[(usize, f64)], way: Way, by: u32) -> Res<(Body, Body, [f64; 2])> {
    // The other side only holds the walls in their places.
    let t = if d == 0.0 { 1e-2 * sheet.bounds()?.size().norm().max(0.1) } else { d };
    let (m, b) = if t > 0.0 { moved(sheet, t, 0.0, more, way, by)? } else { moved(sheet, 0.0, -t, more, way, by)? };
    let nf = sheet.parts.faces.len();
    // The front comes first. The side at the sheet itself, or the one further off?
    let front = (t > 0.0) != (d == 0.0);
    let (uses, from) = (m.net.uses(), if front { 0 } else { nf });
    let mut faces = vec![];
    for i in 0..nf {
        let f = m.faces[from + i].as_ref().because("a face is used up")?;
        faces.push((f.oriented(if m.net.f[from + i].turned == front { Orientation::Reversed } else { Orientation::Forward }).into_shape(), sheet.face_tags[i].clone()));
    }
    let own = |e: usize| uses[e].iter().any(|u| (from..from + nf).contains(&u.0));
    let edges: Vec<(Edge, Tags)> = m.edges.iter().enumerate().filter(|(e, _)| own(*e)).filter_map(|(i, x)| Some((x.as_ref()?.edge.clone(), m.net.e[i].tags.clone()))).collect();
    let shape = compound(faces.iter().map(|f| f.0.clone()))?;
    occt_brepbuilder2::brep_lib::encode_regularity(&shape, 1e-6).because(WHAT)?;
    let parts = Parts::of(&shape);
    let (fi, ei) = (Index::new(faces.iter().map(|f| &f.0)), Index::new(edges.iter().map(|e| e.0.as_shape())));
    let f = parts.faces.iter().map(|f| fi.get(f.as_shape()).map(|i| faces[i].1.clone()).because("internal error: an unknown face")).collect::<Res<_>>()?;
    let e = parts.edges.iter().map(|e| ei.get(e.edge.as_shape()).map(|i| edges[i].1.clone()).because("internal error: an unknown edge")).collect::<Res<_>>()?;
    Ok((Body::new(shape, parts, f, e), m.body(&b, None)?, [t.max(0.0), (-t).max(0.0)]))
}

fn moved(sheet: &Body, front: f64, back: f64, more: &[(usize, f64)], way: Way, by: u32) -> Res<(Moved, Body)> {
    let nv = Net::of(sheet, &vec![0.0; sheet.parts.faces.len()], &[])?.v.len();
    let square = vec![None; nv];
    let mut all = built(sheet, front, back, more, by, &square)?;
    if way == Way::Lean {
        let ties = all.0.ties(sheet.parts.faces.len(), nv)?;
        if ties.iter().any(|t| t.is_some()) { all = built(sheet, front, back, more, by, &ties)?; }
    }
    let (mut net, b) = all;
    net.part_corners(way == Way::Other)?;
    for e in &mut net.e { if e.tags.is_empty() { e.tags.push(by); } }
    Ok((Moved::of(&b, net).map_err(stopped)?, b))
}

impl Net {
    /// The new places of the corners on the rims in which more than three faces meet, but not in one point.
    fn ties(&self, nf: usize, nv: usize) -> Res<Vec<Tie>> {
        let uses = self.uses();
        let (here, edges) = self.around(&uses);
        (0..nv).map(|v| {
            let off = |v: usize| here[v].len() > 3 && self.corner(&here[v], &edges[v], &uses).is_err();
            if !edges[v].iter().any(|(e, _)| uses[*e].iter().any(|u| u.0 >= 2 * nf)) || !(off(v) || off(v + nv)) { return Ok(None); }
            let place = |v: usize| -> Res<Vec3> {
                let faces: Vec<(usize, Vec2)> = here[v].iter().filter(|h| h.0 < 2 * nf).map(|h| (h.0, h.2)).collect();
                let from = self.v[v].0;
                // Two faces leave open where on their edge it is: square to that.
                let mut planes = vec![];
                if faces.len() < 3 { for (e, end) in &edges[v] { if uses[*e].iter().all(|u| u.0 < 2 * nf) && let Some(c) = &self.e[*e].curve { planes.push((from, c.d1(if *end { c.b } else { c.a }).1.normalized().because(WHAT)?)); } } }
                self.meet(&faces, &planes, from).because("a corner of the rims has no new place")
            };
            Ok(Some((place(v + nv)?, place(v)?)))
        }).collect()
    }
}

fn built(sheet: &Body, front: f64, back: f64, more: &[(usize, f64)], by: u32, ties: &[Tie]) -> Res<(Net, Body)> {
    let mut net = Net::of(sheet, &vec![front; sheet.parts.faces.len()], &[])?;
    let (nv, ne, nf) = (net.v.len(), net.e.len(), net.f.len());
    let uses = net.uses();
    let numbers: Vec<Option<usize>> = net.e.iter().map(|e| e.old).collect();
    let further = |i: usize| numbers[i].and_then(|o| more.iter().find(|m| m.0 == o)).map_or(0.0, |m| m.1);
    for e in &mut net.e { e.old = None; }
    // What goes on needs a surface that does.
    for i in 0..ne { if further(i) > 0.0 { for u in &uses[i] { net.f[u.0].wide = true; } } }
    // The other side: the same once more, seen from behind.
    let twin = net.clone();
    net.v.extend(twin.v.iter().map(|v| (v.0, v.1 + nv)));
    net.e.extend(twin.e.iter().map(|e| E { a: e.a + nv, b: e.b + nv, on: e.on.iter().map(|p| Place { face: p.face + nf, ..p.clone() }).collect(), ..e.clone() }));
    let mut id = twin.f.iter().flat_map(|f| &f.loops).map(|l| l.id + 1).max().unwrap_or(0);
    let more = id;
    for f in &twin.f {
        let loops = f.loops.iter().map(|l| Loop { id: l.id + more, outer: l.outer, run: l.run.iter().map(|(e, t)| (e + ne, *t)).collect() }).collect();
        net.f.push(F { out: -f.out, side: -f.side, turned: !f.turned, d: back, loops, ..f.clone() });
    }
    id += more;
    let mut faces: Vec<Face> = sheet.parts.faces.iter().chain(&sheet.parts.faces).cloned().collect();
    // The side that lies further off is new, the other one keeps its marks.
    let (one, two): (Vec<Tags>, Vec<Tags>) = (sheet.face_tags.clone(), vec![smallvec![by]; nf]);
    let mut tags: Vec<Tags> = if back.abs() < front.abs() { two.into_iter().chain(one).collect() } else { one.into_iter().chain(two).collect() };

    // The rims with their walls, and which of them end in a corner.
    let mut rims = vec![];
    let mut ends: Vec<Vec<(usize, bool)>> = vec![vec![]; nv];
    for i in 0..ne {
        if twin.e[i].sort != Sort::Real { continue; }
        let [(f, l)] = uses[i][..] else { if uses[i].len() > 2 { return Err(KernelError::failed("more than two faces meet in one edge")); } continue };
        let c = twin.e[i].curve.clone().because("an edge has no curve")?;
        let n = |t: f64| Some(twin.way_out(f, i, (t - c.a) / (c.b - c.a), c.d0(t))).filter(|n| n.norm() > 0.5);
        let w = wall(&c, &n, (front, back), [ties[twin.e[i].a], ties[twin.e[i].b]])?;
        let back_run = twin.f[f].loops[l].run.iter().find(|r| r.0 == i).is_some_and(|r| r.1);
        // Whether the edge runs the way in which the front has its inside on the left.
        let ahead = back_run == twin.f[f].turned;
        for end in [false, true] { ends[if end { twin.e[i].b } else { twin.e[i].a }].push((rims.len(), end)); }
        rims.push((i, f, c, w, ahead));
    }
    // One edge from the back to the front in each corner of the rims.
    let mut up: Vec<Option<usize>> = vec![None; nv];
    for v in 0..nv {
        if ends[v].is_empty() { continue; }
        let [(i, s), (j, t)] = ends[v][..] else { return Err(KernelError::failed(format!("the surface touches itself near {}", say(twin.v[v].0)))) };
        if i == j && ties[v].is_none() && matches!(rims[i].3.surf.kind, SurfKind::Plane) { continue; }
        // The way up and the way out there.
        let at = |i: usize, end: bool| { let (e, f, c, _, ahead) = &rims[i]; let t = if end { c.b } else { c.a }; let n = twin.way_out(*f, *e, if end { 1.0 } else { 0.0 }, c.d0(t)); (n, c.d1(t).1.cross(n).normalized().unwrap_or(n) * if *ahead { 1.0 } else { -1.0 }) };
        let ((n1, m1), (n2, m2)) = (at(i, s), at(j, t));
        let n = (n1 + n2).normalized().because("the rims fold back in a corner")?;
        let (p, q) = ties[v].unwrap_or((twin.v[v].0 - n * back, twin.v[v].0 + n * front));
        let c: HCurve = Arc::new(profile::line(p, q)?);
        up[v] = Some(net.e.len());
        net.e.push(E { a: v + nv, b: v, curve: Some(Curve::new(c, None, 0.0, p.dist(q))), sort: if i == j { Sort::Seam } else { Sort::Real }, smooth: i != j && m1.dot(m2) > 0.0 && m1.cross(m2).norm() < SMOOTH, on: vec![], old: None, tags: smallvec![] });
    }
    for (i, f, c, w, ahead) in &rims {
        let face = net.f.len();
        let mid = 0.5 * (c.a + c.b);
        let place_of = |t: f64, s: f64| -> Vec2 {
            if w.own { return Vec2::new(t, s); }
            let n = twin.way_out(*f, *i, (t - c.a) / (c.b - c.a), c.d0(t));
            // The axes of round walls are those of the circle.
            place(&w.surf, c.d0(t) + n * s, Vec2::new(t, 0.0))
        };
        let out = c.d1(mid).1.cross(twin.way_out(*f, *i, 0.5, c.d0(mid))) * if *ahead { 1.0 } else { -1.0 };
        let q = place_of(mid, 0.0);
        let turned = w.surf.normal(q.x, q.y).because("a wall has no direction")?.dot(out) < 0.0;
        let flat = matches!(w.surf.kind, SurfKind::Plane);
        let (a, b) = (twin.e[*i].a, twin.e[*i].b);
        let (first, last) = if *ahead { (a, b) } else { (b, a) };
        // Seen from outside: the back edge, up, the front edge, and down.
        let mut run: Vec<(usize, bool, Option<bool>)> = vec![(i + ne, !ahead, None)];
        if let Some(e) = up[last] { run.push((e, false, Some(*ahead))); }
        run.push((*i, *ahead, None));
        if let Some(e) = up[first] { run.push((e, true, Some(!*ahead))); }
        if turned { run.reverse(); for r in &mut run { r.1 = !r.1; } }
        if !flat {
            for (e, back_run, end) in &run {
                let (p, q) = match end { None => (place_of(c.a, 0.0), place_of(c.b, 0.0)), Some(end) => { let t = if *end { c.b } else { c.a }; (place_of(t, -back), place_of(t, front)) } };
                let (c2, l) = straight(p, q)?;
                net.e[*e].on.push(Place { face, turned: *back_run, c: c2, a: 0.0, b: l });
            }
        }
        let loops: Vec<Vec<Turned>> = if up[a].is_none() && up[b].is_none() { run.iter().map(|r| vec![(r.0, r.1)]).collect() } else { vec![run.iter().map(|r| (r.0, r.1)).collect()] };
        let (way, side) = outside(&w.surf, if turned { -1.0 } else { 1.0 });
        net.f.push(F { surf: w.surf.clone(), out: way, side, d: further(*i), open: false, turned, loops: vec![], gone: false, tilted: false, wide: w.own, ride: None });
        for run in loops {
            let outer = loop_is_outer(&net, face, &run);
            net.f[face].loops.push(Loop { id, outer, run });
            id += 1;
        }
        faces.push(w.face.clone());
        tags.push(smallvec![by]);
    }
    let shape = compound(faces.iter().map(|f| f.as_shape().clone()))?;
    let b = Body::new(shape, Parts::bare(faces), tags, vec![]);
    Ok((net, b))
}

/// A flat ring has one loop around it and one within. A single loop is always the outer one.
fn loop_is_outer(net: &Net, f: usize, run: &[Turned]) -> bool { run.len() > 1 || area(&net.flat_trail(f, run)) > 0.0 }
