//! Runs one operation of the graph on a kernel.
use crate::diag::{num, point};
use crate::graph::{Drawn, Field, HolePoint, HoleSpec, Lead, Op};
use crate::kernel::*;
use crate::select::{Ids, Sel, SelError, Topo, What, axis, list, pick};
use crate::shape::face_frame;
use kern_math::{Aabb3, Frame, Transform, Vec3, tol};
use rayon::prelude::*;
use std::sync::Arc;

pub enum Val<B> {
    Body(Arc<Vec<B>>),
    Topo(Arc<Topo>),
    Mass(Mass),
    Bounds(Aabb3),
    Num(f64),
    Bool(bool),
    Vec(Vec3),
    Text(String),
}

impl<B> Clone for Val<B> {
    fn clone(&self) -> Self {
        match self {
            Val::Body(b) => Val::Body(b.clone()),
            Val::Topo(t) => Val::Topo(t.clone()),
            Val::Mass(m) => Val::Mass(*m),
            Val::Bounds(b) => Val::Bounds(*b),
            Val::Num(x) => Val::Num(*x),
            Val::Bool(x) => Val::Bool(*x),
            Val::Vec(v) => Val::Vec(*v),
            Val::Text(s) => Val::Text(s.clone()),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Fail {
    /// `step` counts into the combined operations; `{sel}` in `msg` is the selector text.
    Op { step: usize, msg: String, fix: Option<String> },
    /// Something it is made from failed; that is reported there.
    Input,
    Cancelled,
}

impl Fail {
    fn op(msg: impl Into<String>, fix: impl Into<String>) -> Self { Fail::Op { step: 0, msg: msg.into(), fix: Some(fix.into()) } }
}

impl From<KernelError> for Fail {
    fn from(e: KernelError) -> Self {
        match e.kind {
            ErrorKind::Cancelled => Fail::Cancelled,
            ErrorKind::Unsupported => Fail::Op { step: 0, msg: format!("not supported: {}", e.message), fix: e.hint },
            ErrorKind::Failed => Fail::Op { step: 0, msg: e.message, fix: e.hint },
        }
    }
}
impl From<SelError> for Fail {
    fn from(e: SelError) -> Self { Fail::op(e.message, e.fix) }
}

type Res<T> = Result<T, Fail>;

/// One operation, or several booleans or moves in a row that run as one.
pub struct Job<'a, B> {
    pub ops: Vec<&'a Op>,
    /// Feature id of each operation.
    pub features: Vec<u32>,
    /// Composed over all moves; empty for other operations.
    pub relabel: Vec<(u32, u32)>,
    /// The first operation's inputs, then the further inputs of the others.
    pub inputs: Vec<Val<B>>,
    /// Number of tools each combined boolean brings.
    pub tools: Vec<usize>,
}

pub struct Outcome<B> {
    pub val: Res<Val<B>>,
    pub warnings: Vec<Warn>,
}

/// Something that is allowed but may not be meant.
pub struct Warn {
    /// Counts into the combined operations.
    pub step: usize,
    pub text: String,
    pub fix: Option<String>,
    /// About pieces that do not touch, which a later step may still join.
    pub loose: bool,
}

/// What the kernel had to say about a step.
fn remarks(cx: &Ctx, step: usize) -> impl Iterator<Item = Warn> { cx.remarks().into_iter().map(move |(text, fix)| Warn { step, text, fix: Some(fix), loose: false }) }

fn bodies<B>(v: &Val<B>) -> Res<&Arc<Vec<B>>> { if let Val::Body(b) = v { Ok(b) } else { Err(internal()) } }
fn topology<B>(v: &Val<B>) -> Res<&Arc<Topo>> { if let Val::Topo(t) = v { Ok(t) } else { Err(internal()) } }
fn internal() -> Fail { Fail::op("internal error: an operation got the wrong kind of input", "report this script as a bug") }
fn own(v: &[Arc<Path>]) -> Vec<Path> { v.iter().map(|p| (**p).clone()).collect() }
/// Hands a kernel shapes or lines in the way it takes them.
fn drawn<B>(form: &Drawn, f: impl Fn(&Form<'_>) -> Res<Val<B>>) -> Res<Val<B>> {
    match form {
        Drawn::Shapes(v) => f(&Form::Shapes(&v.iter().map(|p| (**p).clone()).collect::<Vec<_>>())),
        Drawn::Lines(v) => f(&Form::Lines(&own(v))),
    }
}
fn one<B>(b: B) -> Val<B> { Val::Body(Arc::new(vec![b])) }

pub fn run<K: Kernel>(k: &K, job: &Job<'_, K::Body>, cancel: &Cancel) -> Outcome<K::Body> {
    let mut warnings = vec![];
    let step = job.ops.len() - 1;
    let cx = Ctx::new(job.features[step], cancel.clone());
    let val = if cancel.is_cancelled() { Err(Fail::Cancelled) } else { dispatch(k, job, &cx, &mut warnings) };
    warnings.extend(remarks(&cx, step));
    // A result produced while the run was being stopped may be incomplete.
    let val = if cancel.is_cancelled() { Err(Fail::Cancelled) } else { val };
    Outcome { val, warnings }
}

/// Edges in which only one face ends.
fn open(t: &Topo) -> Vec<usize> { (0..t.edges.len()).filter(|e| t.edges[*e].faces[0] == t.edges[*e].faces[1]).collect() }

fn dispatch<K: Kernel>(k: &K, job: &Job<'_, K::Body>, cx: &Ctx, warnings: &mut Vec<Warn>) -> Res<Val<K::Body>> {
    let last = job.ops.len() - 1;
    let input = &job.inputs;
    let body = || bodies(&input[0]);
    Ok(match job.ops[last] {
        Op::Cuboid { frame, size } => one(k.cuboid(cx, frame, *size)?),
        Op::Cylinder { frame, r, h } => one(k.cylinder(cx, frame, *r, *h)?),
        Op::Cone { frame, r1, r2, h } => one(k.cone(cx, frame, *r1, *r2, *h)?),
        Op::Sphere { frame, r } => one(k.sphere(cx, frame, *r)?),
        Op::Torus { frame, major, minor } => one(k.torus(cx, frame, *major, *minor)?),
        Op::Extrude { profile, dir } => one(k.extrude(cx, profile, *dir)?),
        Op::Revolve { profile, origin, axis, angle } => one(k.revolve(cx, profile, *origin, *axis, *angle)?),
        Op::Sweep { profile, path } => one(k.sweep(cx, profile, path)?),
        Op::Loft { profiles, ruled } => one(k.loft(cx, &profiles.iter().map(|p| (**p).clone()).collect::<Vec<_>>(), *ruled)?),
        Op::Led { form, way, guides, grow, twist, scale } => { let g = own(guides); drawn(form, |f| Ok(one(k.lead(cx, f, &crate::kernel::Lead { way, guides: &g, grow: *grow, twist: *twist, scale: *scale })?)))? }
        Op::Spanned { form, guides, grow, middle, ring } => { let g = own(guides); drawn(form, |f| Ok(one(k.span(cx, &crate::kernel::Span { through: *f, guides: &g, grow: *grow, middle: middle.as_deref(), ring: *ring })?)))? }
        Op::Pull { line, dir } => one(k.pull(cx, line, *dir)?),
        Op::Spin { line, origin, axis, angle } => one(k.spin(cx, line, *origin, *axis, *angle)?),
        Op::Carry { line, way } => one(k.carry(cx, line, way)?),
        Op::Stretch { lines, ruled } => one(k.stretch(cx, &lines.iter().map(|p| (**p).clone()).collect::<Vec<_>>(), *ruled)?),
        Op::Flat(p) => one(k.flat(cx, p)?),
        Op::Form(c) => Val::Body(Arc::new(k.form(cx, c)?)),
        Op::Load { bytes, digest: _ } => {
            let b = k.read(cx, bytes)?;
            if b.is_empty() { return Err(Fail::op("the file holds no solids", "load a file with solid bodies")); }
            Val::Body(Arc::new(b))
        }
        Op::Bool(op) => boolean(k, *op, job, cx, warnings)?,
        Op::Move(_) => {
            let t = job.ops.iter().fold(Transform::IDENTITY, |t, op| if let Op::Move(m) = op { t.then(m) } else { t });
            transform(k, cx, body()?, &t, &job.relabel)?
        }
        Op::Place { on, by, gap } => {
            let frame = |p: Vec3, n: Vec3| face_frame(p, n).map(|f| Transform::from_frame(&f)).ok_or_else(internal);
            let own = match by {
                None => None,
                Some(s) => { let (p, n) = one_plane(topology(&input[2])?, s, true).map_err(|f| match f { Fail::Op { step, msg, fix } => Fail::Op { step, msg: msg.replace("{sel}", "by="), fix }, f => f })?; Some(frame(p, n)?.inverse()) }
            };
            let mut out = vec![];
            for (p, n) in seats(topology(&input[1])?, on)? {
                // Face to face: the own one looks the other way.
                let t = match &own { None => frame(p + n * *gap, n)?, Some(own) => own.then(&frame(p + n * *gap, -n)?) };
                out.extend(bodies(&transform(k, cx, body()?, &t, &job.relabel)?)?.iter().cloned());
            }
            Val::Body(Arc::new(out))
        }
        Op::Offset(d) => each(body()?, |_, b| Ok(k.offset(cx, b, *d)?))?,
        Op::Scale { at, k: by } => each(body()?, |_, b| Ok(k.scale(cx, b, *at, *by)?))?,
        Op::Flex { axis, side, span, at, how, hold } => {
            let b = body()?;
            let f = crate::kernel::laid(k, cx, b, *axis, *side, *span, *at, *how, *hold)?;
            each(b, |_, b| Ok(k.flex(cx, b, &f)?))?
        }
        Op::Mesh(op) => each(body()?, |_, b| Ok(k.mesh(cx, b, op)?))?,
        Op::Thicken(front, back) => each(body()?, |_, b| Ok(k.thicken(cx, b, *front, *back)?))?,
        Op::Sew(gap) => {
            let mut v = vec![];
            for i in input { v.extend(bodies(i)?.iter()); }
            Val::Body(Arc::new(k.sew(cx, &v, *gap)?))
        }
        Op::Patch { sels, lines, inner, bulge } => {
            let mut v: Vec<(&K::Body, Vec<usize>, Join)> = vec![];
            for ((s, join), i) in sels.iter().zip(input.chunks(2)) {
                let t = topology(&i[1])?;
                let hit = match s { Some(s) => pick(s, t, What::Edges)?, None => open(t) };
                if s.is_none() && hit.is_empty() { return Err(Fail::op("the body has no open edge", "choose edges, such as patch(b.edges(top))")); }
                v.extend(bodies(&i[0])?.iter().zip(split(t, &hit, What::Edges)).map(|(b, e)| (b, e, *join)));
            }
            let v: Vec<(&K::Body, &[usize], Join)> = v.iter().map(|(b, e, j)| (*b, &e[..], *j)).collect();
            let own = |l: &[Arc<Path>]| l.iter().map(|p| (**p).clone()).collect::<Vec<_>>();
            Val::Body(Arc::new(k.patch(cx, &v, &own(lines), &own(inner), *bulge)?))
        }
        Op::Net { across, along } => {
            let mut from = input.chunks(2);
            let mut v: Vec<(Option<(&K::Body, Vec<usize>)>, &Lead, Join, f64)> = vec![];
            for (l, join, full) in across.iter().chain(along) {
                let Lead::Edges(s) = l else { v.push((None, l, *join, *full)); continue };
                let i = from.next().ok_or_else(|| Fail::op("internal error: a line has no body", ""))?;
                let t = topology(&i[1])?;
                let hit = match s { Some(s) => pick(s, t, What::Edges)?, None => open(t) };
                let mut own = bodies(&i[0])?.iter().zip(split(t, &hit, What::Edges)).filter(|x| !x.1.is_empty());
                let (Some(one), None) = (own.next(), own.next()) else { return Err(Fail::op(if hit.is_empty() { "the body has no open edge" } else { "the edges of one line belong to several bodies" }, "choose edges in a row, such as blend(a.edges(right),b.edges(left))")) };
                v.push((Some(one), l, *join, *full));
            }
            let v: Vec<Rail<'_, K::Body>> = v.iter().filter_map(|(e, l, join, full)| Some(Rail { line: match (e, l) { (Some((b, e)), _) => Line::Edges(*b, e), (None, Lead::Path(p)) => Line::Path(p), _ => return None }, join: *join, full: *full })).collect();
            one(k.net(cx, &v[..across.len()], &v[across.len()..])?)
        }
        Op::Ruled { sel, d, angle, along, other } => {
            let t = topology(&input[1])?;
            let hit = match sel { Some(s) => pick(s, t, What::Edges)?, None => open(t) };
            if sel.is_none() && hit.is_empty() { return Err(Fail::op("the body has no open edge", "choose edges, such as ruled(b.edges(top),10)")); }
            let mut v = vec![];
            for (b, e) in bodies(&input[0])?.iter().zip(split(t, &hit, What::Edges)) { if !e.is_empty() { v.extend(k.ruled(cx, b, &e, *along, *d, *angle, *other)?); } }
            Val::Body(Arc::new(v))
        }
        Op::Section(plane) => {
            let v: Vec<Vec<K::Body>> = body()?.par_iter().map(|b| k.section(cx, b, plane)).collect::<KResult<_>>()?;
            let v: Vec<K::Body> = v.into_iter().flatten().collect();
            if v.is_empty() { return Err(Fail::op("the plane does not meet the body", "move the plane; see the body's box")); }
            Val::Body(Arc::new(v))
        }
        Op::Half { plane, above } => {
            let v: Vec<Vec<K::Body>> = body()?.par_iter().map(|b| half(k, cx, b, plane, *above)).collect::<Res<_>>()?;
            let v: Vec<K::Body> = v.into_iter().flatten().collect();
            if v.is_empty() || v.len() == body()?.len() && v.iter().zip(body()?.iter()).all(|(a, b)| same_extent(k, a, b)) {
                return Err(Fail::op("the plane does not cut the body in two", "move the plane; see the body's box"));
            }
            Val::Body(Arc::new(v))
        }
        Op::Side { by, above } => {
            let (other, t) = (bodies(&input[1])?, topology(&input[2])?);
            let on = split(t, &pick(by, t, What::Faces)?, What::Faces);
            let i = match &on.iter().enumerate().filter(|p| !p.1.is_empty()).map(|p| p.0).collect::<Vec<_>>()[..] {
                [i] => *i,
                [] => return Err(Fail::op("no surface is given to split with", "such as b.split(path([-30,9,5],[30,9,5]).extrude([0,20,0]))")),
                _ => return Err(Fail::op("the surfaces to split with are separate pieces", "join them first with sew(...), or split once with each")),
            };
            let by = By::Faces(&other[i], &on[i]);
            let v: Vec<[Vec<K::Body>; 2]> = body()?.par_iter().map(|b| k.split(cx, b, &by)).collect::<KResult<_>>()?;
            if v.iter().all(|s| s[0].len() + s[1].len() < 2) { return Err(Fail::op("the surface does not cut the body in two", "it has to go all the way through; make it larger, such as with .extend(d)")); }
            let v: Vec<K::Body> = v.into_iter().flat_map(|[low, high]| if *above { high } else { low }).collect();
            if v.is_empty() { return Err(Fail::op("nothing of the body lies on this side of the surface", "split with a surface that goes all the way through")); }
            Val::Body(Arc::new(v))
        }
        Op::Extend { sel, d } => {
            let topo = topology(&input[1])?;
            let hit = sel.as_ref().map(|s| pick(s, topo, What::Edges)).transpose()?.map(|h| split(topo, &h, What::Edges));
            each(body()?, |i, b| match &hit { None => Ok(k.extend(cx, b, &[], *d)?), Some(h) if h[i].is_empty() => Ok(b.clone()), Some(h) => Ok(k.extend(cx, b, &h[i], *d)?) })?
        }
        Op::Fillet { sel, r, smooth, chain } => {
            let topo = topology(&input[1])?;
            let hit = pick(sel, topo, What::Edges)?;
            let parts = split(topo, &hit, What::Edges);
            each(body()?, |i, b| if parts[i].is_empty() { Ok(b.clone()) } else { let e: Vec<(usize, f64)> = parts[i].iter().map(|e| (*e, *r)).collect(); Ok(if *smooth { k.smooth(cx, b, &e) } else if !chain { k.alone(cx, b, &e.iter().map(|(i, r)| (*i, Strip::Round(*r))).collect::<Vec<_>>()) } else { k.fillet(cx, b, &e) }?) })?
        }
        Op::Swell { sel, law } => {
            let topo = topology(&input[1])?;
            let parts = split(topo, &pick(sel, topo, What::Edges)?, What::Edges);
            each(body()?, |i, b| if parts[i].is_empty() { Ok(b.clone()) } else { Ok(k.swell(cx, b, &parts[i], law)?) })?
        }
        Op::Chamfer { sel, d1, d2, on, chain } => {
            let topo = topology(&input[1])?;
            let hit = pick(sel, topo, What::Edges)?;
            let faces = on.as_ref().map(|s| pick(s, topo, What::Faces).map_err(|e| SelError { message: e.message.replace("{sel}", "on="), ..e })).transpose()?;
            let mut size = vec![];
            for e in &hit {
                let face = match &faces {
                    None => None,
                    Some(f) => {
                        let beside: Vec<usize> = topo.edges[*e].faces.into_iter().filter(|x| f.binary_search(x).is_ok()).collect();
                        let [one] = beside[..] else { return Err(Fail::op(format!("{} of the faces in on= touch one of the edges; it must be exactly 1", beside.len()), "choose on= so that d is measured on one side of every edge")) };
                        let part = topo.parts.partition_point(|p| p.0 <= one) - 1;
                        Some(one - topo.parts[part].0)
                    }
                };
                size.push(Chamfer { d1: *d1, d2: *d2, face });
            }
            let parts = split(topo, &hit, What::Edges);
            let mut from = 0;
            let sized: Vec<Vec<(usize, Chamfer)>> = parts.iter().map(|p| { let v = p.iter().zip(&size[from..]).map(|(e, c)| (*e, *c)).collect(); from += p.len(); v }).collect();
            each(body()?, |i, b| if sized[i].is_empty() { Ok(b.clone()) } else { Ok(if *chain { k.chamfer(cx, b, &sized[i]) } else { k.alone(cx, b, &sized[i].iter().map(|(e, c)| (*e, Strip::Bevel(*c))).collect::<Vec<_>>()) }?) })?
        }
        Op::Shell { open, t, out, own } => {
            let topo = topology(&input[1])?;
            let hit = open.as_ref().map(|s| pick(s, topo, What::Faces)).transpose()?.unwrap_or_default();
            let parts = split(topo, &hit, What::Faces);
            if *out == 0.0 && own.is_empty() { each(body()?, |i, b| Ok(k.shell(cx, b, &parts[i], *t)?))? } else {
                let wall = |d: f64| Wall { inside: d * (1.0 - out / t), outside: d * out / t };
                let own: Vec<(f64, Vec<Vec<usize>>)> = own.iter().map(|(s, d)| Ok((*d, split(topo, &pick(s, topo, What::Faces)?, What::Faces)))).collect::<Res<_>>()?;
                each(body()?, |i, b| {
                    // the last one that names a face counts
                    let mut v: Vec<(usize, Wall)> = vec![];
                    for (d, f) in &own { for f in &f[i] { v.retain(|x| x.0 != *f); if !parts[i].contains(f) { v.push((*f, wall(*d))); } } }
                    Ok(k.hollow(cx, b, &Walls { open: &parts[i], wall: wall(*t), own: &v })?)
                })?
            }
        }
        Op::Draft { sel, neutral, angle } => {
            let topo = topology(&input[1])?;
            let hit = match sel { Some(s) => pick(s, topo, What::Faces)?, None => upright(topo, neutral.z()) };
            if hit.is_empty() { return Err(Fail::op("no flat or round face stands along the pull direction", "name the faces, or give pull= another direction")); }
            let parts = split(topo, &hit, What::Faces);
            each(body()?, |i, b| if parts[i].is_empty() { Ok(b.clone()) } else { Ok(k.draft(cx, b, &parts[i], neutral, *angle)?) })?
        }
        Op::Part { sel, plane, by, pull, above, below, level, ledges } => {
            let topo = topology(&input[1])?;
            let hit = match sel { Some(s) => pick(s, topo, What::Faces)?, None => upright(topo, pull.normalized().unwrap_or(Vec3::Z)) };
            if hit.is_empty() { return Err(Fail::op("no flat or round face stands along the pull direction", "name the faces, or give pull= another direction")); }
            let parts = split(topo, &hit, What::Faces);
            let (other, on) = match by { None => (&[][..], vec![]), Some(s) => { let t = topology(&input[3])?; (&bodies(&input[2])?[..], split(t, &pick(s, t, What::Faces)?, What::Faces)) } };
            let by = match (plane, on.iter().position(|p| !p.is_empty())) { (Some(f), _) => By::Plane(*f), (None, Some(i)) => By::Faces(&other[i], &on[i]), _ => return Err(Fail::op("no surface is given to part at", "such as part=10 for a height, or a surface")) };
            let how = Parting { by, pull: *pull, above: *above, below: *below, level: *level, ledges: *ledges };
            each(body()?, |i, b| if parts[i].is_empty() { Ok(b.clone()) } else { Ok(k.part(cx, b, &parts[i], &how)?) })?
        }
        Op::Roll { from, to, over, r } => {
            let topo = topology(&input[1])?;
            let find = |s: &Option<Sel<Ids>>| -> Res<Vec<Vec<usize>>> { Ok(match s { Some(s) => split(topo, &pick(s, topo, What::Faces)?, What::Faces), None => vec![vec![]; topo.parts.len()] }) };
            let (a, z, c) = (find(from)?, find(to)?, find(over)?);
            each(body()?, |i, b| match over {
                Some(_) if c[i].is_empty() => Ok(b.clone()),
                // several faces get a round each, unless they go on smoothly
                Some(_) if from.is_none() => { one_by_one(k, cx, b, &c[i]) }
                Some(_) => Ok(k.roll(cx, b, &a[i], &z[i], Ball::Over(&c[i]))?),
                None if a[i].is_empty() && z[i].is_empty() => Ok(b.clone()),
                None if a[i].is_empty() || z[i].is_empty() => Err(Fail::op("the two faces are on different bodies", "join the bodies first")),
                None => Ok(k.roll(cx, b, &a[i], &z[i], Ball::Radius(*r))?),
            })?
        }
        Op::Remove(sel) => {
            let topo = topology(&input[1])?;
            let parts = split(topo, &pick(sel, topo, What::Faces)?, What::Faces);
            let v: Vec<Vec<K::Body>> = body()?.par_iter().enumerate().map(|(i, b)| if parts[i].is_empty() { Ok(vec![b.clone()]) } else { Ok(k.remove(cx, b, &parts[i])?) }).collect::<Res<_>>()?;
            Val::Body(Arc::new(v.into_iter().flatten().collect()))
        }
        Op::Push { sel, d } => {
            let topo = topology(&input[1])?;
            let parts = split(topo, &pick(sel, topo, What::Faces)?, What::Faces);
            let v: Vec<Vec<K::Body>> = body()?.par_iter().enumerate().map(|(i, b)| if parts[i].is_empty() { Ok(vec![b.clone()]) } else { Ok(k.push(cx, b, &parts[i], *d)?) }).collect::<Res<_>>()?;
            Val::Body(Arc::new(v.into_iter().flatten().collect()))
        }
        Op::Fit { sel, to, join, full, reach } => {
            let t = topology(&input[1])?;
            let hit = split(t, &pick(sel, t, What::Edges)?, What::Edges);
            if hit.iter().filter(|e| !e.is_empty()).count() > 1 { return Err(Fail::op("the edges belong to several bodies", "match one surface at a time")); }
            let mut line = None;
            if let Lead::Edges(s) = to {
                let t = topology(&input[3])?;
                let e = match s { Some(s) => pick(s, t, What::Edges)?, None => open(t) };
                line = bodies(&input[2])?.iter().zip(split(t, &e, What::Edges)).find(|x| !x.1.is_empty());
                if line.is_none() { return Err(Fail::op("the other body has no open edge", "choose edges, such as a.match(b.edges(left),near(20,0,5))")); }
            }
            let rail = Rail { line: match (&line, to) { (Some((b, e)), _) => Line::Edges(*b, e), (None, Lead::Path(p)) => Line::Path(p), _ => return Err(Fail::op("there is nothing to match", "")) }, join: *join, full: *full };
            each(body()?, |i, b| if hit[i].is_empty() { Ok(b.clone()) } else { Ok(k.fit(cx, b, &hit[i], &rail, *reach)?) })?
        }
        Op::Untrim(sel) => {
            let t = topology(&input[1])?;
            let hit = match sel { Some(s) => Some(split(t, &pick(s, t, What::Edges)?, What::Edges)), None => None };
            each(body()?, |i, b| match &hit { Some(h) if h[i].is_empty() => Ok(b.clone()), h => Ok(k.untrim(cx, b, h.as_ref().map(|h| &h[i][..]))?) })?
        }
        Op::Take(sel) => {
            let topo = topology(&input[1])?;
            let parts = split(topo, &pick(sel, topo, What::Faces)?, What::Faces);
            let v: Vec<Vec<K::Body>> = body()?.par_iter().enumerate().filter(|(i, _)| !parts[*i].is_empty()).map(|(i, b)| k.take(cx, b, &parts[i])).collect::<KResult<_>>()?;
            Val::Body(Arc::new(v.into_iter().flatten().collect()))
        }
        Op::Replace { sel, plane, by } => {
            let topo = topology(&input[1])?;
            let parts = split(topo, &pick(sel, topo, What::Faces)?, What::Faces);
            let (other, on) = match by {
                None => (&[][..], vec![]),
                Some(s) => { let t = topology(&input[3])?; (&bodies(&input[2])?[..], split(t, &pick(s, t, What::Faces)?, What::Faces)) }
            };
            let by = match (plane, on.iter().position(|p| !p.is_empty())) {
                (Some(f), _) => By::Plane(*f),
                (None, Some(i)) => By::Faces(&other[i], &on[i]),
                _ => return Err(Fail::op("no face is given to take their place", "such as b.replace(c.faces(bottom),top)")),
            };
            let v: Vec<Vec<K::Body>> = body()?.par_iter().enumerate().map(|(i, b)| if parts[i].is_empty() { Ok(vec![b.clone()]) } else { Ok(k.replace(cx, b, &parts[i], &by)?) }).collect::<Res<_>>()?;
            Val::Body(Arc::new(v.into_iter().flatten().collect()))
        }
        Op::Score { sel, plane, lines, by } => {
            let topo = topology(&input[1])?;
            let parts = split(topo, &pick(sel, topo, What::Faces)?, What::Faces);
            let mut on = vec![];
            for (s, q) in by.iter().zip(input[2..].chunks(2)) {
                let t = topology(&q[1])?;
                on.extend(bodies(&q[0])?.iter().zip(split(t, &pick(s, t, What::Faces)?, What::Faces)).filter(|p| !p.1.is_empty()));
            }
            if plane.is_none() && lines.is_empty() && on.is_empty() { return Err(Fail::op("no face is given to divide by", "such as b.score(circle(5),top)")); }
            let one = |b: &K::Body, faces: &[usize]| -> Res<K::Body> {
                // the walls over the outlines, from before the body to behind it
                let walls = lines.iter().map(|p| {
                    let (z, r) = (p.frame.z(), k.bounds(b)?);
                    let far = r.size().norm() + (r.center() - p.frame.origin()).norm() + 1.0;
                    let wall = k.extrude(cx, &Profile { frame: p.frame.with_origin(p.frame.origin() - z * far), ..(**p).clone() }, z * (2.0 * far))?;
                    let all: Vec<usize> = (0..k.faces(&wall)?.len()).collect();
                    Ok((wall, all))
                }).collect::<Res<Vec<_>>>()?;
                let by: Vec<By<'_, K::Body>> = plane.iter().map(|f| By::Plane(*f)).chain(walls.iter().map(|(w, all)| By::Faces(w, all))).chain(on.iter().map(|(o, i)| By::Faces(*o, i))).collect();
                Ok(k.score(cx, b, faces, &by)?)
            };
            Val::Body(Arc::new(body()?.par_iter().enumerate().map(|(i, b)| if parts[i].is_empty() { Ok(b.clone()) } else { one(b, &parts[i]) }).collect::<Res<_>>()?))
        }
        Op::Hole(spec) => hole(k, cx, body()?, topology(&input[1])?, spec)?,

        Op::Topo => {
            let parts: Vec<(Vec<FaceInfo>, Vec<EdgeInfo>)> = body()?.par_iter().map(|b| Ok((k.faces(b)?, k.edges(b)?))).collect::<KResult<_>>()?;
            let mut t = Topo::default();
            for (faces, edges) in parts {
                let (nf, ne) = (t.faces.len(), t.edges.len());
                t.parts.push((nf, ne));
                t.faces.extend(faces);
                t.edges.extend(edges.into_iter().map(|e| EdgeInfo { faces: e.faces.map(|f| f + nf), ..e }));
            }
            Val::Topo(Arc::new(t))
        }
        Op::Mass => {
            let m: Vec<Mass> = body()?.par_iter().map(|b| k.mass(b)).collect::<KResult<_>>()?;
            let (volume, area) = (m.iter().map(|m| m.volume).sum::<f64>(), m.iter().map(|m| m.area).sum::<f64>());
            let weight = |m: &Mass| if volume > 0.0 { m.volume / volume } else { m.area / area };
            Val::Mass(Mass { volume, area, center: if let [m] = m[..] { m.center } else { m.iter().fold(Vec3::ZERO, |c, m| c + m.center * weight(m)) } })
        }
        Op::Inertia => {
            // each one around its own centre, and its volume that far from the common one
            let m: Vec<(Mass, [f64; 6])> = body()?.par_iter().map(|b| Ok((k.mass(b)?, k.squares(b)?))).collect::<KResult<_>>()?;
            let weight = |m: &Mass| if m.volume > 0.0 { m.volume } else { m.area };
            let c = m.iter().fold(Vec3::ZERO, |c, m| c + m.0.center * weight(&m.0)) / m.iter().map(|m| weight(&m.0)).sum::<f64>();
            let s = m.iter().fold(Vec3::ZERO, |s, (m, q)| { let (d, w) = (m.center - c, weight(m)); s + Vec3::new(q[0] + w * d.x * d.x, q[1] + w * d.y * d.y, q[2] + w * d.z * d.z) });
            Val::Vec(Vec3::new(s.y + s.z, s.z + s.x, s.x + s.y))
        }
        Op::Bounds => Val::Bounds(bounds(k, body()?)?),
        Op::Check => {
            let v: Vec<Vec<String>> = body()?.par_iter().map(|b| k.check(b)).collect::<KResult<_>>()?;
            Val::Text(v.into_iter().flatten().take(3).collect::<Vec<_>>().join("; "))
        }
        Op::Solids => Val::Num(body()?.len() as f64),
        Op::Inside(p) => { for b in body()?.iter() { if k.contains(b, *p)? { return Ok(Val::Bool(true)); } } Val::Bool(false) }
        Op::Seam { sel, to } => {
            let t = topology(&input[1])?;
            let hit = match sel { Some(s) => pick(s, t, What::Edges)?, None if to.is_some() => open(t), None => (0..t.edges.len()).filter(|e| t.edges[*e].faces[0] != t.edges[*e].faces[1]).collect() };
            if hit.is_empty() { return Err(Fail::op("there is no edge to measure", "choose edges where two faces meet, such as seam(b.edges(top))")); }
            let list: Vec<(&K::Body, usize)> = bodies(&input[0])?.iter().zip(split(t, &hit, What::Edges)).flat_map(|(b, e)| e.into_iter().map(move |e| (b, e))).collect();
            let v: Vec<Seam> = if let Some(s) = to {
                let t = topology(&input[3])?;
                let hit = match s { Some(s) => pick(s, t, What::Edges)?, None => open(t) };
                let other: Vec<(&K::Body, Vec<usize>)> = bodies(&input[2])?.iter().zip(split(t, &hit, What::Edges)).filter(|x| !x.1.is_empty()).collect();
                if other.is_empty() { return Err(Fail::op("the other body has no open edge", "choose edges, such as seam(a.edges(right),to=b.edges(left))")); }
                list.par_iter().map(|(b, e)| {
                    let mut v = other.iter().map(|(o, e2)| k.between(b, *e, o, e2)).collect::<KResult<Vec<_>>>()?;
                    v.sort_by(|a, b| a.gap.total_cmp(&b.gap));
                    Ok(v.swap_remove(0))
                }).collect::<KResult<_>>()?
            } else { list.par_iter().map(|(b, e)| k.seam(b, *e)).collect::<KResult<_>>()? };
            let most = |f: fn(&Seam) -> f64| v.iter().map(f).fold(0.0, f64::max);
            Val::Vec(Vec3::new(most(|s| s.gap), most(|s| s.angle).to_degrees(), 100.0 * most(|s| s.jump)))
        }
        Op::Distance | Op::Overlap => {
            let (a, b) = (body()?, bodies(&input[1])?);
            let pairs: Vec<(&K::Body, &K::Body)> = a.iter().flat_map(|x| b.iter().map(move |y| (x, y))).collect();
            if matches!(job.ops[last], Op::Distance) {
                let d: Vec<f64> = pairs.par_iter().map(|(x, y)| k.distance(cx, x, y)).collect::<KResult<_>>()?;
                Val::Num(d.into_iter().fold(f64::INFINITY, f64::min))
            } else {
                let v: Vec<f64> = pairs.par_iter().map(|(x, y)| {
                    let common = k.boolean(cx, BoolOp::Intersection, &[x], &[y])?;
                    common.iter().map(|c| Ok(k.mass(c)?.volume)).sum::<KResult<f64>>()
                }).collect::<KResult<_>>()?;
                Val::Num(v.into_iter().sum())
            }
        }
        Op::Get(f) => match (f, &input[0]) {
            (Field::Volume, Val::Mass(m)) => Val::Num(m.volume),
            (Field::Area, Val::Mass(m)) => Val::Num(m.area),
            (Field::Center, Val::Mass(m)) => Val::Vec(m.center),
            (Field::Size, Val::Bounds(b)) => Val::Vec(b.size()),
            (Field::Valid, Val::Text(t)) => Val::Bool(t.is_empty()),
            _ => return Err(internal()),
        },
        Op::Count(what, sel) => match pick(sel, topology(&input[0])?, *what) {
            Ok(v) => Val::Num(v.len() as f64),
            // Counting is how a script asks whether something exists.
            Err(e) if e.message.starts_with("no ") => Val::Num(0.0),
            Err(e) => return Err(e.into()),
        },
        Op::Describe(what, sel) => {
            let topo = topology(&input[0])?;
            let v = pick(sel, topo, *what)?;
            Val::Text(format!("{} {}: {}", v.len(), what.word(v.len()), list(topo, *what, &v)))
        }
        Op::Info => {
            let (Val::Mass(m), Val::Bounds(b), Val::Topo(t), Val::Text(bad)) = (&input[0], &input[1], &input[2], &input[3]) else { return Err(internal()) };
            let solids = match (t.parts.len(), m.volume == 0.0) { (1, false) => String::new(), (1, true) => "surface, ".into(), (n, false) => format!("{n} solids, "), (n, true) => format!("{n} surfaces, ") };
            let state = if bad.is_empty() { "valid".to_string() } else { format!("INVALID: {bad}") };
            Val::Text(format!("{solids}volume {}, area {}, box {}..{}, {} {}, {} {}, {state}", num(m.volume), num(m.area), point(b.min), point(b.max), t.faces.len(), What::Faces.word(t.faces.len()), t.edges.len(), What::Edges.word(t.edges.len())))
        }
    })
}

/// A full round over each of these faces; those that go over into each other smoothly get one together.
fn one_by_one<K: Kernel>(k: &K, cx: &Ctx, b: &K::Body, over: &[usize]) -> Res<K::Body> {
    let (edges, faces) = (k.edges(b)?, k.faces(b)?);
    let (mut left, mut out) = (over.to_vec(), b.clone());
    while let Some(f) = left.pop() {
        let (mut g, mut i) = (vec![f], 0);
        while let Some(f) = g.get(i).copied() {
            for n in edges.iter().filter(|e| e.bend == Bend::Smooth && e.faces.contains(&f)).flat_map(|e| e.faces) { if let Some(p) = left.iter().position(|x| *x == n) { g.push(left.swap_remove(p)); } }
            i += 1;
        }
        // where they are by now
        let now = k.faces(&out)?;
        let here = g.iter().map(|f| now.iter().position(|n| n.mid.dist(faces[*f].mid) < 1e-6 && (n.area - faces[*f].area).abs() < 1e-6 * n.area)).collect::<Option<Vec<_>>>().ok_or_else(|| Fail::op("one full round changes the face of the next one", "make them one after the other"))?;
        out = k.roll(cx, &out, &[], &[], Ball::Over(&here))?;
    }
    Ok(out)
}

fn each<B: Send + Sync>(b: &[B], f: impl Fn(usize, &B) -> Res<B> + Sync) -> Res<Val<B>> {
    Ok(Val::Body(Arc::new(b.par_iter().enumerate().map(|(i, b)| f(i, b)).collect::<Res<_>>()?)))
}

fn transform<K: Kernel>(k: &K, cx: &Ctx, b: &[K::Body], t: &Transform, relabel: &[(u32, u32)]) -> Res<Val<K::Body>> {
    each(b, |_, b| Ok(k.transform(cx, b, t, relabel)?))
}

fn bounds<K: Kernel>(k: &K, b: &[K::Body]) -> Res<Aabb3> {
    b.iter().try_fold(Aabb3::EMPTY, |a, b| Ok(a.union(k.bounds(b)?)))
}

/// Whether a piece is still as large as what it was cut from.
fn same_extent<K: Kernel>(k: &K, a: &K::Body, b: &K::Body) -> bool {
    match (k.mass(a), k.mass(b)) { (Ok(a), Ok(b)) => (a.volume - b.volume).abs() <= 1e-9 * b.volume.abs() && (a.area - b.area).abs() <= 1e-9 * b.area, _ => false }
}

/// The pieces of one solid on one side of a plane.
fn half<K: Kernel>(k: &K, cx: &Ctx, b: &K::Body, plane: &Frame, above: bool) -> Res<Vec<K::Body>> {
    let e = k.bounds(b)?;
    let corners = (0..8).map(|i| plane.to_local(Vec3::new(if i & 1 == 0 { e.min.x } else { e.max.x }, if i & 2 == 0 { e.min.y } else { e.max.y }, if i & 4 == 0 { e.min.z } else { e.max.z })));
    let e = Aabb3::from_points(corners);
    let (low, high) = if above { (-e.max.z, -e.min.z) } else { (e.min.z, e.max.z) };
    // it only touches the plane, or does not reach it
    if high <= 1e-6 { return Ok(vec![b.clone()]); }
    if low >= -1e-6 { return Ok(vec![]); }
    // A block larger than the solid, with one face in the plane.
    let room = 1.0 + 0.1 * e.size().norm();
    let (at, size) = (e.min - Vec3::new(room, room, 0.0), e.size() + Vec3::new(2.0 * room, 2.0 * room, 0.0));
    let deep = room - low;
    let corner = plane.to_world(Vec3::new(at.x, at.y, if above { 0.0 } else { -deep }));
    let block = k.cuboid(cx, &plane.with_origin(corner), Vec3::new(size.x, size.y, deep))?;
    Ok(k.boolean(cx, BoolOp::Intersection, &[b], &[&block])?)
}

/// Flat and round faces that stand along a direction.
fn upright(topo: &Topo, z: Vec3) -> Vec<usize> {
    let stands = |f: &FaceInfo| match f.kind {
        FaceKind::Flat { normal } => normal.dot(z).abs() < 1e-9,
        FaceKind::Cylinder { axis, .. } => axis.cross(z).norm() < 1e-9,
        FaceKind::Cone { .. } | FaceKind::Sphere { .. } | FaceKind::Torus { .. } | FaceKind::Other => false,
    };
    topo.faces.iter().enumerate().filter(|(_, f)| stands(f)).map(|(i, _)| i).collect()
}

/// Indices local to each solid.
fn split(topo: &Topo, hit: &[usize], what: What) -> Vec<Vec<usize>> {
    let start = |p: &(usize, usize)| if what == What::Faces { p.0 } else { p.1 };
    let mut out = vec![vec![]; topo.parts.len()];
    for i in hit {
        let part = topo.parts.partition_point(|p| start(p) <= *i) - 1;
        out[part].push(i - start(&topo.parts[part]));
    }
    out
}

fn boolean<K: Kernel>(k: &K, op: BoolOp, job: &Job<'_, K::Body>, cx: &Ctx, warnings: &mut Vec<Warn>) -> Res<Val<K::Body>> {
    let targets = bodies(&job.inputs[0])?;
    let tools: Vec<&Arc<Vec<K::Body>>> = job.inputs[1..].iter().map(bodies).collect::<Res<_>>()?;
    let last = job.ops.len() - 1;
    let flat: Vec<&K::Body> = tools.iter().flat_map(|t| t.iter()).collect();
    let mut out = match k.boolean(cx, op, &targets.iter().collect::<Vec<_>>(), &flat) {
        Ok(v) => v,
        Err(e) if e.kind == ErrorKind::Cancelled || last == 0 => return Err(e.into()),
        Err(_) => {
            // One by one, to name the line that fails. If none does, the result is as good.
            let mut now: Vec<K::Body> = targets.to_vec();
            let mut from = 0;
            for (step, n) in job.tools.iter().enumerate() {
                let cx = Ctx::new(job.features[step], cx.cancel.clone());
                let these: Vec<&K::Body> = tools[from..from + n].iter().flat_map(|t| t.iter()).collect();
                from += n;
                now = k.boolean(&cx, op, &now.iter().collect::<Vec<_>>(), &these).map_err(|e| match Fail::from(e) { Fail::Op { msg, fix, .. } => Fail::Op { step, msg, fix }, f => f })?;
                warnings.extend(remarks(&cx, step));
            }
            now
        }
    };
    if out.is_empty() {
        return Err(match op {
            BoolOp::Difference => Fail::op("the cut removes the whole body", "check the size and position of what is cut"),
            BoolOp::Intersection => Fail::op("the bodies do not overlap, so nothing is left", "move them, or test with overlap(a, b)"),
            BoolOp::Union => internal(),
        });
    }
    out.shrink_to_fit();
    if out.len() > targets.len() && op != BoolOp::Intersection {
        let what = if op == BoolOp::Union { "the joined bodies do not all touch" } else { "the cut splits the body" };
        warnings.push(Warn { step: last, text: format!("{what}: the result is {} separate solids", out.len()), fix: None, loose: true });
    }
    if op == BoolOp::Difference {
        let boxes: Vec<Aabb3> = targets.iter().map(|b| k.bounds(b)).collect::<KResult<_>>()?;
        let mut from = 0;
        for (step, n) in job.tools.iter().enumerate() {
            let mut missed = 0;
            for t in tools[from..from + n].iter().flat_map(|t| t.iter()) {
                let b = k.bounds(t)?;
                if !boxes.iter().any(|a| a.intersects(&b)) { missed += 1; }
            }
            from += n;
            if missed > 0 { warnings.push(Warn { step, text: format!("{missed} of the cut bodies {} the part and cut nothing", if missed == 1 { "misses" } else { "miss" }), fix: None, loose: false }); }
        }
        let of = job.tools.iter().enumerate().flat_map(|(step, n)| std::iter::repeat_n(step, *n)).zip(&tools).flat_map(|(step, t)| std::iter::repeat_n(step, t.len()));
        let of: Vec<usize> = of.collect();
        warnings.extend(skin(k, &out, &flat).map(|(tool, text, fix)| Warn { step: of.get(tool).copied().unwrap_or(last), text, fix: Some(fix), loose: false }));
    }
    Ok(Val::Body(Arc::new(out)))
}

/// Which tool left a skin, and what to say about it.
fn skin<K: Kernel>(k: &K, out: &[K::Body], tools: &[&K::Body]) -> Option<(usize, String, String)> {
    k.skin(out, tools).map(|(tool, d)| (tool, format!("a skin only {d} thick is left"), "let the tool reach out of the body, for example by 1 mm".into()))
}

/// Middle and outward normal of the plane that the selected faces share. A `single` middle is that of
/// one face, or of several around the same point.
pub fn one_plane(topo: &Topo, sel: &Sel<Ids>, single: bool) -> Res<(Vec3, Vec3)> {
    let hit = pick(sel, topo, What::Faces)?;
    let mut plane: Option<(Vec3, Vec3)> = None;
    for i in &hit {
        let f = &topo.faces[*i];
        let FaceKind::Flat { normal } = f.kind else { return Err(Fail::op("{sel} is a curved face; this needs a flat one", format!("add flat; the match is {}", list(topo, What::Faces, &[*i])))) };
        match plane {
            Some((p, n)) if n.cross(normal).norm() > 1e-9 || n.dot(normal) < 0.0 || (f.mid - p).dot(n).abs() > 1e-6 => {
                return Err(Fail::op(format!("{{sel}} is ambiguous: it matches {} faces in different planes", hit.len()), format!("add a selector; they are {}", list(topo, What::Faces, &hit))));
            }
            Some(_) => {}
            None => plane = Some((f.mid, normal)),
        }
    }
    let (p, n) = plane.ok_or_else(internal)?;
    if single && hit.iter().any(|i| (topo.faces[*i].mid - p).norm() > 1e-6) { return Err(Fail::op(format!("{{sel}} is ambiguous: it matches {} faces", hit.len()), "add near(x,y,z) or the name of a body, or give at=".to_string())); }
    Ok((p, n))
}

/// Places for something that is put on the selected faces, each with the way out of the material: the middle
/// of a flat face, or the mouth of every selected hole, or the free end of a pin.
pub fn seats(topo: &Topo, sel: &Sel<Ids>) -> Res<Vec<(Vec3, Vec3)>> {
    let hit = pick(sel, topo, What::Faces)?;
    if !hit.iter().any(|i| matches!(topo.faces[*i].kind, FaceKind::Cylinder { .. } | FaceKind::Cone { .. })) { return one_plane(topo, sel, true).map(|p| vec![p]); }
    let mut out: Vec<(Vec3, Vec3)> = vec![];
    for i in hit {
        let what = || list(topo, What::Faces, &[i]);
        let (FaceKind::Cylinder { axis: a, .. } | FaceKind::Cone { axis: a, .. }) = topo.faces[i].kind else { return Err(Fail::op("{sel} matches holes or pins, and other faces too", format!("add round; the other one is {}", what()))) };
        // Its whole circles: middle, radius, and the way out if the face goes no further there.
        let ends: Vec<(Vec3, f64, usize)> = topo.edges.iter().filter(|e| e.faces.contains(&i)).filter_map(|e| match e.kind {
            EdgeKind::Circle { center, axis: x, r } if x.cross(a).norm() < 1e-9 && e.len > 6.28 * r => Some((center, r, e.faces[usize::from(e.faces[0] == i)])),
            _ => None,
        }).collect();
        let far = |c: Vec3| ends.iter().map(|e| (c - e.0).dot(a)).max_by(|x, y| x.abs().total_cmp(&y.abs())).filter(|d| d.abs() > 1e-7).map(|d| a * d.signum());
        let cone = matches!(topo.faces[i].kind, FaceKind::Cone { .. });
        let widest = ends.iter().map(|e| e.1).fold(0.0, f64::max);
        let open = ends.iter().filter_map(|(c, r, other)| {
            let n = far(*c)?;
            let free = if cone { *r > widest - 1e-9 } else { match topo.faces[*other].kind { FaceKind::Flat { normal } => normal.dot(n) > 0.0, FaceKind::Cone { .. } => topo.edges.iter().any(|e| e.faces.contains(other) && matches!(e.kind, EdgeKind::Circle { center, r: wide, .. } if (center - *c).dot(n) > 1e-7 && wide > *r)), _ => false } };
            free.then_some((*c, n))
        });
        // Of a hole that is open on both sides the upper end counts.
        let up = |n: Vec3| [n.z, n.y, n.x].into_iter().find(|v| v.abs() > 1e-9).unwrap_or(0.0);
        let Some(seat) = open.max_by(|a, b| up(a.1).total_cmp(&up(b.1))) else { return Err(Fail::op(format!("nothing can be put at {}: it has no round end that is open", what()), "select a whole hole or pin, such as round,concave,d=4, or a flat face")) };
        if let Some(other) = out.iter().find(|o| o.1.cross(seat.1).norm() < 1e-9 && (o.0 - seat.0).cross(seat.1).norm() < 1e-6) {
            if other.0.dist(seat.0) < 1e-6 { continue; }
            return Err(Fail::op("{sel} is ambiguous: it matches several faces around the same axis", "add d= for the one that is meant"));
        }
        out.push(seat);
    }
    Ok(out)
}

/// Where a hole starts, and how far the drill also reaches outwards from there: on a round place the
/// material beside its middle would stay otherwise.
type Start = (Vec3, f64);

/// Where each hole starts and which way is out.
fn starts<K: Kernel>(k: &K, body: &[K::Body], topo: &Topo, spec: &HoleSpec, all: &Aabb3) -> Res<(Vec<Start>, Vec3)> {
    if let Sel::Side(side, high) = &spec.on {
        if let Some(at) = &spec.at { return from_side(k, body, topo, spec, all, (*side, *high), at); }
        // A side without a flat face, such as the top of a ball: in the middle of the body.
        if pick(&spec.on, topo, What::Faces).is_err() { return from_side(k, body, topo, spec, all, (*side, *high), &[HolePoint::Space((all.min + all.max) * 0.5)]); }
    }
    let (p0, n) = one_plane(topo, &spec.on, spec.at.is_none())?;
    let main = (0..3).find(|i| axis(n, *i).abs() > 1.0 - 1e-12);
    let points: Vec<Vec3> = match &spec.at {
        None => vec![p0],
        Some(v) => v.iter().map(|p| match p {
            HolePoint::Space(p) => Ok(*p - n * (*p - p0).dot(n)),
            HolePoint::Flat(q) => match main {
                Some(0) => Ok(Vec3::new(p0.x, q.x, q.y)),
                Some(1) => Ok(Vec3::new(q.x, p0.y, q.y)),
                Some(_) => Ok(Vec3::new(q.x, q.y, p0.z)),
                None => Err(Fail::op("the face is tilted, so a hole there needs 3 coordinates", "write at=[x,y,z]")),
            },
        }).collect::<Res<_>>()?,
    };
    let hit = pick(&spec.on, topo, What::Faces)?;
    let area = hit.iter().fold(Aabb3::EMPTY, |b, i| b.union(topo.faces[*i].bounds));
    for p in &points {
        if !area.inflate(1e-6).contains(*p) {
            let r = |lo: f64, hi: f64| format!("{}..{}", num(lo), num(hi));
            let span: Vec<String> = [("x", area.min.x, area.max.x), ("y", area.min.y, area.max.y), ("z", area.min.z, area.max.z)].iter().filter(|s| s.2 - s.1 > 1e-6).map(|s| format!("{} {}", s.0, r(s.1, s.2))).collect();
            return Err(Fail::op(format!("the hole at {} is off the face {{sel}}", point(*p)), format!("at= takes model coordinates; the face spans {}", span.join(", "))));
        }
    }
    Ok((points.into_iter().map(|p| (p, 0.0)).collect(), n))
}

/// A drill that comes from one side starts at the first flat face it meets: in the disc of a
/// flange that lies lower than its hub, or on the floor of a pocket.
fn from_side<K: Kernel>(k: &K, body: &[K::Body], topo: &Topo, spec: &HoleSpec, all: &Aabb3, (side, high): (usize, bool), at: &[HolePoint]) -> Res<(Vec<Start>, Vec3)> {
    let n = [Vec3::X, Vec3::Y, Vec3::Z][side] * if high { 1.0 } else { -1.0 };
    let outside = if high { axis(all.max, side) } else { axis(all.min, side) };
    let mut flat: Vec<(f64, &Aabb3)> = topo.faces.iter().filter_map(|f| match f.kind { FaceKind::Flat { normal } if normal.dot(n) > 1.0 - 1e-12 => Some((f.mid.dot(n), &f.bounds)), _ => None }).collect();
    flat.sort_by(|a, b| b.0.total_cmp(&a.0));
    let near = |b: &Aabb3, p: Vec3| (0..3).all(|i| i == side || (axis(p, i) >= axis(b.min, i) - 1e-6 && axis(p, i) <= axis(b.max, i) + 1e-6));
    let points = at.par_iter().map(|p| {
        let mut p = match p {
            HolePoint::Space(p) => *p,
            HolePoint::Flat(q) => match side { 0 => Vec3::new(0.0, q.x, q.y), 1 => Vec3::new(q.x, 0.0, q.y), _ => Vec3::new(q.x, q.y, 0.0) },
        };
        p += n * (outside * if high { 1.0 } else { -1.0 } - p.dot(n));
        let place = || { let c: Vec<String> = (0..3).filter(|i| *i != side).map(|i| num(axis(p, i))).collect(); c.join(",") };
        if !near(all, p) {
            let span: Vec<String> = (0..3).filter(|i| *i != side).map(|i| format!("{} {}..{}", ["x", "y", "z"][i], num(axis(all.min, i)), num(axis(all.max, i)))).collect();
            return Err(Fail::op(format!("the hole at [{}] misses the body", place()), format!("at= takes model coordinates; the body spans {}", span.join(", "))));
        }
        let mut below = flat.iter().filter(|f| near(f.1, p)).map(|f| p + n * (f.0 - p.dot(n)));
        let step = n * (1e-6 * (1.0 + all.size().norm()));
        let filled = |q: Vec3| -> Res<bool> { for b in body { if k.contains(b, q)? { return Ok(true); } } Ok(false) };
        for q in below.clone() { if filled(q - step)? && !filled(q + step)? { return Ok((q, 0.0)); } }
        // Over an opening: at the level of the face around it.
        if let Some(q) = below.next() { return Ok((q, 0.0)); }
        // A curved face, as across a shaft: from outside.
        if spec.depth.is_none() && spec.cbore.is_none() && spec.csink.is_none() { return Ok((p + n, 0.0)); }
        // Depths count from where the middle of the drill meets the material.
        let long = axis(all.max, side) - axis(all.min, side);
        let mut out = 0.0;
        for i in 1..=500 {
            let mut into = long * f64::from(i) / 500.0;
            if !filled(p - n * into)? { out = into; continue; }
            for _ in 0..40 { let m = f64::midpoint(out, into); if filled(p - n * m)? { into = m; } else { out = m; } }
            return Ok((p - n * into, into + 1.0));
        }
        Err(Fail::op(format!("the hole at [{}] meets no material from that side", place()), "move it, or cut a cylinder"))
    }).collect::<Res<_>>()?;
    Ok((points, n))
}

fn hole<K: Kernel>(k: &K, cx: &Ctx, body: &[K::Body], topo: &Topo, spec: &HoleSpec) -> Res<Val<K::Body>> {
    if body.iter().any(|b| k.mass(b).is_ok_and(|m| m.volume == 0.0)) { return Err(Fail::op("a surface has no material to drill", "cut it with a cylinder, or make it solid first with .thicken(t)")); }
    let b = bounds(k, body)?;
    let (points, n) = starts(k, body, topo, spec, &b)?;
    let corners: Vec<Vec3> = (0..8).map(|i| Vec3::new(if i & 1 == 0 { b.min.x } else { b.max.x }, if i & 2 == 0 { b.min.y } else { b.max.y }, if i & 4 == 0 { b.min.z } else { b.max.z })).collect();
    let tools: Vec<Vec<K::Body>> = points.par_iter().map(|(p, up)| {
        // A through hole ends 1 mm outside, so that no face of the tool lies on the body.
        let depth = spec.depth.unwrap_or_else(|| corners.iter().map(|c| (*p - *c).dot(n)).fold(0.0, f64::max) + 1.0);
        let f = Frame::from_z(*p, -n).ok_or_else(internal)?;
        let high = Frame::from_z(*p + n * *up, -n).ok_or_else(internal)?;
        let mut v = vec![k.cylinder(cx, &high, spec.d / 2.0, depth + up)?];
        if let Some((d, deep)) = spec.cbore { v.push(k.cylinder(cx, &high, d / 2.0, deep + up)?); }
        if let Some((d, angle)) = spec.csink {
            v.push(k.cone(cx, &f, d / 2.0, spec.d / 2.0, (d - spec.d) / 2.0 / (angle / 2.0).tan())?);
            if *up > 0.0 { v.push(k.cylinder(cx, &high, d / 2.0, *up)?); }
        }
        Ok(v)
    }).collect::<Res<_>>()?;
    let tools: Vec<&K::Body> = tools.iter().flatten().collect();
    let out = k.boolean(cx, BoolOp::Difference, &body.iter().collect::<Vec<_>>(), &tools)?;
    if let Some((_, text, _)) = skin(k, &out, &tools) { cx.remark(text, "leave out depth= to drill right through"); }
    if out.is_empty() { return Err(Fail::op("the hole removes the whole body", "make it smaller")); }
    let volume = |v: &[K::Body]| v.iter().map(|b| k.mass(b).map(|m| m.volume)).sum::<Result<f64, _>>();
    let before = volume(body)?;
    if before - volume(&out)? <= 1e-9 * before { return Err(Fail::op("the hole cuts nothing", "check at= and depth=; there is no material")); }
    Ok(Val::Body(Arc::new(out)))
}

/// Used where a length must be a real one before the kernel is asked.
pub fn is_length(x: f64) -> bool { x > tol::LINEAR && x <= tol::MAX_COORD }
