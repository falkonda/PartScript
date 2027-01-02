//! Tilts faces to both sides of a parting line, as the two halves of a mould need it. Where the line can stay it does: the faces are
//! divided along it, and each piece turns about its own part of the line. That is exact where the line runs level, and where it goes
//! straight through a flat face. Any other line, such as one with steps, gets ledges: each half keeps its size at one common height,
//! and where they meet higher or lower than that, one reaches over the other, in the parting surface.
use crate::body::Body;
use crate::boolean::boolean;
use crate::fail::{Explain, Res, note, short};
use crate::geom::{Curve, SurfKind, Surf};
use crate::heal::middle;
use crate::measure::Skin;
use crate::score::KEPT;
use crate::tilt::{How, lean, together};
use kern_math::{Frame, Vec3};
use kern_script::kernel::{Bend, BoolOp, By, Ctx, KernelError, Parting};
use occt_extrema2::brep_extrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_topo::{Face, Orientation};

/// Heights closer than this are one.
const LEVEL: f64 = 1e-7;
const MISSED: &str = "the parting line does not go through the body";

/// A place inside a face, and where the face looks there.
fn inner(f: &Face) -> Option<(Vec3, Vec3)> { middle(f).map(|(p, _, n)| (p, if f.as_shape().orientation() == Orientation::Reversed { -n } else { n })) }

/// Which faces of `c` are pieces of these of `b`, or grew from them without moving.
fn pieces(c: &Body, b: &Body, faces: &[usize]) -> Res<Vec<usize>> {
    let info = b.faces()?;
    let skins: Vec<(usize, Skin)> = faces.iter().map(|i| Ok((*i, Skin::of(b.face(*i)?)?))).collect::<Res<_>>()?;
    let mut out = vec![];
    for (i, f) in c.parts.faces.iter().enumerate() {
        let Some((p, n)) = inner(f) else { continue };
        let v = crate::profile::vertex(p);
        for (k, s) in &skins {
            if !info[*k].bounds.inflate(1e-5).contains(p) { continue; }
            let q = s.foot(p);
            if s.surf.d0(q.x, q.y).dist(p) > 1e-5 || s.normal(q.x, q.y).is_none_or(|m| m.dot(n) < 0.999) { continue; }
            let mut d = DistShapeShape::new(v.as_shape(), b.parts.faces[*k].as_shape(), ExtFlag::Min, ExtAlgo::Grad, 1).because(MISSED)?;
            if !d.is_done() { d.perform().because(MISSED)?; }
            if d.value().is_ok_and(|d| d < 1e-5) { out.push(i); break; }
        }
    }
    Ok(out)
}

/// One way the line runs over a face: level, or straight up or down a flat one.
fn way(c: &Body, face: usize, lines: &[(Curve, [usize; 2])], up: Vec3, level: f64, angle: f64) -> Option<How> {
    let pts: Vec<Vec3> = lines.iter().filter(|l| l.1.contains(&face)).flat_map(|(c, _)| (0..=8).map(move |i| c.d0(c.a + (c.b - c.a) * i as f64 / 8.0))).collect();
    let (lo, hi) = pts.iter().map(|p| p.dot(up)).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), h| (a.min(h), b.max(h)));
    if pts.is_empty() || hi - lo < LEVEL { return Some(How::Level(Frame::from_z(up * if pts.is_empty() { level } else { 0.5 * (lo + hi) }, up)?, angle)); }
    let far = pts.iter().copied().max_by(|a, b| a.dist(pts[0]).total_cmp(&b.dist(pts[0])))?;
    let t = (far - pts[0]).normalized()?;
    let flat = Surf::of(c.face(face).ok()?).ok().is_some_and(|s| matches!(s.kind, SurfKind::Plane));
    (flat && t.cross(up).norm() > 1e-6 && pts.iter().all(|p| (*p - pts[0]).cross(t).norm() < LEVEL)).then_some(How::About { p: pts[0], t, up, angle })
}

/// How each piece of the divided body turns if the line stays, or none if it cannot.
fn standing(c: &Body, on: &[bool], above: &[bool], lines: &[(Curve, [usize; 2])], q: &Turn, level: f64) -> Res<Option<Vec<Option<How>>>> {
    let each: Vec<Option<How>> = (0..on.len()).map(|i| {
        let (up, angle) = if above[i] { (q.pull, q.above) } else { (-q.pull, q.below) };
        if on[i] { way(c, i, lines, up, if above[i] { level } else { -level }, angle) } else { None }
    }).collect();
    if on.iter().zip(&each).any(|(o, e)| *o && e.is_none()) { return Ok(None); }
    // what goes on smoothly has to turn alike
    let same = |x: &How, y: &How| match (x, y) { (How::Level(a, s), How::Level(b, t)) => s == t && a.z().dot(b.z()) > 0.0 && (a.origin() - b.origin()).dot(a.z()).abs() < LEVEL, _ => false };
    let apart = c.edges()?.iter().zip(&c.edge_tags).any(|(e, t)| e.bend == Bend::Smooth && !t.contains(&KEPT) && e.faces[0] != e.faces[1] && matches!((&each[e.faces[0]], &each[e.faces[1]]), (Some(x), Some(y)) if !same(x, y)));
    Ok((!apart).then_some(each))
}

struct Turn { pull: Vec3, above: f64, below: f64 }

/// The height at which most of the line runs level, or halfway if it never does.
fn common(lines: &[(Curve, [usize; 2])], pull: Vec3) -> Option<f64> {
    let mut at: Vec<(f64, f64)> = vec![];
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for (c, _) in lines {
        let h: Vec<f64> = (0..=8).map(|i| c.d0(c.a + (c.b - c.a) * i as f64 / 8.0).dot(pull)).collect();
        let (a, b) = h.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), h| (a.min(*h), b.max(*h)));
        (lo, hi) = (lo.min(a), hi.max(b));
        if b - a < LEVEL { match at.iter_mut().find(|x| (x.0 - a).abs() < LEVEL) { Some(x) => x.1 += c.length(), None => at.push((a, c.length())) } }
    }
    at.into_iter().reduce(|x, y| if y.1 > x.1 * (1.0 + 1e-9) || y.1 > x.1 * (1.0 - 1e-9) && y.0 < x.0 { y } else { x }).map(|x| x.0).or((lo <= hi).then_some(0.5 * (lo + hi)))
}

/// The tilted body, and what there is to say about it. `k` makes both angles smaller.
pub fn part(cx: &Ctx, b: &Body, faces: &[usize], how: &Parting<'_, Body>, k: f64) -> Res<(Body, Option<String>)> {
    let pull = how.pull.normalized().because("the pull direction has no length")?;
    let q = Turn { pull, above: k * how.above, below: k * how.below };
    // which side of the surface is above
    let looks = match &how.by { By::Plane(f) => f.z().dot(pull), By::Faces(o, i) => { let info = o.faces()?; let mut s = 0.0; for i in *i { if let Some((_, n)) = inner(o.face(*i)?) { s += n.dot(pull) * info[*i].area; } } s } };
    if looks.abs() < 1e-9 { return Err(KernelError::failed("the parting surface stands along the pull direction").hint("give pull= the way the upper half of the mould opens")); }
    let [mut low, mut high] = crate::cleave::split(cx, b, &how.by)?;
    if looks < 0.0 { std::mem::swap(&mut low, &mut high); }
    if low.is_empty() || high.is_empty() { return Err(KernelError::failed(MISSED).hint("move the parting plane or surface to where the two halves of the mould meet")); }
    let chosen: Vec<usize> = together(b, faces)?.iter().enumerate().filter(|x| *x.1).map(|x| x.0).collect();
    let c = match crate::score::score(cx, b, &chosen, std::slice::from_ref(&how.by)) { Ok(c) => c, Err(e) => { note("parting", &e.message); b.clone() } };
    let lines: Vec<(Curve, [usize; 2])> = c.edges()?.iter().zip(&c.edge_tags).zip(&c.parts.edges).filter(|((_, t), _)| t.contains(&KEPT) && t.contains(&cx.feature)).filter_map(|((i, _), e)| Some((Curve::of(&e.edge)?, i.faces))).collect();
    let flat = match &how.by { By::Plane(f) if f.z().cross(pull).norm() < 1e-9 => Some(f.origin().dot(pull)), _ => None };
    let given = how.level.map(|p| p.dot(pull));
    let level = match given.or(flat).or_else(|| common(&lines, pull)) { Some(h) => h, None => return Err(KernelError::failed("the parting line does not go through the chosen faces").hint("choose side faces that the line crosses")) };
    let away = given.is_some_and(|g| flat.is_some_and(|f| (f - g).abs() > LEVEL));
    let mut why = None;
    if how.ledges != Some(true) && !away && (flat.is_some() || !lines.is_empty()) {
        let mine = pieces(&c, b, &chosen)?;
        let mut on = vec![false; c.parts.faces.len()];
        for i in &mine { on[*i] = true; }
        let mut above = vec![false; on.len()];
        for h in &high { for i in pieces(&c, h, &(0..h.parts.faces.len()).collect::<Vec<_>>())? { above[i] = true; } }
        if let Some(each) = standing(&c, &on, &above, &lines, &q, level)? {
            match lean(cx, &c, &mine, &|i| each[i]) { Ok(r) => return Ok((r, None)), Err(e) => why = Some(e) }
        }
    }
    if how.ledges == Some(false) {
        return Err(why.unwrap_or_else(|| KernelError::failed("the parting line cannot stay where it is: it bends or jumps within a face").hint("allow ledges along the line, or lead it level or straight through each face")));
    }
    let stepped = || -> Res<(Body, Option<String>)> {
        let mut all = vec![];
        for (v, up, h, angle) in [(&low, -pull, -level, q.below), (&high, pull, level, q.above)] {
            for x in v {
                let on = pieces(x, b, &chosen)?;
                if on.is_empty() || angle == 0.0 { all.push(x.clone()); continue; }
                all.push(crate::tilt::draft(cx, x, &on, &Frame::from_z(up * h, up).because(MISSED)?, angle)?);
            }
        }
        let n = boolean(cx, BoolOp::Union, &[&all[0]], &all[1..].iter().collect::<Vec<_>>())?;
        let [n] = <[Body; 1]>::try_from(n).map_err(|_| KernelError::failed("the two sides of the parting line come apart"))?;
        let reach = lines.iter().flat_map(|(c, _)| (0..=8).map(move |i| c.d0(c.a + (c.b - c.a) * i as f64 / 8.0))).map(|p| (p.dot(pull) - level).abs()).fold(0.0, f64::max) * (q.above.tan() + q.below.tan()).abs();
        let said = (reach > LEVEL).then(|| format!("the parting line {}, so both sides keep their size at the height {} and ledges of up to {} lie along the line", if how.ledges == Some(true) || away { "gets ledges" } else { "is not level" }, short(level), short(reach)));
        Ok((n, said))
    };
    stepped().map_err(|e| why.unwrap_or(e))
}
