//! Tilts upright faces, as a mould needs it. Each gets a new surface through its outline at the
//! level that keeps its size, and `grow` finds all edges and corners again.
use crate::body::{Body, all};
use crate::fail::{Explain, Res};
use crate::geom::{Axes, Surf, SurfKind};
use crate::score::KEPT;
use crate::grow::{F, Moved, Net, elementary, say, stopped};
use kern_math::{Frame, Vec3};
use kern_script::kernel::{Bend, Ctx, KernelError};
use occt_extrema2::brep_extrema::DistShapeShape;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_topo::{Builder, ShapeEnum};

const FIRST: &str = "draft first, then round the edges";
/// Faces closer than this touch.
const TOUCH: f64 = 1e-7;

/// The chosen faces, and all that go over smoothly into them: they would come apart otherwise. A face that was divided on
/// purpose is tilted from that line on.
pub fn together(b: &Body, faces: &[usize]) -> Res<Vec<bool>> {
    let mut on = vec![false; b.parts.faces.len()];
    for f in faces { *on.get_mut(*f).because("internal error: no such face")? = true; }
    let smooth: Vec<[usize; 2]> = b.edges()?.iter().zip(&b.edge_tags).filter(|(e, t)| e.bend == Bend::Smooth && !t.contains(&KEPT)).map(|(e, _)| e.faces).collect();
    loop {
        let mut more = false;
        for [x, y] in &smooth { if on[*x] != on[*y] { (on[*x], on[*y], more) = (true, true, true); } }
        if !more { return Ok(on); }
    }
}

/// How a face turns: until it has this angle to the way the body gets narrower.
#[derive(Clone, Copy, Debug)]
pub enum How {
    /// About its outline in the plane of a frame, towards the axis of it.
    Level(Frame, f64),
    /// About a straight line on it, which may go up and down.
    About { p: Vec3, t: Vec3, up: Vec3, angle: f64 },
}

fn turn(f: &mut F, how: How) -> Res<()> {
    let (p, t, up, angle) = match how { How::Level(n, a) => return tilt(f, &n, a), How::About { p, t, up, angle } => (p, t, up, angle) };
    let rise = t.dot(up);
    let (x, lean) = ((up - t * rise).normalized().because("the line goes along the pull direction")?, angle.sin() / (1.0 - rise * rise).sqrt());
    if lean.abs() > 1.0 - 1e-6 { return Err(KernelError::failed("the parting line is too steep for this angle").hint("use a smaller angle, or a line that rises less")); }
    let y = t.cross(x);
    f.out = x * lean + y * ((1.0 - lean * lean).sqrt() * if y.dot(f.out) < 0.0 { -1.0 } else { 1.0 });
    let z = if f.turned { -f.out } else { f.out };
    f.surf = Surf::of(&Builder.make_face(Some(elementary(SurfKind::Plane, &Axes { o: p, x: t, y: z.cross(t), z })?), 1e-7))?;
    f.tilted = true;
    Ok(())
}

/// Gives a face its new surface.
fn tilt(f: &mut F, neutral: &Frame, angle: f64) -> Res<()> {
    let (up, at) = (neutral.z(), f.surf.at);
    let (kind, at) = match f.surf.kind {
        SurfKind::Plane => {
            let lean = f.out.dot(up);
            let Some(side) = (f.out - up * lean).normalized().filter(|s| s.dot(f.out) > 1e-9) else { return Err(KernelError::failed("a face square to the pull direction cannot be tilted").hint("select side faces, or give pull= another direction")) };
            // Where the old plane goes through the level that stays.
            let rise = (neutral.origin() - at.o).dot(up);
            let o = at.o + up * rise - side * (rise * lean / side.dot(f.out));
            f.out = side * angle.cos() + up * angle.sin();
            let (x, z) = (up.cross(side), if f.turned { -f.out } else { f.out });
            (SurfKind::Plane, Axes { o, x, y: z.cross(x), z })
        }
        SurfKind::Cylinder { .. } | SurfKind::Cone { .. } => {
            if at.z.cross(up).norm() > 1e-9 { return Err(KernelError::failed("a round face can only be tilted along its axis").hint(FIRST)); }
            let h = (neutral.origin() - at.o).dot(at.z);
            let r = match f.surf.kind { SurfKind::Cone { r, sin, cos } => r + h * sin / cos, SurfKind::Cylinder { r } => r, _ => 0.0 };
            if r < TOUCH { return Err(KernelError::failed("a cone ends below the level that keeps its size").hint("give at= a point where all faces have a size")); }
            // Outwards from the axis the part gets smaller, and a hole wider.
            let (sin, cos) = (-f.side * angle * at.z.dot(up).signum()).sin_cos();
            (SurfKind::Cone { r, sin, cos }, Axes { o: at.o + at.z * h, ..at })
        }
        _ => return Err(KernelError::failed("only flat, round and cone faces can be tilted, and what goes over smoothly into them").hint(FIRST)),
    };
    f.surf = Surf::of(&Builder.make_face(Some(elementary(kind, &at)?), 1e-7))?;
    f.tilted = true;
    Ok(())
}

/// Two faces that are no neighbours but touch, one of them in `near`.
pub fn touching(old: &Body, new: &Body, m: &Moved, near: &[bool]) -> Res<Option<String>> {
    let (info, at) = (new.faces()?, new.parts.face_index());
    let place: Vec<Option<usize>> = m.faces.iter().map(|f| at.get(f.as_ref()?.as_shape())).collect();
    let corners: Vec<_> = new.parts.faces.iter().map(|f| all(f.as_shape(), ShapeEnum::Vertex)).collect();
    let gap = |b: &Body, i: usize, j: usize| -> Option<f64> {
        let mut d = DistShapeShape::new(b.parts.faces[i].as_shape(), b.parts.faces[j].as_shape(), ExtFlag::Min, ExtAlgo::Grad, 1).ok()?;
        if !d.is_done() { d.perform().ok()?; }
        d.value().ok()
    };
    for i in 0..place.len() {
        for j in 0..i {
            let (Some(p), Some(q)) = (place[i], place[j]) else { continue };
            if !(near[i] || near[j]) || !info[p].bounds.intersects(&info[q].bounds) { continue; }
            if corners[p].iter().any(|v| corners[q].iter().any(|w| v.is_same(w))) { continue; }
            if gap(new, p, q).is_some_and(|d| d < TOUCH) && gap(old, i, j).is_none_or(|d| d > TOUCH) {
                let (a, b) = (&info[p].bounds, &info[q].bounds);
                return Ok(Some(say((a.min.max(b.min) + a.max.min(b.max)) * 0.5)));
            }
        }
    }
    Ok(None)
}

/// Tilts faces by `angle` towards the axis of `neutral`; they keep their size in its plane. They
/// belong to this step too from now on.
pub fn draft(cx: &Ctx, b: &Body, faces: &[usize], neutral: &Frame, angle: f64) -> Res<Body> {
    let on = together(b, faces)?;
    lean(cx, b, faces, &|i| on[i].then_some(How::Level(*neutral, angle)))
}

/// Turns each face its own way; `faces` are those that were asked for. What goes on smoothly over an edge has to turn alike.
pub fn lean(cx: &Ctx, b: &Body, faces: &[usize], how: &dyn Fn(usize) -> Option<How>) -> Res<Body> {
    let mut net = Net::of(b, &vec![0.0; b.parts.faces.len()], &[])?;
    for (i, f) in net.f.iter_mut().enumerate() { if let Some(h) = how(i) { turn(f, h).map_err(|e| if faces.contains(&i) { e } else { KernelError::failed("these faces go on smoothly into others that cannot be tilted").hint(FIRST) })?; } }
    let m = Moved::of(b, net).map_err(stopped)?;
    let new = m.body(b, Some(cx.feature))?;
    match touching(b, &new, &m, &m.net.f.iter().map(|f| f.tilted).collect::<Vec<_>>())? { Some(p) => Err(KernelError::failed(format!("faces would run into each other near {p}"))), None => Ok(new) }
}
