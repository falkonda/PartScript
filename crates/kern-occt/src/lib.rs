//! The scripting language on OCCT-Rust: real solids, measured, checked and exported.
//!
//! [`Occt`] implements [`kern_script::Kernel`]. Every operation leaves its inputs alone,
//! checks what the port returns, and gives an error rather than a wrong body.
#[macro_use]
extern crate smallvec;

mod again;
mod aside;
mod ask;
mod body;
mod boolean;
mod change;
mod chord;
mod cleave;
mod cross;
mod fail;
mod familiar;
pub mod file;
mod geom;
mod form;
mod fit;
mod flex;
mod grow;
mod guided;
mod heal;
mod join;
mod make;
mod merge;
mod matched;
mod near;
mod measure;
mod meet;
mod miss;
mod mono;
mod net;
mod over;
mod parting;
mod patch;
mod plate;
mod profile;
mod rail;
mod room;
mod reach;
mod rest;
mod ruled;
mod scale;
mod score;
pub mod show;
mod skin;
mod sheet;
mod spline;
mod span;
mod stamp;
mod sweep;
mod swell;
mod tilt;
mod tri;
mod tube;
mod worked;

pub use again::anew;
pub use ask::inside;
pub use body::Body;
pub use flex::{FINE, Flexed, Went, Zone};
pub use form::form;
pub use meet::meet;
pub use tri::Net;
pub use kern_mesh;
pub use profile::through;
pub use swell::{Course, Stand, courses};

use fail::Res;
use kern_math::{Aabb3, Frame, Transform, Vec3};
use kern_script::kernel::{Ball, BoolOp, By, Chamfer, Ctx, EdgeInfo, FaceInfo, Flex, Form, Format, Join, Law, Lead, Mass, MeshOp, Part, Parting, Path, Profile, Rail, Seam, Span, Strip, Wall, Walls};

/// How many threads the kernel itself may use, in the whole program; 0 means every core. Threads of the language are apart
/// from these: give [`kern_script::Options`] a pool of the same size.
pub fn set_threads(n: usize) { occt_parallel::set_threads(n); }

/// Like [`kern_script::Kernel::swell`], with a law of its own for runs of edges that come back to their start.
pub fn swell(cx: &Ctx, b: &Body, e: &[usize], law: &(dyn Fn(bool) -> Law + Sync)) -> Res<Body> { tri::plain(b)?; change::swell(cx, b, e, law) }
/// How long work may look for a size that fits after one did not, in milliseconds. It is 1200 if nobody says otherwise; a test
/// whose answer must not go by how busy the computer is gives it more.
pub fn patience(ms: u64) { change::patience(ms) }

/// Modelling through OCCT-Rust.
#[derive(Clone, Copy, Debug, Default)]
pub struct Occt;

/// Bends, twists, tapers or stretches a body, and says how exact that is and what each face was.
pub fn flexed(cx: &Ctx, b: &Body, f: &kern_script::kernel::Flex) -> fail::Res<Flexed> { fail::stoppable(cx, || fail::guard("the body cannot be bent so", || flex::flex(cx, b, f))) }
/// The angle from which on a body would run into itself when it is bent, in radians, if that is less than what is asked for.
pub fn too_far(cx: &Ctx, b: &Body, f: &kern_script::kernel::Flex) -> fail::Res<Option<f64>> { fail::stoppable(cx, || fail::guard("the body cannot be bent so", || flex::too_far(cx, b, f))) }
impl kern_script::Kernel for Occt {
    type Body = Body;

    fn cuboid(&self, cx: &Ctx, f: &Frame, size: Vec3) -> Res<Body> { fail::guard("the box cannot be built", || make::cuboid(cx, f, size)) }
    fn cylinder(&self, cx: &Ctx, f: &Frame, r: f64, h: f64) -> Res<Body> { fail::guard("the cylinder cannot be built", || make::cylinder(cx, f, r, h)) }
    fn cone(&self, cx: &Ctx, f: &Frame, r1: f64, r2: f64, h: f64) -> Res<Body> { fail::guard("the cone cannot be built", || make::cone(cx, f, r1, r2, h)) }
    fn sphere(&self, cx: &Ctx, f: &Frame, r: f64) -> Res<Body> { fail::guard("the sphere cannot be built", || make::sphere(cx, f, r)) }
    fn torus(&self, cx: &Ctx, f: &Frame, major: f64, minor: f64) -> Res<Body> { fail::guard("the torus cannot be built", || make::torus(cx, f, major, minor)) }
    fn extrude(&self, cx: &Ctx, p: &Profile, dir: Vec3) -> Res<Body> { fail::guard("the extrusion failed", || make::extrude(cx, p, dir)) }
    fn revolve(&self, cx: &Ctx, p: &Profile, origin: Vec3, axis: Vec3, angle: f64) -> Res<Body> { fail::guard("the revolution failed", || make::revolve(cx, p, origin, axis, angle)) }
    fn sweep(&self, cx: &Ctx, p: &Profile, path: &Path) -> Res<Body> { fail::stoppable(cx, || sweep::sweep(cx, p, path)) }
    fn loft(&self, cx: &Ctx, p: &[Profile], ruled: bool) -> Res<Body> { fail::stoppable(cx, || sweep::loft(cx, p, ruled)) }
    fn pull(&self, cx: &Ctx, p: &Path, dir: Vec3) -> Res<Body> { skin::extrude(cx, p, dir) }
    fn spin(&self, cx: &Ctx, p: &Path, origin: Vec3, axis: Vec3, angle: f64) -> Res<Body> { skin::revolve(cx, p, origin, axis, angle) }
    fn carry(&self, cx: &Ctx, p: &Path, way: &Path) -> Res<Body> { fail::stoppable(cx, || skin::sweep(cx, p, way)) }
    fn stretch(&self, cx: &Ctx, p: &[Path], ruled: bool) -> Res<Body> { fail::stoppable(cx, || skin::loft(cx, p, ruled)) }
    fn lead(&self, cx: &Ctx, form: &Form<'_>, by: &Lead<'_>) -> Res<Body> { fail::stoppable(cx, || guided::sweep(cx, form, by)) }
    fn span(&self, cx: &Ctx, by: &Span<'_>) -> Res<Body> { fail::stoppable(cx, || guided::loft(cx, by)) }
    fn flat(&self, cx: &Ctx, p: &Profile) -> Res<Body> { skin::flat(cx, p) }
    fn take(&self, cx: &Ctx, b: &Body, faces: &[usize]) -> Res<Vec<Body>> { tri::plain(b)?; skin::take(cx, b, faces) }
    fn thicken(&self, cx: &Ctx, b: &Body, front: f64, back: f64) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || skin::thicken(cx, b, front, back)) }
    fn sew(&self, cx: &Ctx, b: &[&Body], gap: f64) -> Res<Vec<Body>> { b.iter().try_for_each(|b| tri::plain(b))?; fail::stoppable(cx, || skin::sew(cx, b, gap)) }
    fn boolean(&self, cx: &Ctx, op: BoolOp, targets: &[&Body], tools: &[&Body]) -> Res<Vec<Body>> { if targets.iter().chain(tools).any(|b| b.net.is_some()) { return fail::stoppable(cx, || tri::boolean(cx, op, targets, tools)); } fail::stoppable(cx, || boolean::boolean(cx, op, targets, tools)) }
    fn skin(&self, out: &[Body], tools: &[&Body]) -> Option<(usize, String)> { miss::skin(out, tools) }
    fn section(&self, cx: &Ctx, b: &Body, plane: &Frame) -> Res<Vec<Body>> { fail::stoppable(cx, || if b.net.is_some() { tri::section(cx, b, plane) } else { boolean::section(cx, b, plane) }) }
    fn fillet(&self, cx: &Ctx, b: &Body, e: &[(usize, f64)]) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || change::fillet(cx, b, e, false)) }
    fn smooth(&self, cx: &Ctx, b: &Body, e: &[(usize, f64)]) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || change::fillet(cx, b, e, true)) }
    fn swell(&self, cx: &Ctx, b: &Body, e: &[usize], law: &Law) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || change::swell(cx, b, e, &|_| law.clone())) }
    fn chamfer(&self, cx: &Ctx, b: &Body, e: &[(usize, Chamfer)]) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || change::chamfer(cx, b, e)) }
    fn alone(&self, cx: &Ctx, b: &Body, e: &[(usize, Strip)]) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || change::alone(cx, b, e)) }
    fn shell(&self, cx: &Ctx, b: &Body, open: &[usize], t: f64) -> Res<Body> { self.hollow(cx, b, &Walls { open, wall: Wall { inside: t, outside: 0.0 }, own: &[] }) }
    fn hollow(&self, cx: &Ctx, b: &Body, w: &Walls<'_>) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || change::hollow(cx, b, w)) }
    fn offset(&self, cx: &Ctx, b: &Body, d: f64) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || if b.sheet { skin::offset(cx, b, d) } else { change::offset(cx, b, d) }) }
    fn scale(&self, _: &Ctx, b: &Body, at: Vec3, k: Vec3) -> Res<Body> { fail::guard("the body cannot be scaled", || if b.net.is_some() { tri::scale(b, at, k) } else { scale::scale(b, at, k) }) }
    fn flex(&self, cx: &Ctx, b: &Body, f: &Flex) -> Res<Body> { flexed(cx, b, f).map(|r| r.body) }
    fn split(&self, cx: &Ctx, b: &Body, by: &By<'_, Body>) -> Res<[Vec<Body>; 2]> { fail::stoppable(cx, || if b.net.is_some() { tri::split(cx, b, by) } else { knife(by)?; cleave::split(cx, b, by) }) }
    fn score(&self, cx: &Ctx, b: &Body, faces: &[usize], by: &[By<'_, Body>]) -> Res<Body> { tri::plain(b)?; by.iter().try_for_each(knife)?; fail::stoppable(cx, || score::score(cx, b, faces, by)) }
    fn form(&self, cx: &Ctx, c: &kern_form::Cage) -> Res<Vec<Body>> { fail::stoppable(cx, || form::cage(cx, c)) }
    fn extend(&self, cx: &Ctx, b: &Body, edges: &[usize], d: f64) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || skin::extend(cx, b, edges, d)) }
    fn patch(&self, cx: &Ctx, edges: &[(&Body, &[usize], Join)], lines: &[Path], inner: &[Path], full: f64) -> Res<Vec<Body>> { edges.iter().try_for_each(|e| tri::plain(e.0))?; fail::stoppable(cx, || patch::over(cx, edges, lines, inner, full)) }
    fn net(&self, cx: &Ctx, across: &[Rail<'_, Body>], along: &[Rail<'_, Body>]) -> Res<Body> { fail::stoppable(cx, || net::over(cx, across, along)) }
    fn fit(&self, cx: &Ctx, b: &Body, edges: &[usize], to: &Rail<'_, Body>, reach: f64) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || matched::onto(cx, b, edges, to, reach)) }
    fn untrim(&self, cx: &Ctx, b: &Body, edges: Option<&[usize]>) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || matched::untrim(cx, b, edges)) }
    fn seam(&self, b: &Body, edge: usize) -> Res<Seam> { tri::plain(b)?; join::inside(b, edge) }
    fn between(&self, a: &Body, edge: usize, b: &Body, edges: &[usize]) -> Res<Seam> { tri::plain(a)?; tri::plain(b)?; join::between(a, edge, b, edges) }
    fn ruled(&self, cx: &Ctx, b: &Body, edges: &[usize], along: Option<Vec3>, d: f64, angle: f64, other: bool) -> Res<Vec<Body>> { tri::plain(b)?; fail::stoppable(cx, || ruled::along(cx, b, edges, along, d, angle, other)) }
    fn remove(&self, cx: &Ctx, b: &Body, f: &[usize]) -> Res<Vec<Body>> { tri::plain(b)?; fail::stoppable(cx, || change::remove(cx, b, f)) }
    fn replace(&self, cx: &Ctx, b: &Body, f: &[usize], by: &By<'_, Body>) -> Res<Vec<Body>> { tri::plain(b)?; knife(by)?; fail::stoppable(cx, || change::replace(cx, b, f, by)) }
    fn push(&self, cx: &Ctx, b: &Body, f: &[usize], d: f64) -> Res<Vec<Body>> { tri::plain(b)?; fail::stoppable(cx, || change::push(cx, b, f, d)) }
    fn draft(&self, cx: &Ctx, b: &Body, f: &[usize], neutral: &Frame, angle: f64) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || change::draft(cx, b, f, neutral, angle)) }
    fn part(&self, cx: &Ctx, b: &Body, f: &[usize], how: &Parting<'_, Body>) -> Res<Body> { tri::plain(b)?; knife(&how.by)?; fail::stoppable(cx, || change::part(cx, b, f, how)) }
    fn roll(&self, cx: &Ctx, b: &Body, from: &[usize], to: &[usize], ball: Ball<'_>) -> Res<Body> { tri::plain(b)?; fail::stoppable(cx, || change::roll(cx, b, from, to, ball)) }
    fn mesh(&self, cx: &Ctx, b: &Body, op: &MeshOp) -> Res<Body> { fail::stoppable(cx, || tri::work(cx, b, op)) }
    fn transform(&self, _: &Ctx, b: &Body, t: &Transform, relabel: &[(u32, u32)]) -> Res<Body> { fail::guard("the body cannot be moved", || change::transform(b, t, relabel)) }
    fn faces(&self, b: &Body) -> Res<Vec<FaceInfo>> { Ok(b.faces()?.to_vec()) }
    fn edges(&self, b: &Body) -> Res<Vec<EdgeInfo>> { Ok(b.edges()?.to_vec()) }
    fn mass(&self, b: &Body) -> Res<Mass> { b.mass() }
    fn squares(&self, b: &Body) -> Res<[f64; 6]> { measure::squares(b) }
    fn bounds(&self, b: &Body) -> Res<Aabb3> { b.bounds() }
    fn distance(&self, _: &Ctx, a: &Body, b: &Body) -> Res<f64> { if a.net.is_some() || b.net.is_some() { return tri::distance(a, b); } ask::distance(a, b) }
    fn contains(&self, b: &Body, p: Vec3) -> Res<bool> { ask::contains(b, p) }
    fn check(&self, b: &Body) -> Res<Vec<String>> { if b.net.is_some() { tri::check(b) } else { ask::check(b) } }
    fn write(&self, cx: &Ctx, format: Format, parts: &[Part<'_, Body>]) -> Res<Vec<u8>> { ask::write(cx, format, parts) }
    fn read(&self, cx: &Ctx, bytes: &[u8]) -> Res<Vec<Body>> { match tri::read(cx, bytes) { Some(r) => r, None => file::bodies(cx, bytes) } }
    fn size(&self, b: &Body) -> usize {
        // one without many faces may be a mesh or a copy, all others need not be woken
        let [faces, edges] = b.count();
        if faces < 2 && let Some(n) = &b.net { let (m, t) = n.source(); return if *t == Transform::IDENTITY { 24 * m.p.len() + 12 * m.t.len() + 4096 } else { 2048 + 24 * m.p.len() }; }
        // what is shared with the body before it is counted there, and what comes and goes is not counted
        let [f, e] = b.news();
        4096 * (f + 1) + 1024 * e + 100 * (faces + edges)
    }
}

/// A mesh cannot be what others are cut along.
fn knife(by: &By<'_, Body>) -> Res<()> { match by { By::Faces(b, _) => tri::plain(b), By::Plane(_) => Ok(()) } }
