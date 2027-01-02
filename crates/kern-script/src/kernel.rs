//! What the language needs from a modelling kernel. The runner is generic over this
//! trait; [`crate::Recorder`] is a stand-in for tests.
//!
//! Rules for an implementation:
//! - Lengths are mm, angles radians, vectors finite. Every operation is a pure function
//!   of its arguments (except `cx.cancel`): same input, same output, on any number of
//!   threads. The runner calls operations at the same time and caches what they return.
//! - Every face and edge that an operation creates carries `Origin::feature == cx.feature`.
//!   Faces and edges it only trims or splits keep their origin. A boolean gives the edges
//!   where different operands meet `cx.feature`.
//! - An operation that cannot do what it was asked returns an error, never a partial body.
//!   What it did, but only roughly, it tells with [`Ctx::remark`].
use kern_math::{Aabb3, Frame, Point2, Point3, Transform, Vec2, Vec3};
pub use crate::nurbs::{Nurbs, Pole};
use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

/// Same meaning as `kern_topo::Origin`: the operation that made an entity, and its role there.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Origin {
    pub feature: u32,
    pub role: u32,
}

/// Stops a run from outside. Clones share one flag.
#[derive(Clone, Debug, Default)]
pub struct Cancel {
    flag: Arc<AtomicBool>,
    /// Set by the runner itself, when a limit is reached.
    abort: Arc<AtomicBool>,
    deadline: Option<Instant>,
}

impl Cancel {
    pub fn new() -> Self { Self::default() }
    pub fn cancel(&self) { self.flag.store(true, Ordering::Relaxed); }
    /// True once cancelled or past the run's time limit. Cheap enough for inner loops.
    pub fn is_cancelled(&self) -> bool { self.flag.load(Ordering::Relaxed) || self.aborted() || self.timed_out() }
    /// The same flag with this run's own limits.
    pub(crate) fn for_run(&self, deadline: Option<Instant>) -> Self { Self { flag: self.flag.clone(), abort: Arc::default(), deadline } }
    pub(crate) fn abort(&self) { self.abort.store(true, Ordering::Relaxed); }
    pub(crate) fn aborted(&self) -> bool { self.abort.load(Ordering::Relaxed) }
    pub(crate) fn timed_out(&self) -> bool { self.deadline.is_some_and(|d| Instant::now() >= d) }
}

/// Passed to every operation.
#[derive(Clone, Debug)]
pub struct Ctx {
    pub feature: u32,
    pub cancel: Cancel,
    /// An error only says what failed. Otherwise the kernel looks for what would have worked, which takes a while.
    pub brief: bool,
    remarks: Arc<Mutex<Vec<(String, String)>>>,
}

impl Ctx {
    pub fn new(feature: u32, cancel: Cancel) -> Self { Self { feature, cancel, brief: false, remarks: Arc::default() } }
    /// The same with [`Ctx::brief`] set or not.
    pub fn briefly(self, brief: bool) -> Self { Self { brief, ..self } }
    /// Becomes a warning about the operation if it succeeds, with a hint how to avoid it.
    pub fn remark(&self, text: impl Into<String>, hint: impl Into<String>) { if let Ok(mut r) = self.remarks.lock() { r.push((text.into(), hint.into())); } }
    /// All of them, in an order that does not depend on threads.
    pub fn remarks(&self) -> Vec<(String, String)> {
        let mut r = self.remarks.lock().map(|mut r| std::mem::take(&mut *r)).unwrap_or_default();
        r.sort();
        r.dedup();
        r
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorKind {
    /// The operation gave up because `cx.cancel` was set. Never cached.
    Cancelled,
    /// Valid input that this kernel cannot handle.
    Unsupported,
    /// The input has no valid result.
    Failed,
}

#[derive(Clone, Debug, PartialEq)]
pub struct KernelError {
    pub kind: ErrorKind,
    /// One short line without a trailing period: what failed and where.
    pub message: String,
    /// What to change in the script, if known.
    pub hint: Option<String>,
}

impl KernelError {
    pub fn failed(message: impl Into<String>) -> Self { Self { kind: ErrorKind::Failed, message: message.into(), hint: None } }
    pub fn unsupported(message: impl Into<String>) -> Self { Self { kind: ErrorKind::Unsupported, ..Self::failed(message) } }
    pub fn cancelled() -> Self { Self { kind: ErrorKind::Cancelled, ..Self::failed("cancelled") } }
    pub fn hint(self, h: impl Into<String>) -> Self { Self { hint: Some(h.into()), ..self } }
}

impl std::fmt::Display for KernelError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { f.write_str(&self.message) }
}
impl std::error::Error for KernelError {}

pub type KResult<T> = Result<T, KernelError>;

/// One piece of a 2D loop. Consecutive pieces share their end points exactly.
#[derive(Clone, Debug, PartialEq)]
pub enum Seg2 {
    Line { a: Point2, b: Point2 },
    /// From `a` to `b` around `center`, counter-clockwise if `ccw`. `a != b`.
    Arc { a: Point2, b: Point2, center: Point2, ccw: bool },
    /// Interpolates the points (at least 2, consecutive ones distinct).
    Spline(Vec<Point2>),
    /// Begins at its first pole and ends at its last one. One that ends where it begins is a whole loop by itself.
    Nurbs(Nurbs<Point2>),
    /// A whole loop by itself.
    Circle { center: Point2, r: f64, ccw: bool },
    /// A whole loop by itself: `center + cos(t) a + sin(t) b`, with `a` and `b` perpendicular.
    Ellipse { center: Point2, a: Vec2, b: Vec2 },
    /// From `a` to `b` on the ellipse `center + cos(t) u + sin(t) v`, with `t` growing. `u` and `v` are perpendicular.
    EllipseArc { a: Point2, b: Point2, center: Point2, u: Vec2, v: Vec2 },
}

impl Seg2 {
    /// Points along a free-form side, ends included, for a host that has only lines and arcs.
    /// `None` for the other pieces.
    pub fn points(&self) -> Option<Vec<Point2>> { crate::flat::free(self).then(|| crate::flat::rough(self)) }
}

/// A closed planar region: points are `frame.to_world([x, y, 0])`.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    pub frame: Frame,
    /// Counter-clockwise.
    pub outer: Vec<Seg2>,
    /// Clockwise. The kernel checks that they are inside `outer` and do not touch.
    pub holes: Vec<Vec<Seg2>>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Seg3 {
    Line { a: Point3, b: Point3 },
    /// The arc from `a` through `mid` to `b`.
    Arc { a: Point3, mid: Point3, b: Point3 },
    /// Through all points. It leaves and meets the pieces beside it without a corner.
    Spline(Vec<Point3>),
    /// Through all points like the spline of a shape: what lies beside it does not change it.
    Through(Vec<Point3>),
    Nurbs(Nurbs<Point3>),
    /// `frame.to_world([r cos t, r sin t, pitch t / 2pi])` for `t` in `0..=2pi * turns`.
    /// A negative `pitch` runs towards `-frame.z`, which makes a left-hand helix.
    /// `r` grows evenly by `grow` with each turn: on a cone, or flat as a spiral where `pitch` is zero.
    Helix { frame: Frame, r: f64, pitch: f64, turns: f64, grow: f64 },
}

/// A place on a helix, and its first three derivatives, all as the frame of the helix sees them.
pub fn wound(r: f64, pitch: f64, grow: f64, t: f64) -> [Vec3; 4] {
    let tau = std::f64::consts::TAU;
    let ((s, c), g, p) = (t.sin_cos(), grow / tau, pitch / tau);
    let r = r + g * t;
    [Vec3::new(r * c, r * s, p * t), Vec3::new(g * c - r * s, g * s + r * c, p), Vec3::new(-2.0 * g * s - r * c, 2.0 * g * c - r * s, 0.0), Vec3::new(-3.0 * g * c + r * s, -3.0 * g * s - r * c, 0.0)]
}

/// An open or closed run of pieces sharing end points.
#[derive(Clone, Debug, PartialEq)]
pub struct Path {
    pub segs: Vec<Seg3>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoolOp { Union, Difference, Intersection }

/// How a surface goes over into the one beside it: it only touches it, or has its direction too, or also bends as much.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Join { #[default] Touch, Tangent, Curved }

/// A line that a surface runs through: edges in a row, of a surface or of a solid, or a path.
#[derive(Clone, Copy, Debug)]
pub enum Line<'a, B> { Edges(&'a B, &'a [usize]), Path(&'a Path) }

/// Such a line, and how the surface leaves the faces beside it. `full` says how far it keeps their direction, 1 being round.
#[derive(Clone, Copy, Debug)]
pub struct Rail<'a, B> { pub line: Line<'a, B>, pub join: Join, pub full: f64 }

/// What a guide line does to a shape on its way: all of it grows and turns with the line, or it is only stretched towards the line, or it only
/// turns and keeps its size.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Grow { #[default] Even, Toward, Turn }

/// What is carried along or spanned: closed regions, which make solids, or lines, which make surfaces.
#[derive(Clone, Copy, Debug)]
pub enum Form<'a> { Shapes(&'a [Profile]), Lines(&'a [Path]) }

/// A way, and what a shape does on it: lines that it follows, or a twist in radians and the size at the end, both spread evenly.
#[derive(Clone, Copy, Debug)]
pub struct Lead<'a> { pub way: &'a Path, pub guides: &'a [Path], pub grow: Grow, pub twist: f64, pub scale: f64 }

/// A skin through several shapes that follows guide lines, or a middle line, or goes on from the last to the first one.
#[derive(Clone, Copy, Debug)]
pub struct Span<'a> { pub through: Form<'a>, pub guides: &'a [Path], pub grow: Grow, pub middle: Option<&'a Path>, pub ring: bool }

/// How two faces meet at one place of an edge: how far apart they are, the angle between them in radians, and how much each of them
/// bends square to the edge, as 1 / radius. Both have the same sign where they bend to the same side.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spot { pub at: Vec3, pub gap: f64, pub angle: f64, pub bend: [f64; 2] }

/// How two faces meet along a whole edge: the worst gap, angle and jump of the bend, and where they are. The jump is a part of the
/// stronger bend; one whose radius is more than ten times the size of the body counts as flat.
#[derive(Clone, Debug, PartialEq)]
pub struct Seam { pub gap: f64, pub angle: f64, pub jump: f64, pub at: [Vec3; 3], pub spots: Vec<Spot> }

/// What takes the place of faces: the surfaces of others, which go on as far as they have to, or a plane.
#[derive(Clone, Copy, Debug)]
pub enum By<'a, B> { Faces(&'a B, &'a [usize]), Plane(Frame) }

/// Tilts faces away from a line to both sides, as the two halves of a mould need it.
#[derive(Clone, Copy, Debug)]
pub struct Parting<'a, B> {
    /// Where the halves of the mould meet. The line is where this goes through the faces.
    pub by: By<'a, B>,
    /// The way the upper half opens; the lower one goes the other way.
    pub pull: Vec3,
    /// By how much the body gets narrower away from the line, in radians: on the side `pull` points to, and on the other one.
    pub above: f64,
    pub below: f64,
    /// A point at whose height both sides keep their size, if there are ledges. Otherwise the one where most of the line lies.
    pub level: Option<Vec3>,
    /// Whether ledges along the line are wanted. If not said, they come only where the line itself cannot stay.
    pub ledges: Option<bool>,
}

/// What makes the ball as large as it is that rolls from face to face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ball<'a> { Radius(f64), /// It touches these faces too, and they vanish under it.
    Over(&'a [usize]) }

/// How the radius of a round changes along a smooth run of edges.
#[derive(Clone, Debug, PartialEq)]
pub struct Law {
    /// Places as parts of the length of the run, from 0 to 1 and in this order, each with its radius.
    pub at: Vec<[f64; 2]>,
    /// Without a kink at the places, and level at both ends. Else the radius changes evenly from place to place.
    pub smooth: bool,
}

/// What replaces an edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Strip { Round(f64), Bevel(Chamfer) }

/// Distances from the edge along its two faces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chamfer {
    pub d1: f64,
    pub d2: f64,
    /// Face on which `d1` is measured. `None` only when `d1 == d2`.
    pub face: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FaceKind {
    /// `normal` points out of the material.
    Flat { normal: Vec3 },
    Cylinder { axis: Vec3, r: f64 },
    Cone { axis: Vec3, half_angle: f64 },
    Sphere { r: f64 },
    Torus { major: f64, minor: f64 },
    Other,
}

/// `index` in calls means the position in the list that `faces` returned.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceInfo {
    pub kind: FaceKind,
    /// Tight: a flat level face has `min.z == max.z` to within 1e-7.
    pub bounds: Aabb3,
    /// Middle of `bounds`; for a flat face, that point projected onto its plane.
    pub mid: Point3,
    pub area: f64,
    /// For a curved face: true if material is on the inside of the curve (a pin), false
    /// for a hole. `None` for flat and mixed faces.
    pub convex: Option<bool>,
    pub origin: Origin,
    /// Further features that own part of it, where touching faces in one plane or cylinder
    /// became one face, and those that tilted it.
    pub also: Vec<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EdgeKind {
    Line { dir: Vec3 },
    /// A full circle or an arc.
    Circle { center: Point3, axis: Vec3, r: f64 },
    Other,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bend { Convex, Concave, Smooth }

/// Real edges only: seams and degenerate edges are left out.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeInfo {
    pub kind: EdgeKind,
    /// Tight, as for faces.
    pub bounds: Aabb3,
    pub len: f64,
    /// Halfway along; the centre for a full circle.
    pub mid: Point3,
    pub bend: Bend,
    /// The edge is on a hole loop of a flat face.
    pub inner: bool,
    /// Faces on both sides, as indices.
    pub faces: [usize; 2],
    pub origin: Origin,
    /// As for faces.
    pub also: Vec<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mass {
    /// 0 for a sheet, such as a section.
    pub volume: f64,
    pub area: f64,
    /// Centroid of the volume, or of the area for a sheet.
    pub center: Point3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format { Step, Stl, /// Named parts for a slicer, the file type 3MF.
    ThreeMf,
    /// Named parts with colours for Blender and web pages, binary glTF 2.0.
    Glb,
    /// A picture.
    Png,
    /// A drawing with three views and sizes.
    Sheet(crate::sheet::Paper) }

/// What is done to a mesh, a body that is only triangles.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MeshOp {
    /// Makes one of a solid or a surface. The triangles are nowhere farther than `off` from it.
    Make { off: Option<f64> },
    /// Closes holes up to this wide, all of them without a number; turns and joins what faces the wrong way or runs through itself; and leaves out
    /// `loose` bits.
    Repair { holes: Option<f64>, loose: bool },
    /// Fewer triangles: so many, or as few as stay that near to the present ones.
    Reduce { count: Option<usize>, off: Option<f64> },
    /// Takes the noise out, `much` from 0 to 1. Edges that turn by more than `keep` stay, and nothing moves by more than `most`.
    Calm { much: f64, keep: f64, most: Option<f64> },
}

/// One named solid or group of solids in an export.
pub struct Part<'a, B> {
    pub name: &'a str,
    pub bodies: &'a [B],
}

/// What bends, twists, tapers or stretches a body between two planes.
#[derive(Clone, Debug, PartialEq)]
pub struct Flex {
    /// Its z runs along the body and begins at the first plane. It bends towards x, and what lies on z keeps its length.
    pub at: Frame,
    /// From the first plane to the second one.
    pub len: f64,
    pub how: Bow,
    pub hold: Hold,
}
/// Angles in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Bow {
    Bend { angle: f64 },
    /// Right-handed about z.
    Twist { angle: f64 },
    /// So many times as wide at the second plane, along x and along y.
    Taper { x: f64, y: f64 },
    /// So many times as long.
    Stretch { by: f64 },
}
/// What stays where it is. For a taper it is the plane where the width does not change.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Hold { #[default] Start, Middle, End }

/// How thick a wall is: so much inwards from the face that is there, and so much outwards.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wall { pub inside: f64, pub outside: f64 }
/// What becomes of the faces of a hollow body.
#[derive(Clone, Copy, Debug)]
pub struct Walls<'a> {
    /// Without a wall. If there are none, the result has a closed void.
    pub open: &'a [usize],
    /// All faces that have none of their own.
    pub wall: Wall,
    pub own: &'a [(usize, Wall)],
}

/// Every operation in `docs/DESIGN.md`. `Body` is one connected solid (or sheet).
pub trait Kernel: Send + Sync {
    type Body: Clone + Send + Sync;

    /// A corner at the frame origin, sides along its axes.
    fn cuboid(&self, cx: &Ctx, frame: &Frame, size: Vec3) -> KResult<Self::Body>;
    /// The base circle is centred on the frame origin; the axis is `frame.z`.
    fn cylinder(&self, cx: &Ctx, frame: &Frame, r: f64, h: f64) -> KResult<Self::Body>;
    /// Radius `r1` at the frame origin and `r2` at height `h`; one of them may be 0.
    fn cone(&self, cx: &Ctx, frame: &Frame, r1: f64, r2: f64, h: f64) -> KResult<Self::Body>;
    fn sphere(&self, cx: &Ctx, frame: &Frame, r: f64) -> KResult<Self::Body>;
    /// Around `frame.z`.
    fn torus(&self, cx: &Ctx, frame: &Frame, major: f64, minor: f64) -> KResult<Self::Body>;

    fn extrude(&self, cx: &Ctx, profile: &Profile, dir: Vec3) -> KResult<Self::Body>;
    /// `angle` in `(0, 2pi]`, right-handed about `axis`, which lies in the profile's plane.
    fn revolve(&self, cx: &Ctx, profile: &Profile, origin: Point3, axis: Vec3, angle: f64) -> KResult<Self::Body>;
    /// The profile is already placed at the start of the path, square to it.
    fn sweep(&self, cx: &Ctx, profile: &Profile, path: &Path) -> KResult<Self::Body>;
    fn loft(&self, cx: &Ctx, profiles: &[Profile], ruled: bool) -> KResult<Self::Body>;

    /// All tools at once. An empty result is `Ok(vec![])`.
    fn boolean(&self, cx: &Ctx, op: BoolOp, targets: &[&Self::Body], tools: &[&Self::Body]) -> KResult<Vec<Self::Body>>;
    /// After a cut: a tool that stopped only a hair before it came out of the body, and how thick the
    /// skin is that it left, such as `0.01 mm`.
    fn skin(&self, _out: &[Self::Body], _tools: &[&Self::Body]) -> Option<(usize, String)> { None }
    /// Flat sheets where the body meets the frame's xy plane.
    fn section(&self, cx: &Ctx, body: &Self::Body, plane: &Frame) -> KResult<Vec<Self::Body>>;

    fn fillet(&self, cx: &Ctx, body: &Self::Body, edges: &[(usize, f64)]) -> KResult<Self::Body>;
    /// Like a round, but without a jump in curvature where it meets the faces. The number is how far it
    /// reaches from the edge into each face.
    fn smooth(&self, cx: &Ctx, body: &Self::Body, edges: &[(usize, f64)]) -> KResult<Self::Body>;
    /// Rounds whose radius changes along each run of edges that go over into each other smoothly, beginning
    /// at the lower end of the run. For a level one the left end counts as the lower one, and else the front one.
    fn swell(&self, cx: &Ctx, body: &Self::Body, edges: &[usize], law: &Law) -> KResult<Self::Body>;
    fn chamfer(&self, cx: &Ctx, body: &Self::Body, edges: &[(usize, Chamfer)]) -> KResult<Self::Body>;
    /// Rounds and chamfers on these edges alone. The others go on along edges that join the chosen ones smoothly; these end where
    /// the faces do that they meet there.
    fn alone(&self, _cx: &Ctx, _body: &Self::Body, _edges: &[(usize, Strip)]) -> KResult<Self::Body> { Err(KernelError::unsupported("this kernel cannot stop a round where the edge goes on smoothly")) }
    /// Walls grow inward from the present faces. Without open faces the result has a closed void.
    fn shell(&self, cx: &Ctx, body: &Self::Body, open: &[usize], thickness: f64) -> KResult<Self::Body>;
    /// Like `shell`, with another wall for some faces, and walls that may grow outwards too. What goes over smoothly from a face with
    /// a wall of its own gets the same one, unless a round lies between them.
    fn hollow(&self, cx: &Ctx, body: &Self::Body, walls: &Walls<'_>) -> KResult<Self::Body> {
        if walls.own.is_empty() && walls.wall.outside == 0.0 { self.shell(cx, body, walls.open, walls.wall.inside) } else { Err(KernelError::unsupported("this kernel can only make walls of one thickness, inwards")) }
    }
    /// Moves every face outward by `d`, or inward if negative.
    fn offset(&self, cx: &Ctx, body: &Self::Body, d: f64) -> KResult<Self::Body>;
    /// Moves every place away from `at`, so that the body is `k` times as large along X, Y and Z. All factors are more than 0.
    /// The parts and their names stay. Circles become ellipses where the factors differ.
    fn scale(&self, cx: &Ctx, body: &Self::Body, at: Vec3, k: Vec3) -> KResult<Self::Body>;
    /// Bends, twists, tapers or stretches a body between two planes. What lies outside of them goes along as it is.
    fn flex(&self, _cx: &Ctx, _body: &Self::Body, _how: &Flex) -> KResult<Self::Body> { Err(KernelError::unsupported("this kernel cannot bend bodies")) }
    /// Tilts faces so the body gets narrower along `neutral.z` for a positive `angle`; the
    /// section in the frame's xy plane stays.
    fn draft(&self, cx: &Ctx, body: &Self::Body, faces: &[usize], neutral: &Frame, angle: f64) -> KResult<Self::Body>;
    /// A round from some faces to others that they do not touch. It covers whatever lies between them. Over a face, both may be left
    /// out: then they are its two long sides.
    fn roll(&self, _cx: &Ctx, _body: &Self::Body, _from: &[usize], _to: &[usize], _ball: Ball<'_>) -> KResult<Self::Body> { Err(KernelError::unsupported("this kernel cannot make a round from face to face")) }
    /// Tilts faces to both sides of a parting line.
    fn part(&self, _cx: &Ctx, _body: &Self::Body, _faces: &[usize], _how: &Parting<'_, Self::Body>) -> KResult<Self::Body> { Err(KernelError::unsupported("this kernel cannot tilt faces from a line")) }

    /// Takes faces away. Those around them grow or shrink along their own surfaces until the body is closed
    /// again. It may come apart.
    fn remove(&self, cx: &Ctx, body: &Self::Body, faces: &[usize]) -> KResult<Vec<Self::Body>>;
    /// Puts other surfaces in the place of faces, looking the same way. The faces around grow or shrink until they meet
    /// the new ones.
    fn replace(&self, cx: &Ctx, body: &Self::Body, faces: &[usize], by: &By<'_, Self::Body>) -> KResult<Vec<Self::Body>>;
    /// Moves faces by `d` along their normals, outwards if positive. The others stay on their surfaces and grow or shrink until they
    /// meet the moved ones again; rounds between them go along.
    fn push(&self, cx: &Ctx, body: &Self::Body, faces: &[usize], d: f64) -> KResult<Vec<Self::Body>>;

    /// The surface that a line leaves behind on its way along `dir`.
    fn pull(&self, cx: &Ctx, line: &Path, dir: Vec3) -> KResult<Self::Body>;
    /// The surface that a line leaves behind while it turns by `angle` in `(0, 2pi]`, right-handed about `axis`.
    fn spin(&self, cx: &Ctx, line: &Path, origin: Point3, axis: Vec3, angle: f64) -> KResult<Self::Body>;
    /// The surface that a line leaves behind on its way along another one.
    fn carry(&self, cx: &Ctx, line: &Path, way: &Path) -> KResult<Self::Body>;
    /// The surface through lines, one after the other.
    fn stretch(&self, cx: &Ctx, lines: &[Path], ruled: bool) -> KResult<Self::Body>;

    /// Carries one shape or line along a way and changes it as `by` says.
    fn lead(&self, _cx: &Ctx, _form: &Form<'_>, _by: &Lead<'_>) -> KResult<Self::Body> { Err(KernelError::unsupported("this kernel cannot change a shape on its way")) }
    /// Spans a skin that follows lines.
    fn span(&self, _cx: &Ctx, _by: &Span<'_>) -> KResult<Self::Body> { Err(KernelError::unsupported("this kernel cannot follow guide lines")) }

    /// The soft surface of a cage: solids where it is closed, surfaces else, one for each part that hangs together.
    fn form(&self, _cx: &Ctx, _cage: &kern_form::Cage) -> KResult<Vec<Self::Body>> { Err(KernelError::unsupported("this kernel cannot make forms")) }
    /// The profile itself as a flat surface.
    fn flat(&self, cx: &Ctx, profile: &Profile) -> KResult<Self::Body>;
    /// Some faces of a body as surfaces of their own.
    fn take(&self, cx: &Ctx, body: &Self::Body, faces: &[usize]) -> KResult<Vec<Self::Body>>;
    /// Makes a surface solid: `front` thick on the side its first face looks to, and `back` on the other.
    fn thicken(&self, cx: &Ctx, body: &Self::Body, front: f64, back: f64) -> KResult<Self::Body>;
    /// Cuts a body in two with a surface: the parts behind it, and those on the side its faces look to. What it does not touch is on one of them.
    fn split(&self, cx: &Ctx, body: &Self::Body, by: &By<'_, Self::Body>) -> KResult<[Vec<Self::Body>; 2]>;
    /// Divides faces along the lines where planes and surfaces meet them. A line may end on another one. The body stays as it is, in more pieces, and what is done to
    /// it later does not make them one again.
    fn score(&self, cx: &Ctx, body: &Self::Body, faces: &[usize], by: &[By<'_, Self::Body>]) -> KResult<Self::Body>;
    /// A surface that goes on by `d` beyond some of its open edges, or beyond all of them without `edges`; a negative `d` takes as much away.
    fn extend(&self, cx: &Ctx, body: &Self::Body, edges: &[usize], d: f64) -> KResult<Self::Body>;

    /// Surfaces over closed runs of edges and lines, one for each run. A `smooth` one goes over into the faces beside its edges without a
    /// kink, and `full` says how far it bulges then, 1 being round.
    fn patch(&self, cx: &Ctx, edges: &[(&Self::Body, &[usize], Join)], lines: &[Path], inner: &[Path], full: f64) -> KResult<Vec<Self::Body>>;
    /// A surface through the lines of `across`, one after the other, and through those of `along`, which cross them all. The first and
    /// the last of each may be edges whose faces it goes over into.
    fn net(&self, cx: &Ctx, across: &[Rail<'_, Self::Body>], along: &[Rail<'_, Self::Body>]) -> KResult<Self::Body>;
    /// Changes the surface beside these open edges of one face so that it meets another line as `to` says. `reach` is the part of it that
    /// changes, from the edge to the opposite one.
    fn fit(&self, cx: &Ctx, body: &Self::Body, edges: &[usize], to: &Rail<'_, Self::Body>, reach: f64) -> KResult<Self::Body>;
    /// A surface without its outlines, as large as it was made; with `edges` only without the holes that these belong to.
    fn untrim(&self, cx: &Ctx, body: &Self::Body, edges: Option<&[usize]>) -> KResult<Self::Body>;
    /// How the two faces meet in this edge.
    fn seam(&self, body: &Self::Body, edge: usize) -> KResult<Seam>;
    /// How the face at an edge meets those at edges of another body, which lie beside it.
    fn between(&self, a: &Self::Body, edge: usize, b: &Self::Body, edges: &[usize]) -> KResult<Seam>;

    /// Straight lines of the length `d` out of every place of some edges, one surface for each run of them. They leave at `angle` to the face
    /// beside the edge, away from it at 0 and upright on it at a quarter turn, or to the direction `along`. Of the two faces at each
    /// edge those on the side with the fewest guide the run, or those on the `other`.
    #[allow(clippy::too_many_arguments)]
    fn ruled(&self, cx: &Ctx, body: &Self::Body, edges: &[usize], along: Option<Vec3>, d: f64, angle: f64, other: bool) -> KResult<Vec<Self::Body>>;

    /// Joins surfaces along edges closer than `gap`. What is closed then comes back solid.
    fn sew(&self, cx: &Ctx, bodies: &[&Self::Body], gap: f64) -> KResult<Vec<Self::Body>>;

    /// Works on a mesh. All else that needs faces or edges gives an error for one.
    fn mesh(&self, _cx: &Ctx, _body: &Self::Body, _op: &MeshOp) -> KResult<Self::Body> { Err(KernelError::unsupported("this kernel knows no meshes")) }

    /// Moves the body and replaces `Origin::feature` by the second of the matching pair.
    /// `relabel` is sorted by its first member and covers every feature on the body.
    fn transform(&self, cx: &Ctx, body: &Self::Body, t: &Transform, relabel: &[(u32, u32)]) -> KResult<Self::Body>;

    fn faces(&self, body: &Self::Body) -> KResult<Vec<FaceInfo>>;
    fn edges(&self, body: &Self::Body) -> KResult<Vec<EdgeInfo>>;
    fn mass(&self, body: &Self::Body) -> KResult<Mass>;
    /// How the volume lies around its centre: the products of two coordinates measured from there, xx, yy, zz, yz, zx and xy,
    /// integrated over it. For a sheet, such as a section, the area takes its place.
    fn squares(&self, _body: &Self::Body) -> KResult<[f64; 6]> { Err(KernelError::failed("this kernel does not work out moments of inertia")) }
    fn bounds(&self, body: &Self::Body) -> KResult<Aabb3>;
    /// 0 if they touch or overlap.
    fn distance(&self, cx: &Ctx, a: &Self::Body, b: &Self::Body) -> KResult<f64>;
    /// True inside or on the surface.
    fn contains(&self, body: &Self::Body, p: Point3) -> KResult<bool>;
    /// One short line per defect; empty means valid.
    fn check(&self, body: &Self::Body) -> KResult<Vec<String>>;

    fn write(&self, cx: &Ctx, format: Format, parts: &[Part<'_, Self::Body>]) -> KResult<Vec<u8>>;
    /// Reads STEP, or a mesh from STL, OBJ, PLY and 3MF. New faces and edges get `cx.feature`.
    fn read(&self, cx: &Ctx, bytes: &[u8]) -> KResult<Vec<Self::Body>>;

    /// Approximate memory use in bytes, for the cache and the memory limit.
    fn size(&self, body: &Self::Body) -> usize;
}

/// The planes of a [`Flex`] for some bodies: at the heights `span` along `axis`, or around all of the bodies, and the line through `at`, or through
/// their middle.
#[allow(clippy::too_many_arguments)]
pub fn laid<K: Kernel>(k: &K, cx: &Ctx, bodies: &[K::Body], axis: Vec3, side: Vec3, span: Option<[f64; 2]>, at: Option<Vec3>, how: Bow, hold: Hold) -> KResult<Flex> {
    let lost = || KernelError::failed("the body has no direction to be bent along").hint("use X, Y, Z or [x,y,z], and another one for the side");
    let f = Frame::new(Vec3::ZERO, axis, side).ok_or_else(lost)?;
    let b = reach(k, cx, bodies, &f)?;
    let o = at.map_or(b.center(), |p| f.to_local(p));
    let [lo, hi] = span.unwrap_or([b.min.z, b.max.z]);
    if hi - lo <= 1e-6 { return Err(KernelError::failed("there is no room between the two planes")); }
    if lo >= b.max.z - 1e-7 || hi <= b.min.z + 1e-7 { return Err(KernelError::failed("the body does not reach between the two planes").hint(format!("along this direction it lies between {} and {}", short(b.min.z), short(b.max.z)))); }
    let at = Frame::new(f.to_world(Vec3::new(o.x, o.y, lo)), f.z(), f.x()).ok_or_else(lost)?;
    Ok(Flex { at, len: hi - lo, how, hold })
}
fn short(x: f64) -> String { let s = format!("{x:.3}"); s.trim_end_matches('0').trim_end_matches('.').to_string() }

/// The box around bodies in a frame.
pub fn reach<K: Kernel>(k: &K, cx: &Ctx, bodies: &[K::Body], f: &Frame) -> KResult<Aabb3> {
    let along = |v: Vec3| [v.x, v.y, v.z].into_iter().filter(|x| x.abs() > 1e-12).count() == 1;
    let straight = along(f.x()) && along(f.y()) && along(f.z());
    let there = Transform::from_frame(f).inverse();
    bodies.iter().try_fold(Aabb3::EMPTY, |a, b| {
        if straight { let x = k.bounds(b)?; return Ok(a.union(Aabb3::from_points([f.to_local(x.min), f.to_local(x.max)]))); }
        let mut names: Vec<(u32, u32)> = k.faces(b)?.iter().flat_map(|i| std::iter::once(i.origin.feature).chain(i.also.iter().copied())).chain(k.edges(b)?.iter().flat_map(|i| std::iter::once(i.origin.feature).chain(i.also.iter().copied()))).map(|t| (t, t)).collect();
        names.sort();
        names.dedup();
        Ok(a.union(k.bounds(&k.transform(cx, b, &there, &names)?)?))
    })
}
