//! The operations of a script as a graph. Statements only add nodes; nothing is modelled
//! until a value is needed or the script ends.
//!
//! Every feature id is derived from what the operation is made of, not from its position
//! in the script, so a cached body carries the same ids as a freshly built one.
use crate::ast::Name;
use crate::hash::Hasher;
use crate::kernel::{BoolOp, Bow, Grow, Hold, Join, Law, MeshOp, Path, Profile, Seg2, Seg3};
use crate::select::{Ids, Sel, What};
use crate::value::{Feat, NodeId};
use kern_form::Cage;
use kern_math::{Frame, Transform, Vec2, Vec3};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::sync::Arc;

#[derive(Clone, Debug, PartialEq)]
pub struct HoleSpec {
    pub d: f64,
    /// `None`: the middle of the face.
    pub at: Option<Vec<HolePoint>>,
    /// `None`: through everything.
    pub depth: Option<f64>,
    pub on: Sel<Ids>,
    /// Diameter and depth.
    pub cbore: Option<(f64, f64)>,
    /// Diameter and full angle.
    pub csink: Option<(f64, f64)>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HolePoint {
    /// The two model coordinates that vary over an axis-aligned face, in x, y, z order.
    Flat(Vec2),
    Space(Vec3),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field { Volume, Area, Center, Size, Valid }

/// A line that a surface runs through: edges of a body, all open ones without a selector, or a path. Edges take a body and its topology
/// from the inputs.
#[derive(Clone, Debug)]
pub enum Lead { Edges(Option<Sel<Ids>>), Path(Arc<Path>) }

impl Lead {
    fn feed(&self, h: &mut Hasher) { match self { Lead::Edges(s) => { h.u64(1 + u64::from(s.is_some())); s.iter().for_each(|s| s.feed(h)); } Lead::Path(p) => { h.u64(3); feed_path(h, p); } } }
}

/// Shapes or lines, as they were drawn.
#[derive(Clone, Debug)]
pub enum Drawn { Shapes(Vec<Arc<Profile>>), Lines(Vec<Arc<Path>>) }

impl Drawn {
    fn feed(&self, h: &mut Hasher) { match self { Drawn::Shapes(v) => { h.u64(v.len() as u64); v.iter().for_each(|p| feed_profile(h, p)); } Drawn::Lines(v) => { h.u64(1000 + v.len() as u64); v.iter().for_each(|p| feed_path(h, p)); } } }
}

#[derive(Clone, Debug)]
pub enum Op {
    Cuboid { frame: Frame, size: Vec3 },
    Cylinder { frame: Frame, r: f64, h: f64 },
    Cone { frame: Frame, r1: f64, r2: f64, h: f64 },
    Sphere { frame: Frame, r: f64 },
    Torus { frame: Frame, major: f64, minor: f64 },
    Extrude { profile: Arc<Profile>, dir: Vec3 },
    Revolve { profile: Arc<Profile>, origin: Vec3, axis: Vec3, angle: f64 },
    Sweep { profile: Arc<Profile>, path: Arc<Path> },
    Loft { profiles: Vec<Arc<Profile>>, ruled: bool },
    /// One shape or line along a way: it follows lines, or is twisted by so many radians and grows to so many times its size.
    Led { form: Drawn, way: Arc<Path>, guides: Vec<Arc<Path>>, grow: Grow, twist: f64, scale: f64 },
    /// A skin through several that follows lines or a middle line, or closes into a ring.
    Spanned { form: Drawn, guides: Vec<Arc<Path>>, grow: Grow, middle: Option<Arc<Path>>, ring: bool },
    /// Surfaces from lines, which have an area and no inside: pulled along `dir`, turned, carried along a way, and through several lines.
    Pull { line: Arc<Path>, dir: Vec3 },
    Spin { line: Arc<Path>, origin: Vec3, axis: Vec3, angle: f64 },
    Carry { line: Arc<Path>, way: Arc<Path> },
    Stretch { lines: Vec<Arc<Path>>, ruled: bool },
    /// The shape itself as a flat surface.
    Flat(Arc<Profile>),
    /// The soft surface of a cage, solid if it is closed.
    Form(Arc<Cage>),
    /// `digest` identifies the content.
    Load { bytes: Arc<[u8]>, digest: u128 },

    /// Inputs: target, then tools.
    Bool(BoolOp),
    /// Input: body.
    Move(Transform),
    Offset(f64),
    /// Input: body. As many times as large along X, Y and Z, seen from `at`.
    Scale { at: Vec3, k: Vec3 },
    /// Input: body. Bent, twisted, tapered or stretched along `axis`, between two heights along it or as a whole, about a line through `at` or through
    /// the middle of the body.
    Flex { axis: Vec3, side: Vec3, span: Option<[f64; 2]>, at: Option<Vec3>, how: Bow, hold: Hold },
    /// Makes a surface solid: so thick on the side its first face looks to, and on the other.
    Thicken(f64, f64),
    /// Joins surfaces along edges closer than this. All inputs are bodies.
    Sew(f64),
    /// Fills closed runs of edges and lines. Inputs: a body and its topology for each selector; without one all its open edges count.
    Patch { sels: Vec<(Option<Sel<Ids>>, Join)>, lines: Vec<Arc<Path>>, inner: Vec<Arc<Path>>, bulge: f64 },
    /// A surface through lines, one after the other, and through others that cross them.
    Net { across: Vec<(Lead, Join, f64)>, along: Vec<(Lead, Join, f64)> },
    /// Straight lines out of edges, or out of all open ones, at an angle to the face beside them or to a direction. Inputs: body, its topology.
    Ruled { sel: Option<Sel<Ids>>, d: f64, angle: f64, along: Option<Vec3>, other: bool },
    Section(Frame),
    /// Input: body. Works on one that is only triangles, or makes one of a solid.
    Mesh(MeshOp),
    /// What lies on one side of the plane: `above` is the side its normal points to.
    Half { plane: Frame, above: bool },
    /// The same for these faces of another body, which follows with its topology.
    Side { by: Sel<Ids>, above: bool },
    /// Inputs: the body to place, topology of the body it is placed on, and its own if one of its faces comes to lie there.
    Place { on: Sel<Ids>, by: Option<Sel<Ids>>, gap: f64 },
    /// Inputs of these: body, its topology.
    /// Without `chain` a round ends with the edge, also where that goes on smoothly.
    Fillet { sel: Sel<Ids>, r: f64, smooth: bool, chain: bool },
    /// Rounds whose radius changes evenly from the first to the second along each edge.
    Swell { sel: Sel<Ids>, law: Law },
    Chamfer { sel: Sel<Ids>, d1: f64, d2: f64, on: Option<Sel<Ids>>, chain: bool },
    /// `out` of the thickness grows outwards. Some faces may have a wall of their own, which has the same share outwards.
    Shell { open: Option<Sel<Ids>>, t: f64, out: f64, own: Vec<(Sel<Ids>, f64)> },
    /// Without a selector: everything that stands along the pull direction.
    Draft { sel: Option<Sel<Ids>>, neutral: Frame, angle: f64 },
    /// Tilts to both sides of a line: where a plane goes through the faces, or faces of another body, which follows with its topology.
    Part { sel: Option<Sel<Ids>>, plane: Option<Frame>, by: Option<Sel<Ids>>, pull: Vec3, above: f64, below: f64, level: Option<Vec3>, ledges: Option<bool> },
    /// A round from faces to others over what lies between, or over chosen faces as wide as they are. Without `r` it is that one.
    Roll { from: Option<Sel<Ids>>, to: Option<Sel<Ids>>, over: Option<Sel<Ids>>, r: f64 },
    /// Takes faces away, and those around them close the gap.
    Remove(Sel<Ids>),
    /// Moves faces along their normals.
    Push { sel: Sel<Ids>, d: f64 },
    /// A surface that goes on by so much beyond these open edges, or beyond all of them. Inputs: body, its topology.
    Extend { sel: Option<Sel<Ids>>, d: f64 },
    /// Changes a surface so that some of its open edges meet other ones, or a path. Inputs: body, its topology, and the other two for edges.
    Fit { sel: Sel<Ids>, to: Lead, join: Join, full: f64, reach: f64 },
    /// Takes the outline of a surface away, or only holes in it. Inputs: body, its topology.
    Untrim(Option<Sel<Ids>>),
    /// These faces alone, as surfaces.
    Take(Sel<Ids>),
    /// Puts other surfaces in the place of faces: a plane, or faces of another body, which follows with its topology.
    Replace { sel: Sel<Ids>, plane: Option<Frame>, by: Option<Sel<Ids>> },
    /// Divides faces by a plane, by the outlines of shapes along their normals, and by faces of other bodies, which follow with their topology.
    Score { sel: Sel<Ids>, plane: Option<Frame>, lines: Vec<Arc<Profile>>, by: Vec<Sel<Ids>> },
    Hole(HoleSpec),

    /// Input: body.
    Topo,
    Mass,
    Bounds,
    Check,
    Solids,
    Inertia,
    Inside(Vec3),
    /// Inputs: two bodies.
    Distance,
    Overlap,
    /// How faces meet in edges, or at edges that lie beside others. Inputs: body and topology, twice in the second case.
    Seam { sel: Option<Sel<Ids>>, to: Option<Option<Sel<Ids>>> },
    /// Input: mass, bounds or check.
    Get(Field),
    /// Input: topology.
    Count(What, Sel<Ids>),
    Describe(What, Sel<Ids>),
    /// Inputs: mass, bounds, topology, check.
    Info,
}

fn feed_frame(h: &mut Hasher, f: &Frame) { for v in [f.origin(), f.x(), f.y(), f.z()] { feed3(h, v); } }
fn feed3(h: &mut Hasher, v: Vec3) { h.f64(v.x).f64(v.y).f64(v.z); }
fn feed2(h: &mut Hasher, v: Vec2) { h.f64(v.x).f64(v.y); }

fn feed_profile(h: &mut Hasher, p: &Profile) {
    feed_frame(h, &p.frame);
    h.u64(p.holes.len() as u64);
    for l in std::iter::once(&p.outer).chain(&p.holes) {
        h.u64(l.len() as u64);
        for s in l {
            match s {
                Seg2::Line { a, b } => { h.u64(1); feed2(h, *a); feed2(h, *b); }
                Seg2::Arc { a, b, center, ccw } => { h.u64(2 + u64::from(*ccw)); feed2(h, *a); feed2(h, *b); feed2(h, *center); }
                Seg2::Spline(p) => { h.u64(4).u64(p.len() as u64); p.iter().for_each(|p| feed2(h, *p)); }
                Seg2::Circle { center, r, ccw } => { h.u64(5 + u64::from(*ccw)).f64(*r); feed2(h, *center); }
                Seg2::Ellipse { center, a, b } => { h.u64(7); feed2(h, *center); feed2(h, *a); feed2(h, *b); }
                Seg2::Nurbs(c) => { h.u64(8); feed_nurbs(h, c); c.poles.iter().for_each(|p| feed2(h, *p)); }
                Seg2::EllipseArc { a, b, center, u, v } => { h.u64(9); for p in [a, b, center, u, v] { feed2(h, *p); } }
            }
        }
    }
}

/// All of it but the poles.
fn feed_nurbs<P>(h: &mut Hasher, c: &crate::nurbs::Nurbs<P>) {
    h.u64(c.degree as u64).u64(c.poles.len() as u64).u64(c.weights.len() as u64);
    for x in c.knots.iter().chain(&c.weights) { h.f64(*x); }
}

fn feed_path(h: &mut Hasher, p: &Path) {
    h.u64(p.segs.len() as u64);
    for s in &p.segs {
        match s {
            Seg3::Line { a, b } => { h.u64(1); feed3(h, *a); feed3(h, *b); }
            Seg3::Arc { a, mid, b } => { h.u64(2); feed3(h, *a); feed3(h, *mid); feed3(h, *b); }
            Seg3::Spline(p) => { h.u64(3).u64(p.len() as u64); p.iter().for_each(|p| feed3(h, *p)); }
            Seg3::Through(p) => { h.u64(6).u64(p.len() as u64); p.iter().for_each(|p| feed3(h, *p)); }
            Seg3::Nurbs(c) => { h.u64(5); feed_nurbs(h, c); c.poles.iter().for_each(|p| feed3(h, *p)); }
            Seg3::Helix { frame, r, pitch, turns, grow } => { h.u64(4).f64(*r).f64(*pitch).f64(*turns).f64(*grow); feed_frame(h, frame); }
        }
    }
}

impl Op {
    fn hash(&self) -> u128 {
        let mut hasher = Hasher::new("op");
        let h = &mut hasher;
        let pair = |h: &mut Hasher, p: Option<(f64, f64)>| match p { Some((a, b)) => { h.u64(1).f64(a).f64(b); } None => { h.u64(0); } };
        match self {
            Op::Cuboid { frame, size } => { h.u64(1); feed_frame(h, frame); feed3(h, *size); }
            Op::Cylinder { frame, r, h: len } => { h.u64(2).f64(*r).f64(*len); feed_frame(h, frame); }
            Op::Cone { frame, r1, r2, h: len } => { h.u64(3).f64(*r1).f64(*r2).f64(*len); feed_frame(h, frame); }
            Op::Sphere { frame, r } => { h.u64(4).f64(*r); feed_frame(h, frame); }
            Op::Torus { frame, major, minor } => { h.u64(5).f64(*major).f64(*minor); feed_frame(h, frame); }
            Op::Extrude { profile, dir } => { h.u64(6); feed3(h, *dir); feed_profile(h, profile); }
            Op::Revolve { profile, origin, axis, angle } => { h.u64(7).f64(*angle); feed3(h, *origin); feed3(h, *axis); feed_profile(h, profile); }
            Op::Sweep { profile, path } => { h.u64(8); feed_profile(h, profile); feed_path(h, path); }
            Op::Loft { profiles, ruled } => { h.u64(9).u64(u64::from(*ruled)).u64(profiles.len() as u64); profiles.iter().for_each(|p| feed_profile(h, p)); }
            Op::Led { form, way, guides, grow, twist, scale } => { h.u64(140).u64(*grow as u64).f64(*twist).f64(*scale).u64(guides.len() as u64); feed_path(h, way); guides.iter().for_each(|p| feed_path(h, p)); form.feed(h); }
            Op::Spanned { form, guides, grow, middle, ring } => { h.u64(141).u64(*grow as u64).u64(u64::from(*ring)).u64(guides.len() as u64).u64(u64::from(middle.is_some())); guides.iter().chain(middle).for_each(|p| feed_path(h, p)); form.feed(h); }
            Op::Pull { line, dir } => { h.u64(120); feed3(h, *dir); feed_path(h, line); }
            Op::Spin { line, origin, axis, angle } => { h.u64(121).f64(*angle); feed3(h, *origin); feed3(h, *axis); feed_path(h, line); }
            Op::Carry { line, way } => { h.u64(122); feed_path(h, line); feed_path(h, way); }
            Op::Stretch { lines, ruled } => { h.u64(123).u64(u64::from(*ruled)).u64(lines.len() as u64); lines.iter().for_each(|p| feed_path(h, p)); }
            Op::Flat(p) => { h.u64(124); feed_profile(h, p); }
            Op::Form(c) => {
                h.u64(136).u64(c.points.len() as u64).u64(c.faces.len() as u64).u64(c.sharp.len() as u64);
                c.points.iter().for_each(|p| feed3(h, *p));
                for f in &c.faces { h.u64(f.len() as u64); f.iter().for_each(|p| { h.u64(u64::from(*p)); }); }
                for (e, s) in &c.sharp { h.u64(u64::from(e.0)).u64(u64::from(e.1)).f64(*s); }
            }
            Op::Thicken(a, b) => { h.u64(125).f64(*a).f64(*b); }
            Op::Sew(gap) => { h.u64(126).f64(*gap); }
            Op::Patch { sels, lines, inner, bulge } => {
                h.u64(130).f64(*bulge).u64(sels.len() as u64).u64(lines.len() as u64);
                for (s, j) in sels { h.u64(*j as u64).u64(u64::from(s.is_some())); s.iter().for_each(|s| s.feed(h)); }
                lines.iter().chain(inner).for_each(|p| feed_path(h, p));
            }
            Op::Net { across, along } => {
                h.u64(137).u64(across.len() as u64).u64(along.len() as u64);
                for (l, j, k) in across.iter().chain(along) { h.u64(*j as u64).f64(*k); l.feed(h); }
            }
            Op::Seam { sel, to } => {
                h.u64(138).u64(u64::from(sel.is_some())).u64(to.as_ref().map_or(0, |t| 1 + u64::from(t.is_some())));
                sel.iter().chain(to.iter().flatten()).for_each(|s| s.feed(h));
            }
            Op::Ruled { sel, d, angle, along, other } => {
                h.u64(131).f64(*d).f64(*angle).u64(u64::from(*other)).u64(u64::from(along.is_some())).u64(u64::from(sel.is_some()));
                along.iter().for_each(|v| feed3(h, *v));
                sel.iter().for_each(|s| s.feed(h));
            }
            Op::Load { bytes: _, digest } => { h.u64(10).u128(*digest); }
            Op::Bool(op) => { h.u64(11).u64(*op as u64); }
            Op::Move(t) => { h.u64(12).f64(t.scale()); for v in [Vec3::X, Vec3::Y, Vec3::Z] { feed3(h, t.direction(v)); } feed3(h, t.point(Vec3::ZERO)); }
            Op::Offset(d) => { h.u64(13).f64(*d); }
            Op::Scale { at, k } => { h.u64(133); feed3(h, *at); feed3(h, *k); }
            Op::Flex { axis, side, span, at, how, hold } => {
                h.u64(147).u64(*hold as u64).u64(u64::from(span.is_some())).u64(u64::from(at.is_some()));
                feed3(h, *axis); feed3(h, *side);
                span.iter().flatten().for_each(|x| { h.f64(*x); });
                at.iter().for_each(|v| feed3(h, *v));
                match how { Bow::Bend { angle } => h.u64(0).f64(*angle), Bow::Twist { angle } => h.u64(1).f64(*angle), Bow::Taper { x, y } => h.u64(2).f64(*x).f64(*y), Bow::Stretch { by } => h.u64(3).f64(*by) };
            }
            Op::Mesh(m) => {
                let some = |h: &mut Hasher, v: Option<f64>| { h.u64(u64::from(v.is_some())).f64(v.unwrap_or(0.0)); };
                h.u64(135);
                match m {
                    MeshOp::Make { off } => { h.u64(0); some(h, *off); }
                    MeshOp::Repair { holes, loose } => { h.u64(1).u64(u64::from(*loose)); some(h, *holes); }
                    MeshOp::Reduce { count, off } => { h.u64(2).u64(count.map_or(0, |n| n as u64)); some(h, *off); }
                    MeshOp::Calm { much, keep, most } => { h.u64(3).f64(*much).f64(*keep); some(h, *most); }
                }
            }
            Op::Section(f) => { h.u64(14); feed_frame(h, f); }
            Op::Half { plane, above } => { h.u64(114).u64(u64::from(*above)); feed_frame(h, plane); }
            Op::Place { on, by, gap } => { h.u64(15).f64(*gap).u64(u64::from(by.is_some())); on.feed(h); by.iter().for_each(|s| s.feed(h)); }
            Op::Swell { sel, law } => { h.u64(117).u64(u64::from(law.smooth)).u64(law.at.len() as u64); law.at.iter().flatten().for_each(|x| { h.f64(*x); }); sel.feed(h); }
            Op::Fillet { sel, r, smooth, chain } => { h.u64(if *smooth { 116 } else if *chain { 16 } else { 216 }).f64(*r); sel.feed(h); }
            Op::Chamfer { sel, d1, d2, on, chain } => { h.u64(if *chain { 17 } else { 217 }).f64(*d1).f64(*d2); sel.feed(h); h.u64(u64::from(on.is_some())); on.iter().for_each(|s| s.feed(h)); }
            Op::Remove(sel) => { h.u64(118); sel.feed(h); }
            Op::Push { sel, d } => { h.u64(132).f64(*d); sel.feed(h); }
            Op::Take(sel) => { h.u64(127); sel.feed(h); }
            Op::Fit { sel, to, join, full, reach } => { h.u64(139).u64(*join as u64).f64(*full).f64(*reach); sel.feed(h); to.feed(h); }
            Op::Untrim(sel) => { h.u64(135).u64(u64::from(sel.is_some())); sel.iter().for_each(|s| s.feed(h)); }
            Op::Side { by, above } => { h.u64(128).u64(u64::from(*above)); by.feed(h); }
            Op::Extend { sel, d } => { h.u64(129).f64(*d).u64(u64::from(sel.is_some())); sel.iter().for_each(|s| s.feed(h)); }
            Op::Replace { sel, plane, by } => { h.u64(119).u64(u64::from(plane.is_some())).u64(u64::from(by.is_some())); sel.feed(h); plane.iter().for_each(|f| feed_frame(h, f)); by.iter().for_each(|s| s.feed(h)); }
            Op::Score { sel, plane, lines, by } => { h.u64(134).u64(u64::from(plane.is_some())).u64(lines.len() as u64); sel.feed(h); plane.iter().for_each(|f| feed_frame(h, f)); lines.iter().for_each(|p| feed_profile(h, p)); by.iter().for_each(|s| s.feed(h)); }
            Op::Shell { open, t, out, own } => {
                h.u64(18).f64(*t).u64(u64::from(open.is_some())); open.iter().for_each(|s| s.feed(h));
                if *out != 0.0 || !own.is_empty() { h.f64(*out).u64(own.len() as u64); own.iter().for_each(|(s, t)| { h.f64(*t); s.feed(h); }); }
            }
            Op::Draft { sel, neutral, angle } => { h.u64(19).f64(*angle).u64(u64::from(sel.is_some())); feed_frame(h, neutral); sel.iter().for_each(|s| s.feed(h)); }
            Op::Part { sel, plane, by, pull, above, below, level, ledges } => {
                h.u64(151).f64(*above).f64(*below).u64(match ledges { None => 0, Some(false) => 1, Some(true) => 2 });
                for v in [Some(pull), level.as_ref()] { h.u64(u64::from(v.is_some())); if let Some(v) = v { h.f64(v.x).f64(v.y).f64(v.z); } }
                h.u64(u64::from(plane.is_some())); plane.iter().for_each(|f| feed_frame(h, f));
                for s in [sel, by] { h.u64(u64::from(s.is_some())); s.iter().for_each(|s| s.feed(h)); }
            }
            Op::Roll { from, to, over, r } => { h.u64(152).f64(*r); for s in [from, to, over] { h.u64(u64::from(s.is_some())); s.iter().for_each(|s| s.feed(h)); } }
            Op::Hole(HoleSpec { d, at, depth, on, cbore, csink }) => {
                h.u64(20).f64(*d);
                match at {
                    None => { h.u64(0); }
                    Some(v) => {
                        h.u64(1).u64(v.len() as u64);
                        for p in v { match p { HolePoint::Flat(p) => { h.u64(2); feed2(h, *p); } HolePoint::Space(p) => { h.u64(3); feed3(h, *p); } } }
                    }
                }
                pair(h, depth.map(|d| (d, 0.0)));
                pair(h, *cbore);
                pair(h, *csink);
                on.feed(h);
            }
            Op::Topo => { h.u64(21); }
            Op::Mass => { h.u64(22); }
            Op::Bounds => { h.u64(23); }
            Op::Check => { h.u64(24); }
            Op::Solids => { h.u64(25); }
            Op::Inertia => { h.u64(33); }
            Op::Inside(p) => { h.u64(26); feed3(h, *p); }
            Op::Distance => { h.u64(27); }
            Op::Overlap => { h.u64(28); }
            Op::Get(f) => { h.u64(29).u64(*f as u64); }
            Op::Count(w, s) => { h.u64(30).u64(*w as u64); s.feed(h); }
            Op::Describe(w, s) => { h.u64(31).u64(*w as u64); s.feed(h); }
            Op::Info => { h.u64(32); }
        }
        hasher.finish()
    }

    /// What the operation is called in messages.
    pub fn title(&self) -> &'static str {
        match self {
            Op::Cuboid { .. } => "box",
            Op::Cylinder { .. } => "cylinder",
            Op::Cone { .. } => "cone",
            Op::Sphere { .. } => "sphere",
            Op::Torus { .. } => "torus",
            Op::Extrude { .. } | Op::Pull { .. } => "extrude",
            Op::Revolve { .. } | Op::Spin { .. } => "revolve",
            Op::Sweep { .. } | Op::Led { .. } | Op::Carry { .. } => "sweep",
            Op::Loft { .. } | Op::Spanned { .. } | Op::Stretch { .. } => "loft",
            Op::Flat(_) | Op::Take(_) => "surface",
            Op::Form(_) => "form",
            Op::Fit { .. } => "match",
            Op::Untrim(_) => "untrim",
            Op::Thicken(..) => "thicken",
            Op::Sew(_) => "sew",
            Op::Patch { .. } => "patch",
            Op::Net { .. } => "blend",
            Op::Seam { .. } => "seam",
            Op::Ruled { .. } => "ruled",
            Op::Load { .. } => "load",
            Op::Bool(BoolOp::Union) => "union",
            Op::Bool(BoolOp::Difference) => "cut",
            Op::Bool(BoolOp::Intersection) => "intersection",
            Op::Move(_) => "move",
            Op::Offset(_) => "offset",
            Op::Scale { .. } => "scale",
            Op::Flex { how, .. } => match how { Bow::Bend { .. } => "bend", Bow::Twist { .. } => "twist", Bow::Taper { .. } => "taper", Bow::Stretch { .. } => "stretch" },
            Op::Section(_) => "section",
            Op::Mesh(MeshOp::Make { .. }) => "mesh",
            Op::Mesh(MeshOp::Repair { .. }) => "repair",
            Op::Mesh(MeshOp::Reduce { .. }) => "reduce",
            Op::Mesh(MeshOp::Calm { .. }) => "smooth",
            Op::Half { .. } | Op::Side { .. } => "split",
            Op::Extend { .. } => "extend",
            Op::Place { .. } => "on",
            Op::Fillet { .. } | Op::Swell { .. } => "fillet",
            Op::Chamfer { .. } => "chamfer",
            Op::Shell { .. } => "shell",
            Op::Draft { .. } | Op::Part { .. } => "draft",
            Op::Roll { over: Some(_), .. } => "full_round",
            Op::Roll { .. } => "face_fillet",
            Op::Remove(_) => "remove",
            Op::Push { .. } => "offset",
            Op::Replace { .. } => "replace",
            Op::Score { .. } => "score",
            Op::Hole(_) => "hole",
            Op::Topo => "faces and edges",
            Op::Mass => "volume",
            Op::Bounds => "box",
            Op::Check => "check",
            Op::Solids => "solids",
            Op::Inertia => "inertia",
            Op::Inside(_) => "inside",
            Op::Distance => "dist",
            Op::Overlap => "overlap",
            Op::Get(_) => "query",
            Op::Count(What::Edges | What::Corners, _) | Op::Describe(What::Edges | What::Corners, _) => "edges",
            Op::Count(What::Faces, _) | Op::Describe(What::Faces, _) => "faces",
            Op::Info => "info",
        }
    }

    /// Makes a body, as opposed to a query.
    pub fn is_body(&self) -> bool {
        !matches!(self, Op::Topo | Op::Mass | Op::Inertia | Op::Bounds | Op::Check | Op::Solids | Op::Inside(_) | Op::Distance | Op::Overlap | Op::Seam { .. } | Op::Get(_) | Op::Count(..) | Op::Describe(..) | Op::Info)
    }

    /// The first input is a body whose features live on in the result.
    fn keeps_first(&self) -> bool {
        matches!(self, Op::Offset(_) | Op::Mesh(_) | Op::Score { .. } | Op::Scale { .. } | Op::Flex { .. } | Op::Thicken(..) | Op::Half { .. } | Op::Side { .. } | Op::Extend { .. } | Op::Fit { .. } | Op::Untrim(_) | Op::Fillet { .. } | Op::Swell { .. } | Op::Chamfer { .. } | Op::Shell { .. } | Op::Draft { .. } | Op::Part { .. } | Op::Roll { .. } | Op::Remove(_) | Op::Push { .. } | Op::Take(_) | Op::Replace { .. } | Op::Hole(_))
    }
}

/// Where an operation was written: its line, and the line that called the function it is in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Site {
    pub line: u32,
    pub caller: Option<u32>,
}

pub struct Node {
    pub op: Op,
    pub inputs: Vec<NodeId>,
    pub site: Site,
    /// Selector text for messages; not part of any hash.
    pub text: Arc<str>,
    pub op_hash: u128,
    /// Hash of the operation and everything it is made from.
    sem: u128,
    pub feature: u32,
    /// For `Move` and `Place`: feature ids before and after, sorted.
    pub relabel: Arc<[(u32, u32)]>,
    /// How many times other nodes use this one.
    pub uses: u32,
}

#[derive(Default)]
pub struct Graph {
    pub nodes: Vec<Node>,
    by_sem: HashMap<u128, NodeId>,
    /// Which content each feature id stands for.
    ids: HashMap<u32, u128>,
    /// The id a moved feature had before the move.
    parent: HashMap<u32, u32>,
    /// `name=` labels; several features may share one.
    labels: BTreeMap<Name, BTreeSet<u32>>,
    /// Work done by feature lookups since last asked, for the step limit.
    pub work: u64,
}

impl Node {
    /// The same in every run for the same operation on the same things.
    pub fn sem(&self) -> u128 { self.sem }
}

impl Graph {
    pub fn node(&self, n: NodeId) -> &Node { &self.nodes[n as usize] }

    /// Adds the operation, or returns the node that already does exactly this.
    pub fn push(&mut self, op: Op, inputs: Vec<NodeId>, site: Site, text: Arc<str>) -> NodeId {
        let op_hash = op.hash();
        let mut h = Hasher::new("node");
        h.u128(op_hash);
        for i in &inputs { h.u128(self.node(*i).sem); }
        let sem = h.finish();
        if let Some(n) = self.by_sem.get(&sem) { return *n; }
        let feature = if op.is_body() { self.feature_id(sem) } else { 0 };
        let mut relabel = vec![];
        if matches!(op, Op::Move(_) | Op::Place { .. }) {
            for old in self.features(inputs[0], true) {
                let mut h = Hasher::new("moved");
                h.u128(sem).u128(self.ids[&old]);
                let new = self.feature_id(h.finish());
                self.parent.insert(new, old);
                relabel.push((old, new));
            }
        }
        for i in &inputs { self.nodes[*i as usize].uses += 1; }
        let id = self.nodes.len() as NodeId;
        self.nodes.push(Node { op, inputs, site, text, op_hash, sem, feature, relabel: relabel.into(), uses: 0 });
        self.by_sem.insert(sem, id);
        id
    }

    /// 32 bits of the content hash. If two contents of one script share them, the later one
    /// is hashed again; the ids are part of every cache key, so a body made with other ids
    /// is never reused.
    fn feature_id(&mut self, content: u128) -> u32 {
        for attempt in 0u64.. {
            let mut h = Hasher::new("feature");
            let id = h.u128(content).u64(attempt).finish() as u32;
            if id != 0 && *self.ids.entry(id).or_insert(content) == content { return id; }
        }
        unreachable!("a script has far fewer than 2^32 features")
    }

    /// Ids that faces and edges of the body can carry, sorted. Edges made by a boolean
    /// carry its id, which depends on how cuts were combined; so selections leave those out
    /// (`with_booleans == false`) and find such edges through the faces beside them.
    pub fn features(&mut self, body: NodeId, with_booleans: bool) -> Vec<u32> {
        let mut out = vec![];
        let mut seen = HashSet::from([body]);
        let mut stack = vec![body];
        while let Some(n) = stack.pop() {
            self.work += 1;
            let node = &self.nodes[n as usize];
            match &node.op {
                Op::Move(_) | Op::Place { .. } => {
                    self.work += node.relabel.len() as u64;
                    let booleans = |old: &u32| matches!(self.maker(*old), Some(Op::Bool(_)));
                    out.extend(node.relabel.iter().filter(|(old, _)| with_booleans || !booleans(old)).map(|(_, new)| *new));
                    continue;
                }
                Op::Bool(_) => { if with_booleans { out.push(node.feature); } }
                _ => out.push(node.feature),
            }
            let inputs: &[NodeId] = if matches!(node.op, Op::Bool(_)) { &node.inputs } else if node.op.keeps_first() { &node.inputs[..1] } else { &[] };
            stack.extend(inputs.iter().filter(|i| seen.insert(**i)));
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// The operation that a feature comes from, before it was moved.
    fn maker(&self, mut id: u32) -> Option<&Op> {
        while let Some(p) = self.parent.get(&id) { id = *p; }
        self.by_sem.get(&self.ids[&id]).map(|n| &self.node(*n).op)
    }

    /// Features that the last operation on the body brought in.
    pub fn newest(&mut self, body: NodeId) -> Vec<u32> {
        let mut moves = vec![];
        let mut n = body;
        while matches!(self.node(n).op, Op::Move(_) | Op::Place { .. }) { moves.push(n); n = self.node(n).inputs[0]; }
        let mut ids = if matches!(self.node(n).op, Op::Bool(_)) {
            let tools = self.node(n).inputs[1..].to_vec();
            tools.into_iter().flat_map(|t| self.features(t, false)).collect()
        } else {
            vec![self.node(n).feature]
        };
        for m in moves.into_iter().rev() {
            let r = self.node(m).relabel.clone();
            ids = ids.into_iter().filter_map(|i| r.binary_search_by_key(&i, |p| p.0).ok().map(|k| r[k].1)).collect();
        }
        ids.sort_unstable();
        ids.dedup();
        ids
    }

    pub fn label(&mut self, name: &Name, body: NodeId) {
        let ids = self.newest(body);
        self.labels.entry(name.clone()).or_default().extend(ids);
    }

    /// Those of the features `have` that are in `want`, or were before the body was moved.
    fn trace(&mut self, have: &[u32], want: &HashSet<u32>) -> Vec<u32> {
        let mut out = vec![];
        for f in have {
            let mut id = *f;
            loop {
                self.work += 1;
                if want.contains(&id) { out.push(*f); break; }
                match self.parent.get(&id) { Some(p) => id = *p, None => break }
            }
        }
        out
    }

    /// Replaces the script's names for features by the ids they have on `body`.
    pub fn resolve(&mut self, sel: &Sel<Feat>, body: NodeId, text: &str) -> Result<Sel<Ids>, (String, String)> {
        let (mut err, mut all) = (None, None);
        let out = sel.map(&mut |f| {
            let (have, passing) = all.get_or_insert_with(|| {
                let have = self.features(body, false);
                let passing: Arc<[u32]> = have.iter().copied().filter(|f| matches!(self.maker(*f), Some(Op::Draft { .. } | Op::Part { .. }))).collect();
                (have, passing)
            });
            let ids = match f {
                Feat::New => self.newest(body),
                Feat::Of(nodes) => {
                    let mut want = HashSet::new();
                    for n in nodes { want.extend(self.features(*n, false)); }
                    self.trace(have, &want)
                }
                Feat::Label(name) => match self.labels.get(name) {
                    Some(ids) => { let want = ids.iter().copied().collect(); self.trace(have, &want) }
                    None => {
                        let known: Vec<String> = self.labels.keys().take(8).map(|k| format!("\"{k}\"")).collect();
                        let fix = foreign_selector(name).unwrap_or_else(|| if known.is_empty() { "give an operation name=\"...\" first, or use words without quotes: top, Z, round".into() } else { format!("known names: {}", known.join(", ")) });
                        err.get_or_insert((format!("no feature is named \"{name}\""), fix));
                        return Ids::default();
                    }
                },
            };
            if ids.is_empty() { err.get_or_insert((format!("`{text}` names a body that is not part of this one"), "add it with + or cut it with - first, then select".into())); }
            Ids { of: ids.into(), passing: passing.clone() }
        });
        err.map_or(Ok(out), Err)
    }
}

/// CadQuery selector strings, as people write them from habit.
fn foreign_selector(s: &str) -> Option<String> {
    let axis = |c: &str| match c { "Z" => Some(("top", "bottom")), "X" => Some(("right", "left")), "Y" => Some(("back", "front")), _ => None };
    let (op, a) = (s.get(..1)?, s.get(1..)?);
    match op {
        ">" => axis(a).map(|w| format!("write {} without quotes", w.0)),
        "<" => axis(a).map(|w| format!("write {} without quotes", w.1)),
        "|" => axis(a).map(|_| format!("write {a} without quotes")),
        "#" => axis(a).map(|_| "write top, bottom or z=height without quotes".into()),
        "%" => Some(format!("write {} without quotes", match a.to_lowercase().as_str() { "plane" => "flat", "cylinder" => "round", "line" => "line", "circle" => "circle", "sphere" => "sphere", "cone" => "cone", "torus" => "torus", _ => "flat, round, line or circle" })),
        _ if crate::sig::WORDS.contains(&s) || matches!(s, "X" | "Y" | "Z") => Some(format!("write {s} without quotes")),
        _ => None,
    }
}
