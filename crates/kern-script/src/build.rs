//! What each built-in function and method does: checks its arguments and adds operations
//! to the graph.
use crate::ast::{BinOp, Name};
use crate::diag::{Diag, num, point};
use crate::eval::{Ev, Eval, Halt, err};
use crate::exec::{Fail, is_length, seats};
use crate::drawing;
use crate::flat;
use crate::graph::{Drawn, Field, HolePoint, HoleSpec, Lead, Op};
use crate::hash::Hasher;
use crate::hull;
use crate::kernel::{Bend, BoolOp, Bow, EdgeInfo, EdgeKind, Grow, Hold, Join, Kernel, Law, MeshOp, Nurbs, Origin, Path, Profile};
use crate::select::{CORNERS, Ids, Sel, Topo, What, Word, axis, pick};
use crate::shape::{self, Bad, Elem};
use crate::sig::{Sig, Slot, Ty};
use crate::stock::{self, Size, Thread};
use crate::text::{self, Align};
use crate::table;
use crate::trim::{self, Corner, Cut};
use crate::value::*;
use crate::exec::Val;
use kern_math::{Aabb3, Frame, Transform, Vec2, Vec3, tol};
use std::f64::consts::TAU;
use std::sync::Arc;

/// Arguments sorted by parameter.
#[derive(Clone)]
pub struct Bound {
    pub sig: &'static Sig,
    pub vals: Vec<Option<Value>>,
    /// What went to the `...` parameter.
    pub rest: Vec<Value>,
    /// Selector filters such as `r=3`.
    pub filters: Vec<(&'static str, Value)>,
    /// `name=`
    pub label: Option<Name>,
    /// Where each argument went, in the order written.
    pub slots: Vec<Slot>,
    /// The script's words for `on=`.
    pub on_text: Arc<str>,
}

impl Bound {
    pub fn has(&self, name: &str) -> bool { self.sig.params.iter().position(|p| p.name == name).is_some_and(|i| self.vals[i].is_some()) }
    pub fn take(&mut self, name: &str) -> Option<Value> { let i = self.sig.params.iter().position(|p| p.name == name)?; self.vals[i].take() }
}

/// A selection larger or deeper than this was built by a loop, not by a person.
const MAX_SEL: usize = 200;
const MAX_SEL_DEPTH: usize = 20;
const MAX_COPIES: i64 = 10_000;

fn sel_size(s: &Sel<Feat>) -> (usize, usize) {
    match s {
        Sel::And(v) | Sel::Or(v) => v.iter().map(sel_size).fold((1, 1), |a, b| (a.0 + b.0, a.1.max(b.1 + 1))),
        Sel::Not(s) => { let (n, d) = sel_size(s); (n + 1, d + 1) }
        Sel::Feature(Feat::Of(v)) => (1 + v.len() / 100, 1),
        _ => (1, 1),
    }
}

/// Selectors of the same family are alternatives, and the families narrow each other:
/// `top, bottom, circle` means the circles at the top and at the bottom. What a script joins
/// with `and`, `or` or `not` stays as it is.
fn facets(all: Vec<Sel<Feat>>) -> Sel<Feat> {
    let family = |s: &Sel<Feat>| match s {
        Sel::Side(..) => 1,
        Sel::Along(_) | Sel::Facing(_) => 2,
        Sel::Word(Word::Convex | Word::Concave | Word::Smooth) => 3,
        Sel::Word(Word::Outer | Word::Inner) => 4,
        Sel::Word(Word::Line | Word::Circle | Word::Curve | Word::Flat | Word::Round | Word::Cone | Word::Sphere | Word::Torus) => 5,
        Sel::Feature(_) => 6,
        Sel::Near(_) => 7,
        _ => 0,
    };
    let mut groups: Vec<(u8, Vec<Sel<Feat>>)> = vec![];
    for s in all {
        let f = family(&s);
        match groups.iter_mut().find(|g| f != 0 && g.0 == f) { Some(g) => g.1.push(s), None => groups.push((f, vec![s])) }
    }
    Sel::And(groups.into_iter().map(|(_, mut v)| if v.len() == 1 { v.swap_remove(0) } else { Sel::Or(v) }).collect())
}

/// Ten turns.
const MAX_TWIST: f64 = 3600.0;
/// How far apart edges may lie that are sewn, if the script says nothing.
const SEWN: f64 = 0.01;

/// Where `on` puts something: the faces, the own face that comes to lie there, and how far off.
struct Seat { sel: Sel<Ids>, by: Option<Sel<Feat>>, gap: f64, text: Arc<str> }

/// A place named only by a body means the top of it.
fn upward(s: Sel<Feat>) -> Sel<Feat> {
    let bare = match &s { Sel::Feature(_) => true, Sel::And(v) => v.iter().all(|s| matches!(s, Sel::Feature(_))), _ => false };
    if bare { Sel::And(vec![s, Sel::Side(2, true)]) } else { s }
}

/// Drilling along X means from the right, along -X from the left.
fn from_side(s: Sel<Feat>) -> Sel<Feat> {
    let Sel::Along(d) = &s else { return s };
    let side = [d.x, d.y, d.z].iter().enumerate().find(|(i, c)| c.abs() > 0.0 && (0..3).all(|k| k == *i || axis(*d, k) == 0.0)).map(|(i, c)| Sel::Side(i, *c > 0.0));
    side.unwrap_or(Sel::Facing(*d))
}

pub fn word(n: &str) -> Option<Sel<Feat>> {
    Some(match n {
        "top" => Sel::Side(2, true),
        "bottom" => Sel::Side(2, false),
        "right" => Sel::Side(0, true),
        "left" => Sel::Side(0, false),
        "back" => Sel::Side(1, true),
        "front" => Sel::Side(1, false),
        "new" => Sel::Feature(Feat::New),
        // `fillet(2,edges)` can only mean all of them.
        "all" | "edges" | "faces" => Sel::Word(Word::All),
        "line" => Sel::Word(Word::Line),
        "circle" => Sel::Word(Word::Circle),
        "curve" => Sel::Word(Word::Curve),
        "flat" => Sel::Word(Word::Flat),
        "round" => Sel::Word(Word::Round),
        "cone" => Sel::Word(Word::Cone),
        "sphere" => Sel::Word(Word::Sphere),
        "torus" => Sel::Word(Word::Torus),
        "convex" => Sel::Word(Word::Convex),
        "concave" => Sel::Word(Word::Concave),
        "smooth" => Sel::Word(Word::Smooth),
        "outer" => Sel::Word(Word::Outer),
        "inner" => Sel::Word(Word::Inner),
        _ => return None,
    })
}

/// Rotation about an axis through `at`. Quarter turns about a model axis are exact, so that
/// faces turned by them stay exactly level.
fn rotation(at: Vec3, axis: Vec3, deg: f64) -> Option<Transform> {
    let quarter = deg / 90.0;
    let main = [Vec3::X, Vec3::Y, Vec3::Z].into_iter().find(|a| a.cross(axis) == Vec3::ZERO && axis != Vec3::ZERO);
    let (Some(a), true) = (main, quarter == quarter.round() && quarter.abs() < 1e6) else { return Transform::rotation(at, axis, deg.to_radians()) };
    let turns = (quarter * a.dot(axis).signum()).rem_euclid(4.0) as i64;
    let turn = |v: Vec3| (0..turns).fold(v, |v, _| a * a.dot(v) + a.cross(v));
    let f = Frame::new(at - turn(at), turn(Vec3::Z), turn(Vec3::X))?;
    Some(Transform::from_frame(&f))
}

fn bad<T>(line: u32, r: Result<T, Bad>) -> Ev<T> { r.map_err(|(m, f)| Halt::Diag(Diag::new(line, m).fix(f))) }

fn at_frame(p: Vec3) -> Frame { Frame::WORLD.with_origin(p) }

const MIXED: (&str, &str) = ("a list and a single coordinate are mixed", "give the height by name: .at([x,y],z=5)");

impl<K: Kernel> Eval<'_, K> {
    pub(crate) fn opt_num(&mut self, line: u32, b: &mut Bound, name: &str) -> Ev<Option<f64>> {
        match b.take(name) { None | Some(Value::None) => Ok(None), Some(v) => self.number(line, v, name).map(Some) }
    }
    pub(crate) fn num_or(&mut self, line: u32, b: &mut Bound, name: &str, d: f64) -> Ev<f64> { Ok(self.opt_num(line, b, name)?.unwrap_or(d)) }

    pub(crate) fn length(&mut self, line: u32, b: &mut Bound, name: &str) -> Ev<f64> {
        let Some(x) = self.opt_num(line, b, name)? else { return err(line, format!("{} needs `{name}`", b.sig.name), format!("usage: {}", b.sig.usage())) };
        self.positive(line, x, name)
    }

    pub(crate) fn positive(&mut self, line: u32, x: f64, name: &str) -> Ev<f64> { bad(line, shape::positive(name, x)) }

    /// How the radius goes on from `r`: to another one, to several at equal distances, or to `[place, radius]` pairs.
    fn radii(&mut self, line: u32, r: f64, v: Value) -> Ev<Vec<[f64; 2]>> {
        let how = "write to=4, to=[2,3,4] for equal distances, or to=[[0.3,2],[1,4]] with places from 0 to 1";
        let v = self.settle(line, v)?;
        let Value::List(l) = &v else { let x = self.number(line, v, "to")?; return Ok(vec![[0.0, r], [1.0, self.positive(line, x, "to")?]]) };
        let (mut at, n) = (vec![[0.0, r]], l.items.len());
        if n == 0 { return err(line, "to is empty", how); }
        for (i, v) in l.items.iter().enumerate() {
            let p = match self.settle(line, v.clone())? {
                Value::List(p) => { let [x, y] = &p.items[..] else { return err(line, "a place in to needs a radius", how) }; [self.number(line, x.clone(), "to")?, self.number(line, y.clone(), "to")?] }
                x => [(i + 1) as f64 / n as f64, self.number(line, x, "to")?],
            };
            if !(p[0] > at[at.len() - 1][0] && p[0] <= 1.0) { return err(line, "the places in to do not go up from 0 to 1", how); }
            at.push([p[0], self.positive(line, p[1], "to")?]);
        }
        // Without a place at the end the last radius stays.
        let last = at[at.len() - 1];
        if last[0] < 1.0 { at.push([1.0, last[1]]); }
        Ok(at)
    }

    /// `r=` or `d=`.
    fn radius(&mut self, line: u32, b: &mut Bound) -> Ev<f64> {
        match (self.opt_num(line, b, "r")?, self.opt_num(line, b, "d")?) {
            (Some(r), None) => self.positive(line, r, "r"),
            (None, Some(d)) => Ok(self.positive(line, d, "d")? / 2.0),
            (Some(_), Some(_)) => err(line, format!("{} got both r and d", b.sig.name), "give one of them"),
            (None, None) => err(line, format!("{} needs a radius", b.sig.name), format!("usage: {}", b.sig.usage())),
        }
    }

    pub(crate) fn opt_point(&mut self, line: u32, b: &mut Bound, name: &str, d: Vec3) -> Ev<Vec3> {
        match b.take(name) { None | Some(Value::None) => Ok(d), Some(v) => self.point(line, v, name) }
    }

    pub(crate) fn direction(&mut self, line: u32, b: &mut Bound, name: &str, d: Vec3) -> Ev<Vec3> {
        let v = self.opt_point(line, b, name, d)?;
        if v.norm() < 1e-9 || !v.is_finite() { return err(line, format!("{name} has no direction"), "use X, Y, Z or [x,y,z]"); }
        Ok(v)
    }

    /// Asks for the lists among the arguments that bodies answer with, such as `b.center`.
    fn settle_lists(&mut self, line: u32, b: &mut Bound) -> Ev<()> {
        for v in b.vals.iter_mut().flatten() { if lazy_list(v) { *v = self.settle(line, v.clone())?; } }
        Ok(())
    }

    /// The same for the items of a list, such as `[p.center for p in posts]`.
    fn settle_items(&mut self, line: u32, v: Value) -> Ev<Value> {
        let Value::List(l) = &v else { return Ok(v) };
        if !l.items.iter().any(lazy_list) { return Ok(v); }
        let items = l.items.iter().map(|v| if lazy_list(v) { self.settle(line, v.clone()) } else { Ok(v.clone()) }).collect::<Ev<Vec<_>>>()?;
        self.list(line, items)
    }

    /// `x,y,z`, `[x,y,z]` or `[x,y],z=`.
    pub(crate) fn coordinates(&mut self, line: u32, b: &mut Bound) -> Ev<Vec3> {
        let (x, y, z) = (b.take("x"), b.take("y"), b.take("z"));
        let p = if let Some(v @ Value::List(_)) = x {
            if y.is_some() { return err(line, MIXED.0, MIXED.1); }
            self.point(line, v, "the position")? + Vec3::Z * match z { Some(z) => self.number(line, z, "z")?, None => 0.0 }
        } else {
            let mut c = [0.0; 3];
            for (c, v) in c.iter_mut().zip([x, y, z]) { if let Some(v) = v { *c = self.number(line, v, "a coordinate")?; } }
            Vec3::new(c[0], c[1], c[2])
        };
        if !(p.x.abs().max(p.y.abs()).max(p.z.abs()) <= tol::MAX_COORD) { return err(line, "a coordinate is over the limit of 1e6 mm", "use mm"); }
        Ok(p)
    }

    /// All bodies in a value: one, or a list of them.
    pub fn bodies(&mut self, line: u32, v: Value, what: &str) -> Ev<Vec<NodeId>> {
        match v {
            Value::Body(b) => Ok(vec![b]),
            Value::Poison => Err(Halt::Poison),
            Value::List(ref l) => {
                if let Some(t) = points(&v) { return err(line, format!("{what} is {t}, not a body"), "put a body there: cylinder(r,h).at(...)"); }
                let mut out = vec![];
                for v in &l.items { out.extend(self.bodies(line, v.clone(), what)?); }
                self.charge(line, out.len())?;
                Ok(out)
            }
            Value::Shape(_) => err(line, format!("{what} is a 2D shape, not a body"), "extrude it first: shape.extrude(h)"),
            v => err(line, format!("{what} is {}, not a body", self.what(&v)), "give a body"),
        }
    }

    fn single(&mut self, line: u32, v: Value, what: &str) -> Ev<NodeId> {
        let v = self.bodies(line, v, what)?;
        match v[..] {
            [b] => Ok(b),
            [] => err(line, format!("{what} is an empty list"), "give a body"),
            _ => self.boolean(line, BoolOp::Union, v),
        }
    }

    fn boolean(&mut self, line: u32, op: BoolOp, v: Vec<NodeId>) -> Ev<NodeId> {
        if v.len() == 1 && op != BoolOp::Intersection { return Ok(v[0]); }
        self.push(line, Op::Bool(op), v)
    }

    fn topo(&mut self, line: u32, b: NodeId) -> Ev<NodeId> { self.push(line, Op::Topo, vec![b]) }

    // Selectors

    pub fn is_selector(&self, v: &Value) -> bool {
        match v {
            Value::Sel(_) | Value::Pick(_) | Value::Body(_) | Value::Str(_) => true,
            Value::List(l) => match &l.items[..] { [Value::Num(_), Value::Num(_), Value::Num(_)] => true, v => !v.is_empty() && v.iter().all(|v| matches!(v, Value::Body(_))) },
            _ => false,
        }
    }

    pub(crate) fn selector(&mut self, line: u32, v: Value) -> Ev<Sel<Feat>> {
        Ok(match v {
            Value::Sel(s) => (*s).clone(),
            Value::Pick(p) => (*p.sel).clone(),
            Value::Str(s) => Sel::Feature(Feat::Label(s)),
            Value::Body(b) => Sel::Feature(Feat::Of(vec![b])),
            Value::Poison => return Err(Halt::Poison),
            Value::List(l) if l.items.iter().all(|v| matches!(v, Value::Num(_))) && l.items.len() == 3 => {
                let d = self.point(line, Value::List(l), "a direction")?;
                if d.norm() < 1e-9 { return err(line, "the direction is zero", "use X, Y, Z or [x,y,z]"); }
                Sel::Along(d)
            }
            v @ Value::List(_) => {
                let b = self.bodies(line, v, "a selector")?;
                if b.is_empty() { return err(line, "the list of bodies to select by is empty", "use another selector"); }
                Sel::Feature(Feat::Of(b))
            }
            v => return err(line, format!("{} is not a selector", self.what(&v)), "use words such as top, Z, round, r=3, or the name of a body"),
        })
    }

    fn checked_sel(&mut self, line: u32, s: Sel<Feat>) -> Ev<Sel<Feat>> {
        let (n, d) = sel_size(&s);
        self.charge(line, n)?;
        if n > MAX_SEL || d > MAX_SEL_DEPTH { return err(line, "the selection has too many parts", "use fewer selectors, or select by a list of bodies"); }
        Ok(s)
    }

    pub fn join_selectors(&mut self, line: u32, v: Vec<Value>, and: bool) -> Ev<Value> {
        let mut out = vec![];
        for v in v {
            match (self.selector(line, v)?, and) { (Sel::And(v), true) | (Sel::Or(v), false) => out.extend(v), (s, _) => out.push(s) }
        }
        Ok(Value::Sel(Arc::new(self.checked_sel(line, if and { Sel::And(out) } else { Sel::Or(out) })?)))
    }

    pub fn not_selector(&mut self, line: u32, v: Value) -> Ev<Value> {
        let s = self.selector(line, v)?;
        Ok(Value::Sel(Arc::new(self.checked_sel(line, Sel::Not(Box::new(s)))?)))
    }

    /// All selectors and filters of a call as one; `None` if there are none.
    pub(crate) fn selection(&mut self, line: u32, b: &mut Bound) -> Ev<Option<Sel<Feat>>> {
        let mut all = vec![];
        for v in std::mem::take(&mut b.rest) { all.push(self.selector(line, v)?); }
        for (name, v) in std::mem::take(&mut b.filters) { all.push(self.filter(line, name, v)?); }
        if all.is_empty() { return Ok(None); }
        self.checked_sel(line, facets(all)).map(Some)
    }

    /// `z=5` and the like.
    pub fn filter(&mut self, line: u32, name: &str, v: Value) -> Ev<Sel<Feat>> {
        if name == "n" {
            let n = self.whole(line, v, "n")?;
            if n < 1 { return err(line, "n must be at least 1", "n= is the expected number of matches"); }
            return Ok(Sel::Count(n as usize));
        }
        let (lo, hi) = match self.settle(line, v)? {
            Value::Num(x) => (x, x),
            // The holes that `.hole("M4")` makes.
            Value::Str(s) if name == "d" => { let d = bad(line, stock::named(&s))?.0.through(); (d, d) }
            v @ Value::List(_) => match self.numbers(line, v, name)?[..] { [a, b] if a <= b => (a, b), _ => return err(line, format!("{name}= takes one number or a range"), format!("write {name}=5 or {name}=[2,8]")) },
            _ => return err(line, format!("{name}= takes one number or a range"), format!("write {name}=5 or {name}=[2,8]")),
        };
        Ok(match name {
            "r" => Sel::R(lo, hi),
            "d" => Sel::R(lo / 2.0, hi / 2.0),
            "len" => Sel::Len(lo, hi),
            "area" => Sel::Area(lo, hi),
            "x" => Sel::Within(0, lo, hi),
            "y" => Sel::Within(1, lo, hi),
            _ => Sel::Within(2, lo, hi),
        })
    }

    /// Topology node and selection with feature ids, for an operation on `body`.
    pub fn resolve(&mut self, line: u32, sel: &Sel<Feat>, body: NodeId, what: What, text: &str) -> Ev<(NodeId, Sel<Ids>)> {
        if let Some((m, f)) = sel.misuse(what) { return err(line, m, f); }
        let topo = self.topo(line, body)?;
        let sel = self.eng.graph.resolve(sel, body, text).map_err(|(m, f)| Halt::Diag(Diag::new(line, m).fix(f)))?;
        Ok((topo, sel))
    }

    // Operators

    pub fn binary(&mut self, line: u32, op: BinOp, a: Value, b: Value) -> Ev<Value> {
        // Between selectors `&` is `and`.
        if op == BinOp::And && [&a, &b].iter().any(|v| matches!(v, Value::Sel(_) | Value::Pick(_))) { return self.join_selectors(line, vec![a, b], true); }
        let a = self.settle(line, a)?;
        let b = self.settle(line, b)?;
        let has_body = |v: &Value| match v { Value::Body(_) => true, Value::List(l) => l.items.iter().any(|v| matches!(v, Value::Body(_))), _ => false };
        let has_shape = |v: &Value| match v { Value::Shape(_) => true, Value::List(l) => l.items.iter().any(|v| matches!(v, Value::Shape(_))), _ => false };
        match (&a, &b) {
            (Value::Num(x), Value::Num(y)) => {
                let (x, y) = (*x, *y);
                if y == 0.0 && matches!(op, BinOp::Div | BinOp::FloorDiv | BinOp::Mod) { return err(line, "division by zero", "check the divisor"); }
                let r = match op {
                    BinOp::Add => x + y,
                    BinOp::Sub => x - y,
                    BinOp::Mul => x * y,
                    BinOp::Div => x / y,
                    BinOp::FloorDiv => (x / y).floor(),
                    // The sign follows the divisor, as in Python.
                    BinOp::Mod => x - y * (x / y).floor(),
                    BinOp::Pow => x.powf(y),
                    BinOp::And => return err(line, "`&` needs two bodies", "write `and` between conditions"),
                };
                if !r.is_finite() { return err(line, format!("{} {} {} is not a finite number", num(x), op.text(), num(y)), "check the values"); }
                Ok(Value::Num(r))
            }
            (Value::Str(x), Value::Str(y)) if op == BinOp::Add => { self.charge(line, x.len() + y.len())?; Ok(Value::Str(format!("{x}{y}").into())) }
            (Value::Str(_), _) | (_, Value::Str(_)) if op == BinOp::Add => err(line, "text and other values cannot be added", "write f\"text {value}\", or print(\"text\", value)"),
            (Value::List(x), Value::List(y)) if op == BinOp::Add => { let v = x.items.iter().chain(&y.items).cloned().collect(); self.list(line, v) }
            (Value::Form(x), Value::Form(y)) if op == BinOp::Add => { let mut c = x.cage.clone(); self.charge(line, c.faces.len() + y.cage.faces.len())?; c.add(&y.cage); if c.across().is_none() { c.mirror = None; } Ok(crate::forming::whole(c)) }
            (Value::Form(_), _) | (_, Value::Form(_)) => err(line, format!("`{}` does not work on {} and {}", op.text(), self.what(&a), self.what(&b)), "make the form a body first: f.solid()"),
            _ if has_body(&a) || has_body(&b) => self.combine(line, op, a, b),
            _ if has_shape(&a) || has_shape(&b) => self.combine_flat(line, op, a, b),
            (Value::List(_), Value::Num(_)) | (Value::Num(_), Value::List(_)) => err(line, format!("`{}` does not work on a list and a number", op.text()), "write [x*2 for x in list]"),
            (Value::List(_), Value::List(_)) => err(line, format!("`{}` does not work on lists", op.text()), "work on the items: a[0]-b[0], or [p-q for p,q in zip(a,b)]"),
            (Value::Bool(_), Value::Num(_)) | (Value::Num(_), Value::Bool(_)) => err(line, format!("`{}` does not work on {} and {}", op.text(), self.what(&a), self.what(&b)), "choose a number: x if test else y"),
            _ => err(line, format!("`{}` does not work on {} and {}", op.text(), self.what(&a), self.what(&b)), "check the two values"),
        }
    }

    fn combine(&mut self, line: u32, op: BinOp, a: Value, b: Value) -> Ev<Value> {
        let kind = match op {
            BinOp::Add => BoolOp::Union,
            BinOp::Sub => BoolOp::Difference,
            BinOp::And => BoolOp::Intersection,
            BinOp::Mul => return err(line, "`*` does not work on bodies", "write a & b for the common part, or b.scale(k)"),
            BinOp::Div | BinOp::FloorDiv | BinOp::Mod | BinOp::Pow => return err(line, format!("`{}` does not work on bodies", op.text()), "use +, - or &"),
        };
        let mut left = self.bodies(line, a, "the left side")?;
        let right = self.bodies(line, b, "the right side")?;
        if left.is_empty() && kind == BoolOp::Union { return if right.is_empty() { self.list(line, vec![]) } else { Ok(Value::Body(self.boolean(line, kind, right)?)) }; }
        let first = match left[..] {
            [b] => b,
            [] => return err(line, "the left side is an empty list", "start with a body"),
            _ if kind == BoolOp::Union => { left.extend(right); return Ok(Value::Body(self.boolean(line, kind, left)?)); }
            _ => return err(line, format!("the left side of `{}` is a list of bodies", op.text()), "join them first: union(list)"),
        };
        if right.is_empty() && kind != BoolOp::Intersection { return Ok(Value::Body(first)); }
        let right = if kind == BoolOp::Intersection && right.len() > 1 { vec![self.boolean(line, BoolOp::Union, right)?] } else { right };
        if right.is_empty() { return err(line, "the right side is an empty list", "give a body"); }
        let mut all = vec![first];
        all.extend(right);
        Ok(Value::Body(self.boolean(line, kind, all)?))
    }

    fn shapes(&mut self, line: u32, v: Value, what: &str) -> Ev<Vec<Arc<Profile>>> {
        match v {
            Value::Shape(p) => { self.charge(line, p.outer.len() + p.holes.iter().map(Vec::len).sum::<usize>())?; Ok(vec![p]) }
            Value::Poison => Err(Halt::Poison),
            Value::List(ref l) => {
                if let Some(t) = points(&v) { return err(line, format!("{what} is {t}, not a 2D shape"), "put a shape there: circle(r).at(...)"); }
                let mut out = vec![];
                for v in &l.items { out.extend(self.shapes(line, v.clone(), what)?); }
                Ok(out)
            }
            v => err(line, format!("{what} is {}, not a 2D shape", self.what(&v)), "combine 2D shapes with 2D shapes"),
        }
    }

    /// Outlines with their holes as a shape, or a list of them.
    pub fn regions(&mut self, line: u32, frame: Frame, parts: Vec<(flat::Loop, Vec<flat::Loop>)>) -> Ev<Value> {
        self.charge(line, parts.iter().map(|(o, i)| o.len() + i.iter().map(Vec::len).sum::<usize>()).sum())?;
        let mut v: Vec<Value> = parts.into_iter().map(|(outer, holes)| Value::Shape(Arc::new(Profile { frame, outer, holes }))).collect();
        if v.len() == 1 { Ok(v.swap_remove(0)) } else { self.list(line, v) }
    }

    /// The outlines of 2D shapes under a name each, all in the plane of the first one.
    pub(crate) fn flat_parts(&mut self, line: u32, parts: Vec<(String, Value)>) -> Ev<Vec<drawing::Named>> {
        let mut frame = None;
        parts.into_iter().map(|(name, v)| {
            if v.ty().meets(Ty::BODY) { return err(line, "bodies and 2D shapes don't go into one file", "export them one by one"); }
            let shapes = self.shapes(line, v, "what to export")?;
            let loops = shapes.iter().map(|p| bad(line, shape::in_frame(p, frame.get_or_insert(p.frame)))).collect::<Ev<_>>()?;
            Ok((name, loops))
        }).collect()
    }

    /// The same for 2D shapes in one plane. What falls apart is a list of shapes.
    fn combine_flat(&mut self, line: u32, op: BinOp, a: Value, b: Value) -> Ev<Value> {
        let kind = match op {
            BinOp::Add => BoolOp::Union,
            BinOp::Sub => BoolOp::Difference,
            BinOp::And => BoolOp::Intersection,
            BinOp::Mul => return err(line, "`*` does not work on 2D shapes", "write a & b for the common part, or a.scale(k)"),
            BinOp::Div | BinOp::FloorDiv | BinOp::Mod | BinOp::Pow => return err(line, format!("`{}` does not work on 2D shapes", op.text()), "use +, - or &"),
        };
        let (a, b) = (self.shapes(line, a, "the left side")?, self.shapes(line, b, "the right side")?);
        let Some(frame) = a.first().or(b.first()).map(|p| p.frame) else { return Err(Halt::Poison) };
        let loops = |v: &[Arc<Profile>]| flat::gather(v.iter().map(|p| shape::in_frame(p, &frame)).collect::<Result<Vec<_>, Bad>>()?);
        let (a, b) = (bad(line, loops(&a))?, bad(line, loops(&b))?);
        let (loops, missed) = bad(line, flat::combine(&a, &b, kind))?;
        if kind == BoolOp::Difference && let Some(m) = missed.first() {
            let (n, one) = (missed.len(), missed.len() == 1);
            if let Some(h) = m.hole && missed.iter().all(|m| m.hole.is_some()) {
                let fix = format!("the hole is {} x {} and the cut {} x {}; circle(r) takes the radius, circle(d=) the diameter", num(h.x), num(h.y), num(m.cut.x), num(m.cut.y));
                return err(line, format!("{n} of the cut shapes {} completely in a hole and cut nothing", if one { "lies" } else { "lie" }), fix);
            }
            return err(line, format!("{n} of the cut shapes {} the outline and cut nothing", if one { "misses" } else { "miss" }), "check the positions");
        }
        self.charge(line, loops.iter().map(Vec::len).sum())?;
        let mut parts: Vec<Value> = flat::regions(loops).into_iter().map(|(outer, holes)| Value::Shape(Arc::new(Profile { frame, outer, holes }))).collect();
        match parts.len() {
            0 => err(line, if kind == BoolOp::Difference { "nothing is left of the 2D shape" } else { "the 2D shapes have no common part" }, "check the positions"),
            1 => Ok(parts.swap_remove(0)),
            _ => self.list(line, parts),
        }
    }

    /// Rounds, bevels and offsets of 2D shapes. A list of shapes is worked on as a whole.
    fn on_shapes(&mut self, line: u32, name: &str, recv: Value, b: &mut Bound, text: &str) -> Ev<Value> {
        // What is in a list is known only now.
        fn odd(v: &Value) -> Option<&Value> { match v { Value::List(l) => l.items.iter().find_map(odd), Value::Shape(_) | Value::Poison => None, v => Some(v) } }
        match odd(&recv) {
            Some(Value::Body(_)) => return err(line, format!("a list of bodies has no `.{name}`"), "join the bodies first: union(list)"),
            Some(v) => return err(line, format!("`.{name}` needs a body or 2D shapes, not a list with {}", self.what(v)), "start from box, cylinder, rect, circle, ..."),
            None => {}
        }
        if b.label.is_some() { return err(line, "a 2D shape takes no name=", "name the body instead: .extrude(h,name=\"...\")"); }
        let listed = matches!(recv, Value::List(_));
        let all = self.shapes(line, recv, "the receiver")?;
        if all.is_empty() { return err(line, format!("`.{name}` was called on an empty list"), "fill it with 2D shapes first"); }
        let loops: Vec<Vec<flat::Loop>> = all.iter().map(|p| std::iter::once(&p.outer).chain(&p.holes).cloned().collect()).collect();
        let work = loops.iter().flatten().map(Vec::len).sum::<usize>();
        self.charge(line, 20 * work)?;
        let mut parts: Vec<Value> = vec![];
        let mut keep = |frame: Frame, outer, holes| parts.push(Value::Shape(Arc::new(Profile { frame, outer, holes })));
        if name == "offset" {
            let d = self.num_or(line, b, "d", 0.0)?;
            if !is_length(d.abs()) { return err(line, "the offset is zero or too large", "give a distance in mm; negative shrinks"); }
            if self.selection(line, b)?.is_some() { return err(line, "a 2D shape moves all of its sides", "extrude it first and move the faces of the body: b.offset(2,right)"); }
            for (p, l) in all.iter().zip(&loops) { for (outer, holes) in flat::regions(bad(line, trim::offset(l, d))?) { keep(p.frame, outer, holes); } }
            if parts.is_empty() { return err(line, format!("nothing is left of the 2D shape: it is nowhere wider than {}", num(-2.0 * d)), "pull it in by less"); }
        } else {
            let how = if name == "fillet" { Cut::Round(self.length(line, b, "r")?) } else { Cut::Bevel(self.length(line, b, "d")?) };
            if b.take("d2").or(b.take("on")).is_some() { return err(line, "a 2D shape takes one chamfer size", "for two sizes extrude it first and work on the edges of the body"); }
            if b.take("to").is_some() { return err(line, "the corners of a 2D shape have one radius each", "extrude it first and round the edges with to="); }
            if let Some(v) = b.take("smooth") && matches!(self.settle(line, v)?, Value::Bool(true)) { return err(line, "corners of a 2D shape cannot be smooth ones", "extrude it first and round the edges of the body: b.fillet(2,Z,smooth=True)"); }
            let sel = self.selection(line, b)?;
            let chosen = self.corners(line, name, &all, &loops, sel, text)?;
            let cut = bad(line, trim::cut_all(&loops, &chosen, how))?;
            for (p, mut l) in all.iter().zip(cut) { let holes = l.split_off(1); keep(p.frame, l.swap_remove(0), holes); }
        }
        if parts.len() == 1 && !listed { Ok(parts.swap_remove(0)) } else { self.list(line, parts) }
    }

    /// The corners of each shape that a selection means. They are selected like the edges that
    /// they become in a body.
    fn corners(&mut self, line: u32, name: &str, all: &[Arc<Profile>], loops: &[Vec<flat::Loop>], sel: Option<Sel<Feat>>, text: &str) -> Ev<Vec<Vec<Corner>>> {
        let found: Vec<Vec<Corner>> = loops.iter().map(|l| trim::corners(l)).collect();
        if found.iter().all(Vec::is_empty) { return err(line, format!("{name}: the 2D shape has no corners"), "its sides already meet smoothly"); }
        let Some(sel) = sel else { return Ok(found) };
        if let Some((m, f)) = sel.misuse(What::Corners) { return err(line, m, f); }
        let edges: Vec<EdgeInfo> = all.iter().zip(&found).flat_map(|(p, c)| c.iter().map(|c| {
            let mid = p.frame.to_world(Vec3::new(c.at.x, c.at.y, 0.0));
            let bend = if c.turn > 0.0 { Bend::Convex } else { Bend::Concave };
            EdgeInfo { kind: EdgeKind::Line { dir: p.frame.z() }, bounds: Aabb3::from_points([mid]), len: 0.0, mid, bend, inner: c.of > 0, faces: [0, 0], origin: Origin::default(), also: vec![] }
        })).collect();
        // Along an axis in which the shapes have no size, no corner is further out than another.
        let level = [0, 1, 2].map(|k| edges.iter().all(|e| (axis(e.mid, k) - axis(edges[0].mid, k)).abs() < 1e-6));
        if sel.any(&|s| matches!(s, Sel::Side(k, _) if level[*k])) { return err(line, format!("{name}: a 2D shape is flat, so `{text}` does not tell its corners apart"), CORNERS); }
        let topo = Topo { faces: vec![], edges, parts: vec![(0, 0)] };
        let hit = pick(&sel.map(&mut |_| Ids::default()), &topo, What::Corners).map_err(|e| Halt::Diag(Diag::new(line, format!("{name}: {}", e.message.replace("{sel}", &format!("`{text}`")))).fix(e.fix)))?;
        let mut first = 0;
        Ok(found.into_iter().map(|c| { let from = first; first += c.len(); c.into_iter().enumerate().filter(|(i, _)| hit.binary_search(&(from + i)).is_ok()).map(|(_, c)| c).collect() }).collect())
    }

    /// Joins bodies or 2D shapes, given one by one or as lists.
    fn join(&mut self, line: u32, v: Vec<Value>, what: &str) -> Ev<Value> {
        fn first(v: &[Value]) -> Option<&Value> { v.iter().find_map(|v| if let Value::List(l) = v { first(&l.items) } else { Some(v) }) }
        let flat = matches!(first(&v), Some(Value::Shape(_)));
        let list = self.list(line, v)?;
        if flat { let none = self.list(line, vec![])?; return self.combine_flat(line, BinOp::Add, list, none); }
        let v = self.bodies(line, list, what)?;
        if v.is_empty() { return err(line, "union of nothing", "give bodies or a list of them"); }
        Ok(Value::Body(self.boolean(line, BoolOp::Union, v)?))
    }

    // Functions

    fn elems(&mut self, line: u32, rest: Vec<Value>, what: &str) -> Ev<Vec<Elem>> {
        // One list of points, or the points one by one.
        let nested = |l: &List| l.items.iter().any(|v| matches!(v, Value::List(_) | Value::Elem(_)) || lazy_list(v));
        let items = match &rest[..] { [Value::List(l)] if nested(l) => l.items.clone(), _ => rest };
        self.charge(line, items.len())?;
        items.into_iter().map(|v| match v { Value::Elem(e) => Ok((*e).clone()), v => self.point(line, v, what).map(Elem::Point) }).collect()
    }

    pub(crate) fn body(&mut self, line: u32, op: Op) -> Ev<Value> { Ok(Value::Body(self.push(line, op, vec![])?)) }
    fn shape(&self, line: u32, p: Result<Profile, Bad>) -> Ev<Value> { Ok(Value::Shape(Arc::new(bad(line, p)?))) }

    /// The words for how a surface goes over into others.
    fn joins(&mut self, line: u32, b: &mut Bound) -> Ev<Vec<Join>> {
        let v = match b.take("join") { None | Some(Value::None) => return Ok(vec![]), Some(v) => self.settle(line, v)? };
        let all: Vec<Value> = match v { Value::List(l) => l.items.to_vec(), v => vec![v] };
        all.into_iter().map(|v| match &v {
            Value::Str(s) if &**s == "touch" => Ok(Join::Touch),
            Value::Str(s) if &**s == "tangent" => Ok(Join::Tangent),
            Value::Str(s) if &**s == "curvature" => Ok(Join::Curved),
            v => err(line, format!("there is no join {}", self.what(v)), "use \"touch\", \"tangent\" or \"curvature\""),
        }).collect()
    }

    /// `guides=` and `grow=`: lines that a shape follows, and what they do to it.
    fn guides(&mut self, line: u32, b: &mut Bound, name: &str) -> Ev<(Vec<Arc<Path>>, Grow)> {
        let mut lines = vec![];
        let mut todo: Vec<Value> = b.take("guides").filter(|v| !matches!(v, Value::None)).into_iter().collect();
        while let Some(v) = todo.pop() {
            self.charge(line, 1)?;
            match v {
                Value::Path(p) => lines.push(p),
                Value::List(l) => todo.extend(l.items.iter().rev().cloned()),
                v => return err(line, format!("guides of {name} are paths, not {}", self.what(&v)), "guides=[path([5,0,0],[9,0,30])]"),
            }
        }
        let grow = match b.take("grow") { None | Some(Value::None) => return Ok((lines, Grow::Even)), Some(v) => self.settle(line, v)? };
        if lines.is_empty() { return err(line, "grow says what guide lines do, and there is none", "add guides=path([5,0,0],[9,0,30])"); }
        let grow = match &grow {
            Value::Str(s) if &**s == "even" => Grow::Even,
            Value::Str(s) if &**s == "toward" => Grow::Toward,
            Value::Str(s) if &**s == "turn" => Grow::Turn,
            v => return err(line, match v { Value::Str(s) => format!("there is no grow \"{s}\""), v => format!("grow is a word, not {}", self.what(v)) }, "use \"even\", \"toward\" or \"turn\""),
        };
        Ok((lines, grow))
    }

    /// What a shape does on its way along a path, or nothing if it only goes along.
    fn led(&mut self, line: u32, b: &mut Bound) -> Ev<Option<(Vec<Arc<Path>>, Grow, f64, f64)>> {
        let (guides, grow) = self.guides(line, b, "sweep")?;
        let twist = self.num_or(line, b, "twist", 0.0)?;
        if !(twist.abs() <= MAX_TWIST) { return err(line, format!("a twist of {} degrees is too much", num(twist)), format!("use at most {MAX_TWIST}")); }
        let scale = match self.opt_num(line, b, "scale")? { Some(x) => self.positive(line, x, "scale")?, None => 1.0 };
        if !guides.is_empty() && (twist != 0.0 || scale != 1.0) { return err(line, "sweep got guides and a twist or scale", "a guide line already says how the shape turns and grows: take one of the two"); }
        Ok((!guides.is_empty() || twist != 0.0 || scale != 1.0).then_some((guides, grow, twist.to_radians(), scale)))
    }

    /// Edges of a body, or all open ones of it.
    fn edged(&mut self, line: u32, v: Value, name: &str) -> Ev<(Option<Sel<Ids>>, Vec<NodeId>)> {
        match v {
            Value::Pick(p) if p.what == What::Edges => { let (t, s) = self.resolve(line, &p.sel, p.body, What::Edges, &p.text)?; Ok((Some(s), vec![p.body, t])) }
            Value::Body(n) => { let t = self.topo(line, n)?; Ok((None, vec![n, t])) }
            v => err(line, format!("{name} takes edges, not {}", self.what(&v)), format!("{name}(a.edges(right),...)")),
        }
    }

    /// Lines for a surface to run through, in their order.
    fn leads(&mut self, line: u32, v: Value, name: &str, what: &str) -> Ev<Vec<(Lead, Vec<NodeId>)>> {
        let mut out = vec![];
        let mut todo = vec![v];
        while let Some(v) = todo.pop() {
            self.charge(line, 1)?;
            match v {
                Value::Path(p) => out.push((Lead::Path(p), vec![])),
                Value::List(l) => todo.extend(l.items.iter().rev().cloned()),
                v @ (Value::Pick(_) | Value::Body(_)) => { let (s, f) = self.edged(line, v, name)?; out.push((Lead::Edges(s), f)); }
                v => return err(line, format!("{what} of {name} is {}, not a line", self.what(&v)), "give edges or paths"),
            }
        }
        Ok(out)
    }

    /// An argument that is True or False.
    fn switch(&mut self, line: u32, b: &mut Bound, name: &str) -> Ev<bool> {
        Ok(match b.take(name) { Some(v) => matches!(self.settle(line, v)?, Value::Bool(true)), None => false })
    }

    /// `size="M8"`
    fn size(&mut self, line: u32, b: &mut Bound, how: &str) -> Ev<(&'static Size, f64)> {
        match b.take("size") { Some(Value::Str(n)) => bad(line, stock::named(&n)), _ => err(line, format!("{} needs a size", b.sig.name), how) }
    }

    /// A half section `[radius, height]` turned about z.
    fn lathe(&mut self, line: u32, half: &[[f64; 2]]) -> Ev<NodeId> {
        self.push(line, Op::Revolve { profile: Arc::new(stock::turned(half)), origin: Vec3::ZERO, axis: Vec3::Z, angle: TAU }, vec![])
    }

    /// Cuts the groove of a thread into a body.
    fn threaded(&mut self, line: u32, b: NodeId, t: &Thread, from: f64, to: f64) -> Ev<NodeId> {
        let (profile, path) = t.groove(from, to);
        let groove = self.push(line, Op::Sweep { profile: Arc::new(profile), path: Arc::new(path) }, vec![])?;
        self.boolean(line, BoolOp::Difference, vec![b, groove])
    }

    /// Pieces of a threaded rod that stand on each other from `from` to `to`, `turns` high each and
    /// the last one as high as is left. One long groove would take the kernel far longer.
    fn rods(&mut self, line: u32, t: &Thread, from: f64, to: f64) -> Ev<Vec<NodeId>> {
        let (n, step) = stock::pieces((to - from) / t.pitch);
        let step = step * t.pitch;
        self.charge(line, 10 * n)?;
        let mut all = vec![];
        for i in 0..n {
            let (a, b) = (from + i as f64 * step, if i + 1 == n { to } else { from + (i + 1) as f64 * step });
            let core = self.lathe(line, &[[0.0, a], [t.r, a], [t.r, b], [0.0, b]])?;
            all.push(self.threaded(line, core, t, a - t.pitch, b + t.pitch)?);
        }
        Ok(all)
    }

    fn joined(&mut self, line: u32, all: Vec<NodeId>) -> Ev<NodeId> {
        if let [one] = all[..] { return Ok(one); }
        self.boolean(line, BoolOp::Union, all)
    }

    fn copies(&mut self, line: u32, v: Value, what: &str) -> Ev<i64> {
        let n = self.whole(line, v, what)?;
        if !(1..=MAX_COPIES).contains(&n) { return err(line, format!("{what} is {n}, but must be 1 to {MAX_COPIES}"), "give a whole number of copies"); }
        Ok(n)
    }

    /// `center=True`
    fn centred(&mut self, line: u32, b: &mut Bound) -> Ev<bool> {
        Ok(match b.take("center") { Some(v) => matches!(self.settle(line, v)?, Value::Bool(true)), None => false })
    }

    /// Where a body of height `h` starts on the z axis.
    fn base(&mut self, line: u32, b: &mut Bound, h: f64) -> Ev<f64> { Ok(if self.centred(line, b)? { -h / 2.0 } else { 0.0 }) }

    /// The frame of a round body that stands at height `base`, or as far along `axis=`.
    fn stand(&mut self, line: u32, b: &mut Bound, base: f64) -> Ev<Frame> {
        let dir = self.direction(line, b, "axis", Vec3::Z)?;
        let dir = dir.normalized().unwrap_or(Vec3::Z);
        if dir == Vec3::Z { return Ok(at_frame(dir * base)); }
        let across = if dir.cross(Vec3::Z).norm() < 1e-9 { Vec3::X } else { Vec3::Z.cross(dir) };
        Frame::new(dir * base, dir, across).map_or_else(|| Err(Halt::Poison), Ok)
    }

    /// Sorts what goes into a hull into shapes and points.
    fn hull_parts(&mut self, line: u32, v: Value, shapes: &mut Vec<Arc<Profile>>, points: &mut Vec<Vec3>) -> Ev<()> {
        self.charge(line, 1)?;
        match v {
            Value::Shape(p) => { self.charge(line, 4 * p.outer.len())?; shapes.push(p); }
            Value::Poison => return Err(Halt::Poison),
            v if lazy_list(&v) => { let v = self.settle(line, v)?; return self.hull_parts(line, v, shapes, points); }
            Value::List(l) if l.items.first().is_some_and(is_number) => points.push(self.point(line, Value::List(l), "a point of hull")?),
            Value::List(l) => for v in &l.items { self.hull_parts(line, v.clone(), shapes, points)?; },
            v => return err(line, format!("hull works on 2D shapes, not on {}", self.what(&v)), "extrude afterwards: hull(circle(10),circle(5).at(40,0)).extrude(8)"),
        }
        Ok(())
    }

    pub fn function(&mut self, line: u32, name: &str, mut b: Bound) -> Ev<Value> {
        let b = &mut b;
        self.settle_lists(line, b)?;
        let numeric = |x: f64| if x.is_finite() { Ok(Value::Num(x)) } else { err(line, format!("{name} has no value here"), "check the argument") };
        match name {
            "box" => {
                if let (Some(Value::List(_)), Some(Value::List(_))) = (&b.vals[0], &b.vals[1]) {
                    if b.vals[2].is_some() { return err(line, "box got two corners and a height", "write box([x,y,z],[x,y,z]) or box(w,d,h)"); }
                    if b.vals[3].is_some() { return err(line, "box got two corners and `center`", "write box([x,y,z],[x,y,z]) or box(w,d,h,center=True)"); }
                    let (p, q) = (self.opt_point(line, b, "w", Vec3::ZERO)?, self.opt_point(line, b, "d", Vec3::ZERO)?);
                    let (lo, hi) = (p.min(q), p.max(q));
                    let s = hi - lo;
                    if !(is_length(s.x) && is_length(s.y) && is_length(s.z)) { return err(line, "the two corners enclose no volume", "they must differ in x, y and z"); }
                    return self.body(line, Op::Cuboid { frame: at_frame(lo), size: s });
                }
                if matches!(b.vals[0], Some(Value::List(_))) { return err(line, "box takes separate numbers", "write box(w,d,h)"); }
                let s = Vec3::new(self.length(line, b, "w")?, self.length(line, b, "d")?, self.length(line, b, "h")?);
                let base = self.base(line, b, s.z)?;
                self.body(line, Op::Cuboid { frame: at_frame(Vec3::new(-s.x / 2.0, -s.y / 2.0, base)), size: s })
            }
            "cylinder" => {
                let r = self.radius(line, b)?;
                let h = self.length(line, b, "h")?;
                let base = self.base(line, b, h)?;
                let frame = self.stand(line, b, base)?;
                self.body(line, Op::Cylinder { frame, r, h })
            }
            "cone" => {
                let (r1, r2) = (self.num_or(line, b, "r1", 0.0)?, self.num_or(line, b, "r2", 0.0)?);
                let h = self.length(line, b, "h")?;
                if r1 < 0.0 || r2 < 0.0 || r1.max(r2) < tol::LINEAR { return err(line, "a cone needs radii of 0 or more, not both 0", "cone(bottom radius, top radius, height)"); }
                let base = self.base(line, b, h)?;
                let frame = self.stand(line, b, base)?;
                if (r1 - r2).abs() < tol::LINEAR { return self.body(line, Op::Cylinder { frame, r: r1, h }); }
                self.body(line, Op::Cone { frame, r1, r2, h })
            }
            "sphere" => { let r = self.radius(line, b)?; self.body(line, Op::Sphere { frame: Frame::WORLD, r }) }
            "torus" => {
                let (major, minor) = (self.length(line, b, "r1")?, self.length(line, b, "r2")?);
                if minor >= major - tol::LINEAR { return err(line, format!("the tube radius {} must be smaller than the ring radius {}", num(minor), num(major)), "torus(ring radius, tube radius)"); }
                let frame = self.stand(line, b, 0.0)?;
                self.body(line, Op::Torus { frame, major, minor })
            }
            "rect" => {
                let r = self.num_or(line, b, "r", 0.0)?;
                if let (Some(Value::List(_)), Some(Value::List(_))) = (&b.vals[0], &b.vals[1]) {
                    let (p, q) = (self.opt_point(line, b, "w", Vec3::ZERO)?, self.opt_point(line, b, "h", Vec3::ZERO)?);
                    let (lo, hi) = (p.min(q), p.max(q));
                    if p.z != 0.0 || q.z != 0.0 { return err(line, "a corner of rect is not in the xy plane", "give [x,y], then place it with .at(z=) or .on()"); }
                    if !(is_length(hi.x - lo.x) && is_length(hi.y - lo.y)) { return err(line, "the two corners enclose no area", "they must differ in x and y"); }
                    let p = bad(line, shape::rect(hi.x - lo.x, hi.y - lo.y, r))?;
                    let Some(p) = shape::transform_profile(&p, &Transform::translation((lo + hi) / 2.0)) else { return Err(Halt::Poison) };
                    return Ok(Value::Shape(Arc::new(p)));
                }
                if matches!(b.vals[0], Some(Value::List(_))) { return err(line, "rect takes separate numbers", "write rect(w,h), or rect([x,y],[x,y]) between two corners"); }
                let (w, h) = (self.length(line, b, "w")?, self.length(line, b, "h")?);
                self.shape(line, shape::rect(w, h, r))
            }
            "sketch" => self.new_sketch(line),
            "form" => self.new_form(line, b),
            "circle" => { let r = self.radius(line, b)?; self.shape(line, shape::circle(r)) }
            "ellipse" => { let (x, y) = (self.length(line, b, "rx")?, self.length(line, b, "ry")?); self.shape(line, shape::ellipse(x, y)) }
            "slot" => { let (w, h) = (self.length(line, b, "w")?, self.length(line, b, "h")?); self.shape(line, shape::slot(w, h)) }
            "ngon" => {
                let v = b.take("n").unwrap_or(Value::None);
                let n = self.whole(line, v, "n")?;
                if !(3..=1000).contains(&n) { return err(line, format!("a polygon with {n} sides"), "use 3 to 1000 sides"); }
                let r = match (self.opt_num(line, b, "r")?, self.opt_num(line, b, "across")?) {
                    (Some(r), None) => {
                        // A radius with many decimals is mostly a width across flats, calculated by
                        // hand and rounded.
                        let across = 2.0 * r * (TAU / 2.0 / n as f64).cos();
                        let (meant, off) = ((across * 2.0).round() / 2.0, (r * 100.0 - (r * 100.0).round()).abs());
                        if n % 2 == 0 && off > 1e-6 && (across - meant).abs() > 1e-6 && (across - meant).abs() < 5e-4 * across {
                            self.hint(line, format!("ngon: r={} looks like a rounded result for {} across", num(r), num(meant)), format!("write ngon({n},across={})", num(meant)));
                        }
                        r
                    }
                    (None, Some(a)) => a / 2.0 / (TAU / 2.0 / n as f64).cos(),
                    _ => return err(line, "ngon needs either r= or across=", "ngon(6,across=10) for a 10 mm wrench size"),
                };
                self.charge(line, n as usize)?;
                self.shape(line, shape::ngon(n as usize, r))
            }
            "poly" => {
                let r = self.num_or(line, b, "r", 0.0)?;
                let e = self.elems(line, std::mem::take(&mut b.rest), "a point")?;
                let points = e.iter().flat_map(|e| match e { Elem::Point(p) | Elem::Smooth(p) | Elem::ArcRadius { end: p, .. } => vec![*p], Elem::Arc { mid, end } => vec![*mid, *end], Elem::Spline(p) => p.clone(), Elem::Free(c) => c.poles.clone(), Elem::Oval { center, a, b, end } => vec![*center, *a, *b, *end] });
                if let Some(p) = points.into_iter().find(|p| p.z != 0.0) { return err(line, format!("point {} of poly is not in the xy plane", point(p)), "draw with [x,y], then place the shape with .at(z=) or .on()"); }
                self.shape(line, shape::poly(&e, r))
            }
            "hull" => {
                let (mut shapes, mut points) = (vec![], vec![]);
                for v in std::mem::take(&mut b.rest) { self.hull_parts(line, v, &mut shapes, &mut points)?; }
                let frame = shapes.first().map_or(Frame::WORLD, |p| p.frame);
                let loops = bad(line, shapes.iter().map(|p| Ok(shape::in_frame(p, &frame)?.swap_remove(0))).collect::<Result<Vec<_>, Bad>>())?;
                let flat = points.iter().map(|p| {
                    let q = frame.to_local(*p);
                    if q.z.abs() > tol::LINEAR { return err(line, format!("point {} of hull is not in the plane of the shape", point(*p)), "draw with [x,y], then place the result with .at(z=) or .on()"); }
                    Ok(Vec2::new(q.x, q.y))
                }).collect::<Ev<Vec<_>>>()?;
                let outer = bad(line, hull::hull(&loops, &flat))?;
                Ok(Value::Shape(Arc::new(Profile { frame, outer, holes: vec![] })))
            }
            "text" => {
                let Some(Value::Str(t)) = b.take("text") else { return err(line, "text needs what to write", "text(\"M8\",10)") };
                let h = self.length(line, b, "h")?;
                let font = match b.take("font") { Some(Value::Str(n)) => Some(self.input(line, &n)?), _ => None };
                let align = match b.take("align") {
                    Some(Value::Str(a)) => match &*a { "left" => Align::Left, "center" => Align::Center, "right" => Align::Right, a => return err(line, format!("there is no align \"{a}\""), "align=\"left\", \"center\" or \"right\"") },
                    _ => Align::Center,
                };
                let gap = self.num_or(line, b, "gap", 0.0)?;
                self.charge(line, 100 * t.len())?;
                let parts = bad(line, text::outlines(&t, h, font.as_deref(), align, gap))?;
                self.regions(line, Frame::WORLD, parts)
            }
            "gear" => {
                let m = self.length(line, b, "m")?;
                let v = b.take("z").unwrap_or(Value::None);
                let z = self.whole(line, v, "z")?;
                let angle = self.num_or(line, b, "angle", 20.0)?;
                let (inner, gap) = (self.switch(line, b, "inner")?, self.num_or(line, b, "gap", 0.0)?);
                let teeth = usize::try_from(z).unwrap_or(0);
                self.charge(line, 30 * teeth.min(1000))?;
                let x = self.num_or(line, b, "x", 0.0)?;
                let p = bad(line, stock::gear(m, teeth, angle, inner, gap, x))?;
                if !inner && teeth < stock::fewest(angle, x) && angle < 25.0 {
                    // Rounded up, so that following the advice is enough.
                    let more = ((1.0 - teeth as f64 * angle.to_radians().sin().powi(2) / 2.0) * 100.0 - 1e-9).ceil() / 100.0;
                    self.hint(line, format!("gear: with {z} teeth and an angle of {} the feet of the teeth can jam in a large gear", num(angle)), format!("use {} teeth or more, x={} here and gear_dist for the distance, or angle=25 for both gears", stock::fewest(angle, x), num(more)));
                }
                Ok(Value::Shape(Arc::new(p)))
            }
            "gear_dist" => {
                let m = self.length(line, b, "m")?;
                let mut z = [0; 2];
                for (z, n) in z.iter_mut().zip(["z1", "z2"]) { let v = b.take(n).unwrap_or(Value::None); *z = usize::try_from(self.whole(line, v, n)?).unwrap_or(0); }
                let x = [self.num_or(line, b, "x1", 0.0)?, self.num_or(line, b, "x2", 0.0)?];
                let (angle, inner) = (self.num_or(line, b, "angle", 20.0)?, self.switch(line, b, "inner")?);
                Ok(Value::Num(bad(line, stock::gear_dist(m, z, x, angle, inner))?))
            }
            "thread" => {
                let (inner, gap) = (self.switch(line, b, "inner")?, self.num_or(line, b, "gap", 0.0)?);
                let given = self.opt_num(line, b, "pitch")?;
                let (d, pitch) = match b.take("size") {
                    Some(Value::Str(n)) => { let (s, p) = bad(line, stock::named(&n))?; (s.d, given.unwrap_or(p)) }
                    Some(v) => {
                        let d = self.number(line, v, "size")?;
                        let d = self.positive(line, d, "size")?;
                        let Some(p) = given else { return err(line, "a thread given by its diameter needs a pitch", "thread(30,10,pitch=2), or a size such as thread(\"M8\",20)") };
                        (d, p)
                    }
                    None => return err(line, "thread needs a size", "thread(\"M8\",20)"),
                };
                let h = self.length(line, b, "h")?;
                let t = bad(line, Thread::new(d, pitch, inner, gap))?;
                let all = self.rods(line, &t, 0.0, h)?;
                Ok(Value::Body(self.joined(line, all)?))
            }
            "screw" => {
                let (s, pitch) = self.size(line, b, "screw(\"M4\",16)")?;
                let length = self.length(line, b, "length")?;
                let head = match b.take("head") { Some(Value::Str(n)) => n.to_string(), _ => "socket".into() };
                let plain = self.switch(line, b, "plain")?;
                let t = bad(line, Thread::new(s.d, pitch, false, 0.0))?;
                let r = s.d / 2.0;
                // The shaft hangs down from z=0, where the head rests; a flat head ends there. A point
                // thinner than the core of the thread leads it in. The thread starts on a flat step,
                // because the kernel can't cut its flanks with a cone reliably.
                let c = (0.75 * pitch).min(length / 4.0);
                let point = t.root() - 0.04 * r;
                let tip = [[0.0, -length], [point - 0.5 * c, -length], [point, 0.5 * c - length], [point, c - length]];
                // The thread runs out below the head. If it is long, its lower part is put on as rods.
                let end = if head == "flat" { -(s.flat.map_or(0.0, |f| f[0]) - s.d) / 2.0 } else { 0.0 } - pitch;
                if !plain && end - pitch <= -length { return err(line, format!("a length of {} leaves no room for the thread", num(length)), "use a longer screw, or plain=True"); }
                let (n, step) = stock::pieces((end - c + length) / pitch);
                let low = c - length + if plain { 0.0 } else { (n - 1) as f64 * step * pitch };
                let long = low > c - length;
                let mut half = if long { vec![[0.0, low]] } else { tip.to_vec() };
                half.push([r, low]);
                let (top, key) = match head.as_str() {
                    "hex" => (s.hex[1], None),
                    "socket" => (s.d, Some((s.socket[1], s.socket[2]))),
                    "flat" => {
                        let Some([dk, key, deep]) = s.flat else { return err(line, format!("there is no flat head for M{}", num(s.d)), "use head=\"socket\", or M2 to M12, M16 or M20") };
                        let k = (dk - s.d) / 2.0;
                        if length <= k + c { return err(line, format!("the head alone is {} long: the length of a flat head screw counts it", num(k)), "use a longer screw"); }
                        half.extend([[r, -k], [dk / 2.0, 0.0]]);
                        (0.0, Some((key, deep)))
                    }
                    _ => return err(line, format!("there is no head \"{head}\""), "head=\"socket\", \"hex\" or \"flat\""),
                };
                match head.as_str() { "socket" => half.extend([[r, 0.0], [s.socket[0] / 2.0, 0.0], [s.socket[0] / 2.0, top]]), "hex" => half.push([r, 0.0]), _ => {} }
                half.push([0.0, if head == "hex" { 0.0 } else { top }]);
                let mut body = self.lathe(line, &half)?;
                if head == "hex" {
                    let across = bad(line, shape::ngon(6, s.hex[0] / 3f64.sqrt()))?;
                    let cap = self.push(line, Op::Extrude { profile: Arc::new(across), dir: Vec3::Z * top }, vec![])?;
                    body = self.boolean(line, BoolOp::Union, vec![body, cap])?;
                }
                if let Some((key, deep)) = key {
                    let p = bad(line, shape::ngon(6, key / 3f64.sqrt()))?;
                    let p = Profile { frame: at_frame(Vec3::Z * (top - deep)), ..p };
                    let hole = self.push(line, Op::Extrude { profile: Arc::new(p), dir: Vec3::Z * deep }, vec![])?;
                    body = self.boolean(line, BoolOp::Difference, vec![body, hole])?;
                }
                if !plain {
                    body = self.threaded(line, body, &t, if long { low - pitch } else { -length - pitch }, end)?;
                    if long {
                        let mut all = vec![body];
                        all.extend(self.rods(line, &t, c - length, low)?);
                        let mut half = tip.to_vec();
                        half.push([0.0, c - length]);
                        all.push(self.lathe(line, &half)?);
                        body = self.joined(line, all)?;
                    }
                }
                Ok(Value::Body(body))
            }
            "nut" => {
                let (s, pitch) = self.size(line, b, "nut(\"M4\")")?;
                let (plain, gap) = (self.switch(line, b, "plain")?, self.num_or(line, b, "gap", 0.0)?);
                let t = bad(line, Thread::new(s.d, pitch, true, gap))?;
                let across = bad(line, shape::ngon(6, s.hex[0] / 3f64.sqrt()))?;
                let block = self.push(line, Op::Extrude { profile: Arc::new(across), dir: Vec3::Z * s.nut }, vec![])?;
                let bore = if plain { t.root() } else { t.r };
                // Wider than the thread at both ends, so that a screw finds its way in. The thread is
                // cut only between them: what reaches past its end the kernel can't cut reliably.
                let (w, c) = (t.r + 0.06 * pitch, 0.4 * pitch);
                let mut tool = self.lathe(line, &[[0.0, c], [bore, c], [bore, s.nut - c], [0.0, s.nut - c]])?;
                if !plain { tool = self.threaded(line, tool, &t, c - pitch, s.nut - c + pitch)?; }
                let mut ends = vec![block];
                for (z, up) in [(0.0, 1.0), (s.nut, -1.0)] {
                    let mut half = [[0.0, z], [w + c / 2.0, z], [w, z + up * c], [0.0, z + up * c]];
                    if up < 0.0 { half.reverse(); }
                    ends.push(self.lathe(line, &half)?);
                }
                let open = self.boolean(line, BoolOp::Difference, ends)?;
                Ok(Value::Body(self.boolean(line, BoolOp::Difference, vec![open, tool])?))
            }
            "path" => { let r = self.num_or(line, b, "r", 0.0)?; let e = self.elems(line, std::mem::take(&mut b.rest), "a point")?; Ok(Value::Path(Arc::new(bad(line, shape::path(&e, r))?))) }
            "arc" => {
                let mid = self.opt_point(line, b, "mid", Vec3::ZERO)?;
                let end = b.take("end");
                let r = self.opt_num(line, b, "r")?;
                let e = match (end, r) {
                    (Some(e), None) => Elem::Arc { mid, end: self.point(line, e, "the end of the arc")? },
                    (None, Some(r)) if r != 0.0 => Elem::ArcRadius { end: mid, r },
                    (None, None) => Elem::Smooth(mid),
                    _ => return err(line, "arc got both a middle point and a radius, or r=0", "arc([middle],[end]), arc([end],r=5), or arc([end]) to go on smoothly"),
                };
                Ok(Value::Elem(Arc::new(e)))
            }
            "spline" => {
                let p: Vec<Vec3> = self.elems(line, std::mem::take(&mut b.rest), "a point")?.into_iter().map(|e| match e { Elem::Point(p) => Ok(p), _ => err(line, "a spline takes only points", "spline([x,y],[x,y])") }).collect::<Ev<_>>()?;
                if p.is_empty() { return err(line, "a spline needs at least one point", "spline([x,y],[x,y])"); }
                Ok(Value::Elem(Arc::new(Elem::Spline(p))))
            }
            "nurbs" => {
                let poles: Vec<Vec3> = self.elems(line, std::mem::take(&mut b.rest), "a pole")?.into_iter().map(|e| match e { Elem::Point(p) => Ok(p), _ => err(line, "nurbs takes only points as poles", "nurbs([x,y],[x,y],[x,y],knots=[0,0,0,0,1,1,1,1])") }).collect::<Ev<_>>()?;
                let degree = match b.take("degree") { Some(v) => self.whole(line, v, "degree")?, None => 3 };
                if !(1..=25).contains(&degree) { return err(line, format!("the degree is {degree}"), "use 1 to 25; 3 is usual"); }
                let (degree, n) = (degree as usize, poles.len() + 1);
                let knots = match b.take("knots") {
                    Some(v) => self.numbers(line, v, "a knot")?,
                    // Even steps, held at both ends.
                    None => (0..n + degree + 1).map(|i| i.clamp(degree, n.max(degree)) as f64 - degree as f64).collect(),
                };
                let weights = match b.take("weights") { Some(v) => self.numbers(line, v, "a weight")?, None => vec![] };
                self.charge(line, knots.len())?;
                Ok(Value::Elem(Arc::new(Elem::Free(Nurbs { degree, knots, poles, weights }))))
            }
            "ellipse_arc" => {
                let [center, a, u, end] = ["center", "a", "b", "end"].map(|n| self.opt_point(line, b, n, Vec3::ZERO));
                Ok(Value::Elem(Arc::new(Elem::Oval { center: center?, a: a?, b: u?, end: end? })))
            }
            "helix" => { let (r, p, t) = (self.length(line, b, "r")?, self.opt_num(line, b, "pitch")?.unwrap_or(0.0), self.length(line, b, "turns")?); let g = self.opt_num(line, b, "grow")?.unwrap_or(0.0); Ok(Value::Path(Arc::new(bad(line, shape::helix(r, p, t, g))?))) }
            "loft" => {
                let ruled = match b.take("ruled") { Some(v) => matches!(self.settle(line, v)?, Value::Bool(true)), None => false };
                let (guides, grow) = self.guides(line, b, "loft")?;
                let middle = match b.take("middle") { None | Some(Value::None) => None, Some(Value::Path(p)) => Some(p), Some(v) => return err(line, format!("middle of loft is {}, not a path", self.what(&v)), "middle=path([0,0,0],[5,0,30])") };
                let ring = self.switch(line, b, "ring")?;
                let led = !guides.is_empty() || middle.is_some() || ring;
                if led && ruled { return err(line, "a loft with ruled=True has straight sides and follows no line", "leave ruled out"); }
                let (mut profiles, mut lines) = (vec![], vec![]);
                let mut todo: Vec<Value> = std::mem::take(&mut b.rest).into_iter().rev().collect();
                while let Some(v) = todo.pop() {
                    self.charge(line, 1)?;
                    match v { Value::Shape(p) => profiles.push(p), Value::Path(p) => lines.push(p), Value::List(l) => todo.extend(l.items.iter().rev().cloned()), v => return err(line, format!("loft takes 2D shapes, not {}", self.what(&v)), "loft(rect(20,20), circle(5).at(0,0,30))") }
                }
                if !lines.is_empty() {
                    if !profiles.is_empty() { return err(line, "loft got shapes and paths", "a surface goes through paths only: take s.outline() of a shape"); }
                    if lines.len() < 2 { return err(line, "loft needs at least 2 paths", "loft(path([0,0],[20,0]), path([0,0,30],[20,5,30]))"); }
                    if led { return self.body(line, Op::Spanned { form: Drawn::Lines(lines), guides, grow, middle, ring }); }
                    return self.body(line, Op::Stretch { lines, ruled });
                }
                if profiles.len() < 2 { return err(line, "loft needs at least 2 shapes", "loft(rect(20,20), circle(5).at(0,0,30))"); }
                if led { return self.body(line, Op::Spanned { form: Drawn::Shapes(profiles), guides, grow, middle, ring }); }
                self.body(line, Op::Loft { profiles, ruled })
            }
            "sew" => {
                let gap = match self.opt_num(line, b, "gap")? { Some(x) => self.positive(line, x, "gap")?, None => SEWN };
                let rest = std::mem::take(&mut b.rest);
                let rest = self.list(line, rest)?;
                let v = self.bodies(line, rest, "an argument of sew")?;
                if v.is_empty() { return err(line, "sew needs surfaces", "sew(a, b, c)"); }
                Ok(Value::Body(self.push(line, Op::Sew(gap), v)?))
            }
            "patch" => {
                let smooth = self.switch(line, b, "smooth")?;
                let joins = self.joins(line, b)?;
                let inner = match b.take("through") { None | Some(Value::None) => vec![], Some(v) => self.leads(line, v, "patch", "through")?.into_iter().map(|(l, _)| match l { Lead::Path(p) => Ok(p), Lead::Edges(_) => err(line, "through takes paths", "patch(rim,through=path([0,0,5],[10,0,8]))") }).collect::<Ev<_>>()? };
                let bulge = match self.opt_num(line, b, "bulge")? { Some(x) => self.positive(line, x, "bulge")?, None => 1.0 };
                let (mut lines, mut sels, mut from) = (vec![], vec![], vec![]);
                let mut todo: Vec<Value> = std::mem::take(&mut b.rest).into_iter().rev().collect();
                while let Some(v) = todo.pop() {
                    self.charge(line, 1)?;
                    match v {
                        Value::Path(p) => lines.push(p),
                        Value::List(l) => todo.extend(l.items.iter().rev().cloned()),
                        Value::Pick(p) if p.what == What::Edges => { let (t, s) = self.resolve(line, &p.sel, p.body, What::Edges, &p.text)?; from.extend([p.body, t]); sels.push(Some(s)); }
                        Value::Body(n) => { let t = self.topo(line, n)?; from.extend([n, t]); sels.push(None); }
                        v => return err(line, format!("patch takes edges, surfaces and paths, not {}", self.what(&v)), "patch(tube.edges(top))"),
                    }
                }
                if lines.is_empty() && sels.is_empty() { return err(line, "patch needs something to fill", "patch(tube.edges(top)) or patch(path) with a closed path"); }
                let n = sels.len();
                let join = |i: usize| match &joins[..] { [] => if smooth { Join::Tangent } else { Join::Touch }, [j] => *j, j => j[i] };
                if joins.len() > 1 && joins.len() != n { return err(line, format!("join has {} words for {n} groups of edges", joins.len()), "give one word for all, or one for each argument that is edges"); }
                let sels = sels.into_iter().enumerate().map(|(i, s)| (s, join(i))).collect();
                Ok(Value::Body(self.push(line, Op::Patch { sels, lines, inner, bulge }, from)?))
            }
            "blend" => {
                let joins = self.joins(line, b)?;
                let full = match b.take("strength") { None | Some(Value::None) => vec![], Some(v) => self.numbers(line, v, "a strength")? };
                let rest = std::mem::take(&mut b.rest);
                let rest = self.list(line, rest)?;
                let across = self.leads(line, rest, "blend", "an argument")?;
                let along = match b.take("along") { None | Some(Value::None) => vec![], Some(v) => self.leads(line, v, "blend", "along")? };
                let (n, m) = (across.len(), along.len());
                if n < 2 { return err(line, "blend needs at least two lines", "blend(a.edges(right),b.edges(left))"); }
                // The outer lines: the first and the last, then the same of those along.
                let place = |i: usize| if i == 0 { Some(0) } else if i == n - 1 { Some(1) } else if i == n && m > 1 { Some(2) } else if i > n && i == n + m - 1 { Some(3) } else { None };
                for (what, k) in [("join", joins.len()), ("strength", full.len())] { if !matches!(k, 0 | 1 | 2 | 4) { return err(line, format!("{what} has {k} values"), "give one for all, two for the first and the last line, or four with those along"); } }
                if let Some(x) = full.iter().find(|x| !is_length(**x)) { return err(line, format!("the strength is {x}"), "1 is round, less is weaker, more is stronger"); }
                let (mut leads, mut from) = (vec![], vec![]);
                for (i, (l, f)) in across.into_iter().chain(along).enumerate() {
                    let edge = matches!(l, Lead::Edges(_));
                    let at = place(i);
                    let join = match (&joins[..], at) { ([], Some(0 | 1)) if edge => Join::Curved, ([j], Some(_)) if edge => *j, ([_, _], Some(k)) if k < 2 => joins[k], ([_, _, _, _], Some(k)) => joins[k], _ => Join::Touch };
                    let k = match (&full[..], at) { ([k], Some(_)) => *k, ([_, _] | [_, _, _, _], Some(k)) if k < full.len() => full[k], _ => 1.0 };
                    from.extend(f);
                    leads.push((l, join, k));
                }
                let along = leads.split_off(n);
                Ok(Value::Body(self.push(line, Op::Net { across: leads, along }, from)?))
            }
            "seam" => {
                let v = b.take("edges").unwrap_or(Value::None);
                let (sel, mut from) = self.edged(line, v, "seam")?;
                let to = match b.take("to") { None | Some(Value::None) => None, Some(v) => { let (s, f) = self.edged(line, v, "seam")?; from.extend(f); Some(s) } };
                Ok(Value::Lazy(self.push(line, Op::Seam { sel, to }, from)?, Ty::LIST))
            }
            "ruled" => {
                let d = self.length(line, b, "d")?;
                let angle = self.num_or(line, b, "angle", 0.0)?;
                if angle.abs() > 180.0 { return err(line, "the angle is more than a half turn", "0 goes on like the face beside the edge, 90 stands upright on it"); }
                let led = b.sig.params.iter().zip(&b.vals).any(|(p, v)| p.name == "along" && !matches!(v, None | Some(Value::None)));
                let along = if led { Some(self.direction(line, b, "along", Vec3::Z)?) } else { None };
                let other = self.switch(line, b, "other")?;
                let (sel, from) = match b.take("edges") {
                    Some(Value::Pick(p)) if p.what == What::Edges => { let (t, s) = self.resolve(line, &p.sel, p.body, What::Edges, &p.text)?; (Some(s), vec![p.body, t]) }
                    Some(Value::Body(n)) => { let t = self.topo(line, n)?; (None, vec![n, t]) }
                    v => return err(line, format!("ruled takes edges, not {}", self.what(&v.unwrap_or(Value::None))), "ruled(b.edges(top),10,angle=90)"),
                };
                Ok(Value::Body(self.push(line, Op::Ruled { sel, d, angle: angle.to_radians(), along, other }, from)?))
            }
            "union" => { let rest = std::mem::take(&mut b.rest); self.join(line, rest, "an argument of union") }
            "load" => {
                let Some(Value::Str(n)) = b.take("name") else { return err(line, "load needs a name", "load(\"motor.step\")") };
                if table::is_name(&n) { return err(line, "load reads bodies", format!("table(\"{n}\") reads numbers")); }
                let bytes = self.input(line, &n)?;
                let layer = match b.take("layer") { Some(Value::Str(l)) => Some(l), _ => None };
                if let Some(kind) = drawing::kind(&n) {
                    self.charge(line, bytes.len() / 2)?;
                    let d = bad(line, drawing::read(kind, &bytes, layer.as_deref()).map_err(|(m, f)| (format!("{n}: {m}"), f)))?;
                    for m in d.notes { self.hint(line, format!("{n}: {m}"), "nothing to do if the part looks right".into()); }
                    return self.regions(line, Frame::WORLD, d.shapes);
                }
                if layer.is_some() { return err(line, "layer= is for .dxf and .svg files", format!("load(\"{n}\")")); }
                let mut h = Hasher::new("file");
                h.bytes(&bytes);
                self.body(line, Op::Load { digest: h.finish(), bytes })
            }
            "table" => {
                let Some(Value::Str(n)) = b.take("name") else { return err(line, "table needs a name", "table(\"holes.csv\")") };
                if !table::is_name(&n) { return err(line, format!("`{n}` is not a table"), "table reads .csv, .tsv and .txt files"); }
                let bytes = self.input(line, &n)?;
                // Before the text is taken apart, which needs more memory than it has itself.
                self.charge(line, bytes.len() / 2)?;
                let rows = table::rows(&bytes);
                if rows.is_empty() { return err(line, format!("`{n}` has no rows with numbers"), "one row for each line, such as 12.5,40"); }
                let v = rows.into_iter().map(|r| {
                    let r = r.into_iter().map(|c| match c { table::Cell::Num(x) => Value::Num(x), table::Cell::Text(s) => Value::Str(s.as_str().into()) }).collect();
                    self.list(line, r)
                }).collect::<Ev<Vec<_>>>()?;
                self.list(line, v)
            }
            "grid" => {
                let (nx, ny) = (b.take("nx").unwrap_or(Value::None), b.take("ny").unwrap_or(Value::None));
                let (nx, ny) = (self.copies(line, nx, "nx")?, self.copies(line, ny, "ny")?);
                let dx = self.num_or(line, b, "dx", 0.0)?;
                let dy = self.num_or(line, b, "dy", dx)?;
                if nx > 1 && dx == 0.0 || ny > 1 && dy == 0.0 { return err(line, "the grid spacing is 0, so points would coincide", "grid(nx,ny,dx,dy)"); }
                if nx * ny > MAX_COPIES { return err(line, format!("a grid of {} points", nx * ny), format!("use at most {MAX_COPIES}")); }
                self.charge(line, (nx * ny) as usize * 4)?;
                let mid = |n: i64, d: f64, i: i64| (i as f64 - (n - 1) as f64 / 2.0) * d;
                let v = (0..ny).flat_map(|j| (0..nx).map(move |i| (i, j))).map(|(i, j)| self.list(line, vec![Value::Num(mid(nx, dx, i)), Value::Num(mid(ny, dy, j))])).collect::<Ev<Vec<_>>>()?;
                self.list(line, v)
            }
            "ring" => {
                let n = b.take("n").unwrap_or(Value::None);
                let n = self.copies(line, n, "n")?;
                let (r, start) = (self.length(line, b, "r")?, self.num_or(line, b, "start", 0.0)?);
                let mut v = vec![];
                for i in 0..n {
                    let (s, c) = sin_cos(start + 360.0 * i as f64 / n as f64);
                    v.push(self.list(line, vec![Value::Num(r * c), Value::Num(r * s)])?);
                }
                self.list(line, v)
            }
            "near" => { let p = self.coordinates(line, b)?; Ok(Value::Sel(Arc::new(Sel::Near(p)))) }
            "facing" => { let d = self.direction(line, b, "dir", Vec3::Z)?; Ok(Value::Sel(Arc::new(Sel::Facing(d)))) }
            "along" => { let d = self.direction(line, b, "dir", Vec3::Z)?; Ok(Value::Sel(Arc::new(Sel::Along(d)))) }
            "dist" | "overlap" => {
                let (x, y) = (b.take("a").unwrap_or(Value::None), b.take("b").unwrap_or(Value::None));
                let points = |v: &Value| matches!(v, Value::List(l) if l.items.first().is_some_and(is_number));
                if name == "dist" && points(&x) && points(&y) { let (p, q) = (self.point(line, x, "a point")?, self.point(line, y, "a point")?); return numeric(p.dist(q)); }
                let (x, y) = (self.single(line, x, "the first argument")?, self.single(line, y, "the second argument")?);
                self.pair(line, name == "dist", x, y)
            }
            "print" => {
                let mut out = vec![];
                for (i, v) in std::mem::take(&mut b.rest).into_iter().enumerate() {
                    if i > 0 { out.push(crate::eval::Piece::Text(" ".into())); }
                    out.push(self.piece(line, v)?);
                }
                self.print(line, out)?;
                Ok(Value::None)
            }
            "min" | "max" | "sum" => {
                let mut flat = vec![];
                let given = if name == "sum" { vec![b.take("values").unwrap_or(Value::None)] } else { std::mem::take(&mut b.rest) };
                for v in given { match self.settle(line, v)? { Value::List(l) => { self.charge(line, l.items.len())?; flat.extend(l.items.iter().cloned()); } v => flat.push(v) } }
                if name == "sum" && flat.iter().any(|v| matches!(v, Value::Body(_) | Value::Shape(_))) { return self.join(line, flat, "an item"); }
                let n = flat.into_iter().map(|v| self.number(line, v, "an item")).collect::<Ev<Vec<f64>>>()?;
                if n.is_empty() && name != "sum" { return err(line, format!("{name} of nothing"), "give at least one number"); }
                numeric(match name { "min" => n.into_iter().fold(f64::INFINITY, f64::min), "max" => n.into_iter().fold(f64::NEG_INFINITY, f64::max), _ => n.into_iter().sum() })
            }
            "len" => {
                let v = b.take("list").unwrap_or(Value::None);
                match self.settle(line, v)? {
                    Value::List(l) => Ok(Value::Num(l.items.len() as f64)),
                    Value::Str(s) => Ok(Value::Num(s.chars().count() as f64)),
                    Value::Pick(p) => self.count(line, &p),
                    v => err(line, format!("{} has no length", self.what(&v)), "give a list"),
                }
            }
            "range" => {
                let a = self.num_or(line, b, "a", 0.0)?;
                let (a, e) = match self.opt_num(line, b, "b")? { Some(e) => (a, e), None => (0.0, a) };
                let s = self.num_or(line, b, "step", 1.0)?;
                if s == 0.0 { return err(line, "the step is 0", "give another step"); }
                // A step that nearly reaches the end, such as 0.1 ten times, does not add one more.
                let n = ((e - a) / s - 1e-9).ceil().max(0.0);
                if n > 1e9 { return err(line, "the range is too long", "use a larger step"); }
                self.charge(line, n as usize)?;
                self.list(line, (0..n as i64).map(|i| Value::Num(a + s * i as f64)).collect())
            }
            "zip" => {
                let lists = std::mem::take(&mut b.rest).into_iter().map(|v| match self.settle(line, v)? { Value::List(l) => Ok(l), _ => err(line, "zip takes lists", "zip(a, b)") }).collect::<Ev<Vec<_>>>()?;
                let n = lists.iter().map(|l| l.items.len()).min().unwrap_or(0);
                let v = (0..n).map(|i| self.list(line, lists.iter().map(|l| l.items[i].clone()).collect())).collect::<Ev<Vec<_>>>()?;
                self.list(line, v)
            }
            "enumerate" => {
                let start = self.num_or(line, b, "start", 0.0)?;
                let l = self.take_list(line, b, "list")?;
                let v = l.items.iter().enumerate().map(|(i, v)| self.list(line, vec![Value::Num(start + i as f64), v.clone()])).collect::<Ev<Vec<_>>>()?;
                self.list(line, v)
            }
            "sorted" => {
                let l = self.take_list(line, b, "list")?;
                let mut n = l.items.iter().map(|v| self.number(line, v.clone(), "an item")).collect::<Ev<Vec<f64>>>()?;
                n.sort_by(f64::total_cmp);
                self.list(line, n.into_iter().map(Value::Num).collect())
            }
            "list" => { let l = self.take_list(line, b, "values")?; Ok(Value::List(l)) }
            "str" => { let v = b.take("x").unwrap_or(Value::None); Ok(Value::Str(self.show(line, v)?.into())) }
            "int" => match b.take("x") {
                Some(Value::Str(s)) => match s.trim().parse::<f64>() { Ok(x) => numeric(x.trunc()), Err(_) => err(line, format!("\"{}\" is not a number", s.chars().take(20).collect::<String>()), "give digits") },
                v => { let x = self.number(line, v.unwrap_or(Value::None), "x")?; numeric(x.trunc()) }
            },
            "round" => { let x = self.num_or(line, b, "x", 0.0)?; let k = 10f64.powi(self.num_or(line, b, "places", 0.0)?.clamp(-15.0, 15.0) as i32); numeric((x * k).round() / k) }
            "atan2" | "hypot" => { let (x, y) = (self.num_or(line, b, "x", 0.0)?, self.num_or(line, b, "y", 0.0)?); numeric(if name == "hypot" { x.hypot(y) } else { y.atan2(x).to_degrees() }) }
            "sin" | "cos" | "tan" => {
                let (s, c) = sin_cos(self.num_or(line, b, "deg", 0.0)?);
                numeric(match name { "sin" => s, "cos" => c, _ => s / c })
            }
            "sqrt" | "asin" | "acos" | "atan" | "abs" | "floor" | "ceil" => {
                let x = self.num_or(line, b, "x", 0.0)?;
                // One rounding error outside the domain is not a mistake of the script.
                let unit = |x: f64| if x.abs() > 1.0 && x.abs() < 1.0 + 1e-9 { x.signum() } else { x };
                let r = match name { "sqrt" => x.sqrt(), "asin" => unit(x).asin().to_degrees(), "acos" => unit(x).acos().to_degrees(), "atan" => x.atan().to_degrees(), "abs" => x.abs(), "floor" => x.floor(), _ => x.ceil() };
                if r.is_nan() { return err(line, format!("{name}({}) does not exist", num(x)), if name == "sqrt" { "the argument must not be negative" } else { "the argument must be -1 to 1" }); }
                numeric(r)
            }
            _ => err(line, format!("internal error: `{name}` is not implemented"), "report this script as a bug"),
        }
    }

    fn take_list(&mut self, line: u32, b: &mut Bound, name: &str) -> Ev<Arc<List>> {
        let v = b.take(name).unwrap_or(Value::None);
        match self.settle(line, v)? { Value::List(l) => Ok(l), v => err(line, format!("{} is not a list", self.what(&v)), "give a list") }
    }

    /// The volume that two bodies share. A body of it would be an error if there is none.
    pub fn shared(&mut self, line: u32, a: Value, b: Value) -> Ev<Value> {
        let (a, b) = (self.single(line, a, "the left side")?, self.single(line, b, "the right side")?);
        self.pair(line, false, a, b)
    }

    fn pair(&mut self, line: u32, dist: bool, a: NodeId, b: NodeId) -> Ev<Value> {
        Ok(Value::Lazy(self.push(line, if dist { Op::Distance } else { Op::Overlap }, vec![a, b])?, Ty::NUM))
    }

    fn count(&mut self, line: u32, p: &Pick) -> Ev<Value> {
        let (topo, sel) = self.resolve(line, &p.sel, p.body, p.what, &p.text)?;
        Ok(Value::Lazy(self.push_text(line, Op::Count(p.what, sel), vec![topo], p.text.clone())?, Ty::NUM))
    }

    // Methods

    fn moved(&mut self, line: u32, v: &Value, t: &Transform) -> Ev<Value> {
        let gone = || Halt::Diag(Diag::new(line, "the move makes the shape degenerate").fix("use smaller numbers"));
        Ok(match v {
            _ if *t == Transform::IDENTITY => v.clone(),
            Value::Body(b) => Value::Body(self.push(line, Op::Move(*t), vec![*b])?),
            Value::Shape(p) => { self.charge(line, p.outer.len() + p.holes.len())?; Value::Shape(Arc::new(shape::transform_profile(p, t).ok_or_else(gone)?)) }
            Value::Path(p) => { self.charge(line, p.segs.len())?; Value::Path(Arc::new(shape::transform_path(p, t).ok_or_else(gone)?)) }
            v if lazy_list(v) => { let v = self.settle(line, v.clone())?; self.moved(line, &v, t)? }
            Value::List(l) if is_point(l) => {
                let p = t.point(self.point(line, v.clone(), "a point")?);
                let n = if l.items.len() == 2 && p.z.abs() < 1e-12 { vec![p.x, p.y] } else { vec![p.x, p.y, p.z] };
                self.list(line, n.into_iter().map(Value::Num).collect())?
            }
            Value::List(l) => { let v = l.items.iter().map(|v| self.moved(line, v, t)).collect::<Ev<Vec<_>>>()?; self.list(line, v)? }
            Value::Poison => return Err(Halt::Poison),
            v => return err(line, format!("{} cannot be moved", self.what(v)), "move bodies, 2D shapes, paths and points"),
        })
    }

    /// Larger by another factor along each of X, Y and Z.
    fn pressed(&mut self, line: u32, v: &Value, at: Vec3, k: Vec3) -> Ev<Value> {
        Ok(match v {
            Value::Body(b) => Value::Body(self.push(line, Op::Scale { at, k }, vec![*b])?),
            v if lazy_list(v) => { let v = self.settle(line, v.clone())?; self.pressed(line, &v, at, k)? }
            Value::List(l) if is_point(l) => { let p = self.point(line, v.clone(), "a point")? - at; let p = at + Vec3::new(p.x * k.x, p.y * k.y, p.z * k.z); let n = if l.items.len() == 2 && p.z.abs() < 1e-12 { vec![p.x, p.y] } else { vec![p.x, p.y, p.z] }; self.list(line, n.into_iter().map(Value::Num).collect())? }
            Value::List(l) => { let v = l.items.iter().map(|v| self.pressed(line, v, at, k)).collect::<Ev<Vec<_>>>()?; self.list(line, v)? }
            Value::Poison => return Err(Halt::Poison),
            v => return err(line, format!("{} takes only one factor", self.what(v)), "extrude it first, then scale the body, or write .scale(2)"),
        })
    }

    pub(crate) fn turn(&mut self, line: u32, at: Vec3, axis: Vec3, deg: f64) -> Ev<Transform> {
        rotation(at, axis, deg).map_or_else(|| err(line, "the rotation axis has no direction", "use X, Y, Z or [x,y,z]"), Ok)
    }

    /// Splits a receiver that is a selection into its body and selectors.
    pub fn apply(&mut self, line: u32, name: &str, recv: Value, mut bound: Bound, text: Arc<str>) -> Ev<Value> {
        let b = &mut bound;
        self.settle_lists(line, b)?;
        let (recv, picked) = match recv {
            Value::Pick(p) if name == "count" => return self.count(line, &p),
            Value::Pick(p) if name == "surface" => {
                if p.what != What::Faces { return err(line, ".surface works on faces, not edges", "write b.faces(...).surface()"); }
                let (topo, sel) = self.resolve(line, &p.sel, p.body, p.what, &p.text)?;
                return Ok(Value::Body(self.push_text(line, Op::Take(sel), vec![p.body, topo], p.text.clone())?));
            }
            Value::Pick(p) => (Value::Body(p.body), Some(p)),
            Value::Sketch(s) => return self.sketch_word(line, name, s, b),
            Value::Form(f) => return self.form_word(line, name, &f, b),
            Value::Bits(c) => return self.bits_word(line, name, &c),
            Value::Mark(s, m) => return self.mark_word(line, name, s, m),
            v => (v, None),
        };
        if let Some(p) = &picked {
            let want = if matches!(name, "fillet" | "chamfer") { What::Edges } else { What::Faces };
            if p.what != want { return err(line, format!(".{name} works on {}, not {}", want.word(2), p.what.word(2)), format!("write b.{}(...).{name}(...)", want.word(2))); }
            if name == "hole" {
                let Some(on) = b.sig.params.iter().position(|p| p.name == "on") else { return Err(Halt::Poison) };
                if b.vals[on].is_some() { return err(line, "the face is given twice", "leave out on="); }
                b.vals[on] = Some(Value::Pick(p.clone()));
            } else {
                b.rest.push(Value::Pick(p.clone()));
            }
        }
        let text = picked.as_ref().map_or(text, |p| p.text.clone());
        match name {
            "at" => {
                // A list of points makes one copy for each.
                if let Some(v) = b.vals[0].take() { b.vals[0] = Some(self.settle_items(line, v)?); }
                if let Some(Value::List(l)) = &b.vals[0] && !l.items.is_empty() && l.items.iter().all(|v| matches!(v, Value::List(_))) {
                    let l = l.clone();
                    if b.take("y").is_some() { return err(line, MIXED.0, MIXED.1); }
                    let z = self.num_or(line, b, "z", 0.0)?;
                    let mut out = vec![];
                    for p in &l.items { let p = self.point(line, p.clone(), "a point")? + Vec3::Z * z; out.push(self.moved(line, &recv, &Transform::translation(p))?); }
                    return self.list(line, out);
                }
                if matches!(&b.vals[0], Some(Value::List(l)) if l.items.is_empty()) { return self.list(line, vec![]); }
                let p = self.coordinates(line, b)?;
                self.moved(line, &recv, &Transform::translation(p))
            }
            "rotate" => {
                let axis = self.direction(line, b, "axis", Vec3::Z)?;
                let at = self.opt_point(line, b, "at", Vec3::ZERO)?;
                let deg = self.num_or(line, b, "deg", 0.0)?;
                let t = self.turn(line, at, axis, deg)?;
                self.moved(line, &recv, &t)
            }
            "mirror" => {
                let n = self.direction(line, b, "normal", Vec3::X)?;
                let at = self.opt_point(line, b, "at", Vec3::ZERO)?;
                let Some(t) = Transform::mirror(at, n) else { return err(line, "the mirror plane has no direction", "use X, Y, Z or [x,y,z]") };
                self.moved(line, &recv, &t)
            }
            "scale" => {
                let at = self.opt_point(line, b, "at", Vec3::ZERO)?;
                let many = b.sig.params.iter().position(|p| p.name == "k").is_some_and(|i| matches!(b.vals[i], Some(Value::List(_))));
                if many && let Some(v) = b.take("k") {
                    let k = self.point(line, v, "a factor for each of X, Y and Z")?;
                    if !(k.x > 0.0 && k.y > 0.0 && k.z > 0.0) { return err(line, "each factor has to be more than 0", "write one for each of X, Y and Z, such as b.scale([1,1,2]), and use b.mirror(X) to mirror"); }
                    if (k.x, k.x) != (k.y, k.z) { return self.pressed(line, &recv, at, k); }
                    let Some(t) = Transform::scaling(at, k.x) else { return err(line, "the scale must be positive", "use b.mirror(X) to mirror") };
                    return self.moved(line, &recv, &t);
                }
                let k = self.length(line, b, "k")?;
                let Some(t) = Transform::scaling(at, k) else { return err(line, "the scale must be positive", "use b.mirror(X) to mirror") };
                self.moved(line, &recv, &t)
            }
            "around" => {
                let v = b.take("n").unwrap_or(Value::None);
                let n = self.copies(line, v, "n")?;
                let axis = self.direction(line, b, "axis", Vec3::Z)?;
                let at = self.opt_point(line, b, "at", Vec3::ZERO)?;
                let deg = self.num_or(line, b, "deg", 360.0)?;
                // A full circle has no copy at its end; an arc does.
                let step = if deg.abs() == 360.0 { deg / n as f64 } else { deg / (n - 1).max(1) as f64 };
                let mut out = vec![];
                for i in 0..n { let t = self.turn(line, at, axis, step * i as f64)?; out.push(self.moved(line, &recv, &t)?); }
                self.list(line, out)
            }
            "on" => self.on(line, recv, b, text),
            "extrude" | "revolve" | "sweep" => match recv {
                Value::Shape(p) => self.solid(line, name, &p, b),
                // `path.sweep(shape)` can only mean the same as `shape.sweep(path)`.
                Value::Path(p) if name == "sweep" && matches!(b.vals[0], Some(Value::Shape(_))) => {
                    let Some(Value::Shape(s)) = b.vals[0].replace(Value::Path(p)) else { return Err(Halt::Poison) };
                    self.solid(line, name, &s, b)
                }
                Value::Path(p) => self.surface(line, name, &p, b),
                Value::List(l) if !l.items.is_empty() => {
                    let v = l.items.iter().map(|v| self.apply(line, name, v.clone(), b.clone(), text.clone())).collect::<Ev<Vec<_>>>()?;
                    self.list(line, v)
                }
                _ => err(line, format!(".{name} needs a 2D shape"), "start from rect, circle, poly"),
            },
            "surface" if let Value::Shape(p) = &recv => self.body(line, Op::Flat(p.clone())),
            "outline" if let Value::Shape(p) = &recv => {
                let mut v: Vec<Value> = shape::outlines(p).into_iter().map(|p| Value::Path(Arc::new(p))).collect();
                if v.len() == 1 { Ok(v.remove(0)) } else { self.list(line, v) }
            }
            "area" | "box" | "size" if let Value::Shape(p) = &recv => {
                let e = flat::extent(p);
                if !e.exact { return err(line, format!("the {name} of a shape with a spline is not known exactly"), "extrude it first and ask the body"); }
                Ok(match name { "area" => Value::Num(e.area), "size" => Value::vec3(e.max - e.min), _ => self.list(line, vec![Value::vec3(e.min), Value::vec3(e.max)])? })
            }
            "cut" | "union" | "intersect" if matches!(recv, Value::Shape(_)) => {
                let v = match b.take("b") { Some(v) => v, None => { let r = std::mem::take(&mut b.rest); self.list(line, r)? } };
                self.combine_flat(line, match name { "cut" => BinOp::Sub, "union" => BinOp::Add, _ => BinOp::And }, recv, v)
            }
            "fillet" | "chamfer" | "offset" if matches!(&recv, Value::Shape(_) | Value::List(_)) => self.on_shapes(line, name, recv, b, &text),
            "append" => {
                let Value::List(l) = recv else { return err(line, ".append needs a list", "start with list = []") };
                let mut v = l.items.clone();
                v.extend(b.take("x"));
                self.list(line, v)
            }
            _ => { let n = self.single(line, recv, "the body")?; self.on_body(line, name, n, b, text) }
        }
    }

    fn on(&mut self, line: u32, recv: Value, b: &mut Bound, text: Arc<str>) -> Ev<Value> {
        let place = b.take("place").unwrap_or(Value::None);
        let (by, gap) = (b.take("by"), self.num_or(line, b, "gap", 0.0)?);
        if !(gap.abs() < tol::MAX_COORD) { return err(line, "the gap is over the limit of 1e6 mm", "use mm"); }
        let (body, extra) = match place {
            Value::Plane(f) => {
                if !b.rest.is_empty() || !b.filters.is_empty() { return err(line, "a plane takes no selectors", "write .on(XZ) or .on(body, top)"); }
                if by.is_some() { return err(line, "by= needs a body to lie against", "write .on(body, top, by=bottom)"); }
                return self.moved(line, &recv, &Transform::from_frame(&f.with_origin(f.origin() + f.z() * gap)));
            }
            Value::Pick(p) => { if p.what != What::Faces { return err(line, "something can be placed only on a face", "write .on(b, top)"); } (p.body, Some(Value::Pick(p))) }
            v => (self.single(line, v, "the first argument of on")?, None),
        };
        b.rest.extend(extra);
        let (sel, text) = self.selection(line, b)?.map_or_else(|| (Sel::Side(2, true), "top".into()), |s| (upward(s), text));
        let (topo, sel) = self.resolve(line, &sel, body, What::Faces, &text)?;
        let by = by.map(|v| self.selector(line, v)).transpose()?;
        self.place(line, &recv, topo, &Seat { sel, by, gap, text })
    }

    fn place(&mut self, line: u32, v: &Value, topo: NodeId, seat: &Seat) -> Ev<Value> {
        match v {
            Value::Body(n) => {
                let mut inputs = vec![*n, topo];
                let by = match &seat.by { None => None, Some(s) => { let (own, s) = self.resolve(line, s, *n, What::Faces, "by=")?; inputs.push(own); Some(s) } };
                Ok(Value::Body(self.push_text(line, Op::Place { on: seat.sel.clone(), by, gap: seat.gap }, inputs, seat.text.clone())?))
            }
            Value::List(l) => { let v = l.items.iter().map(|v| self.place(line, v, topo, seat)).collect::<Ev<Vec<_>>>()?; self.list(line, v) }
            v => {
                if seat.by.is_some() { return err(line, "by= is for bodies", "extrude the shape first"); }
                // A 2D shape is plain data, so the face is needed now.
                let Val::Topo(t) = self.force(line, topo)? else { return Err(Halt::Poison) };
                let at = seats(&t, &seat.sel).map_err(|f| match f {
                    Fail::Op { msg, fix, .. } => { let d = Diag::new(line, format!("on: {}", msg.replace("{sel}", &format!("`{}`", seat.text)))); Halt::Diag(Diag { fix, ..d }) }
                    Fail::Input | Fail::Cancelled => Halt::Poison,
                })?;
                let [(p, n)] = at[..] else { return err(line, format!("a 2D shape goes to one place, and `{}` matches {} holes", seat.text, at.len()), "extrude it first; a body goes to all of them") };
                let Some(f) = shape::face_frame(p + n * seat.gap, n) else { return Err(Halt::Poison) };
                self.moved(line, v, &Transform::from_frame(&f))
            }
        }
    }

    /// A line that is pulled, turned or carried along.
    fn surface(&mut self, line: u32, name: &str, p: &Arc<crate::kernel::Path>, b: &mut Bound) -> Ev<Value> {
        let level = shape::is_flat(p);
        match name {
            "extrude" => {
                let center = self.centred(line, b)?;
                if b.take("twist").is_some() || b.take("at").is_some() { return err(line, "a path is extruded without a twist", "use loft(p, p.rotate(Z,30).at(0,0,20)) for a twisted surface"); }
                let v = b.take("h").unwrap_or(Value::None);
                let dir = match self.settle(line, v)? { v @ Value::List(_) => self.point(line, v, "the direction")?, v => Vec3::Z * self.number(line, v, "h")? };
                if !(dir.norm() > tol::LINEAR) { return err(line, "the extrusion has no height", "give a height, or a direction such as [0,30,0]"); }
                if !is_length(dir.norm()) { return err(line, "the extrusion is over the limit of 1e6 mm", "use mm"); }
                let p = if center { Arc::new(shape::transform_path(p, &Transform::translation(-dir * 0.5)).ok_or(Halt::Poison)?) } else { p.clone() };
                self.body(line, Op::Pull { line: p, dir })
            }
            "revolve" => {
                let deg = self.num_or(line, b, "deg", 360.0)?;
                if !(deg.abs() > 1e-9 && deg.abs() <= 360.0) { return err(line, format!("cannot revolve by {} degrees", num(deg)), "use up to 360"); }
                let axis = self.direction(line, b, "axis", Vec3::Z)?;
                let at = self.opt_point(line, b, "at", Vec3::ZERO)?;
                let Some(dir) = axis.normalized() else { return err(line, "the axis has no direction", "use X, Y or Z") };
                // As with shapes: drawn flat it is a half section, x the radius and y the height.
                let p = if level && dir.cross(Vec3::Z).norm() < 1e-12 { Arc::new(rotation(Vec3::ZERO, Vec3::X, 90.0).and_then(|t| shape::transform_path(p, &t)).ok_or(Halt::Poison)?) } else { p.clone() };
                self.body(line, Op::Spin { line: p, origin: at, axis: if deg < 0.0 { -dir } else { dir }, angle: deg.abs().to_radians().min(TAU) })
            }
            _ => {
                let way = match b.take("path") {
                    Some(Value::Path(p)) => p,
                    Some(v) => { let e = self.elems(line, vec![v], "a point")?; Arc::new(bad(line, shape::path(&e, 0.0))?) }
                    None => return err(line, "sweep needs a path to go along", "line.sweep(path([0,0,0],[0,0,50]))"),
                };
                // Drawn flat, the line is put at the start of the way, square to it, unless it begins there already.
                let (at, dir) = shape::path_start(&way);
                let from = shape::path_start(p).0;
                let p = if level && from.dist(at) > 1e-6 || level && dir.z.abs() < 1e-9 {
                    let back = if from.dist(at) < 1e-6 { -at } else { Vec3::ZERO };
                    Arc::new(shape::face_frame(at, dir).and_then(|f| shape::transform_path(p, &Transform::translation(back).then(&Transform::from_frame(&f)))).ok_or(Halt::Poison)?)
                } else { p.clone() };
                match self.led(line, b)? {
                    Some((guides, grow, twist, scale)) => self.body(line, Op::Led { form: Drawn::Lines(vec![p]), way, guides, grow, twist, scale }),
                    None => self.body(line, Op::Carry { line: p, way }),
                }
            }
        }
    }

    fn solid(&mut self, line: u32, name: &str, p: &Arc<Profile>, b: &mut Bound) -> Ev<Value> {
        let level = p.frame.z().cross(Vec3::Z).norm() < 1e-12 && p.frame.origin().z.abs() < tol::LINEAR;
        match name {
            "extrude" => {
                let center = self.centred(line, b)?;
                let v = b.take("h").unwrap_or(Value::None);
                let dir = match self.settle(line, v)? {
                    v @ Value::List(_) => self.point(line, v, "the direction")?,
                    v => p.frame.z() * self.number(line, v, "h")?,
                };
                if dir.dot(p.frame.z()).abs() < tol::LINEAR { return err(line, "the extrusion has no height", "give a height, or a direction that leaves the shape's plane"); }
                if !is_length(dir.norm()) { return err(line, "the extrusion is over the limit of 1e6 mm", "use mm"); }
                let profile = if center { Arc::new(Profile { frame: p.frame.with_origin(p.frame.origin() - dir * 0.5), ..(**p).clone() }) } else { p.clone() };
                let twist = self.num_or(line, b, "twist", 0.0)?;
                if twist == 0.0 { return self.body(line, Op::Extrude { profile, dir }); }
                if !(twist.abs() <= MAX_TWIST) { return err(line, format!("a twist of {} degrees is too much", num(twist)), format!("use at most {MAX_TWIST}")); }
                if dir.cross(p.frame.z()).norm() > 1e-9 * dir.norm() { return err(line, "a twisted extrusion goes straight up from the shape", "give the height as one number"); }
                // The shape at every few degrees, and a smooth skin through all of them.
                let n = (twist.abs() / 10.0).ceil().max(6.0) as usize;
                self.charge(line, n)?;
                let f = &profile.frame;
                let axis = match b.take("at") { Some(v) => { let p = self.point(line, v, "at=")? - f.origin(); Vec2::new(p.dot(f.x()), p.dot(f.y())) } None => shape::middle(&profile.outer) };
                let (outer, holes) = (shape::quartered(&profile.outer), profile.holes.iter().map(|h| shape::quartered(h)).collect::<Vec<_>>());
                let profiles = (0..=n).map(|i| {
                    let k = i as f64 / n as f64;
                    let (s, c) = (twist * k).to_radians().sin_cos();
                    let (x, y) = (f.x() * c + f.y() * s, f.y() * c - f.x() * s);
                    let frame = Frame::new(f.origin() + (f.x() - x) * axis.x + (f.y() - y) * axis.y + dir * k, f.z(), x)?;
                    Some(Arc::new(Profile { frame, outer: outer.clone(), holes: holes.clone() }))
                }).collect::<Option<Vec<_>>>().ok_or(Halt::Poison)?;
                self.body(line, Op::Loft { profiles, ruled: false })
            }
            "revolve" => {
                let deg = self.num_or(line, b, "deg", 360.0)?;
                if !(deg.abs() > 1e-9 && deg.abs() <= 360.0) { return err(line, format!("cannot revolve by {} degrees", num(deg)), "use up to 360"); }
                let axis = b.take("axis");
                let at = self.opt_point(line, b, "at", Vec3::ZERO)?;
                let mut dir = match axis { Some(v) => self.point(line, v, "axis")?, None => Vec3::Z };
                let Some(unit) = dir.normalized() else { return err(line, "the axis has no direction", "use X, Y or Z") };
                dir = unit;
                // A sketch in the xy plane cannot turn about Z. It is meant as a half section,
                // x the radius and y the height, so it is stood up first.
                let upright = level && dir.cross(Vec3::Z).norm() < 1e-12;
                let profile = if upright {
                    let Some(q) = rotation(Vec3::ZERO, Vec3::X, 90.0).and_then(|t| shape::transform_profile(p, &t)) else { return Err(Halt::Poison) };
                    Arc::new(q)
                } else { p.clone() };
                let f = &profile.frame;
                if f.z().dot(dir).abs() > 1e-9 || (at - f.origin()).dot(f.z()).abs() > tol::LINEAR { return err(line, "the axis is not in the plane of the shape", "draw the shape as x=radius, y=height and use .revolve()"); }
                if deg < 0.0 { dir = -dir; }
                self.body(line, Op::Revolve { profile, origin: at, axis: dir, angle: deg.abs().to_radians().min(TAU) })
            }
            _ => {
                let path = match b.take("path") {
                    Some(Value::Path(p)) => p,
                    Some(Value::Shape(_)) => return err(line, "sweep got two shapes and no path", "shape.sweep(path([0,0,0],[0,0,50]))"),
                    Some(v) => { let e = self.elems(line, vec![v], "a point")?; Arc::new(bad(line, shape::path(&e, 0.0))?) }
                    None => return err(line, "sweep needs a path", "shape.sweep(path([0,0,0],[0,0,50]))"),
                };
                // Drawn flat, the shape is put at the start of the path, square to it. One that lies
                // there already is only made square.
                let profile = if level {
                    let (at, dir) = shape::path_start(&path);
                    let e = flat::extent(p);
                    let covers = |q: Vec3| [(q.x, e.min.x, e.max.x), (q.y, e.min.y, e.max.y), (q.z, e.min.z, e.max.z)].iter().all(|(q, lo, hi)| *q > lo - 1e-6 && *q < hi + 1e-6);
                    let there = covers(at) && !covers(Vec3::ZERO);
                    let moved = shape::face_frame(at, dir).and_then(|f| shape::transform_profile(p, &Transform::translation(if there { -at } else { Vec3::ZERO }).then(&Transform::from_frame(&f))));
                    let Some(q) = moved else { return err(line, "the start of the path has no direction", "check its first two points") };
                    Arc::new(q)
                } else { p.clone() };
                match self.led(line, b)? {
                    Some((guides, grow, twist, scale)) => self.body(line, Op::Led { form: Drawn::Shapes(vec![profile]), way: path, guides, grow, twist, scale }),
                    None => self.body(line, Op::Sweep { profile, path }),
                }
            }
        }
    }

    fn hole_points(&mut self, line: u32, v: Value) -> Ev<Vec<HolePoint>> {
        let v = self.settle(line, v)?;
        let Value::List(l) = self.settle_items(line, v)? else { return err(line, "at= must be a point or a list of points", "at=[x,y] or at=[[x,y],[x,y]]") };
        let one = l.items.first().is_some_and(is_number);
        let all = if one { vec![Value::List(l)] } else { l.items.clone() };
        if all.is_empty() { return err(line, "at= is an empty list", "give at least one point"); }
        self.charge(line, all.len())?;
        all.into_iter().map(|p| match self.numbers(line, p, "a point")?[..] {
            [x, y] => Ok(HolePoint::Flat(Vec2::new(x, y))),
            [x, y, z] => Ok(HolePoint::Space(Vec3::new(x, y, z))),
            _ => err(line, "a point needs 2 or 3 coordinates", "at=[x,y]"),
        }).collect()
    }

    fn on_faces(&mut self, line: u32, v: Value, body: NodeId, text: &str) -> Ev<Sel<Ids>> {
        let s = self.selector(line, v)?;
        Ok(self.resolve(line, &s, body, What::Faces, text)?.1)
    }

    /// A draft to both sides of a line.
    #[allow(clippy::too_many_arguments)]
    fn parting(&mut self, line: u32, n: NodeId, b: &mut Bound, part: Value, deg: f64, pull: Vec3, text: Arc<str>) -> Ev<Value> {
        let below = self.num_or(line, b, "below", deg)?;
        if below.abs() >= 89.0 { return err(line, format!("a draft angle of {}", num(below)), "use a small angle, such as 3"); }
        let level = match b.take("at") { None | Some(Value::None) => None, Some(v) => Some(self.point(line, v, "at")?) };
        let ledges = match b.take("ledges") { None | Some(Value::None) => None, Some(v) => Some(matches!(self.settle(line, v)?, Value::Bool(true))) };
        let sel = match self.selection(line, b)? { Some(s) => Some(self.resolve(line, &s, n, What::Faces, &text)?.1), None => None };
        let topo = self.topo(line, n)?;
        let (plane, by, more) = match part {
            Value::Shape(p) => (Some(p.frame), None, vec![]),
            Value::Pick(p) if p.what == What::Faces => { let (t, s) = self.resolve(line, &p.sel, p.body, What::Faces, &p.text)?; (None, Some(s), vec![p.body, t]) }
            Value::Body(m) => { let (t, s) = self.resolve(line, &Sel::Word(Word::All), m, What::Faces, &text)?; (None, Some(s), vec![m, t]) }
            v => {
                let pos = self.number(line, v, "part")?;
                let Some(f) = pull.normalized().and_then(|z| shape::face_frame(z * pos, z)) else { return err(line, "pull has no direction", "use X, Y, Z or [x,y,z]") };
                (Some(f), None, vec![])
            }
        };
        Ok(Value::Body(self.push_text(line, Op::Part { sel, plane, by, pull, above: deg.to_radians(), below: below.to_radians(), level, ledges }, [vec![n, topo], more].concat(), text)?))
    }

    fn on_body(&mut self, line: u32, name: &str, n: NodeId, b: &mut Bound, text: Arc<str>) -> Ev<Value> {
        let get = |s: &mut Self, op: Op, f: Field, ty: Ty| -> Ev<Value> { let m = s.push(line, op, vec![n])?; Ok(Value::Lazy(s.push(line, Op::Get(f), vec![m])?, ty)) };
        match name {
            "volume" => get(self, Op::Mass, Field::Volume, Ty::NUM),
            "area" => get(self, Op::Mass, Field::Area, Ty::NUM),
            "center" => get(self, Op::Mass, Field::Center, Ty::LIST),
            "inertia" => Ok(Value::Lazy(self.push(line, Op::Inertia, vec![n])?, Ty::LIST)),
            "size" => get(self, Op::Bounds, Field::Size, Ty::LIST),
            "valid" => get(self, Op::Check, Field::Valid, Ty::BOOL),
            "box" => Ok(Value::Lazy(self.push(line, Op::Bounds, vec![n])?, Ty::LIST)),
            "solids" => Ok(Value::Lazy(self.push(line, Op::Solids, vec![n])?, Ty::NUM)),
            "info" => Ok(Value::Lazy(self.info(line, n)?, Ty::STR)),
            "inside" => { let p = self.coordinates(line, b)?; Ok(Value::Lazy(self.push(line, Op::Inside(p), vec![n])?, Ty::BOOL)) }
            "dist" | "overlap" => { let v = b.take("b").unwrap_or(Value::None); let m = self.single(line, v, "the argument")?; self.pair(line, name == "dist", n, m) }
            "cut" | "union" | "intersect" => {
                let v = match b.take("b") { Some(v) => v, None => { let r = std::mem::take(&mut b.rest); self.list(line, r)? } };
                self.combine(line, match name { "cut" => BinOp::Sub, "union" => BinOp::Add, _ => BinOp::And }, Value::Body(n), v)
            }
            "edges" | "faces" => {
                let what = if name == "edges" { What::Edges } else { What::Faces };
                let sel = self.selection(line, b)?.unwrap_or(Sel::Word(Word::All));
                if let Some((m, f)) = sel.misuse(what) { return err(line, m, f); }
                Ok(Value::Pick(Arc::new(Pick { body: n, what, sel: Arc::new(sel), text })))
            }
            "mesh" => {
                let off = self.opt_num(line, b, "off")?;
                if off.is_some_and(|d| !(d > 0.0) || !is_length(d)) { return err(line, "off is how far the triangles may lie from the body", "give it in mm, such as b.mesh(off=0.05)"); }
                Ok(Value::Body(self.push(line, Op::Mesh(MeshOp::Make { off }), vec![n])?))
            }
            "repair" => {
                let holes = self.opt_num(line, b, "holes")?;
                if holes.is_some_and(|d| !(d >= 0.0)) { return err(line, "holes is how wide a hole may be to be closed", "give it in mm; 0 leaves all holes open"); }
                let loose = !matches!(b.take("loose"), Some(Value::Bool(true)));
                Ok(Value::Body(self.push(line, Op::Mesh(MeshOp::Repair { holes, loose }), vec![n])?))
            }
            "reduce" => {
                let (count, off) = (self.opt_num(line, b, "n")?, self.opt_num(line, b, "off")?);
                if count.is_some() == off.is_some() { return err(line, "reduce needs one of the two: how many triangles, or how far off they may be", "b.reduce(5000) or b.reduce(off=0.1)"); }
                if count.is_some_and(|n| !(4.0..=4e9).contains(&n)) { return err(line, "a mesh needs at least 4 triangles", "b.reduce(5000)"); }
                if off.is_some_and(|d| !(d > 0.0) || !is_length(d)) { return err(line, "off is how far the new triangles may be from the old ones", "give it in mm, such as b.reduce(off=0.1)"); }
                Ok(Value::Body(self.push(line, Op::Mesh(MeshOp::Reduce { count: count.map(|n| n.round() as usize), off }), vec![n])?))
            }
            "smooth" => {
                let (much, keep, most) = (self.num_or(line, b, "much", 0.3)?, self.num_or(line, b, "keep", 40.0)?, self.opt_num(line, b, "most")?);
                if !(0.0..=1.0).contains(&much) { return err(line, "much goes from 0 to 1", "b.smooth(0.3)"); }
                if !(0.0..=180.0).contains(&keep) { return err(line, "keep is the angle from which an edge stays sharp", "give it in degrees, such as keep=40"); }
                if most.is_some_and(|d| !(d >= 0.0)) { return err(line, "most is how far a place may move", "give it in mm, such as most=0.1"); }
                Ok(Value::Body(self.push(line, Op::Mesh(MeshOp::Calm { much, keep: keep.to_radians(), most }), vec![n])?))
            }
            "thicken" => {
                let (t, both) = (self.num_or(line, b, "t", 0.0)?, self.centred(line, b)?);
                if !is_length(t.abs()) { return err(line, "the thickness is zero or too large", "give it in mm; a negative one goes to the other side"); }
                let (front, back) = if both { (t.abs() / 2.0, t.abs() / 2.0) } else { (t.max(0.0), (-t).max(0.0)) };
                Ok(Value::Body(self.push(line, Op::Thicken(front, back), vec![n])?))
            }
            "offset" => {
                let d = self.num_or(line, b, "d", 0.0)?;
                if !is_length(d.abs()) { return err(line, "the offset is zero or too large", "give a distance in mm; negative shrinks"); }
                let Some(s) = self.selection(line, b)? else { return Ok(Value::Body(self.push(line, Op::Offset(d), vec![n])?)) };
                let (topo, sel) = self.resolve(line, &s, n, What::Faces, &text)?;
                Ok(Value::Body(self.push_text(line, Op::Push { sel, d }, vec![n, topo], text)?))
            }
            "match" => {
                let how = "such as a.match(b.edges(left),near(20,0,5))";
                let v = b.take("to").unwrap_or(Value::None);
                let Some((to, from)) = self.leads(line, v, "match", "the first argument")?.into_iter().next() else { return err(line, "match needs the edge it goes to", how) };
                let join = match self.joins(line, b)?[..] { [] => if matches!(to, Lead::Path(_)) { Join::Touch } else { Join::Curved }, [j] => j, _ => return err(line, "match has one join", "join=\"tangent\"") };
                let reach = self.num_or(line, b, "reach", 1.0)?;
                if !(0.01..=1.0).contains(&reach) { return err(line, format!("the reach is {}", num(reach)), "1 changes the whole surface, 0.3 only the third beside the edge"); }
                let full = match self.opt_num(line, b, "strength")? { Some(x) => self.positive(line, x, "strength")?, None => 1.0 };
                let Some(s) = self.selection(line, b)? else { return err(line, "match needs the edges that move", how) };
                let (topo, sel) = self.resolve(line, &s, n, What::Edges, &text)?;
                Ok(Value::Body(self.push_text(line, Op::Fit { sel, to, join, full, reach }, [vec![n, topo], from].concat(), text)?))
            }
            "untrim" => {
                let sel = match self.selection(line, b)? { Some(s) => Some(self.resolve(line, &s, n, What::Edges, &text)?.1), None => None };
                let topo = self.topo(line, n)?;
                Ok(Value::Body(self.push_text(line, Op::Untrim(sel), vec![n, topo], text)?))
            }
            "extend" => {
                let d = self.num_or(line, b, "d", 0.0)?;
                if !is_length(d.abs()) { return err(line, "the length is zero or too large", "give it in mm; a negative one takes as much away"); }
                let sel = match self.selection(line, b)? { Some(s) => Some(self.resolve(line, &s, n, What::Edges, &text)?.1), None => None };
                let topo = self.topo(line, n)?;
                Ok(Value::Body(self.push_text(line, Op::Extend { sel, d }, vec![n, topo], text)?))
            }
            "split" if matches!(b.vals.first(), Some(Some(Value::Body(_) | Value::Pick(_) | Value::Shape(_)))) => {
                let by = match b.take("normal").unwrap_or(Value::None) {
                    // a shape stands for its plane
                    Value::Shape(p) => return { let v = [false, true].into_iter().map(|above| Ok(Value::Body(self.push(line, Op::Half { plane: p.frame, above }, vec![n])?))).collect::<Ev<Vec<_>>>()?; self.list(line, v) },
                    Value::Pick(p) if p.what == What::Faces => { let (t, s) = self.resolve(line, &p.sel, p.body, What::Faces, &p.text)?; (p.body, t, s) }
                    Value::Body(m) => { let (t, s) = self.resolve(line, &Sel::Word(Word::All), m, What::Faces, &text)?; (m, t, s) }
                    _ => return err(line, "a body is split by a surface or by faces, not by edges", "such as b.split(c.faces(top))"),
                };
                let v = [false, true].into_iter().map(|above| Ok(Value::Body(self.push(line, Op::Side { by: by.2.clone(), above }, vec![n, by.0, by.1])?))).collect::<Ev<Vec<_>>>()?;
                self.list(line, v)
            }
            "section" | "split" => {
                let (z, pos) = (self.direction(line, b, "normal", Vec3::Z)?, self.num_or(line, b, "pos", 0.0)?);
                let Some(f) = z.normalized().and_then(|z| shape::face_frame(z * pos, z)) else { return err(line, "the plane has no direction", format!("b.{name}(Z,5)")) };
                if name == "split" {
                    let low = self.push(line, Op::Half { plane: f, above: false }, vec![n])?;
                    let high = self.push(line, Op::Half { plane: f, above: true }, vec![n])?;
                    return self.list(line, vec![Value::Body(low), Value::Body(high)]);
                }
                Ok(Value::Body(self.push(line, Op::Section(f), vec![n])?))
            }
            "fillet" => {
                let r = self.length(line, b, "r")?;
                let smooth = match b.take("smooth") { Some(v) => matches!(self.settle(line, v)?, Value::Bool(true)), None => false };
                let ease = match b.take("ease") { Some(v) => matches!(self.settle(line, v)?, Value::Bool(true)), None => false };
                let chain = match b.take("chain") { Some(v) => !matches!(self.settle(line, v)?, Value::Bool(false)), None => true };
                let to = match b.take("to") { None | Some(Value::None) => None, Some(v) => Some(self.radii(line, r, v)?).filter(|at| at.iter().any(|p| p[1] != r)) };
                if ease && to.is_none() { return err(line, "ease= is for a radius that changes", "give to= as well"); }
                if smooth && to.is_some() { return err(line, "a smooth round cannot change its size", "leave out smooth= or to="); }
                if !chain && (smooth || to.is_some()) { return err(line, "chain=False works only for plain rounds of one size", "leave out smooth= and to="); }
                let sel = self.selection(line, b)?.unwrap_or(Sel::Word(Word::All));
                let (topo, sel) = self.resolve(line, &sel, n, What::Edges, &text)?;
                if let Some(at) = to { return Ok(Value::Body(self.push_text(line, Op::Swell { sel, law: Law { at, smooth: ease } }, vec![n, topo], text)?)); }
                Ok(Value::Body(self.push_text(line, Op::Fillet { sel, r, smooth, chain }, vec![n, topo], text)?))
            }
            "chamfer" => {
                let d1 = self.length(line, b, "d")?;
                let d2 = match self.opt_num(line, b, "d2")? { Some(d) => self.positive(line, d, "d2")?, None => d1 };
                let chain = match b.take("chain") { Some(v) => !matches!(self.settle(line, v)?, Value::Bool(false)), None => true };
                let on = match b.take("on") { Some(v) => Some(self.on_faces(line, v, n, &b.on_text.clone())?), None => None };
                if d1 != d2 && on.is_none() { return err(line, "a chamfer with two sizes needs on=", "on= names the face where d is measured, such as on=top"); }
                let sel = self.selection(line, b)?.unwrap_or(Sel::Word(Word::All));
                let (topo, sel) = self.resolve(line, &sel, n, What::Edges, &text)?;
                Ok(Value::Body(self.push_text(line, Op::Chamfer { sel, d1, d2, on, chain }, vec![n, topo], text)?))
            }
            "shell" => {
                let t = self.length(line, b, "t")?;
                let out = self.num_or(line, b, "out", 0.0)?;
                if !(0.0..=t).contains(&out) { return err(line, format!("out={} is not a part of the wall", num(out)), format!("out= says how much of the wall lies outside: from 0 to {}", num(t))); }
                let mut own = vec![];
                if let Some(v) = b.take("walls") {
                    let how = "such as walls=[[4,bottom],[1,left]]: a thickness and the faces that get it";
                    let Value::List(l) = v else { return err(line, "walls= takes a list", how) };
                    // one pair may stand alone
                    let all = if matches!(l.items.first(), Some(Value::Num(_) | Value::Lazy(..))) { vec![Value::List(l)] } else { l.items.clone() };
                    for w in all {
                        let Value::List(p) = w else { return err(line, "a wall needs a thickness and faces", how) };
                        let [d, sel @ ..] = &p.items[..] else { return err(line, "a wall needs a thickness and faces", how) };
                        if sel.is_empty() { return err(line, "a wall needs a thickness and faces", how); }
                        let d = self.number(line, d.clone(), "a wall")?;
                        let d = self.positive(line, d, "a wall")?;
                        for s in sel { own.push((self.on_faces(line, s.clone(), n, &text)?, d)); }
                    }
                }
                let open = match self.selection(line, b)? { Some(s) => Some(self.resolve(line, &s, n, What::Faces, &text)?.1), None => None };
                let topo = self.topo(line, n)?;
                Ok(Value::Body(self.push_text(line, Op::Shell { open, t, out, own }, vec![n, topo], text)?))
            }
            "draft" => {
                let deg = self.num_or(line, b, "deg", 0.0)?;
                if deg == 0.0 || deg.abs() >= 89.0 { return err(line, format!("a draft angle of {}", num(deg)), "use a small angle, such as 3"); }
                let pull = self.direction(line, b, "pull", Vec3::Z)?;
                if let Some(part) = b.take("part") { return self.parting(line, n, b, part, deg, pull, text); }
                if b.has("below") || b.has("ledges") { return err(line, "below= and ledges= need part=", "part= says where the two halves of the mould meet, such as part=10 for a height, or a surface"); }
                let at = self.opt_point(line, b, "at", Vec3::ZERO)?;
                let Some(neutral) = shape::face_frame(at, pull) else { return err(line, "pull has no direction", "use X, Y, Z or [x,y,z]") };
                let sel = match self.selection(line, b)? { Some(s) => Some(self.resolve(line, &s, n, What::Faces, &text)?.1), None => None };
                let topo = self.topo(line, n)?;
                Ok(Value::Body(self.push_text(line, Op::Draft { sel, neutral, angle: deg.to_radians() }, vec![n, topo], text)?))
            }
            "full_round" => {
                let Some(s) = self.selection(line, b)? else { return err(line, "a full round needs the face that it covers", "such as b.full_round(top)") };
                let (topo, over) = self.resolve(line, &s, n, What::Faces, &text)?;
                let (mut from, mut to) = (None, None);
                if let Some(v) = b.take("between") {
                    let Value::List(l) = &v else { return err(line, "between= takes the two sides", "such as between=[front,back]") };
                    let [x, y] = &l.items[..] else { return err(line, "between= takes the two sides", "such as between=[front,back]") };
                    (from, to) = (Some(self.on_faces(line, x.clone(), n, &text)?), Some(self.on_faces(line, y.clone(), n, &text)?));
                }
                Ok(Value::Body(self.push_text(line, Op::Roll { from, to, over: Some(over), r: 0.0 }, vec![n, topo], text)?))
            }
            "face_fillet" => {
                let r = self.length(line, b, "r")?;
                let mut side = |name: &str| -> Ev<Sel<Ids>> { match b.take(name) { Some(v) => self.on_faces(line, v, n, &text), None => err(line, "a round from face to face needs both", "such as b.face_fillet(5,top,front)") } };
                let (from, to) = (Some(side("a")?), Some(side("b")?));
                let topo = self.topo(line, n)?;
                Ok(Value::Body(self.push_text(line, Op::Roll { from, to, over: None, r }, vec![n, topo], text)?))
            }
            "remove" => {
                let Some(s) = self.selection(line, b)? else { return err(line, "remove needs the faces to take away", "such as b.remove(round and r=3), or b.remove(\"boss\") for those of a named step") };
                let (topo, sel) = self.resolve(line, &s, n, What::Faces, &text)?;
                Ok(Value::Body(self.push_text(line, Op::Remove(sel), vec![n, topo], text)?))
            }
            "replace" => {
                let how = "such as b.replace(c.faces(bottom),top), or b.replace(rect(1,1).at(0,0,15),top) for a plane";
                let by = b.take("by").unwrap_or(Value::None);
                let Some(s) = self.selection(line, b)? else { return err(line, "replace needs the faces that go", how) };
                let (topo, sel) = self.resolve(line, &s, n, What::Faces, &text)?;
                let (plane, by, more) = match by {
                    Value::Shape(p) => (Some(p.frame), None, vec![]),
                    Value::Pick(p) if p.what == What::Faces => { let (t, s) = self.resolve(line, &p.sel, p.body, What::Faces, &p.text)?; (None, Some(s), vec![p.body, t]) }
                    v => { let m = self.single(line, v, "what takes their place")?; let (t, s) = self.resolve(line, &Sel::Word(Word::All), m, What::Faces, &text)?; (None, Some(s), vec![m, t]) }
                };
                Ok(Value::Body(self.push_text(line, Op::Replace { sel, plane, by }, [vec![n, topo], more].concat(), text)?))
            }
            "bend" | "twist" | "taper" | "stretch" => {
                let axis = self.direction(line, b, "axis", Vec3::Z)?;
                let usual = if axis.cross(Vec3::X).norm() < 0.5 * axis.norm() { Vec3::Z } else { Vec3::X };
                let side = if matches!(name, "bend" | "taper") { self.direction(line, b, "to", usual)? } else { usual };
                if axis.cross(side).norm() < 1e-6 * axis.norm() * side.norm() { return err(line, "to= has to lead away from the axis", "such as b.bend(90,axis=Z,to=X)"); }
                let at = match b.take("at") { Some(v) => Some(self.point(line, v, "a point")?), None => None };
                let span = match b.take("span") {
                    Some(v) => match self.numbers(line, v, "span")?[..] { [lo, hi] if hi - lo > tol::LINEAR => Some([lo, hi]), _ => return err(line, "span= needs two places along the axis, the lower one first", format!("such as b.{name}(…,span=[10,40])")) },
                    None => None,
                };
                let hold = match b.take("hold") { None => Hold::Start, Some(Value::Str(s)) => match &*s { "start" => Hold::Start, "middle" => Hold::Middle, "end" => Hold::End, _ => return err(line, format!("hold=\"{s}\" is not known"), "use \"start\", \"middle\" or \"end\"") }, Some(_) => return err(line, "hold= says what stays where it is", "use \"start\", \"middle\" or \"end\"") };
                let how = match name {
                    "bend" | "twist" => {
                        let deg = self.num_or(line, b, "deg", 0.0)?;
                        if !(deg.abs() <= MAX_TWIST) { return err(line, format!("an angle of {} degrees is too much", num(deg)), format!("use at most {MAX_TWIST}")); }
                        let angle = deg.to_radians();
                        if name == "bend" { Bow::Bend { angle } } else { Bow::Twist { angle } }
                    }
                    "taper" => {
                        let (x, y) = match b.take("k") { Some(Value::List(l)) => match self.numbers(line, Value::List(l), "k")?[..] { [x, y] => (x, y), _ => return err(line, "a taper needs one size or two", "such as b.taper(0.5), or b.taper([0.5,1]) to make it narrower in one direction only") }, Some(Value::Num(k)) => (k, k), _ => (1.0, 1.0) };
                        if !(x >= 1e-3 && y >= 1e-3) { return err(line, "the size at the end has to be more than 0", "such as b.taper(0.5) for half as wide"); }
                        Bow::Taper { x, y }
                    }
                    _ => Bow::Stretch { by: self.length(line, b, "k")? },
                };
                Ok(Value::Body(self.push_text(line, Op::Flex { axis, side, span, at, how, hold }, vec![n], text)?))
            }
            "score" => {
                let how = "such as b.score(circle(5),top) for a circle on the top, or b.score(Z,side,pos=5)";
                let several = |v: &Value| match v { Value::Body(_) | Value::Pick(_) | Value::Shape(_) => true, Value::List(l) => l.items.iter().any(|v| matches!(v, Value::Body(_) | Value::Pick(_) | Value::Shape(_))), _ => false };
                let flat = if b.vals.first().is_some_and(|v| v.as_ref().is_some_and(several)) { None } else { Some(self.direction(line, b, "by", Vec3::Z)?) };
                let by = match b.take("by") { None => vec![], Some(Value::List(l)) if flat.is_none() => l.items.clone(), Some(v) => vec![v] };
                let Some(s) = self.selection(line, b)? else { return err(line, "score needs the faces that are divided", how) };
                let (topo, sel) = self.resolve(line, &s, n, What::Faces, &text)?;
                let pos = self.num_or(line, b, "pos", 0.0)?;
                let (mut plane, mut lines, mut faces, mut input) = (None, vec![], vec![], vec![n, topo]);
                if let Some(z) = flat {
                    let Some(f) = z.normalized().and_then(|z| shape::face_frame(z * pos, z)) else { return err(line, "the plane has no direction", how) };
                    plane = Some(f);
                } else {
                    for v in by {
                        let (m, t, s) = match v {
                            Value::Shape(p) => { lines.push(p); continue; }
                            Value::Pick(p) if p.what == What::Faces => { let (t, s) = self.resolve(line, &p.sel, p.body, What::Faces, &p.text)?; (p.body, t, s) }
                            v => { let m = self.single(line, v, "what divides the faces")?; let (t, s) = self.resolve(line, &Sel::Word(Word::All), m, What::Faces, &text)?; (m, t, s) }
                        };
                        faces.push(s);
                        input.extend([m, t]);
                    }
                }
                Ok(Value::Body(self.push_text(line, Op::Score { sel, plane, lines, by: faces }, input, text)?))
            }
            "hole" => {
                // A size of screws stands for the hole that it goes through.
                let size = match b.vals.first() { Some(Some(Value::Str(n))) => Some(bad(line, stock::named(n))?.0), _ => None };
                let d = match size { Some(s) => { b.take("d"); s.through() } None => self.length(line, b, "d")? };
                let head = match b.take("head") { Some(Value::Str(h)) => Some(h), _ => None };
                let depth = match self.opt_num(line, b, "depth")? { Some(x) => Some(self.positive(line, x, "depth")?), None => None };
                let mut two = |s: &mut Self, name: &str, second: &str, such: f64| -> Ev<Option<(f64, f64)>> {
                    let Some(v) = b.take(name) else { return Ok(None) };
                    match s.numbers(line, v, name)?[..] {
                        [wide, x] if wide > d + tol::LINEAR && x > tol::LINEAR => Ok(Some((wide, x))),
                        _ => err(line, format!("{name}= needs the wide diameter at the surface, above the {} of the hole, and {second}", num(d)), format!("such as {name}=[{},{}]", num(d * 2.0), num(such))),
                    }
                };
                let mut cbore = two(self, "cbore", "a depth", d)?;
                let mut csink = two(self, "csink", "an angle", 90.0)?.map(|(d, a)| (d, a.to_radians()));
                if let Some((_, a)) = csink && a >= TAU / 2.0 - 1e-6 { return err(line, "the countersink angle must be below 180", "csink=[diameter, 90]"); }
                if let Some(h) = head {
                    let Some(s) = size else { return err(line, "head= needs the size of a screw", "b.hole(\"M4\",head=\"socket\")") };
                    if cbore.is_some() || csink.is_some() { return err(line, "head= already says how the start of the hole is widened", "leave out head=, or cbore= and csink="); }
                    match &*h {
                        "socket" => { let [wide, deep] = s.sunk(); cbore = Some((wide, deep)); }
                        "flat" => { let Some([dk, ..]) = s.flat else { return err(line, format!("there is no flat head for M{}", num(s.d)), "use head=\"socket\", or M2 to M12, M16 or M20") }; csink = Some((dk, TAU / 4.0)); }
                        // It stays on the surface.
                        "hex" => {}
                        _ => return err(line, format!("there is no head \"{h}\""), "head=\"socket\", \"flat\" or \"hex\""),
                    }
                }
                let at = match b.take("at") { Some(v) => Some(self.hole_points(line, v)?), None => None };
                let (on, text): (Sel<Feat>, Arc<str>) = match b.take("on") {
                    Some(Value::Pick(p)) => ((*p.sel).clone(), p.text.clone()),
                    Some(v) => (from_side(upward(self.selector(line, v)?)), b.on_text.clone()),
                    None => (Sel::Side(2, true), "top".into()),
                };
                let (topo, on) = self.resolve(line, &on, n, What::Faces, &text)?;
                Ok(Value::Body(self.push_text(line, Op::Hole(HoleSpec { d, at, depth, on, cbore, csink }), vec![n, topo], text)?))
            }
            _ => err(line, format!("internal error: `.{name}` is not implemented"), "report this script as a bug"),
        }
    }
}

/// Sine and cosine in degrees, exact at multiples of 90.
fn sin_cos(deg: f64) -> (f64, f64) {
    let d = deg.rem_euclid(360.0);
    match d { 0.0 => (0.0, 1.0), 90.0 => (1.0, 0.0), 180.0 => (0.0, -1.0), 270.0 => (-1.0, 0.0), d => d.to_radians().sin_cos() }
}
