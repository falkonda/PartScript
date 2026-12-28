//! The words of a sketch: what a script gives to them, and what goes to [`crate::sketch`].
use crate::build::Bound;
use crate::diag::num;
use crate::eval::{Ev, Eval, Halt, err};
use crate::kernel::Kernel;
use crate::shape::Bad;
use crate::sketch::{Fault, Mark, Rule, Sketch};
use crate::value::*;
use crate::diag::Diag;
use kern_math::{Frame, Point2, Vec3};

fn told<T>(line: u32, r: Result<T, Bad>) -> Ev<T> { r.map_err(|(m, f)| Halt::Diag(Diag::new(line, m).fix(f))) }

impl<K: Kernel> Eval<'_, K> {
    pub fn new_sketch(&mut self, line: u32) -> Ev<Value> {
        self.charge(line, 1)?;
        self.sketches.push(Sketch::default());
        Ok(Value::Sketch(self.sketches.len() - 1))
    }

    /// `[x,y]`, or `None` for X and Y, which are axes in a sketch.
    fn flat_point(&mut self, line: u32, v: Value) -> Ev<Result<Point2, bool>> {
        let p = self.numbers(line, v, "a point")?;
        match p[..] {
            [x, y] if x.is_finite() && y.is_finite() && x.abs().max(y.abs()) < 1e6 => Ok(Ok(Point2::new(x, y))),
            [_, _] => err(line, "the point is too far away", "keep the sketch within 1 km"),
            [x, 0.0, 0.0] if x.abs() == 1.0 => Ok(Err(false)),
            [0.0, y, 0.0] if y.abs() == 1.0 => Ok(Err(true)),
            _ => err(line, "a point of a sketch has two coordinates", "write [x,y]; place the shape later with .at(z=) or .on()"),
        }
    }

    fn own_mark(&self, line: u32, s: usize, of: usize, m: Mark) -> Ev<Mark> {
        if of == s { Ok(m) } else { err(line, format!("{} of another sketch is used here", m.word()), "use what was drawn in this sketch, or a place such as [x,y]") }
    }

    /// Where something is drawn: a point that is there already, or a new one. What is drawn at one place is one point.
    fn drawn(&mut self, line: u32, s: usize, v: Value) -> Ev<usize> {
        match v {
            Value::Mark(of, m) => match self.own_mark(line, s, of, m)? {
                Mark::Point(p) => Ok(p),
                m => err(line, format!("this must be a point, not {}", m.word()), "write its .start, .end or .center"),
            },
            v => match self.flat_point(line, v)? {
                Ok(p) => { self.charge(line, 1)?; Ok(self.sketches[s].spot(p)) }
                Err(_) => err(line, "an axis is not a place", "write [x,y]"),
            },
        }
    }

    /// Something that a rule is about. `[x,y]` is a place that stays, and X and Y are the axes.
    fn mark(&mut self, line: u32, s: usize, v: Value) -> Ev<Mark> {
        match v {
            Value::Mark(of, m) => self.own_mark(line, s, of, m),
            v => Ok(match self.flat_point(line, v)? { Ok(p) => { self.charge(line, 1)?; Mark::Point(self.sketches[s].point(p, true)) } Err(y) => Mark::Line(self.sketches[s].axis(y)) }),
        }
    }

    /// All of them, also from lists such as the sides that `rect` gives.
    fn marks(&mut self, line: u32, s: usize, all: Vec<Value>) -> Ev<Vec<Mark>> {
        let mut out = vec![];
        for v in all {
            match v {
                Value::List(l) if !is_point(&l) => for v in &l.items { out.push(self.mark(line, s, v.clone())?); },
                v => out.push(self.mark(line, s, v)?),
            }
        }
        Ok(out)
    }

    pub fn sketch_word(&mut self, line: u32, name: &str, s: usize, b: &mut Bound) -> Ev<Value> {
        let help = matches!(b.take("help"), Some(Value::Bool(true)));
        let mut arg = |n: &str| b.take(n).unwrap_or(Value::None);
        match name {
            "point" => { let p = self.drawn(line, s, arg("p"))?; return Ok(Value::Mark(s, Mark::Point(p))); }
            "line" => {
                let (p, q) = (self.drawn(line, s, arg("a"))?, self.drawn(line, s, arg("b"))?);
                let l = told(line, self.sketches[s].line(p, q, help, line))?;
                return Ok(Value::Mark(s, Mark::Line(l)));
            }
            "arc" => {
                let p = self.drawn(line, s, arg("a"))?;
                let mid = match arg("mid") { v @ Value::List(_) => self.flat_point(line, v)?.ok(), _ => None };
                let Some(mid) = mid else { return err(line, "the middle of an arc is a place", "write arc(start,[x,y],end): it only says roughly how the arc bends") };
                let q = self.drawn(line, s, arg("b"))?;
                let o = told(line, self.sketches[s].arc(p, mid, q, help, line))?;
                return Ok(Value::Mark(s, Mark::Round(o)));
            }
            "circle" => {
                let c = self.drawn(line, s, arg("c"))?;
                let r = match (arg("r"), arg("d")) { (Value::None, d) => self.number(line, d, "d")? / 2.0, (r, _) => self.number(line, r, "r")? };
                if !crate::exec::is_length(r) { return err(line, format!("the radius is {}, but must be more than 0", num(r)), "draw it roughly as large as it should be"); }
                return Ok(Value::Mark(s, Mark::Round(self.sketches[s].circle(c, r, help, line))));
            }
            "rect" => {
                let (p, q) = (self.flat_point(line, arg("a"))?, self.flat_point(line, arg("b"))?);
                let (Ok(p), Ok(q)) = (p, q) else { return err(line, "a corner of rect is a place", "write rect([x,y],[x,y])") };
                let (lo, hi) = (p.min(q), p.max(q));
                if hi.x - lo.x < 1e-6 || hi.y - lo.y < 1e-6 { return err(line, "the two corners enclose no area", "they must differ in x and y"); }
                let c = [lo, Point2::new(hi.x, lo.y), hi, Point2::new(lo.x, hi.y)].map(|p| self.sketches[s].spot(p));
                let mut out = vec![];
                for i in 0..4 {
                    let l = told(line, self.sketches[s].line(c[i], c[(i + 1) % 4], help, line))?;
                    self.sketches[s].rule(line, if i % 2 == 0 { Rule::Level(c[i], c[i + 1]) } else { Rule::Upright(c[i], c[(i + 1) % 4]) });
                    out.push(Value::Mark(s, Mark::Line(l)));
                }
                return self.list(line, out);
            }
            "poly" => {
                let rest = std::mem::take(&mut b.rest);
                let all: Vec<Value> = match &rest[..] { [Value::List(l)] if !is_point(l) => l.items.clone(), _ => rest };
                let mut p = all.into_iter().map(|v| self.drawn(line, s, v)).collect::<Ev<Vec<_>>>()?;
                if p.len() > 1 && p.first() == p.last() { p.pop(); }
                if p.len() < 3 { return err(line, "an outline needs at least 3 points", "poly([x,y],[x,y],[x,y])"); }
                let mut out = vec![];
                for i in 0..p.len() { let l = told(line, self.sketches[s].line(p[i], p[(i + 1) % p.len()], help, line))?; out.push(Value::Mark(s, Mark::Line(l))); }
                return self.list(line, out);
            }
            "shape" => {
                self.work_out(line, s)?;
                if let Some(t) = self.sketches[s].solved.as_mut().and_then(|s| s.loose.take()) {
                    self.hint(line, t, "add sizes and rules until `.free` is 0, such as len, dist, dia, level or fix".into());
                }
                let shapes = told(line, self.sketches[s].outlines())?;
                return self.regions(line, Frame::WORLD, shapes);
            }
            "free" => { self.work_out(line, s)?; return Ok(Value::Num(self.sketches[s].solved.as_ref().map_or(0.0, |s| s.free as f64))); }
            _ => {}
        }
        self.rule(line, name, s, b)?;
        Ok(Value::None)
    }

    fn rule(&mut self, line: u32, name: &str, s: usize, b: &mut Bound) -> Ev<()> {
        use Mark::{Line, Point, Round};
        let mut rest = std::mem::take(&mut b.rest);
        // Here a place means what was drawn there.
        if name == "fix" {
            for v in &mut rest {
                if let Value::List(l) = &*v && is_point(l) && let Ok(p) = self.flat_point(line, v.clone())? {
                    let Some(i) = self.sketches[s].drawn_at(p) else { return err(line, format!("nothing ends at {}", crate::shape::show(p)), "fix(line.start), or a place that was given when drawing") };
                    *v = Value::Mark(s, Point(i));
                }
            }
        }
        let many = self.marks(line, s, rest)?;
        let size = match name {
            "len" | "dist" | "dia" | "rad" => {
                let v = b.take("v").unwrap_or(Value::None);
                let v = self.number(line, v, "the size")?;
                let least = if name == "dist" { 0.0 } else { 1e-6 };
                if !(least..1e6).contains(&v) { return err(line, format!("the size is {}, but must be {}", num(v), if name == "dist" { "0 or more" } else { "more than 0" }), "which side it lies on comes from the drawing, so sizes have no sign"); }
                v
            }
            _ => 0.0,
        };
        let mut one = |me: &mut Self, n: &str| { let v = b.take(n).unwrap_or(Value::None); me.mark(line, s, v) };
        let mut rules = vec![];
        match name {
            "level" | "upright" => {
                let to = if name == "level" { Rule::Level } else { Rule::Upright };
                let mut before = None;
                for m in &many {
                    match *m {
                        Line(l) => { let [p, q] = self.sketches[s].ends(l); rules.push(to(p, q)); }
                        Point(p) => { if let Some(q) = before.replace(p) { rules.push(to(q, p)); } }
                        Round(_) => return err(line, format!("{} cannot be {name}", m.word()), format!("give lines, or two points such as a.center: {name}(a.center,b.center)")),
                    }
                }
                if rules.is_empty() { return err(line, format!("{name} needs a line, or two points"), format!("{name}(line) or {name}(point,point)")); }
            }
            "fix" => {
                if many.is_empty() { return err(line, "fix needs something to hold", "fix(a.start) or fix(line)"); }
                for m in &many {
                    match *m {
                        Point(p) => rules.push(Rule::Fix(p)),
                        Line(l) => rules.extend(self.sketches[s].ends(l).map(Rule::Fix)),
                        Round(o) => match self.sketches[s].arc_ends(o) {
                            Some(e) => { rules.extend(e.map(Rule::Fix)); rules.push(Rule::Fix(self.sketches[s].centre(o))); }
                            None => rules.extend([Rule::Fix(self.sketches[s].centre(o)), Rule::FixRadius(o)]),
                        },
                    }
                }
            }
            "together" => match (one(self, "p")?, one(self, "q")?) {
                (Point(p), Point(q)) => if p != q { rules.push(Rule::Together(p, q)); },
                (a, b) => return err(line, format!("together is for two points, not {}", if matches!(a, Point(_)) { b } else { a }.word()), "write a.start, a.end or a.center; for two lines in one row write inline(a,b)"),
            },
            "on" => match (one(self, "p")?, one(self, "e")?) {
                (Point(p), Line(l)) => rules.push(Rule::OnLine(p, l)),
                (Point(p), Round(o)) => rules.push(Rule::OnRound(p, o)),
                (Point(_), Point(_)) => return err(line, "on puts a point on a line, circle or arc", "for two points write together(p,q)"),
                (a, _) => return err(line, format!("on moves a point, not {}", a.word()), "on(a.end,line); for two lines in one row write inline(a,b)"),
            },
            "middle" => match (one(self, "p")?, one(self, "e")?) {
                (Point(p), Line(l)) => { let [a, b] = self.sketches[s].ends(l); rules.push(Rule::Middle(p, a, b)); }
                (Point(p), Round(o)) if self.sketches[s].arc_ends(o).is_some() => rules.push(Rule::MiddleArc(p, o)),
                _ => return err(line, "middle puts a point in the middle of a line or an arc", "middle(point,line); for a circle use its .center"),
            },
            "parallel" | "square" | "inline" => match (one(self, "a")?, one(self, "b")?) {
                (Line(a), Line(b)) => rules.push(match name { "parallel" => Rule::Parallel(a, b), "square" => Rule::Square(a, b), _ => Rule::Inline(a, b) }),
                (a, b) => return err(line, format!("{name} is for two lines, not {}", if matches!(a, Line(_)) { b } else { a }.word()), format!("{name}(line,line)")),
            },
            "tangent" => match (one(self, "a")?, one(self, "b")?) {
                (Line(l), Round(o)) | (Round(o), Line(l)) => rules.push(Rule::Touch(l, o)),
                (Round(a), Round(b)) if a != b => rules.push(Rule::Kiss(a, b)),
                _ => return err(line, "tangent needs a circle or an arc, and a line or another circle or arc", "tangent(line,arc)"),
            },
            "concentric" => match (one(self, "a")?, one(self, "b")?) {
                (Round(a), Round(b)) => { let (p, q) = (self.sketches[s].centre(a), self.sketches[s].centre(b)); if p != q { rules.push(Rule::Together(p, q)); } }
                _ => return err(line, "concentric is for circles and arcs", "for a point write together(p,circle.center)"),
            },
            "equal" => {
                for m in many.iter().skip(1) {
                    rules.push(match (many[0], *m) {
                        (Line(a), Line(b)) => Rule::EqualLines(a, b),
                        (Round(a), Round(b)) => Rule::EqualRounds(a, b),
                        _ => return err(line, "equal is for lines, or for circles and arcs, not for both", "equal(line,line) makes them as long, equal(circle,arc) as round"),
                    });
                }
                if rules.is_empty() { return err(line, "equal needs two lines, or two circles or arcs", "equal(a,b)"); }
            }
            "alike" => {
                let (p, q) = (one(self, "p")?, one(self, "q")?);
                let Line(l) = one(self, "about")? else { return err(line, "alike needs a line to mirror about", "alike(p,q,Y), or a line of the sketch") };
                let me = &self.sketches[s];
                match (p, q) {
                    (Point(p), Point(q)) => rules.push(Rule::Alike(p, q, l)),
                    (Line(a), Line(b)) => rules.extend(me.pairs(me.ends(a), me.ends(b), l)),
                    (Round(a), Round(b)) if a != b => {
                        rules.push(Rule::Alike(me.centre(a), me.centre(b), l));
                        match (me.arc_ends(a), me.arc_ends(b)) { (Some(a), Some(b)) => rules.extend(me.pairs(a, b, l)), _ => rules.push(Rule::EqualRounds(a, b)) }
                    }
                    _ => return err(line, "alike needs two of a kind", "alike(point,point,line), or two lines or two circles"),
                }
            }
            "len" => match one(self, "e")? {
                Line(l) => { let [p, q] = self.sketches[s].ends(l); rules.push(Rule::Dist(p, q, size)); }
                m => return err(line, format!("len is for lines, not {}", m.word()), if matches!(m, Point(_)) { "dist(p,q,size) sets how far two points are apart" } else { "set its size with rad(arc,size) or dia(circle,size)" }),
            },
            "dia" | "rad" => match one(self, "e")? {
                Round(o) => rules.push(Rule::Radius(o, if name == "dia" { size / 2.0 } else { size })),
                m => return err(line, format!("{name} is for circles and arcs, not {}", m.word()), "len(line,size) sets how long a line is"),
            },
            "dist" => {
                let (p, q) = (one(self, "a")?, one(self, "b")?);
                let along = match b.take("along") { None | Some(Value::None) => None, Some(v) => Some(self.point(line, v, "along")?) };
                let along = match along { None => None, Some(v) if v.cross(Vec3::X) == Vec3::ZERO && v != Vec3::ZERO => Some(false), Some(v) if v.cross(Vec3::Y) == Vec3::ZERO && v != Vec3::ZERO => Some(true), _ => return err(line, "along must be X or Y", "dist(a,b,20,along=X)") };
                rules.push(match (p, q, along) {
                    (Point(p), Point(q), Some(y)) => Rule::Along(p, q, y, size),
                    (Point(p), Point(q), None) if size == 0.0 => Rule::Together(p, q),
                    (Point(p), Point(q), None) => Rule::Dist(p, q, size),
                    (Round(_), ..) | (_, Round(_), _) => return err(line, "dist is ambiguous for a circle or an arc", "measure from its centre: dist(c.center,line,size)"),
                    (.., Some(_)) => return err(line, "along= is for the distance of two points", "leave it out: the distance from a line is always square to it"),
                    (Point(p), Line(l), _) | (Line(l), Point(p), _) if size == 0.0 => Rule::OnLine(p, l),
                    (Point(p), Line(l), _) | (Line(l), Point(p), _) => Rule::Gap(p, l, size),
                    (Line(l), Line(m), _) => if size == 0.0 { Rule::Inline(l, m) } else { Rule::Apart(l, m, size) },
                });
            }
            "angle" => {
                let (Line(l), Line(m)) = (one(self, "a")?, one(self, "b")?) else { return err(line, "angle is for two lines", "angle(line,X,30)") };
                let v = b.take("deg").unwrap_or(Value::None);
                let v = self.number(line, v, "deg")?;
                if !(-360.0..=360.0).contains(&v) { return err(line, format!("an angle of {} is more than a turn", num(v)), "use degrees"); }
                rules.push(Rule::Angle(l, m, v));
            }
            _ => return err(line, format!("internal error: a sketch has no {name}"), "report this script as a bug"),
        }
        for r in rules { self.sketches[s].rule(line, r); }
        Ok(())
    }

    fn work_out(&mut self, line: u32, s: usize) -> Ev<()> {
        self.sketches[s].work_out(&self.eng.cancel).map_err(|f| match f {
            Fault::Stopped => Halt::Fatal(Diag::new(line, "stopped: the time limit was reached").fix("use fewer rules in one sketch")),
            Fault::Bad(row, (m, f)) => Halt::Diag(Diag::new(if row == 0 { line } else { row }, m).fix(f)),
            Fault::Clash(c) => {
                let with: Vec<String> = c.with.iter().take(6).map(ToString::to_string).collect();
                let more = if c.with.len() > 6 { ", ..." } else { "" };
                let msg = match with.len() { 0 => "this rule cannot be kept in the sketch".into(), 1 => format!("this rule does not fit with the one in line {}", with[0]), _ => format!("this rule does not fit with those in lines {}{more}", with.join(", ")) };
                Halt::Diag(Diag::new(if c.row == 0 { line } else { c.row }, msg).fix("leave one of them out or change a size; if they do fit, draw it nearer to the result"))
            }
        })
    }

    pub fn mark_word(&mut self, line: u32, name: &str, s: usize, m: Mark) -> Ev<Value> {
        let me = &self.sketches[s];
        let point = |p| Ok(Value::Mark(s, Mark::Point(p)));
        let at = match (name, m) {
            ("start" | "end", Mark::Line(l)) => return point(me.ends(l)[usize::from(name == "end")]),
            ("start" | "end", Mark::Round(o)) => return match me.arc_ends(o) { Some(e) => point(e[usize::from(name == "end")]), None => err(line, format!("a circle has no {name}"), "it has .center and .r") },
            ("center", Mark::Round(o)) => return point(me.centre(o)),
            ("center", Mark::Line(_)) => return err(line, "a line has no .center", "draw a point and put it there: middle(point,line)"),
            ("start" | "end" | "center", Mark::Point(_)) => return Ok(Value::Mark(s, m)),
            _ => m,
        };
        self.work_out(line, s)?;
        let me = &self.sketches[s];
        let Some(done) = &me.solved else { return Err(Halt::Poison) };
        match (name, at) {
            ("xy", Mark::Point(p)) => { let p = done.point(p); self.list(line, vec![Value::Num(p.x), Value::Num(p.y)]) }
            ("xy", m) => err(line, format!("{} has no place of its own", m.word()), "write .start.xy, .end.xy or .center.xy"),
            ("len", Mark::Line(l)) => { let [a, b] = me.ends(l); Ok(Value::Num(done.point(a).dist(done.point(b)))) }
            ("len", Mark::Round(o)) => Ok(Value::Num(me.long(o))),
            ("r", Mark::Round(o)) => Ok(Value::Num(done.radius(o))),
            (_, m) => err(line, format!("{} has no .{name}", m.word()), "a line has .start, .end and .len, a circle .center and .r, a point .xy"),
        }
    }

    pub fn show_sketch(&mut self, line: u32, s: usize) -> Ev<String> { self.work_out(line, s)?; Ok(self.sketches[s].summary()) }
    pub fn show_mark(&mut self, line: u32, s: usize, m: Mark) -> Ev<String> { self.work_out(line, s)?; Ok(self.sketches[s].describe(m)) }
}
