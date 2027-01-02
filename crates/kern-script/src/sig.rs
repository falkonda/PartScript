//! The built-in vocabulary, in one table. The checker, the evaluator and the error
//! messages all read it, and a test makes sure that the reference documents every entry.
use crate::ast::Def;
use std::collections::HashMap;
use std::sync::LazyLock;

/// A set of value types.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ty(pub u32);

impl Ty {
    pub const NUM: Ty = Ty(1);
    pub const BOOL: Ty = Ty(2);
    pub const STR: Ty = Ty(4);
    pub const LIST: Ty = Ty(8);
    pub const BODY: Ty = Ty(16);
    pub const SHAPE: Ty = Ty(32);
    pub const PATH: Ty = Ty(64);
    /// `arc(...)` or `spline(...)` inside `poly` or `path`.
    pub const ELEM: Ty = Ty(128);
    /// Words such as `top` and `near(...)`.
    pub const SEL: Ty = Ty(256);
    /// `b.edges(...)`, `b.faces(...)`.
    pub const PICK: Ty = Ty(512);
    pub const PLANE: Ty = Ty(1024);
    pub const NONE: Ty = Ty(2048);
    pub const SKETCH: Ty = Ty(4096);
    /// A point, line, circle or arc of a sketch.
    pub const MARK: Ty = Ty(8192);
    /// A cage with its soft surface.
    pub const FORM: Ty = Ty(1 << 14);
    /// Faces, edges or points of a form.
    pub const BITS: Ty = Ty(1 << 15);
    /// Also the kinds of things of a host, which have the bits from [`HOST`] on.
    pub const ANY: Ty = Ty(u32::MAX);
    pub const NEVER: Ty = Ty(0);

    pub fn or(self, o: Ty) -> Ty { Ty(self.0 | o.0) }
    pub fn meets(self, o: Ty) -> bool { self.0 & o.0 != 0 }
    /// Things of this kind.
    pub fn thing(kind: u8) -> Ty { Ty(1 << (HOST + u32::from(kind))) }

    fn parse(s: &str, kinds: &[Kind]) -> Ty {
        s.split('|').fold(Ty::NEVER, |t, w| {
            t.or(match w {
                "num" => Ty::NUM,
                "bool" => Ty::BOOL,
                "str" => Ty::STR,
                "list" => Ty::LIST,
                "body" => Ty::BODY,
                "shape" => Ty::SHAPE,
                "path" => Ty::PATH,
                "elem" => Ty::ELEM,
                "pick" => Ty::PICK,
                "plane" => Ty::PLANE,
                "none" => Ty::NONE,
                "sketch" => Ty::SKETCH,
                "mark" => Ty::MARK,
                "form" => Ty::FORM,
                "bits" => Ty::BITS,
                "any" => Ty::ANY,
                // Everything that can stand for a set of faces or edges.
                "sel" => ANY_SEL,
                w => Ty::thing(kinds.iter().position(|k| k.0 == w).unwrap_or_else(|| panic!("unknown type `{w}` in the vocabulary table")) as u8),
            })
        })
    }

    fn text(self, kinds: &[Kind]) -> String {
        if self == Ty::ANY { return "a value".into(); }
        if self == Ty::NEVER { return "a function".into(); }
        if self == ANY_SEL { return "a selector such as top, Z or a body's name".into(); }
        let names = [
            (Ty::NUM, "a number"), (Ty::BOOL, "True or False"), (Ty::STR, "text"), (Ty::BODY, "a body"), (Ty::SHAPE, "a 2D shape"), (Ty::PATH, "a path"),
            (Ty::ELEM, "an arc or spline"), (Ty::SEL, "a selector"), (Ty::PICK, "a set of faces or edges"), (Ty::PLANE, "a plane"), (Ty::LIST, "a list"), (Ty::SKETCH, "a sketch"), (Ty::MARK, "a part of a sketch"), (Ty::FORM, "a form"), (Ty::BITS, "a part of a form"), (Ty::NONE, "nothing"),
        ];
        let things = kinds.iter().enumerate().filter(|(i, _)| self.meets(Ty::thing(*i as u8))).map(|(_, k)| k.1);
        names.iter().filter(|(t, _)| self.meets(*t)).map(|(_, n)| *n).chain(things).collect::<Vec<_>>().join(" or ")
    }
}

/// The first bit for the kinds of things of a host.
const HOST: u32 = 16;
pub(crate) const ANY_SEL: Ty = Ty(Ty::SEL.0 | Ty::PICK.0 | Ty::STR.0 | Ty::LIST.0 | Ty::BODY.0);

/// A kind of thing: its name in the table, and what to call one, such as `a part`.
type Kind = (&'static str, &'static str);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Need { Required, Optional, Rest }

#[derive(Clone, Debug)]
pub struct Param {
    pub name: &'static str,
    pub ty: Ty,
    pub need: Need,
}

impl Param {
    /// What it takes, in words.
    fn wants(&self, w: &Words) -> String { if self.ty == Ty::LIST && ["axis", "normal", "dir", "pull"].contains(&self.name) { "X, Y, Z or [x,y,z]".into() } else { w.text(self.ty) } }
}

#[derive(Clone, Debug)]
pub struct Sig {
    /// `Ty::NEVER` for a function.
    pub recv: Ty,
    pub name: &'static str,
    pub params: Vec<Param>,
    pub ret: Ty,
    /// Gives back what it was called on, changed.
    pub same: bool,
    /// Takes selectors, so also `r=`, `len=` and the other [`FILTERS`].
    pub selects: bool,
    /// The host answers it.
    pub host: bool,
    /// Does something, so that nobody needs to keep what it gives back.
    acts: bool,
    /// What it gives without arguments, if that is something else.
    bare: Option<Ty>,
    /// Written without brackets.
    constant: bool,
    /// Takes the place of a function of the language.
    replaces: bool,
}

/// Named filters that go with selectors.
pub const FILTERS: [&str; 8] = ["r", "d", "len", "area", "x", "y", "z", "n"];

/// Whether a function or method of that name takes selectors.
pub fn takes_selectors(name: &str) -> bool { CORE.sigs.iter().any(|s| s.selects && s.name == name) }

/// See [`Words::new`].
const SPEC: &str = "
box(w:num|list,d:num|list,h:num=,center:bool=) body
cylinder(r:num=,h:num,d:num=,center:bool=,axis:list=) body
cone(r1:num,r2:num,h:num,center:bool=,axis:list=) body
sphere(r:num=,d:num=) body
torus(r1:num,r2:num,axis:list=) body
rect(w:num|list,h:num|list,r:num=) shape
circle(r:num=,d:num=) shape
ellipse(rx:num,ry:num) shape
ngon(n:num,r:num=,across:num=) shape
slot(w:num,h:num) shape
poly(*points:list|elem,r:num=) shape
hull(*shapes:shape|list) shape
sketch() sketch
text(text:str,h:num,font:str=,align:str=,gap:num=) shape|list
gear(m:num,z:num,angle:num=,inner:bool=,gap:num=,x:num=) shape
gear_dist(m:num,z1:num,z2:num,x1:num=,x2:num=,angle:num=,inner:bool=) num
thread(size:str|num,h:num,pitch:num=,inner:bool=,gap:num=) body
screw(size:str,length:num,head:str=,plain:bool=) body
nut(size:str,plain:bool=,gap:num=) body
path(*points:list|elem,r:num=) path
arc(mid:list,end:list=,r:num=) elem
spline(*points:list) elem
nurbs(*poles:list,degree:num=,knots:list=,weights:list=) elem
ellipse_arc(center:list,a:list,b:list,end:list) elem
helix(r:num,pitch:num,turns:num,grow:num=) path
loft(*shapes:shape|path|list,ruled:bool=,guides:path|list=,grow:str=,middle:path=,ring:bool=) body
sew(*bodies:body|list,gap:num=) body
patch(*rims:body|pick|path|list,smooth:bool=,bulge:num=,join:str|list=,through:path|list=) body
blend(*lines:body|pick|path|list,along:body|pick|path|list=,join:str|list=,strength:num|list=) body
ruled(edges:body|pick,d:num,angle:num=,along:list=,other:bool=) body
union(*bodies:body|shape|list) body|shape
form(from:body|shape|list,h:num|list=,n:num|list=,faces:list=,sharp:list=) form
load(name:str,layer:str=) body|shape|list
table(name:str) list
grid(nx:num,ny:num,dx:num,dy:num=) list
ring(n:num,r:num,start:num=) list
near(x:num|list,y:num=,z:num=) sel
facing(dir:list) sel
along(dir:list) sel
dist(a:body|list,b:body|list) num
overlap(a:body|list,b:body|list) num
seam(edges:body|pick,to:body|pick=) list
export(b:body|shape|list,file:str) none
print(*values:any) none
sqrt(x:num) num
sin(deg:num) num
cos(deg:num) num
tan(deg:num) num
asin(x:num) num
acos(x:num) num
atan(x:num) num
atan2(y:num,x:num) num
hypot(x:num,y:num) num
abs(x:num) num
floor(x:num) num
ceil(x:num) num
round(x:num,places:num=) num
int(x:num|str) num
str(x:any) str
min(*values:num|list) num
max(*values:num|list) num
sum(values:list) num|body|shape
len(list:list|str|pick) num
range(a:num,b:num=,step:num=) list
zip(*lists:list) list
enumerate(list:list,start:num=) list
sorted(list:list) list
list(values:list) list

body|shape|path|list.at(x:num|list=,y:num=,z:num=) same
body|shape|path|list.rotate(axis:list,deg:num,at:list=) same
body|shape|path|list.mirror(normal:list,at:list=) same
body|shape|path|list.scale(k:num|list,at:list=) same
body|shape|list.on(place:body|plane|pick,*sel:sel,by:sel=,gap:num=) same
body|shape|list.around(n:num,axis:list=,deg:num=,at:list=) list

shape|path|list.extrude(h:num|list,center:bool=,twist:num=,at:list=) body
shape|path|list.revolve(deg:num=,axis:list=,at:list=) body
shape|list|path.sweep(path:path|list|shape,guides:path|list=,grow:str=,twist:num=,scale:num=) body

body|pick.hole(d:num|str,at:list=,depth:num=,on:sel=,cbore:list=,csink:list=,head:str=) body
body|pick|shape|list.fillet(r:num,*sel:sel,smooth:bool=,to:num|list=,ease:bool=,chain:bool=) same
body|pick|shape|list.chamfer(d:num,*sel:sel,d2:num=,on:sel=,chain:bool=) same
shape|pick.surface() body
shape.outline() path|list
body.thicken(t:num,center:bool=) body
body.extend(d:num,*sel:sel) body
body.match(to:body|pick|path,*sel:sel,join:str=,reach:num=,strength:num=) body
body.untrim(*sel:sel) body
body.bend(deg:num,axis:list=,to:list=,span:list=,at:list=,hold:str=) body
body.twist(deg:num,axis:list=,span:list=,at:list=,hold:str=) body
body.taper(k:num|list,axis:list=,to:list=,span:list=,at:list=,hold:str=) body
body.stretch(k:num,axis:list=,span:list=,hold:str=) body
body|pick.shell(t:num,*sel:sel,out:num=,walls:list=) body
body|pick.draft(deg:num,*sel:sel,pull:list=,at:list=,part:num|shape|body|pick=,below:num=,ledges:bool=) body
body|pick.full_round(*sel:sel,between:list=) body
body|pick.face_fillet(r:num,a:sel,b:sel) body
body|pick.remove(*sel:sel) body
body|pick.replace(by:pick|body|shape,*sel:sel) body
body|pick.score(by:list|pick|body|shape,*sel:sel,pos:num=) body
body|pick|shape|list.offset(d:num,*sel:sel) same
body.section(normal:list,pos:num=) body
body.split(normal:list|body|pick|shape,pos:num=) list
body|shape.cut(*tools:body|shape|list) same
body|shape.union(*bodies:body|shape|list) same
body|shape.intersect(b:body|shape|list) same
body.edges(*sel:sel) pick
body.faces(*sel:sel) pick
pick.count() num

body.volume() num
body|shape.area() num
body.center() list
body.inertia() list
body|shape.box() list
body|shape.size() list
body.mesh(off:num=) body
body.repair(holes:num=,loose:bool=) body
body.reduce(n:num=,off:num=) body
body.smooth(much:num=,keep:num=,most:num=) body
body.solids() num
body.valid() bool
body.info() str
body.inside(x:num|list,y:num=,z:num=) bool
body.dist(b:body|list) num
body.overlap(b:body|list) num
list.append(x:any) list

form.at(x:num|list=,y:num=,z:num=,*sel:sel|bits,reach:num=) same
form.rotate(axis:list,deg:num,*sel:sel|bits,at:list=) same
form.scale(k:num|list,*sel:sel|bits,at:list=) same
form.mirror(normal:list,at:list=) same
form.pull(d:num|list,*sel:sel|bits) form
form.inset(d:num,*sel:sel|bits) form
form.loop(*sel:sel|bits,at:num=,parts:num=) form
form.bridge(a:sel|bits,b:sel|bits,rings:num=) form
form.fill(*sel:sel|bits) form
form.delete(*sel:sel|bits) form
form.weld(*sel:sel|bits,gap:num=) form
form.sharp(k:num=,*sel:sel|bits) form
form.relax(k:num=,*sel:sel|bits) form
form.flatten(*sel:sel|bits,dir:list=) form
form.finer() form
form.symmetric(normal:list|bool=,at:list=) form
form.union(*forms:form|list) form
form.solid() body
form.surface() body
form.faces(*sel:sel|bits) bits
form.edges(*sel:sel|bits) bits
form.points(*sel:sel|bits) bits
form.box() list
form.size() list
bits.count() num
bits.center() list

sketch.point(p:list) mark
sketch.line(a:mark|list,b:mark|list,help:bool=) mark
sketch.arc(a:mark|list,mid:list,b:mark|list,help:bool=) mark
sketch.circle(c:mark|list,r:num=,d:num=,help:bool=) mark
sketch.rect(a:list,b:list,help:bool=) list
sketch.poly(*points:mark|list,help:bool=) list
sketch.level(*marks:mark|list) none
sketch.upright(*marks:mark|list) none
sketch.together(p:mark|list,q:mark|list) none
sketch.fix(*marks:mark|list) none
sketch.on(p:mark|list,e:mark|list) none
sketch.middle(p:mark|list,e:mark|list) none
sketch.parallel(a:mark|list,b:mark|list) none
sketch.square(a:mark|list,b:mark|list) none
sketch.inline(a:mark|list,b:mark|list) none
sketch.tangent(a:mark|list,b:mark|list) none
sketch.equal(*marks:mark|list) none
sketch.concentric(a:mark,b:mark) none
sketch.alike(p:mark|list,q:mark|list,about:mark|list) none
sketch.len(e:mark,v:num) none
sketch.dist(a:mark|list,b:mark|list,v:num,along:list=) none
sketch.dia(e:mark,v:num) none
sketch.rad(e:mark,v:num) none
sketch.angle(a:mark|list,b:mark|list,deg:num) none
sketch.shape() shape|list
sketch.free() num
mark.start() mark
mark.end() mark
mark.center() mark
mark.xy() list
mark.len() num
mark.r() num
";

static CORE: LazyLock<Words> = LazyLock::new(|| Words::table(&[], ""));

/// Every function, method and constant that a script can use: those of the language, and those of
/// its host if it has one.
#[derive(Debug)]
pub struct Words {
    pub(crate) sigs: Vec<Sig>,
    by_name: HashMap<&'static str, Vec<usize>>,
    kinds: Vec<Kind>,
}

impl Words {
    /// The language with the words of a host.
    ///
    /// `kinds` are the kinds of things that the host has, each with its name in the table and what
    /// to call one in messages: `("part", "a part")`. In the table every line is a word:
    ///
    /// ```text
    /// part(name:str) part
    /// part.at(x:num|list=,y:num=) list/same
    /// track(*points:list|part,w:num=) +list
    /// board board
    /// ```
    ///
    /// That is `kind.name(parameters) result` for a method, without the kind for a function, and
    /// only a name and its type for a constant. `=` marks a parameter that can be left out and `*`
    /// one that takes the rest. A type is one of `num bool str list body shape path any none` or a
    /// kind, or several with `|`. The result `same` is what the method was called on. `list/same`
    /// gives a list if there are no arguments, for a word that reads a value and also sets it. `+`
    /// is for words that do something: their result need not be kept. A function with `!` in front
    /// takes the place of one that the language has: `!text(text:str) label`.
    ///
    /// # Panics
    /// If the table has a mistake, or a word that the language has already.
    pub fn new(kinds: &[(&'static str, &'static str)], table: &'static str) -> Words {
        assert!(kinds.len() <= (u32::BITS - HOST) as usize, "too many kinds of things");
        let w = Words::table(kinds, table);
        for (i, s) in w.sigs.iter().enumerate() {
            let same = |o: &Sig| o.name == s.name && if s.recv == Ty::NEVER { o.recv == Ty::NEVER } else { o.recv.meets(s.recv) };
            assert!(!w.sigs[..i].iter().any(|o| same(o) && (o.host || !s.replaces)), "`{}` is there twice", s.name);
        }
        w
    }

    pub(crate) fn core() -> &'static Words { &CORE }

    fn table(kinds: &[Kind], host: &'static str) -> Words {
        let lines = |t: &'static str| t.lines().map(str::trim).filter(|l| !l.is_empty());
        let sigs: Vec<Sig> = lines(SPEC).map(|l| parse_sig(l, &[], false)).chain(lines(host).map(|l| parse_sig(l, kinds, true))).collect();
        let mut by_name: HashMap<&'static str, Vec<usize>> = HashMap::new();
        for (i, s) in sigs.iter().enumerate() { by_name.entry(s.name).or_default().push(i); }
        Words { sigs, by_name, kinds: kinds.into() }
    }

    fn named(&self, name: &str) -> impl Iterator<Item = &Sig> { self.by_name.get(name).into_iter().flatten().map(|i| &self.sigs[*i]) }
    pub(crate) fn function(&self, name: &str) -> Option<&Sig> { self.named(name).filter(|s| s.recv == Ty::NEVER).last() }
    pub(crate) fn constant(&self, name: &str) -> Option<&Sig> { self.function(name).filter(|s| s.constant) }
    /// The methods that this can mean for a value of type `ty`: one, or none, if the type is known.
    /// What other languages call a method counts only for those of the language itself.
    pub(crate) fn methods(&self, name: &str, ty: Ty) -> Vec<&Sig> {
        let core = self.named(method_alias(name)).filter(|s| !s.host);
        core.chain(self.named(name).filter(|s| s.host)).filter(|s| s.recv.meets(ty)).collect()
    }
    /// The method of the language itself with this name, whatever it is for.
    pub(crate) fn core_method(&self, name: &str) -> Option<&Sig> { self.named(method_alias(name)).find(|s| s.recv != Ty::NEVER && !s.host) }

    pub(crate) fn text(&self, ty: Ty) -> String { ty.text(&self.kinds) }

    /// Every name that the host has added, methods with a leading dot: for its documentation, and
    /// for tests that nothing is missing there.
    pub fn added(&self) -> Vec<String> { self.sigs.iter().filter(|s| s.host).map(Sig::word).collect() }
}

fn parse_sig(line: &'static str, kinds: &[Kind], host: bool) -> Sig {
    let (line, replaces) = line.strip_prefix('!').map_or((line, false), |l| (l, true));
    let constant = !line.contains('(');
    let (head, rest) = line.split_once(if constant { ' ' } else { '(' }).expect("a word has a result");
    let (params, ret) = if constant { ("", rest) } else { rest.split_once(") ").expect("a word has a result") };
    let (recv, name) = head.split_once('.').map_or((Ty::NEVER, head), |(r, n)| (Ty::parse(r, kinds), n));
    let params: Vec<Param> = params.split(',').filter(|p| !p.is_empty()).map(|p| {
        let (name, ty) = p.split_once(':').expect("parameter has a type");
        let need = if name.starts_with('*') { Need::Rest } else if ty.ends_with('=') { Need::Optional } else { Need::Required };
        Param { name: name.trim_start_matches('*'), ty: Ty::parse(ty.trim_end_matches('='), kinds), need }
    }).collect();
    let (acts, ret) = ret.strip_prefix('+').map_or((false, ret), |r| (true, r));
    let (bare, ret) = ret.split_once('/').map_or((None, ret), |(b, r)| (Some(Ty::parse(b, kinds)), r));
    let same = ret == "same";
    let ret = match ret { "same" => changed(recv), "sel" => Ty::SEL, r => Ty::parse(r, kinds) };
    Sig { recv, name, selects: params.iter().any(|p| p.name == "sel"), params, ret, same, host, acts, bare, constant, replaces }
}

/// Changing the edges of a body changes the body.
fn changed(t: Ty) -> Ty { if t.meets(Ty::PICK) { Ty(t.0 & !Ty::PICK.0).or(Ty::BODY) } else { t } }

/// Other names people use for the same argument.
pub fn param_alias(sig: &Sig, name: &str) -> Option<&'static str> {
    let short: &[&str] = match name {
        "radius" => &["r"],
        "diameter" | "dia" => &["d"],
        "height" => &["h", "pitch"],
        "width" => &["w"],
        "depth" if sig.name == "box" => &["d"],
        "depth" | "length" | "distance" if sig.name == "extrude" => &["h"],
        "length" if sig.name == "slot" => &["w"],
        "distance" if matches!(sig.name, "offset" | "chamfer") => &["d"],
        "angle" | "degrees" => &["deg"],
        "thickness" => &["t"],
        "count" => &["n"],
        "pos" | "point" | "points" if sig.name == "at" => &["x"],
        "center" | "origin" | "pos" | "point" | "points" => &["at"],
        "factor" => &["k"],
        "dir" | "direction" => &["axis"],
        "face" | "side" => &["on"],
        _ => &[],
    };
    short.iter().find_map(|s| sig.params.iter().find(|p| p.name == *s && p.need != Need::Rest).map(|p| p.name))
}

/// Exact synonyms of methods: same meaning, same arguments.
pub fn method_alias(name: &str) -> &str {
    match name {
        "translate" | "move" => "at",
        "difference" | "subtract" => "cut",
        "fuse" => "union",
        "intersection" => "intersect",
        "bbox" | "bounds" => "box",
        n => n,
    }
}

impl Sig {
    /// `fillet(r, sel..., name=)`
    pub fn usage(&self) -> String {
        if self.constant { return self.name.into(); }
        let mut p: Vec<String> = self.params.iter().map(|p| match p.need {
            Need::Required => p.name.to_string(),
            Need::Optional => format!("{}=", p.name),
            Need::Rest => format!("{}...", p.name),
        }).collect();
        if self.selects { p.push("r=, len=, z=, ...".into()); }
        format!("{}({})", self.name, p.join(", "))
    }
    /// A word of a sketch or of something in one.
    pub(crate) fn drawn(&self) -> bool { self.recv == Ty::SKETCH || self.recv == Ty::MARK }
    /// Bodies can be given a name for later selection.
    pub fn takes_name(&self) -> bool { !self.host && self.ret == Ty::BODY || matches!(self.name, "fillet" | "chamfer" | "offset") }
    /// A function by its name, a method with a leading dot.
    pub(crate) fn takes_selectors(&self) -> bool { self.selects || self.params.iter().any(|p| p.ty.meets(Ty::SEL) && p.ty != Ty::ANY) }

    pub fn word(&self) -> String { if self.recv == Ty::NEVER { self.name.into() } else { format!(".{}", self.name) } }
    /// Whether what it gives back need not be kept. `bare` if it was called without arguments.
    pub fn does(&self, bare: bool) -> bool { self.host && (self.acts || self.same && !(bare && self.bare.is_some())) }
    /// What comes out for a receiver of type `r`.
    pub fn result(&self, r: Ty, bare: bool) -> Ty {
        if let Some(t) = self.bare && bare { return t; }
        if self.same { return changed(Ty(r.0 & self.recv.0)); }
        // Each shape in a list gives a body of its own.
        if self.ret == Ty::BODY && self.recv.meets(Ty::LIST) && r.meets(Ty::LIST) { Ty::BODY.or(Ty::LIST) } else { self.ret }
    }
}

/// Where an argument goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    Param(usize),
    /// The `...` parameter.
    Rest,
    Filter(&'static str),
    /// `name=`
    Label,
}

/// Matches arguments, given by name and type, to parameters; or says what is wrong and how
/// to write it. Positional arguments may skip to the selectors, so `b.fillet(top, 2)`
/// works as well as `b.fillet(2, top)`, and take the parameters that names before them left
/// over.
pub fn assign(w: &Words, sig: &Sig, args: &[(Option<&str>, Ty)]) -> Result<Vec<Slot>, (String, String)> {
    let usage = || format!("usage: {}", sig.usage());
    // `side=back` where text is wanted.
    let quotes = |p: &Param, ty: Ty| if sig.host && ty == Ty::SEL && p.ty.meets(Ty::STR) { "put the word in quotes".into() } else if ty == Ty::FORM && p.ty.meets(Ty::BODY) { "make the form a body first: f.solid()".into() } else { usage() };
    let rest = sig.params.iter().position(|p| p.need == Need::Rest);
    let positional = rest.unwrap_or(sig.params.len());
    // Something else than True or False in the place of a switch such as `center` is one too many.
    let switch = |p: &Param| p.need == Need::Optional && p.ty == Ty::BOOL;
    let mut used = vec![false; sig.params.len()];
    let mut out = vec![];
    let mut at = 0;
    for (name, ty) in args {
        let Some(name) = *name else {
            while at < positional && used[at] { at += 1; }
            if at < positional && ty.meets(sig.params[at].ty) { used[at] = true; out.push(Slot::Param(at)); continue; }
            if let Some(r) = rest && ty.meets(sig.params[r].ty) { out.push(Slot::Rest); continue; }
            if at < positional && !switch(&sig.params[at]) { return Err((format!("`{}` of {} must be {}, not {}", sig.params[at].name, sig.name, sig.params[at].wants(w), w.text(*ty)), quotes(&sig.params[at], *ty))); }
            if sig.name == "hull" && *ty == Ty::BODY { return Err(("hull takes flat shapes, not bodies".into(), "extrude the hull instead: hull(circle(r).at(x,y),circle(r).at(x,y)).extrude(h)".into())); }
            if let Some(r) = rest { return Err((format!("{} takes {} here, not {}", sig.name, w.text(sig.params[r].ty), w.text(*ty)), usage())); }
            let most = match sig.params[..at].iter().filter(|p| !switch(p)).count() { 0 => "no arguments".into(), 1 => "at most 1 argument".into(), n => format!("at most {n} arguments") };
            return Err((format!("{} takes {most}", sig.name), usage()));
        };
        if name == "name" && sig.takes_name() {
            if !ty.meets(Ty::STR) { return Err(("name= must be text".into(), "write name=\"rim\"".into())); }
            out.push(Slot::Label);
            continue;
        }
        // `edges=Z` is just `Z`.
        if sig.selects && ["edges", "edge", "faces", "face"].contains(&name) && let Some(r) = rest && ty.meets(sig.params[r].ty) { out.push(Slot::Rest); continue; }
        let find = |n: &str| sig.params.iter().position(|p| p.name == n && p.need != Need::Rest);
        let free = find(name).filter(|i| !used[*i]);
        if free.is_none() && sig.selects && let Some(f) = FILTERS.iter().find(|f| **f == name) { out.push(Slot::Filter(f)); continue; }
        let Some(i) = free.or_else(|| find(name)).or_else(|| param_alias(sig, name).and_then(find)) else {
            let names = sig.params.iter().map(|p| p.name).chain(if sig.selects { &FILTERS[..] } else { &[] }.iter().copied());
            let fix = crate::diag::closest(name, names).map_or_else(usage, |c| format!("did you mean {c}=?"));
            return Err((format!("{} has no argument `{name}=`", sig.name), fix));
        };
        if used[i] { return Err((format!("`{}` of {} is given twice", sig.params[i].name, sig.name), usage())); }
        if !ty.meets(sig.params[i].ty) { return Err((format!("`{name}=` of {} must be {}, not {}", sig.name, sig.params[i].wants(w), w.text(*ty)), quotes(&sig.params[i], *ty))); }
        used[i] = true;
        out.push(Slot::Param(i));
    }
    match sig.params.iter().zip(&used).find(|(p, u)| p.need == Need::Required && !**u) {
        Some((p, _)) => return Err((format!("{} needs `{}`", sig.name, p.name), usage())),
        None => {}
    }
    // What the table cannot say.
    let has = |n: &str| sig.params.iter().zip(&used).any(|(p, u)| p.name == n && *u);
    let one_of = match sig.name { _ if sig.host => None, "cylinder" | "sphere" | "circle" => Some("d"), "ngon" => Some("across"), _ => None };
    if let Some(other) = one_of {
        if !has("r") && !has(other) { return Err((format!("{} needs `r` or `{other}`", sig.name), usage())); }
        if has("r") && has(other) { return Err((format!("{} got both `r` and `{other}`", sig.name), "give one of them".into())); }
    }
    // Two corners need no height, two numbers do.
    if sig.name == "box" && sig.recv == Ty::NEVER && !has("h") && args.iter().all(|a| a.1 == Ty::NUM) { return Err(("box needs `h`".into(), usage())); }
    Ok(out)
}

/// The same for a function of the script: the parameter index of each argument.
pub fn assign_def(d: &Def, args: &[Option<&str>]) -> Result<Vec<usize>, (String, String)> {
    let usage = || format!("usage: {}({})", d.name, d.params.iter().map(|(n, x)| if x.is_some() { format!("{n}=") } else { n.to_string() }).collect::<Vec<_>>().join(", "));
    let mut used = vec![false; d.params.len()];
    let mut out = vec![];
    for name in args {
        let k = match name {
            None => used.iter().position(|u| !u).ok_or_else(|| (format!("`{}` takes at most {} arguments", d.name, d.params.len()), usage()))?,
            Some(n) => d.params.iter().position(|p| *p.0 == **n).ok_or_else(|| (format!("`{}` has no parameter `{n}`", d.name), usage()))?,
        };
        if std::mem::replace(&mut used[k], true) { return Err((format!("`{}` is given twice", d.params[k].0), usage())); }
        out.push(k);
    }
    match d.params.iter().zip(&used).find(|(p, u)| p.1.is_none() && !**u) {
        Some((p, _)) => Err((format!("`{}` needs `{}`", d.name, p.0), usage())),
        None => Ok(out),
    }
}

/// Whether a name means a selector if no variable has it.
pub fn is_word(n: &str) -> bool { WORDS.contains(&n) || n == "edges" || n == "faces" }

/// What to say where a selector is wanted and a name of the script hides it.
pub(crate) fn hidden(n: &str, what: &str) -> (String, String) {
    (format!("`{n}` is a {what} of this script and no longer the selector"), format!("give the {what} another name, such as `my_{n}`"))
}

/// Selector words.
pub const WORDS: [&str; 21] = [
    "top", "bottom", "left", "right", "front", "back", "all", "new", "line", "circle", "flat", "round", "cone", "sphere", "torus", "convex", "concave", "outer", "inner", "curve", "smooth",
];
pub const CONSTANTS: [&str; 7] = ["pi", "X", "Y", "Z", "XY", "XZ", "YZ"];

/// What to write instead of a word from another CAD language, where a similar name here
/// would mean something else.
pub fn foreign(name: &str) -> Option<&'static str> {
    Some(match name {
        "cube" | "Box" | "cuboid" => "box(w,d,h): centred in x and y, bottom at z=0",
        "cyl" | "Cylinder" => "cylinder(r,h)",
        "Sphere" | "ball" => "sphere(r)",
        "difference" | "subtract" | "cut" => "a - b, or a - [b, c]",
        "intersection" | "intersect" => "a & b",
        "fuse" | "add" => "a + b",
        "minkowski" => "shape.offset(d) or fillet; there is no minkowski",
        "hull" => "hull(circle(r).at(x,y),...).extrude(h): around flat shapes",
        "translate" | "move" | "at" => "body.at(x,y,z)",
        "rotate" => "body.rotate(X,90)",
        "scale" => "body.scale(k)",
        "flex" | "deform" => "b.bend(deg), b.twist(deg), b.taper(k) or b.stretch(k)",
        "mirror" => "body.mirror(X)",
        "linear_extrude" | "extrude" => "shape.extrude(h)",
        "rotate_extrude" | "revolve" => "shape.revolve(): x is the radius, y the height",
        "polygon" | "Polygon" => "poly([x,y],[x,y],...)",
        "square" | "rectangle" => "rect(w,h): centred",
        "polyline" | "wire" => "path([x,y,z],...)",
        "cylinder_hole" | "hole" => "body.hole(d)",
        "fillet" => "body.fillet(r, top)",
        "chamfer" => "body.chamfer(d, top)",
        "shell" => "body.shell(t, top)",
        "volume" => "body.volume",
        "echo" => "print(...)",
        "cq" | "Workplane" => "shapes directly, such as box(w,d,h)",
        "math" => "sin, cos, sqrt, pi directly (degrees)",
        "radians" | "degrees" => "angles as they are: always degrees",
        "append" => "list.append(x)",
        "up" => "top",
        "down" => "bottom",
        "vertical" => "Z",
        "cylindrical" => "round",
        "planar" => "flat",
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_parses_and_names_are_unique() {
        let mut seen = std::collections::HashSet::new();
        // Only sketches, forms and what is in them may use a name again.
        for s in &CORE.sigs { assert!(seen.insert((s.recv == Ty::NEVER, if s.drawn() || s.recv == Ty::FORM || s.recv == Ty::BITS { s.recv.0 } else { 0 }, s.name)), "{} twice", s.name); }
        assert!(CORE.sigs.len() > 80);
        assert_eq!(CORE.core_method("fillet").unwrap().usage(), "fillet(r, sel..., smooth=, to=, ease=, chain=, r=, len=, z=, ...)");
    }
}
