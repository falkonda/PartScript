//! Sketches against answers that are known from geometry.
mod common;
use common::*;

/// Runs a script whose asserts are the test.
#[track_caller]
fn holds(src: &str) {
    let r = run(src);
    assert!(r.errors.is_empty() && r.warnings.is_empty(), "{src}\n{:?}\n{:?}\n{:?}", r.errors, r.warnings, r.output);
}

#[track_caller]
fn fails(src: &str, line: u32, msg: &str) {
    let r = run(src);
    let e = r.errors.first().unwrap_or_else(|| panic!("no error in\n{src}\n{:?}", r.output));
    assert!(e.line == line && e.msg.contains(msg), "{e:?}");
    assert_eq!(r.errors.len(), 1, "{:?}", r.errors);
}

const NEAR: &str = "def near_to(a,b): return abs(a-b)<1e-7\n";

#[test]
fn sizes_make_the_drawing_exact() {
    holds("s=sketch()\na,b,c,d=s.rect([0,0],[37,21])\ns.len(a,40)\ns.len(b,20)\ns.fix(a.start)\nassert s.free==0\nassert s.shape.area==800\nassert s.shape.box==[[0,0,0],[40,20,0]]\n");
    // The sides 3, 4 and 5 make a right angle, and the circle inside has the radius 1.
    holds(&format!("{NEAR}s=sketch()\na,b,c=s.poly([0,0],[4.3,0],[0.4,2.8])\ns.fix(a.start)\ns.level(a)\ns.len(a,4)\ns.len(b,5)\ns.len(c,3)\no=s.circle([1,1.2],0.5,help=True)\ns.tangent(a,o)\ns.tangent(b,o)\ns.tangent(c,o)\nassert s.free==0\nassert near_to(o.r,1)\nassert near_to(o.center.xy[0],1)\nassert near_to(s.shape.area,6)\n"));
}

#[test]
fn arcs_run_on_smoothly() {
    // A slot from two lines and two arcs.
    holds(&format!("{NEAR}s=sketch()\na=s.line([0,-4],[28,-5])\nr=s.arc(a.end,[36,1],[29,6])\nb=s.line(r.end,[0,5])\nl=s.arc(b.end,[-6,0],a.start)\ns.level(a)\ns.tangent(a,r)\ns.tangent(r,b)\ns.tangent(b,l)\ns.tangent(l,a)\ns.equal(r,l)\ns.rad(r,5)\ns.dist(l.center,r.center,30)\ns.together(l.center,[0,0])\nassert s.free==0\nassert near_to(s.shape.area,300+25*pi)\n"));
    // An open belt around two wheels: its straight parts are sqrt(d^2-(R-r)^2) long.
    holds(&format!("{NEAR}s=sketch()\nw=s.circle([0,0],18,help=True)\nv=s.circle([55,0],9,help=True)\ns.fix(w.center)\ns.dia(w,40)\ns.dia(v,20)\ns.level(w.center,v.center)\ns.dist(w.center,v.center,60)\nt=s.line([0,19],[55,11])\nu=s.line([0,-19],[55,-11])\nfor l in [t,u]:\n    s.on(l.start,w)\n    s.on(l.end,v)\n    s.tangent(l,w)\n    s.tangent(l,v)\nassert s.free==0\nassert near_to(t.len,sqrt(3500))\nassert near_to(u.len,sqrt(3500))\n"));
}

#[test]
fn circles_touch() {
    // Three circles of radius 1 that touch each other, and the small one between them.
    holds(&format!("{NEAR}s=sketch()\na=s.circle([0,0],1)\nb=s.circle([2.2,0],0.9)\nc=s.circle([1,1.8],1.1)\nd=s.circle([1,0.6],0.2)\ns.fix(a.center)\ns.level(a.center,b.center)\ns.equal(a,b,c)\ns.rad(a,1)\nfor p,q in [[a,b],[b,c],[c,a],[a,d],[b,d],[c,d]]: s.tangent(p,q)\nassert s.free==0\nassert near_to(d.r,2/sqrt(3)-1)\n"));
    // The large one around them, drawn as such, holds them.
    holds(&format!("{NEAR}s=sketch()\nw=s.circle([0,0],10)\na=s.circle([4,0],5.5)\ns.rad(w,10)\ns.fix(w.center)\ns.rad(a,3)\ns.level(w.center,a.center)\ns.tangent(w,a)\nassert s.free==0\nassert near_to(a.center.xy[0],7)\n"));
}

#[test]
fn every_rule_does_what_it_says() {
    holds(&format!("{NEAR}s=sketch()\nh=s.poly([10,1],[5,9],[-5,8],[-10,0],[-5,-9],[6,-9])\nc=s.circle([0,0],9,help=True)\ns.fix(c.center)\ns.dia(c,20)\nfor l in h: s.on(l.start,c)\ns.equal(h)\ns.on(h[0].start,X)\nassert s.free==0\nassert near_to(h[2].len,10)\nassert near_to(s.shape.area,150*sqrt(3))\n"));
    holds("s=sketch()\na,b,c,d=s.poly([-9,0],[11,0],[7,14],[-8,16])\ns.level(a,c)\ns.alike(d,b,Y)\ns.len(a,20)\ns.len(c,10)\ns.dist(a,c,15)\ns.on(a.start,X)\nassert s.free==0\nassert s.shape.area==225\nassert s.shape.box==[[-10,0,0],[10,15,0]]\n");
    holds(&format!("{NEAR}s=sketch()\na=s.line([0,0],[10,1])\nb=s.line(a.start,[8,6])\nc=s.line(a.end,b.end)\ns.fix(a.start)\ns.inline(X,a)\ns.len(a,10)\ns.angle(a,b,30)\ns.square(c,a)\nassert s.free==0\nassert near_to(c.len,10*tan(30))\nassert near_to(s.shape.area,50*tan(30))\n"));
    holds("s=sketch()\na,b,c,d=s.rect([-9,-9],[8,7])\ns.equal(a,b)\ns.len(a,16)\nm=s.point([1,1])\ns.middle(m,a)\ns.together(m,[0,0])\no=s.circle([1,8],3)\np=s.circle([1,8.5],2,help=True)\ns.concentric(o,p)\ns.dist(o.center,a,8)\ns.dist(b.start,o.center,8,along=X)\ns.rad(o,4)\ns.dia(p,4)\nassert s.free==0\nassert o.center.xy==[0,8]\nassert abs(s.shape.area-256+16*pi)<1e-7\n");
    holds(&format!("{NEAR}s=sketch()\na=s.arc([0,0],[5,4],[10,0])\nb=s.line(a.start,a.end)\ns.fix(b)\nm=s.point([5,3])\ns.middle(m,a)\ns.dist(m,b,2)\nassert s.free==0\nassert near_to(a.r,7.25)\nassert m.xy==[5,2]\n"));
    holds("s=sketch()\na=s.line([0,0],[10,1])\nb=s.line([1,5],[11,5.5],help=True)\ns.fix(a)\ns.parallel(a,b)\ns.dist(a,b,4)\ns.len(b,3)\ns.dist(a.start,b.start,5)\nassert s.free==0\nassert b.len==3\n");
}

/// Sizes far from the drawing turn nothing over.
#[test]
fn a_rough_drawing_is_enough() {
    for (w, h) in [(1, 1), (3, 200), (500, 2), (1000, 1000)] {
        holds(&format!("s=sketch()\na,b,c,d=s.rect([0,0],[30,20])\ns.fix(a.start)\ns.len(a,{w})\ns.len(b,{h})\no=s.circle([15,10],3)\ns.dist(o.center,a,{h}/2)\ns.dist(o.center,d,{w}/2)\ns.rad(o,{w}*{h}/({w}+{h})/4)\nassert s.free==0\nassert c.start.xy==[{w},{h}]\nassert abs(o.center.xy[0]-{w}/2)<1e-8\n"));
    }
}

#[test]
fn what_is_open_stays_and_is_said() {
    let r = run("s=sketch()\na,b,c,d=s.rect([0,0],[30,20])\ns.len(a,30)\nprint(s.free)\np=s.shape\ns.fix(a.start)\nq=s.shape\n");
    assert!(r.errors.is_empty(), "{:?}", r.errors);
    assert_eq!(r.warnings.len(), 2, "{:?}", r.warnings);
    assert!(r.warnings[0].msg.contains("in 3 ways, also as a whole"), "{:?}", r.warnings);
    assert!(r.warnings[1].msg.contains("in 1 way, such as the line of line 2"), "{:?}", r.warnings);
}

#[test]
fn mistakes_are_told_apart() {
    fails("s=sketch()\na,b,c,d=s.rect([0,0],[30,20])\ns.len(a,30)\ns.len(b,20)\ns.len(c,31)\np=s.shape\n", 5, "does not fit with those in lines 2, 3");
    fails("s=sketch()\na=s.line([0,0],[10,0])\nb=s.line(a.end,[10,10])\np=s.shape\n", 4, "open between");
    fails("s=sketch()\na=s.line([0,0],[10,0],help=True)\np=s.shape\n", 3, "no closed outline");
    fails("s=sketch()\ns.poly([0,0],[10,0],[0,10],[10,10])\ns.fix([0,0])\np=s.shape\n", 4, "away from the ends");
    fails("s=sketch()\nw=s.circle([0,0],10)\na=s.circle([4,0],5.5)\ns.fix(w)\ns.tangent(w,a)\ns.rad(a,3)\np=s.shape\n", 7, "what lines 2 and 3 draw meets");
    fails("s=sketch()\nt=sketch()\na=s.line([0,0],[10,0])\nt.level(a)\n", 4, "another sketch");
    fails("s=sketch()\nc=s.circle([0,0],5)\nd=s.circle([20,0],5)\ns.dist(c,d,30)\n", 4, "dist is ambiguous");
    fails("s=sketch()\nc=s.circle([1,0],5)\ns.fix([0,0])\n", 3, "nothing ends at [0,0]");
    assert_eq!(errors("s=sketch()\ns.circle([0,0],5)\nb=s.extrude(5)"), ["3: a sketch has no `.extrude` | take its shape first: s.shape.extrude(...)"]);
    // Only what a function gets can be a sketch or a body, and both have `on` and `dist`.
    holds("def f(s,l,p): s.on(p,l)\ndef g(b,c): return b.dist(c)\ns=sketch()\na,b,c=s.poly([0,0],[9,0],[4,7])\nf(s,X,a.start)\nassert s.free==5\nassert g(box(1,1,1),box(1,1,1).at(3,0,0))==2\n");
}

/// Rough places may look like rounded results. Sizes may not.
#[test]
fn rough_places_are_no_rounded_results() {
    holds("s=sketch()\na,b,c=s.poly([0.123,0.777],[14.142,1.414],[7.071,12.247])\ns.fix(a.start)\ns.level(a)\ns.len(a,14)\ns.equal(a,b,c)\np=s.shape\n");
    assert_eq!(run("s=sketch()\na=s.circle([0.123,0.777],3)\ns.fix(a.center)\ns.rad(a,14.142)\np=s.shape\n").warnings.len(), 1);
}
