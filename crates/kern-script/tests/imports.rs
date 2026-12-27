//! Scripts that use what other scripts define.
mod common;
use common::*;
use kern_script::{Options, Recorder, Report, Runner, Solid, Talk, check, check_with, format, imports};

fn files(all: &[(&str, &str)]) -> Options {
    let mut opt = Options::default();
    for (n, t) in all { opt.inputs.insert(n.to_string(), t.as_bytes().into()); }
    opt
}

fn said(r: &Report<Solid>) -> String { r.to_string() }

const PARTS: &str = "wall=2\nSIZE=[4,5,6]\ndef knob(r,h=3*wall): return cylinder(r+wall,h)\ndemo=knob(1)\ndemo\nprint(\"demo\")\nexport(demo,\"demo.step\")\n";

#[test]
fn a_function_brings_its_surroundings() {
    let opt = files(&[("parts.kern", PARTS)]);
    // `wall` of the file counts in the function, also for the default of `h`, and `wall` here stays.
    let r = run_with("from parts import knob, SIZE as s\nwall=100\nk=knob(3)\nprint(k.box,wall,s[2])", &opt);
    assert_eq!(said(&r), "[[-5,-5,0],[5,5,6]] 100 6\n");
    assert!(r.exports.is_empty());
    assert_eq!(r.bodies.iter().map(|b| &*b.0).collect::<Vec<_>>(), ["k"]);
    // A default is not looked up among the variables of the caller.
    let r = run_with("from parts import knob\ndef f(wall): return knob(1).size[2]\nprint(f(50))", &opt);
    assert_eq!(said(&r), "6\n");
    // Handed on and called under another name.
    let r = run_with("from parts import (knob as k,)\nwall=9\ndef twice(f): return [f(1),f(2)]\nprint([b.size[0] for b in twice(k)])", &opt);
    assert_eq!(said(&r), "[6,8]\n");
}

#[test]
fn files_import_from_files() {
    let opt = files(&[("a.kern", "from b import two\nn=1\ndef three(): return two()+n"), ("b.kern", "n=2\ndef two(): return n"), ("c.kern", "from b import two\nfrom a import three\nfive=two()+three()")]);
    assert_eq!(said(&run_with("from c import five\nfrom a import three\nn=70\nprint(five,three(),n)", &opt)), "5 3 70\n");
    // Each runs once, whoever asks.
    assert_eq!(imports("from b import x\nfrom a import y\n"), ["b.kern", "a.kern"]);
}

#[test]
fn a_file_that_fails_is_named() {
    let bad = |file: &str, src: &str| said(&run_with(src, &files(&[("parts.kern", file)])));
    assert_eq!(bad("a=1\nb=bxo(1)\n", "from parts import a"), "parts.kern line 2: there is no function `bxo`\n  fix: did you mean `box`?\n");
    assert_eq!(bad("def f(r):\n return 1/r\n", "from parts import f\nx=1\ny=f(0)"), "parts.kern line 2: division by zero (called from line 3)\n  fix: check the divisor\n");
    assert_eq!(bad("a=1/0\nb=2", "from parts import a, b\nc=a+1\nprint(b)"), "2\nparts.kern line 1: division by zero\n  fix: check the divisor\n");
    assert_eq!(bad("knob=1\nring_big=2", "from parts import knbo\nx=1"), "line 1: parts.kern has no `knbo`\n  fix: did you mean `knob`?\n");
    assert_eq!(bad("knob=1\nring_big=2", "from parts import zzzzzz\nx=1"), "line 1: parts.kern has no `zzzzzz`\n  fix: it has knob, ring_big\n");
    assert_eq!(bad("if 1>2: k=1", "from parts import k\nx=k"), "line 1: parts.kern has no `k`\n  fix: it sets no names\n");
    assert_eq!(bad("a=1", "from other import a\nx=a"), "line 1: there is no script other.kern\n  fix: put other.kern beside this script\n");
    // Arguments are checked before anything runs.
    assert_eq!(bad("def f(r): return r", "from parts import f as g\nx=g()"), "line 2: `f` needs `r`\n  fix: usage: f(r)\n");
}

#[test]
fn a_circle_is_an_error() {
    let opt = files(&[("a.kern", "from b import y\nx=1"), ("b.kern", "from a import x\ny=1")]);
    assert_eq!(said(&run_with("from a import x", &opt)), "b.kern line 1: a.kern imports from this script, so this one cannot import from it\n  fix: move what both need into a third script\n");
    let opt = files(&[("a.kern", "from a import x\nx=1")]);
    assert!(said(&run_with("from a import x", &opt)).starts_with("a.kern line 1: "));
}

/// A trial body in the file costs nothing and its mistakes do not matter here.
#[test]
fn what_is_not_used_does_not_run() {
    let opt = files(&[("parts.kern", "def f(r): return box(r,r,r)\ntrial=f(1).fillet(9)")]);
    assert_eq!(said(&run_with("from parts import f\nb=f(2)", &opt)), "ok\n");
    assert!(!run_with("from parts import trial\nb=trial", &opt).ok());
}

#[test]
fn a_conversation_can_import() {
    let opt = files(&[("parts.kern", PARTS)]);
    let mut runner = Runner::new(Recorder::default());
    let mut talk = Talk::default();
    talk.send("from parts import knob\nk=knob(1)").unwrap();
    assert!(runner.go_on(&talk, &opt).ok());
    talk.ran(true);
    assert_eq!(talk.send("print(knob(2).size)").unwrap().as_deref(), Some("goes on from the script before"));
    let r = runner.go_on(&talk, &opt);
    assert_eq!((r.to_string(), r.output[0].0), ("[8,8,6]\n".into(), 1));
    talk.send("a=1\nknob(-9)").unwrap();
    assert!(runner.go_on(&talk, &opt).to_string().contains("(called from line 2)"));
}

#[test]
fn checking_without_the_files() {
    let src = "from parts import knob, SIZE\nb=knob(1,2,3)\nb.fillet(SIZE[0])\n";
    assert_eq!(check(src), []);
    let opt = files(&[("parts.kern", PARTS)]);
    assert_eq!(check_with(src, &opt.inputs).len(), 1);
    assert_eq!(format("from   parts import knob ,SIZE   as s\n").unwrap(), "from parts import knob,SIZE as s\n");
}
