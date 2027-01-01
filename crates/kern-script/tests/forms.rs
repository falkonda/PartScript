//! Soft forms, shaped by words.
mod common;
use common::*;

/// What a script prints after it shaped `f`.
fn shaped(steps: &str, ask: &str) -> String { out(&format!("f=form(box(60,40,20),n=[3,2,1])\n{steps}\nprint({ask})")).join("\n") }

#[test]
fn each_step_makes_the_faces_that_it_says() {
    let faces = "f.faces().count";
    assert_eq!(shaped("", &format!("{faces},f.edges().count,f.points().count,f.size")), "22 44 24 [60,40,20]");
    for (steps, want) in [
        ("f.pull(5,near(20,10,20))", "26"), ("f.inset(2,near(20,10,20))", "26"), ("f.pull(5,top)", "32"), ("f.loop(Z)", "32"), ("f.loop(Z,parts=4)", "52"), ("f.loop(Z,at=0.2)", "32"),
        ("f.delete(top)", "16"), ("f.delete(top)\nf.fill()", "22"), ("f.finer()", "88"), ("f.finer()\nf.bridge(near(5,5,0),near(5,5,20),rings=0)", "90"), ("f.symmetric(X)\nf.pull(5,near(20,10,20))", "30"),
        ("f+=form(box(9,9,9)).at(0,0,50)", "28"), ("f.sharp(top)", "22"),
    ] { assert_eq!(shaped(steps, faces), want, "{steps}"); }
}

#[test]
fn both_sides_stay_alike() {
    for steps in ["f.pull([9,0,5],near(20,10,20))", "f.pull(4,near(20,10,20))\nf.pull([9,3,5],new)", "f.at([4,2,1],near(20,10,20))", "f.rotate(Y,20,near(20,10,20))", "f.scale(0.5,near(20,10,20))\nf.pull(2,new)"] {
        assert_eq!(shaped(&format!("f.symmetric(X)\n{steps}\nb=f.box"), "abs(b[0][0]+b[1][0])<1e-6,abs(f.points().center[0])<1e-6"), "True True", "{steps}");
    }
    assert_eq!(shaped("f.symmetric(X)\nf.symmetric(False)\nf.at([9,0,0],right)\nb=f.box", "b[1][0]>-b[0][0]+3"), "True");
}

#[test]
fn a_form_is_a_value() {
    assert_eq!(shaped("g=f\ng.pull(9,top)", "f.faces().count,g.faces().count"), "22 32");
    assert_eq!(shaped("g=f.pull(9,top)", "f.faces().count,g.faces().count"), "22 32");
    assert_eq!(shaped("def leg(f,x):\n f.pull([0,0,-9],near(x,10,0))\n return f\nfor x in [-20,20]: f=leg(f,x)", "f.faces().count"), "30");
    assert_eq!(shaped("t=f.faces(top)\nf.at([0,0,5],t)\nf.scale(0.5,t)", "t.count,f.faces(top).count"), "6 6");
}
