//! Text as bodies.
use crate::common::*;
use kern_occt::Occt;
use kern_script::{Options, Runner};

/// Every letter, raised on a plate and cut through it: what one gains, the other loses.
#[test]
fn letters_stand_on_a_plate_and_are_cut_from_it() {
    let rows = ["ABCDEFGHIJKLM", "NOPQRSTUVWXYZ", "abcdefghijklm", "nopqrstuvwxyz", "0123456789", "&@%#?!+-=/()", "ÄÖÜßéñçØåŁ°µ", "ΩΔλπЖДЯЩ"];
    let cases: Vec<String> = rows.iter().map(|r| format!("t=text(\"{r}\",6,gap=0.2)\na=box(120,20,2)+t.at(z=2).extrude(1)\nc=box(120,20,2)-t.extrude(2)\nprint(a.valid,c.valid,abs((a.volume-4800)*2+c.volume-4800)<1e-4)")).collect();
    all(&cases, |src| {
        let r = run(src);
        assert!(r.ok(), "{r}");
        assert_eq!(r.output[0].1, "True True True", "{r}");
    });
}

/// A plate goes out as a drawing and comes back as a body.
#[test]
fn drawings_come_back_as_bodies() {
    let src = "p=rect(60,40,r=5)-circle(3).at([-22,0])-gear(1,20)\nt=text(\"B8\",6).at(20,0)";
    let r = run(&format!("{src}\nexport([p,t],\"a.dxf\")\nexport([p,t],\"a.svg\")\nexport(p.on(XZ),\"up.dxf\")"));
    assert!(r.ok() && r.exports.len() == 3, "{r}");
    let mut opt = Options::default();
    for e in &r.exports { opt.inputs.insert(e.name.clone(), e.bytes.clone().into()); }
    for name in ["a.dxf", "a.svg"] {
        let r = Runner::new(Occt).run(&format!("{src}\na=load(\"{name}\",layer=\"p\").extrude(2)\nb=p.extrude(2)\nc=union(t.extrude(1))\nd=union(load(\"{name}\",layer=\"t\").extrude(1))\nprint(a.valid,abs(a.volume/b.volume-1)<1e-4,abs(c.volume/d.volume-1)<1e-6,dist(a.center,b.center)<1e-4)"), &opt);
        assert!(r.ok(), "{name}: {r}");
        assert_eq!(r.output[0].1, "True True True True", "{name}: {r}");
    }
}
