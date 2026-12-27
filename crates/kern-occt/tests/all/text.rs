//! Text as bodies.
use crate::common::*;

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
