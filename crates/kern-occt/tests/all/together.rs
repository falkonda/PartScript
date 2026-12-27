//! Parts put together by their faces.
use crate::common::*;

#[test]
fn parts_lie_face_to_face() {
    let cases = [
        // Only moved, though its bottom is not at z=0.
        ("print(box(10,6,4).at(3,3,7).on(b,top,by=bottom).box)", "[[-5,-3,10],[5,3,14]]"),
        ("print(box(10,6,4).on(b,top,by=bottom,gap=0.5).box)", "[[-5,-3,10.5],[5,3,14.5]]"),
        ("print(box(10,6,4).on(b,right,by=left).box)", "[[20,-3,3],[30,3,7]]"),
        // Its top comes to lie on the top.
        ("c=cone(4,2,6).on(b,top,by=top)\nprint(c.box,c.faces(top).count)", "[[-4,-4,10],[4,4,16]] 1"),
        ("print(box(2,2,4).on(b,gap=-1).box)", "[[-1,-1,9],[1,1,13]]"),
        ("print([box(2,2,4),box(4,4,1)][1].on(b.faces(right),by=top).box)", "[[20,-2,3],[21,2,7]]"),
        ("print(rect(2,2).on(b,top,gap=2).extrude(1).box)", "[[-1,-1,12],[1,1,13]]"),
    ];
    all(&cases, |(src, want)| { let r = run(&format!("b=box(40,30,10)\n{src}")); assert!(r.ok() && r.output[0].1 == *want, "{src}: {r}"); });
}

#[test]
fn a_hole_takes_a_part_at_its_mouth() {
    let cases = [
        ("b.hole(4,at=grid(2,2,20))\np=cylinder(1,3).on(b,concave)\nprint(p.solids,p.box)", "4 [[-11,-11,10],[11,11,13]]"),
        ("b.hole(4)\nprint(circle(1).on(b,concave).extrude(2).box)", "[[-1,-1,10],[1,1,12]]"),
        // A blind hole from below, and one at an angle.
        ("b.hole(4,depth=5,on=bottom)\nprint(cylinder(1,3).on(b,round).box)", "[[-1,-1,-3],[1,1,0]]"),
        ("b.hole(4,on=right,depth=5)\nc=b.rotate(Y,30)\nprint(dist(cylinder(1,3).on(c,round),cylinder(1,3).on(b,round).rotate(Y,30)),cylinder(1,3).on(c,round).volume)", "0 9.42478"),
        // The step of a counterbore, its rim, and the wide end of a countersink.
        ("b.hole(4,cbore=[8,3])\nprint(cylinder(1,1).on(b,round,d=4).box,cylinder(1,1).on(b,round,d=8).box)", "[[-1,-1,7],[1,1,8]] [[-1,-1,10],[1,1,11]]"),
        ("b.hole(4,csink=[8,90])\nprint(cylinder(1,1).on(b,cone).box)", "[[-1,-1,10],[1,1,11]]"),
        // The free end of a pin.
        ("b+=cylinder(3,5).at(z=10)\nprint(cylinder(1,1).on(b,round).box)", "[[-1,-1,15],[1,1,16]]"),
    ];
    all(&cases, |(src, want)| { let r = run(&format!("b=box(40,30,10)\n{src}")); assert!(r.ok() && r.output[0].1 == *want, "{src}: {r}"); });
}

#[test]
fn what_does_not_fit_is_explained() {
    let cases = [
        ("b.hole(4,cbore=[8,3])\ncylinder(1,1).on(b,round)", "around the same axis"),
        ("b.fillet(2,Z)\ncylinder(1,1).on(b,round)", "no round end that is open"),
        ("b.hole(4)\ncylinder(1,1).on(b,round or top)", "other faces too"),
        ("cylinder(1,1).on(b,top,by=round)", "by= is a curved face"),
        ("cylinder(1,1).on(XZ,by=top)", "by= needs a body"),
        ("b.hole(4,at=[[-10,0],[10,0]])\ncircle(1).on(b,concave)", "matches 2 holes"),
        ("circle(1).on(b,by=top)", "by= is for bodies"),
    ];
    all(&cases, |(src, want)| { let r = run(&format!("b=box(40,30,10)\n{src}")); assert!(!r.ok() && r.to_string().contains(want), "{src}: {r}"); });
}
