//! What one sees lies on the soft surface, and follows the hand.
use kern_form::Cage;
use kern_form::cage::Way;
use kern_form::view::{View, fineness};
use kern_math::Vec3;
use std::time::Instant;

fn check(c: &Cage, per: usize) {
    let n = c.check().unwrap();
    let v = View::new(&n, &c.points, per).unwrap();
    let s = v.show(&c.points);
    assert_eq!(v.lines.len(), n.edges.len());
    let q = |i: u32| s.at[i as usize];
    // The triangles look the way the surface does.
    for t in &v.tris { let m = (q(t[1]) - q(t[0])).cross(q(t[2]) - q(t[0])); assert!(m.dot(s.normal[t[0] as usize]) > 0.0 || m.norm() < 1e-6, "{t:?}"); }
    // Lines go on without a gap, from near the one point of the edge to near the other.
    let land = c.landed().unwrap();
    for (e, l) in &v.lines {
        assert_eq!(l.len(), per + 1);
        for w in l.windows(2) { assert!(q(w[0]).dist(q(w[1])) < 3.0 * q(l[0]).dist(q(l[l.len() / 2])).max(1.0)); }
        assert!(q(l[0]).dist(land[e.0 as usize]) < 0.05 && q(l[l.len() - 1]).dist(land[e.1 as usize]) < 0.05, "{e:?}");
    }
    // Moving a few points gives the same as all from new.
    let (mut p, mut a) = (c.points.clone(), s.clone());
    p[0] += Vec3::new(1.0, 2.0, 3.0);
    let moved = v.follow(&p, &[0], &mut a);
    let b = v.show(&p);
    assert!(a.at.iter().zip(&b.at).all(|(a, b)| a.dist(*b) < 1e-12) && a.normal.iter().zip(&b.normal).all(|(a, b)| a.dist(*b) < 1e-9));
    assert!(!moved.is_empty() && moved.len() < v.corners() + 1);
}

#[test]
fn lies_on_the_surface() {
    check(&Cage::block(Vec3::new(40.0, 30.0, 20.0), [1, 1, 1]).unwrap(), 8);
    check(&Cage::ball(40.0, 3).unwrap(), 4);
    check(&Cage::ring(60.0, 20.0, 8, 4).unwrap(), 8);
    let mut c = Cage::tube(20.0, 60.0, 8, 3).unwrap();
    c.pull(&[3], Way::Out(12.0)).unwrap();
    check(&c, 8);
    c.delete_faces(&[3]).unwrap();
    check(&c, 8);
    c.sharpen(&[c.edges()[4]], 1.0).unwrap();
    let e = c.edges()[9];
    c.delete_edges(&[e]).unwrap();
    check(&c, 8);
}

/// 2,000 faces, a third of them pulled out so that hardly any point is an ordinary one.
#[test]
fn two_thousand_faces() {
    let mut c = Cage::ball(200.0, 13).unwrap();
    let f: Vec<usize> = (0..c.faces.len()).step_by(3).collect();
    c.pull(&f[..246], Way::Out(4.0)).unwrap_or_default();
    println!("{} faces, {} points", c.faces.len(), c.points.len());
    let t = Instant::now();
    let n = c.check().unwrap();
    println!("check {:?}", t.elapsed());
    let t = Instant::now();
    let s = kern_form::skin::skin(&n, &c.points, 0.02).unwrap();
    println!("skin {:?}, {} patches", t.elapsed(), s.patches.len());
    let t = Instant::now();
    let v = View::new(&n, &c.points, fineness(c.faces.len())).unwrap();
    println!("view {:?}, {} corners, {} triangles", t.elapsed(), v.corners(), v.tris.len());
    let t = Instant::now();
    let mut a = v.show(&c.points);
    let all = t.elapsed();
    let mut p = c.points.clone();
    let half: Vec<u32> = (0..p.len() as u32 / 2).collect();
    for i in &half { p[*i as usize] += Vec3::X; }
    let t = Instant::now();
    v.follow(&p, &half, &mut a);
    let many = t.elapsed();
    let t = Instant::now();
    let k = v.follow(&p, &[7, 8, 9, 10], &mut a);
    println!("all {all:?}, half {many:?}, one face {:?} for {} corners", t.elapsed(), k.len());
    assert!(all.as_secs_f64() < 0.1);
}
