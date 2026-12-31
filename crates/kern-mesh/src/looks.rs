//! What a screen needs of a mesh.
use crate::Mesh;
use kern_math::Vec3;
use rayon::prelude::*;

/// Places, the direction in which each of them looks, and the triangles between them. A corner looks to where the triangles around it do on
/// average, so that a round shape looks round; where they turn by more than `crease` (in radians) it stands there more than once, and the edge
/// between them is seen. The triangles come in the same order.
pub fn looks(m: &Mesh, crease: f64) -> (Vec<Vec3>, Vec<Vec3>, Vec<[u32; 3]>) {
    let up: Vec<Vec3> = (0..m.t.len()).into_par_iter().map(|t| m.across(t).normalized().unwrap_or(Vec3::ZERO)).collect();
    // all corners of the triangles, those of one point beside each other
    let mut first = vec![0u32; m.p.len() + 1];
    for c in m.t.iter().flatten() { first[*c as usize + 1] += 1; }
    for i in 0..m.p.len() { first[i + 1] += first[i]; }
    let mut at = first.clone();
    let mut all = vec![0u32; m.t.len() * 3];
    for (i, c) in m.t.iter().flatten().enumerate() { let a = &mut at[*c as usize]; all[*a as usize] = i as u32; *a += 1; }
    let least = crease.cos();
    // for each point the directions it looks to, and which of them each of its corners takes
    let ways: Vec<(Vec<Vec3>, Vec<u32>)> = (0..m.p.len()).into_par_iter().with_min_len(1024).map(|p| {
        let l = &all[first[p] as usize..first[p + 1] as usize];
        let n: Vec<(Vec3, f64)> = l.iter().map(|c| { let (t, k) = (*c as usize / 3, *c as usize % 3); let q = m.corners(t); let (a, b) = (q[(k + 1) % 3] - q[k], q[(k + 2) % 3] - q[k]); (up[t], a.cross(b).norm().atan2(a.dot(b))) }).collect();
        let sum = |f: &dyn Fn(usize) -> bool| n.iter().enumerate().filter(|(j, _)| f(*j)).fold(Vec3::ZERO, |s, (_, x)| s + x.0 * x.1).normalized();
        let mean = sum(&|_| true);
        // nearly always all of them go together
        if let Some(o) = mean && (n.len() > 64 || n.iter().all(|x| x.0 == Vec3::ZERO || x.0.dot(o) > (0.5 * crease).cos())) { return (vec![o], vec![0; l.len()]); }
        let (mut ways, mut sets, mut of) = (vec![], vec![], vec![]);
        for (x, _) in &n {
            let set = n.iter().enumerate().filter(|(_, y)| x.dot(y.0) >= least).fold(0u64, |s, (j, _)| s | 1 << (j % 64));
            let k = sets.iter().position(|s| *s == set).unwrap_or_else(|| { sets.push(set); ways.push(sum(&|j| set >> (j % 64) & 1 == 1).unwrap_or(if *x == Vec3::ZERO { Vec3::Z } else { *x })); sets.len() - 1 });
            of.push(k as u32);
        }
        (ways, of)
    }).collect();
    let (mut p, mut out, mut tri) = (Vec::with_capacity(m.p.len()), Vec::with_capacity(m.p.len()), vec![[0u32; 3]; m.t.len()]);
    for (i, (w, of)) in ways.into_iter().enumerate() {
        let n = p.len() as u32;
        for (c, k) in all[first[i] as usize..].iter().zip(&of) { tri[*c as usize / 3][*c as usize % 3] = n + k; }
        for o in w { p.push(m.p[i]); out.push(o); }
    }
    (p, out, tri)
}
