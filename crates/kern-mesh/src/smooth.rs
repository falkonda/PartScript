//! Takes the noise of a scan out, and leaves sharp edges and the size as they are.
use crate::check::edges;
use crate::near::{Off, off};
use crate::{Mesh, No, Res, Stop, go};
use kern_math::Vec3;
use rayon::prelude::*;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Smoothed { pub mesh: Mesh, pub off: Off }

/// `much` from 0 to 1. Edges that turn by more than `keep` (in radians) stay, and nothing moves farther than `most`.
///
/// After Taubin, "A signal processing approach to fair surface design" (1995): a step inward and one outward, so that it does not get smaller each
/// time. Both are the same length here: with a longer one outward, as he has it, a round shape grows by more than its noise. A neighbour counts as
/// much as the triangles between are wide, so uneven triangles do not slide along the skin.
pub fn smooth(m: &Mesh, much: f64, keep: f64, most: f64, stop: Stop<'_>) -> Res<Smoothed> {
    let start = m.joined();
    if start.is_empty() { return Err(No::why("There are no triangles in it")); }
    let n = start.p.len();
    let e = edges(&start);
    // which edges stay: rims, crowded ones, and sharp ones
    let across: Vec<Vec3> = (0..start.t.len()).into_par_iter().map(|t| start.across(t).normalized().unwrap_or(Vec3::ZERO)).collect();
    let mut l: Vec<(u32, u32, bool)> = vec![];
    for c in e.chunk_by(|x, y| (x.a, x.b) == (y.a, y.b)) { let sharp = c.len() != 2 || across[c[0].t as usize].dot(across[c[1].t as usize]) < keep.cos(); l.push((c[0].a, c[0].b, sharp)); l.push((c[0].b, c[0].a, sharp)); }
    l.par_sort_unstable();
    let mut from = vec![0usize; n + 1];
    for x in &l { from[x.0 as usize + 1] += 1; }
    for i in 0..n { from[i + 1] += from[i]; }
    // a point on one sharp edge that goes through moves along it only, one at a corner not at all
    let next: Vec<Vec<u32>> = (0..n).into_par_iter().map(|i| {
        let l = &l[from[i]..from[i + 1]];
        let s: Vec<u32> = l.iter().filter(|x| x.2).map(|x| x.1).collect();
        match s.len() { 0 => l.iter().map(|x| x.1).collect(), 2 => { let (a, b) = ((start.at(s[0]) - start.p[i]).normalized(), (start.at(s[1]) - start.p[i]).normalized()); if let (Some(a), Some(b)) = (a, b) && a.dot(b) < -keep.cos() { s } else { vec![] } } _ => vec![] }
    }).collect();
    let mut p = start.p.clone();
    let passes = (much.clamp(0.0, 1.0) * 40.0).round() as usize;
    let around: Vec<Vec<u32>> = { let mut v = vec![vec![]; n]; for (t, f) in start.t.iter().enumerate() { for c in f { v[*c as usize].push(t as u32); } } v };
    for pass in 0..passes {
        go(stop)?;
        for k in [0.6, -0.6] {
            let now = Mesh { p, t: vec![] };
            p = (0..n).into_par_iter().map(|i| {
                let o = now.p[i];
                let l = &next[i];
                if l.is_empty() { return o; }
                let (mut s, mut w) = (Vec3::ZERO, 0.0);
                if l.len() == 2 { for j in l { s = s + (now.at(*j) - o); w += 1.0; } }
                else {
                    for t in &around[i] {
                        let f = start.t[*t as usize];
                        let k = f.iter().position(|c| *c == i as u32).unwrap_or(0);
                        let (a, b) = (now.at(f[(k + 1) % 3]), now.at(f[(k + 2) % 3]));
                        // the cotangents of the angles at the other two corners, held between limits
                        let cot = |x: Vec3, y: Vec3, z: Vec3| { let (u, v) = (y - x, z - x); (u.dot(v) / u.cross(v).norm().max(1e-300)).clamp(0.05, 5.0) };
                        let (wa, wb) = (cot(b, a, o), cot(a, b, o));
                        s = s + (a - o) * wa + (b - o) * wb;
                        w += wa + wb;
                    }
                }
                if w <= 0.0 { return o; }
                let q = o + s * (k / w);
                let d = q - start.p[i];
                let far = d.norm();
                if far > most { start.p[i] + d * (most / far) } else { q }
            }).collect();
        }
        let _ = pass;
    }
    let mesh = Mesh { p, t: start.t.clone() };
    Ok(Smoothed { off: off(&start, &mesh), mesh })
}
