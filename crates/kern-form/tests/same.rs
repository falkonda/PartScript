//! Our subdivision against another one, `subdiv-kernels`, whose tests compare it with OpenSubdiv.
use kern_form::Net;
use kern_math::Vec3;
use subdiv_kernels::{Refiner, Scheme, SchemeOptions, UniformRefine, topology::Mesh};

fn cube() -> (Vec<Vec3>, Vec<Vec<u32>>) {
    let p = (0..8).map(|i| Vec3::new(f64::from(i & 1), f64::from(i >> 1 & 1), f64::from(i >> 2 & 1))).collect();
    (p, vec![vec![0, 2, 3, 1], vec![4, 5, 7, 6], vec![0, 1, 5, 4], vec![2, 6, 7, 3], vec![0, 4, 6, 2], vec![1, 3, 7, 5]])
}

fn both(p: &[Vec3], faces: &[Vec<u32>], sharp: &[(u32, u32, f64)], pinned: &[(u32, f64)], levels: u8) -> f64 {
    let mut n = Net::new(p.len(), faces, sharp, pinned).unwrap();
    let m = Mesh { vertex_count: p.len() as u32, face_vertex_counts: faces.iter().map(|f| f.len() as u32).collect(), face_vertex_indices: faces.concat(), edge_vertices: n.edges.clone(), edge_creases: n.sharp.iter().map(|s| s.min(10.0) as f32).collect(), vertex_corners: n.pinned.iter().map(|s| s.min(10.0) as f32).collect() };
    let r = Refiner::new(m, Scheme::CatmullClark, SchemeOptions::default()).unwrap().refine_uniform(&UniformRefine::from(std::num::NonZeroU8::new(levels).unwrap())).unwrap();
    let theirs = r.interpolate(&p.iter().map(|p| [p.x, p.y, p.z]).collect::<Vec<[f64; 3]>>());
    let mut ours = p.to_vec();
    for _ in 0..levels { let (f, w) = n.finer(); ours = w.apply(&ours); n = f; }
    assert_eq!(ours.len(), theirs.len());
    // The order of the points may differ, so each looks for its nearest.
    ours.iter().map(|a| theirs.iter().map(|b| a.dist(Vec3::new(b[0], b[1], b[2]))).fold(f64::MAX, f64::min)).fold(0.0, f64::max)
}

#[test]
fn same_as_others() {
    let (p, f) = cube();
    for (s, c) in [(vec![], vec![]), (vec![(4, 5, 10.0), (5, 7, 10.0), (7, 6, 10.0), (6, 4, 10.0)], vec![]), (vec![(0, 1, 1.5), (1, 3, 0.5)], vec![]), (vec![(0, 1, 10.0)], vec![(7, 10.0)]), (vec![(0, 1, 2.3), (1, 3, 0.7), (1, 5, 1.0)], vec![(6, 1.4)])] {
        let d = both(&p, &f, &s, &c, 3);
        assert!(d < 2e-6, "{s:?} {c:?}: {d:e}");
    }
    let tet = [Vec3::new(0., 0., 0.), Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)];
    assert!(both(&tet, &[vec![0, 2, 1], vec![0, 1, 3], vec![1, 2, 3], vec![2, 0, 3]], &[(0, 1, 1.2)], &[], 3) < 2e-6);
}
