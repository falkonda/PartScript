//! Meshes as files.
use crate::Mesh;
use std::fmt::Write as _;

/// The usual binary kind, with short numbers.
pub fn stl(l: &[&Mesh]) -> Vec<u8> {
    let count: usize = l.iter().map(|m| m.t.len()).sum();
    let mut b = Vec::with_capacity(84 + 50 * count);
    b.extend([0u8; 80]);
    b.extend((count as u32).to_le_bytes());
    for m in l { for t in 0..m.t.len() {
        let n = m.across(t).normalized().unwrap_or(kern_math::Vec3::ZERO);
        for v in [n].iter().chain(&m.corners(t)) { for x in [v.x, v.y, v.z] { b.extend((x as f32).to_le_bytes()); } }
        b.extend([0, 0]);
    } }
    b
}
pub fn obj(l: &[(&str, &Mesh)]) -> Vec<u8> {
    let mut s = String::new();
    let mut from = 1;
    for (name, m) in l {
        let _ = writeln!(s, "o {}", if name.trim().is_empty() { "mesh" } else { name.trim() });
        for p in &m.p { let _ = writeln!(s, "v {} {} {}", p.x, p.y, p.z); }
        for t in &m.t { let _ = writeln!(s, "f {} {} {}", t[0] + from, t[1] + from, t[2] + from); }
        from += m.p.len() as u32;
    }
    s.into_bytes()
}
pub fn ply(m: &Mesh) -> Vec<u8> {
    let mut b = format!("ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty double x\nproperty double y\nproperty double z\nelement face {}\nproperty list uchar int vertex_indices\nend_header\n", m.p.len(), m.t.len()).into_bytes();
    for p in &m.p { for v in [p.x, p.y, p.z] { b.extend(v.to_le_bytes()); } }
    for t in &m.t { b.push(3); for c in t { b.extend(c.to_le_bytes()); } }
    b
}
