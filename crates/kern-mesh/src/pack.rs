//! A mesh as few letters, to stand in a file of the program. What comes back is the same to the last digit.
use crate::Mesh;
use flate2::Compression;
use kern_math::Vec3;
use std::io::{Read, Write};

const LETTERS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
fn letters(b: &[u8]) -> String {
    let mut s = Vec::with_capacity(b.len().div_ceil(3) * 4);
    for c in b.chunks(3) { let v = u32::from(c[0]) << 16 | u32::from(*c.get(1).unwrap_or(&0)) << 8 | u32::from(*c.get(2).unwrap_or(&0)); for k in 0..4 { s.push(if k <= c.len() { LETTERS[(v >> (18 - 6 * k)) as usize & 63] } else { b'=' }); } }
    String::from_utf8(s).unwrap_or_default()
}
fn bytes(s: &str) -> Option<Vec<u8>> {
    let mut of = [255u8; 256];
    for (i, c) in LETTERS.iter().enumerate() { of[*c as usize] = i as u8; }
    let s = s.trim_end_matches('=').as_bytes();
    let mut out = Vec::with_capacity(s.len() / 4 * 3 + 3);
    for c in s.chunks(4) {
        if c.len() == 1 { return None; }
        let mut v = 0u32;
        for k in 0..4 { let x = c.get(k).map_or(0, |b| of[*b as usize]); if x == 255 { return None; } v = v << 6 | u32::from(x); }
        out.extend(&v.to_be_bytes()[1..c.len()]);
    }
    Some(out)
}

/// The numbers of the corners are written as steps from the one before, first all first bytes, then all second ones: so they pack well.
pub fn pack(m: &Mesh) -> String {
    let short = m.p.iter().all(|p| [p.x, p.y, p.z].iter().all(|v| f64::from(*v as f32).to_bits() == v.to_bits()));
    let mut b = vec![1u8, u8::from(short)];
    b.extend((m.p.len() as u32).to_le_bytes());
    b.extend((m.t.len() as u32).to_le_bytes());
    let wide = if short { 4 } else { 8 };
    let mut words: Vec<u64> = Vec::with_capacity(m.p.len() * 3);
    for get in [|p: &Vec3| p.x, |p: &Vec3| p.y, |p: &Vec3| p.z] {
        let mut last = 0u64;
        for p in &m.p { let v = if short { u64::from((get(p) as f32).to_bits()) } else { get(p).to_bits() }; words.push(v ^ last); last = v; }
    }
    for k in 0..wide { b.extend(words.iter().map(|w| (w >> (8 * k)) as u8)); }
    let mut last = [0i64; 3];
    let mut top = 0i64;
    for t in &m.t {
        // most corners are new ones or lie near those of the triangle before
        for k in 0..3 { let v = i64::from(t[k]); let d = if v == top { 0 } else { let d = v - last[k]; let z = if d < 0 { -2 * d - 1 } else { 2 * d }; z + 1 }; if v == top { top += 1; } last[k] = v; let mut d = d as u64; loop { let x = (d & 127) as u8; d >>= 7; if d == 0 { b.push(x); break; } b.push(x | 128); } }
    }
    let mut z = flate2::write::DeflateEncoder::new(vec![], Compression::new(5));
    // writing into the memory does not fail
    let _ = z.write_all(&b);
    letters(&z.finish().unwrap_or_default())
}
pub fn unpack(s: &str) -> Option<Mesh> {
    let mut b = vec![];
    flate2::read::DeflateDecoder::new(&bytes(s)?[..]).take(1 << 33).read_to_end(&mut b).ok()?;
    if b.first() != Some(&1) { return None; }
    let short = *b.get(1)? == 1;
    let word = |i: usize| b.get(i..i + 4).and_then(|c| c.try_into().ok()).map(u32::from_le_bytes);
    let (n, count) = (word(2)? as usize, word(6)? as usize);
    let wide = if short { 4 } else { 8 };
    let all = b.get(10..10 + n.checked_mul(3 * wide)?)?;
    let mut axes = [vec![0f64; n], vec![0f64; n], vec![0f64; n]];
    for (a, axis) in axes.iter_mut().enumerate() { let mut last = 0u64; for (i, v) in axis.iter_mut().enumerate() { let w = (0..wide).map(|k| u64::from(all[k * 3 * n + a * n + i]) << (8 * k)).sum::<u64>(); last ^= w; *v = if short { f64::from(f32::from_bits(last as u32)) } else { f64::from_bits(last) }; } }
    let p = (0..n).map(|i| Vec3::new(axes[0][i], axes[1][i], axes[2][i])).collect();
    let mut at = 10 + n * 3 * wide;
    let (mut last, mut top) = ([0i64; 3], 0i64);
    let mut t = Vec::with_capacity(count.min(b.len()));
    for _ in 0..count {
        let mut f = [0u32; 3];
        for k in 0..3 {
            let (mut d, mut s) = (0u64, 0);
            loop { let x = *b.get(at)?; at += 1; d |= u64::from(x & 127) << s; s += 7; if x < 128 { break; } if s > 42 { return None; } }
            let v = if d == 0 { top += 1; top - 1 } else { let z = d as i64 - 1; last[k] + if z % 2 == 1 { -(z + 1) / 2 } else { z / 2 } };
            // a new corner may also have been written as a step
            last[k] = v;
            if v < 0 || v >= n as i64 { return None; }
            f[k] = v as u32;
        }
        t.push(f);
    }
    Some(Mesh { p, t })
}
