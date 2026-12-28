//! A GLB file, the binary kind of glTF 2.0, for Blender, web pages and games: named parts in the colours of the picture.
use super::mesh::Mesh;
use super::picture::PAINT;
use super::print::Thing;
use kern_math::Vec3;
use std::collections::HashMap;
use std::fmt::Write;

/// Facets that meet at less than this angle belong to one round surface: 30 degrees. Its cosine.
const CREASE: f64 = 0.866_025_403_784_438_6;

/// Points with the direction of the surface there, and three of them for each triangle.
#[derive(Default)]
struct Skin { points: Vec<(Vec3, Vec3)>, corners: Vec<u32> }

impl Skin {
    fn add(&mut self, m: &Mesh) {
        let flat: Vec<Vec3> = m.triangles.iter().map(|t| m.normal(*t).normalized().unwrap_or(Vec3::ZERO)).collect();
        let mut around: Vec<Vec<(usize, f64)>> = vec![vec![]; m.points.len()];
        for (i, t) in m.triangles.iter().enumerate() {
            let p = m.corners(*t);
            // By its angle, so that it does not matter how a face was divided.
            for k in 0..3 { let (a, b) = (p[(k + 1) % 3] - p[k], p[(k + 2) % 3] - p[k]); around[t[k] as usize].push((i, a.cross(b).norm().atan2(a.dot(b)))); }
        }
        let mut known: HashMap<(u32, [u64; 3]), u32> = HashMap::new();
        for (i, t) in m.triangles.iter().enumerate() {
            for p in t {
                let sum = around[*p as usize].iter().filter(|(j, _)| flat[*j].dot(flat[i]) > CREASE).fold(Vec3::ZERO, |s, (j, w)| s + flat[*j] * *w);
                let n = sum.normalized().unwrap_or(if flat[i] == Vec3::ZERO { Vec3::Z } else { flat[i] });
                let at = *known.entry((*p, [n.x, n.y, n.z].map(f64::to_bits))).or_insert_with(|| { self.points.push((m.points[*p as usize], n)); self.points.len() as u32 - 1 });
                self.corners.push(at);
            }
        }
    }
}

/// Up is y here, not z.
fn turned(v: Vec3) -> [f32; 3] { [v.x, v.z, -v.y].map(|x| x as f32 + 0.0) }

/// Colours are given as amounts of light.
fn light(c: f64) -> f64 { let c = c / 255.0; if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) } }

fn quoted(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() { match c { '"' | '\\' => { out.push('\\'); out.push(c); } c if c < ' ' => { let _ = write!(out, "\\u{:04x}", c as u32); } c => out.push(c) } }
    out + "\""
}

/// `None` if the file would be too large for the format.
pub fn glb(all: &[Thing<'_>]) -> Option<Vec<u8>> {
    let mut data: Vec<u8> = vec![];
    let [mut nodes, mut meshes, mut paints, mut views, mut lists] = [const { Vec::<String>::new() }; 5];
    for (i, t) in all.iter().enumerate() {
        let mut s = Skin::default();
        t.meshes.iter().for_each(|m| s.add(m));
        // Numbers of 4 bytes only, so everything lies at a multiple of 4.
        let mut put = |bytes: Vec<u8>, target: u32| { views.push(format!(r#"{{"buffer":0,"byteOffset":{},"byteLength":{},"target":{target}}}"#, data.len(), bytes.len())); data.extend(bytes); views.len() - 1 };
        // The file counts in metres.
        let at: Vec<[f32; 3]> = s.points.iter().map(|p| turned(p.0 * 1e-3)).collect();
        let to: Vec<[f32; 3]> = s.points.iter().map(|p| turned(p.1)).collect();
        let bytes = |v: &[[f32; 3]]| v.iter().flatten().flat_map(|x| x.to_le_bytes()).collect::<Vec<u8>>();
        let (a, b, c) = (put(bytes(&at), 34962), put(bytes(&to), 34962), put(s.corners.iter().flat_map(|x| x.to_le_bytes()).collect(), 34963));
        let end = |f: fn(f32, f32) -> f32| { let e = at.iter().copied().reduce(|a, b| [f(a[0], b[0]), f(a[1], b[1]), f(a[2], b[2])]).unwrap_or_default(); format!("[{},{},{}]", e[0], e[1], e[2]) };
        let first = lists.len();
        lists.push(format!(r#"{{"bufferView":{a},"componentType":5126,"count":{},"type":"VEC3","min":{},"max":{}}}"#, at.len(), end(f32::min), end(f32::max)));
        lists.push(format!(r#"{{"bufferView":{b},"componentType":5126,"count":{},"type":"VEC3"}}"#, to.len()));
        lists.push(format!(r#"{{"bufferView":{c},"componentType":5125,"count":{},"type":"SCALAR"}}"#, s.corners.len()));
        let name = quoted(t.name);
        nodes.push(format!(r#"{{"name":{name},"mesh":{i}}}"#));
        meshes.push(format!(r#"{{"name":{name},"primitives":[{{"attributes":{{"POSITION":{first},"NORMAL":{}}},"indices":{},"material":{i}}}]}}"#, first + 1, first + 2));
        let [r, g, b] = PAINT[i % PAINT.len()].map(light);
        paints.push(format!(r#"{{"name":{name},"doubleSided":{},"pbrMetallicRoughness":{{"baseColorFactor":[{r:.4},{g:.4},{b:.4},1],"metallicFactor":0,"roughnessFactor":0.6}}}}"#, t.open));
    }
    let list: Vec<String> = (0..all.len()).map(|i| i.to_string()).collect();
    let mut json = format!(r#"{{"asset":{{"version":"2.0","generator":"kern"}},"scene":0,"scenes":[{{"nodes":[{}]}}],"nodes":[{}],"meshes":[{}],"materials":[{}],"accessors":[{}],"bufferViews":[{}],"buffers":[{{"byteLength":{}}}]}}"#,
        list.join(","), nodes.join(","), meshes.join(","), paints.join(","), lists.join(","), views.join(","), data.len());
    while !json.len().is_multiple_of(4) { json.push(' '); }
    let size = |n: usize| u32::try_from(n).ok().map(u32::to_le_bytes);
    let mut out = b"glTF\x02\0\0\0".to_vec();
    out.extend(size(28 + json.len() + data.len())?);
    out.extend(size(json.len())?);
    out.extend(b"JSON");
    out.extend(json.as_bytes());
    out.extend(size(data.len())?);
    out.extend(b"BIN\0");
    out.extend(data);
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edges_stay_sharp_and_round_faces_smooth() {
        // A block has three directions at each corner.
        let p = |i: u32| Vec3::new(f64::from(i & 1), f64::from(i >> 1 & 1), f64::from(i >> 2));
        let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        let block = Mesh { points: (0..8).map(p).collect(), triangles: quads.iter().flat_map(|[a, b, c, d]| [[*a, *b, *c], [*a, *c, *d]]).collect() };
        let mut s = Skin::default();
        s.add(&block);
        assert_eq!((s.points.len(), s.corners.len()), (24, 36));
        // Three strips of a round wall, 10 degrees apart: inside of it each point has one direction, halfway between.
        let at = |i: u32| { let (y, x) = f64::from(i / 2 * 10).to_radians().sin_cos(); Vec3::new(x, y, f64::from(i % 2)) };
        let wall = Mesh { points: (0..8).map(at).collect(), triangles: (0..3).flat_map(|i| [[2 * i, 2 * i + 2, 2 * i + 3], [2 * i, 2 * i + 3, 2 * i + 1]]).collect() };
        let mut s = Skin::default();
        s.add(&wall);
        assert_eq!(s.points.len(), 8);
        for (p, n) in s.points.iter().filter(|(p, _)| p.y > 0.1 && p.y < 0.4) { assert!(n.dist(Vec3::new(p.x, p.y, 0.0)) < 1e-9, "{p:?} {n:?}"); }
    }

    #[test]
    fn a_file_is_laid_out_as_the_format_wants() {
        let tip = Mesh { points: vec![Vec3::ZERO, Vec3::new(1000.0, 0.0, 0.0), Vec3::new(0.0, 2000.0, 0.0), Vec3::new(0.0, 0.0, 3000.0)], triangles: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]] };
        let f = glb(&[Thing { name: "a\"b", open: false, meshes: vec![tip] }]).unwrap();
        let word = |at: usize| u32::from_le_bytes(f[at..at + 4].try_into().unwrap()) as usize;
        assert_eq!((&f[..4], word(4), word(8), &f[16..20]), (&b"glTF"[..], 2, f.len(), &b"JSON"[..]));
        let end = 20 + word(12);
        assert_eq!((end % 4, &f[end + 4..end + 8], end + 8 + word(end)), (0, &b"BIN\0"[..], f.len()));
        let text = std::str::from_utf8(&f[20..end]).unwrap();
        // 4 triangles with sharp edges: 12 points of 24 bytes, 12 numbers. Metres, and y is up.
        for want in [r#""name":"a\"b""#, r#""count":12,"type":"VEC3","min":[0,0,-2],"max":[1,3,0]"#, r#""buffers":[{"byteLength":336}]"#] { assert!(text.contains(want), "{want}\n{text}"); }
    }
}
