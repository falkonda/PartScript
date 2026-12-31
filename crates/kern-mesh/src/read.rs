//! STL, OBJ, PLY and 3MF, as other programs write them: also with a wrong count, a wrong head, or an end that is missing.
use crate::Mesh;
use kern_math::Vec3;
use std::collections::HashMap;
use std::io::Read as _;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind { Stl, Obj, Ply, ThreeMf }
impl Kind {
    /// By the end of the name of a file.
    pub fn of(end: &str) -> Option<Self> { match end.to_ascii_lowercase().as_str() { "stl" => Some(Self::Stl), "obj" => Some(Self::Obj), "ply" => Some(Self::Ply), "3mf" => Some(Self::ThreeMf), _ => None } }
    /// By what is in it, if it is one of them.
    pub fn guess(b: &[u8]) -> Option<Self> {
        let s = b.trim_ascii_start();
        let says = |w: &str| s.len() >= w.len() && s[..w.len()].eq_ignore_ascii_case(w.as_bytes());
        if b.starts_with(b"PK\x03\x04") { return Some(Self::ThreeMf); }
        if says("ply") && s.get(3).is_some_and(u8::is_ascii_whitespace) { return Some(Self::Ply); }
        if says("ISO-10303") { return None; }
        if let Some(c) = b.get(80..84).and_then(|c| c.try_into().ok()) && 84 + 50 * u32::from_le_bytes(c) as usize == b.len() { return Some(Self::Stl); }
        if says("solid") { return Some(Self::Stl); }
        // an OBJ has no head, but soon a corner
        let text = &b[..b.len().min(1 << 16)];
        if text.contains(&0) { return (b.len() > 134).then_some(Self::Stl); }
        text.split(|c| *c == b'\n').any(|l| { let mut w = l.split(u8::is_ascii_whitespace).filter(|w| !w.is_empty()); w.next() == Some(b"v") && w.take(3).filter(|w| std::str::from_utf8(w).is_ok_and(|w| w.parse::<f64>().is_ok())).count() == 3 }).then_some(Self::Obj)
    }
}
/// What a number in a file may stand for, in millimetres.
pub const UNITS: [(&str, f64); 4] = [("mm", 1.0), ("cm", 10.0), ("m", 1000.0), ("inch", 25.4)];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Thing { pub name: String, pub color: Option<[u8; 3]>, pub mesh: Mesh }
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Read { pub things: Vec<Thing>, /** What one unit is in millimetres, if the file says so. */ pub unit: Option<f64> }
impl Read {
    /// All of it as one mesh in millimetres. Without a unit in the file `usual` counts.
    pub fn whole(&self, usual: f64) -> Mesh { let k = self.unit.unwrap_or(usual); let m = Mesh::together(self.things.iter().map(|t| &t.mesh)); if k == 1.0 { m } else { m.scaled(Vec3::ZERO, Vec3::new(k, k, k)) } }
}

/// More than this no computer here can work on.
const MOST: usize = 100_000_000;

pub fn read(kind: Kind, b: &[u8]) -> Result<Read, String> {
    let r = match kind { Kind::Stl => stl(b), Kind::Obj => obj(b), Kind::Ply => ply(b), Kind::ThreeMf => three_mf(b) }?;
    let things: Vec<Thing> = r.things.into_iter().map(|t| { let n = t.mesh.p.len(); let ok: Vec<bool> = t.mesh.p.iter().map(|p| p.is_finite()).collect(); let mut m = t.mesh; m.t.retain(|t| t.iter().all(|c| (*c as usize) < n && ok[*c as usize])); Thing { mesh: m.joined(), ..t } }).filter(|t| !t.mesh.is_empty()).collect();
    if things.is_empty() { return Err("there are no triangles in it".into()); }
    Ok(Read { things, ..r })
}

fn stl(b: &[u8]) -> Result<Read, String> {
    let count = b.get(80..84).and_then(|c| c.try_into().ok()).map_or(0, u32::from_le_bytes) as usize;
    let words = b.trim_ascii_start().len() >= 5 && b.trim_ascii_start()[..5].eq_ignore_ascii_case(b"solid") && b[..b.len().min(2000)].windows(5).any(|w| w.eq_ignore_ascii_case(b"facet"));
    let mut m = Mesh::default();
    if words && b.len() != 84 + 50 * count {
        // each loop is a face, usually of three corners
        let mut it = b.split(|c| c.is_ascii_whitespace()).filter(|w| !w.is_empty());
        let mut face: Vec<u32> = vec![];
        let mut name = String::new();
        let mut first = true;
        while let Some(w) = it.next() {
            if first { first = false; name = b.trim_ascii_start()[5..].split(|c| *c == b'\n' || *c == b'\r').next().map(|n| String::from_utf8_lossy(n).trim().to_string()).unwrap_or_default(); }
            if w.eq_ignore_ascii_case(b"vertex") {
                let mut n = || it.next().and_then(number);
                let (Some(x), Some(y), Some(z)) = (n(), n(), n()) else { continue };
                face.push(m.p.len() as u32); m.p.push(Vec3::new(x, y, z));
            } else if w.eq_ignore_ascii_case(b"endloop") { for k in 1..face.len().max(1) - 1 { m.t.push([face[0], face[k], face[k + 1]]); } face.clear(); }
        }
        return Ok(Read { things: vec![Thing { name: name.split_whitespace().next().unwrap_or_default().to_string(), color: None, mesh: m }], unit: None });
    }
    if b.len() < 134 { return Err("it is no STL file, or it is empty".into()); }
    // the count is wrong in some files, what is there counts
    for c in b[84..].chunks_exact(50).take(MOST) {
        let n = m.p.len() as u32;
        for k in 0..3 { let v = |i: usize| f64::from(f32::from_le_bytes([c[12 + 12 * k + 4 * i], c[13 + 12 * k + 4 * i], c[14 + 12 * k + 4 * i], c[15 + 12 * k + 4 * i]])); m.p.push(Vec3::new(v(0), v(1), v(2))); }
        m.t.push([n, n + 1, n + 2]);
    }
    Ok(Read { things: vec![Thing { mesh: m, ..Thing::default() }], unit: None })
}
fn number(w: &[u8]) -> Option<f64> { std::str::from_utf8(w).ok()?.trim_end_matches(',').parse().ok() }

/// Corners of a flat face with more than three of them, cut into triangles. A hollow outline is cut where it can be.
fn faces(m: &mut Mesh, f: &[u32]) {
    if f.len() == 3 { m.t.push([f[0], f[1], f[2]]); return; }
    if f.len() < 3 || f.iter().any(|c| *c as usize >= m.p.len()) { return; }
    let o = m.at(f[0]);
    let n = (1..f.len() - 1).fold(Vec3::ZERO, |s, k| s + (m.at(f[k]) - o).cross(m.at(f[k + 1]) - o));
    let mut l = f.to_vec();
    while l.len() > 3 {
        let k = l.len();
        let ear = (0..k).find(|i| {
            let (a, b, c) = (m.at(l[(i + k - 1) % k]), m.at(l[*i]), m.at(l[(i + 1) % k]));
            if (b - a).cross(c - b).dot(n) <= 0.0 { return false; }
            !(0..k).filter(|j| *j != *i && *j != (i + 1) % k && *j != (i + k - 1) % k).any(|j| { let p = m.at(l[j]); [(a, b), (b, c), (c, a)].iter().all(|(x, y)| (*y - *x).cross(p - *x).dot(n) >= 0.0) })
        }).unwrap_or(1);
        m.t.push([l[(ear + k - 1) % k], l[ear], l[(ear + 1) % k]]);
        l.remove(ear);
    }
    m.t.push([l[0], l[1], l[2]]);
}

fn obj(b: &[u8]) -> Result<Read, String> {
    let text = String::from_utf8_lossy(b);
    let mut p: Vec<Vec3> = vec![];
    let mut parts: Vec<(String, Vec<Vec<u32>>)> = vec![(String::new(), vec![])];
    let mut had = String::new();
    for line in text.lines() {
        // a line that goes on in the next one
        if let Some(l) = line.trim_end().strip_suffix('\\') { had.push_str(l); had.push(' '); continue; }
        let whole; let line = if had.is_empty() { line } else { whole = std::mem::take(&mut had) + line; &whole };
        let mut w = line.split_whitespace();
        match w.next() {
            Some("v") => { let v: Vec<f64> = w.take(3).filter_map(|x| x.parse().ok()).collect(); p.push(if let [x, y, z] = v[..] { Vec3::new(x, y, z) } else { Vec3::new(f64::NAN, 0.0, 0.0) }); }
            Some("f") => {
                let f: Option<Vec<u32>> = w.take_while(|x| !x.starts_with('#')).map(|x| { let i: i64 = x.split('/').next()?.parse().ok()?; let i = if i < 0 { p.len() as i64 + i } else { i - 1 }; u32::try_from(i).ok() }).collect();
                if let (Some(f), Some(l)) = (f, parts.last_mut()) { l.1.push(f); }
            }
            Some("o" | "g") => { let name = w.collect::<Vec<_>>().join(" "); if let Some(l) = parts.last_mut().filter(|l| l.1.is_empty()) { l.0 = name; } else { parts.push((name, vec![])); } }
            _ => {}
        }
        if p.len() > MOST { return Err("it is too large".into()); }
    }
    let things = parts.into_iter().map(|(name, l)| { let mut to: HashMap<u32, u32> = HashMap::new(); let mut m = Mesh::default(); for f in l { if f.iter().any(|c| *c as usize >= p.len()) { continue; } let f: Vec<u32> = f.iter().map(|c| *to.entry(*c).or_insert_with(|| { m.p.push(p[*c as usize]); m.p.len() as u32 - 1 })).collect(); faces(&mut m, &f); } Thing { name, color: None, mesh: m } }).collect();
    Ok(Read { things: rejoined(things), unit: None })
}
/// Groups that only belong together are one thing: many programs start a new group for each face or colour, and none of them is closed alone.
/// They are known by an open edge where another one goes on.
fn rejoined(l: Vec<Thing>) -> Vec<Thing> {
    let l: Vec<Thing> = l.into_iter().filter(|t| !t.mesh.is_empty()).collect();
    if l.len() < 2 { return l; }
    let mut of: Vec<usize> = (0..l.len()).collect();
    fn top(of: &mut [usize], mut i: usize) -> usize { while of[i] != i { of[i] = of[of[i]]; i = of[i]; } i }
    let mut met: HashMap<[u64; 3], usize> = HashMap::new();
    for (i, t) in l.iter().enumerate() {
        let m = t.mesh.joined();
        let mut sides: HashMap<(u32, u32), u32> = HashMap::new();
        for [a, b, c] in &m.t { for (a, b) in [(*a, *b), (*b, *c), (*c, *a)] { *sides.entry((a.min(b), a.max(b))).or_default() += 1; } }
        for ((a, b), n) in sides {
            if n % 2 == 0 { continue; }
            for c in [a, b] {
                let p = m.p[c as usize];
                let k = *met.entry([p.x, p.y, p.z].map(|v| (v + 0.0).to_bits())).or_insert(i);
                let (x, y) = (top(&mut of, i), top(&mut of, k));
                of[x.max(y)] = x.min(y);
            }
        }
    }
    let (mut out, mut at): (Vec<Vec<Thing>>, HashMap<usize, usize>) = (vec![], HashMap::new());
    for (i, t) in l.into_iter().enumerate() { let k = *at.entry(top(&mut of, i)).or_insert_with(|| { out.push(vec![]); out.len() - 1 }); out[k].push(t); }
    out.into_iter().map(|mut l| if l.len() == 1 { l.remove(0) } else { Thing { name: l[0].name.clone(), color: None, mesh: Mesh::together(l.iter().map(|t| &t.mesh)) } }).collect()
}

fn ply(b: &[u8]) -> Result<Read, String> {
    let bad = || "its head cannot be read".to_string();
    let end = b.windows(10).position(|w| w == b"end_header").ok_or_else(bad)?;
    let head = String::from_utf8_lossy(&b[..end]).into_owned();
    let mut at = end + 10;
    while b.get(at).is_some_and(|c| *c != b'\n') { at += 1; }
    at += 1;
    struct Prop { name: String, /** Type of the count, if it is a list. */ list: Option<u8>, kind: u8 }
    struct Part { name: String, count: usize, props: Vec<Prop> }
    let kind = |s: &str| Some(match s { "char" | "int8" => 0u8, "uchar" | "uint8" => 1, "short" | "int16" => 2, "ushort" | "uint16" => 3, "int" | "int32" => 4, "uint" | "uint32" => 5, "float" | "float32" => 6, "double" | "float64" => 7, _ => return None });
    let (mut way, mut parts) = (0, Vec::<Part>::new());
    for l in head.lines() {
        let w: Vec<&str> = l.split_whitespace().collect();
        match w[..] {
            ["format", f, ..] => way = match f { "ascii" => 0, "binary_little_endian" => 1, "binary_big_endian" => 2, _ => return Err(bad()) },
            ["element", name, n] => parts.push(Part { name: name.into(), count: n.parse().map_err(|_| bad())?, props: vec![] }),
            ["property", "list", c, k, name] => parts.last_mut().ok_or_else(bad)?.props.push(Prop { name: name.into(), list: Some(kind(c).ok_or_else(bad)?), kind: kind(k).ok_or_else(bad)? }),
            ["property", k, name] => parts.last_mut().ok_or_else(bad)?.props.push(Prop { name: name.into(), list: None, kind: kind(k).ok_or_else(bad)? }),
            _ => {}
        }
    }
    let mut words = b.get(at..).unwrap_or_default().split(|c| c.is_ascii_whitespace()).filter(|w| !w.is_empty());
    let mut next = |k: u8| -> Option<f64> {
        if way == 0 { return number(words.next()?); }
        let n = [1, 1, 2, 2, 4, 4, 4, 8][k as usize];
        let mut c = [0u8; 8];
        c[..n].copy_from_slice(b.get(at..at + n)?);
        at += n;
        if way == 2 { c[..n].reverse(); }
        Some(match k { 0 => f64::from(c[0] as i8), 1 => f64::from(c[0]), 2 => f64::from(i16::from_le_bytes([c[0], c[1]])), 3 => f64::from(u16::from_le_bytes([c[0], c[1]])), 4 => f64::from(i32::from_le_bytes([c[0], c[1], c[2], c[3]])), 5 => f64::from(u32::from_le_bytes([c[0], c[1], c[2], c[3]])), 6 => f64::from(f32::from_le_bytes([c[0], c[1], c[2], c[3]])), _ => f64::from_le_bytes(c) })
    };
    let mut m = Mesh::default();
    let mut l: Vec<Vec<u32>> = vec![];
    'all: for e in &parts {
        for _ in 0..e.count {
            let mut p = Vec3::new(f64::NAN, f64::NAN, f64::NAN);
            for q in &e.props {
                // a file that ends too soon still has what came before
                let Some(v) = next(q.list.unwrap_or(q.kind)) else { break 'all };
                if q.list.is_some() {
                    if !(0.0..=1e6).contains(&v) { break 'all; }
                    let mut f = Vec::with_capacity(v as usize);
                    for _ in 0..v as usize { let Some(c) = next(q.kind) else { break 'all }; f.push(if c >= 0.0 { c as u32 } else { u32::MAX }); }
                    if e.name == "face" && (q.name == "vertex_indices" || q.name == "vertex_index") { l.push(f); } else if e.name == "tristrips" { let mut s: Vec<u32> = vec![]; for c in f { if c == u32::MAX { s.clear(); continue; } s.push(c); let n = s.len(); if n >= 3 { l.push(if n % 2 == 1 { vec![s[n - 3], s[n - 2], c] } else { vec![s[n - 2], s[n - 3], c] }); } } }
                } else { match q.name.as_str() { "x" => p.x = v, "y" => p.y = v, "z" => p.z = v, _ => {} } }
            }
            if e.name == "vertex" { m.p.push(p); }
        }
    }
    if l.is_empty() && !m.p.is_empty() { return Err("it holds only points and no triangles".into()); }
    for f in l { if f.iter().all(|c| (*c as usize) < m.p.len()) { faces(&mut m, &f); } }
    Ok(Read { things: vec![Thing { mesh: m, ..Thing::default() }], unit: None })
}

fn three_mf(b: &[u8]) -> Result<Read, String> {
    let bad = |e: String| format!("it is damaged ({e})");
    let mut z = zip::ZipArchive::new(std::io::Cursor::new(b)).map_err(|e| bad(e.to_string()))?;
    let names: Vec<String> = z.file_names().filter_map(|n| n.ok().map(|n| n.into_owned())).filter(|n| n.to_ascii_lowercase().ends_with(".model")).collect();
    let mut texts: HashMap<String, String> = HashMap::new();
    for n in &names { let mut v = vec![]; z.by_name(n).map_err(|e| bad(e.to_string()))?.take(4 << 30).read_to_end(&mut v).map_err(|e| bad(e.to_string()))?; texts.insert(n.trim_start_matches('/').to_ascii_lowercase(), String::from_utf8_lossy(&v).into_owned()); }
    struct Object { name: String, color: Option<[u8; 3]>, mesh: Mesh, parts: Vec<((String, u32), [f64; 12])> }
    let turn = |s: Option<&str>| { let mut m = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]; if let Some(s) = s { let v: Vec<f64> = s.split_whitespace().filter_map(|x| x.parse().ok()).collect(); if v.len() == 12 { m.copy_from_slice(&v); } } m };
    let (mut objects, mut items, mut unit) = (HashMap::<(String, u32), Object>::new(), vec![], None);
    let main = names.iter().map(|n| n.trim_start_matches('/').to_ascii_lowercase()).find(|n| n == "3d/3dmodel.model").or_else(|| names.first().map(|n| n.trim_start_matches('/').to_ascii_lowercase())).ok_or("there is no model in it")?;
    for (file, text) in &texts {
        let doc = roxmltree::Document::parse(text).map_err(|e| bad(e.to_string()))?;
        let root = doc.root_element();
        if *file == main { unit = Some(match root.attribute("unit") { Some("micron") => 0.001, Some("centimeter") => 10.0, Some("inch") => 25.4, Some("foot") => 304.8, Some("meter") => 1000.0, _ => 1.0 }); }
        let has = |n: &roxmltree::Node<'_, '_>, s: &str| n.tag_name().name() == s;
        let path = |n: &roxmltree::Node<'_, '_>| n.attributes().find(|a| a.name() == "path").map_or(file.clone(), |a| a.value().trim_start_matches('/').to_ascii_lowercase());
        let color = |s: &str| { let v = u32::from_str_radix(s.trim_start_matches('#').get(..6)?, 16).ok()?; Some([(v >> 16) as u8, (v >> 8) as u8, v as u8]) };
        let mut colors: HashMap<(u32, usize), [u8; 3]> = HashMap::new();
        for g in root.descendants().filter(|n| has(n, "basematerials") || has(n, "colorgroup")) {
            let Some(id) = g.attribute("id").and_then(|v| v.parse().ok()) else { continue };
            for (i, c) in g.children().filter(roxmltree::Node::is_element).enumerate() { if let Some(c) = c.attribute("displaycolor").or(c.attribute("color")).and_then(color) { colors.insert((id, i), c); } }
        }
        for o in root.descendants().filter(|n| has(n, "object")) {
            let Some(id) = o.attribute("id").and_then(|v| v.parse::<u32>().ok()) else { continue };
            let mut x = Object { name: o.attribute("name").unwrap_or_default().into(), color: o.attribute("pid").and_then(|p| p.parse().ok()).and_then(|p| colors.get(&(p, o.attribute("pindex").and_then(|i| i.parse().ok()).unwrap_or(0))).copied()), mesh: Mesh::default(), parts: vec![] };
            for n in o.descendants() {
                let num = |k: &str| n.attribute(k).and_then(|v| v.trim().parse::<f64>().ok());
                let int = |k: &str| n.attribute(k).and_then(|v| v.trim().parse::<u32>().ok());
                match n.tag_name().name() {
                    "vertex" => x.mesh.p.push(Vec3::new(num("x").unwrap_or(f64::NAN), num("y").unwrap_or(f64::NAN), num("z").unwrap_or(f64::NAN))),
                    "triangle" => if let (Some(a), Some(b), Some(c)) = (int("v1"), int("v2"), int("v3")) { x.mesh.t.push([a, b, c]); },
                    "component" => if let Some(i) = int("objectid") { x.parts.push(((path(&n), i), turn(n.attribute("transform")))); },
                    _ => {}
                }
            }
            objects.insert((file.clone(), id), x);
        }
        if *file == main { for i in root.descendants().filter(|n| has(n, "item")) { if i.attribute("printable") == Some("0") { continue; } if let Some(id) = i.attribute("objectid").and_then(|v| v.parse::<u32>().ok()) { items.push(((path(&i), id), turn(i.attribute("transform")))); } } }
    }
    type Key = (String, u32);
    fn put(all: &HashMap<Key, Object>, k: &Key, m: &[f64; 12], deep: usize, out: &mut Mesh) {
        let Some(o) = all.get(k) else { return };
        if deep > 16 || out.t.len() > MOST { return; }
        let n = out.p.len() as u32;
        out.p.extend(o.mesh.p.iter().map(|p| Vec3::new(p.x * m[0] + p.y * m[3] + p.z * m[6] + m[9], p.x * m[1] + p.y * m[4] + p.z * m[7] + m[10], p.x * m[2] + p.y * m[5] + p.z * m[8] + m[11])));
        let turned = Vec3::new(m[0], m[1], m[2]).cross(Vec3::new(m[3], m[4], m[5])).dot(Vec3::new(m[6], m[7], m[8])) < 0.0;
        let last = o.mesh.p.len() as u32;
        out.t.extend(o.mesh.t.iter().filter(|t| t.iter().all(|c| *c < last)).map(|t| if turned { [t[0], t[2], t[1]] } else { *t }.map(|c| c + n)));
        for (k, l) in &o.parts {
            // first the one inside, then the one around it
            let mut s = [0.0; 12];
            for r in 0..4 { for c in 0..3 { s[r * 3 + c] = (0..3).map(|i| l[r * 3 + i] * m[i * 3 + c]).sum::<f64>() + if r == 3 { m[9 + c] } else { 0.0 }; } }
            put(all, k, &s, deep + 1, out);
        }
    }
    let mut things: Vec<Thing> = items.iter().map(|(k, m)| { let mut mesh = Mesh::default(); put(&objects, k, m, 0, &mut mesh); let o = objects.get(k); Thing { name: o.map(|o| o.name.clone()).unwrap_or_default(), color: o.and_then(|o| o.color), mesh } }).collect();
    if things.iter().all(|t| t.mesh.is_empty()) { let mut l: Vec<(Key, Object)> = objects.into_iter().filter(|o| !o.1.mesh.is_empty()).collect(); l.sort_by(|a, b| a.0.cmp(&b.0)); things = l.into_iter().map(|(_, o)| Thing { name: o.name, color: o.color, mesh: o.mesh }).collect(); }
    Ok(Read { things, unit })
}
