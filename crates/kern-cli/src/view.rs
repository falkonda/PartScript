//! Shows a script's bodies in the browser, and again after each change of the file. The page comes from
//! this program alone and only this computer can open it.
use crate::host::Host;
use crate::json::{Json, map};
use kern_occt::{Body, Occt};
use kern_occt::show::{Fine, Shown, Sits, show};
use kern_script::{Cancel, Kernel, Talk};
use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::Path;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::time::{Duration, Instant, SystemTime};

const PAGE: &str = include_str!("view.html");
/// Tried first, so that the page keeps its address from one time to the next.
const PORT: u16 = 8437;

/// What the page shows. Each change has a new number, and the page asks for the one after its own.
#[derive(Default)]
struct Now { number: u64, message: Arc<Vec<u8>>, files: Vec<(String, Arc<Vec<u8>>)> }

#[derive(Default)]
struct Shared { now: Mutex<Now>, changed: Condvar }

impl Shared {
    fn lock(&self) -> MutexGuard<'_, Now> { self.now.lock().unwrap_or_else(|e| e.into_inner()) }
    fn say(&self, message: Vec<u8>, files: Option<Vec<(String, Arc<Vec<u8>>)>>) {
        let mut n = self.lock();
        n.number += 1;
        n.message = Arc::new(message);
        if let Some(f) = files { n.files = f; }
        drop(n);
        self.changed.notify_all();
    }
}

/// The script and the state of the files beside it. A change of either is a reason to run again.
type State = (Option<String>, Vec<(String, u64, Option<SystemTime>)>);

fn state(file: &Path, host: &Host) -> State {
    let src = std::fs::read_to_string(file).ok();
    let mut v = vec![];
    if let Some(s) = &src {
        for f in std::fs::read_dir(host.inputs.as_deref().unwrap_or(Path::new("."))).into_iter().flatten().flatten() {
            let (Ok(name), Ok(m)) = (f.file_name().into_string(), f.metadata()) else { continue };
            if m.is_file() && s.contains(&name) { v.push((name, m.len(), m.modified().ok())); }
        }
        v.sort();
    }
    (src, v)
}

pub fn view(file: &str, host: &Host) -> Result<bool, String> {
    if file == "-" { return Err("view needs a file that it can watch".into()); }
    let path = std::path::absolute(file).map_err(|e| e.to_string())?;
    if !path.is_file() { return Err(format!("cannot read {file}")); }
    let door = TcpListener::bind(("127.0.0.1", PORT)).or_else(|_| TcpListener::bind(("127.0.0.1", 0))).map_err(|e| format!("cannot open a port: {e}"))?;
    let address = format!("http://{}/", door.local_addr().map_err(|e| e.to_string())?);
    let shared = Arc::new(Shared::default());
    {
        let shared = shared.clone();
        std::thread::spawn(move || for c in door.incoming().flatten() { let s = shared.clone(); std::thread::spawn(move || { let _ = answer(c, &s); }); });
    }
    println!("{address} shows {file} and follows every change. Ctrl+C ends it.");
    let _ = io::stdout().flush();
    open(&address);
    let mut runner = host.runner();
    let name = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
    // The bodies of the last run without an error stay while there is one.
    let mut last: (Vec<Json>, Vec<u8>) = (vec![], vec![]);
    loop {
        let was = state(&path, host);
        let cancel = Cancel::new();
        // A change while the script runs stops it.
        let watcher = {
            let (path, host, was, cancel) = (path.clone(), host.clone(), was.clone(), cancel.clone());
            std::thread::spawn(move || loop {
                std::thread::sleep(Duration::from_millis(100));
                let is = state(&path, &host);
                // Not while an editor is still writing.
                if is.0.is_some() && is != was { std::thread::sleep(Duration::from_millis(30)); if state(&path, &host) == is { cancel.cancel(); return; } }
            })
        };
        shared.say(message(&map([("file", name.as_str().into()), ("busy", Json::Bool(true))]), &[]), None);
        let t = Instant::now();
        let r = host.report(&mut runner, &Talk::restore(vec![was.0.clone().unwrap_or_default()], 0), &cancel);
        if !cancel.is_cancelled() {
            let list = |d: &[kern_script::Diag]| Json::List(d.iter().map(|d| d.to_string().as_str().into()).collect());
            let mut errors: Vec<Json> = r.errors.iter().map(|d| d.to_string().as_str().into()).collect();
            if r.ok() { match bodies(&r.bodies) { Ok(b) => last = b, Err(e) => errors.push(e.as_str().into()) } }
            let print = r.output.iter().map(|(n, s)| map([("line", Json::Num(f64::from(*n))), ("text", s.as_str().into())])).collect();
            let files: Vec<_> = r.exports.into_iter().map(|e| (e.name, Arc::new(e.bytes))).collect();
            let head = map([
                ("file", name.as_str().into()), ("busy", Json::Bool(false)), ("ms", Json::Num((t.elapsed().as_secs_f64() * 1e3).round())),
                ("old", Json::Bool(!errors.is_empty())), ("errors", Json::List(errors)), ("warnings", list(&r.warnings)), ("print", Json::List(print)),
                ("files", Json::List(files.iter().map(|f| f.0.as_str().into()).collect())), ("bodies", Json::List(last.0.clone())),
            ]);
            shared.say(message(&head, &last.1), Some(files));
        }
        // It ends with the next change.
        let _ = watcher.join();
    }
}

/// Length of the head, the head, blanks up to a multiple of four, then the numbers of the bodies.
fn message(head: &Json, data: &[u8]) -> Vec<u8> {
    let mut h = head.to_string().into_bytes();
    while h.len() % 4 != 0 { h.push(b' '); }
    let mut m = (h.len() as u32).to_le_bytes().to_vec();
    m.extend(h);
    m.extend(data);
    m
}

/// Name, sizes and faces of each part, and its corners, triangles and lines in one row of bytes.
fn bodies(all: &[(String, Arc<Vec<Body>>)]) -> Result<(Vec<Json>, Vec<u8>), String> {
    let (mut head, mut data) = (vec![], vec![]);
    // A body that is also in a longer list is shown once, under the name of the shorter one.
    let mut order: Vec<usize> = (0..all.len()).collect();
    order.sort_by_key(|i| all[*i].1.len());
    let mut own: Vec<Vec<Body>> = vec![vec![]; all.len()];
    let mut known = std::collections::HashSet::new();
    for i in order {
        for b in all[i].1.iter() {
            let (Ok(m), Ok(s)) = (Occt.mass(b), Occt.bounds(b)) else { own[i].push(b.clone()); continue };
            let key = [m.volume, m.area, m.center.x, m.center.y, m.center.z, s.min.x, s.min.y, s.min.z, s.max.x, s.max.y, s.max.z].map(|x| (x * 1e5).round() as i64);
            if known.insert(key) { own[i].push(b.clone()); }
        }
    }
    for ((name, _), list) in all.iter().zip(own) {
        if list.is_empty() { continue; }
        let text = |e: kern_script::KernelError| format!("{name}: {}", e.message);
        let (mut volume, mut flaws, mut size) = (0.0, vec![], None::<kern_script::math::Aabb3>);
        for b in list.iter() {
            volume += Occt.mass(b).map_err(text)?.volume;
            flaws.extend(Occt.check(b).map_err(text)?);
            let s = Occt.bounds(b).map_err(text)?;
            size = Some(size.map_or(s, |o| o.union(s)));
        }
        let Some(size) = size.map(|s| s.size()) else { continue };
        let shown: Vec<Shown> = list.iter().map(|b| show(b, Fine { chord: 5e-4 * size.norm(), turn: 0.15 })).collect::<Result<_, _>>().map_err(text)?;
        let (mut at, mut tri, mut line, mut faces) = (vec![], vec![], vec![], vec![]);
        for s in &shown {
            let (from, first) = ((at.len() / 28) as u32, faces.len() as u32);
            for ((p, n), f) in s.at.iter().zip(&s.out).zip(&s.face) {
                for v in [p.x, p.y, p.z, n.x, n.y, n.z] { at.extend((v as f32).to_le_bytes()); }
                at.extend((f + first).to_le_bytes());
            }
            for i in s.tri.iter().flatten() { tri.extend((i + from).to_le_bytes()); }
            for e in s.edges.iter().filter(|e| e.sharp) { for p in e.pts.windows(2).flatten() { for v in [p.x, p.y, p.z] { line.extend((v as f32).to_le_bytes()); } } }
            faces.extend(s.faces.iter().map(|f| Json::Str(what(&f.sits, f.hollow))));
        }
        let n = |x: usize| Json::Num(x as f64);
        head.push(map([
            ("name", name.as_str().into()), ("count", n(list.len())), ("volume", Json::Num(volume)), ("size", Json::List([size.x, size.y, size.z].map(Json::Num).into())),
            ("flaws", Json::List(flaws.iter().map(|f| f.as_str().into()).collect())), ("corners", n(at.len() / 28)), ("triangles", n(tri.len() / 12)), ("lines", n(line.len() / 24)), ("faces", Json::List(faces)),
        ]));
        data.extend(at);
        data.extend(tri);
        data.extend(line);
    }
    Ok((head, data))
}

fn what(s: &Sits, hollow: bool) -> String {
    let n = |x: f64| { let s = format!("{x:.3}"); s.trim_end_matches('0').trim_end_matches('.').to_string() };
    match s {
        Sits::Plane { .. } => "flat".into(),
        Sits::Cylinder { r, .. } => format!("{} Ø{}", if hollow { "hole or inner round" } else { "round" }, n(2.0 * r)),
        Sits::Cone { half, .. } => format!("cone, {}° from its middle", n(half.to_degrees())),
        Sits::Sphere { r, .. } => format!("ball Ø{}", n(2.0 * r)),
        Sits::Torus { major, minor, .. } => format!("ring, R{} and r{}", n(*major), n(*minor)),
        Sits::Other => "free form".into(),
    }
}

fn answer(mut c: TcpStream, shared: &Shared) -> io::Result<()> {
    c.set_read_timeout(Some(Duration::from_secs(5)))?;
    c.set_write_timeout(Some(Duration::from_secs(30)))?;
    let (mut ask, mut host) = (String::new(), String::new());
    let mut from = BufReader::new(c.try_clone()?.take(16 << 10));
    from.read_line(&mut ask)?;
    loop {
        let mut l = String::new();
        if from.read_line(&mut l)? == 0 || l.trim().is_empty() { break; }
        if let Some((k, v)) = l.split_once(':') && k.eq_ignore_ascii_case("host") { host = v.trim().into(); }
    }
    // Another website that points its own name to this computer must not read along.
    let mine = c.local_addr()?.port();
    if ![format!("127.0.0.1:{mine}"), format!("localhost:{mine}")].contains(&host) { return reply(&mut c, "403 Forbidden", "text/plain", "", b"no"); }
    let mut words = ask.split(' ');
    let (Some("GET"), Some(path)) = (words.next(), words.next()) else { return reply(&mut c, "405 Method Not Allowed", "text/plain", "", b"no") };
    if path == "/" { return reply(&mut c, "200 OK", "text/html; charset=utf-8", "Content-Security-Policy: default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; img-src data:\r\n", PAGE.as_bytes()); }
    if let Some(n) = path.strip_prefix("/next?") {
        let n: u64 = n.parse().unwrap_or(0);
        let g = shared.lock();
        let (g, _) = shared.changed.wait_timeout_while(g, Duration::from_secs(20), |s| s.number == n).unwrap_or_else(|e| e.into_inner());
        let (number, message) = (g.number, g.message.clone());
        drop(g);
        if number == n { return reply(&mut c, "204 No Content", "text/plain", "", b""); }
        return reply(&mut c, "200 OK", "application/octet-stream", &format!("X-Number: {number}\r\n"), &message);
    }
    if let Some(i) = path.strip_prefix("/file/").and_then(|i| i.parse::<usize>().ok()) {
        let f = shared.lock().files.get(i).cloned();
        if let Some((name, bytes)) = f {
            let safe: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || ".-_ ".contains(c) { c } else { '_' }).collect();
            return reply(&mut c, "200 OK", "application/octet-stream", &format!("Content-Disposition: attachment; filename=\"{safe}\"\r\n"), &bytes);
        }
    }
    reply(&mut c, "404 Not Found", "text/plain", "", b"not here")
}

fn reply(c: &mut TcpStream, state: &str, kind: &str, more: &str, body: &[u8]) -> io::Result<()> {
    write!(c, "HTTP/1.1 {state}\r\nContent-Type: {kind}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\n{more}Connection: close\r\n\r\n", body.len())?;
    c.write_all(body)?;
    c.flush()
}

/// In the browser of the person. Where there is none, the address is printed anyway.
fn open(address: &str) {
    if std::env::var_os("KERN_NO_BROWSER").is_some() { return; }
    let (program, args): (&str, &[&str]) = if cfg!(windows) { ("rundll32", &["url.dll,FileProtocolHandler"]) } else if cfg!(target_os = "macos") { ("open", &[]) } else { ("xdg-open", &[]) };
    let quiet = std::process::Stdio::null;
    if let Ok(mut c) = std::process::Command::new(program).args(args).arg(address).stdin(quiet()).stdout(quiet()).stderr(quiet()).spawn() { std::thread::spawn(move || c.wait()); }
}
