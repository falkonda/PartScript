//! `kern view`: the page, and what it gets after each change of the script.
use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;
use std::process::{Child, Command, Stdio};

struct Kern(Child);
impl Drop for Kern { fn drop(&mut self) { let _ = self.0.kill(); let _ = self.0.wait(); } }

/// The first line with the headers, and the body.
fn get(at: &str, path: &str, host: &str) -> (String, Vec<u8>) {
    let mut c = TcpStream::connect(at).unwrap();
    write!(c, "GET {path} HTTP/1.1\r\nHost: {host}\r\n\r\n").unwrap();
    let mut all = vec![];
    c.read_to_end(&mut all).unwrap();
    let i = all.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
    (String::from_utf8(all[..i].to_vec()).unwrap(), all[i + 4..].to_vec())
}

/// The next finished result after `number`: its number, its head and how many bytes follow.
fn next(at: &str, number: &mut u64) -> (String, usize) {
    loop {
        let (h, b) = get(at, &format!("/next?{number}"), at);
        if !h.contains(" 200 ") { continue; }
        *number = h.lines().find_map(|l| l.strip_prefix("X-Number: ")).unwrap().parse().unwrap();
        let n = u32::from_le_bytes(b[..4].try_into().unwrap()) as usize;
        let head = String::from_utf8(b[4..4 + n].to_vec()).unwrap();
        if !head.contains("\"busy\":true") { return (head, b.len() - 4 - n); }
    }
}

#[test]
fn the_page_follows_the_file() {
    let dir = std::env::temp_dir().join(format!("kern-view-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("a.kern");
    std::fs::write(&file, "b=box(10,20,30)\nb.hole(4)\nexport(b,\"b.stl\")\n").unwrap();
    let mut k = Kern(Command::new(env!("CARGO_BIN_EXE_kern")).arg("view").arg(&file).env("KERN_NO_BROWSER", "1").stdout(Stdio::piped()).spawn().unwrap());
    let mut line = String::new();
    BufReader::new(k.0.stdout.take().unwrap()).read_line(&mut line).unwrap();
    let at = line.strip_prefix("http://").unwrap().split('/').next().unwrap();
    let (h, page) = get(at, "/", at);
    assert!(h.contains(" 200 ") && String::from_utf8(page).unwrap().contains("<canvas"), "{h}");
    // Not for a website that gives its own name to this computer.
    assert!(get(at, "/", "example.com").0.contains(" 403 "));
    let mut number = 0;
    let (head, data) = next(at, &mut number);
    assert!(head.contains("Ø4") && head.contains("\"size\":[10,20,30]") && head.contains("\"old\":false") && data > 1000, "{head}");
    assert!(get(at, "/file/0", at).1.len() > 84 && !dir.join("b.stl").exists());
    assert!(get(at, "/file/7", at).0.contains(" 404 "));
    // An error keeps the last good version.
    std::fs::write(&file, "b=box(10,20,30)\nb.hole(\n").unwrap();
    let (head, same) = next(at, &mut number);
    assert!(head.contains("\"old\":true") && head.contains("line 2") && same == data, "{head}");
    std::fs::write(&file, "b=box(11,20,30)\n").unwrap();
    let (head, _) = next(at, &mut number);
    assert!(head.contains("\"size\":[11,20,30]") && head.contains("\"errors\":[]"), "{head}");
    // It also follows the scripts that this one uses.
    std::fs::write(dir.join("sizes.kern"), "w=12\n").unwrap();
    std::fs::write(&file, "from sizes import w\nb=box(w,20,30)\n").unwrap();
    assert!(next(at, &mut number).0.contains("\"size\":[12,20,30]"));
    std::fs::write(dir.join("sizes.kern"), "w=13.5\n").unwrap();
    assert!(next(at, &mut number).0.contains("\"size\":[13.5,20,30]"));
    drop(k);
    std::fs::remove_dir_all(&dir).unwrap();
}
