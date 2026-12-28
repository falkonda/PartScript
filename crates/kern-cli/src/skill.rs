//! `kern skill`: how an LLM goes about making a part, and a way to let the AI programs of this computer know of it.
use std::io::ErrorKind;
use std::path::{Path, PathBuf};

const SKILL: &str = include_str!("../../../.agents/skills/partscript/SKILL.md");
/// Where AI programs look for the skills of a person: Codex, Gemini CLI, Cursor and others in the first, Claude Code in the second.
const PLACES: [&str; 2] = [".agents/skills/partscript/SKILL.md", ".claude/skills/partscript/SKILL.md"];
/// Stands in each file that we put there. A file without it is somebody's own.
const OURS: &str = "<!-- put here by `kern skill --install`, `kern skill --remove` takes it away -->";

pub fn run(words: &[String]) -> Result<bool, String> {
    let home = || std::env::home_dir().filter(|h| h.is_absolute()).ok_or("this computer has no home folder for you".to_string());
    match words.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        [] => print!("{SKILL}"),
        ["--install"] => {
            let own = std::env::current_exe().map_err(|e| e.to_string())?;
            for f in install(&home()?, &own)? { println!("{}", f.display()); }
            println!("AI programs on this computer can make parts now. Start them again if they are open.");
        }
        ["--remove"] => println!("{}", if remove(&home()?)? == 0 { "there was none" } else { "AI programs no longer know of it" }),
        _ => return Err("usage: kern skill [--install | --remove]".into()),
    }
    Ok(true)
}

fn told(f: &Path) -> impl Fn(std::io::Error) -> String { move |e| format!("{}: {e}", f.display()) }

/// Whether a file is there that we did not put there.
fn foreign(f: &Path) -> Result<bool, String> {
    match std::fs::read_to_string(f) { Ok(s) => Ok(!s.contains(OURS)), Err(e) if e.kind() == ErrorKind::NotFound => Ok(false), Err(e) => Err(told(f)(e)) }
}

/// Only the head is written, and that the rest is to be asked for: so it always fits the version that is there.
fn install(home: &Path, own: &Path) -> Result<Vec<PathBuf>, String> {
    let head = SKILL.split_inclusive("\n---\n").next().unwrap_or_default();
    let text = format!("{head}\n{OURS}\n\nRun `kern skill` now, read all that it prints, and work by it. It fits the version that is there.\nIf `kern` is not found, the same program is here: `\"{}\" skill`.\n", own.display());
    let files = PLACES.map(|p| home.join(p));
    for f in &files {
        if foreign(f)? { return Err(format!("{} is not from this program, so it stays\n  fix: move it away first", f.display())); }
    }
    for f in &files { std::fs::create_dir_all(f.parent().unwrap_or(home)).and_then(|()| std::fs::write(f, &text)).map_err(told(f))?; }
    Ok(files.into())
}

fn remove(home: &Path) -> Result<usize, String> {
    let mut gone = 0;
    for f in PLACES.map(|p| home.join(p)) {
        if !f.exists() || foreign(&f)? { continue; }
        std::fs::remove_file(&f).map_err(told(&f))?;
        // stays if somebody has put something of their own beside it
        let _ = f.parent().map(std::fs::remove_dir);
        gone += 1;
    }
    Ok(gone)
}

#[test]
fn it_comes_and_goes_and_leaves_what_is_not_ours() {
    let home = std::env::temp_dir().join(format!("kern-skill-{}", std::process::id()));
    let own = Path::new("/somewhere/kern");
    let files = install(&home, own).unwrap();
    assert_eq!(install(&home, own).unwrap(), files, "a second time");
    for f in &files {
        let s = std::fs::read_to_string(f).unwrap();
        assert!(s.starts_with("---\nname: partscript\ndescription: ") && s.contains("Run `kern skill`") && s.len() < 1500, "{s}");
    }
    assert_eq!(remove(&home).unwrap(), 2);
    assert!(!files[0].parent().unwrap().exists());
    std::fs::create_dir_all(files[1].parent().unwrap()).unwrap();
    std::fs::write(&files[1], "my own").unwrap();
    assert!(install(&home, own).unwrap_err().contains("stays"));
    assert!(!files[0].exists(), "half of it was put there");
    assert_eq!((remove(&home).unwrap(), std::fs::read_to_string(&files[1]).unwrap()), (0, "my own".into()));
    std::fs::remove_dir_all(&home).unwrap();
}
