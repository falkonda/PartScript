//! A cage as text, exact to the last digit: `p` its points, `f` its faces, `s` its sharp edges and `m` the plane it is symmetric about.
use crate::cage::{Cage, Mirror, edge};
use kern_math::Vec3;
use std::fmt::Write;

impl Cage {
    /// Points are given as they are written shortest, so that reading gives the same numbers.
    pub fn to_text(&self) -> String {
        let mut o = String::from("p");
        for p in &self.points { let _ = write!(o, " {},{},{}", p.x + 0.0, p.y + 0.0, p.z + 0.0); }
        o.push_str("\nf");
        for f in &self.faces { o.push(' '); for (i, p) in f.iter().enumerate() { if i > 0 { o.push(','); } let _ = write!(o, "{p}"); } }
        if !self.sharp.is_empty() { o.push_str("\ns"); for ((a, b), k) in &self.sharp { let _ = write!(o, " {a},{b},{k}"); } }
        if let Some(m) = self.mirror { let _ = write!(o, "\nm {},{},{} {},{},{}", m.at.x, m.at.y, m.at.z, m.normal.x, m.normal.y, m.normal.z); }
        o
    }
    /// The error says what is wrong with it. A cage that was read is one that holds together.
    pub fn from_text(s: &str) -> Result<Self, String> {
        let numbers = |w: &str| w.split(',').map(|x| x.parse::<f64>().ok().filter(|x| x.is_finite()).ok_or_else(|| format!("`{x}` is not a number"))).collect::<Result<Vec<f64>, String>>();
        let place = |w: &str| match numbers(w)?[..] { [x, y, z] => Ok(Vec3::new(x, y, z)), _ => Err(format!("`{w}` is not a place")) };
        let mut c = Self::new(vec![], vec![]);
        for l in s.lines() {
            let mut w = l.split_ascii_whitespace();
            match w.next() {
                None => {}
                Some("p") => for w in w { c.points.push(place(w)?); },
                Some("f") => for w in w { c.faces.push(w.split(',').map(|x| x.parse().map_err(|_| format!("`{x}` is not a point"))).collect::<Result<_, _>>()?); },
                Some("s") => for w in w { let mut p = w.split(','); let (Some(a), Some(b), Some(k), None) = (p.next(), p.next(), p.next(), p.next()) else { return Err(format!("`{w}` is not a sharp edge")) }; let n = |x: &str| x.parse::<u32>().map_err(|_| format!("`{x}` is not a point")); let k = k.parse::<f64>().ok().filter(|k| (0.0..=1.0).contains(k)).ok_or_else(|| format!("`{k}` is not a sharpness"))?; c.sharp.insert(edge(n(a)?, n(b)?), k); },
                Some("m") => { let (Some(a), Some(n)) = (w.next(), w.next()) else { return Err("a mirror has a place and a direction".into()) }; c.mirror = Some(Mirror { at: place(a)?, normal: place(n)?.normalized().ok_or("the mirror has no direction")? }); }
                Some(x) => return Err(format!("`{x}` is not part of a form")),
            }
        }
        if !c.points.is_empty() { c.check().map_err(|t| format!("{}: {}", t.why, t.hint))?; }
        Ok(c)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn comes_back_as_it_was() {
        let mut c = Cage::ball(33.3, 3).unwrap();
        c.symmetric(Vec3::ZERO, Vec3::X).unwrap();
        let e = c.edges()[5];
        c.sharpen(&[e], 0.35).unwrap();
        let t = c.to_text();
        let b = Cage::from_text(&t).unwrap();
        assert_eq!((&b.points, &b.faces, &b.sharp, b.to_text()), (&c.points, &c.faces, &c.sharp, t.clone()));
        assert!(b.mirror.is_some() && b.across().is_some());
        assert!(Cage::from_text("").unwrap().points.is_empty());
        for (bad, why) in [("p 1,2", "is not a place"), ("p 0,0,0 1,0,0 1,1,0\nf 0,1,7", "not there"), ("p 0,0,x", "not a number"), ("q", "not part of a form"), (&t.replacen("0.35", "7", 1), "not a sharpness")] { let e = Cage::from_text(bad).unwrap_err(); assert!(e.contains(why), "{e}"); }
    }
}
