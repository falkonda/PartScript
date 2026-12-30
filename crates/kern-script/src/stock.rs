//! Things that are bought or cut by a standard: threads, screws, nuts and gears. The outlines are
//! made here; `build.rs` puts the bodies together from them.
use crate::diag::num;
use crate::kernel::{Path, Profile, Seg2, Seg3};
use crate::shape::{Bad, bad, positive};
use kern_math::{Frame, Point2, Vec2, Vec3};
use std::f64::consts::{PI, TAU};

/// One size of metric screws. Heads and keys at their largest, in mm.
pub struct Size {
    pub d: f64,
    pub pitch: f64,
    /// ISO 4017: width across the flats, height of the head.
    pub hex: [f64; 2],
    /// ISO 4032: height.
    pub nut: f64,
    /// ISO 4762: head diameter, key, depth of the key. The head is as high as the thread is wide.
    pub socket: [f64; 3],
    /// ISO 10642: sharp head diameter, key, depth of the key.
    pub flat: Option<[f64; 3]>,
}

const fn size(d: f64, pitch: f64, hex: [f64; 2], nut: f64, socket: [f64; 3], flat: Option<[f64; 3]>) -> Size { Size { d, pitch, hex, nut, socket, flat } }

pub const SIZES: [Size; 14] = [
    size(1.6, 0.35, [3.2, 1.1], 1.3, [3.0, 1.5, 0.7], None),
    size(2.0, 0.4, [4.0, 1.4], 1.6, [3.8, 1.5, 1.0], Some([4.7, 1.3, 0.75])),
    size(2.5, 0.45, [5.0, 1.7], 2.0, [4.5, 2.0, 1.1], Some([5.88, 1.5, 1.0])),
    size(3.0, 0.5, [5.5, 2.0], 2.4, [5.5, 2.5, 1.3], Some([6.72, 2.0, 1.1])),
    size(4.0, 0.7, [7.0, 2.8], 3.2, [7.0, 3.0, 2.0], Some([8.96, 2.5, 1.5])),
    size(5.0, 0.8, [8.0, 3.5], 4.7, [8.5, 4.0, 2.5], Some([11.2, 3.0, 1.9])),
    size(6.0, 1.0, [10.0, 4.0], 5.2, [10.0, 5.0, 3.0], Some([13.44, 4.0, 2.2])),
    size(8.0, 1.25, [13.0, 5.3], 6.8, [13.0, 6.0, 4.0], Some([17.92, 5.0, 3.0])),
    size(10.0, 1.5, [16.0, 6.4], 8.4, [16.0, 8.0, 5.0], Some([22.4, 6.0, 3.6])),
    size(12.0, 1.75, [18.0, 7.5], 10.8, [18.0, 10.0, 6.0], Some([26.88, 8.0, 4.3])),
    size(14.0, 2.0, [21.0, 8.8], 12.8, [21.0, 12.0, 7.0], None),
    size(16.0, 2.0, [24.0, 10.0], 14.8, [24.0, 14.0, 8.0], Some([33.6, 10.0, 4.8])),
    size(20.0, 2.5, [30.0, 12.5], 18.0, [30.0, 17.0, 10.0], Some([40.32, 12.0, 5.6])),
    size(24.0, 3.0, [36.0, 15.0], 21.5, [36.0, 19.0, 12.0], None),
];

/// Holes for each of [`SIZES`]: what the screw goes through (ISO 273, medium) and where the head of a socket screw sinks in (DIN 974-1).
const HOLES: [[f64; 2]; 14] = [
    [1.8, 3.5], [2.4, 4.4], [2.9, 5.5], [3.4, 6.5], [4.5, 8.0], [5.5, 10.0], [6.6, 11.0],
    [9.0, 15.0], [11.0, 18.0], [13.5, 20.0], [15.5, 24.0], [17.5, 26.0], [22.0, 33.0], [26.0, 40.0],
];

impl Size {
    fn holes(&self) -> [f64; 2] { SIZES.iter().zip(HOLES).find(|(s, _)| s.d == self.d).map_or([1.1 * self.d, 2.0 * self.d], |h| h.1) }
    /// Diameter of the hole that the screw goes through.
    pub fn through(&self) -> f64 { self.holes()[0] }
    /// Diameter and depth of the place for a socket head, which ends a little below the surface.
    pub fn sunk(&self) -> [f64; 2] { [self.holes()[1], self.d + if self.d < 7.0 { 0.4 } else if self.d < 22.0 { 0.6 } else { 0.8 }] }
}

/// `M8`, or `M8x1` for a finer pitch.
pub fn named(name: &str) -> Result<(&'static Size, f64), Bad> {
    let known = || format!("use one of {}, or a finer pitch such as \"M8x1\"", SIZES.iter().map(|s| format!("M{}", num(s.d))).collect::<Vec<_>>().join(" "));
    let Some(rest) = name.trim().strip_prefix(['M', 'm']) else { return bad(format!("`{name}` is no metric size"), known()) };
    let (d, pitch) = rest.split_once(['x', 'X']).map_or((rest, None), |(d, p)| (d, Some(p)));
    let Some(s) = d.trim().parse::<f64>().ok().and_then(|d| SIZES.iter().find(|s| s.d == d)) else { return bad(format!("there is no size `{name}`"), known()) };
    let Some(p) = pitch else { return Ok((s, s.pitch)) };
    match p.trim().parse::<f64>() {
        Ok(p) if p >= 0.2 && p <= s.pitch => Ok((s, p)),
        _ => bad(format!("`{name}` has no usable pitch"), format!("give 0.2 to {}, or only \"M{}\"", num(s.pitch), num(s.d))),
    }
}

/// A thread of the ISO form: flanks of 60 degrees, an eighth of the pitch flat at the crest.
#[derive(Clone, Copy, Debug)]
pub struct Thread { pub r: f64, pub pitch: f64, depth: f64 }

impl Thread {
    /// On a screw, or if `inner`, what a nut has to be cut with. `gap` makes the nut wider all round.
    pub fn new(d: f64, pitch: f64, inner: bool, gap: f64) -> Result<Thread, Bad> {
        positive("pitch", pitch)?;
        if gap < 0.0 || gap >= pitch / 4.0 { return bad(format!("gap is {}, but must be 0 to a quarter of the pitch", num(gap)), format!("use gap={} at most", num(pitch / 5.0))); }
        // Heights of the form over the height of its sharp triangle: 17/24 on the screw with its
        // round root, 5/8 in the nut.
        let depth = 0.75f64.sqrt() * pitch * if inner { 5.0 / 8.0 } else { 17.0 / 24.0 };
        let t = Thread { r: d / 2.0 + gap, pitch, depth };
        if t.r - depth < 0.2 * t.r { return bad(format!("a pitch of {} is too coarse for a diameter of {}", num(pitch), num(d)), "use a finer pitch"); }
        Ok(t)
    }
    pub fn root(&self) -> f64 { self.r - self.depth }

    /// What is cut out along a helix, and its way from below `from`
    /// to above `to`.
    pub fn groove(&self, from: f64, to: f64) -> (Profile, Path) {
        let (p, t) = (self.pitch, 30f64.to_radians().tan());
        let half = |depth: f64| (0.875 * p - 2.0 * depth * t) / 2.0;
        // A little beyond the crest, so that no face lies in the cylinder.
        let out = -0.05 * p;
        // A sweep puts the outline square to the helix, so it is drawn narrower by as much as it leans.
        let lead = p / TAU;
        let (sin, cos) = (lead / self.root()).atan().sin_cos();
        let c = |depth: f64, up: f64| { let x = self.r - depth; Point2::new(x, up * half(depth) / (cos + sin * lead / x)) };
        let q = [c(self.depth, -1.0), c(out, -1.0), c(out, 1.0), c(self.depth, 1.0)];
        let outer = (0..4).map(|i| Seg2::Line { a: q[i], b: q[(i + 1) % 4] }).collect();
        let frame = Frame::new(Vec3::Z * from, -Vec3::Y, Vec3::X).unwrap_or(Frame::WORLD);
        let path = Path { segs: vec![Seg3::Helix { frame: Frame::WORLD.with_origin(Vec3::Z * from), r: self.root(), pitch: p, turns: (to - from) / p, grow: 0.0 }] };
        (Profile { frame, outer, holes: vec![] }, path)
    }
}

/// In how many pieces a thread of so many turns is made, and the whole turns of each but the last.
pub fn pieces(turns: f64) -> (usize, f64) {
    let n = (turns / 20.0 - 1e-9).ceil().max(1.0);
    (n as usize, (turns / n + 1e-9).floor().max(1.0))
}

/// The half section `[radius, height]` of a turned body as a profile that stands on the x axis.
pub fn turned(points: &[[f64; 2]]) -> Profile {
    let p: Vec<Point2> = points.iter().map(|p| Point2::new(p[0], p[1])).collect();
    let outer = (0..p.len()).filter(|i| p[*i].dist(p[(i + 1) % p.len()]) > 1e-9).map(|i| Seg2::Line { a: p[i], b: p[(i + 1) % p.len()] }).collect();
    Profile { frame: Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).unwrap_or(Frame::WORLD), outer, holes: vec![] }
}

/// A spur gear with involute flanks; a tooth points along x. `inner` is what a ring is cut with:
/// its teeth reach further out by the clearance and less far in. `x` is the profile shift in modules:
/// the teeth sit further out by that much and are thicker at the same circle.
pub fn gear(m: f64, z: usize, angle: f64, inner: bool, gap: f64, x: f64) -> Result<Profile, Bad> {
    positive("m", m)?;
    if !(4..=1000).contains(&z) { return bad(format!("a gear with {z} teeth"), "use 4 to 1000 teeth"); }
    if !(10.0..=35.0).contains(&angle) { return bad(format!("a pressure angle of {}", num(angle)), "use 10 to 35 degrees; 20 is usual"); }
    if !(-1.0..=2.0).contains(&x) { return bad(format!("a profile shift of {}", num(x)), "x= is counted in modules; use -1 to 2"); }
    let a = angle.to_radians();
    let n = z as f64;
    let pitch = m * n / 2.0;
    let base = pitch * a.cos();
    let (tip, root) = if inner { (pitch + (1.25 + x) * m, pitch - (1.0 - x) * m) } else { (pitch + (1.0 + x) * m, pitch - (1.25 - x) * m) };
    if root < 0.1 * m { return bad(format!("nothing is left of a gear with {z} teeth and x={}", num(x)), "use more teeth or a larger x"); }
    if !(0.0..0.5 * m).contains(&gap) { return bad(format!("gap is {}, but must be 0 to half of m", num(gap)), format!("use gap={} or less", num(0.2 * m))); }
    let inv = |a: f64| a.tan() - a;
    // Half of the angle that a tooth takes at the radius `r`. The gap is that of a pair, so half of
    // it goes to each gear; the teeth that a ring is cut with get thicker by it.
    let mid = PI / (2.0 * n) + 2.0 * x * a.tan() / n + if inner { gap } else { -gap } / (4.0 * pitch) + inv(a);
    let half = |r: f64| mid - inv((base / r).min(1.0).acos());
    if half(tip) * tip < 0.02 * m { return bad(format!("the teeth of a gear with {z} teeth and {} degrees end in a point", num(angle)), if x > 0.0 { "use more teeth or a smaller x" } else { "use more teeth or a smaller angle" }); }
    let foot = root.max(base);
    let at = |r: f64, t: f64| { let (s, c) = t.sin_cos(); Point2::new(r * c, r * s) };
    if half(foot) * 2.0 >= TAU / n { return bad(format!("the teeth of a gear with {z} teeth and {} degrees touch at their feet", num(angle)), "use more teeth or a smaller angle"); }
    // The involute starts square to the base circle, so points lie closer there: evenly spaced in
    // the angle that it unrolls.
    const N: usize = 12;
    let roll = |r: f64| ((r / base).powi(2) - 1.0).max(0.0).sqrt();
    let flank: Vec<(f64, f64)> = (0..=N).map(|i| {
        let r = if i == 0 { foot } else if i == N { tip } else { let u = roll(foot) + (roll(tip) - roll(foot)) * i as f64 / N as f64; base * (1.0 + u * u).sqrt() };
        (r, half(r))
    }).collect();
    let mut outer = vec![];
    for k in 0..z {
        let c = TAU * k as f64 / n;
        let next = TAU * ((k + 1) % z) as f64 / n;
        let up: Vec<Vec2> = flank.iter().map(|(r, t)| at(*r, c - t)).collect();
        let down: Vec<Vec2> = flank.iter().rev().map(|(r, t)| at(*r, c + t)).collect();
        let (low, high) = (at(root, c - half(foot)), at(root, c + half(foot)));
        let straight = foot - root > 1e-9;
        if straight { outer.push(Seg2::Line { a: low, b: up[0] }); }
        let end = if straight { high } else { down[N] };
        let (top, turn) = (up[N], down[0]);
        let last = down[N];
        outer.extend([Seg2::Spline(up), Seg2::Arc { a: top, b: turn, center: Point2::ZERO, ccw: true }, Seg2::Spline(down)]);
        if straight { outer.push(Seg2::Line { a: last, b: high }); }
        outer.push(Seg2::Arc { a: end, b: at(if straight { root } else { foot }, next - half(foot)), center: Point2::ZERO, ccw: true });
    }
    Ok(Profile { frame: Frame::WORLD, outer, holes: vec![] })
}

/// How far apart the middles of two gears are when their teeth touch on both sides. The second one is a ring if `inner`.
pub fn gear_dist(m: f64, z: [usize; 2], x: [f64; 2], angle: f64, inner: bool) -> Result<f64, Bad> {
    positive("m", m)?;
    if z.iter().any(|z| !(4..=1000).contains(z)) { return bad("gears have 4 to 1000 teeth", "gear_dist(1,12,30)"); }
    if !(10.0..=35.0).contains(&angle) { return bad(format!("a pressure angle of {}", num(angle)), "use 10 to 35 degrees; 20 is usual"); }
    if x.iter().any(|x| !(-1.0..=2.0).contains(x)) { return bad("a profile shift is counted in modules", "use -1 to 2"); }
    if inner && z[1] <= z[0] { return bad(format!("a ring with {} teeth has no room for a gear with {}", z[1], z[0]), "give the gear first and then the ring: gear_dist(1,12,30,inner=True)"); }
    let own = if inner { -1.0 } else { 1.0 };
    let (n, shift) = (z[1] as f64 + own * z[0] as f64, x[1] + own * x[0]);
    let a = angle.to_radians();
    let inv = |a: f64| a.tan() - a;
    // At their new distance the flanks press on each other at another angle.
    let want = inv(a) + 2.0 * a.tan() * shift / n;
    let (mut low, mut high) = (0.0, 1.2);
    if !(0.0..inv(high)).contains(&want) { return bad(format!("gears with {} and {} teeth cannot run together with these x", z[0], z[1]), "use smaller shifts"); }
    for _ in 0..60 { let mid = (low + high) / 2.0; if inv(mid) < want { low = mid } else { high = mid } }
    // Without a shift the number stays a round one.
    Ok(m * n / 2.0 * if shift == 0.0 { 1.0 } else { a.cos() / low.cos() })
}

/// From this many teeth on a gear runs with any other, without the foot of its teeth being cut away.
pub fn fewest(angle: f64, x: f64) -> usize { (2.0 * (1.0 - x) / angle.to_radians().sin().powi(2)).ceil() as usize }

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape::{seg_ends, signed_area};

    #[test]
    fn gears_close_and_have_the_area_of_their_teeth() {
        for (z, inner, gap, x) in [(8, false, 0.0, 0.0), (17, false, 0.1, 0.0), (24, false, 0.0, 0.0), (42, false, 0.0, 0.0), (60, true, 0.2, 0.0), (60, true, 0.0, 0.0), (10, false, 0.0, 0.4), (30, false, 0.1, -0.5), (60, true, 0.0, 0.7)] {
            let (m, a) = (2.0f64, 20f64.to_radians());
            let g = gear(m, z, 20.0, inner, gap, x).unwrap().outer;
            for i in 0..g.len() { assert_eq!(seg_ends(&g[i]).unwrap().1, seg_ends(&g[(i + 1) % g.len()]).unwrap().0); }
            // Rings of the thickness of all teeth, summed up from the root to the tip.
            let (n, rp) = (z as f64, m * z as f64 / 2.0);
            let (rb, tip, root) = (rp * a.cos(), rp + x * m + if inner { 1.25 * m } else { m }, rp + x * m - if inner { m } else { 1.25 * m });
            let inv = |r: f64| { let x = (rb / r.max(rb)).acos(); x.tan() - x };
            let thick = |r: f64| 2.0 * n * r * (PI / 2.0 / n + 2.0 * x * a.tan() / n + if inner { gap } else { -gap } / 4.0 / rp + a.tan() - a - inv(r));
            let steps = 200_000;
            let area = PI * root * root + (0..steps).map(|i| thick(root + (tip - root) * (i as f64 + 0.5) / steps as f64)).sum::<f64>() * (tip - root) / steps as f64;
            // The sum takes a spline as straight pieces between its points.
            assert!((signed_area(&g) / area - 1.0).abs() < 1e-3, "{z} {inner}: {} {area}", signed_area(&g));
        }
        assert_eq!((fewest(20.0, 0.0), fewest(25.0, 0.0), fewest(20.0, 0.3)), (18, 12, 12));
    }

    /// The numbers of a worked example that many books have: 12 and 24 teeth, x 0.6 and 0.36, module 3.
    #[test]
    fn shifted_gears_have_their_distance() {
        let d = gear_dist(3.0, [12, 24], [0.6, 0.36], 20.0, false).unwrap();
        assert!((d - 56.4999).abs() < 1e-3, "{d}");
        assert_eq!(gear_dist(2.0, [20, 31], [0.2, -0.2], 20.0, false).unwrap(), 51.0);
        assert_eq!(gear_dist(2.0, [20, 60], [0.0, 0.0], 20.0, true).unwrap(), 40.0);
        assert!(gear_dist(1.0, [30, 20], [0.0; 2], 20.0, true).is_err() && gear_dist(1.0, [8, 8], [-1.0; 2], 20.0, false).is_err());
    }

    #[test]
    fn sizes_are_read_and_wrong_ones_named() {
        assert_eq!(named("M8").unwrap().1, 1.25);
        assert_eq!(named("m8x1").unwrap().1, 1.0);
        for n in ["8", "M7", "M8x3", "M8x", "Mx1"] { assert!(named(n).is_err(), "{n}"); }
        for s in &SIZES { assert!(s.through() > s.d && s.sunk()[0] > s.socket[0] && s.sunk()[1] > s.d, "{}", s.d); }
        for s in &SIZES { if let Some([dk, key, t]) = s.flat { assert!(key < dk && t < (dk - s.d) / 2.0, "{}", s.d); } }
    }
}
