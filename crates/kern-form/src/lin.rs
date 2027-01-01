//! Small dense systems.

/// Rows one after the other.
#[derive(Clone, Debug)]
pub struct Mat { pub m: usize, pub n: usize, pub a: Vec<f64> }

impl Mat {
    pub fn new(m: usize, n: usize) -> Self { Self { m, n, a: vec![0.0; m * n] } }
    pub fn row(&self, i: usize) -> &[f64] { &self.a[i * self.n..(i + 1) * self.n] }
    pub fn row_mut(&mut self, i: usize) -> &mut [f64] { let n = self.n; &mut self.a[i * n..(i + 1) * n] }
    pub fn push(&mut self, r: &[f64]) { self.a.extend_from_slice(r); self.m += 1; }
    pub fn turned(&self) -> Self { let mut t = Self::new(self.n, self.m); for i in 0..self.m { for j in 0..self.n { t.a[j * self.m + i] = self.a[i * self.n + j]; } } t }
    pub fn times(&self, o: &Self) -> Self {
        let mut r = Self::new(self.m, o.n);
        for i in 0..self.m { let out = &mut r.a[i * o.n..(i + 1) * o.n]; for (k, x) in self.row(i).iter().enumerate() { if *x != 0.0 { for (o, y) in out.iter_mut().zip(o.row(k)) { *o += x * y; } } } }
        r
    }
}

/// `x` with `e x = f` that makes `a x - b` smallest, for each column of `f` and `b`. Also gives how far `e x = f` is missed where its rows contradict each other.
pub fn solve(e: &Mat, f: &Mat, a: &Mat, b: &Mat) -> (Mat, f64) {
    let n = e.n;
    let rhs = f.n;
    // Householder on the columns of e turned, the longest first: e^T P = Q R. Each row of `t` is one such column.
    let mut t = e.clone();
    let mut order: Vec<usize> = (0..e.m).collect();
    let mut vs: Vec<Vec<f64>> = vec![];
    let most = (0..t.m).map(|i| t.row(i).iter().map(|x| x * x).sum::<f64>()).fold(0.0, f64::max).sqrt();
    let mut rank = 0;
    for k in 0..n.min(t.m) {
        let (at, len) = (k..t.m).map(|i| (i, t.row(i)[k..].iter().map(|x| x * x).sum::<f64>())).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap_or((k, 0.0));
        let len = len.sqrt();
        if len <= 1e-10 * most { break; }
        if at != k { for j in 0..n { t.a.swap(k * n + j, at * n + j); } order.swap(k, at); }
        let mut v = t.row(k)[k..].to_vec();
        v[0] += len.copysign(v[0]);
        let s = 2.0 / v.iter().map(|x| x * x).sum::<f64>();
        for i in k..t.m { let r = &mut t.row_mut(i)[k..]; let d = s * r.iter().zip(&v).map(|(x, y)| x * y).sum::<f64>(); for (x, y) in r.iter_mut().zip(&v) { *x -= d * y; } }
        let q = s.sqrt();
        for x in &mut v { *x *= q; }
        vs.push(v);
        rank += 1;
    }
    // R^T y = P^T f
    let mut y = Mat::new(n, rhs);
    for i in 0..rank {
        let mut r = f.row(order[i]).to_vec();
        for j in 0..i { let l = t.row(i)[j]; for (r, y) in r.iter_mut().zip(y.row(j)) { *r -= l * y; } }
        let d = t.row(i)[i];
        for (o, r) in y.row_mut(i).iter_mut().zip(&r) { *o = r / d; }
    }
    let mut miss: f64 = 0.0;
    for i in rank..e.m { let mut r = f.row(order[i]).to_vec(); for j in 0..rank { let l = t.row(i)[j]; for (r, y) in r.iter_mut().zip(y.row(j)) { *r -= l * y; } } miss = r.iter().fold(miss, |m, x| m.max(x.abs())); }
    // a Q, whose right part belongs to what is free.
    let mut aq = a.clone();
    for i in 0..aq.m { let r = aq.row_mut(i); for (k, v) in vs.iter().enumerate() { let d: f64 = r[k..].iter().zip(v).map(|(x, y)| x * y).sum(); for (x, y) in r[k..].iter_mut().zip(v) { *x -= d * y; } } }
    let free = n - rank;
    if free > 0 {
        let mut g = Mat::new(aq.m, free);
        let mut h = b.clone();
        for i in 0..aq.m { let r = aq.row(i); g.row_mut(i).copy_from_slice(&r[rank..]); for (k, x) in r[..rank].iter().enumerate() { if *x != 0.0 { for (o, y) in h.row_mut(i).iter_mut().zip(y.row(k)) { *o -= x * y; } } } }
        let z = least(g, h);
        for i in 0..free { y.row_mut(rank + i).copy_from_slice(z.row(i)); }
    }
    // Back: x = Q y.
    for k in (0..rank).rev() {
        let v = &vs[k];
        let mut d = vec![0.0; rhs];
        for (i, x) in v.iter().enumerate() { for (d, y) in d.iter_mut().zip(y.row(k + i)) { *d += x * y; } }
        for (i, x) in v.iter().enumerate() { for (y, d) in y.row_mut(k + i).iter_mut().zip(&d) { *y -= x * d; } }
    }
    (y, miss)
}

/// The `x` that makes `g x - h` smallest.
fn least(g: Mat, h: Mat) -> Mat {
    let (n, rhs) = (g.n, h.n);
    let (mut g, mut h) = (g.turned(), h.turned());
    let m = g.n;
    for k in 0..n.min(m) {
        let mut v = g.row(k)[k..].to_vec();
        let len = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        if len == 0.0 { continue; }
        v[0] += len.copysign(v[0]);
        let s = 2.0 / v.iter().map(|x| x * x).sum::<f64>();
        let turn = |r: &mut [f64]| { let d = s * r.iter().zip(&v).map(|(x, y)| x * y).sum::<f64>(); for (x, y) in r.iter_mut().zip(&v) { *x -= d * y; } };
        for i in k..n { turn(&mut g.row_mut(i)[k..]); }
        for i in 0..rhs { turn(&mut h.row_mut(i)[k..]); }
    }
    let most = (0..n.min(m)).map(|k| g.row(k)[k].abs()).fold(0.0, f64::max);
    let mut x = Mat::new(n, rhs);
    for k in (0..n.min(m)).rev() {
        let d = g.row(k)[k];
        if d.abs() <= 1e-13 * most { continue; }
        for c in 0..rhs { let mut s = h.row(c)[k]; for j in k + 1..n { s -= g.row(j)[k] * x.a[j * rhs + c]; } x.a[k * rhs + c] = s / d; }
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn nearest_on_a_line() {
        // x + y = 2 twice over, nearest to (3, 0): (2.5, -0.5).
        let e = Mat { m: 2, n: 2, a: vec![1.0, 1.0, 2.0, 2.0] };
        let f = Mat { m: 2, n: 1, a: vec![2.0, 4.0] };
        let a = Mat { m: 2, n: 2, a: vec![1.0, 0.0, 0.0, 1.0] };
        let (x, miss) = solve(&e, &f, &a, &Mat { m: 2, n: 1, a: vec![3.0, 0.0] });
        assert!((x.a[0] - 2.5).abs() < 1e-14 && (x.a[1] + 0.5).abs() < 1e-14 && miss < 1e-14);
        assert!(solve(&e, &Mat { m: 2, n: 1, a: vec![2.0, 5.0] }, &a, &Mat { m: 2, n: 1, a: vec![3.0, 0.0] }).1 > 0.1);
    }
}
