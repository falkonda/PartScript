//! What is worked out about a body when somebody asks for it first, and then kept.
use std::sync::OnceLock;

/// Like a `OnceLock`, but nobody waits in it for somebody else's work.
///
/// Work on many cores is why. A thread that weighs a body hands parts of the work to others, and takes any other job while
/// it waits for them. If that job asks for the weight of the same body, a `OnceLock` lets the thread wait for itself
/// forever. Here it works the value out once more, which comes to the same, and the first one that is ready stays.
pub struct Worked<T>(OnceLock<T>);

impl<T> Worked<T> {
    pub const fn new() -> Self { Self(OnceLock::new()) }
    pub fn get(&self) -> Option<&T> { self.0.get() }
    pub fn get_or(&self, work: impl FnOnce() -> T) -> &T {
        if let Some(v) = self.0.get() { return v; }
        // To its end in any case: a failure because somebody gave up must not be kept.
        let v = crate::fail::shared(work);
        self.0.get_or_init(|| v)
    }
}

#[cfg(test)]
mod tests {
    use super::Worked;
    use crate::{Body, Occt};
    use kern_script::kernel::Kernel;
    use kern_script::{Options, Runner};
    use rayon::prelude::*;
    use std::sync::mpsc::channel;
    use std::time::Duration;

    #[test]
    fn work_may_ask_for_its_own_value() {
        let w = Worked::new();
        assert_eq!(*w.get_or(|| { w.get_or(|| 7); 7 }), 7);
        assert_eq!(*w.get_or(|| unreachable!()), 7);
    }

    /// Three jobs ask for the sizes of each body. It has enough faces to be weighed on all cores, so a thread that waits in
    /// the middle of the first job takes another one of them.
    #[test]
    fn some_jobs_measure_one_body() {
        let (done, wait) = channel();
        std::thread::spawn(move || {
            let r = Runner::new(Occt).run("b=box(80,80,4)\nb.hole(3,at=grid(8,8,9))", &Options::default());
            assert!(r.ok(), "{r}");
            let one = &r.bodies.iter().find(|b| b.0 == "b").unwrap().1[0];
            let want = Occt.mass(one).unwrap().volume;
            for _ in 0..20 {
                let bodies: Vec<Body> = (0..40).map(|_| Body::made(one.shape.clone(), 1)).collect();
                bodies.par_iter().with_max_len(1).for_each(|b| {
                    let all = || b.info().unwrap().mass.volume;
                    let ((x, y), z) = rayon::join(|| rayon::join(all, all), || b.mass().unwrap().volume);
                    assert_eq!([x, y, z], [want; 3]);
                });
            }
            done.send(()).unwrap();
        });
        wait.recv_timeout(Duration::from_secs(120)).expect("the jobs wait for each other");
    }
}
