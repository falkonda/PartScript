//! Errors of the port as one line for the script.
use kern_script::kernel::{Ctx, KernelError, KResult};
use std::cell::Cell;
use std::fmt::Debug;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Once, OnceLock};

pub type Res<T> = KResult<T>;

/// With `KERN_DEBUG` set, the port's own words go to standard error.
pub fn note(what: &str, detail: &dyn Debug) {
    static ON: OnceLock<bool> = OnceLock::new();
    if *ON.get_or_init(|| std::env::var_os("KERN_DEBUG").is_some()) { eprintln!("[kern-occt] {what}: {detail:?}"); }
}

pub trait Explain<T> {
    fn because(self, what: &str) -> Res<T>;
}

impl<T, E: Debug> Explain<T> for Result<T, E> {
    fn because(self, what: &str) -> Res<T> { self.map_err(|e| { note(what, &e); KernelError::failed(what) }) }
}

impl<T> Explain<T> for Option<T> {
    fn because(self, what: &str) -> Res<T> { self.ok_or_else(|| KernelError::failed(what)) }
}

thread_local! { static QUIET: Cell<bool> = const { Cell::new(false) }; }

/// Runs a call into the port. A panic in there is an error like any other.
pub fn guard<T>(what: &str, f: impl FnOnce() -> Res<T>) -> Res<T> {
    static HOOK: Once = Once::new();
    HOOK.call_once(|| {
        let old = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| if QUIET.get() { note("panic", &info.to_string()) } else { old(info) }));
    });
    let before = QUIET.replace(true);
    let r = catch_unwind(AssertUnwindSafe(f));
    QUIET.set(before);
    r.unwrap_or_else(|why| Err(if why.is::<occt_parallel::Stopped>() { KernelError::cancelled() } else { KernelError::failed(what) }))
}

/// The same for work that may last long: it ends soon after the run is cancelled, also inside the port.
pub fn stoppable<T>(cx: &Ctx, f: impl FnOnce() -> Res<T>) -> Res<T> {
    let cancel = cx.cancel.clone();
    let r = occt_parallel::stoppable(std::sync::Arc::new(move || cancel.is_cancelled()), f);
    // Something may have been taken for a failure on the way up.
    if cx.cancel.is_cancelled() { return Err(KernelError::cancelled()); }
    r.unwrap_or_else(|_| Err(KernelError::cancelled()))
}

/// For loops on the cores that the whole program shares: while a thread waits there, it does jobs of others, which must not end
/// when this work does.
pub fn shared<T>(f: impl FnOnce() -> T) -> T { occt_parallel::unasked(f) }

/// A length as it is shown in a message.
pub fn short(x: f64) -> String {
    let y = format!("{:.4}", x);
    let y = y.trim_end_matches('0').trim_end_matches('.');
    if y == "-0" || y.is_empty() { "0".into() } else { y.into() }
}
