//! A small language in which LLMs write CAD models, and its incremental runner.
//!
//! `docs/LANGUAGE.md` is the reference. [`Runner::run`] takes a script and returns a
//! [`Report`]; [`Runner::go_on`] takes one that was sent in parts, a [`Talk`]; [`check`] finds
//! mistakes without running; [`format`] prints a script in the canonical style. The runner
//! works with anything that implements [`Kernel`].
pub mod ast;
mod build;
mod check;
mod deep;
mod diag;
mod drawing;
mod dxf;
mod engine;
mod eval;
mod exec;
mod flat;
mod format;
mod graph;
mod forming;
mod hash;
mod hull;
pub mod kernel;
mod lex;
pub mod nurbs;
mod parse;
mod recorder;
mod rounded;
mod run;
pub mod select;
mod shape;
pub mod sheet;
mod sig;
mod sketch;
mod sketching;
mod stock;
mod svg;
mod table;
mod talk;
mod text;
mod trim;
mod value;
pub mod world;

pub use check::{check, check_in, check_with};
pub use diag::Diag;
pub use drawing::Step;
pub use engine::Stats;
pub use eval::Limits;
pub use format::format;
pub use kern_form;
pub use kern_math as math;
pub use kernel::{Cancel, Ctx, Kernel, KernelError};
pub use parse::{Parsed, parse};
pub use recorder::{Recorder, Solid};
pub use run::{ExportFile, Options, Report, Runner, format_of};
pub use talk::{Talk, imports};
pub use world::{Words, World};

/// Every name the language defines, for editors and tests: functions, methods (with a
/// leading dot), selector words and constants.
pub fn vocabulary() -> Vec<String> {
    let calls = Words::core().sigs.iter().map(sig::Sig::word);
    calls.chain(sig::WORDS.iter().chain(&sig::CONSTANTS).map(|w| w.to_string())).collect()
}
