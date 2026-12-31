//! Form design. A cage of flat faces stands for a soft surface, which turns into exact patches for a solid.
//! No kernel is needed for any of it.
pub mod cap;
pub mod lin;
pub mod net;
pub mod skin;
pub mod star;
pub use net::{Flaw, Net, Weights};
