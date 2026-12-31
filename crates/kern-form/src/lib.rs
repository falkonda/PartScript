//! Form design. A cage of flat faces stands for a soft surface, which turns into exact patches for a solid.
//! No kernel is needed for any of it.
pub mod cage;
pub mod cap;
pub mod lin;
pub mod look;
pub mod net;
pub mod skin;
pub mod star;
pub mod start;
pub mod text;
pub mod view;
pub use cage::Cage;
pub use kern_math::{Frame, Transform, Vec3};
pub use net::{Flaw, Net, Weights};
