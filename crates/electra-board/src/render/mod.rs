//! Native SVG renderer for routed boards.
//!
//! Produces a self-contained vector image from the in-memory [`crate::board::Board`] model
//! without any external tool dependency.

pub mod board_svg;

pub use board_svg::{render_board_svg, save_board_svg};
