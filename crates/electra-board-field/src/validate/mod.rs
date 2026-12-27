//! Whole-design physics validation checks, via census, and transmission-line length checks.

pub mod board_checks;
pub mod check;
pub mod transmission_line;

pub use board_checks::{
    ViaCensus, core_checks, group_skew, microvia_aspect_check, min_hv_spacing, net_length,
    via_census, worst_ampacity_margin,
};
pub use check::{Bound, Check, PhysicsReport, Readout};
pub use transmission_line::{
    TransmissionLineViolation, check_transmission_line_lengths, transmission_line_threshold,
};
