//! Placement-to-routing co-optimization loop, configuration, and outcome reporting.

pub mod config;
pub mod cooptimize;
pub mod result;

pub use config::{CoOpt, role_footprint_dissipation};
pub use cooptimize::{cooptimize, cooptimize_min_area, cooptimize_min_layers};
pub use result::CoOptResult;
