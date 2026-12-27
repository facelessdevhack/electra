//! Board-level DFM / physical integrity critic.

mod audit;
pub mod congestion;

pub use audit::{audit, audit_with_field, audit_with_policy};
pub use congestion::{rasterize_hotspots, rasterize_hotspots_radius, weakness_field};
