//! Placement-to-routing co-optimization loop, configuration, hooks, and outcome reporting.

pub mod config;
pub mod cooptimize;
pub mod result;

pub use config::{CoOpt, CoOptHooks, DomainAuditHook, role_footprint_dissipation};
pub use cooptimize::{
    apply_density_equalization, cooptimize, cooptimize_min_area, cooptimize_min_area_with,
    cooptimize_min_layers, cooptimize_min_layers_with, cooptimize_with, grid_occupancy_shorts,
    layers_used,
};
pub use result::CoOptResult;
