//! Placement-to-routing co-optimization loop, configuration, hooks, and outcome reporting.

pub mod config;
pub mod cooptimize;
mod density;
pub mod metrics;
pub mod result;
pub mod search;

pub use config::{
    CoOpt, CoOptHooks, DomainAudit, DomainAuditHook, NoDomainAudit, role_footprint_dissipation,
};
pub use cooptimize::{cooptimize, cooptimize_with, cooptimize_with_audit};
pub use density::density_potential;
pub use metrics::{apply_density_equalization, grid_occupancy_shorts, layers_used};
pub use result::CoOptResult;
pub use search::{
    ParetoBoardCandidate, cooptimize_min_area, cooptimize_min_area_with,
    cooptimize_min_area_with_audit, cooptimize_min_layers, cooptimize_min_layers_with,
    cooptimize_min_layers_with_audit, cooptimize_pareto, cooptimize_pareto_with_audit,
};
