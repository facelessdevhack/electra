//! Placement energy: the DFM best practices as a single cost function the annealer minimises.
//!
//! Each term is in millimetre units (areas in mm²) so the weights are dimensionless and comparable;
//! the annealer works on the weighted total.

pub mod compute;
pub mod config;
pub(super) mod connectivity;
pub(super) mod floorplan;
pub(crate) mod geom;
pub(super) mod proximity;
pub(super) mod thermal;

pub use compute::energy;
pub use config::{Axis, CongestionField, EnergyTerms, PlaceConfig, PlaceWeights};
