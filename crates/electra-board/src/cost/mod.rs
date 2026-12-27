//! The physics-guided cost seam.
//!
//! [`RoutingCost`] is the extension point that makes this router *physics-guided*: the
//! negotiated-congestion search multiplies a node's congestion penalty by its **base cost**, and
//! the base cost is where design intent lives. [`PhysicsCost`] folds high-voltage creepage,
//! layer affinity, high-speed edge clearance, and reference-plane quality into that base cost so
//! the constraints *shape* the route instead of rejecting it after the fact.
//!
//! # Proximity hazard model
//!
//! The `lv_field` and `hv_field` arrays are computed using a **sum-weighted proximity** kernel:
//! each nearby pad contributes a linear ramp decaying from 1 at the pad centre to 0 at the
//! creepage clearance distance. Summing over all pads in a domain accumulates hazard when a
//! cluster of power pads surrounds a candidate cell — even if no single pad is individually
//! dominant. The sum is clamped to `[0, 1]` so the cost multiplier `1 + creepage_weight × hazard`
//! stays in the same range as the nearest-pad model.
//!
//! # Module layout
//!
//! * `routing_cost` — the dependency-inversion trait [`RoutingCost`].
//! * `physics` — [`PhysicsCost`] and its precomputed-field builder [`PhysicsCost::new`].
//! * `geometry_modulated` — pure-geometry penalty kernels aggregated into precomputed fields.
//! * `adapter` — the `impl RoutingCost for PhysicsCost` bridge.

pub mod adapter;
pub mod geometry_modulated;
pub mod physics;
pub mod routing_cost;

pub use physics::PhysicsCost;
pub use routing_cost::RoutingCost;
