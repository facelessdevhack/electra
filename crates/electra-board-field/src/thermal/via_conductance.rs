//! Thermal-via conductance to an inner/back copper plane.

use std::f64::consts::PI;

use aequitas::systems::si::quantities::{Length, ThermalConductivity};

use super::ThermalConductance;

/// Thermal conductance provided by `n` parallel copper-plated thermal vias of `drill`, `plating`,
/// and `board_thickness` with copper thermal conductivity `k_cu`.
///
/// Each via is modelled as a hollow copper barrel of cross-sectional area `π · drill · plating`.
#[must_use]
pub fn thermal_via_conductance(
    n: usize,
    drill: Length,
    plating: Length,
    board_thickness: Length,
    k_cu: ThermalConductivity,
) -> ThermalConductance {
    let d = drill.into_base();
    let p = plating.into_base();
    let t = board_thickness.into_base();
    let k = k_cu.into_base();
    if n == 0
        || !(d.is_finite()
            && d > 0.0
            && p.is_finite()
            && p > 0.0
            && t.is_finite()
            && t > 0.0
            && k.is_finite()
            && k > 0.0)
    {
        return ThermalConductance::default();
    }
    let area = PI * d * p;
    let g_one = k * area / t;
    ThermalConductance::from_base(g_one * n as f64)
}

/// Thermal conductance of `n` parallel copper-plated thermal vias using a Proteus-validated
/// [`proteus::ThermalConductivity`].
#[must_use]
pub fn thermal_via_conductance_with_material(
    n: usize,
    drill: Length,
    plating: Length,
    board_thickness: Length,
    k_cu: proteus::ThermalConductivity<f64>,
) -> ThermalConductance {
    thermal_via_conductance(n, drill, plating, board_thickness, k_cu.into_quantity())
}
