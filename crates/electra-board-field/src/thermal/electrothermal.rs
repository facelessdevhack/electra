//! Electro-thermal Poisson solver and source-field builders.

use crate::ampacity::CopperWeight;
use crate::planar::{deposit, relax};
use aequitas::systems::si::quantities::{
    ElectricCurrent, Length, Power, TemperatureDifference, ThermalConductivity,
    VolumetricPowerDensity,
};
use electra_ac::conductor::Resistivity;
use electra_board::board::{Board, NetId};
use electra_board::geom::GridSpec;
use electra_board::place::{Component, FootprintDef};

use super::{HeatTransferCoefficient, ThermalField, joule_source};

/// Solve `-∇²T + βT = q / k_eff` on the grid with Dirichlet `T = 0` on the board boundary,
/// by Gauss–Seidel relaxation.
///
/// Here `β = 2 · h_conv / (k_eff · thickness)` models top and bottom surface convection.
#[must_use]
pub fn solve_poisson(
    spec: GridSpec,
    volumetric_source: &[VolumetricPowerDensity],
    k_eff: ThermalConductivity,
    thickness: Length,
    h_conv: HeatTransferCoefficient,
    iters: usize,
) -> ThermalField {
    let h = spec.pitch.length().into_base();
    let h2 = h * h;
    let k = k_eff.into_base();
    let th = thickness.into_base();
    let hc = h_conv.into_base();

    if !(k.is_finite() && k > 0.0) {
        return ThermalField {
            spec,
            temp_rise: vec![TemperatureDifference::default(); spec.nx * spec.ny],
        };
    }

    let beta = if th.is_finite() && th > 0.0 && hc.is_finite() && hc >= 0.0 {
        (2.0 * hc) / (k * th)
    } else {
        0.0
    };
    let denom = 4.0 + beta * h2;
    let t = relax(spec, denom, iters, |i| {
        h2 * volumetric_source.get(i).map_or(0.0, |q| q.into_base() / k)
    });
    ThermalField {
        spec,
        temp_rise: t
            .into_iter()
            .map(TemperatureDifference::from_base)
            .collect(),
    }
}

/// Solve `-∇²T + βT = q / k_eff` using a Proteus-validated [`proteus::ThermalConductivity`].
#[must_use]
pub fn solve_poisson_with_material(
    spec: GridSpec,
    volumetric_source: &[VolumetricPowerDensity],
    k_eff: proteus::ThermalConductivity<f64>,
    thickness: Length,
    h_conv: HeatTransferCoefficient,
    iters: usize,
) -> ThermalField {
    solve_poisson(
        spec,
        volumetric_source,
        k_eff.into_quantity(),
        thickness,
        h_conv,
        iters,
    )
}

/// Build the volumetric heat-generation field `q` (`W/m³`) from placed components, spreading each
/// component's dissipation uniformly over its courtyard cells.
#[must_use]
pub fn power_source(
    spec: GridSpec,
    comps: &[Component],
    lib: &[FootprintDef],
    watts: impl Fn(&FootprintDef) -> Power,
    thickness: Length,
) -> Vec<VolumetricPowerDensity> {
    let pitch = spec.pitch.length();
    let volume = pitch * pitch * thickness;
    let q = deposit(
        spec,
        comps,
        lib,
        |fp| watts(fp).into_base(),
        volume.into_base(),
    );
    q.into_iter()
        .map(VolumetricPowerDensity::from_base)
        .collect()
}

/// Solve temperature rise using actual dissipation. Area and normalized placement
/// weights cannot be supplied to the power callback.
///
/// ```compile_fail,E0308
/// use aequitas::systems::si::quantities::{Area,Length, ThermalConductivity};
/// use electra_board::geom::GridSpec;
/// use electra_board_field::thermal::{solve_board,HeatTransferCoefficient};
/// fn invalid(spec:GridSpec) {
///     let _ = solve_board(spec, &[], &[], |_| Area::from_base(16e-6),
///         ThermalConductivity::from_base(20.),Length::from_base(0.0016),
///         HeatTransferCoefficient::from_base(10.),150);
/// }
/// ```
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn solve_board(
    spec: GridSpec,
    comps: &[Component],
    lib: &[FootprintDef],
    watts: impl Fn(&FootprintDef) -> Power,
    k_eff: ThermalConductivity,
    thickness: Length,
    h_conv: HeatTransferCoefficient,
    iters: usize,
) -> ThermalField {
    let q = power_source(spec, comps, lib, watts, thickness);
    solve_poisson(spec, &q, k_eff, thickness, h_conv, iters)
}

/// Convenience: solve the board's steady-state temperature-rise field using a Proteus-validated
/// [`proteus::ThermalConductivity`].
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn solve_board_with_material(
    spec: GridSpec,
    comps: &[Component],
    lib: &[FootprintDef],
    watts: impl Fn(&FootprintDef) -> Power,
    k_eff: proteus::ThermalConductivity<f64>,
    thickness: Length,
    h_conv: HeatTransferCoefficient,
    iters: usize,
) -> ThermalField {
    solve_board(
        spec,
        comps,
        lib,
        watts,
        k_eff.into_quantity(),
        thickness,
        h_conv,
        iters,
    )
}

/// Electro-thermal solve: device dissipation plus track Joule heating in one temperature field.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn solve_electrothermal(
    spec: GridSpec,
    comps: &[Component],
    lib: &[FootprintDef],
    board: &Board<GridSpec>,
    watts: impl Fn(&FootprintDef) -> Power,
    current: impl Fn(NetId) -> ElectricCurrent,
    copper: CopperWeight,
    resistivity: Resistivity,
    k_eff: ThermalConductivity,
    thickness: Length,
    h_conv: HeatTransferCoefficient,
    iters: usize,
) -> ThermalField {
    let mut q = power_source(spec, comps, lib, watts, thickness);
    let j = joule_source(spec, board, current, copper, resistivity, thickness);
    for (a, b) in q.iter_mut().zip(j.iter()) {
        *a += *b;
    }
    solve_poisson(spec, &q, k_eff, thickness, h_conv, iters)
}
