//! Electro-thermal Poisson solver and source-field builders.

use aequitas::systems::si::quantities::{
    ElectricCurrent, Length, Power, TemperatureDifference, ThermalConductivity,
    VolumetricPowerDensity,
};
use electra_ac::conductor::Resistivity;
use electra_board::board::{Board, NetId};
use electra_board::geom::{GridSpec, Nm};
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
    let (nx, ny) = (spec.nx, spec.ny);
    let h = spec.pitch.length().into_base();
    let h2 = h * h;
    let k = k_eff.into_base();
    let th = thickness.into_base();
    let hc = h_conv.into_base();

    let mut temp_rise = vec![TemperatureDifference::from_base(0.0); nx * ny];
    if !(k.is_finite() && k > 0.0) {
        return ThermalField { spec, temp_rise };
    }

    let beta = if th.is_finite() && th > 0.0 && hc.is_finite() && hc >= 0.0 {
        (2.0 * hc) / (k * th)
    } else {
        0.0
    };
    let denom = 4.0 + beta * h2;
    if nx >= 3 && ny >= 3 && denom > 0.0 {
        for _ in 0..iters {
            for iy in 1..(ny - 1) {
                for ix in 1..(nx - 1) {
                    let i = iy * nx + ix;
                    let f_i = volumetric_source.get(i).map_or(0.0, |q| q.into_base() / k);
                    let sum = temp_rise[i - 1].into_base()
                        + temp_rise[i + 1].into_base()
                        + temp_rise[i - nx].into_base()
                        + temp_rise[i + nx].into_base()
                        + h2 * f_i;
                    temp_rise[i] = TemperatureDifference::from_base(sum / denom);
                }
            }
        }
    }
    ThermalField { spec, temp_rise }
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
    let mut q = vec![VolumetricPowerDensity::from_base(0.0); spec.nx * spec.ny];
    let cell_area = spec.pitch.length().into_base().powi(2);
    let vol = cell_area * thickness.into_base();
    if !(vol.is_finite() && vol > 0.0) {
        return q;
    }

    for c in comps {
        if c.fp >= lib.len() {
            continue;
        }
        let p = watts(&lib[c.fp]).into_base();
        if !(p.is_finite() && p > 0.0) {
            continue;
        }
        let rect = c.courtyard(lib);
        let cells = spec.cells_in_rect(
            c.placement.pos,
            Nm((rect.max.x - rect.min.x).0 / 2),
            Nm((rect.max.y - rect.min.y).0 / 2),
        );
        if cells.is_empty() {
            continue;
        }
        let p_per_cell = p / cells.len() as f64;
        let q_cell = VolumetricPowerDensity::from_base(p_per_cell / vol);
        for (ix, iy) in cells {
            q[iy * spec.nx + ix] += q_cell;
        }
    }

    q
}

/// Convenience: solve the board's steady-state temperature-rise field from placed components.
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
    copper_oz: f64,
    resistivity: Resistivity,
    k_eff: ThermalConductivity,
    thickness: Length,
    h_conv: HeatTransferCoefficient,
    iters: usize,
) -> ThermalField {
    let mut q = power_source(spec, comps, lib, watts, thickness);
    let j = joule_source(spec, board, current, copper_oz, resistivity, thickness);
    for (a, b) in q.iter_mut().zip(j.iter()) {
        *a += *b;
    }
    solve_poisson(spec, &q, k_eff, thickness, h_conv, iters)
}
