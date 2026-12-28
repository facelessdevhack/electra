//! Area-weighted placement potential, independent of dissipation and material properties.
use crate::planar::{deposit, relax};
use aequitas::systems::si::{
    quantities::{Dimensionless, Length},
    units::{Meter, Millimeter},
};
use electra_board::{
    geom::GridSpec,
    place::{Component, FootprintDef},
};

fn weight(fp: &FootprintDef) -> Dimensionless {
    let (w, h) = fp.courtyard;
    let mm = Length::from_unit::<Millimeter>(1.);
    (w.length() * h.length()) / (mm * mm)
}

/// Dimensionless placement potential in row-major order. Each square millimetre
/// contributes one unit of weight, spread uniformly over the courtyard cells.
///
/// For pitch h in units of one metre, the screened stencil has diagonal
/// 4 + 625 h² and source gain 31.25 per unit of cell weight. The scale matters
/// for the gradient cutoff and the peak tie-break, even after feedback normalization.
/// Preserve the original factorization and Gauss–Seidel dependencies for reproducible placement.
#[must_use]
pub fn density_potential(
    spec: GridSpec,
    comps: &[Component],
    lib: &[FootprintDef],
) -> Vec<Dimensionless> {
    let h = (spec.pitch.length() / Length::from_unit::<Meter>(1.)).into_base();
    let h2 = h * h;
    let mut rhs = deposit(spec, comps, lib, |fp| weight(fp).into_base(), h2 * 0.0016);
    for x in &mut rhs {
        *x = h2 * (*x / 20.);
    }
    relax(spec, 4. + 625. * h2, 150, |i| rhs[i])
        .into_iter()
        .map(Dimensionless::from_base)
        .collect()
}
