//! Dielectric breakdown, IPC-2221B conductor spacing, Paschen air breakdown, and CAF lifetime.
//!
//! Migrated from `kwavers-driver::physics::dielectric` with Aequitas SI quantities at every
//! physical boundary.
use electra_ac::{Dimensionless, ElectricPotential, Length};
use std::f64::consts::E;

/// Upper row voltage (V, DC or AC peak) and B2 spacing (mm), IPC-2221B Table 6-1
/// (external conductors, uncoated, sea level to 3050 m).
const B2_ROWS_MM: [(f64, f64); 9] = [
    (15., 0.1),
    (30., 0.1),
    (50., 0.6),
    (100., 0.6),
    (150., 0.6),
    (170., 1.25),
    (250., 1.25),
    (300., 1.25),
    (500., 2.5),
];

/// Per-volt increment above 500 V (mm/V) from IPC-2221B Table 6-1 note.
const B2_MM_PER_VOLT_ABOVE_500: f64 = 0.005;

/// Air Paschen constants: saturation ionization rate `(cm·Torr)⁻¹`, mobility `V/(cm·Torr)`,
/// and secondary-electron emission coefficient.
const A_AIR: f64 = 15.;
const B_AIR: f64 = 365.;
const GAMMA_AIR: f64 = 0.01;

/// IPC-2221B Table 6-1 column B2 minimum uncoated external conductor spacing for `voltage`.
///
/// Above 500 V, spacing grows linearly at `0.005 mm/V` from the 500 V floor of `2.5 mm`.
#[must_use]
pub fn ipc2221_min_spacing(voltage: ElectricPotential) -> Length {
    let v = voltage.into_base().abs();
    let mm = B2_ROWS_MM
        .iter()
        .find(|&&(upper, _)| v <= upper)
        .map_or_else(
            || 2.5 + (v - 500.) * B2_MM_PER_VOLT_ABOVE_500,
            |&(_, spacing_mm)| spacing_mm,
        );
    Length::from_base(mm * 1e-3)
}

/// Paschen breakdown voltage for an air gap at pressure-distance product `pd_torr_cm` (Torr·cm).
///
/// Returns `+∞` below the discharge-sustaining limit where breakdown cannot occur.
#[must_use]
pub fn paschen_breakdown(pd_torr_cm: f64) -> ElectricPotential {
    if !(pd_torr_cm.is_finite() && pd_torr_cm > 0.) {
        return ElectricPotential::from_base(f64::INFINITY);
    }
    let ln_term = (1. + 1. / GAMMA_AIR).ln().ln();
    let denom = (A_AIR * pd_torr_cm).ln() - ln_term;
    if denom <= 0. {
        return ElectricPotential::from_base(f64::INFINITY);
    }
    ElectricPotential::from_base(B_AIR * pd_torr_cm / denom)
}

/// Minimum air breakdown voltage (≈ 327 V) and the `pd` (Torr·cm) at which it occurs.
#[must_use]
pub fn paschen_min_air() -> (ElectricPotential, f64) {
    let pd_min = E * (1. + 1. / GAMMA_AIR).ln() / A_AIR;
    (paschen_breakdown(pd_min), pd_min)
}

/// True if `|voltage|` exceeds the Paschen minimum for air (so gas breakdown is physically possible).
#[must_use]
pub fn air_breakdown_possible(voltage: ElectricPotential) -> bool {
    voltage.into_base().abs() > paschen_min_air().0.into_base()
}

/// Relative conductive-anodic-filament (CAF) time-to-failure (Rudra / IPC-TR-476 scaling):
/// `TTF / TTF_ref = (spacing / s_ref)² · (v_ref / voltage)`.
///
/// Values `> 1` indicate greater lifetime margin than the reference. Returns `+∞` for non-positive
/// inputs.
#[must_use]
pub fn caf_ttf_relative(
    s_ref: Length,
    v_ref: ElectricPotential,
    spacing: Length,
    voltage: ElectricPotential,
) -> Dimensionless {
    let sr = s_ref.into_base();
    let vr = v_ref.into_base();
    let s = spacing.into_base();
    let v = voltage.into_base();
    if !(s > 0. && v > 0. && sr > 0. && vr > 0.) {
        return Dimensionless::from_base(f64::INFINITY);
    }
    Dimensionless::from_base((s / sr).powi(2) * (vr / v))
}
