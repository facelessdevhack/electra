//! Dielectric breakdown, IPC-2221B conductor spacing, Paschen air breakdown, and CAF lifetime.
//!
//! Migrated from `kwavers-driver::physics::dielectric` with Aequitas SI quantities at every
//! physical boundary.
use electra_ac::{Dimensionless, ElectricPotential, Length};
use std::f64::consts::E;

use aequitas::systems::si::{
    constants::STANDARD_ATMOSPHERIC_PRESSURE,
    quantities::Pressure,
    units::{Centimeter, Millimeter},
};

/// Pressure-distance product, coherent unit Pa·m.
pub type PressureDistance = <Pressure as std::ops::Mul<Length>>::Output;

// Aequitas 0.14.0 has no Torr. Use the exact atmosphere definition,
// never conventional millimetres of mercury.
fn torr_cm() -> PressureDistance {
    (STANDARD_ATMOSPHERIC_PRESSURE / 760.) * Length::from_unit::<Centimeter>(1.)
}

// IPC-2221B Table 6-1, column B2. Upper limits are inclusive.
// Keep the calibrated table as quantities, including the voltage thresholds.
fn b2_rows() -> [(ElectricPotential, Length); 9] {
    [
        (15., 0.1),
        (30., 0.1),
        (50., 0.6),
        (100., 0.6),
        (150., 0.6),
        (170., 1.25),
        (250., 1.25),
        (300., 1.25),
        (500., 2.5),
    ]
    .map(|(v, mm)| {
        (
            ElectricPotential::from_base(v),
            Length::from_unit::<Millimeter>(mm),
        )
    })
}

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
    let v = voltage.abs();
    let rows = b2_rows();
    for (upper, spacing) in rows {
        if v <= upper {
            return spacing;
        }
    }
    let (threshold, floor) = rows[8];
    let slope = Length::from_unit::<Millimeter>(0.005) / ElectricPotential::from_base(1.);
    floor + (v - threshold) * slope
}

/// Air breakdown for the product of absolute pressure and gap length.
/// Returns positive infinity below the discharge-sustaining limit.
///
/// ```compile_fail,E0308
/// use aequitas::systems::si::quantities::Pressure;
/// use electra_board_field::dielectric::paschen_breakdown;
/// let _ = paschen_breakdown(Pressure::from_base(101325.));
/// ```
#[must_use]
pub fn paschen_breakdown(pd: PressureDistance) -> ElectricPotential {
    let pd_torr_cm = (pd / torr_cm()).into_base();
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

/// Minimum air breakdown voltage (≈ 305 V for this parameterization) and the pressure-distance product at which it occurs.
#[must_use]
pub fn paschen_min_air() -> (ElectricPotential, PressureDistance) {
    let pd_min = torr_cm() * (E * (1. + 1. / GAMMA_AIR).ln() / A_AIR);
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
