//! Copper ampacity, skin depth, AC foil resistance, electromigration, and via mechanics.
//!
//! Migrated from `kwavers-driver::physics::ampacity` with Aequitas SI quantities at every
//! physical boundary.
use aequitas::systems::si::constants::{
    BOLTZMANN_CONSTANT, ELEMENTARY_CHARGE, VACUUM_PERMEABILITY,
};
use electra_ac::{
    Dimensionless, ElectricCurrent, ElectricalImpedance, Frequency, Length, TemperatureDifference,
    ThermodynamicTemperature,
    conductor::{ANNEALED_COPPER_RESISTIVITY, Resistivity},
};
use electra_board::{
    board::{Board, NetId},
    geom::Nm,
};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Nominal copper foil thickness per oz/ft² weight (1 oz ≈ 34.8 µm).
pub const COPPER_OZ_THICKNESS: Length = Length::from_base(34.8e-6);

/// Exact international mil in metres (0.001 in = 25.4 µm).
const METERS_PER_MIL: f64 = 0.0254e-3;

/// Copper foil thickness for a copper weight in oz/ft².
///
/// Returns zero for non-positive or non-finite copper weight.
#[inline]
#[must_use]
pub fn copper_thickness(copper_oz: f64) -> Length {
    if !(copper_oz.is_finite() && copper_oz > 0.) {
        return Length::default();
    }
    Length::from_base(copper_oz * COPPER_OZ_THICKNESS.into_base())
}

/// Minimum IPC-2221 track width for `current` at temperature rise `temp_rise`.
///
/// Uses the IPC-2221 curve `I = k · ΔT^0.44 · A^0.725` with `k = 0.048` for external layers
/// and `k = 0.024` for internal layers (`A` in mil²). Returns `Nm(0)` for non-positive inputs.
#[must_use]
pub fn ipc2221_min_width(
    current: ElectricCurrent,
    temp_rise: TemperatureDifference,
    copper_oz: f64,
    internal: bool,
) -> Nm {
    let i_a = current.into_base();
    let dt = temp_rise.into_base();
    let t_m = copper_thickness(copper_oz).into_base();
    if !(i_a.is_finite() && i_a > 0. && dt.is_finite() && dt > 0. && t_m > 0.) {
        return Nm(0);
    }
    let k = if internal { 0.024 } else { 0.048 };
    let area_mil2 = (i_a / (k * dt.powf(0.44))).powf(1. / 0.725);
    let thickness_mil = t_m / METERS_PER_MIL;
    let width_mil = area_mil2 / thickness_mil;
    Nm::from_mm(width_mil * (METERS_PER_MIL * 1e3))
}

/// Current density in A/mm² for a track carrying `current` with width `width` and `copper_oz` foil.
///
/// Returns `+∞` if cross-sectional area is non-positive.
#[must_use]
pub fn current_density_a_per_mm2(current: ElectricCurrent, width: Length, copper_oz: f64) -> f64 {
    let w_mm = width.into_base() * 1e3;
    let t_mm = copper_thickness(copper_oz).into_base() * 1e3;
    let area_mm2 = w_mm * t_mm;
    if !(area_mm2.is_finite() && area_mm2 > 0.) {
        return f64::INFINITY;
    }
    current.into_base() / area_mm2
}

/// A net whose narrowest routed track falls below the IPC-2221 minimum width for its current.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AmpacityDeficit {
    /// Under-sized net identifier.
    pub net: NetId,
    /// Narrowest routed track width on the net.
    pub actual: Length,
    /// Minimum required track width from IPC-2221.
    pub required: Length,
}

/// Check every routed net on `board` against its IPC-2221 minimum width requirement.
///
/// Results are returned in ascending [`NetId`] order.
pub fn ampacity_check<S>(
    board: &Board<S>,
    current: impl Fn(NetId) -> ElectricCurrent,
    temp_rise: TemperatureDifference,
    copper_oz: f64,
    internal: bool,
) -> Vec<AmpacityDeficit> {
    let mut narrowest: BTreeMap<u32, i64> = BTreeMap::new();
    for t in &board.tracks {
        narrowest
            .entry(t.net.0)
            .and_modify(|w| *w = (*w).min(t.width.0))
            .or_insert(t.width.0);
    }
    let mut deficits = Vec::new();
    for (id, width_nm) in narrowest {
        let net = NetId(id);
        let required_nm = ipc2221_min_width(current(net), temp_rise, copper_oz, internal);
        if width_nm < required_nm.0 {
            deficits.push(AmpacityDeficit {
                net,
                actual: Nm(width_nm).length(),
                required: required_nm.length(),
            });
        }
    }
    deficits
}

/// Electromagnetic skin depth `δ = √(ρ / (π f μ₀))` for a non-magnetic conductor (`μ_r = 1`).
///
/// Returns `+∞` for non-positive or non-finite frequency.
#[inline]
#[must_use]
pub fn skin_depth(frequency: Frequency, resistivity: Resistivity) -> Length {
    let f = frequency.into_base();
    let rho = resistivity.into_base();
    if !(f.is_finite() && f > 0. && rho.is_finite() && rho >= 0.) {
        return Length::from_base(f64::INFINITY);
    }
    let mu0 = *VACUUM_PERMEABILITY.as_base();
    Length::from_base((rho / (PI * f * mu0)).sqrt())
}

/// Skin depth of IACS annealed copper (`ρ = 1.7241e-8 Ω·m` at 20 °C, [`ANNEALED_COPPER_RESISTIVITY`]).
#[inline]
#[must_use]
pub fn copper_skin_depth(frequency: Frequency) -> Length {
    skin_depth(frequency, ANNEALED_COPPER_RESISTIVITY)
}

/// AC/DC resistance ratio for a flat foil carrying current on both faces:
/// `(t / (2δ)) · coth(t / (2δ))`, clamped to `>= 1`.
#[must_use]
pub fn foil_ac_resistance_factor(
    thickness: Length,
    frequency: Frequency,
    resistivity: Resistivity,
) -> Dimensionless {
    let delta = skin_depth(frequency, resistivity).into_base();
    let t = thickness.into_base();
    if !(delta.is_finite() && delta > 0. && t.is_finite() && t > 0.) {
        return Dimensionless::from_base(1.);
    }
    let u = t / (2. * delta);
    let ratio = if u < 1e-3 { 1. } else { (u / u.tanh()).max(1.) };
    Dimensionless::from_base(ratio)
}

/// Relative electromigration mean-time-to-failure from Black's equation:
/// `MTTF / MTTF_ref = (J_ref / J)^n · exp((E_a / k_B) · (1/T - 1/T_ref))`.
///
/// Current densities are in any consistent unit (e.g. A/mm²), and `ea_ev` is activation energy
/// in electron-volts (typically `≈ 0.9 eV` for copper). Returns `+∞` for non-positive inputs.
#[must_use]
pub fn black_mttf_relative(
    j_ref_a_per_mm2: f64,
    t_ref: ThermodynamicTemperature,
    j_a_per_mm2: f64,
    temp: ThermodynamicTemperature,
    n: f64,
    ea_ev: f64,
) -> Dimensionless {
    let tr = t_ref.into_base();
    let tk = temp.into_base();
    if !(j_a_per_mm2 > 0. && j_ref_a_per_mm2 > 0. && tk > 0. && tr > 0.) {
        return Dimensionless::from_base(f64::INFINITY);
    }
    let kb_ev = *BOLTZMANN_CONSTANT.as_base() / *ELEMENTARY_CHARGE.as_base();
    let ratio =
        (j_ref_a_per_mm2 / j_a_per_mm2).powf(n) * ((ea_ev / kb_ev) * (1. / tk - 1. / tr)).exp();
    Dimensionless::from_base(ratio)
}

/// Radial annular ring width `(diameter - drill) / 2` of a plated via or through-hole pad.
#[inline]
#[must_use]
pub fn annular_ring(diameter: Length, drill: Length) -> Length {
    Length::from_base(0.5 * (diameter.into_base() - drill.into_base()))
}

/// Plated-through-hole aspect ratio `board_thickness / drill`.
///
/// Returns `+∞` for non-positive drill diameter.
#[inline]
#[must_use]
pub fn pth_aspect_ratio(board_thickness: Length, drill: Length) -> Dimensionless {
    let d = drill.into_base();
    if !(d.is_finite() && d > 0.) {
        return Dimensionless::from_base(f64::INFINITY);
    }
    Dimensionless::from_base(board_thickness.into_base() / d)
}

/// DC resistance `R = ρ · l / (w · t)` of a copper track of `length`, `width`, copper weight
/// `copper_oz` (oz/ft²), and conductor `resistivity`.
///
/// Returns `0 Ω` for non-positive or non-finite geometry.
#[must_use]
pub fn track_resistance(
    length: Length,
    width: Length,
    copper_oz: f64,
    resistivity: Resistivity,
) -> ElectricalImpedance {
    let l = length.into_base();
    let w = width.into_base();
    let t = copper_thickness(copper_oz).into_base();
    let rho = resistivity.into_base();
    if !(l.is_finite()
        && l > 0.
        && w.is_finite()
        && w > 0.
        && t > 0.
        && rho.is_finite()
        && rho >= 0.)
    {
        return ElectricalImpedance::default();
    }
    ElectricalImpedance::from_base(rho * l / (w * t))
}
