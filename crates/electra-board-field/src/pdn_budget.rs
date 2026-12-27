//! Power-delivery-network (PDN) target-impedance, hold-up, resonance, and cavity-mode budgets.
//!
//! Migrated from `kwavers-driver::physics::pdn` with Aequitas SI quantities at every physical
//! boundary. For multi-branch complex impedance sweeps, see [`crate::pdn`].
use aequitas::systems::si::constants::SPEED_OF_LIGHT;
use aequitas::systems::si::quantities::AngularFrequency;
use electra_ac::{
    Capacitance, Dimensionless, ElectricCurrent, ElectricPotential, ElectricalImpedance, Frequency,
    Inductance, Length, Time,
};

/// Loop inductance per routed length (H/m).
pub type InductancePerLength = <Inductance as std::ops::Div<Length>>::Output;

/// PDN target impedance `Z_target = V_ripple / I_transient`.
///
/// Returns `+∞` for non-positive transient current.
#[must_use]
pub fn target_impedance(
    v_ripple: ElectricPotential,
    i_transient: ElectricCurrent,
) -> ElectricalImpedance {
    let i = i_transient.into_base();
    if !(i.is_finite() && i > 0.) {
        return ElectricalImpedance::from_base(f64::INFINITY);
    }
    ElectricalImpedance::from_base(v_ripple.into_base() / i)
}

/// Bulk hold-up capacitance `C = I · Δt / ΔV` required to limit rail droop to `droop`.
///
/// Returns `+∞` for non-positive droop.
#[must_use]
pub fn holdup_capacitance(
    current: ElectricCurrent,
    duration: Time,
    droop: ElectricPotential,
) -> Capacitance {
    let dv = droop.into_base();
    if !(dv.is_finite() && dv > 0.) {
        return Capacitance::from_base(f64::INFINITY);
    }
    Capacitance::from_base(current.into_base() * duration.into_base() / dv)
}

/// Self-resonant frequency `f_srf = 1 / (2π √(L · C))` of a capacitor with parasitic ESL.
///
/// Returns `+∞` for non-positive inductance or capacitance.
#[must_use]
pub fn self_resonant_frequency(esl: Inductance, capacitance: Capacitance) -> Frequency {
    let l = esl.into_base();
    let c = capacitance.into_base();
    if !(l.is_finite() && l > 0. && c.is_finite() && c > 0.) {
        return Frequency::from_base(f64::INFINITY);
    }
    AngularFrequency::from_base(1. / (l * c).sqrt()).frequency()
}

/// Dominant parallel anti-resonance frequency `f_ar = 1 / (2π √(L_bulk · C_local))` between
/// a bulk and local decoupling capacitor stage.
///
/// Returns `+∞` for non-positive inductance or capacitance.
#[must_use]
pub fn anti_resonance_frequency(l_bulk: Inductance, c_local: Capacitance) -> Frequency {
    self_resonant_frequency(l_bulk, c_local)
}

/// Maximum routed distance from a decoupling capacitor to its bypassed pin so its SRF remains
/// at or above `f_keep`, given loop inductance per unit length (`loop_inductance` in H/m)
/// and fixed mounting inductance `fixed_esl`.
///
/// Returns zero if `fixed_esl` alone exceeds the inductance budget, and `+∞` for degenerate inputs.
///
/// ```compile_fail,E0308
/// use aequitas::systems::si::quantities::{Inductance, Frequency, Capacitance};
/// use electra_board_field::pdn_budget::max_decoupling_distance;
/// let l = Inductance::from_base(1e-9);
/// let _ = max_decoupling_distance(Capacitance::from_base(1e-7), Frequency::from_base(1e7), l, l);
/// ```
#[must_use]
pub fn max_decoupling_distance(
    capacitance: Capacitance,
    f_keep: Frequency,
    loop_inductance: InductancePerLength,
    fixed_esl: Inductance,
) -> Length {
    let c = capacitance.into_base();
    let f = f_keep.into_base();
    if !(c.is_finite()
        && c > 0.
        && f.is_finite()
        && f > 0.
        && loop_inductance.into_base().is_finite()
        && loop_inductance.into_base() > 0.)
    {
        return Length::from_base(f64::INFINITY);
    }
    let w = AngularFrequency::from_frequency(f_keep).into_base();
    let l_budget = 1. / (w * w * c);
    let trace_budget = l_budget - fixed_esl.into_base();
    if trace_budget <= 0. {
        return Length::default();
    }
    Inductance::from_base(trace_budget) / loop_inductance
}

/// Rectangular power-plane cavity resonance `f_mn = c / (2 √ε_r) · √((m/a)² + (n/b)²)` for mode
/// `(m, n)`.
///
/// Returns `+∞` for non-positive dimensions or permittivity.
#[must_use]
pub fn plane_resonance(a: Length, b: Length, er: Dimensionless, m: u32, n: u32) -> Frequency {
    let am = a.into_base();
    let bm = b.into_base();
    let eps = er.into_base();
    if !(am.is_finite() && am > 0. && bm.is_finite() && bm > 0. && eps.is_finite() && eps > 0.) {
        return Frequency::from_base(f64::INFINITY);
    }
    let c = *SPEED_OF_LIGHT.as_base();
    let term = (f64::from(m) / am).powi(2) + (f64::from(n) / bm).powi(2);
    Frequency::from_base(c / (2. * eps.sqrt()) * term.sqrt())
}

/// PDN impedance magnitude `|Z(f)|` of a parallel capacitor bank at frequency `freq`.
///
/// Each entry in `caps` is `(capacitance, esr, esl)` and is modelled as series
/// `ESR + j(ω·ESL − 1/(ω·C))`, delegated to [`electra_ac::pdn::parallel_impedance_of`].
/// Returns `+∞` for an empty bank, non-positive frequency, or open/out-of-range result.
#[must_use]
pub fn pdn_impedance_at_freq(
    caps: &[(Capacitance, ElectricalImpedance, Inductance)],
    freq: Frequency,
) -> ElectricalImpedance {
    let f_hz = freq.into_base();
    if caps.is_empty() || !(f_hz.is_finite() && f_hz > 0.) {
        return ElectricalImpedance::from_base(f64::INFINITY);
    }
    let branches = caps
        .iter()
        .filter_map(|&(c, esr, esl)| electra_ac::pdn::SeriesCapacitor::new(c, esr, esl).ok());
    match electra_ac::pdn::parallel_impedance_of(branches, freq) {
        Ok(electra_ac::PortImpedance::Finite(z)) => {
            let v = z.into_base();
            let mag = v.re.hypot(v.im);
            if mag.is_finite() {
                ElectricalImpedance::from_base(mag)
            } else {
                ElectricalImpedance::from_base(f64::INFINITY)
            }
        }
        Ok(electra_ac::PortImpedance::Open) | Err(_) => {
            ElectricalImpedance::from_base(f64::INFINITY)
        }
    }
}
