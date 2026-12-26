//! Analytical signal-integrity (Hammerstad/Wadell impedance, skew, crosstalk, rise-time loss)
//! and EMI / switching-loss estimates.
//!
//! Migrated from `kwavers-driver::physics::{si, emi}` with Aequitas SI quantities at every
//! physical boundary. For quasi-static 2D BEM RLGC extraction, see [`crate::trace`].
use crate::ampacity::copper_thickness;
use aequitas::systems::si::{
    constants::{SPEED_OF_LIGHT, VACUUM_PERMEABILITY},
    quantities::{Area, ElectricCharge},
};
use electra_ac::{
    Capacitance, Dimensionless, ElectricCurrent, ElectricPotential, ElectricalImpedance, Frequency,
    Inductance, Length, Power, Time, conductor::ANNEALED_COPPER_RESISTIVITY,
};
use std::f64::consts::PI;

/// Effective relative permittivity `ε_eff` of a microstrip of width `w` over height `h`
/// in substrate `er` (Hammerstad).
#[must_use]
pub fn microstrip_effective_er(w: Length, h: Length, er: Dimensionless) -> Dimensionless {
    let wh = (w.into_base() / h.into_base()).max(1e-6);
    let e = er.into_base();
    let eeff = 0.5 * (e + 1.) + 0.5 * (e - 1.) / (1. + 12. / wh).sqrt();
    Dimensionless::from_base(eeff)
}

/// Characteristic impedance of a single-ended microstrip (Hammerstad).
#[must_use]
pub fn microstrip_impedance(w: Length, h: Length, er: Dimensionless) -> ElectricalImpedance {
    let wh = (w.into_base() / h.into_base()).max(1e-6);
    let sq_eeff = microstrip_effective_er(w, h, er).into_base().sqrt();
    let z = if wh <= 1. {
        60. / sq_eeff * (8. / wh + 0.25 * wh).ln()
    } else {
        120. * PI / (sq_eeff * (wh + 1.393 + 0.667 * (wh + 1.444).ln()))
    };
    ElectricalImpedance::from_base(z)
}

/// Characteristic impedance of a centered stripline between planes separated by `b` (Wadell).
///
/// Returns zero for non-positive geometry/permittivity or traces wider than the valid log domain.
#[must_use]
pub fn stripline_impedance(
    w: Length,
    t: Length,
    b: Length,
    er: Dimensionless,
) -> ElectricalImpedance {
    let bm = b.into_base();
    let eps = er.into_base();
    if !(bm > 0. && eps > 0.) {
        return ElectricalImpedance::default();
    }
    let w_eff = 0.8 * w.into_base() + t.into_base();
    let arg = 4. * bm / (0.67 * PI * w_eff.max(1e-12));
    if arg <= 1. {
        return ElectricalImpedance::default();
    }
    ElectricalImpedance::from_base(60. / eps.sqrt() * arg.ln())
}

/// Empirical backward (near-end) crosstalk coupling `k ≈ 1 / (1 + (s / h)²)` between two
/// parallel microstrips at center spacing `spacing` over height `height`.
#[must_use]
pub fn crosstalk_coupling(spacing: Length, height: Length) -> Dimensionless {
    let hm = height.into_base();
    if !(hm.is_finite() && hm > 0.) {
        return Dimensionless::from_base(1.);
    }
    let r = spacing.into_base() / hm;
    Dimensionless::from_base(1. / (1. + r * r))
}

/// Differential (odd-mode) impedance `2 · Z₀ · (1 - k)` of a loosely-coupled microstrip pair.
#[must_use]
pub fn differential_microstrip_impedance(
    w: Length,
    h: Length,
    s: Length,
    er: Dimensionless,
) -> ElectricalImpedance {
    let z0 = microstrip_impedance(w, h, er).into_base();
    let k = crosstalk_coupling(s, h).into_base();
    ElectricalImpedance::from_base(2. * z0 * (1. - k))
}

/// Upper target line impedance `z_driver · (1 + Γ_max) / (1 - Γ_max)` for reflection coefficient
/// bound `max_reflection`.
#[must_use]
pub fn branch_match_impedance(
    z_driver: ElectricalImpedance,
    max_reflection: Dimensionless,
) -> ElectricalImpedance {
    let g = max_reflection.into_base();
    if !(g > 0. && g < 1.) {
        return z_driver;
    }
    ElectricalImpedance::from_base(z_driver.into_base() * (1. + g) / (1. - g))
}

/// Channel operating margin `20 log₁₀(signal / noise)` in dB (`-∞` on non-positive inputs).
#[must_use]
pub fn channel_operating_margin_db(signal: ElectricPotential, noise: ElectricPotential) -> f64 {
    let s = signal.into_base();
    let n = noise.into_base();
    if !(s > 0. && n > 0.) {
        return f64::NEG_INFINITY;
    }
    20. * (s / n).log10()
}

/// Propagation delay `length · √ε_eff / c` along a microstrip of given geometry and length.
#[must_use]
pub fn microstrip_propagation_delay(
    length: Length,
    w: Length,
    h: Length,
    er: Dimensionless,
) -> Time {
    let sq_eeff = microstrip_effective_er(w, h, er).into_base().sqrt();
    let c = *SPEED_OF_LIGHT.as_base();
    Time::from_base(length.into_base() * sq_eeff / c)
}

/// True if the propagation-delay skew between lengths `len_a` and `len_b` is at most `budget`.
#[must_use]
pub fn within_skew(
    len_a: Length,
    len_b: Length,
    w: Length,
    h: Length,
    er: Dimensionless,
    budget: Time,
) -> bool {
    let diff = Length::from_base((len_a.into_base() - len_b.into_base()).abs());
    microstrip_propagation_delay(diff, w, h, er).into_base() <= budget.into_base()
}

/// Linearized 10–90% rise-time degradation estimate (ps/m) from skin-effect and dielectric loss
/// referenced to a 1 GHz bandwidth product (`0.35 / 1 GHz`).
#[must_use]
pub fn risetime_degradation_ps_per_m(
    w: Length,
    h: Length,
    er: Dimensionless,
    tan_delta: Dimensionless,
    freq: Frequency,
    copper_oz: f64,
) -> f64 {
    let f_hz = freq.into_base();
    if !(f_hz.is_finite() && f_hz > 0.) {
        return 0.;
    }
    let eeff = microstrip_effective_er(w, h, er).into_base();
    let c = *SPEED_OF_LIGHT.as_base();
    let rho = ANNEALED_COPPER_RESISTIVITY.into_base();
    let mu0 = *VACUUM_PERMEABILITY.as_base();
    let t_cu = copper_thickness(copper_oz).into_base();
    let rs = (PI * f_hz * mu0 * rho).sqrt();
    let z0 = microstrip_impedance(w, h, er).into_base().max(1.);
    let r_prime = rs / (w.into_base() + t_cu).max(1e-12);
    let alpha_c = r_prime / (2. * z0);
    let alpha_d = PI * f_hz * eeff.sqrt() * tan_delta.into_base() / c;
    (alpha_c + alpha_d) * (0.35 / 1e9) * 1e12
}

/// Peak capacitive drive current `I = C · dV / dt`. Returns `+∞` for non-positive rise time.
#[must_use]
pub fn capacitive_drive_current(
    capacitance: Capacitance,
    dv: ElectricPotential,
    risetime: Time,
) -> ElectricCurrent {
    let tr = risetime.into_base();
    if !(tr.is_finite() && tr > 0.) {
        return ElectricCurrent::from_base(f64::INFINITY);
    }
    ElectricCurrent::from_base(capacitance.into_base() * dv.into_base() / tr)
}

/// Inductive switching-node overshoot `V = L · dI / dt`. Returns `+∞` for non-positive rise time.
#[must_use]
pub fn inductive_overshoot(
    inductance: Inductance,
    current: ElectricCurrent,
    risetime: Time,
) -> ElectricPotential {
    let tr = risetime.into_base();
    if !(tr.is_finite() && tr > 0.) {
        return ElectricPotential::from_base(f64::INFINITY);
    }
    ElectricPotential::from_base(inductance.into_base() * current.into_base() / tr)
}

/// Dynamic capacitive switching power `P = f · C · V²`.
#[must_use]
pub fn switching_loss(
    freq: Frequency,
    capacitance: Capacitance,
    voltage: ElectricPotential,
) -> Power {
    let v = voltage.into_base();
    Power::from_base(freq.into_base() * capacitance.into_base() * v * v)
}

/// Gate-drive power `P = Q_g · V_drive · f`.
#[must_use]
pub fn gate_drive_power(qg: ElectricCharge, v_drive: ElectricPotential, freq: Frequency) -> Power {
    Power::from_base(qg.into_base() * v_drive.into_base() * freq.into_base())
}

/// Diode reverse-recovery loss `P = Q_rr · V · f`.
#[must_use]
pub fn reverse_recovery_loss(
    qrr: ElectricCharge,
    voltage: ElectricPotential,
    freq: Frequency,
) -> Power {
    Power::from_base(qrr.into_base() * voltage.into_base() * freq.into_base())
}

/// First-order CISPR-22 small-loop radiated electric field in dBµV/m at distance `distance`:
/// `E = (μ₀ · π / c) · f² · A · I / r`.
///
/// Returns `-∞` for non-positive inputs.
#[must_use]
pub fn radiated_emi_dbuv_m(
    freq: Frequency,
    loop_area: Area,
    peak_current: ElectricCurrent,
    distance: Length,
) -> f64 {
    let f = freq.into_base();
    let a = loop_area.into_base();
    let i = peak_current.into_base();
    let r = distance.into_base();
    if !(f > 0. && a > 0. && i > 0. && r > 0.) {
        return f64::NEG_INFINITY;
    }
    let factor = *VACUUM_PERMEABILITY.as_base() * PI / *SPEED_OF_LIGHT.as_base();
    let e_v_m = factor * f * f * a * i / r;
    let e_uv_m = e_v_m * 1e6;
    if e_uv_m <= 0. {
        f64::NEG_INFINITY
    } else {
        20. * e_uv_m.log10()
    }
}
