//! EKV 2.6 charge-based continuous MOSFET compact model with Cryo-CMOS (4 K – 300 K) physics.
//!
//! Unlike piecewise Level-1 (Shichman–Hodges) models, EKV 2.6 expresses drain current via a
//! single `C^infinity`-smooth analytical law spanning weak (subthreshold), moderate, and strong
//! inversion symmetrically in source and drain (referred to the local bulk substrate):
//! - Pinch-off voltage `V_P = V_G - V_{T0} - phi - gamma * [sqrt(V_G - V_{T0} + (sqrt(phi) + gamma/2)^2) - (sqrt(phi) + gamma/2)]`
//!   (smoothed below cutoff so `V_P` stays `C^infinity`).
//! - Slope factor `n = 1 + gamma / (2 sqrt(V_P + phi + 4 U_T))`.
//! - Normalized forward and reverse currents:
//!   `i_f = [ln(1 + exp((V_P - V_S) / (2 U_T)))]^2`,
//!   `i_r = [ln(1 + exp((V_P - V_D) / (2 U_T)))]^2`.
//! - Drain current `I_D = 2 n beta U_T^2 (i_f - i_r) * (1 + lambda |V_D - V_S|)` (smoothly
//!   regularized at `V_D = V_S`).
//!
//! Cryo-CMOS extension (4 K – 300 K, Beckers et al. 2018; Bohuslavskyi et al. 2019):
//! - Band-tail subthreshold swing saturation: effective thermal voltage
//!   `U_{T,eff}(T) = (k_B / q) * sqrt(T^2 + T_0^2)` (prevents unphysical `0.8 mV/dec` swing at
//!   4 K, matching experimental `10–20 mV/dec` floor).
//! - Cryogenic threshold voltage shift `V_{T0}(T) = V_{T0,ref} + dv_t_cryo * (1 - T / T_ref)`
//!   (bandgap widening + freeze-out).
//! - Phonon-to-Coulomb mobility enhancement `beta(T) = beta_ref * (T / T_ref)^{-alpha_mu} / (1 + (T_coulomb / T)^2)`.
//!
//! References:
//! - C. C. Enz, F. Krummenacher & E. A. Vittoz, *Analog Integr. Circuits Signal Process.* 8:83–114 (1995).
//! - A. Beckers et al., *IEEE Trans. Electron Devices* 65(9):3617–3625 (2018).
use super::{ChannelGain, PerVolt, Polarity, ThermodynamicTemperature, not_negative, positive};
use crate::{Capacitance, Dimensionless, ElectricConductance, ElectricCurrent, ElectricPotential};
use aequitas::systems::si::constants::{BOLTZMANN_CONSTANT, ELEMENTARY_CHARGE};

const K_OVER_Q: f64 = *BOLTZMANN_CONSTANT.as_base() / *ELEMENTARY_CHARGE.as_base();

/// Cryogenic temperature-scaling parameters for Cryo-CMOS operation (4 K – 300 K).
#[derive(Clone, Copy, Debug)]
pub struct CryoCmosParams {
    /// Reference calibration temperature `T_ref` (typically `300.15 K`).
    pub t_ref: ThermodynamicTemperature,
    /// Band-tail saturation temperature `T_0` (`0 K` disables saturation -> standard classical `kT/q`;
    /// typically `35–60 K` for bulk/FD-SOI Cryo-CMOS giving `~10–15 mV/dec` swing at 4 K).
    pub subthreshold_floor_temp: ThermodynamicTemperature,
    /// Threshold voltage increase from `T_ref` down to `0 K` (`>= 0`, typically `0.10–0.20 V` for bulk Si).
    pub threshold_shift_0k: ElectricPotential,
    /// Phonon-scattering mobility exponent `alpha_mu` (`>= 0`, typically `1.2–1.5`).
    pub mobility_exponent: Dimensionless,
    /// Coulomb-scattering crossover temperature `T_coulomb` (`>= 0`, typically `20–40 K`; `0 K` disables rollover).
    pub coulomb_crossover_temp: ThermodynamicTemperature,
}

impl Default for CryoCmosParams {
    /// Standard room-temperature EKV 2.6 without cryogenic corrections (`T_0 = 0`, `dv_t = 0`, `alpha = 0`).
    fn default() -> Self {
        Self {
            t_ref: ThermodynamicTemperature::from_base(300.15),
            subthreshold_floor_temp: ThermodynamicTemperature::from_base(0.0),
            threshold_shift_0k: ElectricPotential::from_base(0.0),
            mobility_exponent: Dimensionless::from_base(0.0),
            coulomb_crossover_temp: ThermodynamicTemperature::from_base(0.0),
        }
    }
}

impl CryoCmosParams {
    /// Typical 28 nm / 40 nm bulk Cryo-CMOS calibration (`T_0 = 45 K`, `+0.15 V` `V_th` shift at 4 K,
    /// mobility peak near `35 K`).
    #[must_use]
    pub fn bulk_si_cryo() -> Self {
        Self {
            t_ref: ThermodynamicTemperature::from_base(300.15),
            subthreshold_floor_temp: ThermodynamicTemperature::from_base(45.0),
            threshold_shift_0k: ElectricPotential::from_base(0.15),
            mobility_exponent: Dimensionless::from_base(1.3),
            coulomb_crossover_temp: ThermodynamicTemperature::from_base(25.0),
        }
    }
}

/// Parameters of an EKV 2.6 (+ optional Cryo-CMOS) MOSFET.
#[derive(Clone, Copy, Debug)]
pub struct EkvSpec {
    /// N-channel or P-channel polarity.
    pub polarity: Polarity,
    /// Nominal zero-bias threshold voltage `V_{T0}` at `T_ref` (`> 0` magnitude for both N and P).
    pub threshold: ElectricPotential,
    /// Transconductance parameter `beta = mu * C_ox * W / L` at `T_ref` (`A/V^2`).
    pub gain: ChannelGain,
    /// Body-effect factor `gamma` in `V^{1/2}` (`>= 0`, typically `0.3–0.8`).
    pub body_gamma_sqrt_v: f64,
    /// Bulk Fermi potential `phi = 2 phi_F` (`> 0`, typically `0.6–0.9 V`).
    pub surface_potential: ElectricPotential,
    /// Channel-length modulation parameter `lambda` (`1/V`, `>= 0`).
    pub modulation: PerVolt,
    /// Total oxide capacitance `C_ox_tot = C_ox * W * L` (`>= 0`) for intrinsic charge storage.
    pub oxide_capacitance: Capacitance,
    /// Gate-source / gate-drain overlap capacitance `C_ov` per side (`>= 0`).
    pub overlap_capacitance: Capacitance,
    /// Optional Cryo-CMOS temperature scaling parameters.
    pub cryo: CryoCmosParams,
}

impl Default for EkvSpec {
    fn default() -> Self {
        Self {
            polarity: Polarity::N,
            threshold: ElectricPotential::from_base(0.5),
            gain: ChannelGain::from_base(1e-3),
            body_gamma_sqrt_v: 0.5,
            surface_potential: ElectricPotential::from_base(0.7),
            modulation: PerVolt::from_base(0.02),
            oxide_capacitance: Capacitance::from_base(0.0),
            overlap_capacitance: Capacitance::from_base(0.0),
            cryo: CryoCmosParams::default(),
        }
    }
}

/// Evaluated EKV 2.6 operating point in physical SI quantities.
#[derive(Clone, Copy, Debug)]
pub struct EkvPoint {
    /// Drain-to-source current `I_D`.
    pub drain_current: ElectricCurrent,
    /// Gate transconductance `g_m = dI_D / dV_G`.
    pub transconductance: ElectricConductance,
    /// Drain-source output conductance `g_ds = dI_D / dV_D`.
    pub output_conductance: ElectricConductance,
    /// Bulk transconductance `g_mb = dI_D / dV_B`.
    pub bulk_transconductance: ElectricConductance,
    /// Pinch-off voltage `V_P` referenced to bulk.
    pub pinch_off: ElectricPotential,
    /// Subthreshold slope factor `n`.
    pub slope_factor: Dimensionless,
    /// Normalized forward inversion coefficient `i_f` (`< 0.1` weak, `0.1..10` moderate, `> 10` strong).
    pub inversion_forward: Dimensionless,
    /// Normalized reverse inversion coefficient `i_r`.
    pub inversion_reverse: Dimensionless,
}

/// Validated EKV 2.6 + Cryo-CMOS MOSFET model evaluated at a fixed operating temperature `T`.
#[derive(Clone, Copy, Debug)]
pub struct EkvMosfet {
    sign: f64,
    vt0: f64,
    beta: f64,
    gamma: f64,
    phi: f64,
    lambda: f64,
    u_t: f64,
    c_ox: f64,
    c_gso: f64,
    c_gdo: f64,
}

impl EkvMosfet {
    /// Construct and temperature-scale an EKV 2.6 / Cryo-CMOS model at `temperature`.
    #[must_use]
    pub fn new(spec: &EkvSpec, temperature: ThermodynamicTemperature) -> Option<Self> {
        let t = temperature.into_base();
        let t_ref = spec.cryo.t_ref.into_base();
        let t0 = spec.cryo.subthreshold_floor_temp.into_base();
        let dv_t0 = spec.cryo.threshold_shift_0k.into_base();
        let alpha_mu = spec.cryo.mobility_exponent.into_base();
        let t_coul = spec.cryo.coulomb_crossover_temp.into_base();

        if !positive(t)
            || !positive(t_ref)
            || !not_negative(t0)
            || !dv_t0.is_finite()
            || !not_negative(alpha_mu)
            || !not_negative(t_coul)
        {
            return None;
        }

        let vt_ref = spec.threshold.into_base();
        let beta_ref = spec.gain.into_base();
        let gamma = spec.body_gamma_sqrt_v;
        let phi = spec.surface_potential.into_base();
        let lambda = spec.modulation.into_base();
        let c_ox = spec.oxide_capacitance.into_base();
        let c_ov = spec.overlap_capacitance.into_base();

        if !vt_ref.is_finite()
            || !positive(beta_ref)
            || !not_negative(gamma)
            || !positive(phi)
            || !not_negative(lambda)
            || !not_negative(c_ox)
            || !not_negative(c_ov)
        {
            return None;
        }

        // Cryo-CMOS effective thermal voltage: U_{T,eff} = (k_B / q) * sqrt(T^2 + T_0^2).
        let u_t = K_OVER_Q * t.hypot(t0);
        // Cryogenic threshold shift: linear rise from T_ref down to 0 K.
        let vt0 = vt_ref + dv_t0 * (1.0 - t / t_ref);
        // Phonon-to-Coulomb mobility scaling (normalized so beta(T_ref) == beta_ref when t_coul == 0).
        let phonon = (t / t_ref).powf(-alpha_mu);
        let coulomb = (1.0 + (t_coul / t_ref).powi(2)) / (1.0 + (t_coul / t).powi(2));
        let beta = beta_ref * phonon * coulomb;

        Some(Self {
            sign: spec.polarity.sign(),
            vt0,
            beta,
            gamma,
            phi,
            lambda,
            u_t,
            c_ox,
            c_gso: c_ov,
            c_gdo: c_ov,
        })
    }

    /// Override independent gate-source and gate-drain overlap capacitances (used by SPICE
    /// `.model LEVEL=55` cards when `CGSO` and `CGDO` differ).
    #[must_use]
    pub(crate) fn with_overlap_capacitances(mut self, c_gso: f64, c_gdo: f64) -> Option<Self> {
        if !not_negative(c_gso) || !not_negative(c_gdo) {
            return None;
        }
        self.c_gso = c_gso;
        self.c_gdo = c_gdo;
        Some(self)
    }

    /// Polarity sign (`+1` for NMOS, `-1` for PMOS).
    #[must_use]
    pub(crate) fn sign(&self) -> f64 {
        self.sign
    }

    /// Effective threshold voltage `V_{T0}(T)` at the model's temperature.
    #[must_use]
    pub fn threshold(&self) -> ElectricPotential {
        ElectricPotential::from_base(self.vt0)
    }

    /// Effective thermal voltage `U_{T,eff}(T)` (including Cryo-CMOS band-tail saturation).
    #[must_use]
    pub fn effective_thermal_voltage(&self) -> ElectricPotential {
        ElectricPotential::from_base(self.u_t)
    }

    /// Subthreshold swing `S = n * U_{T,eff} * ln(10)` in V/decade at weak inversion (`V_P = 0`).
    #[must_use]
    pub fn subthreshold_swing_v_per_dec(&self) -> f64 {
        let n0 = 1.0 + self.gamma / (2.0 * (self.phi + 4.0 * self.u_t).sqrt());
        n0 * self.u_t * std::f64::consts::LN_10
    }

    /// Temperature-scaled transconductance parameter `beta(T)`.
    #[must_use]
    pub fn effective_gain(&self) -> ChannelGain {
        ChannelGain::from_base(self.beta)
    }

    /// Specific current `I_S = 2 n beta U_T^2` at weak inversion.
    #[must_use]
    pub fn specific_current(&self) -> ElectricCurrent {
        let n0 = 1.0 + self.gamma / (2.0 * (self.phi + 4.0 * self.u_t).sqrt());
        ElectricCurrent::from_base(2.0 * n0 * self.beta * self.u_t * self.u_t)
    }

    /// Evaluate EKV 2.6 drain current and exact analytic conductances given terminal voltages
    /// `[vgs, vds, vbs]` relative to the source terminal.
    #[must_use]
    pub fn at(
        &self,
        vgs: ElectricPotential,
        vds: ElectricPotential,
        vbs: ElectricPotential,
    ) -> EkvPoint {
        let raw = self.evaluate_raw([vgs.into_base(), vds.into_base(), vbs.into_base()]);
        EkvPoint {
            drain_current: ElectricCurrent::from_base(raw.id),
            transconductance: ElectricConductance::from_base(raw.gm),
            output_conductance: ElectricConductance::from_base(raw.gds),
            bulk_transconductance: ElectricConductance::from_base(raw.gmb),
            pinch_off: ElectricPotential::from_base(raw.vp),
            slope_factor: Dimensionless::from_base(raw.n),
            inversion_forward: Dimensionless::from_base(raw.if_norm),
            inversion_reverse: Dimensionless::from_base(raw.ir_norm),
        }
    }

    /// Internal raw evaluation returning `[I_D, dI/dV_G, dI/dV_D, dI/dV_B]` for `[vgs, vds, vbs]`.
    pub(crate) fn evaluate_raw(&self, [vgs, vds, vbs]: [f64; 3]) -> EkvRaw {
        let s = self.sign;
        // Convert to bulk-referenced N-equivalent potentials:
        // V_GB = s * (vgs - vbs), V_SB = s * (-vbs), V_DB = s * (vds - vbs).
        let vg = s * (vgs - vbs);
        let vs = s * (-vbs);
        let vd = s * (vds - vbs);

        // Smooth effective gate overdrive V_G' = V_G - V_{T0} + phi + gamma * sqrt(phi)
        // Standard EKV 2.6 pinch-off equation with cancellation-free smooth positive clamp:
        let root_phi = self.phi.sqrt();
        let eps_g = 4.0 * self.u_t;
        let v_shift = vg - self.vt0 + self.phi + self.gamma * root_phi;
        let (vg_prime, dvgp_dvg) = smooth_pos(v_shift, eps_g);

        // V_P = V_G' - phi - gamma * (sqrt(V_G' + (gamma/2)^2) - gamma/2)
        let (vp, dvp_dvg, n, dn_dvg) = if self.gamma == 0.0 {
            (vg_prime - self.phi, dvgp_dvg, 1.0, 0.0)
        } else {
            let g2 = 0.5 * self.gamma;
            let rad_p = (vg_prime + g2 * g2).sqrt();
            let vp = vg_prime - self.phi - self.gamma * (rad_p - g2);
            let dvp_dvgp = 1.0 - self.gamma / (2.0 * rad_p);
            let dvp_dvg = dvp_dvgp * dvgp_dvg;

            // Smooth slope factor n(V_P) = 1 + gamma / (2 sqrt(V_P_pos + phi + 4 U_T))
            let (vp_pos, dvpp_dvp) = smooth_pos(vp, eps_g);
            let rad_n = (vp_pos + self.phi + 4.0 * self.u_t).sqrt();
            let n = 1.0 + self.gamma / (2.0 * rad_n);
            let dn_dvp = -(self.gamma / (4.0 * rad_n * rad_n * rad_n)) * dvpp_dvp;
            let dn_dvg = dn_dvp * dvp_dvg;
            (vp, dvp_dvg, n, dn_dvg)
        };

        // Normalized forward and reverse inversion currents:
        // q(x) = ln(1 + exp(x)), i(x) = q(x)^2, di/dx = 2 q(x) * sigmoid(x).
        let inv_2ut = 1.0 / (2.0 * self.u_t);
        let xf = (vp - vs) * inv_2ut;
        let xr = (vp - vd) * inv_2ut;
        let (if_norm, dif_dxf) = ekv_interp(xf);
        let (ir_norm, dir_dxr) = ekv_interp(xr);

        // Smooth channel-length modulation factor: clm = 1 + lambda * sqrt((vd - vs)^2 + delta^2) - lambda * delta
        let delta_clm = 1e-3;
        let v_ds_eq = vd - vs;
        let r_clm = v_ds_eq.hypot(delta_clm);
        let clm = 1.0 + self.lambda * (r_clm - delta_clm);
        let dclm_dvds = self.lambda * (v_ds_eq / r_clm);

        // Drain current (N-equivalent): I = 2 * beta * U_T^2 * n * (i_f - i_r) * clm.
        let pref = 2.0 * self.beta * self.u_t * self.u_t;
        let diff = if_norm - ir_norm;
        let i_n = pref * n * diff * clm;

        // Partial derivatives wrt bulk-referenced (vg, vd, vs):
        // d(i_f - i_r)/d(vd) = (-di_r/dx_r) * (-1/(2 U_T)) = +di_r/dx_r / (2 U_T)!
        let di_dvg = pref * clm * (dn_dvg * diff + n * (dif_dxf - dir_dxr) * inv_2ut * dvp_dvg);
        let di_dvd = pref * n * (dir_dxr * inv_2ut * clm + diff * dclm_dvds);
        let di_dvs = pref * n * (-dif_dxf * inv_2ut * clm - diff * dclm_dvds);

        // Map back to source-referenced physical [vgs, vds, vbs] with polarity sign `s`:
        // I_phys = s * I_n(s*(vgs - vbs), s*(vds - vbs), s*(-vbs)).
        // Since d/d(vgs) -> s * di_dvg, multiplying by outer `s` gives s^2 = +1!
        let gm = di_dvg;
        let gds = di_dvd;
        let gmb = -(di_dvg + di_dvd + di_dvs);

        EkvRaw {
            id: s * i_n,
            gm,
            gds,
            gmb,
            vp,
            n,
            if_norm,
            ir_norm,
        }
    }

    /// Whether intrinsic/overlap charge storage is enabled.
    #[must_use]
    pub(crate) fn stores(&self) -> bool {
        self.c_ox > 0.0 || self.c_gso > 0.0 || self.c_gdo > 0.0
    }

    /// Evaluate the charge-conserving EKV 2.6 Ward–Dutton 4-terminal intrinsic charges
    /// `(Q_G, Q_D, Q_S)` (with `Q_B = -(Q_G + Q_D + Q_S)` identically) plus overlap charges,
    /// together with exact analytical partial derivatives with respect to bulk-referenced
    /// `[V_GB, V_DB, V_SB]` and overlap capacitances `(c_gso, c_gdo)`.
    pub(crate) fn charges(&self, [vgs, vds, vbs]: [f64; 3]) -> EkvCharges {
        let s = self.sign;
        let vgb = vgs - vbs;
        let vdb = vds - vbs;
        let vsb = -vbs;
        let vgd = vgs - vds;

        // Bulk-referenced N-equivalent potentials.
        let vg = s * vgb;
        let vd = s * vdb;
        let vs = s * vsb;

        let mut qg_int = 0.0;
        let mut qd_int = 0.0;
        let mut qs_int = 0.0;
        let mut dqg = [0.0; 3]; // wrt [V_GB, V_DB, V_SB]
        let mut dqd = [0.0; 3];
        let mut dqs = [0.0; 3];

        if self.c_ox > 0.0 {
            let root_phi = self.phi.sqrt();
            let eps_g = 4.0 * self.u_t;
            let v_shift = vg - self.vt0 + self.phi + self.gamma * root_phi;
            let (vg_prime, dvgp_dvg) = smooth_pos(v_shift, eps_g);

            let (vp, dvp_dvg, n, dn_dvg) = if self.gamma == 0.0 {
                (vg_prime - self.phi, dvgp_dvg, 1.0, 0.0)
            } else {
                let g2 = 0.5 * self.gamma;
                let rad_p = (vg_prime + g2 * g2).sqrt();
                let vp = vg_prime - self.phi - self.gamma * (rad_p - g2);
                let dvp_dvg = (1.0 - self.gamma / (2.0 * rad_p)) * dvgp_dvg;

                let (vp_pos, dvpp_dvp) = smooth_pos(vp, eps_g);
                let rad_n = (vp_pos + self.phi + 4.0 * self.u_t).sqrt();
                let n = 1.0 + self.gamma / (2.0 * rad_n);
                let dn_dvg = -(self.gamma / (4.0 * rad_n * rad_n * rad_n)) * dvpp_dvp * dvp_dvg;
                (vp, dvp_dvg, n, dn_dvg)
            };

            let inv_2ut = 1.0 / (2.0 * self.u_t);
            let (if_norm, dif_duf) = ekv_interp((vp - vs) * inv_2ut);
            let (ir_norm, dir_dur) = ekv_interp((vp - vd) * inv_2ut);

            // EKV 2.6 charge-sheet variables x_f = sqrt(1/4 + i_f), x_r = sqrt(1/4 + i_r) >= 0.5.
            let xf = (0.25 + if_norm).sqrt();
            let xr = (0.25 + ir_norm).sqrt();
            let dxf_duf = dif_duf / (2.0 * xf);
            let dxr_dur = dir_dur / (2.0 * xr);

            let dxf_dvg = dxf_duf * inv_2ut * dvp_dvg;
            let dxf_dvs = -dxf_duf * inv_2ut;
            let dxr_dvg = dxr_dur * inv_2ut * dvp_dvg;
            let dxr_dvd = -dxr_dur * inv_2ut;

            // Exact Ward–Dutton channel charge partition (40/60 in saturation, 50/50 in deep triode,
            // identically 0 in cutoff where xf = xr = 0.5):
            //   n_D = (2/15) * (2 xf^3 + 4 xf^2 xr + 6 xf xr^2 + 3 xr^3) / (xf + xr)^2 - 1/4
            //   n_S = (2/15) * (3 xf^3 + 6 xf^2 xr + 4 xf xr^2 + 2 xr^3) / (xf + xr)^2 - 1/4
            //   n_I = n_D + n_S
            let sx = xf + xr;
            let sx2 = sx * sx;
            let sx3 = sx2 * sx;
            let xf2 = xf * xf;
            let xr2 = xr * xr;
            let xf3 = xf2 * xf;
            let xr3 = xr2 * xr;

            let p_d = 2.0 * xf3 + 4.0 * xf2 * xr + 6.0 * xf * xr2 + 3.0 * xr3;
            let dp_d_dxf = 6.0 * xf2 + 8.0 * xf * xr + 6.0 * xr2;
            let dp_d_dxr = 4.0 * xf2 + 12.0 * xf * xr + 9.0 * xr2;

            let p_s = 3.0 * xf3 + 6.0 * xf2 * xr + 4.0 * xf * xr2 + 2.0 * xr3;
            let dp_s_dxf = 9.0 * xf2 + 12.0 * xf * xr + 4.0 * xr2;
            let dp_s_dxr = 6.0 * xf2 + 8.0 * xf * xr + 6.0 * xr2;

            const C_WD: f64 = 2.0 / 15.0;
            let n_d = C_WD * (p_d / sx2) - 0.25;
            let n_s = C_WD * (p_s / sx2) - 0.25;
            let n_i = n_d + n_s;

            let dnd_dxf = C_WD * (sx * dp_d_dxf - 2.0 * p_d) / sx3;
            let dnd_dxr = C_WD * (sx * dp_d_dxr - 2.0 * p_d) / sx3;
            let dns_dxf = C_WD * (sx * dp_s_dxf - 2.0 * p_s) / sx3;
            let dns_dxr = C_WD * (sx * dp_s_dxr - 2.0 * p_s) / sx3;
            let dni_dxf = dnd_dxf + dns_dxf;
            let dni_dxr = dnd_dxr + dns_dxr;

            let scale_2ut = 2.0 * self.c_ox * self.u_t;
            // Gate charge: Q_G_int = C_ox * (v_shift - V_P - phi + 2 U_T n_I)
            //   (smoothly covers accumulation, depletion, weak/moderate/strong inversion!).
            qg_int = self.c_ox * (v_shift - vp - self.phi) + scale_2ut * n_i;
            dqg = [
                self.c_ox * (1.0 - dvp_dvg) + scale_2ut * (dni_dxf * dxf_dvg + dni_dxr * dxr_dvg),
                scale_2ut * dni_dxr * dxr_dvd,
                scale_2ut * dni_dxf * dxf_dvs,
            ];

            // Drain and source inversion charges: Q_D = -2 n C_ox U_T n_D, Q_S = -2 n C_ox U_T n_S.
            qd_int = -scale_2ut * n * n_d;
            dqd = [
                -scale_2ut * (dn_dvg * n_d + n * (dnd_dxf * dxf_dvg + dnd_dxr * dxr_dvg)),
                -scale_2ut * n * dnd_dxr * dxr_dvd,
                -scale_2ut * n * dnd_dxf * dxf_dvs,
            ];

            qs_int = -scale_2ut * n * n_s;
            dqs = [
                -scale_2ut * (dn_dvg * n_s + n * (dns_dxf * dxf_dvg + dns_dxr * dxr_dvg)),
                -scale_2ut * n * dns_dxr * dxr_dvd,
                -scale_2ut * n * dns_dxf * dxf_dvs,
            ];
        }

        // Physical charges: Q_k_phys = s * Q_k_int + overlap terms.
        // Because Q_k_phys(V) = s * Q_k_int(s * V), derivatives dQ_k_phys/dV_j = s^2 * dQ_k_int/dv_j = +dQ_k_int/dv_j!
        EkvCharges {
            q_g: s * qg_int + self.c_gso * vgs + self.c_gdo * vgd,
            q_d: s * qd_int - self.c_gdo * vgd,
            q_s: s * qs_int - self.c_gso * vgs,
            dq_g_bulk: dqg,
            dq_d_bulk: dqd,
            dq_s_bulk: dqs,
            c_gso: self.c_gso,
            c_gdo: self.c_gdo,
        }
    }
}

/// Charge-conserving EKV 2.6 Ward–Dutton terminal charges and exact partial derivatives.
pub(crate) struct EkvCharges {
    /// Total gate charge `Q_G` (intrinsic + overlap).
    pub q_g: f64,
    /// Total drain charge `Q_D` (intrinsic - gate-drain overlap).
    pub q_d: f64,
    /// Total source charge `Q_S` (intrinsic - gate-source overlap).
    pub q_s: f64,
    /// Intrinsic partial derivatives `[dQ_G/dV_GB, dQ_G/dV_DB, dQ_G/dV_SB]`.
    pub dq_g_bulk: [f64; 3],
    /// Intrinsic partial derivatives `[dQ_D/dV_GB, dQ_D/dV_DB, dQ_D/dV_SB]`.
    pub dq_d_bulk: [f64; 3],
    /// Intrinsic partial derivatives `[dQ_S/dV_GB, dQ_S/dV_DB, dQ_S/dV_SB]`.
    pub dq_s_bulk: [f64; 3],
    /// Gate-source overlap capacitance `C_gso`.
    pub c_gso: f64,
    /// Gate-drain overlap capacitance `C_gdo`.
    pub c_gdo: f64,
}

pub(crate) struct EkvRaw {
    pub id: f64,
    pub gm: f64,
    pub gds: f64,
    pub gmb: f64,
    pub vp: f64,
    pub n: f64,
    pub if_norm: f64,
    pub ir_norm: f64,
}

/// Cancellation-free smooth positive clamp `0.5 * (x + sqrt(x^2 + eps^2))` and its exact derivative.
fn smooth_pos(x: f64, eps: f64) -> (f64, f64) {
    let sq = x.hypot(eps);
    if x >= 0.0 {
        (0.5 * (x + sq), 0.5 * (1.0 + x / sq))
    } else {
        let val = 0.5 * (eps * eps) / (sq - x);
        (val, val / sq)
    }
}

/// Overflow-safe `i(x) = [ln(1 + exp(x))]^2` and exact derivative `di/dx = 2 ln(1 + exp(x)) / (1 + exp(-x))`.
fn ekv_interp(x: f64) -> (f64, f64) {
    if x > 40.0 {
        // ln(1 + exp(x)) = x + exp(-x) -> exact to float64 precision.
        (x * x, 2.0 * x)
    } else if x < -40.0 {
        let ex = x.exp();
        (ex * ex, 2.0 * ex * ex)
    } else {
        let q = x.exp().ln_1p();
        let sig = 1.0 / (1.0 + (-x).exp());
        (q * q, 2.0 * q * sig)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ekv_derivatives_match_finite_differences_at_300k_and_4k() {
        for (polarity, temp, cryo) in [
            (Polarity::N, 300.15, CryoCmosParams::default()),
            (Polarity::P, 300.15, CryoCmosParams::default()),
            (Polarity::N, 4.2, CryoCmosParams::bulk_si_cryo()),
            (Polarity::P, 4.2, CryoCmosParams::bulk_si_cryo()),
        ] {
            let spec = EkvSpec {
                polarity,
                oxide_capacitance: Capacitance::from_base(50e-15),
                overlap_capacitance: Capacitance::from_base(5e-15),
                cryo,
                ..Default::default()
            };
            let mos = EkvMosfet::new(&spec, ThermodynamicTemperature::from_base(temp)).unwrap();
            let s = polarity.sign();
            for [vgs, vds, vbs] in [
                [0.2, 0.5, 0.0],   // weak inversion (subthreshold)
                [0.55, 0.5, -0.2], // moderate inversion
                [1.2, 0.8, -0.3],  // strong saturation
                [1.2, 0.05, 0.0],  // linear/triode
                [1.0, -0.4, -0.2], // reverse drain-source
            ] {
                let p = [s * vgs, s * vds, s * vbs];
                let r = mos.evaluate_raw(p);
                let h = 1e-6;
                let df = |idx: usize| {
                    let mut up = p;
                    let mut dn = p;
                    up[idx] += h;
                    dn[idx] -= h;
                    (mos.evaluate_raw(up).id - mos.evaluate_raw(dn).id) / (2.0 * h)
                };
                let scale = r.gm.abs().max(r.gds.abs()).max(r.gmb.abs()).max(1e-12);
                assert!(
                    (df(0) - r.gm).abs() < 1e-5 * scale,
                    "gm mismatch at T={temp} {p:?}"
                );
                assert!(
                    (df(1) - r.gds).abs() < 1e-5 * scale,
                    "gds mismatch at T={temp} {p:?}"
                );
                assert!(
                    (df(2) - r.gmb).abs() < 1e-5 * scale,
                    "gmb mismatch at T={temp} {p:?}"
                );
            }
        }
    }

    #[test]
    fn ekv_ward_dutton_charges_match_physical_limits() {
        let c_ox = 100e-15;
        let spec = EkvSpec {
            polarity: Polarity::N,
            threshold: ElectricPotential::from_base(0.5),
            gain: ChannelGain::from_base(1e-3),
            body_gamma_sqrt_v: 0.4,
            surface_potential: ElectricPotential::from_base(0.7),
            modulation: PerVolt::from_base(0.0),
            oxide_capacitance: Capacitance::from_base(c_ox),
            overlap_capacitance: Capacitance::from_base(0.0),
            cryo: CryoCmosParams::default(),
        };
        let mos = EkvMosfet::new(&spec, ThermodynamicTemperature::from_base(300.15)).unwrap();

        // 1. Strong saturation (V_GS = 2.5 V, V_DS = 2.5 V, V_BS = 0):
        //    C_gs = -dQ_G/dV_S ≈ (2/3) C_ox, C_gd = -dQ_G/dV_D ≈ 0, and 40/60 Q_D/Q_S partition!
        let sat = mos.charges([2.5, 2.5, 0.0]);
        let c_gs_sat = -sat.dq_g_bulk[2];
        let c_gd_sat = -sat.dq_g_bulk[1];
        assert!(
            (c_gs_sat - (2.0 / 3.0) * c_ox).abs() / c_ox < 0.03,
            "strong sat C_gs={c_gs_sat} vs (2/3)C_ox={}",
            (2.0 / 3.0) * c_ox
        );
        assert!(
            c_gd_sat.abs() / c_ox < 1e-3,
            "strong sat C_gd should vanish, got {c_gd_sat}"
        );
        let q_inv_sat = sat.q_d + sat.q_s;
        let drain_frac = sat.q_d / q_inv_sat;
        assert!(
            (drain_frac - 0.4).abs() < 0.03,
            "Ward-Dutton 40/60 partition in saturation: Q_D/Q_I={drain_frac}"
        );

        // 2. Deep triode (V_GS = 2.5 V, V_DS = 0 V, V_BS = 0):
        //    C_gs == C_gd ≈ (1/2) C_ox and Q_D == Q_S (50/50 symmetry)!
        let tri = mos.charges([2.5, 0.0, 0.0]);
        let c_gs_tri = -tri.dq_g_bulk[2];
        let c_gd_tri = -tri.dq_g_bulk[1];
        assert!(
            (c_gs_tri - 0.5 * c_ox).abs() / c_ox < 0.03,
            "deep triode C_gs={c_gs_tri} vs 0.5*C_ox={}",
            0.5 * c_ox
        );
        assert!(
            (c_gd_tri - 0.5 * c_ox).abs() / c_ox < 0.03,
            "deep triode C_gd={c_gd_tri} vs 0.5*C_ox={}",
            0.5 * c_ox
        );
        assert!((tri.q_d - tri.q_s).abs() <= 1e-24);

        // 3. Cutoff (V_GS = -0.5 V, V_DS = 0.5 V, V_BS = 0): inversion charges Q_D, Q_S vanish!
        let cut = mos.charges([-0.5, 0.5, 0.0]);
        assert!(
            cut.q_d.abs() < 1e-18 && cut.q_s.abs() < 1e-18,
            "cutoff inversion charge must vanish: q_d={} q_s={}",
            cut.q_d,
            cut.q_s
        );
    }
}
