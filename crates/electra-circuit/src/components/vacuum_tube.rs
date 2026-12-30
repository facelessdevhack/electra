//! Vacuum tubes and legacy active devices: Child–Langmuir thermionic diode, Norman Koren
//! triode (12AX7/300B) & pentode/beam power tube (EL34/6L6GC), Saleh microwave tubes
//! (TWT/klystron/magnetron/gyrotron), photomultiplier tube (PMT), and Geiger–Müller tube.
use super::vdiff;
use crate::nonlinear::{NonlinearCircuit, NonlinearError};
use crate::{BehavioralExpr, Capacitance, ElectricCurrent, ElectricPotential};

/// Child–Langmuir thermionic vacuum diode (`I = K * V_ak^(3/2)` smoothly clamped at cutoff).
#[derive(Clone, Copy, Debug)]
pub struct ThermionicDiode {
    /// Perveance `K` (`A / V^(3/2)`).
    pub perveance: f64,
}

impl ThermionicDiode {
    /// Evaluate plate current.
    #[must_use]
    pub fn plate_current(&self, v_ak: ElectricPotential) -> ElectricCurrent {
        let v = v_ak.into_base();
        let vp = 0.5 * (v + v.hypot(0.5));
        ElectricCurrent::from_base(self.perveance * vp.powf(1.5))
    }

    /// Stamp between `[anode, cathode]`.
    pub fn stamp(
        &self,
        circuit: &mut NonlinearCircuit<'_>,
        name: &str,
        [anode, cathode]: [&str; 2],
    ) -> Result<(), NonlinearError> {
        let v = vdiff(anode, cathode);
        let expr_str = format!(
            "{:.17e} * pwr(0.5 * (({v}) + sqrt(({v}) * ({v}) + 0.25)), 1.5)",
            self.perveance
        );
        let expr = BehavioralExpr::parse(&expr_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_current(&format!("{name}_Btdi"), [anode, cathode], expr)
    }
}

/// Norman Koren (1996) vacuum triode model (`12AX7`, `300B`, etc.).
#[derive(Clone, Copy, Debug)]
pub struct Triode {
    /// Amplification factor `mu`.
    pub mu: f64,
    /// Space-charge exponent `E_x` (`~1.3–1.4`).
    pub ex: f64,
    /// Plate-current scaling constant `K_g1`.
    pub kg1: f64,
    /// Knee parameter `K_p`.
    pub kp: f64,
    /// Low-plate-voltage parameter `K_vb`.
    pub kvb: f64,
    /// Grid-plate Miller capacitance `C_gp`.
    pub c_gp: Capacitance,
    /// Grid-cathode capacitance `C_gk`.
    pub c_gk: Capacitance,
    /// Plate-cathode capacitance `C_pk`.
    pub c_pk: Capacitance,
}

impl Triode {
    /// Classic high-mu dual-triode `12AX7` preset (single section).
    #[must_use]
    pub fn preset_12ax7() -> Self {
        Self {
            mu: 100.0,
            ex: 1.4,
            kg1: 1060.0,
            kp: 600.0,
            kvb: 300.0,
            c_gp: Capacitance::from_base(1.7e-12),
            c_gk: Capacitance::from_base(1.6e-12),
            c_pk: Capacitance::from_base(0.46e-12),
        }
    }

    /// Classic directly-heated power triode `300B` preset.
    #[must_use]
    pub fn preset_300b() -> Self {
        Self {
            mu: 3.85,
            ex: 1.38,
            kg1: 600.0,
            kp: 24.0,
            kvb: 100.0,
            c_gp: Capacitance::from_base(15e-12),
            c_gk: Capacitance::from_base(9e-12),
            c_pk: Capacitance::from_base(4.3e-12),
        }
    }

    /// Evaluate exact Koren plate current `I_p(V_pk, V_gk)`.
    #[must_use]
    pub fn plate_current(
        &self,
        v_pk: ElectricPotential,
        v_gk: ElectricPotential,
    ) -> ElectricCurrent {
        let vp = v_pk.into_base().max(0.0);
        let vg = v_gk.into_base();
        let arg = self.kp * (1.0 / self.mu + vg / (self.kvb + vp * vp).sqrt());
        let e1 = (vp / self.kp) * softplus(arg);
        let ip = (2.0 / self.kg1) * e1.max(0.0).powf(self.ex) * (vp > 0.0) as u8 as f64;
        ElectricCurrent::from_base(ip)
    }

    /// Stamp the Koren triode between `[plate, grid, cathode]`.
    pub fn stamp(
        &self,
        circuit: &mut NonlinearCircuit<'_>,
        name: &str,
        [plate, grid, cathode]: [&str; 3],
    ) -> Result<(), NonlinearError> {
        let vpk = vdiff(plate, cathode);
        let vgk = vdiff(grid, cathode);
        let vp_pos = format!("0.5 * (({vpk}) + sqrt(({vpk}) * ({vpk}) + 0.01))");
        // Smooth log(1 + exp(arg)) via softplus clamp so it never overflows in Newton trial steps.
        let arg = format!(
            "({:.17e} * ({:.17e} + ({vgk}) / sqrt({:.17e} + ({vp_pos}) * ({vp_pos}))))",
            self.kp,
            self.mu.recip(),
            self.kvb
        );
        let e1 = format!(
            "(({vp_pos}) / {:.17e}) * (max({arg}, 0) + ln(1 + exp(-abs({arg}))))",
            self.kp
        );
        let expr_str = format!(
            "{:.17e} * pwr(max({e1}, 0), {:.17e})",
            2.0 / self.kg1,
            self.ex
        );
        let expr = BehavioralExpr::parse(&expr_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_current(&format!("{name}_Btri"), [plate, cathode], expr)?;
        if self.c_gp.into_base() > 0.0 {
            circuit.add_capacitor(&format!("{name}_Cgp"), [grid, plate], self.c_gp)?;
        }
        if self.c_gk.into_base() > 0.0 {
            circuit.add_capacitor(&format!("{name}_Cgk"), [grid, cathode], self.c_gk)?;
        }
        if self.c_pk.into_base() > 0.0 {
            circuit.add_capacitor(&format!("{name}_Cpk"), [plate, cathode], self.c_pk)?;
        }
        Ok(())
    }
}

/// Norman Koren pentode / tetrode / beam power tube (`EL34`, `6L6GC`).
#[derive(Clone, Copy, Debug)]
pub struct Pentode {
    /// Amplification factor `mu`.
    pub mu: f64,
    /// Exponent `E_x`.
    pub ex: f64,
    /// Plate constant `K_g1`.
    pub kg1: f64,
    /// Screen current constant `K_g2`.
    pub kg2: f64,
    /// Control parameter `K_p`.
    pub kp: f64,
    /// Knee voltage constant `K_vb`.
    pub kvb: f64,
}

impl Pentode {
    /// Classic `EL34` power pentode preset.
    #[must_use]
    pub fn preset_el34() -> Self {
        Self {
            mu: 11.0,
            ex: 1.35,
            kg1: 650.0,
            kg2: 4200.0,
            kp: 60.0,
            kvb: 24.0,
        }
    }

    /// Classic `6L6GC` beam power tetrode preset.
    #[must_use]
    pub fn preset_6l6gc() -> Self {
        Self {
            mu: 8.7,
            ex: 1.35,
            kg1: 1060.0,
            kg2: 4500.0,
            kp: 48.0,
            kvb: 12.0,
        }
    }

    /// Evaluate Koren plate current `I_p(V_pk, V_g2k, V_gk)`.
    #[must_use]
    pub fn plate_current(
        &self,
        v_pk: ElectricPotential,
        v_g2k: ElectricPotential,
        v_gk: ElectricPotential,
    ) -> ElectricCurrent {
        let vp = v_pk.into_base().max(0.0);
        let vg2 = v_g2k.into_base().max(0.1);
        let vg = v_gk.into_base();
        let arg = self.kp * (1.0 / self.mu + vg / vg2);
        let e1 = (vg2 / self.kp) * softplus(arg);
        let ip = (2.0 / self.kg1) * e1.max(0.0).powf(self.ex) * (vp / self.kvb).atan();
        ElectricCurrent::from_base(ip)
    }

    /// Stamp pentode between `[plate, screen, grid, cathode]`.
    pub fn stamp(
        &self,
        circuit: &mut NonlinearCircuit<'_>,
        name: &str,
        [plate, screen, grid, cathode]: [&str; 4],
    ) -> Result<(), NonlinearError> {
        let vpk = vdiff(plate, cathode);
        let vg2 = vdiff(screen, cathode);
        let vgk = vdiff(grid, cathode);
        let vg2_p = format!("max({vg2}, 0.5)");
        let arg = format!(
            "({:.17e} * ({:.17e} + ({vgk}) / {vg2_p}))",
            self.kp,
            self.mu.recip()
        );
        let e1 = format!(
            "(({vg2_p}) / {:.17e}) * (max({arg}, 0) + ln(1 + exp(-abs({arg}))))",
            self.kp
        );
        let ip_str = format!(
            "{:.17e} * pwr(max({e1}, 0), {:.17e}) * atan(max({vpk}, 0) / {:.17e})",
            2.0 / self.kg1,
            self.ex,
            self.kvb
        );
        let ig2_str = format!(
            "{:.17e} * pwr(max({e1}, 0), {:.17e})",
            1.0 / self.kg2,
            self.ex
        );
        circuit.behavioral_current(
            &format!("{name}_Bp"),
            [plate, cathode],
            BehavioralExpr::parse(&ip_str).map_err(NonlinearError::Source)?,
        )?;
        circuit.behavioral_current(
            &format!("{name}_Bg2"),
            [screen, cathode],
            BehavioralExpr::parse(&ig2_str).map_err(NonlinearError::Source)?,
        )
    }
}

/// Microwave vacuum tube family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MicrowaveTubeKind {
    /// Traveling-Wave Tube (TWT).
    Twt,
    /// Klystron cavity amplifier.
    Klystron,
    /// Crossed-field Magnetron oscillator.
    Magnetron,
    /// Millimeter-wave Gyrotron.
    Gyrotron,
}

/// Saleh (1981) AM-AM / AM-PM nonlinear traveling-wave / microwave tube model.
#[derive(Clone, Copy, Debug)]
pub struct MicrowaveTube {
    /// Microwave tube family.
    pub kind: MicrowaveTubeKind,
    /// Saleh AM-AM `alpha_a`.
    pub alpha_a: f64,
    /// Saleh AM-AM `beta_a`.
    pub beta_a: f64,
    /// Saleh AM-PM `alpha_phi` (rad).
    pub alpha_phi: f64,
    /// Saleh AM-PM `beta_phi`.
    pub beta_phi: f64,
}

impl MicrowaveTube {
    /// Output envelope amplitude `A(r) = alpha_a * r / (1 + beta_a * r^2)` and phase shift `Phi(r)`.
    #[must_use]
    pub fn transfer(&self, input_amp: f64) -> (f64, f64) {
        let r = input_amp.max(0.0);
        let r2 = r * r;
        let a_out = (self.alpha_a * r) / (1.0 + self.beta_a * r2);
        let phi_rad = (self.alpha_phi * r2) / (1.0 + self.beta_phi * r2);
        (a_out, phi_rad)
    }
}

/// Photomultiplier Tube (`PMT`) dynode chain gain model.
#[derive(Clone, Copy, Debug)]
pub struct Photomultiplier {
    /// Number of dynode amplification stages `N`.
    pub stages: u32,
    /// Secondary emission coefficient per stage `delta`.
    pub secondary_emission: f64,
}

impl Photomultiplier {
    /// Total electron multiplication gain `G = delta^N`.
    #[must_use]
    pub fn gain(&self) -> f64 {
        self.secondary_emission.powi(self.stages as i32)
    }
}

/// Geiger–Müller radiation detector dead-time count-rate model.
#[derive(Clone, Copy, Debug)]
pub struct GeigerTube {
    /// Detector dead time `tau_d` (s).
    pub dead_time_s: f64,
    /// True for paralyzable model, false for non-paralyzable.
    pub paralyzable: bool,
}

impl GeigerTube {
    /// Observed count rate `m` (counts/s) given true interaction rate `n`.
    #[must_use]
    pub fn observed_rate_hz(&self, true_rate_hz: f64) -> f64 {
        let n = true_rate_hz.max(0.0);
        if self.paralyzable {
            n * (-n * self.dead_time_s).exp()
        } else {
            n / (1.0 + n * self.dead_time_s)
        }
    }
}

fn softplus(x: f64) -> f64 {
    if x > 35.0 {
        x
    } else if x < -35.0 {
        x.exp()
    } else {
        x.exp().ln_1p()
    }
}
