//! Callen–Welton (1951) cryogenic/quantum noise and multi-stage dilution-refrigerator
//! thermal-photon & heat-load budgeting.
//!
//! - Exact Callen–Welton fluctuation-dissipation theorem (one-sided PSD):
//!   `S_V(f, T) = 2 h f R * coth(h f / (2 k_B T))`
//!   which smoothly spans the classical Nyquist limit (`h f << k_B T => 4 k_B T R`) and the
//!   quantum zero-point limit (`h f >> k_B T => 2 h f R`).
//! - Caves (1982) standard quantum limit (`T_SQL = h f / (2 k_B)`, 1/2 added noise photon).
//! - Multi-stage dilution refrigerator cascade (Krinner et al., *EPJ Quantum Tech.* 2019):
//!   cascaded thermal photon population `n_out,k = n_out,k-1 / A_k + (1 - 1/A_k) n_th(f, T_k)`,
//!   coaxial passive conductive heat load, RF attenuator dissipation, per-stage cooling margin,
//!   and readout amplifier chain noise temperature.
use crate::nonlinear::{NoisePoint, NoiseSpec, NoiseSummary, NonlinearError, SmallSignal};
use crate::semiconductor::ThermodynamicTemperature;
use crate::{ElectricConductance, ElectricPotential, ElectricalImpedance, Frequency};
use aequitas::systems::si::constants::{BOLTZMANN_CONSTANT, PLANCK_CONSTANT};
use aequitas::systems::si::quantities::{CurrentNoisePsd, Dimensionless, Power, VoltageNoisePsd};
use std::error::Error;
use std::fmt;

const H_PLANCK: f64 = *PLANCK_CONSTANT.as_base();
const K_B: f64 = *BOLTZMANN_CONSTANT.as_base();

/// Invalid cryogenic noise or dilution-refrigerator chain parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CryoError {
    /// Temperature, frequency, resistance, or power is invalid.
    InvalidParameter,
    /// Dilution refrigerator chain has no stages or invalid stage properties.
    InvalidChain,
}

impl fmt::Display for CryoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidParameter => {
                "cryogenic temperature, frequency, and impedance must be positive and finite"
            }
            Self::InvalidChain => {
                "cryogenic stage chain must be non-empty with valid physical parameters"
            }
        })
    }
}

impl Error for CryoError {}

/// Exact Callen–Welton (1951) quantum/thermal noise calculator.
pub struct CallenWeltonNoise;

impl CallenWeltonNoise {
    /// Effective quantum noise temperature `T_eff(f, T) = (h f / (2 k_B)) * coth(h f / (2 k_B T))`.
    ///
    /// Reduces to `T` when `h f << k_B T` and to `h f / (2 k_B)` (zero-point fluctuations) when `T -> 0`.
    pub fn effective_temperature(
        frequency: Frequency,
        temperature: ThermodynamicTemperature,
    ) -> Result<ThermodynamicTemperature, CryoError> {
        let f = frequency.into_base();
        let t = temperature.into_base();
        if !(f.is_finite() && f >= 0.0 && t.is_finite() && t > 0.0) {
            return Err(CryoError::InvalidParameter);
        }
        if f == 0.0 {
            return Ok(temperature);
        }
        let x = H_PLANCK * f / (2.0 * K_B * t);
        let t_eff = if x < 1e-5 {
            // x * coth(x) = 1 + x^2 / 3 - x^4 / 45
            t * (1.0 + x * x / 3.0 - x.powi(4) / 45.0)
        } else if x > 30.0 {
            H_PLANCK * f / (2.0 * K_B)
        } else {
            (H_PLANCK * f / (2.0 * K_B)) / x.tanh()
        };
        Ok(ThermodynamicTemperature::from_base(t_eff))
    }

    /// One-sided Callen–Welton voltage noise PSD `S_V(f, T) = 4 k_B T_eff(f, T) R = 2 h f R coth(h f / (2 k_B T))`.
    pub fn voltage_psd(
        resistance: ElectricalImpedance,
        frequency: Frequency,
        temperature: ThermodynamicTemperature,
    ) -> Result<VoltageNoisePsd, CryoError> {
        let r = resistance.into_base();
        if !(r.is_finite() && r >= 0.0) {
            return Err(CryoError::InvalidParameter);
        }
        let t_eff = Self::effective_temperature(frequency, temperature)?.into_base();
        Ok(VoltageNoisePsd::from_base(4.0 * K_B * t_eff * r))
    }

    /// One-sided Callen–Welton current noise PSD `S_I(f, T) = 4 k_B T_eff(f, T) G = 2 h f G coth(h f / (2 k_B T))`.
    pub fn current_psd(
        conductance: ElectricConductance,
        frequency: Frequency,
        temperature: ThermodynamicTemperature,
    ) -> Result<CurrentNoisePsd, CryoError> {
        let g = conductance.into_base();
        if !(g.is_finite() && g >= 0.0) {
            return Err(CryoError::InvalidParameter);
        }
        let t_eff = Self::effective_temperature(frequency, temperature)?.into_base();
        Ok(CurrentNoisePsd::from_base(4.0 * K_B * t_eff * g))
    }

    /// Bose–Einstein mean thermal photon occupation `n_th(f, T) = 1 / (exp(h f / (k_B T)) - 1)`.
    pub fn thermal_photons(
        frequency: Frequency,
        temperature: ThermodynamicTemperature,
    ) -> Result<Dimensionless, CryoError> {
        let f = frequency.into_base();
        let t = temperature.into_base();
        if !(f.is_finite() && f > 0.0 && t.is_finite() && t > 0.0) {
            return Err(CryoError::InvalidParameter);
        }
        let x = H_PLANCK * f / (K_B * t);
        let n = if x > 700.0 { 0.0 } else { 1.0 / x.exp_m1() };
        Ok(Dimensionless::from_base(n))
    }

    /// Quantum-limited (Caves 1982) phase-preserving amplifier minimum added noise temperature
    /// `T_SQL(f) = h f / (2 k_B)` (equivalent to `1/2` photon at frequency `f`).
    pub fn quantum_limit_temperature(
        frequency: Frequency,
    ) -> Result<ThermodynamicTemperature, CryoError> {
        let f = frequency.into_base();
        if !(f.is_finite() && f > 0.0) {
            return Err(CryoError::InvalidParameter);
        }
        Ok(ThermodynamicTemperature::from_base(
            H_PLANCK * f / (2.0 * K_B),
        ))
    }

    /// Quantum-corrected small-signal noise sweep over a [`SmallSignal`] linear passive/active
    /// network, scaling every thermal noise contribution by the exact Callen–Welton factor
    /// `T_eff(f, T) / T = (h f / (2 k_B T)) * coth(h f / (2 k_B T))`.
    pub fn quantum_noise_sweep(
        small_signal: &SmallSignal<'_, '_>,
        spec: &NoiseSpec,
        frequencies: &[Frequency],
    ) -> Result<NoiseSummary, NonlinearError> {
        let classical = small_signal.noise_sweep(spec, frequencies)?;
        let t = spec.temperature.into_base();
        let mut points = Vec::with_capacity(classical.points.len());
        for pt in classical.points {
            let t_eff = Self::effective_temperature(pt.frequency, spec.temperature)
                .map_err(|_| crate::MnaError::InvalidOptions)?
                .into_base();
            let q_factor = t_eff / t;
            let mut total = 0.0;
            let mut contributions = Vec::with_capacity(pt.contributions.len());
            for (label, psd) in pt.contributions {
                // Thermal noise entries scale with Callen-Welton T_eff / T; shot/flicker entries stay unchanged.
                let is_non_thermal = label.ends_with(":shot")
                    || label.ends_with(":ic_shot")
                    || label.ends_with(":ib_shot")
                    || label.ends_with(":flicker");
                let scaled = if is_non_thermal { psd } else { psd * q_factor };
                total += scaled;
                contributions.push((label, scaled));
            }
            let input_referred_psd_v2_hz = pt.input_referred_psd_v2_hz.map(|v| {
                if pt.output_psd_v2_hz > 0.0 {
                    v * (total / pt.output_psd_v2_hz)
                } else {
                    v
                }
            });
            points.push(NoisePoint {
                frequency: pt.frequency,
                output_psd_v2_hz: total,
                input_referred_psd_v2_hz,
                contributions,
            });
        }
        // Recompute sorted trapezoidal integrated RMS voltage noise.
        let mut order: Vec<usize> = (0..points.len()).collect();
        order.sort_by(|&a, &b| {
            points[a]
                .frequency
                .into_base()
                .total_cmp(&points[b].frequency.into_base())
        });
        let mut integral = 0.0;
        for pair in order.windows(2) {
            let p0 = &points[pair[0]];
            let p1 = &points[pair[1]];
            let f0 = p0.frequency.into_base();
            let f1 = p1.frequency.into_base();
            if f1 > f0 {
                integral += 0.5 * (f1 - f0) * (p0.output_psd_v2_hz + p1.output_psd_v2_hz);
            }
        }
        Ok(NoiseSummary {
            points,
            integrated_rms: ElectricPotential::from_base(integral.sqrt()),
        })
    }
}

/// One thermal stage of a dilution-refrigerator microwave line (ordered from warm to cold for
/// drive lines, or cold to warm for readout lines).
#[derive(Clone, Debug)]
pub struct CryoStage {
    /// Human-readable stage name (e.g. `"50K"`, `"4K"`, `"Still"`, `"CP"`, `"MXC"`).
    pub name: String,
    /// Stage equilibrium temperature `T_k`.
    pub temperature: ThermodynamicTemperature,
    /// Stage passive RF attenuation in dB (`>= 0`, `0` if purely pass-through or active amplifier).
    pub attenuation_db: f64,
    /// Optional active amplifier power gain in dB (`0` for passive stages).
    pub gain_db: f64,
    /// Optional active amplifier added noise temperature (`0 K` for passive stages).
    pub amplifier_noise_temp: ThermodynamicTemperature,
    /// Available cryostat cooling power at this stage (`W`).
    pub cooling_capacity: Power,
    /// Passive thermal conduction load per line entering this stage from the warmer stage above (`W`).
    pub passive_heat_load_per_line: Power,
    /// Number of identical coaxial lines thermalized at this stage.
    pub line_count: usize,
}

/// Per-stage thermal photon and heat-budget report.
#[derive(Clone, Debug)]
pub struct CryoStageReport {
    /// Stage name.
    pub name: String,
    /// Stage temperature `T_k`.
    pub temperature: ThermodynamicTemperature,
    /// Thermal photon occupation exiting this stage `n_out,k`.
    pub output_photons: Dimensionless,
    /// Equivalent effective noise temperature exiting this stage `T_eff,k` (referred to signal).
    pub output_noise_temperature: ThermodynamicTemperature,
    /// Total passive + RF dissipative heat load deposited on this stage across all lines (`W`).
    pub total_heat_load: Power,
    /// Fractional utilization `total_heat_load / cooling_capacity` (`< 1.0` means within budget).
    pub cooling_utilization: Dimensionless,
}

/// Complete multi-stage dilution-refrigerator noise & heat-load budget.
#[derive(Clone, Debug)]
pub struct CryoBudgetReport {
    /// Evaluation carrier frequency.
    pub frequency: Frequency,
    /// Per-stage cascade reports in chain order.
    pub stages: Vec<CryoStageReport>,
    /// Final output thermal photon occupation at the end of the chain.
    pub final_photons: Dimensionless,
    /// Input-referred cascaded system noise temperature (useful for readout amplifier chains).
    pub input_referred_noise_temperature: ThermodynamicTemperature,
    /// True if every stage's total heat load is strictly below its cooling capacity.
    pub within_cooling_budget: bool,
}

/// Multi-stage cryogenic microwave line (drive attenuation stack or readout amplifier cascade).
#[derive(Clone, Debug)]
pub struct CryoChain {
    /// Ambient source temperature at the input of stage 0 (e.g., `300 K` for a drive line or
    /// `0.015 K` mixing chamber for a readout chain).
    pub input_temperature: ThermodynamicTemperature,
    /// Input RF carrier power per line (`W`, e.g., drive power at room temperature).
    pub input_rf_power_per_line: Power,
    /// Ordered stages along signal propagation direction.
    pub stages: Vec<CryoStage>,
}

impl CryoChain {
    /// Standard 5-stage superconducting qubit drive line (300 K -> 50 K / 0 dB -> 4 K / 20 dB ->
    /// Still 0.8 K / 0 dB -> Cold Plate 0.1 K / 20 dB -> MXC 0.015 K / 20 dB; 60 dB total).
    #[must_use]
    pub fn standard_drive_line(line_count: usize, input_rf_power_per_line: Power) -> Self {
        Self {
            input_temperature: ThermodynamicTemperature::from_base(300.0),
            input_rf_power_per_line,
            stages: vec![
                CryoStage {
                    name: "50K".into(),
                    temperature: ThermodynamicTemperature::from_base(50.0),
                    attenuation_db: 0.0,
                    gain_db: 0.0,
                    amplifier_noise_temp: ThermodynamicTemperature::from_base(0.0),
                    cooling_capacity: Power::from_base(40.0),
                    passive_heat_load_per_line: Power::from_base(2.0e-3),
                    line_count,
                },
                CryoStage {
                    name: "4K".into(),
                    temperature: ThermodynamicTemperature::from_base(4.0),
                    attenuation_db: 20.0,
                    gain_db: 0.0,
                    amplifier_noise_temp: ThermodynamicTemperature::from_base(0.0),
                    cooling_capacity: Power::from_base(1.5),
                    passive_heat_load_per_line: Power::from_base(2.5e-4),
                    line_count,
                },
                CryoStage {
                    name: "Still".into(),
                    temperature: ThermodynamicTemperature::from_base(0.8),
                    attenuation_db: 0.0,
                    gain_db: 0.0,
                    amplifier_noise_temp: ThermodynamicTemperature::from_base(0.0),
                    cooling_capacity: Power::from_base(40e-3),
                    passive_heat_load_per_line: Power::from_base(1.5e-5),
                    line_count,
                },
                CryoStage {
                    name: "ColdPlate".into(),
                    temperature: ThermodynamicTemperature::from_base(0.1),
                    attenuation_db: 20.0,
                    gain_db: 0.0,
                    amplifier_noise_temp: ThermodynamicTemperature::from_base(0.0),
                    cooling_capacity: Power::from_base(2.0e-3),
                    passive_heat_load_per_line: Power::from_base(2.0e-6),
                    line_count,
                },
                CryoStage {
                    name: "MXC".into(),
                    temperature: ThermodynamicTemperature::from_base(0.015),
                    attenuation_db: 20.0,
                    gain_db: 0.0,
                    amplifier_noise_temp: ThermodynamicTemperature::from_base(0.0),
                    cooling_capacity: Power::from_base(400e-6),
                    passive_heat_load_per_line: Power::from_base(1.0e-7),
                    line_count,
                },
            ],
        }
    }

    /// Evaluate the exact cascaded thermal photon occupation, RF & passive heat load, and
    /// input-referred system noise temperature across all stages at `frequency`.
    pub fn evaluate(&self, frequency: Frequency) -> Result<CryoBudgetReport, CryoError> {
        let f = frequency.into_base();
        let t_in = self.input_temperature.into_base();
        let p_in0 = self.input_rf_power_per_line.into_base();
        if self.stages.is_empty()
            || !(f.is_finite()
                && f > 0.0
                && t_in.is_finite()
                && t_in > 0.0
                && p_in0.is_finite()
                && p_in0 >= 0.0)
        {
            return Err(CryoError::InvalidChain);
        }

        let mut n_cur =
            CallenWeltonNoise::thermal_photons(frequency, self.input_temperature)?.into_base();
        let mut p_rf = p_in0;
        let mut cum_gain = 1.0_f64;
        let mut t_sys_in =
            CallenWeltonNoise::effective_temperature(frequency, self.input_temperature)?
                .into_base();
        let mut within_budget = true;
        let mut reports = Vec::with_capacity(self.stages.len());

        for st in &self.stages {
            let tk = st.temperature.into_base();
            let cap = st.cooling_capacity.into_base();
            let q_pass = st.passive_heat_load_per_line.into_base();
            let t_amp = st.amplifier_noise_temp.into_base();
            if !(tk.is_finite()
                && tk > 0.0
                && st.attenuation_db.is_finite()
                && st.attenuation_db >= 0.0
                && st.gain_db.is_finite()
                && st.gain_db >= 0.0
                && t_amp.is_finite()
                && t_amp >= 0.0
                && cap.is_finite()
                && cap > 0.0
                && q_pass.is_finite()
                && q_pass >= 0.0)
            {
                return Err(CryoError::InvalidChain);
            }

            let att = 10.0_f64.powf(st.attenuation_db / 10.0); // >= 1
            let gain = 10.0_f64.powf(st.gain_db / 10.0);
            let n_stage =
                CallenWeltonNoise::thermal_photons(frequency, st.temperature)?.into_base();

            // Passive attenuator thermal photon cascade (Krinner et al. 2019):
            let n_after_att = n_cur / att + (1.0 - 1.0 / att) * n_stage;
            // Active amplifier amplifies both input thermal AND vacuum zero-point (1/2) photons
            // plus its added input-referred noise `k_B T_amp / (h f)`:
            //   n_tot,out = G * (n_after_att + 1/2 + n_amp_added) => n_out = n_tot,out - 1/2,
            // preserving the exact Caves / Friis identity T_out == cum_gain * T_sys_in!
            let n_amp_added = (K_B * t_amp) / (H_PLANCK * f);
            let n_out = if st.gain_db != 0.0 || t_amp > 0.0 {
                gain * (n_after_att + 0.5 + n_amp_added) - 0.5
            } else {
                n_after_att
            };

            // Friis input-referred noise temperature update (with quantum effective stage temperature):
            let t_stage_eff =
                CallenWeltonNoise::effective_temperature(frequency, st.temperature)?.into_base();
            // Attenuator noise referred to its input is (att - 1) * T_stage_eff.
            t_sys_in += ((att - 1.0) * t_stage_eff) / cum_gain;
            cum_gain /= att;
            if t_amp > 0.0 {
                t_sys_in += t_amp / cum_gain;
            }
            cum_gain *= gain;

            // RF power dissipated in this stage's attenuator per line: P_in * (1 - 1 / att).
            let p_diss_line = p_rf * (1.0 - 1.0 / att);
            p_rf = (p_rf / att) * gain;
            let q_total = (q_pass + p_diss_line) * (st.line_count as f64);
            let util = q_total / cap;
            if util >= 1.0 {
                within_budget = false;
            }

            let t_out = (n_out + 0.5) * H_PLANCK * f / K_B;
            reports.push(CryoStageReport {
                name: st.name.clone(),
                temperature: st.temperature,
                output_photons: Dimensionless::from_base(n_out),
                output_noise_temperature: ThermodynamicTemperature::from_base(t_out),
                total_heat_load: Power::from_base(q_total),
                cooling_utilization: Dimensionless::from_base(util),
            });
            n_cur = n_out;
        }

        Ok(CryoBudgetReport {
            frequency,
            stages: reports,
            final_photons: Dimensionless::from_base(n_cur),
            input_referred_noise_temperature: ThermodynamicTemperature::from_base(t_sys_in),
            within_cooling_budget: within_budget,
        })
    }
}
