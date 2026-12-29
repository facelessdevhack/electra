//! Resistors (10 technologies), potentiometers/digipots, NTC/PTC thermistors with electrothermal
//! self-heating, MOV varistors, sensor resistors, and TiO2/VTEAM memristors.
use super::vdiff;
use crate::nonlinear::{NonlinearCircuit, NonlinearError};
use crate::{
    BehavioralExpr, Capacitance, Dimensionless, ElectricCurrent, ElectricPotential,
    ElectricalImpedance, Inductance,
};
use aequitas::systems::si::quantities::{TemperatureDifference, ThermodynamicTemperature};
use std::ops::Div;

/// Inverse temperature coefficient (`1 / K`).
pub type ReciprocalTemperature = <Dimensionless as Div<TemperatureDifference>>::Output;

/// Fixed resistor construction technology.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResistorTechnology {
    /// Carbon composition (high noise, wide TCR, pulse tolerant).
    CarbonComp,
    /// Carbon film.
    CarbonFilm,
    /// Metal film (precision, low noise).
    MetalFilm,
    /// Metal oxide film (high temperature/power).
    MetalOxide,
    /// Thick-film SMD chip resistor.
    ThickFilmSmd,
    /// Thin-film precision SMD resistor.
    ThinFilmSmd,
    /// Wirewound power resistor (notable parasitic `L_s`).
    Wirewound,
    /// Bulk metal foil ultra-precision resistor.
    MetalFoil,
    /// Cement / ceramic encased power resistor.
    Cement,
    /// Industrial grid braking resistor.
    Grid,
}

impl ResistorTechnology {
    /// Default `(tcr_ppm_per_k, vcr_ppm_per_v, series_l_h, parallel_c_f, current_noise_index_db)`.
    #[must_use]
    pub const fn defaults(self) -> (f64, f64, f64, f64, f64) {
        match self {
            Self::CarbonComp => (1200.0, -500.0, 2e-9, 0.3e-12, 10.0),
            Self::CarbonFilm => (-350.0, -20.0, 3e-9, 0.2e-12, -10.0),
            Self::MetalFilm => (25.0, -1.0, 2e-9, 0.15e-12, -25.0),
            Self::MetalOxide => (200.0, -5.0, 5e-9, 0.2e-12, -15.0),
            Self::ThickFilmSmd => (100.0, -10.0, 0.5e-9, 0.05e-12, -15.0),
            Self::ThinFilmSmd => (15.0, -0.5, 0.4e-9, 0.05e-12, -30.0),
            Self::Wirewound => (30.0, 0.0, 500e-9, 1.0e-12, -35.0),
            Self::MetalFoil => (2.0, -0.05, 0.3e-9, 0.04e-12, -40.0),
            Self::Cement => (150.0, 0.0, 200e-9, 0.8e-12, -20.0),
            Self::Grid => (300.0, 0.0, 2e-6, 2.0e-12, -25.0),
        }
    }
}

/// Realistic fixed resistor with TCR, VCR, and parasitic `L_s`, `C_p`.
#[derive(Clone, Copy, Debug)]
pub struct RealResistor {
    /// Construction technology.
    pub technology: ResistorTechnology,
    /// Nominal resistance at `ref_temp`.
    pub nominal: ElectricalImpedance,
    /// Linear temperature coefficient `alpha_1` (`1/K`).
    pub tcr1: ReciprocalTemperature,
    /// Reference temperature `T_ref`.
    pub ref_temp: ThermodynamicTemperature,
    /// Voltage coefficient of resistance (`1/V`).
    pub vcr_per_v: f64,
    /// Series lead/winding inductance `L_s`.
    pub parasitic_l: Inductance,
    /// Parallel end-cap capacitance `C_p`.
    pub parasitic_c: Capacitance,
    /// Rated maximum continuous power dissipation (W).
    pub rated_power_w: f64,
}

impl RealResistor {
    /// Build a technology-preset real resistor.
    #[must_use]
    pub fn preset(
        technology: ResistorTechnology,
        nominal: ElectricalImpedance,
        rated_power_w: f64,
    ) -> Self {
        let (tcr_ppm, vcr_ppm, ls, cp, _) = technology.defaults();
        Self {
            technology,
            nominal,
            tcr1: ReciprocalTemperature::from_base(tcr_ppm * 1e-6),
            ref_temp: ThermodynamicTemperature::from_base(298.15),
            vcr_per_v: vcr_ppm * 1e-6,
            parasitic_l: Inductance::from_base(ls),
            parasitic_c: Capacitance::from_base(cp),
            rated_power_w,
        }
    }

    /// Resistance evaluated at `(temperature, voltage)`.
    #[must_use]
    pub fn resistance_at(
        &self,
        temperature: ThermodynamicTemperature,
        voltage: ElectricPotential,
    ) -> ElectricalImpedance {
        let dt = temperature.into_base() - self.ref_temp.into_base();
        let tf = (1.0 + self.tcr1.into_base() * dt).max(0.1);
        let vf = (1.0 + self.vcr_per_v * voltage.into_base().abs()).max(0.1);
        ElectricalImpedance::from_base(self.nominal.into_base() * tf * vf)
    }

    /// Stamp `(R(T) + L_s) || C_p` between `[a, b]`.
    pub fn stamp(
        &self,
        circuit: &mut NonlinearCircuit<'_>,
        name: &str,
        [a, b]: [&str; 2],
        temperature: ThermodynamicTemperature,
    ) -> Result<(), NonlinearError> {
        let r = self.resistance_at(temperature, ElectricPotential::from_base(0.0));
        if self.parasitic_l.into_base() > 0.0 {
            let mid = format!("{name}_ls");
            circuit.add_resistor(&format!("{name}_R"), [a, &mid], r)?;
            circuit.add_inductor(&format!("{name}_Ls"), [&mid, b], self.parasitic_l)?;
        } else {
            circuit.add_resistor(&format!("{name}_R"), [a, b], r)?;
        }
        if self.parasitic_c.into_base() > 0.0 {
            circuit.add_capacitor(&format!("{name}_Cp"), [a, b], self.parasitic_c)?;
        }
        Ok(())
    }
}

/// Rotary/slide potentiometer or N-bit digital potentiometer (`digipot`).
#[derive(Clone, Copy, Debug)]
pub struct Potentiometer {
    /// End-to-end nominal resistance `R_tot`.
    pub total_resistance: ElectricalImpedance,
    /// Wiper position fraction `alpha in [0, 1]`.
    pub position: Dimensionless,
    /// True for logarithmic audio taper, false for linear taper.
    pub log_taper: bool,
    /// Wiper contact resistance `R_w`.
    pub wiper_resistance: ElectricalImpedance,
}

impl Potentiometer {
    /// Effective wiper fraction after taper shaping.
    #[must_use]
    pub fn effective_fraction(&self) -> f64 {
        let x = self.position.into_base().clamp(0.0, 1.0);
        if self.log_taper {
            // Standard 10% midpoint audio taper approximation: (100^x - 1) / 99
            ((100.0_f64.powf(x)) - 1.0) / 99.0
        } else {
            x
        }
    }

    /// Construct a digital potentiometer at integer `code` in `0..=steps`.
    #[must_use]
    pub fn digipot(
        total_resistance: ElectricalImpedance,
        bits: u8,
        code: u32,
        wiper_resistance: ElectricalImpedance,
    ) -> Self {
        let max_code = ((1u64 << bits.min(24)) - 1) as f64;
        Self {
            total_resistance,
            position: Dimensionless::from_base((code as f64 / max_code.max(1.0)).clamp(0.0, 1.0)),
            log_taper: false,
            wiper_resistance,
        }
    }

    /// Stamp between `[top, wiper, bottom]`.
    pub fn stamp(
        &self,
        circuit: &mut NonlinearCircuit<'_>,
        name: &str,
        [top, wiper, bottom]: [&str; 3],
    ) -> Result<(), NonlinearError> {
        let rtot = self.total_resistance.into_base().max(1e-6);
        let frac = self.effective_fraction().clamp(1e-6, 1.0 - 1e-6);
        let mid = format!("{name}_tap");
        circuit.add_resistor(
            &format!("{name}_Rt"),
            [top, &mid],
            ElectricalImpedance::from_base(rtot * (1.0 - frac)),
        )?;
        circuit.add_resistor(
            &format!("{name}_Rb"),
            [&mid, bottom],
            ElectricalImpedance::from_base(rtot * frac),
        )?;
        let rw = self.wiper_resistance.into_base().max(1e-6);
        circuit.add_resistor(
            &format!("{name}_Rw"),
            [&mid, wiper],
            ElectricalImpedance::from_base(rw),
        )
    }
}

/// Thermistor physics model family.
#[derive(Clone, Copy, Debug)]
pub enum ThermistorKind {
    /// NTC Beta equation: `R(T) = R_0 * exp(beta * (1/T - 1/T_0))`.
    NtcBeta {
        /// Reference resistance `R_0`.
        r0: f64,
        /// Reference temperature `T_0` (K).
        t0: f64,
        /// Material constant `B` (K).
        beta_k: f64,
    },
    /// NTC Steinhart–Hart polynomial: `1/T = A + B ln(R) + C (ln(R))^3`.
    NtcSteinhartHart {
        /// Coefficient `A`.
        a: f64,
        /// Coefficient `B`.
        b: f64,
        /// Coefficient `C`.
        c: f64,
    },
    /// PTC Curie-transition resettable thermistor: `R(T) = R_0 * (1 + exp((T - T_c)/delta_t))`.
    PtcCurie {
        /// Low-temperature baseline resistance `R_0`.
        r0: f64,
        /// Curie transition temperature `T_c` (K).
        t_curie_k: f64,
        /// Transition sharpness width (K).
        width_k: f64,
        /// High-temperature resistance ratio ceiling.
        max_ratio: f64,
    },
}

/// NTC / PTC thermistor with optional electrothermal self-heating MNA stamp.
#[derive(Clone, Copy, Debug)]
pub struct Thermistor {
    /// Resistance-temperature law.
    pub kind: ThermistorKind,
    /// Thermal dissipation constant `delta` (W/K) for self-heating.
    pub dissipation_w_per_k: f64,
    /// Thermal capacitance `C_th` (J/K).
    pub thermal_capacitance_j_per_k: f64,
}

impl Thermistor {
    /// Evaluate resistance at temperature `t`.
    #[must_use]
    pub fn resistance_at(&self, t: ThermodynamicTemperature) -> ElectricalImpedance {
        let tk = t.into_base().max(1.0);
        let r = match self.kind {
            ThermistorKind::NtcBeta { r0, t0, beta_k } => {
                r0 * (beta_k * (1.0 / tk - 1.0 / t0)).clamp(-30.0, 30.0).exp()
            }
            ThermistorKind::NtcSteinhartHart { a, b, c } => {
                let x = if c.abs() < 1e-18 {
                    (1.0 / tk - a) / b.max(1e-30)
                } else {
                    // Cardano initial root of c*x^3 + b*x + (a - 1/T) = 0 + Newton polish.
                    let q = (a - 1.0 / tk) / c;
                    let p = b / c;
                    let half_q = 0.5 * q;
                    let disc = (half_q * half_q + (p / 3.0).powi(3)).max(0.0).sqrt();
                    let mut x = (-half_q + disc).cbrt() + (-half_q - disc).cbrt();
                    for _ in 0..4 {
                        let f = a + b * x + c * x * x * x - 1.0 / tk;
                        let df = b + 3.0 * c * x * x;
                        if df.abs() < 1e-30 || !df.is_finite() {
                            break;
                        }
                        let next = x - f / df;
                        if next.is_finite() {
                            x = next;
                        } else {
                            break;
                        }
                    }
                    x
                };
                x.clamp(-20.0, 30.0).exp()
            }
            ThermistorKind::PtcCurie {
                r0,
                t_curie_k,
                width_k,
                max_ratio,
            } => {
                let s = ((tk - t_curie_k) / width_k.max(0.1)).clamp(-40.0, 40.0);
                r0 * (1.0 + max_ratio / (1.0 + (-s).exp()))
            }
        };
        ElectricalImpedance::from_base(r)
    }

    /// Stamp a self-heating thermistor between `[a, b]` with explicit thermal temperature-rise node
    /// `{name}_dT` above `ambient` (`V({name}_dT) = T - T_amb` in Kelvin).
    pub fn stamp_self_heating(
        &self,
        circuit: &mut NonlinearCircuit<'_>,
        name: &str,
        [a, b]: [&str; 2],
        ambient: ThermodynamicTemperature,
    ) -> Result<String, NonlinearError> {
        let dt_node = format!("{name}_dT");
        let v_ab = vdiff(a, b);
        let t_amb = ambient.into_base().max(1.0);
        let g_th = self.dissipation_w_per_k.max(1e-9);
        circuit.add_resistor(
            &format!("{name}_Rth#load"),
            [&dt_node, "0"],
            ElectricalImpedance::from_base(g_th.recip()),
        )?;
        if self.thermal_capacitance_j_per_k > 0.0 {
            circuit.add_capacitor(
                &format!("{name}_Cth"),
                [&dt_node, "0"],
                Capacitance::from_base(self.thermal_capacitance_j_per_k),
            )?;
        }
        let g_expr_str = match self.kind {
            ThermistorKind::NtcBeta { r0, t0, beta_k } => {
                let t_expr = format!("max({t_amb:.17e} + V({dt_node}), 50)");
                format!(
                    "({v_ab}) * ({:.17e}) * exp(min(max(-{beta_k:.17e} * (1 / ({t_expr}) - {:.17e}), -40), 40))",
                    r0.recip(),
                    t0.recip()
                )
            }
            ThermistorKind::PtcCurie {
                r0,
                t_curie_k,
                width_k,
                max_ratio,
            } => {
                let t_expr = format!("({t_amb:.17e} + V({dt_node}))");
                format!(
                    "({v_ab}) / ({r0:.17e} * (1 + {max_ratio:.17e} / (1 + exp(min(max(-({t_expr} - {t_curie_k:.17e}) / {:.17e}, -40), 40)))))",
                    width_k.max(0.1)
                )
            }
            ThermistorKind::NtcSteinhartHart { b, c, .. } => {
                let r_amb = self.resistance_at(ambient).into_base();
                let ln_r = r_amb.max(1e-12).ln();
                let beta_eff = (b + 3.0 * c * ln_r * ln_r).max(1e-12).recip();
                let t_expr = format!("max({t_amb:.17e} + V({dt_node}), 50)");
                format!(
                    "({v_ab}) * ({:.17e}) * exp(min(max(-{beta_eff:.17e} * (1 / ({t_expr}) - {:.17e}), -40), 40))",
                    r_amb.recip(),
                    t_amb.recip()
                )
            }
        };
        let i_expr = BehavioralExpr::parse(&g_expr_str).map_err(NonlinearError::Source)?;
        let p_expr_str = format!("({v_ab}) * ({g_expr_str})");
        let p_expr = BehavioralExpr::parse(&p_expr_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_current(&format!("{name}_Bth"), [a, b], i_expr)?;
        circuit.behavioral_current(&format!("{name}_Bheat"), ["0", &dt_node], p_expr)?;
        Ok(dt_node)
    }
}

/// Metal-Oxide Varistor (MOV) surge clamp with smooth power-law `I = I_ref * (|V| / V_n)^alpha`.
#[derive(Clone, Copy, Debug)]
pub struct Varistor {
    /// Nominal clamping voltage `V_n` (at current `i_ref`).
    pub nominal_voltage: ElectricPotential,
    /// Reference current `I_ref` (typically `1 mA`).
    pub reference_current: ElectricCurrent,
    /// Nonlinearity exponent `alpha` (typically `20–40`).
    pub exponent: f64,
    /// Parallel off-state leakage resistance `R_leak`.
    pub leakage_resistance: ElectricalImpedance,
}

impl Varistor {
    /// Evaluate symmetric clamping current at voltage `v`.
    #[must_use]
    pub fn current(&self, v: ElectricPotential) -> ElectricCurrent {
        let vf = v.into_base();
        let vn = self.nominal_voltage.into_base().max(1e-6);
        let ratio = (vf.abs() / vn).min(2.5);
        let i_mov = self.reference_current.into_base() * ratio.powf(self.exponent) * vf.signum();
        let i_leak = vf / self.leakage_resistance.into_base().max(1.0);
        ElectricCurrent::from_base(i_mov + i_leak)
    }

    /// Stamp this MOV between `[a, b]`.
    pub fn stamp(
        &self,
        circuit: &mut NonlinearCircuit<'_>,
        name: &str,
        [a, b]: [&str; 2],
    ) -> Result<(), NonlinearError> {
        let v_ab = vdiff(a, b);
        let vn = self.nominal_voltage.into_base().max(1e-6);
        let iref = self.reference_current.into_base();
        let exp = self.exponent.clamp(1.0, 45.0);
        // C^1 linear tangent continuation beyond |V / V_n| = 2.5 prevents overflow on high surges.
        let r_max = 2.5_f64;
        let g_hi = iref * exp * r_max.powf(exp - 1.0) / vn;
        let r_c = format!("min(max(({v_ab}) / {vn:.17e}, -{r_max:.1}), {r_max:.1})");
        let expr_str = format!(
            "{iref:.17e} * pwr({r_c}, {exp:.17e}) + {g_hi:.17e} * (({v_ab}) - ({r_c}) * {vn:.17e})"
        );
        let expr = BehavioralExpr::parse(&expr_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_current(&format!("{name}_Bmov"), [a, b], expr)?;
        circuit.add_resistor(&format!("{name}_Rleak"), [a, b], self.leakage_resistance)
    }
}

/// Environmental & physical sensor resistor variants.
#[derive(Clone, Copy, Debug)]
pub enum SensorResistor {
    /// Light-Dependent Resistor (LDR): `R(E) = R_10 * (E / 10)^(-gamma)`.
    Ldr {
        /// Resistance at 10 lux.
        r_at_10_lux: f64,
        /// Photoresponse exponent `gamma` (`~0.6–0.9`).
        gamma: f64,
    },
    /// Magnetoresistor (AMR / GMR / TMR): `R(theta) = R_0 * (1 + mr_ratio * sin^2(theta/2))`.
    Magnetoresistor {
        /// Parallel-state resistance `R_0`.
        r_parallel: f64,
        /// Relative magnetoresistance ratio (`0.02` AMR, `0.2` GMR, `1.5` TMR).
        mr_ratio: f64,
    },
    /// Strain gauge: `R(eps) = R_0 * (1 + GF * eps)`.
    StrainGauge {
        /// Unstrained resistance `R_0`.
        r0: f64,
        /// Gauge factor `GF` (`~2` metal foil, `~100` semiconductor).
        gauge_factor: f64,
    },
    /// Force-Sensing Resistor (FSR): `R(F) = R_1 * F^(-beta)`.
    Fsr {
        /// Resistance at 1 N force.
        r_at_1n: f64,
        /// Force sensitivity exponent `beta`.
        beta: f64,
    },
    /// Hygristor (humidity-sensitive resistor): `R(RH) = R_0 * exp(-k * RH)`.
    Hygristor {
        /// Resistance at 0% RH.
        r0: f64,
        /// Humidity decay coefficient per `%RH`.
        decay_per_pct: f64,
    },
}

impl SensorResistor {
    /// Evaluate resistance at the relevant scalar stimulus (lux, radians, strain, N, or %RH).
    #[must_use]
    pub fn resistance_at(&self, stimulus: f64) -> ElectricalImpedance {
        let r = match *self {
            Self::Ldr { r_at_10_lux, gamma } => {
                r_at_10_lux * (stimulus.max(1e-3) / 10.0).powf(-gamma)
            }
            Self::Magnetoresistor {
                r_parallel,
                mr_ratio,
            } => {
                let s = (0.5 * stimulus).sin();
                r_parallel * (1.0 + mr_ratio * s * s)
            }
            Self::StrainGauge { r0, gauge_factor } => {
                (r0 * (1.0 + gauge_factor * stimulus)).max(1e-3)
            }
            Self::Fsr { r_at_1n, beta } => r_at_1n * stimulus.max(1e-4).powf(-beta),
            Self::Hygristor { r0, decay_per_pct } => {
                r0 * (-decay_per_pct * stimulus.clamp(0.0, 100.0)).exp()
            }
        };
        ElectricalImpedance::from_base(r)
    }
}

/// Memristor boundary window function.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MemristorWindow {
    /// Joglekar symmetric window `1 - (2 w - 1)^(2p)`.
    Joglekar {
        /// Positive integer order `p`.
        order: u32,
    },
    /// Smooth quadratic boundary window `4 w (1 - w)`.
    Quadratic,
}

/// Strukov–Williams TiO2 / VTEAM nonlinear memristor with explicit state variable `w in (0, 1)`.
#[derive(Clone, Copy, Debug)]
pub struct Memristor {
    /// Low-resistance state `R_on` (`w = 1`).
    pub r_on: ElectricalImpedance,
    /// High-resistance state `R_off` (`w = 0`).
    pub r_off: ElectricalImpedance,
    /// Drift mobility factor `k_w = mu_v * R_on / D^2` (`1 / (A·s)`).
    pub mobility_factor_per_a_s: f64,
    /// Initial normalized state `w_0 in (0, 1)`.
    pub initial_state: f64,
    /// Boundary window preventing drift outside `(0, 1)`.
    pub window: MemristorWindow,
}

impl Memristor {
    /// Instantaneous memristance `M(w) = R_on * w + R_off * (1 - w)`.
    #[must_use]
    pub fn resistance_at_state(&self, w: f64) -> ElectricalImpedance {
        let wc = w.clamp(0.0, 1.0);
        ElectricalImpedance::from_base(
            self.r_on.into_base() * wc + self.r_off.into_base() * (1.0 - wc),
        )
    }

    /// Stamp this memristor between `[a, b]` with explicit state node `{name}_w`
    /// (`V({name}_w) = w in [0, 1]`), producing pinched `I–V` hysteresis loops in transient & HB!
    pub fn stamp(
        &self,
        circuit: &mut NonlinearCircuit<'_>,
        name: &str,
        [a, b]: [&str; 2],
    ) -> Result<String, NonlinearError> {
        let w_node = format!("{name}_w");
        let ron = self.r_on.into_base().max(1e-6);
        let roff = self.r_off.into_base().max(ron);
        let v_ab = vdiff(a, b);
        let w_cl = format!("min(max(V({w_node}), 0.001), 0.999)");
        let m_expr = format!("({ron:.17e} * {w_cl} + {roff:.17e} * (1 - {w_cl}))");
        let i_expr_str = format!("({v_ab}) / {m_expr}");
        let i_expr = BehavioralExpr::parse(&i_expr_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_current(&format!("{name}_Bmem"), [a, b], i_expr)?;

        // State equation: C_w * dw/dt = k_w * i(t) * f(w) - g_dc * (w - w0)
        // Tiny DC anchor g_dc ensures non-singular DC OP at w = w0 without distorting AC/transient!
        let g_dc: f64 = 1e-6;
        circuit.add_capacitor(
            &format!("{name}_Cw"),
            [&w_node, "0"],
            Capacitance::from_base(1.0),
        )?;
        circuit.add_resistor(
            &format!("{name}_Rdc#load"),
            [&w_node, "0"],
            ElectricalImpedance::from_base(g_dc.recip()),
        )?;
        let win = match self.window {
            MemristorWindow::Quadratic => format!("(4 * {w_cl} * (1 - {w_cl}))"),
            MemristorWindow::Joglekar { order } => {
                let exp = (2 * order.max(1)) as f64;
                format!("(1 - pwr(abs(2 * {w_cl} - 1), {exp:.1}))")
            }
        };
        let dw_str = format!(
            "{:.17e} * ({i_expr_str}) * {win} + {:.17e}",
            self.mobility_factor_per_a_s,
            g_dc * self.initial_state.clamp(0.01, 0.99)
        );
        let dw_expr = BehavioralExpr::parse(&dw_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_current(&format!("{name}_Bdw"), ["0", &w_node], dw_expr)?;
        Ok(w_node)
    }
}
