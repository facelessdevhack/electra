//! Charge-conserving nonlinear capacitor (Class 2 MLCC / varactor DC-bias derating) and
//! multi-branch Zubieta–Bonert supercapacitor MNA stamps.
use super::vdiff;
use crate::nonlinear::{NonlinearCircuit, NonlinearError};
use crate::{BehavioralExpr, Capacitance, Dimensionless, ElectricPotential};
use electra_ac::components::{RealCapacitor, Supercapacitor};

/// Stamp a [`RealCapacitor`] between `[pos, neg]` using an exact charge-differentiator branch
/// (preserving DC-bias derating `C(V) = C_0 / (1 + (V/V_0)^2)^p`), series `ESR`/`ESL`, and
/// parallel DC leakage resistance.
pub fn stamp_real_capacitor(
    circuit: &mut NonlinearCircuit<'_>,
    name: &str,
    [pos, neg]: [&str; 2],
    cap: &RealCapacitor,
) -> Result<(), NonlinearError> {
    let spec = cap.spec();
    let mut cur = pos.to_owned();
    let esr = cap.effective_esr();
    if esr.into_base() > 0.0 {
        let next = format!("{name}_esr");
        circuit.add_resistor(&format!("{name}_ESR"), [&cur, &next], esr)?;
        cur = next;
    }
    if spec.esl.into_base() > 0.0 {
        let next = format!("{name}_esl");
        circuit.add_inductor(&format!("{name}_ESL"), [&cur, &next], spec.esl)?;
        cur = next;
    }
    if spec.leakage_resistance.into_base().is_finite() {
        circuit.add_resistor(
            &format!("{name}_Rleak"),
            [&cur, neg],
            spec.leakage_resistance,
        )?;
    }

    let p = spec.bias_exponent;
    if p == 0.0 {
        circuit.add_capacitor(
            &format!("{name}_C"),
            [&cur, neg],
            cap.zero_bias_capacitance(),
        )
    } else {
        // Use zero-bias temperature-adjusted C_T (avoiding double DC-bias derating)
        // and stamp a strictly passive charge Q(V) = C_T * int_0^V (1 + (u/V_0)^2)^(-p) du
        // so dQ/dV > 0 holds for all V and all p > 0 (including Y5V with p = 0.65).
        let c_t = cap.zero_bias_capacitance();
        let v0 = spec.bias_scale_voltage.into_base().max(1e-6);
        let v_ab = vdiff(&cur, neg);
        let q_node = format!("{name}_q");
        let qs_node = format!("{name}_qs");
        let q_expr_str = if (p - 1.0).abs() < 1e-12 {
            format!("{v0:.17e} * atan(({v_ab}) / {v0:.17e})")
        } else if p < 1.0 {
            // Substitute u = V_0 * tan(theta), theta in [0, atan(V / V_0)]:
            //   int_0^V (1 + (u/V_0)^2)^(-p) du = V_0 * a * int_0^1 cos(t * a)^(2p - 2) dt
            // Evaluated via 4-point Gauss-Legendre quadrature on [0, 1]. Since cos(t*a) > 0
            // strictly for |a| < pi/2, the integrand is strictly positive everywhere.
            let a = format!("atan(({v_ab}) / {v0:.17e})");
            let exp_c = 2.0 * p - 2.0;
            const GL_T: [f64; 4] = [
                0.069_431_844_202_973_71,
                0.330_009_478_207_571_87,
                0.669_990_521_792_428_1,
                0.930_568_155_797_026_2,
            ];
            const GL_W: [f64; 4] = [
                0.173_927_422_568_726_93,
                0.326_072_577_431_273_1,
                0.326_072_577_431_273_1,
                0.173_927_422_568_726_93,
            ];
            let mut sum = String::new();
            for (k, (&tk, &wk)) in GL_T.iter().zip(&GL_W).enumerate() {
                if k > 0 {
                    sum.push_str(" + ");
                }
                sum.push_str(&format!(
                    "{wk:.17e} * pwr(cos({tk:.17e} * ({a})), {exp_c:.17e})"
                ));
            }
            format!("{v0:.17e} * ({a}) * ({sum})")
        } else {
            // Strictly passive monotonic fallback for p > 1:
            //   Q(V) = (V_0 / sqrt(p)) * atan(sqrt(p) * V / V_0),
            //   dQ/dV = 1 / (1 + p * (V/V_0)^2) > 0 everywhere.
            let sp = p.sqrt();
            let scale = v0 / sp;
            format!("{scale:.17e} * atan({sp:.17e} * ({v_ab}) / {v0:.17e})")
        };
        let q_expr = BehavioralExpr::parse(&q_expr_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_voltage(&format!("{name}_Bq"), [&q_node, "0"], q_expr)?;
        circuit.add_capacitor(&format!("{name}_C0"), [&q_node, &qs_node], c_t)?;
        let sense = circuit.add_voltage_source(
            &format!("{name}_Vs"),
            [&qs_node, "0"],
            ElectricPotential::from_base(0.0),
        )?;
        circuit.add_cccs(
            &format!("{name}_Fc"),
            [&cur, neg],
            sense,
            Dimensionless::from_base(1.0),
        )
    }
}

/// Stamp a Zubieta–Bonert multi-branch [`Supercapacitor`] (EDLC, pseudocapacitor, or hybrid LIC)
/// between `[pos, neg]`, including immediate voltage-dependent capacitance `C_0 + k_v |V|`,
/// delayed pore-diffusion/redox branch `(R_d, C_d)`, long-term redistribution branch `(R_l, C_l)`,
/// and parallel leakage `R_leak`.
pub fn stamp_supercapacitor(
    circuit: &mut NonlinearCircuit<'_>,
    name: &str,
    [pos, neg]: [&str; 2],
    sc: &Supercapacitor,
) -> Result<(), NonlinearError> {
    let spec = sc.spec();
    // 1. Immediate branch: R_i in series with nonlinear C_i(V) = C_0 + k_v |V|.
    let im_mid = format!("{name}_im");
    circuit.add_resistor(&format!("{name}_Ri"), [pos, &im_mid], spec.immediate_r)?;
    let kv = spec.immediate_kv_f_per_v;
    let c0 = spec.immediate_c0.into_base();
    if kv > 0.0 {
        let v_ab = vdiff(&im_mid, neg);
        let q_node = format!("{name}_qi");
        let qs_node = format!("{name}_qis");
        // Q(V) = C_0 * V + 0.5 * k_v * V * sqrt(V^2 + 1e-4) -> dQ/dV ≈ C_0 + k_v |V|.
        let q_expr_str = format!(
            "{c0:.17e} * ({v_ab}) + {:.17e} * ({v_ab}) * sqrt(({v_ab}) * ({v_ab}) + 1e-4)",
            0.5 * kv
        );
        let q_expr = BehavioralExpr::parse(&q_expr_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_voltage(&format!("{name}_Bqi"), [&q_node, "0"], q_expr)?;
        circuit.add_capacitor(
            &format!("{name}_C1"),
            [&q_node, &qs_node],
            Capacitance::from_base(1.0),
        )?;
        let sense = circuit.add_voltage_source(
            &format!("{name}_Vsi"),
            [&qs_node, "0"],
            ElectricPotential::from_base(0.0),
        )?;
        circuit.add_cccs(
            &format!("{name}_Fci"),
            [&im_mid, neg],
            sense,
            Dimensionless::from_base(1.0),
        )?;
    } else {
        circuit.add_capacitor(&format!("{name}_Ci"), [&im_mid, neg], spec.immediate_c0)?;
    }

    // 2. Delayed pore-diffusion / redox branch.
    let d_mid = format!("{name}_del");
    circuit.add_resistor(&format!("{name}_Rd"), [pos, &d_mid], spec.delayed_r)?;
    circuit.add_capacitor(&format!("{name}_Cd"), [&d_mid, neg], spec.delayed_c)?;

    // 3. Long-term charge-redistribution branch.
    let l_mid = format!("{name}_lt");
    circuit.add_resistor(&format!("{name}_Rl"), [pos, &l_mid], spec.longterm_r)?;
    circuit.add_capacitor(&format!("{name}_Cl"), [&l_mid, neg], spec.longterm_c)?;

    // 4. Parallel self-discharge leakage resistance.
    circuit.add_resistor(&format!("{name}_Rleak"), [pos, neg], spec.leakage_r)
}
