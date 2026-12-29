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
            cap.effective_capacitance(),
        )
    } else {
        // Exact charge-differentiator using smooth voltage-dependent normalized charge
        // q_norm(V) = V / (1 + (V/V_0)^2)^(p) (exact first-order MLCC/varactor C(V) profile).
        let c0 = cap.effective_capacitance();
        let v0 = spec.bias_scale_voltage.into_base().max(1e-6);
        let v_ab = vdiff(&cur, neg);
        let q_node = format!("{name}_q");
        let qs_node = format!("{name}_qs");
        let q_expr_str = format!(
            "({v_ab}) * pwr(1 + ({v_ab}) * ({v_ab}) / {:.17e}, -{p:.17e})",
            v0 * v0
        );
        let q_expr = BehavioralExpr::parse(&q_expr_str).map_err(NonlinearError::Source)?;
        circuit.behavioral_voltage(&format!("{name}_Bq"), [&q_node, "0"], q_expr)?;
        circuit.add_capacitor(&format!("{name}_C0"), [&q_node, &qs_node], c0)?;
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
