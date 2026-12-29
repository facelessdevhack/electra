//! Verification of Track 2 superconducting circuit devices (RCSJ, DC SQUID, nonlinear kinetic
//! inductance) and cryogenic Callen–Welton / dilution-refrigerator noise budgeting.
use aequitas::systems::si::constants::{BOLTZMANN_CONSTANT, PLANCK_CONSTANT};
use aequitas::systems::si::quantities::{
    Angle, Capacitance, Dimensionless, ElectricCurrent, ElectricalImpedance, Frequency, Inductance,
    MagneticFlux, Power, ThermodynamicTemperature, Time,
};
use electra_ac::Complex64;
use electra_circuit::nonlinear::{
    AcExcitation, HarmonicBalanceSpec, HbExcitation, NewtonOptions, NoiseSpec, NonlinearCircuit,
};
use electra_circuit::parse;
use electra_circuit::quantum::{
    CallenWeltonNoise, CryoChain, DcSquid, JosephsonJunction, JosephsonSpec, KineticInductor,
    SquidSpec, flux_quantum, reduced_flux_quantum, simulate_rcsj_dc_voltage,
};
use std::f64::consts::TAU;

#[test]
fn rcsj_mna_stamp_matches_dc_supercurrent_and_ac_josephson_inductance() {
    let jj = JosephsonJunction::new(JosephsonSpec {
        critical_current: ElectricCurrent::from_base(1.0e-6), // 1 uA -> L_J ~ 329 pH
        capacitance: Capacitance::from_base(50e-15),
        shunt_resistance: ElectricalImpedance::from_base(1000.0),
    })
    .unwrap();

    // Drive JJ with DC current I_dc = 0.5 * I_c -> superconducting branch: V = 0, phi = asin(0.5) = pi/6!
    let i_dc = 0.5e-6;
    let deck = format!("Ibias 0 node {i_dc:.12e}\n");
    let mut ckt = NonlinearCircuit::new(parse(&deck).unwrap());
    let handles = jj.stamp(&mut ckt, "J1", ["node", "0"]).unwrap();

    let dc = ckt.operating_point(NewtonOptions::default()).unwrap();
    let v_node = dc.voltage("node").unwrap().into_base();
    let phi = dc.voltage(&handles.phase_node).unwrap().into_base();
    assert!(
        v_node.abs() < 1e-12,
        "superconducting state must have V = 0, got {v_node}"
    );
    assert!(
        (phi - 0.5_f64.asin()).abs() < 1e-10,
        "expected phi = pi/6, got {phi}"
    );

    // Small-signal AC around phi = pi/6 must yield exact parallel (L_J(phi) || C_J || R_N) impedance!
    let exc = AcExcitation::Current(ElectricCurrent::from_base(Complex64::new(1.0, 0.0)));
    let ss = ckt
        .small_signal(NewtonOptions::default())
        .unwrap()
        .with_source("Ibias", exc)
        .unwrap();
    let f = Frequency::from_base(5.0e9);
    let ac = ss.solve(f).unwrap();
    // Ibias enters `node` from ground, so V(node) = Z_jj(f) * 1 A!
    let z_sim = ac.voltage("node").unwrap().into_base();
    let omega = TAU * f.into_base();
    let lj_bias = jj.inductance_at_phase(0.5_f64.asin()).into_base();
    let y_ref = Complex64::new(1.0 / 1000.0, omega * 50e-15 - 1.0 / (omega * lj_bias));
    let z_ref = Complex64::new(1.0, 0.0) / y_ref;
    assert!(
        (z_sim - z_ref).norm() / z_ref.norm() < 1e-7,
        "AC Z_jj mismatch: sim={z_sim:?} ref={z_ref:?}"
    );
}

#[test]
fn rcsj_rk4_matches_overdamped_iv_and_shapiro_steps() {
    let ic = 100e-6;
    let rn = 5.0;
    let jj = JosephsonJunction::new(JosephsonSpec {
        critical_current: ElectricCurrent::from_base(ic),
        capacitance: Capacitance::from_base(0.0), // overdamped beta_C = 0
        shunt_resistance: ElectricalImpedance::from_base(rn),
    })
    .unwrap();

    // Analytic overdamped DC I-V: <V> = R_N * sqrt(I^2 - I_c^2) for I > I_c.
    let i_bias = 1.5 * ic;
    let pt = simulate_rcsj_dc_voltage(
        &jj,
        ElectricCurrent::from_base(i_bias),
        ElectricCurrent::from_base(0.0),
        Frequency::from_base(0.0),
        Time::from_base(200e-12),
        Time::from_base(0.05e-12),
    )
    .unwrap();
    let v_ref = rn * (i_bias * i_bias - ic * ic).sqrt();
    assert!(
        (pt.average_voltage.into_base() - v_ref).abs() / v_ref < 5e-3,
        "sim={} ref={}",
        pt.average_voltage.into_base(),
        v_ref
    );

    // RF-driven Shapiro step n = 1 at V_1 = Phi_0 * f_rf!
    let f_rf = 100e9; // 100 GHz -> V_1 ~ 206.78 uV
    let v_shapiro_1 = flux_quantum().into_base() * f_rf;
    let shapiro = simulate_rcsj_dc_voltage(
        &jj,
        ElectricCurrent::from_base(0.95 * ic),
        ElectricCurrent::from_base(0.9 * ic),
        Frequency::from_base(f_rf),
        Time::from_base(1500e-12),
        Time::from_base(0.05e-12),
    )
    .unwrap();
    assert!(
        (shapiro.average_voltage.into_base() - v_shapiro_1).abs() / v_shapiro_1 < 5e-3,
        "expected Shapiro step V_1={v_shapiro_1}, got {}",
        shapiro.average_voltage.into_base()
    );
}

#[test]
fn dc_squid_flux_quantization_and_kinetic_inductor_nonlinearity() {
    let j = JosephsonJunction::new(JosephsonSpec {
        critical_current: ElectricCurrent::from_base(10e-6),
        capacitance: Capacitance::from_base(20e-15),
        shunt_resistance: ElectricalImpedance::from_base(500.0),
    })
    .unwrap();
    let phi0 = flux_quantum().into_base();

    // Zero loop inductance: symmetric SQUID has I_c = 2 I_c0 |cos(pi Phi / Phi_0)|.
    let sq_0 = DcSquid::new(SquidSpec {
        junction_1: j,
        junction_2: j,
        loop_inductance: Inductance::from_base(0.0),
        external_flux: MagneticFlux::from_base(0.0),
    })
    .unwrap();
    let sq_half = DcSquid::new(SquidSpec {
        external_flux: MagneticFlux::from_base(0.5 * phi0),
        ..*sq_0.spec()
    })
    .unwrap();
    let sq_third = DcSquid::new(SquidSpec {
        external_flux: MagneticFlux::from_base(phi0 / 3.0),
        ..*sq_0.spec()
    })
    .unwrap();
    assert!((sq_0.effective_critical_current().into_base() - 20e-6).abs() < 1e-14);
    assert!(sq_half.effective_critical_current().into_base() < 1e-14);
    assert!((sq_third.effective_critical_current().into_base() - 10e-6).abs() < 1e-14);

    // Finite screening beta_L > 0 prevents I_c(Phi_0/2) from vanishing completely!
    let sq_screened = DcSquid::new(SquidSpec {
        junction_1: j,
        junction_2: j,
        loop_inductance: Inductance::from_base(100e-12), // beta_L ~ 1
        external_flux: MagneticFlux::from_base(0.5 * phi0),
    })
    .unwrap();
    let ic_min = sq_screened.effective_critical_current().into_base();
    assert!(
        ic_min > 2e-6 && ic_min < 18e-6,
        "screened I_c min = {ic_min}"
    );

    // Stamp DC SQUID at Phi_0/3 into NonlinearCircuit and verify AC inductance matches phi_0 / I_c(Phi_ext)!
    let mut sq_ckt = NonlinearCircuit::new(parse("Iin 0 a 0\n").unwrap());
    sq_third.stamp(&mut sq_ckt, "SQ1", ["a", "0"]).unwrap();
    let exc = AcExcitation::Current(ElectricCurrent::from_base(Complex64::new(1.0, 0.0)));
    let ss_sq = sq_ckt
        .small_signal(NewtonOptions::default())
        .unwrap()
        .with_source("Iin", exc)
        .unwrap();
    let f_ac = Frequency::from_base(1e9);
    let z_sq = ss_sq.solve(f_ac).unwrap().voltage("a").unwrap().into_base();
    let w = TAU * 1e9;
    let l_eff_ref = reduced_flux_quantum().into_base() / 10e-6; // I_c(Phi_0/3) = 10 uA
    let y_sq_ref = Complex64::new(2.0 / 500.0, w * 40e-15 - 1.0 / (w * l_eff_ref));
    let z_sq_ref = Complex64::new(1.0, 0.0) / y_sq_ref;
    assert!((z_sq - z_sq_ref).norm() / z_sq_ref.norm() < 1e-7);

    // Nonlinear kinetic inductor L(I) = L_0 (1 + (I / I_*)^2):
    // Verify AC differential inductance at DC bias I_0 = 0.5 I_* (1.25 * L_0) AND HB 3rd harmonic!
    let l0 = 10e-9;
    let i_star = 1.0e-3;
    let kin = KineticInductor::new(
        Inductance::from_base(l0),
        ElectricCurrent::from_base(i_star),
    )
    .unwrap();
    let mut k_ckt = NonlinearCircuit::new(parse("Isrc 0 p 0.5m\nRload p 0 50\n").unwrap());
    kin.stamp(&mut k_ckt, "LK1", ["p", "0"]).unwrap();
    let dc_k = k_ckt.operating_point(NewtonOptions::default()).unwrap();
    assert!(dc_k.voltage("p").unwrap().into_base().abs() < 1e-12);
    let ss_k = k_ckt
        .small_signal(NewtonOptions::default())
        .unwrap()
        .with_source(
            "Isrc",
            AcExcitation::Current(ElectricCurrent::from_base(Complex64::new(1.0, 0.0))),
        )
        .unwrap();
    let f_k = Frequency::from_base(1e9);
    let z_k = ss_k.solve(f_k).unwrap().voltage("p").unwrap().into_base();
    let l_diff_ref = l0 * (1.0 + 0.25); // 1.25 * L_0
    let y_k_ref = Complex64::new(1.0 / 50.0, -1.0 / (TAU * 1e9 * l_diff_ref));
    let z_k_ref = Complex64::new(1.0, 0.0) / y_k_ref;
    assert!(
        (z_k - z_k_ref).norm() / z_k_ref.norm() < 1e-7,
        "AC kinetic inductor mismatch: sim={z_k:?} ref={z_k_ref:?}"
    );

    // Harmonic Balance: pure sinusoidal current drive produces 3rd harmonic voltage from cubic flux!
    let hb_k = k_ckt
        .harmonic_balance(
            &HarmonicBalanceSpec {
                fundamental: Frequency::from_base(1e9),
                harmonics: 5,
                source: "Isrc".into(),
                excitation: HbExcitation::Current {
                    dc: ElectricCurrent::from_base(0.0),
                    amplitude: ElectricCurrent::from_base(0.5e-3),
                    phase: Angle::from_base(0.0),
                },
                max_iterations: 200,
                tolerance: Dimensionless::from_base(1e-7),
            },
            NewtonOptions::default(),
        )
        .unwrap();
    let v1 = hb_k.harmonic("p", 1).unwrap().into_base().norm();
    let v3 = hb_k.harmonic("p", 3).unwrap().into_base().norm();
    assert!(v1 > 1e-3);
    assert!(
        v3 > 1e-5,
        "expected cubic 3rd-harmonic voltage from kinetic inductor, got {v3}"
    );
}

#[test]
fn callen_welton_quantum_noise_and_dilution_refrigerator_budget() {
    let r = ElectricalImpedance::from_base(50.0);
    let kb = *BOLTZMANN_CONSTANT.as_base();
    let h = *PLANCK_CONSTANT.as_base();

    // Classical Nyquist limit (300 K, 1 MHz): S_V -> 4 k_B T R.
    let sv_cl = CallenWeltonNoise::voltage_psd(
        r,
        Frequency::from_base(1e6),
        ThermodynamicTemperature::from_base(300.0),
    )
    .unwrap()
    .into_base();
    assert!((sv_cl - 4.0 * kb * 300.0 * 50.0).abs() / sv_cl < 1e-10);

    // Quantum zero-point limit (10 mK, 10 GHz: h f / (2 k_B T) ~ 24 >> 1): S_V -> 2 h f R!
    let sv_q = CallenWeltonNoise::voltage_psd(
        r,
        Frequency::from_base(10e9),
        ThermodynamicTemperature::from_base(0.01),
    )
    .unwrap()
    .into_base();
    let sv_zpf = 2.0 * h * 10e9 * 50.0;
    assert!((sv_q - sv_zpf).abs() / sv_zpf < 1e-12);

    // Circuit quantum_noise_sweep on a 50 Ohm resistor at 10 mK, 6 GHz exceeds classical Nyquist!
    let ckt = NonlinearCircuit::new(parse("R1 out 0 50\n").unwrap());
    let ss = ckt.small_signal(NewtonOptions::default()).unwrap();
    let spec = NoiseSpec {
        output_positive: "out".into(),
        output_negative: None,
        input_source: None,
        temperature: ThermodynamicTemperature::from_base(0.01),
    };
    let q_sum =
        CallenWeltonNoise::quantum_noise_sweep(&ss, &spec, &[Frequency::from_base(6e9)]).unwrap();
    let sv_6g_ref = CallenWeltonNoise::voltage_psd(
        r,
        Frequency::from_base(6e9),
        ThermodynamicTemperature::from_base(0.01),
    )
    .unwrap()
    .into_base();
    assert!((q_sum.points[0].output_psd_v2_hz - sv_6g_ref).abs() / sv_6g_ref < 1e-12);

    // Standard 5-stage 60 dB drive line at 6 GHz: suppresses 300 K (~1040 photons) to < 1e-2 photons at MXC!
    let chain = CryoChain::standard_drive_line(20, Power::from_base(1e-5)); // 20 lines, -20 dBm
    let report = chain.evaluate(Frequency::from_base(6e9)).unwrap();
    assert_eq!(report.stages.len(), 5);
    assert!(report.within_cooling_budget);
    assert!(
        report.final_photons.into_base() < 0.01,
        "expected < 0.01 thermal photons at MXC, got {}",
        report.final_photons.into_base()
    );
}

#[test]
fn dc_squid_asymmetric_screening_sign_and_finite_inductance_mna_stamp() {
    let j1 = JosephsonJunction::new(JosephsonSpec {
        critical_current: ElectricCurrent::from_base(15e-6),
        capacitance: Capacitance::from_base(20e-15),
        shunt_resistance: ElectricalImpedance::from_base(500.0),
    })
    .unwrap();
    let j2 = JosephsonJunction::new(JosephsonSpec {
        critical_current: ElectricCurrent::from_base(5e-6),
        capacitance: Capacitance::from_base(20e-15),
        shunt_resistance: ElectricalImpedance::from_base(500.0),
    })
    .unwrap();
    let l_loop = 100e-12; // 100 pH
    // Exact fluxoid quantization: Phi_tot = Phi_ext + (L/2)(I_1 - I_2).
    // At peak critical current I_c = I_c1 + I_c2 = 20 uA (phi_1 = phi_2 = pi/2),
    // I_1 - I_2 = +10 uA creates positive self-flux +0.5 * L * (I_1 - I_2) = +5e-16 Wb,
    // so peak I_c occurs at Phi_ext = -0.5 * L * (I_c1 - I_c2) = -5e-16 Wb!
    let phi_peak = -0.5 * l_loop * (15e-6 - 5e-6);
    let sq_peak = DcSquid::new(SquidSpec {
        junction_1: j1,
        junction_2: j2,
        loop_inductance: Inductance::from_base(l_loop),
        external_flux: MagneticFlux::from_base(phi_peak),
    })
    .unwrap();
    let sq_opp = DcSquid::new(SquidSpec {
        external_flux: MagneticFlux::from_base(-phi_peak),
        ..*sq_peak.spec()
    })
    .unwrap();
    let ic_peak = sq_peak.effective_critical_current().into_base();
    let ic_opp = sq_opp.effective_critical_current().into_base();
    assert!(
        (ic_peak - 20e-6).abs() < 1e-8,
        "expected peak I_c = 20 uA at Phi_ext = -L(Ic1-Ic2)/2, got ic_peak={ic_peak}, ic_opp={ic_opp}"
    );
    assert!(
        ic_peak > ic_opp + 1e-7,
        "peak must be at -L(Ic1-Ic2)/2 ({ic_peak}) > opposite sign ({ic_opp})"
    );

    // Finite-inductance DcSquid::stamp must converge cleanly in DC OP and small-signal AC!
    let sq_sym = DcSquid::new(SquidSpec {
        junction_1: j1,
        junction_2: j1,
        loop_inductance: Inductance::from_base(100e-12),
        external_flux: MagneticFlux::from_base(0.25 * flux_quantum().into_base()),
    })
    .unwrap();
    let mut ckt = NonlinearCircuit::new(parse("Iin 0 a 5u\n").unwrap());
    sq_sym.stamp(&mut ckt, "SQL", ["a", "0"]).unwrap();
    let dc = ckt
        .operating_point(NewtonOptions::default())
        .expect("finite-L DC SQUID stamp must be non-singular at DC");
    assert!(dc.voltage("a").unwrap().into_base().abs() < 1e-12);
    let ss = ckt
        .small_signal(NewtonOptions::default())
        .unwrap()
        .with_source(
            "Iin",
            AcExcitation::Current(ElectricCurrent::from_base(Complex64::new(1.0, 0.0))),
        )
        .unwrap();
    let z = ss
        .solve(Frequency::from_base(1e9))
        .unwrap()
        .voltage("a")
        .unwrap()
        .into_base();
    assert!(z.re.is_finite() && z.im.is_finite() && z.im > 0.0);
}

#[test]
fn cryo_chain_quantum_amplifier_preserves_vacuum_fluctuations_and_friis_identity() {
    use electra_circuit::quantum::CryoStage;
    let f = Frequency::from_base(6e9);
    let t_sql = CallenWeltonNoise::quantum_limit_temperature(f).unwrap();
    let chain = CryoChain {
        input_temperature: ThermodynamicTemperature::from_base(0.015),
        input_rf_power_per_line: Power::from_base(1e-15),
        stages: vec![CryoStage {
            name: "TWPA".into(),
            temperature: ThermodynamicTemperature::from_base(0.015),
            attenuation_db: 0.0,
            gain_db: 20.0, // G = 100
            amplifier_noise_temp: t_sql,
            cooling_capacity: Power::from_base(1e-3),
            passive_heat_load_per_line: Power::from_base(1e-9),
            line_count: 1,
        }],
    };
    let rep = chain.evaluate(f).unwrap();
    // Exact Friis identity: T_out == G * T_sys_in (both include input vacuum 1/2 photon + SQL 1/2 photon = 1 photon -> 100 photons at output)!
    let t_out = rep.stages[0].output_noise_temperature.into_base();
    let t_sys_in = rep.input_referred_noise_temperature.into_base();
    assert!(
        (t_out - 100.0 * t_sys_in).abs() / (100.0 * t_sys_in) < 1e-12,
        "Friis quantum identity broken: t_out={t_out} vs G*t_sys_in={}",
        100.0 * t_sys_in
    );
}

#[test]
fn josephson_junction_mna_transient_plasma_ringdown() {
    use electra_circuit::TranSpec;
    // Underdamped RCSJ junction pulsed by a small current step (0 -> 0.25 * I_c):
    // must ring at plasma frequency f_p = 1 / (2 pi sqrt(L_J C_J)) and settle to phi = asin(0.25)!
    let ic = 1.0e-6; // L_J ~ 329 pH
    let cj = 200e-15; // f_p ~ 19.6 GHz (T_p ~ 51 ps)
    let jj = JosephsonJunction::new(JosephsonSpec {
        critical_current: ElectricCurrent::from_base(ic),
        capacitance: Capacitance::from_base(cj),
        shunt_resistance: ElectricalImpedance::from_base(200.0), // moderately damped
    })
    .unwrap();
    let deck = "Iin 0 node PULSE(0 0.25u 10p 5p 5p 400p 1n)\n";
    let mut ckt = NonlinearCircuit::new(parse(deck).unwrap());
    let handles = jj.stamp(&mut ckt, "JTR", ["node", "0"]).unwrap();
    let tr = ckt
        .transient_with(
            TranSpec {
                step: Time::from_base(1e-12),
                stop: Time::from_base(350e-12),
                start: Time::from_base(0.0),
                max_step: None,
            },
            NewtonOptions::default(),
        )
        .unwrap();
    let phi_wave: Vec<aequitas::systems::si::quantities::ElectricPotential> = tr
        .samples
        .iter()
        .map(|s| {
            s.volts
                .iter()
                .find(|(n, _)| n.eq_ignore_ascii_case(&handles.phase_node))
                .unwrap()
                .1
        })
        .collect();
    let phi_target = 0.25_f64.asin();
    let phi_peak = phi_wave
        .iter()
        .map(|v| v.into_base())
        .fold(0.0_f64, f64::max);
    let phi_end = phi_wave.last().unwrap().into_base();
    assert!(
        phi_peak > phi_target * 1.05,
        "underdamped JJ must overshoot phi_target={phi_target}, peak={phi_peak}"
    );
    assert!(
        (phi_end - phi_target).abs() / phi_target < 0.05,
        "JJ phase must settle to asin(0.25)={phi_target}, got {phi_end}"
    );
}
