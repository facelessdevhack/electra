//! Verification of Track 3 EKV 2.6 / Cryo-CMOS compact model, cyclostationary PNOISE / phase noise,
//! and adjoint AC/DC/HB component sizing & Tyche Pareto optimization.
use aequitas::systems::si::constants::BOLTZMANN_CONSTANT;
use aequitas::systems::si::quantities::{
    Angle, Capacitance, Dimensionless, ElectricCharge, ElectricPotential, Frequency, Power,
    ThermodynamicTemperature,
};
use electra_ac::Complex64;
use electra_circuit::nonlinear::{
    AcExcitation, HarmonicBalanceSpec, HbExcitation, IsfPhaseNoiseSpec, NewtonOptions, NoiseSpec,
    NonlinearCircuit, PeriodicNoiseOrbit, isf_phase_noise, leeson_phase_noise,
    solve_pnoise_conversion_matrix,
};
use electra_circuit::optimize::{
    DesignVariable, ParetoOptions, SizingOptions, adjoint_ac_sensitivities, optimize_sizing,
    optimize_sizing_fd, pareto_optimize,
};
use electra_circuit::parse;
use electra_circuit::semiconductor::{CryoCmosParams, EkvMosfet, EkvSpec};
use std::f64::consts::TAU;

#[test]
fn ekv_and_cryo_cmos_model_and_nonlinear_circuit_integration() {
    // 1. Compare 300 K classical EKV vs 4.2 K Cryo-CMOS (band-tail swing saturation & V_th shift).
    let spec_cryo = EkvSpec {
        oxide_capacitance: Capacitance::from_base(40e-15),
        overlap_capacitance: Capacitance::from_base(4e-15),
        cryo: CryoCmosParams::bulk_si_cryo(),
        ..Default::default()
    };
    let mos_300k = EkvMosfet::new(&spec_cryo, ThermodynamicTemperature::from_base(300.15)).unwrap();
    let mos_4k = EkvMosfet::new(&spec_cryo, ThermodynamicTemperature::from_base(4.2)).unwrap();

    // Cryogenic V_th increases (~+0.15 V) and mobility increases (higher beta at 4.2 K).
    assert!(mos_4k.threshold().into_base() > mos_300k.threshold().into_base() + 0.13);
    assert!(mos_4k.effective_gain().into_base() > mos_300k.effective_gain().into_base());

    // Band-tail subthreshold swing floor at 4.2 K is ~10-15 mV/dec (NOT unphysical 0.8 mV/dec),
    // yet strictly steeper than room temperature (~70-85 mV/dec).
    let ss_300k = mos_300k.subthreshold_swing_v_per_dec();
    let ss_4k = mos_4k.subthreshold_swing_v_per_dec();
    assert!((0.065..0.095).contains(&ss_300k), "ss_300k={ss_300k}");
    assert!((0.008..0.020).contains(&ss_4k), "ss_4k={ss_4k}");

    // 2. Full NonlinearCircuit integration: common-source Cryo-CMOS amplifier at 4.2 K
    //    exercising DC OP, AC gain, small-signal noise, and Harmonic Balance!
    let deck = "VDD vdd 0 1.2\nVG gate 0 0.85\nRD vdd drain 2k\n";
    let mut ckt = NonlinearCircuit::new(parse(deck).unwrap());
    ckt.ekv_mosfet("M1", ["drain", "gate", "0", "0"], &mos_4k)
        .unwrap();

    let dc = ckt.operating_point(NewtonOptions::default()).unwrap();
    let v_drain = dc.voltage("drain").unwrap().into_base();
    let id = dc.device("M1").unwrap()[0].into_base();
    assert!(
        id > 1e-5 && v_drain > 0.1 && v_drain < 1.19,
        "id={id} vd={v_drain}"
    );

    // Verify small-signal AC low-frequency gain == -gm * (RD || r_o)!
    let pt = mos_4k.at(
        ElectricPotential::from_base(0.85),
        ElectricPotential::from_base(v_drain),
        ElectricPotential::from_base(0.0),
    );
    let r_eff = (1.0 / 2000.0 + pt.output_conductance.into_base()).recip();
    let gain_ref = -pt.transconductance.into_base() * r_eff;

    let ss = ckt
        .small_signal(NewtonOptions::default())
        .unwrap()
        .with_source(
            "VG",
            AcExcitation::Voltage(ElectricPotential::from_base(Complex64::new(1.0, 0.0))),
        )
        .unwrap();
    let ac_low = ss.solve(Frequency::from_base(100.0)).unwrap();
    let gain_sim = ac_low.voltage("drain").unwrap().into_base().re;
    assert!((gain_sim - gain_ref).abs() / gain_ref.abs() < 1e-6);

    // Small-signal thermal noise sweep includes M1:ch_th.
    let noise = ss
        .noise_sweep(
            &NoiseSpec {
                output_positive: "drain".into(),
                output_negative: None,
                input_source: Some("VG".into()),
                temperature: ThermodynamicTemperature::from_base(4.2),
            },
            &[Frequency::from_base(1e6)],
        )
        .unwrap();
    assert!(noise.points[0].output_psd_v2_hz > 0.0);
    assert!(
        noise.points[0]
            .contributions
            .iter()
            .any(|(lbl, v)| lbl.eq_ignore_ascii_case("M1:ch_th") && *v > 0.0)
    );

    // Harmonic balance on EKV amplifier produces clean 2nd harmonic distortion!
    let hb = ckt
        .harmonic_balance(
            &HarmonicBalanceSpec {
                fundamental: Frequency::from_base(10e6),
                harmonics: 4,
                source: "VG".into(),
                excitation: HbExcitation::Voltage {
                    dc: ElectricPotential::from_base(0.85),
                    amplitude: ElectricPotential::from_base(0.05),
                    phase: Angle::from_base(0.0),
                },
                max_iterations: 200,
                tolerance: Dimensionless::from_base(1e-7),
            },
            NewtonOptions::default(),
        )
        .unwrap();
    assert!(hb.harmonic("drain", 1).unwrap().into_base().norm() > 1e-2);
    assert!(hb.harmonic("drain", 2).unwrap().into_base().norm() > 1e-4);
}

#[test]
fn pnoise_conversion_matrix_and_isf_leeson_phase_noise() {
    let kb = *BOLTZMANN_CONSTANT.as_base();
    let t = 300.0;
    let r = 1000.0;
    let g0 = 1.0 / r;
    let c0 = 10e-12;
    let n_pts = 64;

    // 1. Stationary limit (constant G, C, S_i = 4 k_B T G): matches 4 k_B T R / (1 + (w R C)^2) exactly!
    let orbit_stat = PeriodicNoiseOrbit {
        fundamental: Frequency::from_base(100e6),
        conductance_s: vec![g0; n_pts],
        capacitance_f: vec![c0; n_pts],
        current_noise_psd_a2_hz: vec![4.0 * kb * t * g0; n_pts],
    };
    let f_off = Frequency::from_base(10e6);
    let res_stat = solve_pnoise_conversion_matrix(&orbit_stat, 4, &[f_off]).unwrap();
    let expected = 4.0 * kb * t * r / (1.0 + (TAU * 10e6 * r * c0).powi(2));
    assert!((res_stat[0].folded_voltage_psd.into_base() - expected).abs() / expected < 1e-12);
    assert!((res_stat[0].folding_factor.into_base() - 1.0).abs() < 1e-12);

    // 2. Cyclostationary switched/pumped conductance G(t) = G_0 (1 + m cos(w_0 t)) with
    //    S_i(t) = 4 k_B T G(t) (m = 0.8):
    //    - In the quasi-static limit f_0 << f_c = 1/(2 pi R C) ~ 15.9 MHz (here f_0 = 500 kHz),
    //      exact time-averaged resistance is R_0 / sqrt(1 - m^2) = R_0 / 0.6 = 1.6667 R_0!
    //    - Above f_c (f_0 = 100 MHz), C_0 shorts out sidebands so folding stays slightly > 1 (~1.008).
    let g_t: Vec<f64> = (0..n_pts)
        .map(|k| g0 * (1.0 + 0.8 * (TAU * k as f64 / n_pts as f64).cos()))
        .collect();
    let s_t: Vec<f64> = g_t.iter().map(|&g| 4.0 * kb * t * g).collect();
    let orbit_qs = PeriodicNoiseOrbit {
        fundamental: Frequency::from_base(500e3),
        conductance_s: g_t.clone(),
        capacitance_f: vec![c0; n_pts],
        current_noise_psd_a2_hz: s_t.clone(),
    };
    let res_qs =
        solve_pnoise_conversion_matrix(&orbit_qs, 12, &[Frequency::from_base(10e3)]).unwrap();
    let fold_exact_qs = (1.0 - 0.8_f64 * 0.8).sqrt().recip(); // 5/3 = 1.6667
    assert!(
        (res_qs[0].folding_factor.into_base() - fold_exact_qs).abs() / fold_exact_qs < 0.03,
        "quasi-static folding={} exact={fold_exact_qs}",
        res_qs[0].folding_factor.into_base()
    );
    let orbit_hf = PeriodicNoiseOrbit {
        fundamental: Frequency::from_base(100e6),
        conductance_s: g_t,
        capacitance_f: vec![c0; n_pts],
        current_noise_psd_a2_hz: s_t,
    };
    let res_hf =
        solve_pnoise_conversion_matrix(&orbit_hf, 6, &[Frequency::from_base(1e5)]).unwrap();
    assert!(
        res_hf[0].folding_factor.into_base() > 1.001
            && res_hf[0].folding_factor.into_base() < res_qs[0].folding_factor.into_base()
    );

    // 3. Hajimiri-Lee ISF phase noise: 1/f^3 corner is f_{1/f} * (Gamma_dc / Gamma_rms)^2 = 9 kHz.
    //    Verify -30 dB/dec (1/f^3) deep below 9 kHz (10 Hz -> 100 Hz) & -20 dB/dec (1/f^2) above (1 MHz -> 10 MHz)!
    let isf = isf_phase_noise(
        &IsfPhaseNoiseSpec {
            carrier_frequency: Frequency::from_base(5e9),
            max_charge_swing: ElectricCharge::from_base(2e-12),
            isf_rms: Dimensionless::from_base(std::f64::consts::FRAC_1_SQRT_2),
            isf_dc: Dimensionless::from_base(0.15),
            white_current_noise_a2_hz: 1e-22,
            flicker_corner: Frequency::from_base(200e3),
            floor_rad2_hz: 0.0,
        },
        &[
            Frequency::from_base(10.0),
            Frequency::from_base(100.0),
            Frequency::from_base(1e6),
            Frequency::from_base(1e7),
        ],
    )
    .unwrap();
    // 10 Hz -> 100 Hz (deep in 1/f^3 region): slope close to -30 dB/dec.
    let slope_low = isf.points[1].ssb_dbc_hz - isf.points[0].ssb_dbc_hz;
    assert!(
        (-30.1..-29.5).contains(&slope_low),
        "1/f^3 slope={slope_low} dB/dec"
    );
    // 1 MHz -> 10 MHz (deep in 1/f^2 region): slope close to -20 dB/dec.
    let slope_high = isf.points[3].ssb_dbc_hz - isf.points[2].ssb_dbc_hz;
    assert!(
        (-20.5..-19.5).contains(&slope_high),
        "1/f^2 slope={slope_high} dB/dec"
    );
    assert!(
        isf.rms_timing_jitter.into_base() > 0.0 && isf.rms_timing_jitter.into_base().is_finite()
    );

    // 4. Leeson equation check.
    let leeson = leeson_phase_noise(
        Frequency::from_base(1e9),
        100.0,
        4.0,
        ThermodynamicTemperature::from_base(300.0),
        Power::from_base(1e-3),
        Frequency::from_base(10e3),
        &[Frequency::from_base(100e3), Frequency::from_base(1e6)],
    )
    .unwrap();
    assert!(leeson.points[1].ssb_dbc_hz < leeson.points[0].ssb_dbc_hz);
    assert!(leeson.rms_timing_jitter.into_base() > 0.0);
}

#[test]
fn adjoint_ac_sensitivities_gradient_sizing_and_tyche_pareto_optimization() {
    // 1. Verify exact adjoint AC sensitivities for R, L, and C against central finite differences!
    let build_rlc = |r: f64, l: f64, c: f64| {
        let deck =
            format!("Vin in 0 0\nR1 in n1 {r:.12e}\nL1 n1 out {l:.12e}\nC1 out 0 {c:.12e}\n");
        NonlinearCircuit::new(parse(&deck).unwrap())
    };
    let (r0, l0, c0) = (100.0, 10e-6, 10e-9);
    let f_test = Frequency::from_base(400e3);
    let exc = AcExcitation::Voltage(ElectricPotential::from_base(Complex64::new(1.0, 0.0)));

    let ckt0 = build_rlc(r0, l0, c0);
    let ss0 = ckt0.small_signal(NewtonOptions::default()).unwrap();
    let sens = adjoint_ac_sensitivities(&ss0, "Vin", exc, f_test, "out", None).unwrap();

    let eval_v = |r: f64, l: f64, c: f64| -> Complex64 {
        let ck = build_rlc(r, l, c);
        ck.small_signal(NewtonOptions::default())
            .unwrap()
            .with_source("Vin", exc)
            .unwrap()
            .solve(f_test)
            .unwrap()
            .voltage("out")
            .unwrap()
            .into_base()
    };

    for (name, h, dv_fd) in [
        (
            "R1",
            1e-4 * r0,
            (eval_v(r0 + 1e-4 * r0, l0, c0) - eval_v(r0 - 1e-4 * r0, l0, c0)) / (2e-4 * r0),
        ),
        (
            "L1",
            1e-4 * l0,
            (eval_v(r0, l0 + 1e-4 * l0, c0) - eval_v(r0, l0 - 1e-4 * l0, c0)) / (2e-4 * l0),
        ),
        (
            "C1",
            1e-4 * c0,
            (eval_v(r0, l0, c0 + 1e-4 * c0) - eval_v(r0, l0, c0 - 1e-4 * c0)) / (2e-4 * c0),
        ),
    ] {
        let _ = h;
        let entry = sens
            .iter()
            .find(|s| s.part_name.eq_ignore_ascii_case(name))
            .unwrap();
        let rel = (entry.dv_dvalue - dv_fd).norm() / dv_fd.norm();
        assert!(
            rel < 1e-6,
            "adjoint sensitivity mismatch for {name}: adj={:?} fd={dv_fd:?} rel={rel}",
            entry.dv_dvalue
        );
    }

    // 2. Gradient-based component sizing using exact adjoint AC gradients:
    //    Size R1 and C1 of an RC low-pass filter to hit |H(10 kHz)| = 1/sqrt(2) (-3 dB)!
    let f_cut = Frequency::from_base(10e3);
    let target_mag = std::f64::consts::FRAC_1_SQRT_2;
    let vars = [
        DesignVariable {
            name: "R1".into(),
            lower: 500.0,
            upper: 5000.0,
        },
        DesignVariable {
            name: "C1".into(),
            lower: 1e-9,
            upper: 50e-9,
        },
    ];
    let sized = optimize_sizing(&vars, &[2000.0, 20e-9], SizingOptions::default(), |x| {
        let deck = format!(
            "Vin in 0 0\nR1 in out {:.12e}\nC1 out 0 {:.12e}\n",
            x[0], x[1]
        );
        let ck = NonlinearCircuit::new(parse(&deck).unwrap());
        let ss = ck.small_signal(NewtonOptions::default())?;
        let sens = adjoint_ac_sensitivities(&ss, "Vin", exc, f_cut, "out", None)?;
        let v_out = ss
            .with_source("Vin", exc)?
            .solve(f_cut)?
            .voltage("out")
            .unwrap()
            .into_base()
            .norm();
        let err = v_out - target_mag;
        let obj = 0.5 * err * err;
        let d_r = sens
            .iter()
            .find(|s| s.part_name == "R1")
            .unwrap()
            .dmag_dvalue;
        let d_c = sens
            .iter()
            .find(|s| s.part_name == "C1")
            .unwrap()
            .dmag_dvalue;
        Ok((obj, vec![err * d_r, err * d_c]))
    })
    .unwrap();
    assert!(
        sized.best_objective < 1e-10,
        "sizing obj={}",
        sized.best_objective
    );
    let fc_achieved = 1.0 / (TAU * sized.best_params[0] * sized.best_params[1]);
    assert!((fc_achieved - 10e3).abs() / 10e3 < 1e-4, "fc={fc_achieved}");

    // 3. Finite-difference sizing wrapper on a quick DC divider target.
    let dc_sized = optimize_sizing_fd(
        &[DesignVariable {
            name: "R2".into(),
            lower: 100.0,
            upper: 10_000.0,
        }],
        &[500.0],
        SizingOptions::default(),
        |x| {
            let v = 10.0 * x[0] / (1000.0 + x[0]);
            Ok((v - 7.5).powi(2))
        },
    )
    .unwrap();
    assert!((dc_sized.best_params[0] - 3000.0).abs() < 1e-2);

    // 4. Deterministic Tyche-backed multi-objective Pareto optimization:
    //    Trade off resistor power dissipation P = V^2 / R vs thermal voltage noise S_V = 4 k_B T R!
    let pareto_vars = [DesignVariable {
        name: "R_load".into(),
        lower: 100.0,
        upper: 10_000.0,
    }];
    let front_a = pareto_optimize(&pareto_vars, ParetoOptions::default(), |x| {
        let r = x[0];
        let power = 1.0 / r; // proportional to V^2 / R (minimize)
        let noise = r; // proportional to 4 k_B T R (minimize)
        Ok(vec![power, noise])
    })
    .unwrap();
    let front_b = pareto_optimize(&pareto_vars, ParetoOptions::default(), |x| {
        let r = x[0];
        Ok(vec![1.0 / r, r])
    })
    .unwrap();
    assert!(
        front_a.front.len() >= 10,
        "expected well-populated Pareto front"
    );
    // Deterministic replay via tyche-core Seed + LatinHypercube + SplitMix64!
    assert_eq!(front_a.front.len(), front_b.front.len());
    for (a, b) in front_a.front.iter().zip(&front_b.front) {
        assert_eq!(a.params, b.params);
    }
    // Verify strict non-dominance along sorted front: as objective 0 rises, objective 1 strictly falls!
    for w in front_a.front.windows(2) {
        assert!(w[0].objectives[0] <= w[1].objectives[0]);
        assert!(w[0].objectives[1] >= w[1].objectives[1]);
    }
}

#[test]
fn adjoint_dc_sensitivities_match_finite_differences_on_nonlinear_ekv_amplifier() {
    use electra_circuit::optimize::{OptimizeError, adjoint_dc_sensitivities};
    let spec = EkvSpec::default();
    let mos = EkvMosfet::new(&spec, ThermodynamicTemperature::from_base(300.15)).unwrap();

    let eval_vd = |rd: f64, rs: f64| -> f64 {
        let deck = format!("VDD vdd 0 1.8\nVG g 0 1.0\nRD vdd d {rd:.12e}\nRS s 0 {rs:.12e}\n");
        let mut ckt = NonlinearCircuit::new(parse(&deck).unwrap());
        ckt.ekv_mosfet("M1", ["d", "g", "s", "0"], &mos).unwrap();
        ckt.operating_point(NewtonOptions::default())
            .unwrap()
            .voltage("d")
            .unwrap()
            .into_base()
    };

    let (rd0, rs0) = (2000.0, 500.0);
    let deck0 = format!("VDD vdd 0 1.8\nVG g 0 1.0\nRD vdd d {rd0:.12e}\nRS s 0 {rs0:.12e}\n");
    let mut ckt0 = NonlinearCircuit::new(parse(&deck0).unwrap());
    ckt0.ekv_mosfet("M1", ["d", "g", "s", "0"], &mos).unwrap();
    let ss0 = ckt0.small_signal(NewtonOptions::default()).unwrap();
    let dc_sens = adjoint_dc_sensitivities(&ss0, "d", None).unwrap();

    let dvd_drd_fd = (eval_vd(rd0 + 0.1, rs0) - eval_vd(rd0 - 0.1, rs0)) / 0.2;
    let dvd_drs_fd = (eval_vd(rd0, rs0 + 0.1) - eval_vd(rd0, rs0 - 0.1)) / 0.2;
    let adj_rd = dc_sens
        .iter()
        .find(|s| s.part_name.eq_ignore_ascii_case("RD"))
        .unwrap()
        .dmag_dvalue;
    let adj_rs = dc_sens
        .iter()
        .find(|s| s.part_name.eq_ignore_ascii_case("RS"))
        .unwrap()
        .dmag_dvalue;
    assert!(
        (adj_rd - dvd_drd_fd).abs() / dvd_drd_fd.abs() < 1e-6,
        "nonlinear DC adjoint RD mismatch: adj={adj_rd} fd={dvd_drd_fd}"
    );
    assert!(
        (adj_rs - dvd_drs_fd).abs() / dvd_drs_fd.abs() < 1e-6,
        "nonlinear DC adjoint RS mismatch: adj={adj_rs} fd={dvd_drs_fd}"
    );

    // Pareto optimizer terminates cleanly without hanging when some offspring are infeasible.
    let vars = [DesignVariable {
        name: "x".into(),
        lower: 0.0,
        upper: 10.0,
    }];
    let pf = pareto_optimize(
        &vars,
        ParetoOptions {
            population: 8,
            generations: 3,
            ..Default::default()
        },
        |x| {
            if x[0] > 6.0 {
                Err(OptimizeError::Circuit("infeasible region".into()))
            } else {
                Ok(vec![x[0], (6.0 - x[0]).powi(2)])
            }
        },
    )
    .unwrap();
    assert!(!pf.front.is_empty());
}
