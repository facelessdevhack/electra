//! Quantity literals, dimension-checked binding, and `.param` arithmetic (#266).
use electra_ac::{Complex64, Frequency};
use electra_circuit::{AcDeck, Circuit, parse, parse_ac};

fn ac_single_free_voltage(ac: &AcDeck, freq_hz: f64) -> Complex64 {
    let mut y_diag = Complex64::default();
    let mut rhs = Complex64::default();
    ac.stamp(
        Frequency::from_base(freq_hz),
        |_r, _c, g| y_diag += g.into_base(),
        |_r, i| rhs += i.into_base(),
    )
    .unwrap();
    rhs / y_diag
}

fn dc_volts(circuit: &Circuit, node: &str) -> f64 {
    let op = circuit.operating_point(Default::default()).unwrap();
    op.volts
        .into_iter()
        .find(|(n, _)| *n == node)
        .unwrap()
        .1
        .into_base()
}

fn rel_close(a: f64, b: f64, tol: f64) {
    assert!(
        (a - b).abs() <= tol * (1.0 + b.abs()),
        "expected {a} ≈ {b} (tol {tol})"
    );
}

#[test]
fn capacitance_inductance_and_prefixed_unit_literals_bind_accurately() {
    // (1) 4.7pF binds to a capacitor as 4.7e-12 F and 10kOhm to a resistor as 1e4 Ohm.
    // Verified via exact -3 dB corner frequency f_c = 1 / (2 pi R C).
    for (r_lit, c_lit) in [
        ("10kOhm", "4.7pF"),
        ("10 kOhm", "4.7 pF"),
        ("10kohm", "4.7pf"),
        ("10 KOHM", "4.7pF"),
        ("10kOhms", "4.7 pF"),
    ] {
        let deck = format!("Vin in 0 AC 1V\nR1 in out {r_lit}\nC1 out 0 {c_lit}\n.end");
        let ac = parse_ac(&deck).unwrap();
        let fc = 1.0 / (std::f64::consts::TAU * 1e4 * 4.7e-12);
        let v_out = ac_single_free_voltage(&ac, fc);
        rel_close(v_out.norm(), std::f64::consts::FRAC_1_SQRT_2, 1e-12);
        rel_close(v_out.arg().to_degrees(), -45.0, 1e-10);
    }

    // Also verify in linear transient deck (`parse`) via RC step response at t = tau = 47 ns.
    let rc_tran = "\
Vin in 0 PULSE(0 1 0 0 0 1u 2u)
R1 in out 10kOhm
C1 out 0 4.7pF
.tran 1n 47n
.end";
    let circuit = parse(rc_tran).unwrap();
    let tr = circuit.transient().unwrap();
    let last = tr.samples.last().unwrap();
    let v_tau = last
        .volts
        .iter()
        .find(|(n, _)| n.as_ref() == "out")
        .unwrap()
        .1
        .into_base();
    let exact = 1.0 - (-1.0_f64).exp();
    assert!(
        (v_tau - exact).abs() < 2e-3,
        "RC step at t=tau: got {v_tau}, expected {exact}"
    );

    // Inductance literals (`10uH`, `10 uH`, `10uh`) verified via RL AC corner frequency.
    for l_lit in ["10uH", "10 uH", "10uh"] {
        let deck = format!("Vin in 0 AC 1V\nL1 in out {l_lit}\nR1 out 0 100Ohm\n.end");
        let ac = parse_ac(&deck).unwrap();
        let fc = 100.0 / (std::f64::consts::TAU * 10e-6);
        let v_out = ac_single_free_voltage(&ac, fc);
        rel_close(v_out.norm(), std::f64::consts::FRAC_1_SQRT_2, 1e-12);
    }
}

#[test]
fn mismatched_dimensions_are_refused_naming_both_dimensions() {
    // (2) A volt-dimensioned literal bound where a resistance is expected refuses,
    // naming both dimensions (`Ohm` and `V`), and likewise across other unit pairs.
    for (card, expected_dim, got_dim) in [
        ("R1 a 0 5V", "Ohm", "V"),
        ("R1 a 0 5 V", "Ohm", "V"),
        ("R1 a 0 500mV", "Ohm", "V"),
        ("R1 a 0 4.7pF", "Ohm", "F"),
        ("R1 a 0 10uH", "Ohm", "H"),
        ("R1 a 0 100kHz", "Ohm", "Hz"),
        ("R1 a 0 10mm", "Ohm", "m"),
        ("C1 a 0 10kOhm", "F", "Ohm"),
        ("C1 a 0 10uH", "F", "H"),
        ("L1 a 0 4.7pF", "H", "F"),
        ("L1 a 0 5V", "H", "V"),
        ("V1 a 0 10kOhm", "V", "Ohm"),
        ("V1 a 0 3mA", "V", "A"),
        ("I1 a 0 5V", "A", "V"),
    ] {
        let deck = format!("Vref ref 0 1\nRref ref 0 1k\n{card}\n.end");
        let err = parse(&deck).expect_err(&format!("expected refusal for: {card}"));
        assert!(
            err.message.contains(expected_dim) && err.message.contains(got_dim),
            "card '{card}' error '{}' must name both '{expected_dim}' and '{got_dim}'",
            err.message
        );
    }

    // AC deck also refuses mismatched dimensions naming both dimensions.
    let err = parse_ac("Vin in 0 AC 1V\nR1 in out 5V\nC1 out 0 4.7pF\n.end").unwrap_err();
    assert!(
        err.message.contains("Ohm") && err.message.contains('V'),
        "AC mismatch error: {}",
        err.message
    );
}

#[test]
fn param_arithmetic_expressions_evaluate_and_dimension_check_at_bind_time() {
    // (3) `{R1 + R2}`, `{2 * R1}`, parallel combination, powers, sqrt, derived dimensions,
    // spaced parameter literals, forward references, and subcircuit override propagation.
    let deck = "\
.param Rtot={R1 + R2}
.param R1=10 kOhm R2=5 kOhm
.param Rdbl={2 * R1}
.param Rpar={R1 * R2 / (R1 + R2)}
.param Rgeo={sqrt(R1 * R2)}
.param Rpow={R1^2 / R2}
.param C1=4.7 pF
.param fc={1 / (2 * pi * R1 * C1)}
.param period={1 / fc}
.param width=1 mil
Vin in 0 15V
Ra in n1 {R1 + R2}
Rb n1 0 {2 * R1}
Rc in n2 {Rtot}
Rd n2 0 {Rdbl}
Re in n3 {Rpar}
Rf n3 0 {Rpar}
Rg in n4 {Rpow}
Rh n4 0 {R1}
Ri in n5 {Rgeo}
Rj n5 0 {Rgeo}
.end";
    let circuit = parse(deck).unwrap();
    // Divider Ra=15k, Rb=20k -> V(n1) = 15 * 20 / 35 = 60/7 V.
    rel_close(dc_volts(&circuit, "n1"), 15.0 * 20.0 / 35.0, 1e-12);
    rel_close(dc_volts(&circuit, "n2"), 15.0 * 20.0 / 35.0, 1e-12);
    // Equal resistors -> half supply.
    rel_close(dc_volts(&circuit, "n3"), 7.5, 1e-12);
    // Rpow = 10k^2 / 5k = 20k, Rh = 10k -> V(n4) = 15 * 10 / 30 = 5 V.
    rel_close(dc_volts(&circuit, "n4"), 5.0, 1e-12);
    rel_close(dc_volts(&circuit, "n5"), 7.5, 1e-12);

    // Subcircuit formal override propagates through dependent `.param` arithmetic!
    let subckt = "\
.subckt div in out params: r1=1kOhm
.param r2={2 * r1}
Ra in out {r1}
Rb out 0 {r1 + r2}
.ends
Vin in 0 12V
X1 in out div r1=5kOhm
.end";
    let circuit = parse(subckt).unwrap();
    // r1 = 5k, r2 = 10k, Ra = 5k, Rb = 15k -> V(out) = 12 * 15 / 20 = 9 V.
    rel_close(dc_volts(&circuit, "out"), 9.0, 1e-12);

    // Bind-time dimensional errors in `.param` arithmetic name both dimensions.
    for (bad_deck, d1, d2) in [
        (
            ".param R1=10kOhm V1=5V\nVin in 0 1V\nRload in 0 {R1 + V1}\n.end",
            "Ohm",
            "V",
        ),
        (
            ".param V1=5V V2=3V\nVin in 0 1V\nRload in 0 {V1 + V2}\n.end",
            "Ohm",
            "V",
        ),
        (
            ".param R1=10kOhm\nVin in 0 1V\nC1 in 0 {2 * R1}\n.end",
            "F",
            "Ohm",
        ),
        (
            ".param R1=10kOhm C1=4.7pF\nVin in 0 1V\nRload in 0 {R1 * C1}\n.end",
            "Ohm",
            "s",
        ),
        (
            ".param W=1mil\nVin in 0 1V\nRload in 0 {W}\n.end",
            "Ohm",
            "m",
        ),
        (
            ".param F1=100kHz\nVin in 0 1V\nRload in 0 {F1}\n.end",
            "Ohm",
            "Hz",
        ),
    ] {
        let err = parse(bad_deck).expect_err(&format!("expected refusal for:\n{bad_deck}"));
        assert!(
            err.message.contains(d1) && err.message.contains(d2),
            "error '{}' must name both '{d1}' and '{d2}'",
            err.message
        );
    }

    // Cyclic `.param` expression is rejected cleanly.
    let cyc = ".param a={b + 1kOhm}\n.param b={a + 1kOhm}\nV1 n 0 1V\nR1 n 0 {a}\n.end";
    let err = parse(cyc).unwrap_err();
    assert!(err.message.contains("cyclic"), "got: {}", err.message);
}

#[test]
fn spice_scale_conventions_do_not_regress() {
    // (4) M stays milli (1e-3), meg stays mega (1e6), spaced and unspaced.
    let deck = "\
V1 a 0 10MV
V2 b 0 10megV
V3 c 0 10 MV
V4 d 0 10 megV
R1 a 0 1k
R2 b 0 1k
R3 c 0 1k
R4 d 0 1k
.end";
    let circuit = parse(deck).unwrap();
    rel_close(dc_volts(&circuit, "a"), 1e-2, 1e-12);
    rel_close(dc_volts(&circuit, "b"), 1e7, 1e-12);
    rel_close(dc_volts(&circuit, "c"), 1e-2, 1e-12);
    rel_close(dc_volts(&circuit, "d"), 1e7, 1e-12);

    // `1Mohm` = 1e-3 Ohm, `1MEGohm` = 1e6 Ohm, `1F` on R = 1e-15 Ohm, `1mil` on R = 25.4e-6 Ohm.
    for (lit, ohms) in [
        ("1Mohm", 1e-3),
        ("1MEGohm", 1e6),
        ("1 MOhm", 1e-3),
        ("1 megOhm", 1e6),
        ("1F", 1e-15),
        ("1mil", 25.4e-6),
    ] {
        let d = format!("I1 0 a 1A\nR1 a 0 {lit}\n.end");
        let c = parse(&d).unwrap();
        rel_close(dc_volts(&c, "a"), ohms, 1e-12);
    }
}
