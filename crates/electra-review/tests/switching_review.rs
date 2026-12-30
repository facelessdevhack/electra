//! The switching review on a step driver whose nominal run is good.
use electra_circuit::transient::circuit::qualify::{
    Campaign, Device, Drift, Fault, GateDriver, Protection, Rating, Timeline, TransistorSpec,
    Window, Wiring,
};
use electra_circuit::transient::circuit::{
    CapacitanceCurve, GROUND, Inductor, Node, Resistor, Switch, SwitchedNetlist,
};
use electra_circuit::transient::{Capacitance, Inductance, Instant, Time};
use electra_circuit::{ElectricCurrent, ElectricPotential, ElectricalImpedance};
use electra_review::{
    Basis, Input, Level, OperatingPoint, Report, SwitchingSubject, Verdict, review_inputs,
    review_supply_range, review_switching,
};

fn volt(v: f64) -> ElectricPotential {
    ElectricPotential::from_base(v)
}
fn ns(t: f64) -> Time {
    Time::from_base(t * 1e-9)
}
fn since(t: f64) -> Instant {
    Instant::new(ns(t)).unwrap()
}

/// An error of the driver, with exact parts.
fn drift(edge: f64) -> Drift {
    Drift {
        edge: ns(edge),
        ring: 0.,
    }
}

/// Bus of 48 V, a half bridge with gaps of 1 ns, a coil to a load, and a switch in the way of
/// the coil that opens with it.
struct Example {
    net: SwitchedNetlist,
    names: Vec<(&'static str, Switch)>,
    coil: Inductor,
    gates: Timeline,
    devices: Vec<Device>,
    out: Node,
    load: Resistor,
}

fn example(gap: f64, clamp: bool) -> Example {
    let mut net = SwitchedNetlist::new();
    let [bus, swing, gate, out] = std::array::from_fn::<Node, 4, _>(|_| net.node());
    net.voltage(bus, GROUND, volt(48.)).unwrap();
    let spec = TransistorSpec {
        on: ElectricalImpedance::from_base(0.05),
        saturation: ElectricCurrent::from_base(30.),
        reverse: volt(1.8),
        capacitance: CapacitanceCurve::steps(Capacitance::from_base(100e-12), &[]).unwrap(),
    };
    let high = net.transistor(bus, swing, &spec).unwrap();
    let low = net.transistor(swing, GROUND, &spec).unwrap();
    // Its body diode blocks the way of the coil current.
    let series = net.transistor(swing, gate, &spec).unwrap();
    let coil = net
        .inductor(gate, out, Inductance::from_base(2e-6))
        .unwrap();
    net.capacitor(out, GROUND, Capacitance::from_base(2e-6))
        .unwrap();
    let load = net
        .resistor(out, GROUND, ElectricalImpedance::from_base(6.))
        .unwrap();
    if clamp {
        let on = ElectricalImpedance::from_base(0.5);
        net.diode(GROUND, gate, volt(0.5), on).unwrap();
        net.diode(gate, bus, volt(0.5), on).unwrap();
    }
    let window = |switch, on: f64, off: f64| Window {
        switch,
        on: ns(on),
        off: ns(off),
    };
    let gates = [
        window(high.channel, 0., 250.),
        window(low.channel, 250. + gap, 1000. - gap),
        window(series.channel, 0., 1000.),
    ];
    let gates = Timeline::periodic(&gates, ns(1000.), 2).unwrap();
    let rating = Rating {
        voltage: volt(100.),
        current: ElectricCurrent::from_base(18.),
        spike: ns(1.5),
    };
    let devices = [("Q1", high), ("Q2", low), ("Q3", series)].map(|(name, part)| {
        let parts = [part.channel.into(), part.reverse.into()];
        net.device(name, &parts, rating).unwrap()
    });
    Example {
        net,
        names: vec![
            ("Q1", high.channel),
            ("Q2", low.channel),
            ("Q3", series.channel),
        ],
        coil,
        gates,
        devices: devices.to_vec(),
        out,
        load,
    }
}

fn rules(report: &Report) -> Vec<(&str, Level, Verdict)> {
    let all = report.findings.iter();
    all.map(|f| (f.rule, f.level, f.verdict)).collect()
}

#[test]
fn what_nobody_checked_is_an_open_finding() {
    let e = example(5., true);
    let name = |s: Switch| e.names.iter().find(|n| n.1 == s).unwrap().0.to_owned();
    let subject = SwitchingSubject {
        net: &e.net,
        gates: &e.gates,
        name: &name,
        wiring: Wiring::default(),
        driver: None,
        interlock: &[],
        coils: &[],
        devices: &e.devices[..2],
        closings: None,
        faults: None,
    };
    let report = review_switching(&subject);
    let found = rules(&report);
    for rule in [
        "edge-margin",
        "no-rating",
        "closing-voltage",
        "no-fault-run",
    ] {
        assert!(
            found.contains(&(rule, Level::Warning, Verdict::Open)),
            "{found:?}"
        );
    }
    let missing = report.findings.iter().find(|f| f.rule == "no-rating");
    let missing = missing.unwrap();
    assert_eq!(missing.parts, ["Q3"]);
    // The reverse conduction of Q3 and the two clamps.
    assert_eq!(missing.evidence[0].value.unwrap().to_string(), "3");
    assert!(report.to_text().contains("The gate driver is not known"));
    assert!(report.to_sarif("driver").contains("no-fault-run"));
}

#[test]
fn a_driver_error_a_missing_path_and_a_fault_are_errors() {
    let e = example(1., false);
    let name = |s: Switch| e.names.iter().find(|n| n.1 == s).unwrap().0.to_owned();
    let pair = [e.names[0].1, e.names[1].1];
    let campaign = Campaign {
        net: &e.net,
        gates: &e.gates,
        devices: &e.devices,
        protection: Protection::default(),
        step: ns(1.),
        length: ns(1200.),
    };
    let circuit = e.net.clone().prepare::<4>().unwrap();
    let steps = e.gates.steps();
    let steps: Vec<_> = steps.iter().map(|(s, t)| (circuit.gates(s), *t)).collect();
    let orbit = circuit.periodic(&steps, circuit.rest()).unwrap();
    let start = orbit.intervals()[0].start;
    let mut faults = vec![Fault::None];
    faults.extend(campaign.single_faults([ns(0.), ns(1000.)], &[ns(-3.4), ns(3.4)]));
    faults.extend(campaign.stops([since(0.), since(1000.)], 10));
    let switches = campaign.run(start, faults.clone()).unwrap();
    let from = since(100.);
    faults.push(Fault::Bridged {
        nodes: [e.out, GROUND],
        through: ElectricalImpedance::from_base(0.05),
        from,
    });
    faults.push(Fault::Broken {
        resistor: e.load,
        from,
    });
    faults.push(Fault::Dropped {
        switches: pair.to_vec(),
        from,
    });
    let result = campaign.run(start, faults).unwrap();
    let subject = SwitchingSubject {
        net: &e.net,
        gates: &e.gates,
        name: &name,
        wiring: Wiring::default(),
        driver: Some(GateDriver {
            mismatch: ns(3.4),
            pulse: ns(4.),
        }),
        interlock: &[],
        coils: &[(e.coil, "L1", ElectricCurrent::from_base(2.5))],
        devices: &e.devices,
        closings: None,
        faults: Some(&result),
    };
    let report = review_switching(&subject);
    let of = |rule: &str| {
        let own = report.findings.iter().filter(|f| f.rule == rule);
        own.collect::<Vec<_>>()
    };
    let margin = of("edge-margin");
    assert_eq!(margin.len(), 1);
    assert_eq!(margin[0].level, Level::Error);
    assert_eq!(margin[0].parts, ["Q1", "Q2"]);
    assert_eq!(margin[0].evidence[0].value.unwrap().to_string(), "1 ns");
    assert_eq!(of("switch-short").len(), 1);
    // 2.5 A in 2 uH against the 100 pF of Q3 would make 354 V.
    let path = of("coil-without-path");
    assert_eq!(path.len(), 1);
    assert_eq!(path[0].evidence[1].value.unwrap().to_string(), "353.6 V");
    assert!(path[0].message.contains("when every switch opens"));
    // The voltage of the runs says the same.
    let stress = of("fault-stress");
    assert!(stress.iter().all(|f| f.level == Level::Error));
    let q3 = stress.iter().find(|f| f.parts == ["Q3"]).unwrap();
    assert!(q3.evidence[0].value.unwrap().value() > 100., "{q3:?}");
    assert!(of("no-fault-run").is_empty(), "{:?}", rules(&report));
    // Faults of the switches alone leave the load and the supply of the driver open.
    let partial = review_switching(&SwitchingSubject {
        faults: Some(&switches),
        ..subject
    });
    let open = partial.findings.iter().filter(|f| f.rule == "no-fault-run");
    let open: Vec<_> = open.map(|f| f.message.as_str()).collect();
    assert_eq!(open.len(), 3, "{open:?}");
    assert!(open[0].contains("nodes shorted"));
    assert!(open[1].contains("connection open"));
    assert!(open[2].contains("lost its supply"));
    // The ends of a range of supplies need runs of their own.
    let volts = |v: f64| ElectricPotential::from_base(v);
    let point = OperatingPoint {
        supply: volts(48.),
        devices: &e.devices,
        faults: Some(&result),
    };
    let one = review_supply_range([volts(48.), volts(48.)], &[point]);
    assert!(one.findings.iter().any(|f| f.parts == ["Q3"]));
    assert!(one.findings.iter().all(|f| f.verdict == Verdict::Found));
    // A run without a fault does not count for an end, and points inside the range do count.
    let nominal = campaign.run(start, [Fault::None]).unwrap();
    let calm = |supply| OperatingPoint {
        supply: volts(supply),
        devices: &e.devices,
        faults: Some(&nominal),
    };
    let wide = review_supply_range([volts(40.), volts(60.)], &[calm(40.), point, calm(60.)]);
    let count = |v: Verdict| wide.findings.iter().filter(|f| f.verdict == v).count();
    assert_eq!(count(Verdict::Open), 2);
    assert!(wide.findings.iter().any(|f| f.parts == ["Q3"]));
    let outside = review_supply_range([volts(60.), volts(80.)], &[point]);
    assert!(outside.findings.iter().all(|f| f.verdict == Verdict::Open));
    let higher = OperatingPoint {
        supply: volts(60.),
        faults: None,
        ..point
    };
    let range = review_supply_range([volts(48.), volts(60.)], &[point, higher]);
    let open = range.findings.iter().filter(|f| f.verdict == Verdict::Open);
    let open: Vec<_> = open.collect();
    assert_eq!(open.len(), 1);
    assert_eq!(open[0].evidence[0].value.unwrap().to_string(), "60 V");
    // With logic that keeps the pair apart the margin is only a warning, and the pair is no
    // finding any more. A clamp gives the coil its path.
    let clamped = example(1., true);
    let locks = [pair.to_vec()];
    let better = review_switching(&SwitchingSubject {
        net: &clamped.net,
        interlock: &locks,
        ..subject
    });
    let found = rules(&better);
    assert!(found.contains(&("edge-margin", Level::Warning, Verdict::Found)));
    let gone = ["switch-short", "coil-without-path"];
    assert!(found.iter().all(|f| !gone.contains(&f.0)), "{found:?}");
}

#[test]
fn a_lead_between_the_coil_and_the_switch_hides_nothing() {
    let mut net = SwitchedNetlist::new();
    let [bus, end, drain] = std::array::from_fn::<Node, 3, _>(|_| net.node());
    net.voltage(bus, GROUND, volt(24.)).unwrap();
    let coil = net
        .inductor(bus, end, Inductance::from_base(10e-6))
        .unwrap();
    net.inductor(end, drain, Inductance::from_base(5e-9))
        .unwrap();
    net.capacitor(drain, GROUND, Capacitance::from_base(100e-12))
        .unwrap();
    let on = ElectricalImpedance::from_base(0.1);
    let switch = net.switch(drain, GROUND, on).unwrap();
    let rating = Rating {
        voltage: volt(100.),
        current: ElectricCurrent::from_base(5.),
        spike: Time::default(),
    };
    let device = [net.device("Q1", &[switch.into()], rating).unwrap()];
    let window = Window {
        switch,
        on: ns(0.),
        off: ns(500.),
    };
    let gates = Timeline::periodic(&[window], ns(1000.), 1).unwrap();
    let review = |devices: &[Device]| {
        let subject = SwitchingSubject {
            net: &net,
            gates: &gates,
            name: &|_| "Q1".to_owned(),
            wiring: Wiring::default(),
            driver: None,
            interlock: &[],
            coils: &[(coil, "L1", ElectricCurrent::from_base(2.))],
            devices,
            closings: None,
            faults: None,
        };
        let report = review_switching(&subject);
        let own = |f: &&electra_review::Finding| f.rule == "coil-without-path";
        report.findings.iter().find(own).cloned().unwrap()
    };
    // 2 A in 10 uH against 100 pF: 632 V.
    let found = review(&device);
    assert_eq!((found.level, found.verdict), (Level::Error, Verdict::Found));
    assert_eq!(found.evidence[1].value.unwrap().to_string(), "632.5 V");
    // Without a rating at the end the question stays open.
    let open = review(&[]);
    assert_eq!(open.verdict, Verdict::Open);
}

#[test]
fn a_coil_into_an_output_capacitor_is_no_finding() {
    let mut net = SwitchedNetlist::new();
    let [bus, swing, out] = std::array::from_fn::<Node, 3, _>(|_| net.node());
    net.voltage(bus, GROUND, volt(48.)).unwrap();
    let spec = TransistorSpec {
        on: ElectricalImpedance::from_base(0.05),
        saturation: ElectricCurrent::from_base(30.),
        reverse: volt(1.8),
        capacitance: CapacitanceCurve::steps(Capacitance::from_base(100e-12), &[]).unwrap(),
    };
    let rating = Rating {
        voltage: volt(100.),
        current: ElectricCurrent::from_base(18.),
        spike: ns(1.),
    };
    let high = net.transistor(bus, swing, &spec).unwrap();
    let low = net.transistor(swing, GROUND, &spec).unwrap();
    let coil = net
        .inductor(swing, out, Inductance::from_base(2e-6))
        .unwrap();
    net.capacitor(out, GROUND, Capacitance::from_base(2e-6))
        .unwrap();
    // A load that is too light to count as a wire.
    net.resistor(out, GROUND, ElectricalImpedance::from_base(50.))
        .unwrap();
    let devices = [("Q1", high), ("Q2", low)].map(|(name, part)| {
        let parts = [part.channel.into(), part.reverse.into()];
        net.device(name, &parts, rating).unwrap()
    });
    let window = Window {
        switch: high.channel,
        on: ns(0.),
        off: ns(500.),
    };
    let gates = Timeline::periodic(&[window], ns(1000.), 1).unwrap();
    let subject = SwitchingSubject {
        net: &net,
        gates: &gates,
        name: &|_| "Q".to_owned(),
        wiring: Wiring::default(),
        driver: None,
        interlock: &[],
        coils: &[(coil, "L1", ElectricCurrent::from_base(2.))],
        devices: &devices,
        closings: None,
        faults: None,
    };
    let report = review_switching(&subject);
    let found = rules(&report);
    assert!(
        found.iter().all(|f| f.0 != "coil-without-path"),
        "{found:?}"
    );
}

#[test]
fn a_result_that_is_no_number_is_no_result() {
    let input = Input {
        what: "value".into(),
        value: Capacitance::from_base(2.).into(),
        basis: Basis::Assumed("usual"),
        range: Some([1., 3.]),
    };
    let inputs = [input];
    let cases: [fn(f64) -> Vec<f64>; 4] = [
        |x| vec![if x < 2. { f64::NAN } else { x }],
        |x| vec![if x == 2. { f64::NAN } else { x }],
        |x| vec![if x == 2. { f64::INFINITY } else { x }],
        |x| if x < 2. { vec![1.] } else { vec![1., 1.] },
    ];
    for solve in cases {
        let report = review_inputs(&inputs, &["y"], 0.1, |x| Some(solve(x[0])));
        assert_eq!(report.findings.len(), 1);
        assert!(report.findings[0].message.contains("has no solution"));
    }
}

#[test]
fn a_pulse_shorter_than_the_driver_passes_is_an_error() {
    let e = example(5., true);
    let name = |s: Switch| e.names.iter().find(|n| n.1 == s).unwrap().0.to_owned();
    let subject = SwitchingSubject {
        net: &e.net,
        gates: &e.gates,
        name: &name,
        wiring: Wiring::default(),
        driver: Some(GateDriver {
            mismatch: ns(2.),
            pulse: ns(250.),
        }),
        interlock: &[],
        coils: &[],
        devices: &e.devices,
        closings: None,
        faults: None,
    };
    let report = review_switching(&subject);
    let short: Vec<_> = report
        .findings
        .iter()
        .filter(|f| f.rule == "short-pulse")
        .collect();
    // The pulse of 250 ns, and not the pause of 260 ns of the low side.
    assert_eq!(short.len(), 1, "{short:?}");
    assert_eq!(short[0].parts, ["Q1"]);
}

#[test]
fn assumed_inputs_are_varied_and_the_others_are_not() {
    let farad = Capacitance::from_base;
    let input = |what: &str, c: f64, basis: Basis, range| Input {
        what: what.into(),
        value: farad(c).into(),
        basis,
        range,
    };
    let assumed = || Basis::Assumed("usual");
    let inputs = [
        input("known", 1e-9, Basis::Conditions, None),
        input("weak", 1e-12, assumed(), Some([0.5e-12, 2e-12])),
        input("strong", 100e-12, assumed(), Some([50e-12, 400e-12])),
        input("bare", 1e-12, assumed(), None),
        input("outside", 1e-12, assumed(), Some([2e-12, 3e-12])),
        input("critical", 1e-12, assumed(), Some([0.5e-12, 9e-12])),
    ];
    let mut calls = Vec::new();
    let report = review_inputs(&inputs, &["sum", "constant"], 0.05, |x| {
        calls.push(x.to_vec());
        (x[5] < 5e-12).then(|| vec![x[..3].iter().sum(), 1.])
    });
    // Nominal, then two ends of the three inputs with a range.
    assert_eq!(calls.len(), 1 + 3 * 2);
    assert!(calls.iter().all(|x| x[0] == 1e-9));
    let text: Vec<_> = report
        .findings
        .iter()
        .map(|f| (f.verdict, f.message.as_str()))
        .collect();
    assert_eq!(
        text,
        [
            (
                Verdict::Review,
                "The sum hangs on the strong, which is assumed."
            ),
            (
                Verdict::Open,
                "Nobody has stated how far the bare can be from its value."
            ),
            (
                Verdict::Open,
                "Nobody has stated how far the outside can be from its value."
            ),
            (
                Verdict::Review,
                "The simulation has no solution over the range of the critical."
            ),
        ]
    );
    let change = report.findings[0].evidence[2].value.unwrap().value();
    assert!((change - 300. / 1101.).abs() < 1e-12);
}

#[test]
fn a_closing_on_a_ring_is_reported_and_one_at_rest_is_not() {
    // The diode of a step-down converter has stopped, and the node rings about 12 V.
    let mut net = SwitchedNetlist::new();
    let [bus, node, out] = std::array::from_fn::<Node, 3, _>(|_| net.node());
    net.voltage(bus, GROUND, volt(48.)).unwrap();
    net.voltage(out, GROUND, volt(12.)).unwrap();
    let on = ElectricalImpedance::from_base(0.1);
    let switch = net.switch(bus, node, on).unwrap();
    net.inductor(node, out, Inductance::from_base(10e-6))
        .unwrap();
    net.capacitor(node, GROUND, Capacitance::from_base(100e-12))
        .unwrap();
    let rating = Rating {
        voltage: volt(50.),
        current: ElectricCurrent::from_base(18.),
        spike: ns(1.5),
    };
    let devices = [net.device("Q1", &[switch.into()], rating).unwrap()];
    let circuit = net.clone().prepare::<2>().unwrap();
    let report = |span: f64| {
        // A quarter of the ring of 198.7 ns after its third peak.
        let window = Window {
            switch,
            on: ns(447.),
            off: ns(600.),
        };
        let gates = Timeline::new(&[window]).unwrap();
        let closings = circuit
            .closings(&gates, circuit.rest(), drift(span))
            .unwrap();
        let subject = SwitchingSubject {
            net: &net,
            gates: &gates,
            name: &|_| "Q1".to_owned(),
            wiring: Wiring::default(),
            driver: None,
            interlock: &[],
            coils: &[],
            devices: &devices,
            closings: Some(&closings),
            faults: None,
        };
        let mut report = review_switching(&subject);
        report.findings.retain(|f| f.rule == "closing-voltage");
        report
    };
    // The voltage of 36 V is in the middle of its swing. Its change is 3.7 V of 39.7 V within
    // 10 ns and 12 V of 48 V within a quarter of the ring; the limit is a fifth.
    assert!(report(10.).findings.is_empty());
    let found = report(50.);
    let found = &found.findings[..];
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].parts, ["Q1"]);
    assert_eq!(
        (found[0].level, found[0].verdict),
        (Level::Warning, Verdict::Found)
    );
    let values = found[0].evidence.iter();
    let values: Vec<f64> = values.map(|e| e.value.unwrap().value()).collect();
    for (value, wanted) in values.into_iter().zip([50e-9, 36., 24., 48.]) {
        assert!((value - wanted).abs() < 0.1, "{value} {wanted}");
    }
}

#[test]
fn a_late_closing_that_leaves_a_coil_without_a_path_is_an_error() {
    let mut net = SwitchedNetlist::new();
    let [bus, node] = std::array::from_fn::<Node, 2, _>(|_| net.node());
    net.voltage(bus, GROUND, volt(10.)).unwrap();
    let coil = net
        .inductor(bus, node, Inductance::from_base(1e-6))
        .unwrap();
    let on = ElectricalImpedance::from_base(0.1);
    let [first, next] = std::array::from_fn(|_| net.switch(node, GROUND, on).unwrap());
    let window = |switch, on, off| Window {
        switch,
        on: ns(on),
        off: ns(off),
    };
    let windows = [window(first, -1., 50.), window(next, 50., 100.)];
    let gates = Timeline::new(&windows).unwrap();
    let rating = Rating {
        voltage: volt(80.),
        current: ElectricCurrent::from_base(18.),
        spike: ns(0.),
    };
    let device = |name: &str, switch: Switch| net.device(name, &[switch.into()], rating).unwrap();
    let devices = [device("Q1", first), device("Q2", next)];
    let circuit = net.clone().prepare::<1>().unwrap();
    let mut start = circuit.rest();
    let current = ElectricCurrent::from_base(1.);
    circuit.set_current(&mut start, coil, current).unwrap();
    let closings = circuit.closings(&gates, start, drift(5.)).unwrap();
    let subject = SwitchingSubject {
        net: &net,
        gates: &gates,
        name: &|s| if s == first { "Q1" } else { "Q2" }.to_owned(),
        wiring: Wiring::default(),
        driver: None,
        interlock: &[],
        coils: &[],
        devices: &devices,
        closings: Some(&closings),
        faults: None,
    };
    let report = review_switching(&subject);
    let found = report.findings.iter().find(|f| f.rule == "closing-voltage");
    let found = found.unwrap();
    assert_eq!((found.level, &found.parts[0][..]), (Level::Error, "Q2"));
    assert!(found.message.contains("no path"));
}

#[test]
fn the_low_side_of_a_light_load_is_no_finding_and_its_high_side_is_one() {
    // A leg of 48 V with parts for 100 V. The low side ends the coil current, and the node rings
    // until the next period.
    let mut net = SwitchedNetlist::new();
    let [bus, node, out] = std::array::from_fn::<Node, 3, _>(|_| net.node());
    net.voltage(bus, GROUND, volt(48.)).unwrap();
    net.voltage(out, GROUND, volt(12.)).unwrap();
    let spec = TransistorSpec {
        on: ElectricalImpedance::from_base(0.02),
        saturation: ElectricCurrent::from_base(60.),
        reverse: volt(1.8),
        capacitance: CapacitanceCurve::steps(Capacitance::from_base(100e-12), &[]).unwrap(),
    };
    let high = net.transistor(bus, node, &spec).unwrap();
    let low = net.transistor(node, GROUND, &spec).unwrap();
    net.inductor(node, out, Inductance::from_base(2.2e-6))
        .unwrap();
    let window = |switch, on, off| Window {
        switch,
        on: ns(on),
        off: ns(off),
    };
    let windows = [
        window(high.channel, 0., 150.),
        window(low.channel, 162., 592.),
    ];
    let gates = Timeline::periodic(&windows, ns(4000.), 1).unwrap();
    let rating = Rating {
        voltage: volt(100.),
        current: ElectricCurrent::from_base(60.),
        spike: ns(1.5),
    };
    let devices = [("high", high), ("low", low)].map(|(name, part)| {
        let parts = [part.channel.into(), part.reverse.into()];
        net.device(name, &parts, rating).unwrap()
    });
    let circuit = net.clone().prepare::<2>().unwrap();
    let mut state = circuit.rest();
    for _ in 0..40 {
        for (closed, duration) in gates.steps() {
            let pattern = circuit.gates(&closed);
            state = circuit.advance(&pattern, state, duration).unwrap();
        }
    }
    let drift = Drift {
        edge: ns(3.),
        ring: 0.05,
    };
    let closings = circuit.closings(&gates, state, drift).unwrap();
    let subject = SwitchingSubject {
        net: &net,
        gates: &gates,
        name: &|s| if s == high.channel { "high" } else { "low" }.to_owned(),
        wiring: Wiring::default(),
        driver: None,
        interlock: &[],
        coils: &[],
        devices: &devices,
        closings: Some(&closings),
        faults: None,
    };
    let report = review_switching(&subject);
    let found = report
        .findings
        .iter()
        .filter(|f| f.rule == "closing-voltage");
    let parts: Vec<_> = found.flat_map(|f| f.parts.clone()).collect();
    assert_eq!(parts, ["high"]);
}
