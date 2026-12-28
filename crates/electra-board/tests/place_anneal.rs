//! Integration and parity tests for placement annealing, 17-term energy, footprints, and clearances.

use aequitas::systems::si::quantities::{Capacitance, ElectricCurrent, Length};
use aequitas::systems::si::units::{Ampere, Microfarad, Millimeter, SquareMillimeter};
use electra_board::board::{LayerId, NetId};
use electra_board::geom::{GridSpec, Nm, Point};
use electra_board::place::energy::{Axis, CongestionField, PlaceConfig, PlaceWeights, energy};
use electra_board::place::{
    AnnealParams, Component, DielectricGrade, FootprintDef, IsolationDomain, PackageFormFactor,
    PadDef, Placement, Rect, Role, Rot, RotationPolicy, anneal, component_clearance_violations,
};

fn ic(name: &str) -> FootprintDef {
    FootprintDef::new(
        name,
        (Nm::from_mm(8.0), Nm::from_mm(8.0)),
        Role::ActiveIc,
        vec![PadDef {
            offset: Point::new(Nm::from_mm(4.0), Nm::from_mm(0.0)),
            size: (Nm::from_mm(0.6), Nm::from_mm(0.6)),
            layers: vec![LayerId(0)],
            power_pin: true,
        }],
    )
}

fn conn(name: &str) -> FootprintDef {
    FootprintDef::new(
        name,
        (Nm::from_mm(5.0), Nm::from_mm(16.0)),
        Role::Connector,
        vec![PadDef {
            offset: Point::new(Nm::from_mm(0.0), Nm::from_mm(0.0)),
            size: (Nm::from_mm(1.0), Nm::from_mm(1.0)),
            layers: vec![LayerId(0)],
            power_pin: false,
        }],
    )
}

fn comp(fp: usize, refdes: &str, x: f64, y: f64) -> Component {
    Component {
        fp,
        nets: vec![None],
        refdes: refdes.into(),
        placement: Placement {
            pos: Point::new(Nm::from_mm(x), Nm::from_mm(y)),
            rot: Rot::R0,
        },
        assoc_ic: None,
        locked: false,
        ..Default::default()
    }
}

fn to_edge(c: &Component, lib: &[FootprintDef], board: (Nm, Nm)) -> f64 {
    let r = c.courtyard(lib);
    let w = board.0.to_mm();
    let h = board.1.to_mm();
    r.min
        .x
        .to_mm()
        .min(w - r.max.x.to_mm())
        .min(r.min.y.to_mm())
        .min(h - r.max.y.to_mm())
}

fn zero_weights() -> PlaceWeights {
    PlaceWeights {
        overlap: 0.0,
        edge: 0.0,
        periphery: 0.0,
        decoupling: 0.0,
        termination: 0.0,
        hpwl: 0.0,
        thermal: 0.0,
        airflow_blockage: 0.0,
        utilization: 0.0,
        alignment: 0.0,
        regional: 0.0,
        flow_crossing: 0.0,
        channel_blockage: 0.0,
        ic_spread: 0.0,
        isolation_drift: 0.0,
        mech_keepout: 0.0,
    }
}

#[test]
fn deterministic_for_a_given_seed() {
    let lib = vec![ic("U")];
    let cfg = PlaceConfig {
        board: (Nm::from_mm(40.0), Nm::from_mm(40.0)),
        margin: Nm::from_mm(1.0),
        thermal_spacing: Nm::from_mm(10.0),
        courtyard_clearance: Nm::from_mm(0.5),
        weights: PlaceWeights::default(),
        ..Default::default()
    };
    let params = AnnealParams {
        steps: 2_000,
        ..Default::default()
    };
    let run = |seed| {
        let mut c = vec![comp(0, "U1", 10.0, 10.0), comp(0, "U2", 11.0, 11.0)];
        let p = AnnealParams { seed, ..params };
        anneal(&mut c, &lib, &cfg, &[0, 1], &p, None);
        (c[0].placement, c[1].placement)
    };
    assert_eq!(run(0x1234_5678), run(0x1234_5678));
    assert_ne!(run(0x1234_5678), run(0x9999_8888));
}

#[test]
fn annealing_respects_footprint_rotation_policy() {
    let lib = vec![
        ic("U").with_rotation_policy(RotationPolicy::Fixed),
        FootprintDef::new(
            "C",
            (Nm::from_mm(1.0), Nm::from_mm(2.0)),
            Role::Decoupling,
            vec![PadDef {
                offset: Point::new(Nm(0), Nm(0)),
                size: (Nm::from_mm(0.5), Nm::from_mm(0.5)),
                layers: vec![LayerId(0)],
                power_pin: false,
            }],
        ),
    ];
    let cfg = PlaceConfig {
        board: (Nm::from_mm(30.0), Nm::from_mm(30.0)),
        margin: Nm::from_mm(1.0),
        thermal_spacing: Nm::from_mm(5.0),
        courtyard_clearance: Nm::from_mm(0.5),
        weights: PlaceWeights::default(),
        ..Default::default()
    };
    let params = AnnealParams {
        steps: 1,
        rot_prob: 1.0,
        ..Default::default()
    };
    let mut comps = vec![
        Component {
            placement: Placement {
                pos: Point::new(Nm::from_mm(10.0), Nm::from_mm(10.0)),
                rot: Rot::R90,
            },
            ..comp(0, "U1", 10.0, 10.0)
        },
        Component {
            placement: Placement {
                pos: Point::new(Nm::from_mm(20.0), Nm::from_mm(20.0)),
                rot: Rot::R90,
            },
            ..comp(1, "C1", 20.0, 20.0)
        },
    ];

    anneal(&mut comps, &lib, &cfg, &[0], &params, None);
    anneal(&mut comps, &lib, &cfg, &[1], &params, None);

    assert_eq!(comps[0].placement.rot, Rot::R90);
    assert_eq!(comps[1].placement.rot, Rot::R270);
}

#[test]
fn annealing_pulls_termination_resistor_toward_active_pad() {
    let lib = vec![
        FootprintDef::new(
            "U",
            (Nm::from_mm(3.0), Nm::from_mm(3.0)),
            Role::ActiveIc,
            vec![PadDef {
                offset: Point::new(Nm(0), Nm(0)),
                size: (Nm::from_mm(0.4), Nm::from_mm(0.4)),
                layers: vec![LayerId(0)],
                power_pin: false,
            }],
        ),
        FootprintDef::new(
            "R",
            (Nm::from_mm(1.0), Nm::from_mm(0.6)),
            Role::Passive,
            vec![PadDef {
                offset: Point::new(Nm(0), Nm(0)),
                size: (Nm::from_mm(0.3), Nm::from_mm(0.3)),
                layers: vec![LayerId(0)],
                power_pin: false,
            }],
        ),
    ];
    let cfg = PlaceConfig {
        board: (Nm::from_mm(30.0), Nm::from_mm(20.0)),
        margin: Nm::from_mm(1.0),
        thermal_spacing: Nm::from_mm(5.0),
        courtyard_clearance: Nm::from_mm(0.5),
        weights: PlaceWeights {
            termination: 1.0,
            ..zero_weights()
        },
        ..Default::default()
    };
    let tx = NetId(10);
    let mut comps = vec![
        Component {
            fp: 0,
            nets: vec![Some(tx)],
            refdes: "U1".into(),
            placement: Placement {
                pos: Point::new(Nm::from_mm(10.0), Nm::from_mm(10.0)),
                rot: Rot::R0,
            },
            locked: true,
            ..Default::default()
        },
        Component {
            fp: 1,
            nets: vec![Some(tx)],
            refdes: "R1".into(),
            placement: Placement {
                pos: Point::new(Nm::from_mm(22.0), Nm::from_mm(10.0)),
                rot: Rot::R0,
            },
            ..Default::default()
        },
    ];
    let before = energy(&comps, &lib, &cfg, None);
    let params = AnnealParams {
        steps: 500,
        t0: 1.0,
        cooling: 0.995,
        step: Nm::from_mm(3.).length(),
        rot_prob: 0.0,
        seed: 0xA11C_EE55,
    };
    let after = anneal(&mut comps, &lib, &cfg, &[1], &params, None);
    assert_eq!(before.termination, 12.0);
    assert!(after.termination < 2.0, "got {}", after.termination);
    assert!(after.total < before.total);
}

#[test]
fn annealing_removes_overlap_and_peripheralises_connectors() {
    let lib = vec![ic("HV7355"), conn("J")];
    let board = (Nm::from_mm(60.0), Nm::from_mm(40.0));
    let mut comps = vec![
        comp(0, "U1", 30.0, 20.0),
        comp(0, "U2", 31.0, 21.0),
        comp(1, "J1", 29.0, 19.0),
        comp(1, "J2", 30.0, 20.0),
    ];
    let cfg = PlaceConfig {
        board,
        margin: Nm::from_mm(1.0),
        thermal_spacing: Nm::from_mm(12.0),
        courtyard_clearance: Nm::from_mm(0.5),
        weights: PlaceWeights::default(),
        ..Default::default()
    };
    let before = energy(&comps, &lib, &cfg, None);
    assert!(before.overlap > 1.0);

    let movable: Vec<usize> = (0..comps.len()).collect();
    let params = AnnealParams {
        steps: 12_000,
        ..Default::default()
    };
    let after = anneal(&mut comps, &lib, &cfg, &movable, &params, None);
    assert!(after.overlap < 0.05, "overlap={}", after.overlap);
    assert!(after.total < before.total);
    let mean_conn_edge = (to_edge(&comps[2], &lib, board) + to_edge(&comps[3], &lib, board)) / 2.0;
    let mean_ic_edge = (to_edge(&comps[0], &lib, board) + to_edge(&comps[1], &lib, board)) / 2.0;
    assert!(mean_conn_edge < mean_ic_edge);
    assert!(after.edge < 0.01);
}

#[test]
fn congestion_field_pulls_components_to_quiet_regions() {
    let spec = GridSpec::cover(Nm::from_mm(40.0), Nm::from_mm(20.0), Nm::from_mm(0.5), 1).unwrap();
    let lib = vec![ic("U")];
    let cfg = PlaceConfig {
        board: (Nm::from_mm(40.0), Nm::from_mm(20.0)),
        margin: Nm::from_mm(1.0),
        thermal_spacing: Nm::from_mm(10.0),
        courtyard_clearance: Nm::from_mm(0.5),
        weights: PlaceWeights::default(),
        ..Default::default()
    };
    let mut per_column = vec![0.0f32; spec.nx * spec.ny];
    for iy in 0..spec.ny {
        for ix in 0..spec.nx {
            if spec.point_of(ix, iy).x.to_mm() < 20.0 {
                per_column[iy * spec.nx + ix] = 200.0;
            }
        }
    }
    let cg = CongestionField {
        spec,
        per_column,
        weight: 5.0,
    };
    let mut comps = vec![comp(0, "U1", 6.0, 10.0)];
    let params = AnnealParams {
        steps: 20_000,
        ..Default::default()
    };
    anneal(&mut comps, &lib, &cfg, &[0], &params, Some(&cg));
    assert!(comps[0].placement.pos.x.to_mm() > 20.0);
}

#[test]
fn component_clearance_and_courtyard_geometry() {
    let lib = vec![ic("U")];
    let a = Rect {
        min: Point::new(Nm(0), Nm(0)),
        max: Point::new(Nm(10), Nm(10)),
    };
    let b = Rect {
        min: Point::new(Nm(20), Nm(0)),
        max: Point::new(Nm(30), Nm(10)),
    };
    assert_eq!(a.overlap_area(b), 0.0);
    assert!(a.overlap_area(a) > 0.0);

    let touching = vec![comp(0, "U1", 10.0, 10.0), comp(0, "U2", 19.0, 10.0)];
    assert!(component_clearance_violations(&touching, &lib, Nm::from_mm(1.0)).is_empty());

    let too_close = vec![comp(0, "U1", 10.0, 10.0), comp(0, "U2", 18.2, 10.0)];
    let v = component_clearance_violations(&too_close, &lib, Nm::from_mm(1.0));
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].first, "U1");
    assert_eq!(v[0].second, "U2");
    assert!(v[0].overlap.in_unit::<SquareMillimeter>() > 0.0);
}

#[test]
fn footprint_builders_and_dielectric_grade_reexport() {
    let bga = FootprintDef::bga("BGA16", 4, 4, Nm::from_mm(0.8), &[0, 5])
        .with_i_dd(ElectricCurrent::from_unit::<Ampere>(1.5))
        .with_capacitance(Capacitance::from_unit::<Microfarad>(10.0))
        .with_dielectric_grade(DielectricGrade::X7r)
        .with_package_form_factor(PackageFormFactor::Smt)
        .with_model_envelope(
            "m.step",
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            (
                Length::from_unit::<Millimeter>(4.0),
                Length::from_unit::<Millimeter>(4.0),
            ),
        );
    assert_eq!(bga.pads.len(), 16);
    assert!(bga.pads[5].power_pin);
    assert!(bga.needs_escape(Nm::from_mm(0.9)));
    assert_eq!(bga.min_pad_pitch(), Some(Nm::from_mm(0.8)));
    assert!(bga.dielectric_grade.meets_minimum(DielectricGrade::X7r));

    let hdr = FootprintDef::two_row_header("HDR", 4, Nm::from_mm(2.54), &[0, 1]);
    assert_eq!(hdr.pads.len(), 8);
    assert_eq!(hdr.pad_index("1"), Some(0));
    assert_eq!(hdr.pad_index("8"), Some(7));
    assert!(!hdr.needs_escape(Nm::from_mm(0.7)));
}

#[test]
fn energy_covers_all_17_terms() {
    let lib = vec![
        FootprintDef::new(
            "U",
            (Nm::from_mm(4.0), Nm::from_mm(4.0)),
            Role::ActiveIc,
            vec![
                PadDef {
                    offset: Point::new(Nm::from_mm(-1.0), Nm(0)),
                    size: (Nm::from_mm(0.4), Nm::from_mm(0.4)),
                    layers: vec![LayerId(0)],
                    power_pin: true,
                },
                PadDef {
                    offset: Point::new(Nm::from_mm(1.0), Nm(0)),
                    size: (Nm::from_mm(0.4), Nm::from_mm(0.4)),
                    layers: vec![LayerId(0)],
                    power_pin: false,
                },
            ],
        ),
        FootprintDef::new(
            "J",
            (Nm::from_mm(4.0), Nm::from_mm(4.0)),
            Role::Connector,
            vec![PadDef {
                offset: Point::new(Nm(0), Nm(0)),
                size: (Nm::from_mm(1.0), Nm::from_mm(1.0)),
                layers: vec![LayerId(0)],
                power_pin: false,
            }],
        ),
        FootprintDef::new(
            "C",
            (Nm::from_mm(1.0), Nm::from_mm(1.0)),
            Role::Decoupling,
            vec![PadDef {
                offset: Point::new(Nm(0), Nm(0)),
                size: (Nm::from_mm(0.3), Nm::from_mm(0.3)),
                layers: vec![LayerId(0)],
                power_pin: true,
            }],
        ),
        FootprintDef::new(
            "R",
            (Nm::from_mm(1.0), Nm::from_mm(1.0)),
            Role::Passive,
            vec![PadDef {
                offset: Point::new(Nm(0), Nm(0)),
                size: (Nm::from_mm(0.3), Nm::from_mm(0.3)),
                layers: vec![LayerId(0)],
                power_pin: false,
            }],
        ),
    ];

    let spec = GridSpec::cover(Nm::from_mm(40.0), Nm::from_mm(40.0), Nm::from_mm(1.0), 2).unwrap();
    let cg = CongestionField {
        spec,
        per_column: vec![2.0; spec.nx * spec.ny],
        weight: 1.0,
    };
    let cfg = PlaceConfig {
        board: (Nm::from_mm(40.0), Nm::from_mm(40.0)),
        margin: Nm::from_mm(2.0),
        thermal_spacing: Nm::from_mm(15.0),
        courtyard_clearance: Nm::from_mm(1.0),
        weights: PlaceWeights {
            isolation_drift: 1.0,
            mech_keepout: 1.0,
            ..PlaceWeights::default()
        },
        isolation_axis: Axis::X,
    };

    let n_sig_a = NetId(1);
    let n_sig_b = NetId(2);
    let n_pwr = NetId(3);

    let comps = vec![
        // U1 near corner mounting hole (3.6, 3.6) and overlapping U2
        Component {
            fp: 0,
            nets: vec![Some(n_pwr), Some(n_sig_a)],
            refdes: "U1".into(),
            placement: Placement {
                pos: Point::new(Nm::from_mm(3.6), Nm::from_mm(3.6)),
                rot: Rot::R0,
            },
            isolation_domain: IsolationDomain::Hv,
            ..Default::default()
        },
        // U2 rotated 90 deg (alignment mismatch with U1), close to U1 (thermal + overlap + ic_spread)
        Component {
            fp: 0,
            nets: vec![Some(n_pwr), Some(n_sig_b)],
            refdes: "U2".into(),
            placement: Placement {
                pos: Point::new(Nm::from_mm(5.0), Nm::from_mm(3.6)),
                rot: Rot::R90,
            },
            isolation_domain: IsolationDomain::Lv,
            ..Default::default()
        },
        // Connector blocking U1's left-edge airflow corridor and crossing flight lines
        Component {
            fp: 1,
            nets: vec![Some(n_sig_a)],
            refdes: "J1".into(),
            placement: Placement {
                pos: Point::new(Nm::from_mm(1.0), Nm::from_mm(3.6)),
                rot: Rot::R0,
            },
            ..Default::default()
        },
        // Decoupling cap far from U1
        Component {
            fp: 2,
            nets: vec![Some(n_pwr)],
            refdes: "C1".into(),
            placement: Placement {
                pos: Point::new(Nm::from_mm(30.0), Nm::from_mm(30.0)),
                rot: Rot::R0,
            },
            assoc_ic: Some(0),
            ..Default::default()
        },
        // Termination resistor far from U2 on n_sig_b, crossing n_sig_a flight line
        Component {
            fp: 3,
            nets: vec![Some(n_sig_b)],
            refdes: "R1".into(),
            placement: Placement {
                pos: Point::new(Nm::from_mm(2.0), Nm::from_mm(15.0)),
                rot: Rot::R0,
            },
            ..Default::default()
        },
        // Blocking passive in flight-line corridor
        Component {
            fp: 3,
            nets: vec![None],
            refdes: "R2".into(),
            placement: Placement {
                pos: Point::new(Nm::from_mm(3.5), Nm::from_mm(9.0)),
                rot: Rot::R0,
            },
            ..Default::default()
        },
    ];

    let e = energy(&comps, &lib, &cfg, Some(&cg));
    assert!(e.overlap > 0.0);
    assert!(e.edge > 0.0);
    assert!(e.periphery > 0.0);
    assert!(e.decoupling > 0.0);
    assert!(e.termination > 0.0);
    assert!(e.hpwl > 0.0);
    assert!(e.thermal > 0.0);
    assert!(e.airflow_blockage > 0.0);
    assert!(e.congestion > 0.0);
    assert!(e.utilization > 0.0);
    assert!(e.alignment > 0.0);
    assert!(e.regional > 0.0);
    assert!(e.channel_blockage > 0.0);
    assert!(e.ic_spread > 0.0);
    assert!(e.isolation_drift > 0.0);
    assert!(e.mech_keepout > 0.0);
    assert!(e.total > 0.0);

    // Also test flow_crossing directly
    let p1 = NetId(10);
    let p2 = NetId(11);
    let mk_p = |refdes: &str, x: f64, y: f64, net: NetId| Component {
        fp: 3,
        nets: vec![Some(net)],
        refdes: refdes.into(),
        placement: Placement {
            pos: Point::new(Nm::from_mm(x), Nm::from_mm(y)),
            rot: Rot::R0,
        },
        ..Default::default()
    };
    let crossed = vec![
        mk_p("R1", 5.0, 10.0, p1),
        mk_p("R2", 25.0, 10.0, p1),
        mk_p("R3", 15.0, 5.0, p2),
        mk_p("R4", 15.0, 15.0, p2),
    ];
    let ce = energy(&crossed, &lib, &cfg, None);
    assert_eq!(ce.flow_crossing, 1.0);
}
