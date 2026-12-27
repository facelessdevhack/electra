//! Integration tests for Milestone M1: GridSpec, MechFeature, DesignRules, PhysicsCost,
//! PathFinder router, and Grid/Diagonal DFM passes.

use std::collections::{BTreeMap, HashSet};

use aequitas::systems::si::units::Millimeter;
use electra_board::board::{
    Board, LayerId, NetClassKind, Pad, Track, Via, ViaKind, Zone, ZoneFill,
};
use electra_board::cost::{PhysicsCost, RoutingCost};
use electra_board::dfm::diagonal::{chamfer_diagonal_traps, resolve_diagonal_via_clearance};
use electra_board::dfm::tracks::{PadEntryAnchor, pad_entry_stubs, remove_orphan_copper};
use electra_board::geom::{
    GridError, GridSpec, MechKind, Nm, Point, mechanical_features, segments_cross,
};
use electra_board::route::{Grid, NetTerminals, NodeId, PadObstacle, PathFinderParams, Router};
use electra_board::rules::{CreepageRule, DesignRules, DielectricGrade, ViaPolicy};

fn pt(x_mm: f64, y_mm: f64) -> Point {
    Point::new(Nm::from_mm(x_mm), Nm::from_mm(y_mm))
}

fn node_at(spec: &GridSpec, x_mm: f64, y_mm: f64, layer: usize) -> NodeId {
    let (ix, iy) = spec.cell_of(pt(x_mm, y_mm));
    NodeId(spec.node_index(ix, iy, layer))
}

struct UnitCost;

impl RoutingCost for UnitCost {
    fn node_base(&self, _p: Point, _layer: LayerId, _class: NetClassKind) -> f64 {
        1.0
    }

    fn via_cost(&self, _class: NetClassKind) -> f64 {
        4.0
    }
}

#[test]
fn gridspec_and_mech_features_match_exact_geometry() {
    assert_eq!(
        GridSpec::cover(Nm::from_mm(10.0), Nm::from_mm(10.0), Nm(0), 4),
        Err(GridError::EmptyGrid)
    );
    let spec = GridSpec::cover(Nm::from_mm(10.0), Nm::from_mm(6.0), Nm::from_mm(0.5), 4).unwrap();
    assert!(!spec.is_empty());
    assert_eq!(spec.len(), 21 * 13 * 4);
    let cells = spec.cells_in_rect(pt(5.0, 3.0), Nm::from_mm(0.5), Nm::from_mm(0.5));
    assert_eq!(cells.len(), 9);

    let feats = mechanical_features(Nm::from_mm(100.0), Nm::from_mm(80.0));
    assert_eq!(feats.len(), 7);
    let holes: Vec<_> = feats
        .iter()
        .filter(|f| f.kind == MechKind::MountingHole)
        .collect();
    let fids: Vec<_> = feats
        .iter()
        .filter(|f| f.kind == MechKind::Fiducial)
        .collect();
    assert_eq!(holes.len(), 4);
    assert_eq!(fids.len(), 3);
    assert!((holes[0].keepout().in_unit::<Millimeter>() - 2.8).abs() < 1e-12);
    assert!((fids[0].keepout().in_unit::<Millimeter>() - 1.5).abs() < 1e-12);
}

#[test]
fn design_rules_si_boundaries_and_via_resolution() {
    let rules = DesignRules::default_four_layer();
    assert_eq!(rules, DesignRules::holohv());
    assert_eq!(
        rules.routing_pitch(),
        rules.signal_track + rules.min_clearance
    );
    assert_eq!(rules.hole_clearance(), rules.min_clearance);
    assert!((rules.build_up_thickness.in_unit::<Millimeter>() - 0.1).abs() < 1e-12);
    assert!((rules.dielectric_height.in_unit::<Millimeter>() - 0.2).abs() < 1e-12);
    assert!((rules.high_speed_frequency.into_base() - 1.0e8).abs() < 1e-6);
    assert!((rules.ic_switching_dv.into_base() - 3.3).abs() < 1e-12);
    assert!((rules.ic_switching_risetime.into_base() - 5e-9).abs() < 1e-18);
    assert!((rules.antenna_impedance.into_base() - 50.0).abs() < 1e-12);
    assert!((rules.antenna_impedance_tolerance.into_base() - 10.0).abs() < 1e-12);
    assert_eq!(rules.track_for(NetClassKind::Hv), rules.hv_track);
    assert_eq!(rules.track_for(NetClassKind::Signal), rules.signal_track);
    assert_eq!(rules.track_for(NetClassKind::Power), rules.power_track);
    assert_eq!(CreepageRule::default().hv_clearance, Nm::from_mm(0.60));
    assert!(DielectricGrade::Cog.meets_minimum(rules.min_decoupling_cap_grade));
    assert!(!DielectricGrade::Y5v.meets_minimum(rules.min_decoupling_cap_grade));

    let th = rules.resolve_via(LayerId(0), LayerId(1), 4);
    assert_eq!(th.kind, ViaKind::Through);
    assert_eq!((th.from, th.to), (LayerId(0), LayerId(3)));
    assert_eq!(th.diameter, rules.via_diameter());

    let hdi = DesignRules {
        via_policy: ViaPolicy::Hdi,
        ..rules
    };
    let micro = hdi.resolve_via(LayerId(0), LayerId(1), 4);
    assert_eq!(micro.kind, ViaKind::Micro);
    assert_eq!((micro.from, micro.to), (LayerId(0), LayerId(1)));
    assert_eq!(micro.diameter, hdi.microvia_diameter());
}

#[test]
fn physics_cost_models_creepage_affinity_reference_planes_and_hs_spacing() {
    let spec = GridSpec::cover(Nm::from_mm(8.0), Nm::from_mm(6.0), Nm::from_mm(0.25), 4).unwrap();
    let mut board = Board::new(spec);
    let lv = board.add_net("CTRL", NetClassKind::Signal);
    let pwr = board.add_net("VDD", NetClassKind::Power);
    let gnd = board.add_net("GND", NetClassKind::Ground);
    let routed = board.add_net("TX_EXISTING", NetClassKind::Signal);

    board.add_pad(Pad {
        pos: pt(2.0, 3.0),
        layers: vec![LayerId(0)],
        net: Some(lv),
    });
    board.add_pad(Pad {
        pos: pt(2.5, 3.0),
        layers: vec![LayerId(0)],
        net: Some(lv),
    });
    board.zones.push(Zone {
        net: pwr,
        layer: LayerId(1),
        polygon: vec![pt(0.5, 0.5), pt(3.5, 0.5), pt(3.5, 2.5), pt(0.5, 2.5)],
        fill: ZoneFill::ThermalRelief,
    });
    board.zones.push(Zone {
        net: gnd,
        layer: LayerId(1),
        polygon: vec![pt(4.0, 1.0), pt(7.0, 1.0), pt(7.0, 5.0), pt(4.0, 5.0)],
        fill: ZoneFill::ThermalRelief,
    });
    board.zones.push(Zone {
        net: gnd,
        layer: LayerId(3),
        polygon: vec![pt(4.0, 1.0), pt(7.0, 1.0), pt(7.0, 5.0), pt(4.0, 5.0)],
        fill: ZoneFill::ThermalRelief,
    });
    board.tracks.push(Track {
        start: pt(4.5, 3.0),
        end: pt(6.5, 3.0),
        width: DesignRules::default().signal_track,
        layer: LayerId(0),
        net: routed,
    });

    let cost = PhysicsCost::new(
        spec,
        &board,
        &DesignRules::default(),
        CreepageRule::default(),
        50.0,
        2.0,
    );

    // Creepage proximity & layer affinity
    let near_lv = cost.node_base(pt(2.25, 3.0), LayerId(0), NetClassKind::Hv);
    let far_lv = cost.node_base(pt(6.0, 4.5), LayerId(0), NetClassKind::Hv);
    assert!(near_lv > far_lv + 10.0);

    let outer_hv = cost.node_base(pt(5.5, 4.5), LayerId(0), NetClassKind::Hv);
    let inner_hv = cost.node_base(pt(5.5, 4.5), LayerId(1), NetClassKind::Hv);
    assert!(inner_hv > outer_hv);

    // Top-side preference and via multiplier
    assert!(
        cost.node_base(pt(5.5, 4.5), LayerId(3), NetClassKind::Signal)
            > cost.node_base(pt(5.5, 4.5), LayerId(0), NetClassKind::Signal)
    );
    assert!(cost.via_cost(NetClassKind::Signal) > cost.via_cost(NetClassKind::Power));

    // Reference plane quality: ground > power > unreferenced
    let gnd_ref = cost.node_base(pt(5.5, 4.5), LayerId(0), NetClassKind::Signal);
    let pwr_ref = cost.node_base(pt(2.0, 1.5), LayerId(0), NetClassKind::Signal);
    let no_ref = cost.node_base(pt(0.25, 5.0), LayerId(0), NetClassKind::Signal);
    assert!(pwr_ref > gnd_ref);
    assert!(no_ref > pwr_ref);

    // Reference margin: closer to zone edge costs more than deep interior
    let weak_margin = cost.node_base(pt(4.25, 4.5), LayerId(0), NetClassKind::Signal);
    assert!(weak_margin > gnd_ref);

    // Same-layer & adjacent-layer HS copper spacing
    let near_hs = cost.node_base(pt(5.5, 3.25), LayerId(0), NetClassKind::Signal);
    let far_hs = cost.node_base(pt(5.5, 4.5), LayerId(0), NetClassKind::Signal);
    assert!(near_hs > far_hs);

    let broadside_hs = cost.node_base(pt(5.5, 3.0), LayerId(1), NetClassKind::Signal);
    let separated_hs = cost.node_base(pt(5.5, 4.5), LayerId(1), NetClassKind::Signal);
    assert!(broadside_hs > separated_hs);

    // Inner layer dual ground vs single ground (layer 2 has ground on 1 & 3; layer 1 has none on 0 & 2)
    assert!(
        cost.node_base(pt(5.5, 4.5), LayerId(1), NetClassKind::Signal)
            > cost.node_base(pt(5.5, 4.5), LayerId(2), NetClassKind::Signal)
    );
}

#[test]
fn pathfinder_routes_single_and_crossing_nets() {
    let spec = GridSpec::cover(Nm::from_mm(8.0), Nm::from_mm(8.0), Nm::from_mm(0.5), 2).unwrap();
    let grid = Grid::new(spec);
    let mut router = Router::new(grid, UnitCost);
    let a = NetTerminals {
        net: electra_board::board::NetId(0),
        class: NetClassKind::Signal,
        terminal_groups: vec![
            vec![node_at(&spec, 0.0, 4.0, 0)],
            vec![node_at(&spec, 8.0, 4.0, 0)],
        ],
    };
    let b = NetTerminals {
        net: electra_board::board::NetId(1),
        class: NetClassKind::Signal,
        terminal_groups: vec![
            vec![node_at(&spec, 4.0, 0.0, 0)],
            vec![node_at(&spec, 4.0, 8.0, 0)],
        ],
    };
    let out = router.route(&[a, b]);
    assert!(out.legal);
    assert!(out.complete);

    let mut used = HashSet::new();
    for r in &out.routes {
        for &n in &r.nodes {
            assert!(used.insert(n), "no node shared between nets");
        }
    }
    let vias: usize = out
        .routes
        .iter()
        .flat_map(|r| r.edges.iter())
        .filter(|(x, y)| spec.node_coords(x.0).2 != spec.node_coords(y.0).2)
        .count();
    assert!(vias > 0);
}

#[test]
fn pathfinder_diagonal_guards_and_shorter_paths() {
    let spec = GridSpec::cover(Nm::from_mm(3.0), Nm::from_mm(3.0), Nm::from_mm(1.0), 2).unwrap();
    let mut grid = Grid::new(spec);
    grid.set_diagonal_routing(true);
    let mut router = Router::new(grid, UnitCost);
    let n = |ix, iy, layer| NodeId(spec.node_index(ix, iy, layer));

    // Crossed diagonals must deconflict without crossing on the same layer.
    let a = NetTerminals {
        net: electra_board::board::NetId(0),
        class: NetClassKind::Signal,
        terminal_groups: vec![vec![n(0, 0, 0)], vec![n(1, 1, 0)]],
    };
    let b = NetTerminals {
        net: electra_board::board::NetId(1),
        class: NetClassKind::Signal,
        terminal_groups: vec![vec![n(0, 1, 0)], vec![n(1, 0, 0)]],
    };
    let out = router.route(&[a, b]);
    assert!(out.complete && out.legal);
    let mut edges = Vec::new();
    for (ri, r) in out.routes.iter().enumerate() {
        for &(u, v) in &r.edges {
            let (ux, uy, ul) = spec.node_coords(u.0);
            let (vx, vy, vl) = spec.node_coords(v.0);
            if ul == vl {
                edges.push((ri, ul, spec.point_of(ux, uy), spec.point_of(vx, vy)));
            }
        }
    }
    for (i, ea) in edges.iter().enumerate() {
        for eb in edges.iter().skip(i + 1) {
            if ea.0 != eb.0 && ea.1 == eb.1 {
                assert!(!segments_cross(ea.2, ea.3, eb.2, eb.3));
            }
        }
    }

    // Diagonal avoids foreign via corner clearance.
    let mut grid_via = Grid::new(spec);
    grid_via.set_diagonal_routing(true);
    let mut router_via = Router::new(grid_via, UnitCost);
    let via_net = NetTerminals {
        net: electra_board::board::NetId(0),
        class: NetClassKind::Signal,
        terminal_groups: vec![vec![n(0, 1, 0)], vec![n(0, 1, 1)]],
    };
    let diag_net = NetTerminals {
        net: electra_board::board::NetId(1),
        class: NetClassKind::Signal,
        terminal_groups: vec![vec![n(0, 0, 0)], vec![n(2, 2, 0)]],
    };
    let out_via = router_via.route(&[via_net, diag_net]);
    assert!(out_via.complete && out_via.legal);
    assert!(!out_via.routes[1].edges.iter().any(|&(u, v)| {
        (u == n(0, 0, 0) && v == n(1, 1, 0)) || (u == n(1, 1, 0) && v == n(0, 0, 0))
    }));
}

#[test]
fn multi_terminal_signal_daisy_chain_and_priority_order() {
    let spec = GridSpec::cover(Nm::from_mm(10.0), Nm::from_mm(10.0), Nm::from_mm(0.5), 1).unwrap();
    let grid = Grid::new(spec);
    let mut router = Router::new(grid, UnitCost);
    let nets = vec![NetTerminals {
        net: electra_board::board::NetId(0),
        class: NetClassKind::Signal,
        terminal_groups: vec![
            vec![node_at(&spec, 5.0, 5.0, 0)],
            vec![node_at(&spec, 2.0, 5.0, 0)],
            vec![node_at(&spec, 8.0, 5.0, 0)],
            vec![node_at(&spec, 5.0, 2.0, 0)],
            vec![node_at(&spec, 5.0, 8.0, 0)],
        ],
    }];
    let out = router.route(&nets);
    assert!(out.legal && out.complete);
    let mut degree = BTreeMap::<NodeId, usize>::new();
    for &(a, b) in &out.routes[0].edges {
        *degree.entry(a).or_default() += 1;
        *degree.entry(b).or_default() += 1;
    }
    assert!(degree.values().copied().max().unwrap_or(0) <= 2);

    // Signal routes before Power while preserving input order in RouteOutcome::routes.
    let spec3 = GridSpec::cover(Nm::from_mm(3.0), Nm::from_mm(3.0), Nm::from_mm(1.0), 1).unwrap();
    let params = PathFinderParams {
        max_iter: 1,
        present0: 20.0,
        present_mul: 1.0,
        history_gain: 0.0,
        history_decay: 0.0,
    };
    let mut r2 = Router::new(Grid::new(spec3), UnitCost).with_params(params);
    let center = node_at(&spec3, 1.0, 1.0, 0);
    let power = NetTerminals {
        net: electra_board::board::NetId(0),
        class: NetClassKind::Power,
        terminal_groups: vec![
            vec![node_at(&spec3, 1.0, 0.0, 0)],
            vec![node_at(&spec3, 1.0, 2.0, 0)],
        ],
    };
    let signal = NetTerminals {
        net: electra_board::board::NetId(1),
        class: NetClassKind::Signal,
        terminal_groups: vec![
            vec![node_at(&spec3, 0.0, 1.0, 0)],
            vec![node_at(&spec3, 2.0, 1.0, 0)],
        ],
    };
    let out2 = r2.route(&[power, signal]);
    assert!(out2.routes[1].nodes.contains(&center));
    assert!(!out2.routes[0].nodes.contains(&center));
}

#[test]
fn route_with_obstacles_and_physics_emission() {
    let spec = GridSpec::cover(Nm::from_mm(10.0), Nm::from_mm(6.0), Nm::from_mm(0.5), 4).unwrap();
    let mut board = Board::new(spec);
    let hv = board.add_net("TX0", NetClassKind::Hv);
    let lv = board.add_net("CTRL", NetClassKind::Signal);
    let lv_pad = pt(5.0, 3.0);
    board.add_pad(Pad {
        pos: lv_pad,
        layers: vec![LayerId(0)],
        net: Some(lv),
    });
    board.add_pad(Pad {
        pos: pt(0.0, 3.0),
        layers: vec![LayerId(0)],
        net: Some(hv),
    });
    board.add_pad(Pad {
        pos: pt(9.5, 3.0),
        layers: vec![LayerId(0)],
        net: Some(hv),
    });

    let rules = DesignRules::default();
    let cost = PhysicsCost::new(spec, &board, &rules, CreepageRule::default(), 80.0, 2.0);
    let mut router = Router::new(Grid::new(spec), cost);
    let lv_cell = node_at(&spec, 5.0, 3.0, 0);
    let obstacle = PadObstacle {
        net: Some(lv),
        same_component_nets: Vec::new(),
        nodes_signal: vec![lv_cell],
        nodes_signal_creepage: vec![lv_cell],
        nodes_hv: vec![lv_cell],
        nodes_hv_creepage: vec![lv_cell],
        nodes_power: vec![lv_cell],
        nodes_power_creepage: vec![lv_cell],
        via_keepout: vec![lv_cell],
        drilled: false,
        nodes_shrunken: vec![lv_cell],
        is_hv_pad: false,
        is_large_pad: false,
    };
    let nets = vec![NetTerminals {
        net: hv,
        class: NetClassKind::Hv,
        terminal_groups: vec![
            vec![node_at(&spec, 0.0, 3.0, 0)],
            vec![node_at(&spec, 9.5, 3.0, 0)],
        ],
    }];
    let out = router.route_with_obstacles(&nets, &[obstacle]);
    assert!(out.legal && out.complete);
    assert!(!out.routes[0].nodes.contains(&lv_cell));

    router.apply_to_board(&mut board, &nets, &out, &rules);
    assert!(!board.tracks.is_empty());
    assert!(board.tracks.iter().all(|t| t.width == rules.hv_track));
}

#[test]
fn pad_entry_stubs_and_orphan_copper_cleanup() {
    let spec = GridSpec::cover(Nm::from_mm(6.0), Nm::from_mm(6.0), Nm::from_mm(1.0), 4).unwrap();
    let mut board = Board::new(spec);
    let n0 = board.add_net("SIG0", NetClassKind::Signal);
    let n1 = board.add_net("SIG1", NetClassKind::Signal);
    let rules = DesignRules::default();

    // Off-grid SMD pad -> emits 1 stub on L0.
    // Off-grid multi-layer drilled pad -> emits 4 stubs (one per layer).
    // Off-grid pad whose stub crosses a nearby foreign pad -> skipped by clearance guard.
    let anchors = vec![
        PadEntryAnchor {
            pos: pt(1.1, 1.0),
            size: (Nm::from_mm(0.4), Nm::from_mm(0.4)),
            layers: vec![LayerId(0)],
            net: Some(n0),
        },
        PadEntryAnchor {
            pos: pt(4.1, 4.0),
            size: (Nm::from_mm(0.5), Nm::from_mm(0.5)),
            layers: vec![LayerId(0), LayerId(1), LayerId(2), LayerId(3)],
            net: Some(n0),
        },
        PadEntryAnchor {
            pos: pt(2.2, 2.0),
            size: (Nm::from_mm(0.4), Nm::from_mm(0.4)),
            layers: vec![LayerId(0)],
            net: Some(n1),
        },
        PadEntryAnchor {
            pos: pt(2.05, 2.0),
            size: (Nm::from_mm(0.4), Nm::from_mm(0.4)),
            layers: vec![LayerId(0)],
            net: None,
        },
    ];
    let added = pad_entry_stubs(&mut board, &anchors, &rules);
    assert_eq!(added, 5);
    assert_eq!(board.tracks.len(), 5);

    // Orphan copper cleanup: anchor only (1, 1) with a netted pad, add a no-net fiducial at (5, 5),
    // and place an orphan track + via at (5, 5). Only the orphan island should be removed.
    board.add_pad(Pad {
        pos: pt(1.0, 1.0),
        layers: vec![LayerId(0)],
        net: Some(n0),
    });
    board.add_pad(Pad {
        pos: pt(5.0, 5.0),
        layers: vec![LayerId(0)],
        net: None,
    });
    board.tracks.push(Track {
        start: pt(1.0, 1.0),
        end: pt(2.0, 1.0),
        width: rules.signal_track,
        layer: LayerId(0),
        net: n0,
    });
    board.tracks.push(Track {
        start: pt(5.0, 5.0),
        end: pt(5.0, 4.0),
        width: rules.signal_track,
        layer: LayerId(0),
        net: n0,
    });
    board.vias.push(Via {
        pos: pt(5.0, 5.0),
        drill: rules.min_via_drill,
        diameter: rules.via_diameter(),
        net: n0,
        from: LayerId(0),
        to: LayerId(3),
        kind: ViaKind::Through,
        filled: false,
    });

    let removed = remove_orphan_copper(&mut board);
    // 4 stubs at (4.1, 4.0) have no netted pad in Board::pads + 1 orphan track at (5, 5) + 1 orphan via = 6
    assert_eq!(removed, 6);
    assert_eq!(board.vias.len(), 0);
    assert!(board.tracks.iter().any(|t| t.start == pt(1.0, 1.0)));
}

#[test]
fn diagonal_dfm_passes_chamfer_traps_and_resolve_via_clearance() {
    let mut board = Board::new(());
    let n0 = board.add_net("SIG0", NetClassKind::Signal);
    let n1 = board.add_net("SIG1", NetClassKind::Signal);
    let rules = DesignRules::default();

    // Acute junction at (1, 0): (0, 0) -> (1, 0) and (1, 0) -> (0, 1) form a 45° trap.
    board.tracks.push(Track {
        start: pt(0.0, 0.0),
        end: pt(1.0, 0.0),
        width: rules.signal_track,
        layer: LayerId(0),
        net: n0,
    });
    board.tracks.push(Track {
        start: pt(1.0, 0.0),
        end: pt(0.0, 1.0),
        width: rules.signal_track,
        layer: LayerId(0),
        net: n0,
    });
    let chamfered = chamfer_diagonal_traps(&mut board);
    assert_eq!(chamfered, 1);
    assert!(
        board
            .tracks
            .iter()
            .all(|t| t.start.x == t.end.x || t.start.y == t.end.y)
    );

    // Reverse track order ([diagonal, axial]) must also detect and chamfer the trap.
    let mut board_rev = Board::new(());
    board_rev.tracks.push(Track {
        start: pt(1.0, 0.0),
        end: pt(0.0, 1.0),
        width: rules.signal_track,
        layer: LayerId(0),
        net: n0,
    });
    board_rev.tracks.push(Track {
        start: pt(0.0, 0.0),
        end: pt(1.0, 0.0),
        width: rules.signal_track,
        layer: LayerId(0),
        net: n0,
    });
    assert_eq!(chamfer_diagonal_traps(&mut board_rev), 1);

    // Diagonal track passing too close to a foreign via -> converted to orthogonal L-shape.
    let mut board2 = Board::new(());
    board2.tracks.push(Track {
        start: pt(0.0, 0.5),
        end: pt(0.5, 1.0),
        width: rules.hv_track,
        layer: LayerId(0),
        net: n0,
    });
    board2.vias.push(Via {
        pos: pt(0.5, 0.5),
        drill: rules.min_via_drill,
        diameter: rules.via_diameter(),
        net: n1,
        from: LayerId(0),
        to: LayerId(3),
        kind: ViaKind::Through,
        filled: false,
    });
    let fixed = resolve_diagonal_via_clearance(&mut board2, rules.min_clearance);
    assert_eq!(fixed, 1);
    assert!(
        board2
            .tracks
            .iter()
            .all(|t| t.start.x == t.end.x || t.start.y == t.end.y)
    );
}
