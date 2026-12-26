//! Integration tests for generic `Board<S>` DFM post-processing passes.

use std::collections::BTreeSet;

use electra_board::board::{
    Board, LayerId, NetClassKind, NetId, Pad, Track, Via, ViaKind, ZoneFill,
};
use electra_board::dfm::{
    BoardBounds, PadObstacle, dedup_vias, default_resolve_via, ground_pour, merge_collinear,
    miter_right_angle_corners, plane_distribute_net, quietest_layer, split_track_body_junctions,
    teardrops, trim_dangling_stubs, widen_tracks,
};
use electra_board::geom::{Nm, Point};
use electra_board::rules::contact::{Conductor, check as contact_check};

fn pt(x_mm: f64, y_mm: f64) -> Point {
    Point::new(Nm::from_mm(x_mm), Nm::from_mm(y_mm))
}

fn track(x0: f64, y0: f64, x1: f64, y1: f64, width_mm: f64, layer: u16, net: NetId) -> Track {
    Track {
        start: pt(x0, y0),
        end: pt(x1, y1),
        width: Nm::from_mm(width_mm),
        layer: LayerId(layer),
        net,
    }
}

#[test]
fn merge_collinear_consolidates_runs_and_preserves_diagonals() {
    let mut board = Board::new(());
    let n0 = board.add_net("SIG0", NetClassKind::Signal);
    let n1 = board.add_net("SIG1", NetClassKind::Signal);

    board.tracks = vec![
        // Overlapping & abutting horizontal run on (n0, L0, 0.2 mm) -> merges to [0, 6]
        track(0.0, 0.0, 2.0, 0.0, 0.2, 0, n0),
        track(2.0, 0.0, 4.0, 0.0, 0.2, 0, n0),
        track(3.0, 0.0, 6.0, 0.0, 0.2, 0, n0),
        // Separated horizontal run on same line -> stays separate
        track(8.0, 0.0, 10.0, 0.0, 0.2, 0, n0),
        // Distinct width, layer, and net -> untouched
        track(0.0, 0.0, 2.0, 0.0, 0.4, 0, n0),
        track(0.0, 0.0, 2.0, 0.0, 0.2, 1, n0),
        track(0.0, 0.0, 2.0, 0.0, 0.2, 0, n1),
        // Abutting vertical run on (n0, L0, 0.2 mm) -> merges to [1, 5]
        track(12.0, 1.0, 12.0, 3.0, 0.2, 0, n0),
        track(12.0, 3.0, 12.0, 5.0, 0.2, 0, n0),
        // Diagonal -> untouched
        track(0.0, 1.0, 1.0, 2.0, 0.2, 0, n0),
    ];

    let removed = merge_collinear(&mut board);
    assert_eq!(removed, 3, "two horizontal merges + one vertical merge");
    assert_eq!(board.tracks.len(), 7);
    assert!(board.tracks.iter().any(|t| t.start == pt(0.0, 0.0)
        && t.end == pt(6.0, 0.0)
        && t.net == n0
        && t.layer.0 == 0
        && t.width == Nm::from_mm(0.2)));
    assert!(board.tracks.iter().any(|t| t.start == pt(12.0, 1.0)
        && t.end == pt(12.0, 5.0)
        && t.net == n0
        && t.layer.0 == 0));
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.start == pt(0.0, 1.0) && t.end == pt(1.0, 2.0))
    );
}

#[test]
fn split_track_body_junctions_splits_t_intersections_and_trims_dangling_stubs() {
    let mut board = Board::new(());
    let n0 = board.add_net("SIG0", NetClassKind::Signal);
    let n1 = board.add_net("SIG1", NetClassKind::Signal);

    // Anchor pads for n0 on L0 at (0, 0) and (10, 0); anchor via at (4, 3) spanning L0..L1.
    board.add_pad(Pad {
        pos: pt(0.0, 0.0),
        layers: vec![LayerId(0)],
        net: Some(n0),
    });
    board.add_pad(Pad {
        pos: pt(10.0, 0.0),
        layers: vec![LayerId(0)],
        net: Some(n0),
    });
    // Pad on L0 for n1 — must NOT anchor a track on L1 at the same (x, y).
    board.add_pad(Pad {
        pos: pt(20.0, 0.0),
        layers: vec![LayerId(0)],
        net: Some(n1),
    });
    board.vias.push(Via {
        pos: pt(4.0, 3.0),
        drill: Nm::from_mm(0.2),
        diameter: Nm::from_mm(0.5),
        net: n0,
        from: LayerId(0),
        to: LayerId(1),
        kind: ViaKind::Micro,
        filled: false,
    });

    board.tracks = vec![
        // Body segment hit at interior points (4, 0) and (7, 0)
        track(0.0, 0.0, 10.0, 0.0, 0.2, 0, n0),
        // Stem anchored at via (4, 3)
        track(4.0, 0.0, 4.0, 3.0, 0.2, 0, n0),
        // Multi-segment dangling stub hanging off (7, 0)
        track(7.0, 0.0, 7.0, 2.0, 0.2, 0, n0),
        track(7.0, 2.0, 9.0, 2.0, 0.2, 0, n0),
        // Track on L1 for n1 touching (20, 0) only on wrong layer -> dangling
        track(20.0, 0.0, 22.0, 0.0, 0.2, 1, n1),
    ];

    let splits = split_track_body_junctions(&mut board);
    assert_eq!(splits, 2);
    assert_eq!(board.tracks.len(), 7);

    let trimmed = trim_dangling_stubs(&mut board, Nm::from_mm(0.1));
    assert_eq!(trimmed, 3, "two-segment stub plus cross-layer orphan track");
    assert_eq!(board.tracks.len(), 4);
    assert!(board.tracks.iter().all(|t| t.net == n0));
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.start == pt(4.0, 0.0) && t.end == pt(4.0, 3.0))
    );
}

#[test]
fn dedup_vias_unions_layer_spans_and_preserves_vippo_and_plane_distribution() {
    let mut board = Board::new(());
    let n_sig = board.add_net("SIG", NetClassKind::Signal);
    let n_gnd = board.add_net("GND", NetClassKind::Ground);

    board.vias = vec![
        Via {
            pos: pt(5.0, 5.0),
            drill: Nm::from_mm(0.15),
            diameter: Nm::from_mm(0.30),
            net: n_sig,
            from: LayerId(0),
            to: LayerId(1),
            kind: ViaKind::Micro,
            filled: true,
        },
        Via {
            pos: pt(5.0, 5.0),
            drill: Nm::from_mm(0.20),
            diameter: Nm::from_mm(0.45),
            net: n_sig,
            from: LayerId(0),
            to: LayerId(2),
            kind: ViaKind::Blind,
            filled: false,
        },
        Via {
            pos: pt(8.0, 8.0),
            drill: Nm::from_mm(0.15),
            diameter: Nm::from_mm(0.30),
            net: n_sig,
            from: LayerId(0),
            to: LayerId(1),
            kind: ViaKind::Micro,
            filled: false,
        },
        Via {
            pos: pt(8.0, 8.0),
            drill: Nm::from_mm(0.20),
            diameter: Nm::from_mm(0.45),
            net: n_sig,
            from: LayerId(1),
            to: LayerId(3),
            kind: ViaKind::Blind,
            filled: false,
        },
        // Routed GND via to be removed by plane_distribute_net
        Via {
            pos: pt(2.0, 2.0),
            drill: Nm::from_mm(0.25),
            diameter: Nm::from_mm(0.50),
            net: n_gnd,
            from: LayerId(0),
            to: LayerId(3),
            kind: ViaKind::Through,
            filled: false,
        },
    ];

    let resolver = |lo: LayerId, hi: LayerId| {
        default_resolve_via(lo, hi, 4, Nm::from_mm(0.20), Nm::from_mm(0.45))
    };
    let removed = dedup_vias(&mut board, resolver);
    assert_eq!(removed, 2);
    assert_eq!(board.vias.len(), 3);

    let v5 = board
        .vias
        .iter()
        .find(|v| v.pos == pt(5.0, 5.0))
        .expect("merged via at (5, 5)");
    assert_eq!(
        (v5.from, v5.to, v5.kind, v5.filled),
        (LayerId(0), LayerId(2), ViaKind::Blind, true)
    );

    let v8 = board
        .vias
        .iter()
        .find(|v| v.pos == pt(8.0, 8.0))
        .expect("merged via at (8, 8)");
    assert_eq!(
        (v8.from, v8.to, v8.kind, v8.filled),
        (LayerId(0), LayerId(3), ViaKind::Through, false)
    );

    // Add GND pads on L0 (needs stitch to L1), L1 (already on plane), and L3 (needs stitch to L1).
    board.add_pad(Pad {
        pos: pt(1.0, 1.0),
        layers: vec![LayerId(0)],
        net: Some(n_gnd),
    });
    board.add_pad(Pad {
        pos: pt(3.0, 1.0),
        layers: vec![LayerId(1)],
        net: Some(n_gnd),
    });
    board.add_pad(Pad {
        pos: pt(5.0, 1.0),
        layers: vec![LayerId(3)],
        net: Some(n_gnd),
    });
    board.tracks.push(track(1.0, 1.0, 3.0, 1.0, 0.3, 0, n_gnd));
    board.tracks.push(track(0.0, 5.0, 5.0, 5.0, 0.2, 0, n_sig));

    let (tracks_removed, vias_added) =
        plane_distribute_net(&mut board, n_gnd, &[LayerId(1)], resolver);
    assert_eq!((tracks_removed, vias_added), (1, 2));
    assert_eq!(board.tracks.len(), 1, "signal track must remain untouched");
    assert_eq!(board.tracks[0].net, n_sig);

    let gnd_vias: Vec<&Via> = board.vias.iter().filter(|v| v.net == n_gnd).collect();
    assert_eq!(gnd_vias.len(), 2);
    assert!(gnd_vias.iter().any(|v| v.pos == pt(1.0, 1.0)
        && v.from == LayerId(0)
        && v.to == LayerId(1)
        && v.kind == ViaKind::Micro));
    assert!(gnd_vias.iter().any(|v| v.pos == pt(5.0, 1.0)
        && v.from == LayerId(1)
        && v.to == LayerId(3)
        && v.kind == ViaKind::Blind));
}

#[test]
fn miter_right_angle_corners_inserts_45_degree_chamfer_and_respects_pad_guard() {
    let mut board = Board::new(());
    let n0 = board.add_net("SIG0", NetClassKind::Signal);
    let n_obs = board.add_net("OBS", NetClassKind::Signal);

    // U-turn with corners at (2, 0) and (2, 2); vertical arm (2, 0)->(2, 2) must be shortened at BOTH ends.
    board.tracks = vec![
        track(0.0, 0.0, 2.0, 0.0, 0.2, 0, n0),
        track(2.0, 0.0, 2.0, 2.0, 0.2, 0, n0),
        track(2.0, 2.0, 4.0, 2.0, 0.2, 0, n0),
        // T-junction at (10, 0) -> must NOT be mitered
        track(8.0, 0.0, 10.0, 0.0, 0.2, 0, n0),
        track(10.0, 0.0, 12.0, 0.0, 0.2, 0, n0),
        track(10.0, 0.0, 10.0, 2.0, 0.2, 0, n0),
        // Guarded corner at (20, 0): foreign pad sits close to the proposed diagonal
        track(18.0, 0.0, 20.0, 0.0, 0.2, 0, n0),
        track(20.0, 0.0, 20.0, 2.0, 0.2, 0, n0),
    ];

    let obstacles = [PadObstacle {
        pos: pt(19.7, 0.3),
        radius: Nm::from_mm(0.25),
        net: Some(n_obs),
    }];
    let min_clearance = Nm::from_mm(0.15);
    let mitered =
        miter_right_angle_corners(&mut board, Nm::from_mm(0.25), &obstacles, min_clearance);
    assert_eq!(
        mitered, 2,
        "only the two unblocked U-turn corners should miter"
    );
    assert_eq!(board.tracks.len(), 10);

    // Middle vertical arm shortened at both ends from [0, 2] to [0.25, 1.75].
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.start == pt(2.0, 0.25) && t.end == pt(2.0, 1.75))
    );
    // Guarded corner stayed intact.
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.start == pt(18.0, 0.0) && t.end == pt(20.0, 0.0))
    );
    // Check DRC cleanliness on the mitered U-turn (plus distant obstacle pad).
    let mut items: Vec<Conductor> = board
        .tracks
        .iter()
        .take(3)
        .map(|t| Conductor {
            net: t.net,
            axis: [t.start, t.end],
            width: t.width,
            layers: [t.layer.0, t.layer.0],
            terminal: false,
            drill: None,
        })
        .collect();
    for t in board.tracks.iter().skip(8) {
        items.push(Conductor {
            net: t.net,
            axis: [t.start, t.end],
            width: t.width,
            layers: [t.layer.0, t.layer.0],
            terminal: false,
            drill: None,
        });
    }
    items.push(Conductor {
        net: n_obs,
        axis: [obstacles[0].pos; 2],
        width: Nm(obstacles[0].radius.0 * 2),
        layers: [0, 0],
        terminal: true,
        drill: None,
    });
    let mut findings = Vec::new();
    contact_check(&items, min_clearance, Nm(0), Nm(0), &BTreeSet::new(), |f| {
        findings.push(f)
    })
    .unwrap();
    assert!(findings.is_empty(), "unexpected DRC findings: {findings:?}");
}

#[test]
fn teardrops_and_copper_passes_widen_select_quietest_and_pour_ground() {
    let mut board = Board::new(());
    let n_pwr = board.add_net("PWR", NetClassKind::Power);
    let n_sig = board.add_net("SIG", NetClassKind::Signal);
    let n_gnd = board.add_net("GND", NetClassKind::Ground);

    let bounds = BoardBounds {
        min: pt(0.0, 0.0),
        max: pt(20.0, 15.0),
    };

    // Via spanning L0..L1 for n_pwr at (2, 5); TH pad for n_pwr at (8, 5); SMD pad for n_sig at (2, 6.2).
    board.vias.push(Via {
        pos: pt(2.0, 5.0),
        drill: Nm::from_mm(0.2),
        diameter: Nm::from_mm(0.5),
        net: n_pwr,
        from: LayerId(0),
        to: LayerId(1),
        kind: ViaKind::Micro,
        filled: false,
    });
    board.add_pad(Pad {
        pos: pt(8.0, 5.0),
        layers: vec![LayerId(0), LayerId(1), LayerId(2), LayerId(3)],
        net: Some(n_pwr),
    });
    board.add_pad(Pad {
        pos: pt(2.0, 6.2),
        layers: vec![LayerId(0)],
        net: Some(n_sig),
    });
    // Non-collinear ground pads for outer-layer convex hull pour.
    for (x, y) in [(1.0, 1.0), (19.0, 1.0), (10.0, 14.0)] {
        board.add_pad(Pad {
            pos: pt(x, y),
            layers: vec![LayerId(0)],
            net: Some(n_gnd),
        });
    }

    board.tracks = vec![
        // PWR track on L0 between via (2,5) and TH pad (8,5) — 1.2 mm from foreign SMD pad at (2,6.2)
        track(2.0, 5.0, 8.0, 5.0, 0.2, 0, n_pwr),
        // SIG track on L2 (outside via span, inside TH pad span, inside board edge clearance)
        track(2.0, 10.0, 5.0, 10.0, 0.2, 2, n_sig),
        // PWR track on L2 touching TH pad at (8,5) -> gets teardrop from TH pad, NOT from via
        track(8.0, 5.0, 12.0, 5.0, 0.2, 2, n_pwr),
        // Narrow PWR track on L3 (far from obstacles)
        track(1.0, 1.0, 2.0, 1.0, 0.2, 3, n_pwr),
    ];

    // Quietest layer on 4-layer stack: L1 has 0 routed length.
    assert_eq!(quietest_layer(&board, 4), LayerId(1));

    // Widen PWR to 2.0 mm before emitting teardrop zones (since widen_tracks skips nets owning a Zone).
    // Track 0 sits 1.2 mm from SIG pad at (2, 6.2) => max_half = 1.2 - 0.3 - 0.2 = 0.7 mm => width 1.4 mm.
    // Track 3 sits 1.0 mm from bottom edge => max_half = 1.0 - 0.5 = 0.5 mm => width 1.0 mm.
    let min_clr = Nm::from_mm(0.2);
    let widened = widen_tracks(
        &mut board,
        bounds,
        |n| {
            if n == n_pwr {
                Nm::from_mm(2.0)
            } else {
                Nm::from_mm(0.2)
            }
        },
        min_clr,
        Nm::from_mm(0.5),
        Nm::from_mm(0.3),
    );
    assert_eq!(widened, 3);
    assert_eq!(board.tracks[0].width, Nm::from_mm(1.4));
    assert_eq!(board.tracks[3].width, Nm::from_mm(1.0));
    assert_eq!(
        board.tracks[1].width,
        Nm::from_mm(0.2),
        "SIG track must not change"
    );

    // Teardrops: via reinforces L0 track (1), TH pad reinforces L0 and L2 tracks (2) -> total 3.
    let td = teardrops(&mut board, Nm::from_mm(0.1), Nm::from_mm(0.4));
    assert_eq!(td, 3);
    assert!(
        board
            .zones
            .iter()
            .all(|z| z.fill == ZoneFill::Solid && z.polygon.len() == 4)
    );

    // Verify widen_tracks skips nets that already own a Zone (e.g. teardrop or plane-backed nets).
    assert_eq!(
        widen_tracks(
            &mut board,
            bounds,
            |_| Nm::from_mm(3.0),
            min_clr,
            Nm::from_mm(0.5),
            Nm::from_mm(0.3),
        ),
        1,
        "only non-zoned SIG track should widen now"
    );
    assert_eq!(board.tracks[0].width, Nm::from_mm(1.4));

    // Verify widened track 0 stays DRC-clean against the foreign SIG pad at (2, 6.2).
    let items = [
        Conductor {
            net: board.tracks[0].net,
            axis: [board.tracks[0].start, board.tracks[0].end],
            width: board.tracks[0].width,
            layers: [0, 0],
            terminal: false,
            drill: None,
        },
        Conductor {
            net: n_sig,
            axis: [pt(2.0, 6.2); 2],
            width: Nm::from_mm(0.6),
            layers: [0, 0],
            terminal: true,
            drill: None,
        },
    ];
    let mut findings = Vec::new();
    contact_check(&items, min_clr, Nm(0), Nm(0), &BTreeSet::new(), |f| {
        findings.push(f)
    })
    .unwrap();
    assert!(
        findings.is_empty(),
        "widened track violated clearance: {findings:?}"
    );

    // Ground pour: inner layer gets full inset rect; outer layer gets inflated hull clamped to inset.
    let zones_before = board.zones.len();
    assert!(ground_pour(
        &mut board,
        bounds,
        4,
        n_gnd,
        Nm::from_mm(1.0),
        Nm::from_mm(3.0),
        LayerId(1),
    ));
    let inner = &board.zones[zones_before];
    assert_eq!(inner.fill, ZoneFill::ThermalRelief);
    assert_eq!(
        inner.polygon,
        vec![pt(1.0, 1.0), pt(19.0, 1.0), pt(19.0, 14.0), pt(1.0, 14.0)]
    );

    assert!(ground_pour(
        &mut board,
        bounds,
        4,
        n_gnd,
        Nm::from_mm(1.0),
        Nm::from_mm(3.0),
        LayerId(0),
    ));
    let outer = &board.zones[zones_before + 1];
    assert_eq!(outer.fill, ZoneFill::ThermalRelief);
    assert_eq!(outer.polygon.len(), 3);
    assert!(outer.polygon.iter().all(|p| {
        p.x >= Nm::from_mm(1.0)
            && p.x <= Nm::from_mm(19.0)
            && p.y >= Nm::from_mm(1.0)
            && p.y <= Nm::from_mm(14.0)
    }));

    // Empty inset rectangle refuses to emit a zone.
    assert!(!ground_pour(
        &mut board,
        bounds,
        4,
        n_gnd,
        Nm::from_mm(10.0),
        Nm::from_mm(1.0),
        LayerId(1),
    ));
}
