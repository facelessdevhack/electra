//! Verification of Track 3 curved/Euler geometry, active meanders, coupled differential pairs,
//! pure-Rust GDSII v6.0 binary I/O, MEMS/quantum mask DRC, and parametric array floorplanning.
use aequitas::systems::si::quantities::{Angle, Length};
use electra_board::fabrication::gdsii::{
    GdsCell, GdsElement, GdsLibrary, GdsPathType, GdsTransform, decode_ibm_real8, encode_ibm_real8,
};
use electra_board::geom::{CircularArc, EulerBend, Nm, Point};
use electra_board::place::array_floorplan::{ArrayFloorplanSpec, ArrayTopology, floorplan_array};
use electra_board::route::{
    BendStyle, DiffPairRouteSpec, MeanderSpec, polyline_length, route_diff_pair,
    synthesize_cpw_resonator, synthesize_meander,
};
use electra_board::rules::mask_drc::{
    EnclosureRule, EtchReleaseRule, MaskDesignRules, MaskViolationKind, check_mask_drc,
};
use std::f64::consts::{FRAC_PI_2, PI};

#[test]
fn circular_arc_and_euler_bend_preserve_exact_length_curvature_and_chord_error() {
    let r = Nm(100_000); // 100 um
    let arc = CircularArc::tangent_turn(
        Point::new(Nm(0), Nm(0)),
        Angle::from_base(0.0),
        Angle::from_base(FRAC_PI_2),
        r,
    )
    .unwrap();
    let expected_arc_m = FRAC_PI_2 * 100e-6;
    assert!((arc.arc_length().into_base() - expected_arc_m).abs() < 1e-12);
    let arc_pts = arc.tessellate(Nm(50)); // 50 nm sagitta tolerance
    let arc_poly_len = polyline_length(&arc_pts).into_base();
    assert!((arc_poly_len - expected_arc_m).abs() / expected_arc_m < 1e-3);
    assert_eq!(arc.end_point(), Point::new(Nm(100_000), Nm(100_000)));

    // Euler bend: exact length L = 2 R_min * |turn|, zero curvature at entry & exit (G^2),
    // max curvature 1 / R_min at midpoint t = 0.5!
    let euler = EulerBend::new(
        Point::new(Nm(0), Nm(0)),
        Angle::from_base(0.0),
        Angle::from_base(FRAC_PI_2),
        r,
    )
    .unwrap();
    let expected_euler_m = 2.0 * FRAC_PI_2 * 100e-6;
    assert!((euler.arc_length().into_base() - expected_euler_m).abs() < 1e-12);
    assert!(euler.curvature_per_m(0.0).abs() < 1e-12);
    assert!(euler.curvature_per_m(1.0).abs() < 1e-12);
    assert!((euler.curvature_per_m(0.5) - 1.0 / 100e-6).abs() < 1e-6);
    assert!((euler.tangent_angle(1.0).into_base() - FRAC_PI_2).abs() < 1e-12);
    // Symmetric 90-deg Euler bend ends at x == y!
    let ep = euler.end_point();
    assert!(
        (ep.x.0 - ep.y.0).abs() <= 2,
        "expected x == y for 90-deg Euler bend, got {ep:?}"
    );
    let euler_pts = euler.tessellate(Nm(50));
    let euler_poly_len = polyline_length(&euler_pts).into_base();
    assert!(
        (euler_poly_len - expected_euler_m).abs() / expected_euler_m < 1e-3,
        "euler poly len {euler_poly_len} vs exact {expected_euler_m}"
    );
}

#[test]
fn active_meander_cpw_resonator_and_coupled_diff_pair_match_target_lengths() {
    // 1. Active serpentine delay-line with Euler bends hitting 5.0 mm across a 2.0 mm span.
    let meander = synthesize_meander(MeanderSpec {
        start: Point::new(Nm(0), Nm(0)),
        end: Point::new(Nm(2_000_000), Nm(0)),
        target_length: Length::from_base(5.0e-3),
        bend_radius: Nm(50_000),
        max_amplitude: Nm(600_000),
        lead_margin: Nm(100_000),
        bend_style: BendStyle::Euler,
        chord_error: Nm(100),
    })
    .unwrap();
    assert!(meander.lobes >= 2);
    assert!(
        meander.length_error.into_base().abs() < 1e-6,
        "meander length error {} m",
        meander.length_error.into_base()
    );
    assert_eq!(*meander.points.first().unwrap(), Point::new(Nm(0), Nm(0)));
    assert_eq!(
        *meander.points.last().unwrap(),
        Point::new(Nm(2_000_000), Nm(0))
    );

    // 2. Folded 5.0 mm quarter-wave superconducting CPW resonator inside a 1.0 mm box.
    let cpw = synthesize_cpw_resonator(
        Point::new(Nm(0), Nm(0)),
        Length::from_base(5.0e-3),
        Length::from_base(400e-6),
        Nm(1_000_000),
        Nm(50_000),
        BendStyle::Circular,
        Nm(100),
    )
    .unwrap();
    assert!(cpw.lobes >= 4);
    assert!(cpw.length_error.into_base().abs() < 1e-6);

    // 3. Coupled differential pair around a 90-degree bend: inner rail is initially shorter by
    //    2 * (w + s) ~ 400 um; router automatically phase-matches skew down to <= 2 um!
    let pair = route_diff_pair(&DiffPairRouteSpec {
        centerline: vec![
            Point::new(Nm(0), Nm(0)),
            Point::new(Nm(3_000_000), Nm(0)),
            Point::new(Nm(3_000_000), Nm(3_000_000)),
        ],
        trace_width: Nm(100_000),
        pair_gap: Nm(100_000),
        max_skew: Nm(2_000),
        bump_radius: Nm(80_000),
        max_bump_amplitude: Nm(400_000),
        bend_style: BendStyle::Circular,
        chord_error: Nm(100),
    })
    .unwrap();
    assert!(pair.initial_skew.into_base() > 150e-6);
    assert!(pair.phase_matched);
    assert!(
        pair.final_skew.into_base() <= 2.1e-6,
        "final skew {} m",
        pair.final_skew.into_base()
    );
}

#[test]
fn gdsii_binary_ibm_real8_and_hierarchical_round_trip() {
    // Verify exact IBM System/360 64-bit Excess-64 float encoding/decoding!
    for &val in &[
        0.0,
        1.0,
        -1.0,
        1e-3,
        1e-9,
        90.0,
        180.0,
        1.5,
        12345.6789,
        -0.000_000_125,
    ] {
        let enc = encode_ibm_real8(val);
        let dec = decode_ibm_real8(enc);
        if val == 0.0 {
            assert_eq!(dec, 0.0);
        } else {
            assert!(
                (dec - val).abs() / val.abs() < 1e-14,
                "IBM REAL8 round-trip failed for {val}: got {dec}"
            );
        }
    }

    // Build a multi-cell library with BOUNDARY, PATH, SREF, and AREF and round-trip through binary bytes.
    let mut lib = GdsLibrary::new_nm("QUANTUM_MEMS_CHIP");
    let mut unit = GdsCell::new("JJ_CELL");
    unit.add_rect(1, 0, -200, -100, 200, 100);
    unit.add_nm_path(
        2,
        0,
        Nm(10_000),
        GdsPathType::Flush,
        &[Point::new(Nm(0), Nm(0)), Point::new(Nm(50_000), Nm(0))],
    )
    .unwrap();

    let mut top = GdsCell::new("TOP");
    top.elements.push(GdsElement::CellRef {
        cell_name: "JJ_CELL".into(),
        origin: (100_000, 200_000),
        transform: GdsTransform {
            reflect_x: true,
            magnification: 1.0,
            angle_deg: 90.0,
        },
    });
    top.elements.push(GdsElement::ArrayRef {
        cell_name: "JJ_CELL".into(),
        columns: 4,
        rows: 4,
        reference_points: [(0, 0), (400_000, 0), (0, 400_000)],
        transform: GdsTransform::default(),
    });
    lib.cells.push(unit);
    lib.cells.push(top);

    let bytes = lib.to_bytes().unwrap();
    // Must begin with HEADER record (0x0006, 0x0002, 0x0258 = version 600).
    assert_eq!(&bytes[0..6], &[0x00, 0x06, 0x00, 0x02, 0x02, 0x58]);
    let parsed = GdsLibrary::from_bytes(&bytes).unwrap();
    assert_eq!(parsed.name, "QUANTUM_MEMS_CHIP");
    assert!((parsed.dbu_in_user_units - 1e-3).abs() < 1e-15);
    assert!((parsed.dbu_in_meters - 1e-9).abs() < 1e-21);
    assert_eq!(parsed.cells.len(), 2);
    assert_eq!(parsed.cells[0], lib.cells[0]);
    assert_eq!(parsed.cells[1], lib.cells[1]);
}

#[test]
fn mask_drc_detects_mems_and_quantum_violations_and_passes_clean_layout() {
    let rules = MaskDesignRules {
        min_widths: vec![(1, Nm(500)), (2, Nm(2_000))],
        min_spaces: vec![(1, Nm(1_000))],
        enclosures: vec![EnclosureRule {
            outer_layer: 10, // cavity membrane
            inner_layer: 11, // top electrode
            min_enclosure: Nm(2_000),
        }],
        etch_release: Some(EtchReleaseRule {
            membrane_layer: 10,
            etch_hole_layer: 12,
            max_undercut: Nm(15_000),
        }),
        min_angle_deg: 45.0,
        airbridge_rules: vec![(20, 2, Nm(1_500))],
    };

    // Faulty cell triggering all 6 violation kinds!
    let mut bad = GdsCell::new("BAD");
    bad.add_rect(1, 0, 0, 0, 300, 5_000); // MinWidth on layer 1 (300 < 500)
    bad.add_rect(1, 0, 800, 0, 2_000, 5_000); // MinSpace on layer 1 (gap = 500 < 1000)
    bad.add_rect(10, 0, 0, 0, 40_000, 40_000); // Membrane 40x40 um with NO etch holes -> EtchUndercutExceeded
    bad.add_rect(11, 0, 500, 500, 39_500, 39_500); // MinEnclosure (500 < 2000)
    // Sharp triangle with 26.6 deg vertex -> AcuteAngle (< 45 deg)
    bad.elements.push(GdsElement::Boundary {
        layer: 3,
        datatype: 0,
        points: vec![(0, 0), (10_000, 0), (10_000, 5_000), (0, 0)],
    });
    // Airbridge pier too close to layer-2 trace (500 nm < 1500 nm)
    bad.add_rect(2, 0, 0, 100_000, 20_000, 104_000);
    bad.add_rect(20, 0, 5_000, 104_500, 10_000, 108_000);

    let v = check_mask_drc(&bad, &rules);
    for expected in [
        MaskViolationKind::MinWidth,
        MaskViolationKind::MinSpace,
        MaskViolationKind::MinEnclosure,
        MaskViolationKind::EtchUndercutExceeded,
        MaskViolationKind::AcuteAngle,
        MaskViolationKind::AirbridgeClearance,
    ] {
        assert!(
            v.iter().any(|x| x.kind == expected),
            "expected violation {expected:?}, got {v:?}"
        );
    }

    // Clean cell with proper margins and etch holes passes with 0 violations!
    let mut good = GdsCell::new("GOOD");
    good.add_rect(1, 0, 0, 0, 1_000, 5_000);
    good.add_rect(1, 0, 3_000, 0, 4_000, 5_000);
    good.add_rect(10, 0, 0, 0, 20_000, 20_000);
    good.add_rect(11, 0, 3_000, 3_000, 17_000, 17_000);
    // Etch holes on a 10 um pitch covering the 20x20 um membrane (max dist ~7.07 um < 15 um)
    for &hx in &[5_000, 15_000] {
        for &hy in &[5_000, 15_000] {
            good.add_rect(12, 0, hx - 500, hy - 500, hx + 500, hy + 500);
        }
    }
    let clean_v = check_mask_drc(&good, &rules);
    assert!(
        clean_v.is_empty(),
        "expected clean mask DRC, got {clean_v:?}"
    );
}

#[test]
fn parametric_array_floorplanner_topologies_grating_lobe_and_gds_export() {
    let hex = floorplan_array(ArrayFloorplanSpec {
        topology: ArrayTopology::Hexagonal {
            columns: 4,
            rows: 4,
        },
        pitch: Length::from_base(150e-6),
        element_diameter: Length::from_base(100e-6),
        bond_pad_margin: Length::from_base(300e-6),
        wavelength: Some(Length::from_base(250e-6)), // lambda/2 = 125 um < 150 um -> warning!
    })
    .unwrap();
    assert_eq!(hex.elements.len(), 16);
    assert!((hex.min_center_spacing.into_base() - 150e-6).abs() < 1e-6);
    assert!((hex.min_kerf.into_base() - 50e-6).abs() < 1e-6);
    assert!(hex.grating_lobe_warning);

    let spiral = floorplan_array(ArrayFloorplanSpec {
        topology: ArrayTopology::FermatSpiral { count: 32 },
        pitch: Length::from_base(120e-6),
        element_diameter: Length::from_base(60e-6),
        bond_pad_margin: Length::from_base(200e-6),
        wavelength: Some(Length::from_base(500e-6)),
    })
    .unwrap();
    assert_eq!(spiral.elements.len(), 32);
    assert!(!spiral.grating_lobe_warning);

    let gds = hex.to_gdsii("CMUT_4X4", 1, 2, Nm(5_000)).unwrap();
    let bytes = gds.to_bytes().unwrap();
    let rt = GdsLibrary::from_bytes(&bytes).unwrap();
    assert_eq!(rt.cells.len(), 2);
    // 16 SREF + 16 fanout PATHs in ARRAY_TOP!
    assert_eq!(rt.cells[1].elements.len(), 32);
    let _ = PI;
}

#[test]
fn diff_pair_bumps_protrude_outward_without_crossing_and_handle_small_skew() {
    use electra_board::geom::dist_seg_seg;
    // Right turn (inner rail is NEG) AND small skew (< (2*pi - 4)*R) AND large multi-lobe skew:
    for (centerline, bump_r, max_amp) in [
        // Right turn where NEG is shorter by 400 um
        (
            vec![
                Point::new(Nm(0), Nm(0)),
                Point::new(Nm(4_000_000), Nm(0)),
                Point::new(Nm(4_000_000), Nm(-4_000_000)),
            ],
            Nm(80_000),
            Nm(400_000),
        ),
        // Small skew: pair pitch 120 um -> 90-deg skew = 120 um < (2*pi - 4)*100 um = 228 um!
        (
            vec![
                Point::new(Nm(0), Nm(0)),
                Point::new(Nm(4_000_000), Nm(0)),
                Point::new(Nm(4_000_000), Nm(4_000_000)),
            ],
            Nm(100_000),
            Nm(400_000),
        ),
    ] {
        let pair = route_diff_pair(&DiffPairRouteSpec {
            centerline,
            trace_width: Nm(60_000),
            pair_gap: Nm(60_000),
            max_skew: Nm(2_000),
            bump_radius: bump_r,
            max_bump_amplitude: max_amp,
            bend_style: BendStyle::Circular,
            chord_error: Nm(100),
        })
        .expect("diff pair routing must succeed");
        assert!(pair.final_skew.into_base() <= 2.1e-6);
        // Check minimum center-to-center distance between P and N rails >= (width + gap) * 0.95!
        let mut min_dist_m = f64::INFINITY;
        for wp in pair.positive.windows(2) {
            for wn in pair.negative.windows(2) {
                let d = dist_seg_seg(wp[0], wp[1], wn[0], wn[1]).into_base();
                if d < min_dist_m {
                    min_dist_m = d;
                }
            }
        }
        assert!(
            min_dist_m >= 110e-6,
            "diff pair rails crossed or violated clearance: min center-to-center={min_dist_m} m"
        );
    }
}

#[test]
fn mask_drc_handles_circular_membranes_non_bbox_enclosure_and_nested_space() {
    let mut cell = GdsCell::new("CIRCULAR_MEMS");
    // 50 um diameter circular cavity (32-gon) on layer 10 -> true width is 50 um!
    let r = 25_000.0_f64;
    let mut circle = Vec::with_capacity(33);
    for k in 0..=32 {
        let ang = 2.0 * PI * (k as f64 / 32.0);
        circle.push((
            (r * ang.cos()).round() as i32,
            (r * ang.sin()).round() as i32,
        ));
    }
    cell.elements.push(GdsElement::Boundary {
        layer: 10,
        datatype: 0,
        points: circle,
    });
    // Square electrode 40x40 um (half-side 20 um, corner at 28.28 um > 25 um cavity radius!)
    // Same bounding box [-20, 20] is strictly inside [-25, 25] by 5 um, YET corners protrude OUTSIDE!
    cell.add_rect(11, 0, -20_000, -20_000, 20_000, 20_000);

    // Nested overlapping rectangles on layer 1 (inner completely inside outer, 5 um away from edges)
    cell.add_rect(1, 0, 100_000, 0, 140_000, 40_000);
    cell.add_rect(1, 0, 110_000, 10_000, 130_000, 30_000);

    let rules = MaskDesignRules {
        min_widths: vec![(10, Nm(10_000))], // 10 um min width; 50 um circular membrane MUST PASS!
        min_spaces: vec![(1, Nm(2_000))],   // nested overlapping rects MUST FAIL MinSpace!
        enclosures: vec![EnclosureRule {
            outer_layer: 10,
            inner_layer: 11,
            min_enclosure: Nm(2_000), // protruding square corners MUST FAIL MinEnclosure!
        }],
        ..Default::default()
    };
    let v = check_mask_drc(&cell, &rules);
    assert!(
        !v.iter().any(|x| x.kind == MaskViolationKind::MinWidth),
        "50 um circular membrane falsely flagged for MinWidth: {v:?}"
    );
    assert!(
        v.iter().any(|x| x.kind == MaskViolationKind::MinEnclosure),
        "square protruding outside circular cavity missed by MinEnclosure: {v:?}"
    );
    assert!(
        v.iter().any(|x| x.kind == MaskViolationKind::MinSpace),
        "nested overlapping polygons missed by MinSpace: {v:?}"
    );

    // IBM REAL8 underflow edge case: 1e-80 must encode as 0.0, not ~1e-77.
    assert_eq!(decode_ibm_real8(encode_ibm_real8(1e-80)), 0.0);

    // GDSII stream validation: reject unclosed BGNSTR before ENDLIB and degenerate 2-vertex BOUNDARY.
    let mut bad_lib = GdsLibrary::new_nm("BAD_POLY");
    let mut bad_cell = GdsCell::new("C");
    bad_cell.elements.push(GdsElement::Boundary {
        layer: 1,
        datatype: 0,
        points: vec![(0, 0), (10, 0), (0, 0)],
    });
    bad_lib.cells.push(bad_cell);
    assert!(bad_lib.to_bytes().is_err());

    // Manually construct stream with HEADER, BGNSTR, ENDLIB (missing ENDSTR) -> must fail.
    let mut unclosed = Vec::new();
    unclosed.extend_from_slice(&[0x00, 0x06, 0x00, 0x02, 0x02, 0x58]); // HEADER 600
    unclosed.extend_from_slice(&[0x00, 0x04, 0x05, 0x02]); // BGNSTR (empty body)
    unclosed.extend_from_slice(&[0x00, 0x04, 0x04, 0x00]); // ENDLIB without ENDSTR
    assert!(GdsLibrary::from_bytes(&unclosed).is_err());
}
