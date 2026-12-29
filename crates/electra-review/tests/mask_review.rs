//! Integration tests for `electra_review::review_mask` bridging MEMS/quantum GDSII mask DRC
//! into honest `Finding`s and text/JSON/SARIF reports.

use electra_board::fabrication::gdsii::{GdsCell, GdsElement};
use electra_board::geom::Nm;
use electra_board::rules::mask_drc::{EnclosureRule, EtchReleaseRule, MaskDesignRules};
use electra_review::{Basis, Level, Verdict, review_mask};

fn sample_rules() -> MaskDesignRules {
    MaskDesignRules {
        min_widths: vec![(1, Nm(500)), (2, Nm(2_000))],
        min_spaces: vec![(1, Nm(1_000))],
        enclosures: vec![EnclosureRule {
            outer_layer: 10,
            inner_layer: 11,
            min_enclosure: Nm(2_000),
        }],
        etch_release: Some(EtchReleaseRule {
            membrane_layer: 10,
            etch_hole_layer: 12,
            max_undercut: Nm(15_000),
        }),
        min_angle_deg: 45.0,
        airbridge_rules: vec![(20, 2, Nm(1_500))],
    }
}

#[test]
fn review_mask_reports_all_violation_kinds_honestly_across_text_json_and_sarif() {
    let rules = sample_rules();
    let mut bad = GdsCell::new("CMUT_DIE");
    bad.add_rect(1, 0, 0, 0, 300, 5_000); // MinWidth
    bad.add_rect(1, 0, 800, 0, 2_000, 5_000); // MinSpace
    bad.add_rect(10, 0, 0, 0, 40_000, 40_000); // EtchUndercutExceeded (no etch holes)
    bad.add_rect(11, 0, 500, 500, 39_500, 39_500); // MinEnclosure
    bad.elements.push(GdsElement::Boundary {
        layer: 3,
        datatype: 0,
        points: vec![(0, 0), (10_000, 0), (10_000, 5_000), (0, 0)], // AcuteAngle (26.6 deg)
    });
    bad.add_rect(2, 0, 0, 100_000, 20_000, 104_000);
    bad.add_rect(20, 0, 5_000, 104_500, 10_000, 108_000); // AirbridgeClearance

    let report = review_mask(&bad, &rules);
    assert_eq!(report.parts, bad.elements.len());
    assert!(report.findings.len() >= 6);

    for expected_rule in [
        "mask-drc-min-width",
        "mask-drc-min-space",
        "mask-drc-min-enclosure",
        "mask-drc-etch-undercut",
        "mask-drc-acute-angle",
        "mask-drc-airbridge-clearance",
    ] {
        let f = report
            .findings
            .iter()
            .find(|f| f.rule == expected_rule)
            .unwrap_or_else(|| panic!("missing finding for rule {expected_rule}"));
        assert_eq!(f.verdict, Verdict::Found);
        assert!(!f.evidence.is_empty());
        assert!(
            !f.evidence
                .iter()
                .any(|e| matches!(e.basis, Basis::Assumed(_))),
            "Verdict::Found finding must not contain Assumed evidence"
        );
        if expected_rule == "mask-drc-acute-angle" {
            assert_eq!(f.level, Level::Warning);
        } else {
            assert_eq!(f.level, Level::Error);
        }
    }

    // Verify all three report formats render cleanly and reference the mask rules and cell!
    let text = report.to_text();
    let json = report.to_json();
    let sarif = report.to_sarif("cmut_die.gds");
    assert!(text.contains("CMUT_DIE"));
    assert!(text.contains("mask-drc-min-width"));
    assert!(json.contains("\"mask-drc-etch-undercut\""));
    assert!(json.contains("\"rule\""));
    assert!(sarif.contains("\"version\":\"2.1.0\""));
    assert!(sarif.contains("cmut_die.gds"));
    assert!(sarif.contains("\"mask-drc-airbridge-clearance\""));
}

#[test]
fn review_mask_returns_empty_report_for_clean_mems_mask() {
    let rules = sample_rules();
    let mut good = GdsCell::new("CLEAN_MEMS");
    good.add_rect(1, 0, 0, 0, 1_000, 5_000);
    good.add_rect(1, 0, 3_000, 0, 4_000, 5_000);
    good.add_rect(10, 0, 0, 0, 20_000, 20_000);
    good.add_rect(11, 0, 3_000, 3_000, 17_000, 17_000);
    for &hx in &[5_000, 15_000] {
        for &hy in &[5_000, 15_000] {
            good.add_rect(12, 0, hx - 500, hy - 500, hx + 500, hy + 500);
        }
    }

    let report = review_mask(&good, &rules);
    assert!(
        report.findings.is_empty(),
        "expected 0 findings on clean mask, got {:?}",
        report.findings
    );
    assert_eq!(report.parts, good.elements.len());
}

#[test]
fn review_mask_reports_missing_outer_enclosure_without_etch_hole_message() {
    let mut cell = GdsCell::new("NO_OUTER");
    cell.add_rect(11, 0, 1_000, 1_000, 5_000, 5_000);
    let rules = MaskDesignRules {
        enclosures: vec![EnclosureRule {
            outer_layer: 10,
            inner_layer: 11,
            min_enclosure: Nm(2_000),
        }],
        ..Default::default()
    };
    let report = review_mask(&cell, &rules);
    let txt = report.to_text();
    assert!(
        txt.contains("no enclosing outer-layer feature found"),
        "expected missing-outer explanation:\n{txt}"
    );
    assert!(
        !txt.contains("etch holes"),
        "MinEnclosure must not be mislabeled as etch holes:\n{txt}"
    );
}
