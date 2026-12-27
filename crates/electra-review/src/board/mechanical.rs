//! Mechanical and manufacturing review findings: assembly, keep-in, and BOM.

use crate::{Basis, Finding, Level};
use aequitas::systems::si::units::Millimeter;

use super::{BoardReviewSubject, ev_count, ev_text, push_finding};

pub(super) fn collect_assembly_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    let asm = &subject.verification.assembly;
    let clearance_mm = subject.rules.assembly_clearance.to_mm();
    for v in &asm.clearance_violations {
        let overlap_mm2 = v.overlap.into_base() * 1.0e6;
        push_finding(
            out,
            "board-assembly-clearance",
            Level::Error,
            (vec![v.first.clone(), v.second.clone()], Vec::new()),
            (
                format!(
                    "Assembly clearance violation between {} and {} (inflated overlap {:.3} mm²).",
                    v.first, v.second, overlap_mm2
                ),
                "Increase component spacing to satisfy rules.assembly_clearance.".to_owned(),
            ),
            vec![
                ev_text(
                    format!("inflated courtyard overlap: {overlap_mm2:.3} mm²"),
                    Basis::Calculated,
                ),
                ev_text(
                    format!("required assembly clearance: {clearance_mm:.3} mm"),
                    Basis::Limit("DesignRules"),
                ),
            ],
        );
    }
    for (fp_name, (mw, mh), (cw, ch)) in &asm.oversized_models {
        let parts: Vec<String> = subject
            .comps
            .iter()
            .filter(|c| c.fp < subject.lib.len() && subject.lib[c.fp].name == *fp_name)
            .map(|c| c.refdes.clone())
            .collect();
        push_finding(
            out,
            "board-assembly-oversized-model",
            Level::Error,
            (parts, Vec::new()),
            (
                format!(
                    "3D model for footprint '{fp_name}' ({:.2}x{:.2} mm) exceeds courtyard ({:.2}x{:.2} mm).",
                    mw.in_unit::<Millimeter>(),
                    mh.in_unit::<Millimeter>(),
                    cw.in_unit::<Millimeter>(),
                    ch.in_unit::<Millimeter>(),
                ),
                "Expand the footprint courtyard to enclose the 3D body envelope.".to_owned(),
            ),
            vec![
                ev_text(
                    format!(
                        "model envelope: {:.3}x{:.3} mm",
                        mw.in_unit::<Millimeter>(),
                        mh.in_unit::<Millimeter>()
                    ),
                    Basis::Calculated,
                ),
                ev_text(
                    format!(
                        "courtyard envelope: {:.3}x{:.3} mm",
                        cw.in_unit::<Millimeter>(),
                        ch.in_unit::<Millimeter>()
                    ),
                    Basis::Limit("Footprint courtyard"),
                ),
            ],
        );
    }
    for v in &asm.side_violations {
        push_finding(
            out,
            "board-assembly-side",
            Level::Error,
            (vec![v.refdes.clone()], Vec::new()),
            (
                format!(
                    "Assembly side violation on {} ({}): {}.",
                    v.refdes, v.footprint, v.reason
                ),
                "Mount SMD and through-hole parts on the top assembly side.".to_owned(),
            ),
            vec![
                ev_text(v.reason.clone(), Basis::Calculated),
                ev_text(
                    "single-sided top assembly policy",
                    Basis::Limit("Assembly policy"),
                ),
            ],
        );
    }
}

pub(super) fn collect_keepin_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    let keepin = &subject.verification.keepin;
    let margin_mm = subject.rules.edge_clearance.to_mm();
    for (refdes, overhang) in &keepin.edge_violations {
        let over_mm = overhang.in_unit::<Millimeter>();
        push_finding(
            out,
            "board-keepin-component",
            Level::Error,
            (vec![refdes.clone()], Vec::new()),
            (
                format!(
                    "Component {refdes} courtyard violates board-edge keep-in by {over_mm:.3} mm."
                ),
                "Move the component inward so its courtyard clears rules.edge_clearance."
                    .to_owned(),
            ),
            vec![
                ev_text(format!("edge overhang: {over_mm:.3} mm"), Basis::Calculated),
                ev_text(
                    format!("edge clearance budget: {margin_mm:.3} mm"),
                    Basis::Limit("DesignRules"),
                ),
            ],
        );
    }
    for (feature, shortfall) in &keepin.copper_edge_violations {
        let short_mm = shortfall.in_unit::<Millimeter>();
        push_finding(
            out,
            "board-keepin-copper",
            Level::Error,
            (Vec::new(), Vec::new()),
            (
                format!("Routed copper {feature} enters board-edge keep-out by {short_mm:.3} mm."),
                "Pull routed tracks and vias inward to satisfy rules.edge_clearance.".to_owned(),
            ),
            vec![
                ev_text(
                    format!("edge clearance shortfall on {feature}: {short_mm:.3} mm"),
                    Basis::Calculated,
                ),
                ev_text(
                    format!("edge clearance budget: {margin_mm:.3} mm"),
                    Basis::Limit("DesignRules"),
                ),
            ],
        );
    }
}

pub(super) fn collect_bom_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    let bom = &subject.verification.bom;
    for refdes in &bom.duplicate_refdes {
        push_finding(
            out,
            "board-bom-duplicate-refdes",
            Level::Error,
            (vec![refdes.clone()], Vec::new()),
            (
                format!("Duplicate reference designator '{refdes}' in component BOM."),
                "Assign unique reference designators to every placed component.".to_owned(),
            ),
            vec![
                ev_text(format!("duplicate refdes: {refdes}"), Basis::Calculated),
                ev_count("allowed instances per refdes", 1, Basis::Limit("BOM")),
            ],
        );
    }
    for refdes in &bom.missing_model {
        push_finding(
            out,
            "board-bom-missing-model",
            Level::Warning,
            (vec![refdes.clone()], Vec::new()),
            (
                format!("Component '{refdes}' footprint has no attached 3D model."),
                "Attach a STEP/WRL 3D model to enable mechanical envelope and assembly verification."
                    .to_owned(),
            ),
            vec![ev_text(
                format!("3D model missing on {refdes}"),
                Basis::Schematic,
            )],
        );
    }
}
