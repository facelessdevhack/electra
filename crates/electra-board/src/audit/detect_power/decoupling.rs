//! Decoupling capacitor placement and dielectric-grade violation detectors.

use crate::board::{Board, NetClassKind};
use crate::geom::MeasuredNm;
use crate::geom::Point;
use crate::place::{Component, DielectricGrade, FootprintDef, Role};
use crate::rules::DesignRules;

pub(crate) fn detect_decoupling_power_layer_violations<S>(
    board: &Board<S>,
    comps: &[Component],
    lib: &[FootprintDef],
) -> (usize, Vec<Point>) {
    let mut count = 0;
    let mut pts = Vec::new();

    for cap in comps {
        if cap.fp >= lib.len() || !matches!(lib[cap.fp].role, Role::Decoupling) {
            continue;
        }
        let Some(ic_idx) = cap.assoc_ic else {
            continue;
        };
        let Some(ic) = comps.get(ic_idx) else {
            continue;
        };
        if ic.fp >= lib.len() {
            continue;
        }
        let ic_fp = &lib[ic.fp];

        for (cap_pos, cap_layers, cap_net) in cap.placed_pads(lib) {
            let Some(cap_net) = cap_net else { continue };
            if !matches!(
                board.class_of(cap_net),
                NetClassKind::Power | NetClassKind::Hv
            ) {
                continue;
            }
            let has_same_layer_ic_power_pin =
                ic_fp.pads.iter().enumerate().any(|(pad_idx, ic_pad)| {
                    ic_pad.power_pin
                        && ic.nets.get(pad_idx).copied().flatten() == Some(cap_net)
                        && ic_pad
                            .layers
                            .iter()
                            .any(|layer| cap_layers.iter().any(|cap_layer| cap_layer == layer))
                });
            if !has_same_layer_ic_power_pin {
                count += 1;
                pts.push(cap_pos);
            }
        }
    }

    (count, pts)
}

/// Decoupling capacitors placed farther than `rules.max_decoupling_cap_distance` from their
/// associated IC power pin.
pub(crate) fn detect_decoupling_cap_distance_violations(
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
) -> (usize, Vec<Point>) {
    let max_dist = rules.max_decoupling_cap_distance.measured();
    let mut count = 0;
    let mut pts = Vec::new();

    for cap in comps {
        if cap.fp >= lib.len() || !matches!(lib[cap.fp].role, Role::Decoupling) {
            continue;
        }
        let Some(ic_idx) = cap.assoc_ic else { continue };
        let Some(ic) = comps.get(ic_idx) else {
            continue;
        };
        if ic.fp >= lib.len() {
            continue;
        }
        let ic_fp = &lib[ic.fp];

        let mut nearest = MeasuredNm::INFINITY;
        for (pad_idx, ic_pad) in ic_fp.pads.iter().enumerate() {
            if !ic_pad.power_pin {
                continue;
            }
            let d = cap.placement.pos.distance(ic.pad_pos(lib, pad_idx));
            if d < nearest {
                nearest = d;
            }
        }
        if nearest < MeasuredNm::INFINITY && nearest > max_dist {
            count += 1;
            pts.push(cap.placement.pos);
        }
    }
    (count, pts)
}

/// Flags decoupling capacitors whose ceramic dielectric grade is worse than
/// `rules.min_decoupling_cap_grade`.
pub(crate) fn detect_cap_dielectric_grade_violations(
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
) -> (usize, Vec<Point>) {
    if rules.min_decoupling_cap_grade == DielectricGrade::Unknown {
        return (0, Vec::new());
    }
    let min_grade = rules.min_decoupling_cap_grade;
    let mut count = 0;
    let mut pts = Vec::new();
    for cap in comps {
        if cap.fp >= lib.len() || !matches!(lib[cap.fp].role, Role::Decoupling) {
            continue;
        }
        let grade = lib[cap.fp].dielectric_grade;
        if !grade.meets_minimum(min_grade) {
            count += 1;
            pts.push(cap.placement.pos);
        }
    }
    (count, pts)
}
