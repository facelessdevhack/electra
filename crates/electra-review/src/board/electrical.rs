//! Electrical review findings: LVS, ERC, decoupling, AC coupling, isolation, and physics.

use crate::{Basis, Finding, Level, Measure};
use aequitas::systems::si::units::Millimeter;
use electra_board::verify::decoupling_proximity;

use super::{BoardReviewSubject, ev_count, ev_measure, ev_text, push_finding};

pub(super) fn collect_lvs_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    let lvs = &subject.verification.lvs;
    for (net, islands) in &lvs.opens {
        push_finding(
            out,
            "board-lvs-open",
            Level::Error,
            (Vec::new(), vec![net.clone()]),
            (
                format!("LVS open on net '{net}': pads split across {islands} copper islands."),
                "Complete routing or add vias/zones so all pads of this net form one copper island."
                    .to_owned(),
            ),
            vec![
                ev_count("copper islands", *islands, Basis::Calculated),
                ev_count("expected copper islands", 1, Basis::Limit("LVS")),
            ],
        );
    }
    for (net_a, net_b) in &lvs.shorts {
        push_finding(
            out,
            "board-lvs-short",
            Level::Error,
            (Vec::new(), vec![net_a.clone(), net_b.clone()]),
            (
                format!("LVS short between nets '{net_a}' and '{net_b}'."),
                "Separate touching tracks, pads, vias, or copper pours between these two nets."
                    .to_owned(),
            ),
            vec![
                ev_text(
                    format!("shorted pair: {net_a} <-> {net_b}"),
                    Basis::Calculated,
                ),
                ev_count("allowed shorted pairs", 0, Basis::Limit("LVS")),
            ],
        );
    }
}

pub(super) fn collect_erc_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    let erc = &subject.verification.erc;
    for (refdes, pad_idx) in &erc.unconnected_pads {
        push_finding(
            out,
            "board-erc-unconnected-pad",
            Level::Error,
            (vec![refdes.clone()], Vec::new()),
            (
                format!("ERC unconnected pad on {refdes} pad index {pad_idx}."),
                "Connect the pad to a net or mark the schematic pin as No-Connect (NC).".to_owned(),
            ),
            vec![
                ev_count("pad index", *pad_idx, Basis::Schematic),
                ev_count("allowed unconnected pads", 0, Basis::Limit("ERC")),
            ],
        );
    }
    for net in &erc.floating_nets {
        push_finding(
            out,
            "board-erc-floating-net",
            Level::Error,
            (Vec::new(), vec![net.clone()]),
            (
                format!("ERC floating single-terminal net '{net}'."),
                "Connect at least two component terminals to the net or remove the dangling label."
                    .to_owned(),
            ),
            vec![
                ev_count("connected terminals", 1, Basis::Calculated),
                ev_count("minimum connected terminals", 2, Basis::Limit("ERC")),
            ],
        );
    }
    for (refdes, pad_idx, net) in &erc.power_pin_on_signal {
        push_finding(
            out,
            "board-erc-power-pin-on-signal",
            Level::Error,
            (vec![refdes.clone()], vec![net.clone()]),
            (
                format!(
                    "ERC power pin on {refdes} (pad index {pad_idx}) connected to signal net '{net}'."
                ),
                "Reassign the net class to Power/Ground/HV or fix the schematic pin connection."
                    .to_owned(),
            ),
            vec![
                ev_count("pad index", *pad_idx, Basis::Schematic),
                ev_text(
                    format!("net '{net}' is classified as Signal"),
                    Basis::Calculated,
                ),
                ev_text(
                    "power pins require Power, Ground, or HV net class",
                    Basis::Limit("ERC"),
                ),
            ],
        );
    }
}

pub(super) fn collect_decoupling_findings(
    subject: &BoardReviewSubject<'_>,
    out: &mut Vec<Finding>,
) {
    let report = decoupling_proximity(
        subject.comps,
        subject.lib,
        subject.rules.max_decoupling_cap_distance.length(),
    );
    for (refdes, dist, budget) in report.far_caps {
        let dist_mm = dist.in_unit::<Millimeter>();
        let budget_mm = budget.in_unit::<Millimeter>();
        push_finding(
            out,
            "board-decoupling-proximity",
            Level::Error,
            (vec![refdes.clone()], Vec::new()),
            (
                format!(
                    "Decoupling capacitor {refdes} is {dist_mm:.3} mm from its IC power pin (budget {budget_mm:.3} mm)."
                ),
                "Move the decoupling capacitor closer to the associated IC power pin.".to_owned(),
            ),
            vec![
                ev_text(
                    format!("measured distance: {dist_mm:.3} mm"),
                    Basis::Calculated,
                ),
                ev_text(
                    format!("maximum distance: {budget_mm:.3} mm"),
                    Basis::Limit("DesignRules"),
                ),
            ],
        );
    }
}

pub(super) fn collect_ac_coupling_findings(
    subject: &BoardReviewSubject<'_>,
    out: &mut Vec<Finding>,
) {
    for v in &subject.verification.ac_coupling.violations {
        push_finding(
            out,
            "board-ac-coupling",
            Level::Error,
            (
                Vec::new(),
                vec![v.switching_net.clone(), v.ground_net.clone()],
            ),
            (
                format!(
                    "Parasitic AC coupling from '{}' to '{}' has impedance {} (capacitance {}).",
                    v.switching_net,
                    v.ground_net,
                    Measure::from(v.impedance),
                    Measure::from(v.capacitance),
                ),
                "Increase coplanar trace spacing or shorten parallel overlap with ground copper."
                    .to_owned(),
            ),
            vec![
                ev_measure("parasitic capacitance", v.capacitance, Basis::Calculated),
                ev_measure("coupling impedance", v.impedance, Basis::Calculated),
                ev_text(
                    "impedance below minimum AcCouplingPolicy threshold",
                    Basis::Limit("AcCouplingPolicy"),
                ),
            ],
        );
    }
}

pub(super) fn collect_isolation_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    for v in &subject.verification.isolation.violations {
        let mut parts = Vec::new();
        for item in v.path.iter().skip(1).step_by(2) {
            if !parts.contains(item) {
                parts.push(item.clone());
            }
        }
        push_finding(
            out,
            "board-isolation",
            Level::Error,
            (parts, vec![v.control_net.clone(), v.hv_net.clone()]),
            (
                format!(
                    "Galvanic isolation breach from control net '{}' to HV net '{}' via [{}].",
                    v.control_net,
                    v.hv_net,
                    v.path.join(" -> ")
                ),
                "Insert a galvanic isolator or remove non-barrier conductive coupling paths."
                    .to_owned(),
            ),
            vec![
                ev_text(
                    format!("conductive path: {}", v.path.join(" -> ")),
                    Basis::Calculated,
                ),
                ev_text(
                    "no unisolated path permitted between control and HV domains",
                    Basis::Limit("IsolationPolicy"),
                ),
            ],
        );
    }
}

pub(super) fn collect_physics_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    for check in &subject.verification.physics.checks {
        if check.passes() {
            continue;
        }
        let check = check.readout();
        let measured = match check.unit {
            "frac" => ev_measure(
                format!("measured {}", check.name),
                Measure::share(check.value),
                Basis::Calculated,
            ),
            "count" => ev_measure(
                format!("measured {}", check.name),
                Measure::count(check.value.max(0.0).round() as usize),
                Basis::Calculated,
            ),
            unit => ev_text(
                format!("measured {}: {:.4} {unit}", check.name, check.value),
                Basis::Calculated,
            ),
        };
        let limit = match check.unit {
            "frac" => ev_measure(
                format!("limit {}", check.name),
                Measure::share(check.limit),
                Basis::Limit("Physics validation"),
            ),
            "count" => ev_measure(
                format!("limit {}", check.name),
                Measure::count(check.limit.max(0.0).round() as usize),
                Basis::Limit("Physics validation"),
            ),
            unit => ev_text(
                format!("limit {}: {:.4} {unit}", check.name, check.limit),
                Basis::Limit("Physics validation"),
            ),
        };
        push_finding(
            out,
            "board-physics",
            Level::Error,
            (Vec::new(), Vec::new()),
            (
                format!(
                    "Physics check '{}' failed: {:.4} {} vs limit {:.4} {} (margin {:.4} {}).",
                    check.name,
                    check.value,
                    check.unit,
                    check.limit,
                    check.unit,
                    check.margin,
                    check.unit
                ),
                format!(
                    "Adjust layout, stackup, or trace geometry so '{}' meets its physical budget.",
                    check.name
                ),
            ),
            vec![
                measured,
                limit,
                ev_text(
                    format!("headroom margin: {:.4} {}", check.margin, check.unit),
                    Basis::Calculated,
                ),
            ],
        );
    }
}
