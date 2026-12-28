//! DRC rule findings derived from board and field-coupled fault reports.

use crate::{Basis, Finding, Level};
use electra_board::audit::FaultReport;

use super::{BoardReviewSubject, ev_count, ev_measure, ev_text, push_finding};

pub(super) fn collect_drc_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    let drc: &FaultReport = &subject.verification.drc;
    let rules = subject.rules;

    let hard_checks: &[(&'static str, usize, &str, &str)] = &[
        (
            "board-drc-clearance",
            drc.clearance_violations,
            "copper-to-copper clearance violations",
            "Increase spacing between different-net copper features to meet min_clearance.",
        ),
        (
            "board-drc-via-adjacency",
            drc.via_adjacency,
            "via drill adjacency violations",
            "Spread different-net vias apart to hold annular-ring drill clearance.",
        ),
        (
            "board-drc-acid-traps",
            drc.acid_traps,
            "acute-angle (< 90°) acid-trap junctions",
            "Chamfer or re-route acute junctions into obtuse or orthogonal bends.",
        ),
        (
            "board-drc-dangling",
            drc.dangling,
            "dangling track endpoints",
            "Remove stub segments or terminate tracks on a pad or via.",
        ),
        (
            "board-drc-sharp-bends",
            drc.sharp_bends,
            "sharp (<= 90°) track bends",
            "Miter 90° corners into 45° segments.",
        ),
        (
            "board-drc-track-crossing",
            drc.track_crossing_violations,
            "same-layer different-net track crossings",
            "Re-route one of the crossing nets onto another layer with a via.",
        ),
        (
            "board-drc-hole-clearance",
            drc.hole_clearance_violations,
            "via hole-to-copper clearance violations",
            "Increase clearance between via barrels and foreign-net tracks.",
        ),
        (
            "board-drc-serpentine-spacing",
            drc.serpentine_spacing_violations,
            "serpentine 4W self-spacing violations",
            "Widen serpentine meander pitch to at least 4x trace width.",
        ),
        (
            "board-drc-serpentine-length",
            drc.serpentine_length_violations,
            "serpentine short-segment (< 1.5W) violations",
            "Lengthen serpentine jog segments to at least 1.5x trace width.",
        ),
        (
            "board-drc-serpentine-compensation-distance",
            drc.serpentine_compensation_distance_violations,
            "serpentine compensation distance violations",
            "Move length-tuning meanders closer to the mismatch bend root.",
        ),
        (
            "board-drc-via-spacing",
            drc.via_spacing_violations,
            "different-net via pad outer spacing violations",
            "Increase via-to-via spacing to meet min_via_to_via_spacing.",
        ),
        (
            "board-drc-plane-hotspot-via-spacing",
            drc.plane_hotspot_via_spacing_violations,
            "same-net non-ground via spacing plane-hotspot violations",
            "Space same-net signal/power vias to preserve contiguous plane copper.",
        ),
        (
            "board-drc-diff-pair",
            drc.diff_pair_violations,
            "differential-pair corridor obstructions",
            "Keep foreign pads, vias, and bodies clear of differential-pair corridors.",
        ),
        (
            "board-drc-diff-pair-layer-mismatch",
            drc.diff_pair_layer_mismatch_violations,
            "differential-pair P/N layer mismatch violations",
            "Route P and N members of each differential pair on matching layer sets.",
        ),
        (
            "board-drc-diff-pair-interface-layer-mismatch",
            drc.diff_pair_interface_layer_mismatch_violations,
            "differential-pair interface layer mismatch violations",
            "Align copper layer sets across all pairs in the same interface.",
        ),
        (
            "board-drc-diff-pair-interface-via-count-mismatch",
            drc.diff_pair_interface_via_count_mismatch_violations,
            "differential-pair interface via-count mismatch violations",
            "Match total via transitions across pairs within the same interface.",
        ),
        (
            "board-drc-diff-pair-via-count",
            drc.diff_pair_via_count_violations,
            "differential-pair P/N via-count mismatch violations",
            "Match P and N via transition counts within each differential pair.",
        ),
        (
            "board-drc-diff-pair-length-mismatch",
            drc.diff_pair_length_mismatch_violations,
            "differential-pair P/N length mismatch violations",
            "Tune differential-pair P/N lengths within diff_pair_length_tolerance.",
        ),
        (
            "board-drc-diff-pair-segment-length-mismatch",
            drc.diff_pair_segment_length_mismatch_violations,
            "differential-pair via-delimited segment length mismatch violations",
            "Match per-segment P/N lengths between via transitions.",
        ),
        (
            "board-drc-parallel-bus-skew",
            drc.parallel_bus_length_mismatch_violations,
            "parallel-bus group length skew violations",
            "Length-match parallel-bus nets within parallel_bus_length_tolerance.",
        ),
        (
            "board-drc-diff-pair-spacing-variation",
            drc.diff_pair_spacing_variation_violations,
            "differential-pair spacing variation violations",
            "Maintain uniform P/N trace spacing along coupled differential runs.",
        ),
        (
            "board-drc-diff-pair-via-symmetry",
            drc.diff_pair_via_symmetry_violations,
            "differential-pair via station symmetry violations",
            "Place P and N layer-transition vias symmetrically along the pair axis.",
        ),
        (
            "board-drc-diff-pair-coupling-cap-symmetry",
            drc.diff_pair_coupling_cap_symmetry_violations,
            "differential-pair coupling capacitor symmetry violations",
            "Place P and N AC-coupling capacitors at matching longitudinal stations.",
        ),
        (
            "board-drc-diff-pair-coupling-cap-package",
            drc.diff_pair_coupling_cap_package_violations,
            "differential-pair coupling capacitor package size violations",
            "Use smaller-package AC-coupling capacitors within diff_pair_coupling_cap_max_courtyard.",
        ),
        (
            "board-drc-diff-pair-stitching-cap-symmetry",
            drc.diff_pair_stitching_cap_symmetry_violations,
            "differential-pair stitching capacitor symmetry violations",
            "Place P and N reference stitching capacitors symmetrically.",
        ),
        (
            "board-drc-diff-pair-pad-entry-mismatch",
            drc.diff_pair_pad_entry_mismatch_violations,
            "differential-pair pad-entry breakout mismatch violations",
            "Symmetrize P and N pad-entry breakout lengths.",
        ),
        (
            "board-drc-diff-pair-pad-entry-length",
            drc.diff_pair_pad_entry_length_violations,
            "differential-pair pad-entry uncoupled length violations",
            "Shorten uncoupled pad-entry breakouts below diff_pair_pad_entry_max_length.",
        ),
        (
            "board-drc-diff-pair-keepout",
            drc.diff_pair_keepout_violations,
            "differential-pair keepout corridor intrusions",
            "Route unrelated signals outside the differential-pair keepout corridor.",
        ),
        (
            "board-drc-high-speed-edge",
            drc.high_speed_edge_violations,
            "high-speed trace board-edge clearance violations",
            "Pull high-speed traces inward to meet high_speed_edge_clearance.",
        ),
        (
            "board-drc-high-speed-component-edge",
            drc.high_speed_component_edge_violations,
            "high-speed IC board-edge clearance violations",
            "Move high-speed ICs inward to satisfy high_speed_component_edge_clearance.",
        ),
        (
            "board-drc-high-speed-termination",
            drc.high_speed_termination_placement_violations,
            "high-speed termination placement violations",
            "Move termination resistors closer to the active IC pads they terminate.",
        ),
        (
            "board-drc-high-speed-parallel-spacing",
            drc.high_speed_parallel_spacing_violations,
            "high-speed parallel trace spacing violations",
            "Increase spacing between parallel high-speed runs to reduce crosstalk.",
        ),
        (
            "board-drc-high-speed-adjacent-layer-parallel",
            drc.high_speed_adjacent_layer_parallel_violations,
            "adjacent-layer broadside parallel high-speed violations",
            "Offset parallel high-speed traces on adjacent copper layers.",
        ),
        (
            "board-drc-reference-plane-margin",
            drc.reference_plane_margin_violations,
            "high-speed 3W reference-plane boundary margin violations",
            "Keep high-speed traces at least 3W inside their reference plane pour.",
        ),
        (
            "board-drc-reference-plane-absence",
            drc.reference_plane_absence_violations,
            "high-speed missing adjacent reference-plane violations",
            "Provide an uninterrupted ground or power reference plane on an adjacent layer.",
        ),
        (
            "board-drc-inner-dual-ground-reference",
            drc.inner_layer_dual_ground_reference_violations,
            "inner-layer high-speed dual ground-plane reference violations",
            "Bound inner-layer high-speed traces with ground planes on both adjacent layers.",
        ),
        (
            "board-drc-power-reference-stitching-cap",
            drc.power_reference_stitching_cap_violations,
            "power-plane reference missing stitching capacitor violations",
            "Add ground-to-power stitching capacitors near power-referenced signal transitions.",
        ),
        (
            "board-drc-reference-plane-intrusion",
            drc.reference_plane_intrusion_violations,
            "non-plane signal trace intrusion into reference-plane zone",
            "Route non-plane signal traces outside reference-plane pour zones.",
        ),
        (
            "board-drc-ground-plane-fragmentation",
            drc.ground_plane_fragmentation_violations,
            "fragmented ground reference-plane islands",
            "Bridge fragmented ground plane islands or stitch them with ground vias.",
        ),
        (
            "board-drc-split-domain-reference",
            drc.split_domain_reference_violations,
            "analog/digital split-domain reference violations",
            "Route analog and digital signals strictly over their own return domain.",
        ),
        (
            "board-drc-mixed-domain-shared-reference",
            drc.mixed_domain_shared_reference_violations,
            "mixed analog/digital shared ground reference overlap violations",
            "Separate analog and digital return paths onto distinct domain zones.",
        ),
        (
            "board-drc-virtual-split-crossing",
            drc.virtual_split_crossing_violations,
            "virtual split-domain boundary crossing violations",
            "Avoid crossing the virtual analog/digital split boundary with high-speed traces.",
        ),
        (
            "board-drc-high-speed-stub",
            drc.high_speed_stub_violations,
            "high-speed T-junction stub violations",
            "Re-route branched high-speed nets as daisy-chain topologies.",
        ),
        (
            "board-drc-high-speed-transition-ground-via",
            drc.high_speed_transition_ground_via_violations,
            "high-speed layer-transition missing ground return via violations",
            "Place ground return vias adjacent to every high-speed signal layer transition.",
        ),
        (
            "board-drc-diff-pair-transition-ground-via-symmetry",
            drc.diff_pair_transition_ground_via_symmetry_violations,
            "differential-pair return ground-via symmetry violations",
            "Place transition ground return vias symmetrically about P and N signal vias.",
        ),
        (
            "board-drc-high-speed-terminal-ground-via",
            drc.high_speed_terminal_ground_via_violations,
            "high-speed terminal pad missing local ground return violations",
            "Add ground return vias near high-speed driver and receiver pads.",
        ),
        (
            "board-drc-high-speed-via-pad-proximity",
            drc.high_speed_via_pad_proximity_violations,
            "high-speed signal via pad-proximity violations",
            "Move high-speed vias closer to same-net pads or adjust routing topology.",
        ),
        (
            "board-drc-high-speed-via-diameter",
            drc.high_speed_via_diameter_violations,
            "high-speed via outer-diameter rule violations",
            "Resize high-speed vias to match the configured via diameter rule.",
        ),
        (
            "board-drc-blind-buried-via-drill",
            drc.blind_buried_via_drill_violations,
            "blind/buried via drill fabrication limit violations",
            "Keep blind and buried via drills within max_blind_buried_via_drill.",
        ),
        (
            "board-drc-microvia-aspect",
            drc.microvia_aspect_violations,
            "HDI micro-via aspect-ratio violations",
            "Widen microvia drill or reduce build-up dielectric thickness within max_microvia_ar.",
        ),
        (
            "board-drc-decoupling-ground-via",
            drc.decoupling_ground_via_violations,
            "decoupling capacitor ground pad missing nearby ground via",
            "Place a ground via within decoupling_ground_via_distance of each bypass cap ground pad.",
        ),
        (
            "board-drc-decoupling-power-layer",
            drc.decoupling_power_layer_violations,
            "decoupling capacitor power layer reachability violations",
            "Route decoupling power connections on a layer shared with the IC power pin.",
        ),
        (
            "board-drc-active-ic-power-plane",
            drc.active_ic_power_plane_violations,
            "active IC power/ground pad missing internal plane underneath",
            "Extend internal power/ground planes beneath active IC power and ground pads.",
        ),
        (
            "board-drc-high-speed-via-stub",
            drc.high_speed_via_stub_violations,
            "high-speed via stub-length violations",
            "Use back-drilling or HDI blind/micro vias to eliminate unused via stubs.",
        ),
        (
            "board-drc-unfilled-via-in-pad",
            drc.unfilled_via_in_pad_violations,
            "unfilled via-in-pad solder-wicking violations",
            "Mark via-in-pad features as filled+capped (VIPPO) or move vias off SMD pads.",
        ),
        (
            "board-drc-surge-suppressor-via",
            drc.surge_suppressor_via_violations,
            "surge-suppressor clamp-path via inductance violations",
            "Route the connector-to-TVS clamp path on a single layer without intermediate vias.",
        ),
        (
            "board-drc-split-plane-crossings",
            drc.split_plane_crossings,
            "high-speed split-plane crossing violations",
            "Re-route traces over a continuous reference plane or place a stitching capacitor.",
        ),
        (
            "board-drc-transmission-line-length",
            drc.transmission_line_length_violations,
            "high-speed/clock trace length exceeding λ/10 transmission-line threshold",
            "Controlled-impedance route and terminate traces exceeding λ/10.",
        ),
        (
            "board-drc-decoupling-cap-distance",
            drc.decoupling_cap_distance_violations,
            "decoupling capacitor IC proximity violations",
            "Move decoupling capacitors within max_decoupling_cap_distance of IC power pins.",
        ),
        (
            "board-drc-ground-via-stitching",
            drc.ground_via_stitching_violations,
            "high-speed ground-via stitching spacing violations",
            "Add ground stitching vias along high-speed traces within max_ground_via_stitching_spacing.",
        ),
        (
            "board-drc-high-speed-via-return-count",
            drc.high_speed_via_return_count_violations,
            "high-speed transition insufficient ground return-via count",
            "Add ground return vias near signal transitions to meet min_signal_via_return_count.",
        ),
        (
            "board-drc-cap-dielectric-grade",
            drc.cap_dielectric_grade_violations,
            "decoupling capacitor dielectric-grade violations",
            "Replace Z5U/Y5V capacitors with X7R or C0G parts meeting min_decoupling_cap_grade.",
        ),
        (
            "board-drc-through-hole-high-speed",
            drc.through_hole_high_speed_violations,
            "through-hole package on high-speed/decoupling path",
            "Substitute surface-mount packages to reduce lead inductance.",
        ),
    ];

    for &(rule, count, label, advice) in hard_checks {
        if count == 0 {
            continue;
        }
        let mut evidence = vec![
            ev_count("measured violations", count, Basis::Calculated),
            ev_count("allowed violations", 0, Basis::Limit("DesignRules DRC")),
        ];
        if rule == "board-drc-diff-pair-length-mismatch"
            && drc.diff_pair_total_length_mismatch.into_base() > 0.0
        {
            evidence.push(ev_text(
                format!(
                    "aggregate length mismatch: {:.3} mm",
                    drc.diff_pair_total_length_mismatch
                        .in_unit::<aequitas::systems::si::units::Millimeter>()
                ),
                Basis::Calculated,
            ));
        }
        push_finding(
            out,
            rule,
            Level::Error,
            (Vec::new(), Vec::new()),
            (format!("DRC found {count} {label}."), advice.to_owned()),
            evidence,
        );
    }

    // Field-coupled DRC checks (from ElectraFieldAudit / FaultReport)
    if drc.antenna_impedance_violations > 0 {
        push_finding(
            out,
            "board-drc-antenna-impedance",
            Level::Error,
            (Vec::new(), Vec::new()),
            (
                format!(
                    "Field-coupled DRC found {} antenna trace impedance mismatch violation(s).",
                    drc.antenna_impedance_violations
                ),
                "Adjust antenna trace width or dielectric height to match rules.antenna_impedance."
                    .to_owned(),
            ),
            vec![
                ev_count(
                    "antenna impedance violations",
                    drc.antenna_impedance_violations,
                    Basis::Calculated,
                ),
                ev_measure(
                    "target antenna impedance",
                    rules.antenna_impedance,
                    Basis::Limit("DesignRules"),
                ),
                ev_measure(
                    "allowed impedance tolerance",
                    rules.antenna_impedance_tolerance,
                    Basis::Limit("DesignRules"),
                ),
            ],
        );
    }

    if drc.decoupling_loop_area_violations > 0 {
        push_finding(
            out,
            "board-drc-decoupling-loop-area",
            Level::Error,
            (Vec::new(), Vec::new()),
            (
                format!(
                    "Field-coupled DRC found {} decoupling commutation loop area violation(s).",
                    drc.decoupling_loop_area_violations
                ),
                "Move decoupling capacitors closer to IC power/ground pin pairs to shrink loop area."
                    .to_owned(),
            ),
            vec![
                ev_count(
                    "loop area violations",
                    drc.decoupling_loop_area_violations,
                    Basis::Calculated,
                ),
                ev_text(
                    format!(
                        "maximum loop area: {:.3} mm²",
                        rules.max_decoupling_loop_area.into_base() * 1.0e6
                    ),
                    Basis::Limit("DesignRules"),
                ),
            ],
        );
    }

    if drc.charge_reservoir_violations > 0 {
        push_finding(
            out,
            "board-drc-charge-reservoir",
            Level::Error,
            (Vec::new(), Vec::new()),
            (
                format!(
                    "Field-coupled DRC found {} IC charge-reservoir shortfall(s).",
                    drc.charge_reservoir_violations
                ),
                "Increase associated decoupling capacitance so C*dV/dt meets IC switching current I_dd."
                    .to_owned(),
            ),
            vec![
                ev_count(
                    "charge reservoir shortfalls",
                    drc.charge_reservoir_violations,
                    Basis::Calculated,
                ),
                ev_measure(
                    "switching voltage droop dV",
                    rules.ic_switching_dv,
                    Basis::Limit("DesignRules"),
                ),
                ev_measure(
                    "switching rise time dt",
                    rules.ic_switching_risetime,
                    Basis::Limit("DesignRules"),
                ),
            ],
        );
    }

    // Soft DRC risk indicators
    let soft_checks: &[(&'static str, usize, &str, &str)] = &[
        (
            "board-drc-flightline-crossings",
            drc.crossings,
            "net flight-line crossings",
            "Swap component orientations or placements to reduce rat's-nest crossings.",
        ),
        (
            "board-drc-near-shorts",
            drc.near_shorts,
            "near-short clearance margin risks",
            "Widen spacing where different-net copper approaches the soft risk margin.",
        ),
        (
            "board-drc-crosstalk",
            drc.crosstalk,
            "parallel-adjacent crosstalk-prone track pairs",
            "Increase spacing or add ground shielding between parallel victim/aggressor traces.",
        ),
    ];

    for &(rule, count, label, advice) in soft_checks {
        if count == 0 {
            continue;
        }
        push_finding(
            out,
            rule,
            Level::Warning,
            (Vec::new(), Vec::new()),
            (format!("DRC noted {count} {label}."), advice.to_owned()),
            vec![
                ev_count("observed count", count, Basis::Calculated),
                ev_count("target count", 0, Basis::Limit("DFM advisory")),
            ],
        );
    }

    if drc.isolation_violations > 0 && subject.verification.isolation.violations.is_empty() {
        push_finding(
            out,
            "board-drc-isolation",
            Level::Error,
            (Vec::new(), Vec::new()),
            (
                format!(
                    "DRC reported {} galvanic isolation violation(s).",
                    drc.isolation_violations
                ),
                "Enforce galvanic barrier separation between HV and LV control domains.".to_owned(),
            ),
            vec![
                ev_count(
                    "isolation violations",
                    drc.isolation_violations,
                    Basis::Calculated,
                ),
                ev_count("allowed violations", 0, Basis::Limit("IsolationPolicy")),
            ],
        );
    }

    if drc.ac_coupling_violations > 0 && subject.verification.ac_coupling.violations.is_empty() {
        push_finding(
            out,
            "board-drc-ac-coupling",
            Level::Error,
            (Vec::new(), Vec::new()),
            (
                format!(
                    "DRC reported {} parasitic AC coupling violation(s).",
                    drc.ac_coupling_violations
                ),
                "Increase coplanar spacing between switching traces and adjacent ground tracks."
                    .to_owned(),
            ),
            vec![
                ev_count(
                    "AC coupling violations",
                    drc.ac_coupling_violations,
                    Basis::Calculated,
                ),
                ev_count("allowed violations", 0, Basis::Limit("AcCouplingPolicy")),
            ],
        );
    }
}
