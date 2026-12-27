//! Unified board and schematic design review.
//!
//! Maps the verification results from `electra-board` and `electra-board-field`—and optionally
//! an [`ExtractedSchematic`]—into [`Finding`] and [`Report`] values compatible with JSON, SARIF,
//! and text reporting.

use crate::{Basis, Evidence, Finding, Level, Measure, Report, Verdict};
use aequitas::systems::si::units::Millimeter;
use electra_board::audit::FaultReport;
use electra_board::board::{Board, NetClassKind, NetId};
use electra_board::geom::GridSpec;
use electra_board::place::{Component, FootprintDef};
use electra_board::rules::DesignRules;
use electra_board::verify::decoupling_proximity;
use electra_board_field::verify::Verification;
use electra_schematic::kicad::{ExtractedPin, ExtractedSchematic, PinType};
use std::collections::{BTreeMap, BTreeSet};

/// Inputs required to review a routed PCB alongside its verification results and optional
/// source schematic.
#[derive(Debug, Clone)]
pub struct BoardReviewSubject<'a> {
    /// Routed PCB copper, netlist, and grid specification.
    pub board: &'a Board<GridSpec>,
    /// Placed component instances on the board.
    pub comps: &'a [Component],
    /// Footprint library indexed by [`Component::fp`].
    pub lib: &'a [FootprintDef],
    /// Manufacturing and electrical design rules applied to the board.
    pub rules: &'a DesignRules,
    /// Aggregated verification result across DRC, LVS, ERC, assembly, keep-in, BOM, isolation,
    /// AC coupling, and whole-design physics checks.
    pub verification: &'a Verification,
    /// Optional extracted KiCad schematic for schematic-vs-board cross-checking.
    pub schematic: Option<&'a ExtractedSchematic>,
}

impl Report {
    /// Render this report as human-readable text.
    #[must_use]
    pub fn to_text(&self) -> String {
        let mut out = Vec::new();
        let _ = self.write_text(&mut out);
        String::from_utf8(out).unwrap_or_default()
    }

    /// Render this report as JSON with values in SI units.
    #[must_use]
    pub fn to_json(&self) -> String {
        let mut out = Vec::new();
        let _ = self.write_json(&mut out);
        String::from_utf8(out).unwrap_or_default()
    }

    /// Render this report as SARIF 2.1.0 referencing `file`.
    #[must_use]
    pub fn to_sarif(&self, file: &str) -> String {
        let mut out = Vec::new();
        let _ = self.write_sarif(file, &mut out);
        String::from_utf8(out).unwrap_or_default()
    }
}

/// Review a board and its full [`Verification`] (plus optional [`ExtractedSchematic`]) and
/// emit structured [`Finding`] entries in a [`Report`].
#[must_use]
pub fn review_board(subject: &BoardReviewSubject<'_>) -> Report {
    let mut findings = Vec::new();

    collect_drc_findings(subject, &mut findings);
    collect_lvs_findings(subject, &mut findings);
    collect_erc_findings(subject, &mut findings);
    collect_assembly_findings(subject, &mut findings);
    collect_keepin_findings(subject, &mut findings);
    collect_decoupling_findings(subject, &mut findings);
    collect_ac_coupling_findings(subject, &mut findings);
    collect_isolation_findings(subject, &mut findings);
    collect_bom_findings(subject, &mut findings);
    collect_physics_findings(subject, &mut findings);

    if let Some(schematic) = subject.schematic {
        collect_schematic_cross_check(subject, schematic, &mut findings);
    }

    for finding in &findings {
        debug_assert!(finding.honest(), "{finding:?}");
    }

    Report {
        findings,
        accepted: Vec::new(),
        unknown_nets: Vec::new(),
        unknown_parts: Vec::new(),
        parts: subject.comps.len(),
        nets: subject.board.nets.len(),
    }
}

fn push_finding(
    out: &mut Vec<Finding>,
    rule: &'static str,
    level: Level,
    scope: (Vec<String>, Vec<String>),
    copy: (String, String),
    evidence: Vec<Evidence>,
) {
    out.push(Finding {
        rule,
        level,
        verdict: Verdict::Found,
        parts: scope.0,
        nets: scope.1,
        message: copy.0,
        advice: copy.1,
        evidence,
        gains: Vec::new(),
    });
}

fn ev_count(what: impl Into<String>, count: usize, basis: Basis) -> Evidence {
    Evidence {
        what: what.into(),
        value: Some(Measure::count(count)),
        basis,
    }
}

fn ev_text(what: impl Into<String>, basis: Basis) -> Evidence {
    Evidence {
        what: what.into(),
        value: None,
        basis,
    }
}

fn ev_measure(what: impl Into<String>, value: impl Into<Measure>, basis: Basis) -> Evidence {
    Evidence {
        what: what.into(),
        value: Some(value.into()),
        basis,
    }
}

fn collect_drc_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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
            && drc.diff_pair_total_length_mismatch_mm > 0.0
        {
            evidence.push(ev_text(
                format!(
                    "aggregate length mismatch: {:.3} mm",
                    drc.diff_pair_total_length_mismatch_mm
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

fn collect_lvs_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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

fn collect_erc_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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

fn collect_assembly_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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

fn collect_keepin_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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

fn collect_decoupling_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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

fn collect_ac_coupling_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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

fn collect_isolation_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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

fn collect_bom_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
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

fn collect_physics_findings(subject: &BoardReviewSubject<'_>, out: &mut Vec<Finding>) {
    for check in &subject.verification.physics.checks {
        if check.pass {
            continue;
        }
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

struct SchPart<'a> {
    dnp: bool,
    footprint: Option<&'a str>,
    pins: Vec<&'a ExtractedPin>,
}

fn collect_schematic_cross_check(
    subject: &BoardReviewSubject<'_>,
    schematic: &ExtractedSchematic,
    out: &mut Vec<Finding>,
) {
    let mut sch_parts: BTreeMap<&str, SchPart<'_>> = BTreeMap::new();
    for sym in &schematic.symbols {
        if sym.power || !sym.on_board || sym.reference.starts_with('#') {
            continue;
        }
        let fp = sym
            .properties
            .get("Footprint")
            .map(String::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty());
        let entry = sch_parts
            .entry(sym.reference.as_str())
            .or_insert_with(|| SchPart {
                dnp: sym.dnp,
                footprint: fp,
                pins: Vec::new(),
            });
        entry.dnp &= sym.dnp;
        if entry.footprint.is_none() {
            entry.footprint = fp;
        }
        entry.pins.extend(sym.pins.iter());
    }

    let mut board_parts: BTreeMap<&str, &Component> = BTreeMap::new();
    for comp in subject.comps {
        board_parts.entry(comp.refdes.as_str()).or_insert(comp);
    }

    let mut sch_net_pin_counts: BTreeMap<&str, usize> = BTreeMap::new();
    for net in &schematic.nets {
        sch_net_pin_counts.insert(net.name.as_str(), net.pins.len());
    }

    for (&refdes, sch) in &sch_parts {
        let Some(&comp) = board_parts.get(refdes) else {
            let level = if sch.dnp {
                Level::Warning
            } else {
                Level::Error
            };
            push_finding(
                out,
                "board-sch-missing-component",
                level,
                (vec![refdes.to_owned()], Vec::new()),
                (
                    format!("Schematic component '{refdes}' is missing from the board placement."),
                    "Update the PCB from schematic or mark the symbol as excluded from board."
                        .to_owned(),
                ),
                vec![
                    ev_text(
                        format!("present in schematic (dnp={})", sch.dnp),
                        Basis::Schematic,
                    ),
                    ev_text("absent from board component list", Basis::Calculated),
                ],
            );
            continue;
        };

        if comp.fp < subject.lib.len() {
            let fp = &subject.lib[comp.fp];
            if let Some(sch_fp) = sch.footprint {
                let sch_short = sch_fp.rsplit(':').next().unwrap_or(sch_fp);
                let brd_short = fp.name.rsplit(':').next().unwrap_or(fp.name.as_str());
                if !sch_short.eq_ignore_ascii_case(brd_short) {
                    push_finding(
                        out,
                        "board-sch-footprint-mismatch",
                        Level::Warning,
                        (vec![refdes.to_owned()], Vec::new()),
                        (
                            format!(
                                "Footprint mismatch on '{refdes}': schematic specifies '{sch_fp}', board uses '{}'.",
                                fp.name
                            ),
                            "Synchronize the schematic Footprint property and board library entry."
                                .to_owned(),
                        ),
                        vec![
                            ev_text(format!("schematic footprint: {sch_fp}"), Basis::Schematic),
                            ev_text(format!("board footprint: {}", fp.name), Basis::Calculated),
                        ],
                    );
                }
            }

            let mut checked_pins = BTreeSet::new();
            for pin in &sch.pins {
                if !checked_pins.insert(pin.number.as_str()) {
                    continue;
                }
                let pad_idx = if !fp.pad_names.is_empty() {
                    fp.pad_names.iter().position(|n| n == &pin.number)
                } else {
                    pin.number
                        .parse::<usize>()
                        .ok()
                        .and_then(|n| n.checked_sub(1))
                        .filter(|&i| i < fp.pads.len())
                };
                let Some(idx) = pad_idx else {
                    push_finding(
                        out,
                        "board-sch-missing-pad",
                        Level::Error,
                        (vec![refdes.to_owned()], vec![pin.net.clone()]),
                        (
                            format!(
                                "Schematic pin '{}' on '{refdes}' has no matching pad on footprint '{}'.",
                                pin.number, fp.name
                            ),
                            "Verify symbol pin numbers against the PCB footprint pad names."
                                .to_owned(),
                        ),
                        vec![
                            ev_text(format!("schematic pin: {}", pin.number), Basis::Schematic),
                            ev_text(format!("board footprint: {}", fp.name), Basis::Calculated),
                        ],
                    );
                    continue;
                };

                let board_net_id = comp.nets.get(idx).copied().flatten();
                let sch_pin_count = sch_net_pin_counts
                    .get(pin.net.as_str())
                    .copied()
                    .unwrap_or(0);
                let sch_connected = pin.kind != PinType::NoConnect && sch_pin_count >= 2;

                match board_net_id {
                    None => {
                        if sch_connected {
                            push_finding(
                                out,
                                "board-sch-net-mismatch",
                                Level::Error,
                                (vec![refdes.to_owned()], vec![pin.net.clone()]),
                                (
                                    format!(
                                        "Pin '{}' of '{refdes}' is on schematic net '{}' but unconnected on board.",
                                        pin.number, pin.net
                                    ),
                                    "Assign the matching net to this component pad on the board."
                                        .to_owned(),
                                ),
                                vec![
                                    ev_text(
                                        format!("schematic net: {}", pin.net),
                                        Basis::Schematic,
                                    ),
                                    ev_text("board pad: unconnected", Basis::Calculated),
                                ],
                            );
                        }
                    }
                    Some(nid) => {
                        if pin.kind == PinType::NoConnect {
                            let b_name = board_net_name(subject.board, nid);
                            push_finding(
                                out,
                                "board-sch-net-mismatch",
                                Level::Error,
                                (vec![refdes.to_owned()], vec![b_name.to_owned()]),
                                (
                                    format!(
                                        "Pin '{}' of '{refdes}' is No-Connect in schematic but wired to '{b_name}' on board.",
                                        pin.number
                                    ),
                                    "Remove the net assignment from the No-Connect pad on the board."
                                        .to_owned(),
                                ),
                                vec![
                                    ev_text("schematic pin type: no_connect", Basis::Schematic),
                                    ev_text(format!("board net: {b_name}"), Basis::Calculated),
                                ],
                            );
                        } else if !nets_equivalent(subject.board, nid, &pin.net) {
                            let b_name = board_net_name(subject.board, nid);
                            push_finding(
                                out,
                                "board-sch-net-mismatch",
                                Level::Error,
                                (
                                    vec![refdes.to_owned()],
                                    vec![pin.net.clone(), b_name.to_owned()],
                                ),
                                (
                                    format!(
                                        "Net mismatch on '{refdes}' pin '{}': schematic has '{}', board has '{b_name}'.",
                                        pin.number, pin.net
                                    ),
                                    "Re-import netlist connectivity from the schematic to the board."
                                        .to_owned(),
                                ),
                                vec![
                                    ev_text(
                                        format!("schematic net: {}", pin.net),
                                        Basis::Schematic,
                                    ),
                                    ev_text(format!("board net: {b_name}"), Basis::Calculated),
                                ],
                            );
                        }
                    }
                }
            }
        }
    }

    for &refdes in board_parts.keys() {
        if !sch_parts.contains_key(refdes) {
            push_finding(
                out,
                "board-sch-extra-component",
                Level::Warning,
                (vec![refdes.to_owned()], Vec::new()),
                (
                    format!("Board component '{refdes}' is not present in the schematic."),
                    "Add the component to the schematic or remove the stray part from the board."
                        .to_owned(),
                ),
                vec![
                    ev_text(format!("placed on board: {refdes}"), Basis::Calculated),
                    ev_text("absent from schematic", Basis::Schematic),
                ],
            );
        }
    }

    for net in &schematic.nets {
        if net.pins.len() < 2 {
            continue;
        }
        let present_on_board = subject
            .board
            .nets
            .iter()
            .any(|bn| nets_equivalent(subject.board, bn.id, &net.name));
        if !present_on_board {
            push_finding(
                out,
                "board-sch-missing-net",
                Level::Error,
                (Vec::new(), vec![net.name.clone()]),
                (
                    format!(
                        "Multi-pin schematic net '{}' ({} pins) is absent from the board netlist.",
                        net.name,
                        net.pins.len()
                    ),
                    "Ensure all schematic nets are imported into the board netlist.".to_owned(),
                ),
                vec![
                    ev_count("schematic pins on net", net.pins.len(), Basis::Schematic),
                    ev_text("net absent from board", Basis::Calculated),
                ],
            );
        }
    }
}

fn board_net_name(board: &Board<GridSpec>, id: NetId) -> &str {
    board
        .nets
        .get(id.0 as usize)
        .map_or("", |n| n.name.as_str())
}

fn nets_equivalent(board: &Board<GridSpec>, board_net: NetId, sch_net: &str) -> bool {
    let Some(net) = board.nets.get(board_net.0 as usize) else {
        return false;
    };
    if sch_net == "0" {
        return net.name == "0"
            || net.name.eq_ignore_ascii_case("gnd")
            || net.class == NetClassKind::Ground;
    }
    net.name.trim_start_matches('/') == sch_net.trim_start_matches('/')
}
