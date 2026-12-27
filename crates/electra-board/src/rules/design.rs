//! Manufacturing and high-voltage design rules.
//!
//! These are the *manufacturing best practices* the engine routes to satisfy: a fabricator's
//! minimum track/clearance/annular-ring capability, plus the high-voltage **creepage** rule that
//! keeps HV copper away from low-voltage features. The router consumes them through
//! [`crate::cost::PhysicsCost`], which turns the creepage distance into a spatial gradient rather
//! than a post-route DRC check.

use aequitas::systems::si::{
    quantities::{
        Area, Dimensionless, ElectricPotential, ElectricalImpedance, Frequency, Length, Time,
    },
    units::Millimeter,
};

use crate::board::{LayerId, NetClassKind, Via, ViaKind};
use crate::dfm::ResolvedVia;
use crate::geom::Nm;

/// Via-construction technology the board is built with — the dominant cost/manufacturability lever
/// after layer count.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ViaPolicy {
    /// **Standard** stackup: every routed via is a single mechanically-drilled **through-hole**
    /// (F.Cu→B.Cu), the cheapest process. A via-in-pad escape is a filled+capped through-hole
    /// (VIPPO). This is the default — an ordinary 4-layer board.
    #[default]
    ThroughHole,
    /// **HDI** stackup: sequential build-up with laser micro-vias on the outer layer pairs and
    /// mechanical blind/buried vias in the core. The router's actual layer spans are honoured and
    /// classified, so dense (fine-pitch BGA) escapes route on fewer layers — at higher per-via cost.
    Hdi,
}

/// Ceramic capacitor dielectric material grade.
///
/// Each grade has materially different capacitance stability over temperature, voltage, and
/// frequency. The default [`DielectricGrade::Unknown`] leaves the check vacuous so existing
/// footprints without a grade assigned are never falsely flagged — add a grade only when the
/// datasheet is known.
///
/// Ordering (best→worst): `Cog > X7r > Z5u > Y5v`. `Unknown` is neutral (vacuous).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DielectricGrade {
    /// Unknown or unspecified; check is vacuous for this component.
    #[default]
    Unknown,
    /// **COG (NP0)** — ±30 ppm/°C, flat vs. frequency and voltage; best grade.
    Cog,
    /// **X7R** — ±15 % over −55 °C … +125 °C; acceptable mid-grade for bypass.
    X7r,
    /// **Z5U** — +22 %/−56 % over +10 °C … +85 °C; variable, lower quality.
    Z5u,
    /// **Y5V** — +22 %/−82 % over −30 °C … +85 °C; worst grade; avoid for high-speed.
    Y5v,
}

impl DielectricGrade {
    /// `true` if this grade meets or exceeds `min_required`.
    ///
    /// `Unknown` is always accepted (no grade information → vacuous pass). The ordering is
    /// `Cog (4) ≥ X7r (3) ≥ Z5u (2) ≥ Y5v (1)`; `Unknown` (0) bypasses the check.
    #[must_use]
    pub fn meets_minimum(self, min_required: Self) -> bool {
        if self == Self::Unknown || min_required == Self::Unknown {
            return true;
        }
        self.rank() >= min_required.rank()
    }

    fn rank(self) -> u8 {
        match self {
            Self::Unknown => 0,
            Self::Y5v => 1,
            Self::Z5u => 2,
            Self::X7r => 3,
            Self::Cog => 4,
        }
    }
}

/// A fabricator capability / design-rule profile. Defaults follow common 4-layer process floors;
/// per-class track and clearance are selected by [`NetClassKind`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DesignRules {
    /// Via-construction technology (through-hole vs HDI) — governs how routed vias are built/classified.
    pub via_policy: ViaPolicy,
    /// Smallest manufacturable track width.
    pub min_track: Nm,
    /// Smallest copper-to-copper clearance between different nets.
    pub min_clearance: Nm,
    /// Smallest via drill (hole) diameter.
    pub min_via_drill: Nm,
    /// Smallest annular ring (radial copper around a via hole).
    pub min_annular: Nm,
    /// **HDI micro-via** laser-drill diameter (build-up via between adjacent layers). Smaller than a
    /// mechanical drill; the aspect ratio (dielectric thickness / drill) is capped (`max_microvia_ar`).
    pub microvia_drill: Nm,
    /// Micro-via annular ring (laser vias hold a tighter ring than mechanical).
    pub microvia_annular: Nm,
    /// Maximum micro-via aspect ratio (layer-pair dielectric thickness ÷ drill) a laser process holds
    /// (≈ 0.75–1.0 typical); a manufacturability gate for HDI build-up vias.
    pub max_microvia_ar: f64,
    /// Maximum drill diameter for blind and buried vias (150 µm / 6 mil IPC floor).
    pub max_blind_buried_via_drill: Nm,
    /// Default signal track width.
    pub signal_track: Nm,
    /// Default high-voltage track width.
    pub hv_track: Nm,
    /// Default power track width.
    pub power_track: Nm,
    /// Minimum copper-to-board-edge clearance. Copper inside this margin risks exposure at the
    /// routed/V-scored outline and is a fab reject.
    pub edge_clearance: Nm,
    /// Minimum component-courtyard spacing for assembly, inspection, rework, and 3D package
    /// envelope clearance. Independent of copper-to-copper clearance.
    pub assembly_clearance: Nm,
    /// Minimum space between the outer boundaries of two vias to avoid plane hot spots.
    pub min_via_to_via_spacing: Nm,
    /// Minimum board edge clearance for high-speed switching tracks.
    pub high_speed_edge_clearance: Nm,
    /// Minimum board-edge clearance for active ICs carrying high-speed nets.
    pub high_speed_component_edge_clearance: Nm,
    /// Maximum distance from a high-speed termination resistor pad to an active IC pad on the same
    /// high-speed net.
    pub high_speed_termination_distance: Nm,
    /// Minimum reference-plane copper margin on each side of a high-speed trace, expressed as a
    /// multiplier of that trace's routed width (3W rule maps to `3.0`).
    pub high_speed_reference_plane_margin_widths: f64,
    /// Maximum distance from a high-speed layer-transition via to a ground transition via.
    pub high_speed_transition_ground_via_distance: Nm,
    /// Maximum distance from a high-speed source/sink pad to local ground copper.
    pub high_speed_terminal_ground_via_distance: Nm,
    /// Maximum distance from a high-speed signal via to a same-net pad.
    pub high_speed_via_pad_distance: Nm,
    /// Maximum distance from a decoupling capacitor's ground pad to a ground via.
    pub decoupling_ground_via_distance: Nm,
    /// Maximum commutation-loop area for an associated decoupling capacitor.
    pub max_decoupling_loop_area: Area,
    /// Maximum distance from a signal entry/exit point to a capacitor tying a power-plane reference
    /// back to ground.
    pub power_reference_stitching_cap_distance: Nm,
    /// Maximum distance from a split-plane crossing point to a stitching capacitor.
    pub split_plane_stitching_cap_distance: Nm,
    /// Maximum unused physical via span beyond the layers actually used by a high-speed signal.
    pub high_speed_max_via_stub_layers: u16,
    /// Maximum routed length mismatch between differential-pair members.
    pub diff_pair_length_tolerance: Nm,
    /// Maximum routed length mismatch for each via-delimited differential-pair segment.
    pub diff_pair_segment_length_tolerance: Nm,
    /// Maximum routed length skew across indexed high-speed parallel-bus nets.
    pub parallel_bus_length_tolerance: Nm,
    /// Maximum distance from a serpentine length-compensation run to the local bend/mismatch point.
    pub serpentine_compensation_bend_distance: Nm,
    /// Maximum variation in center-to-center spacing across routed parallel differential-pair
    /// segments.
    pub diff_pair_spacing_tolerance: Nm,
    /// Maximum station mismatch between P-side and N-side differential-pair vias, measured along
    /// the pair routing axis.
    pub diff_pair_via_symmetry_tolerance: Nm,
    /// Maximum station mismatch between the P-side and N-side AC-coupling capacitors of a
    /// differential pair, measured along the pair's routed axis.
    pub diff_pair_coupling_cap_symmetry_tolerance: Nm,
    /// Maximum package courtyard dimension for a differential-pair AC-coupling capacitor.
    pub diff_pair_coupling_cap_max_courtyard: Nm,
    /// Maximum mismatch between P-side and N-side differential-pair pad-entry distances.
    pub diff_pair_pad_entry_tolerance: Nm,
    /// Maximum absolute uncoupled pad-entry length for each member of a differential pair.
    pub diff_pair_pad_entry_max_length: Nm,
    /// Minimum keepout from a differential pair to unrelated signal copper.
    pub diff_pair_signal_keepout: Nm,
    /// Minimum keepout from a clock differential pair to unrelated signal copper.
    pub diff_pair_clock_keepout: Nm,
    /// Minimum spacing between adjacent differential pairs, expressed as a multiplier of the wider
    /// trace width.
    pub diff_pair_pair_spacing_widths: f64,
    /// Minimum spacing between unrelated high-speed parallel traces, expressed as a multiplier of
    /// the wider trace.
    pub high_speed_parallel_spacing_widths: f64,
    /// Minimum edge-to-edge spacing when an unrelated parallel high-speed run involves a clock-like
    /// net.
    pub high_speed_clock_parallel_keepout: Nm,
    /// Preferred soft spacing from existing high-speed copper, expressed as a multiplier of the
    /// existing trace width.
    pub high_speed_preferred_parallel_spacing_widths: f64,
    /// Minimum parallel overlap length before the high-speed spacing rule is counted as a coupled
    /// run.
    pub high_speed_parallel_coupling_length: Nm,
    /// Whether 45° (diagonal) routing moves are enabled on this board.
    pub diagonal_routing: bool,
    /// Build-up dielectric thickness for HDI laser-drilled micro-vias.
    pub build_up_thickness: Length,
    /// Board-uniform rail voltage excursion during an active IC's switching edge (`dV` in `C·dV/dt`).
    pub ic_switching_dv: ElectricPotential,
    /// Board-uniform switching-edge rise time for an active IC's power-pin step (`dt` in `C·dV/dt`).
    pub ic_switching_risetime: Time,
    /// Characteristic signal frequency used for the λ/10 transmission-line length check.
    /// Zero makes the check vacuous.
    pub high_speed_frequency: Frequency,
    /// Relative permittivity of the board dielectric (e.g., FR4 ≈ 4.5, Rogers RO4003 ≈ 3.55).
    pub dielectric_er: Dimensionless,
    /// Prepreg/core thickness of the signal layer above its adjacent reference plane.
    pub dielectric_height: Length,
    /// Maximum Euclidean distance from a decoupling capacitor to its associated IC power pin.
    pub max_decoupling_cap_distance: Nm,
    /// Target characteristic impedance for antenna-connected traces. Zero makes the check vacuous.
    pub antenna_impedance: ElectricalImpedance,
    /// Tolerance around [`Self::antenna_impedance`] before a trace is flagged.
    pub antenna_impedance_tolerance: ElectricalImpedance,
    /// Maximum distance from any point along a high-speed/clock trace to the nearest ground via.
    /// `Nm(0)` makes the check vacuous.
    pub max_ground_via_stitching_spacing: Nm,
    /// Minimum number of ground transition vias required within
    /// [`Self::high_speed_transition_ground_via_distance`] of each high-speed layer-transition via.
    /// `0` makes the check vacuous.
    pub min_signal_via_return_count: usize,
    /// Minimum acceptable dielectric grade for decoupling capacitors.
    pub min_decoupling_cap_grade: DielectricGrade,
}

impl DesignRules {
    /// Canonical 4-layer process floor: 0.15 mm track, 0.13 mm clearance/annular, 0.2 mm via drill.
    #[must_use]
    pub fn default_four_layer() -> Self {
        DesignRules {
            via_policy: ViaPolicy::ThroughHole,
            min_track: Nm::from_mm(0.15),
            min_clearance: Nm::from_mm(0.13),
            min_via_drill: Nm::from_mm(0.2),
            min_annular: Nm::from_mm(0.13),
            microvia_drill: Nm::from_mm(0.1),
            microvia_annular: Nm::from_mm(0.075),
            max_microvia_ar: 1.0,
            max_blind_buried_via_drill: Nm::from_mm(0.15),
            signal_track: Nm::from_mm(0.15),
            hv_track: Nm::from_mm(0.25),
            power_track: Nm::from_mm(0.25),
            edge_clearance: Nm::from_mm(0.5),
            assembly_clearance: Nm::from_mm(2.0),
            min_via_to_via_spacing: Nm::from_mm(0.381), // 15 mils
            high_speed_edge_clearance: Nm::from_mm(1.0),
            high_speed_component_edge_clearance: Nm::from_mm(3.0),
            high_speed_termination_distance: Nm::from_mm(2.0),
            high_speed_reference_plane_margin_widths: 3.0,
            high_speed_transition_ground_via_distance: Nm::from_mm(2.0),
            high_speed_terminal_ground_via_distance: Nm::from_mm(2.0),
            high_speed_via_pad_distance: Nm::from_mm(2.0),
            decoupling_ground_via_distance: Nm::from_mm(1.0),
            max_decoupling_loop_area: Area::from_base(10.0e-6),
            power_reference_stitching_cap_distance: Nm::from_mm(2.0),
            split_plane_stitching_cap_distance: Nm::from_mm(2.0),
            high_speed_max_via_stub_layers: 0,
            diff_pair_length_tolerance: Nm::from_mm(0.5),
            diff_pair_segment_length_tolerance: Nm::from_mm(0.5),
            parallel_bus_length_tolerance: Nm::from_mm(2.0),
            serpentine_compensation_bend_distance: Nm::from_mm(15.0),
            diff_pair_spacing_tolerance: Nm::from_mm(0.25),
            diff_pair_via_symmetry_tolerance: Nm::from_mm(0.5),
            diff_pair_coupling_cap_symmetry_tolerance: Nm::from_mm(0.5),
            diff_pair_coupling_cap_max_courtyard: Nm::from_mm(1.7),
            diff_pair_pad_entry_tolerance: Nm::from_mm(0.5),
            diff_pair_pad_entry_max_length: Nm::from_mm(2.0),
            diff_pair_signal_keepout: Nm::from_mm(0.762),
            diff_pair_clock_keepout: Nm::from_mm(1.27),
            diff_pair_pair_spacing_widths: 5.0,
            high_speed_parallel_spacing_widths: 3.0,
            high_speed_clock_parallel_keepout: Nm::from_mm(1.27),
            high_speed_preferred_parallel_spacing_widths: 5.0,
            high_speed_parallel_coupling_length: Nm::from_mm(5.0),
            diagonal_routing: true,
            build_up_thickness: Length::from_unit::<Millimeter>(0.1),
            ic_switching_dv: ElectricPotential::from_base(3.3),
            ic_switching_risetime: Time::from_base(5e-9),
            high_speed_frequency: Frequency::from_base(1.0e8),
            dielectric_er: Dimensionless::from_base(4.5),
            dielectric_height: Length::from_unit::<Millimeter>(0.2),
            max_decoupling_cap_distance: Nm::from_mm(3.0),
            antenna_impedance: ElectricalImpedance::from_base(50.0),
            antenna_impedance_tolerance: ElectricalImpedance::from_base(10.0),
            max_ground_via_stitching_spacing: Nm::from_mm(2.5),
            min_signal_via_return_count: 2,
            min_decoupling_cap_grade: DielectricGrade::X7r,
        }
    }

    /// Alias for [`DesignRules::default_four_layer`] matching the committed 4-layer HV board floor.
    #[must_use]
    pub fn holohv() -> Self {
        Self::default_four_layer()
    }

    /// Default track width for a net class.
    #[must_use]
    pub fn track_for(&self, class: NetClassKind) -> Nm {
        match class {
            NetClassKind::Hv => self.hv_track,
            NetClassKind::Power | NetClassKind::Ground => self.power_track,
            NetClassKind::Signal => self.signal_track,
        }
    }

    /// Canonical routing-grid pitch: the **signal clearance quantum** `signal_track + min_clearance`.
    #[must_use]
    pub fn routing_pitch(&self) -> Nm {
        self.signal_track + self.min_clearance
    }

    /// Hole-to-copper clearance: the minimum gap a drilled hole's edge must hold from foreign-net
    /// copper, kept equal to `min_clearance` as single source of truth.
    #[must_use]
    pub fn hole_clearance(&self) -> Nm {
        self.min_clearance
    }

    /// Default via outer diameter (drill + annular ring on both sides).
    #[must_use]
    pub fn via_diameter(&self) -> Nm {
        self.min_via_drill + self.min_annular * 2
    }

    /// HDI micro-via outer diameter (laser drill + micro annular ring on both sides).
    #[must_use]
    pub fn microvia_diameter(&self) -> Nm {
        self.microvia_drill + self.microvia_annular * 2
    }

    /// Resolve the physical span, construction class, drill, and outer diameter of a via that
    /// *electrically* connects layers `lo..=hi`, honouring the board's [`ViaPolicy`].
    #[must_use]
    pub fn resolve_via(&self, lo: LayerId, hi: LayerId, nlayers: usize) -> ResolvedVia {
        match self.via_policy {
            ViaPolicy::ThroughHole => ResolvedVia {
                from: LayerId(0),
                to: LayerId(nlayers.saturating_sub(1) as u16),
                kind: ViaKind::Through,
                drill: self.min_via_drill,
                diameter: self.via_diameter(),
            },
            ViaPolicy::Hdi => {
                let from = LayerId(lo.0.min(hi.0));
                let to = LayerId(lo.0.max(hi.0));
                let kind = Via::classify(from, to, nlayers);
                let (drill, diameter) = if matches!(kind, ViaKind::Micro) {
                    (self.microvia_drill, self.microvia_diameter())
                } else {
                    (self.min_via_drill, self.via_diameter())
                };
                ResolvedVia {
                    from,
                    to,
                    kind,
                    drill,
                    diameter,
                }
            }
        }
    }
}

impl Default for DesignRules {
    fn default() -> Self {
        Self::default_four_layer()
    }
}

/// The high-voltage creepage rule: minimum surface clearance an HV net must hold from any
/// low-voltage feature.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreepageRule {
    /// Minimum HV-to-LV surface clearance.
    pub hv_clearance: Nm,
}

impl CreepageRule {
    /// Default 0.60 mm HV-to-LV surface creepage rule (IPC-2221B Table 6-1 B2 floor).
    #[must_use]
    pub fn holohv() -> Self {
        CreepageRule {
            hv_clearance: Nm::from_mm(0.60),
        }
    }
}

impl Default for CreepageRule {
    fn default() -> Self {
        Self::holohv()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn through_hole_policy_makes_every_via_a_full_stack_through() {
        let r = DesignRules::default_four_layer();
        let resolved = r.resolve_via(LayerId(0), LayerId(1), 4);
        assert_eq!((resolved.from.0, resolved.to.0), (0, 3));
        assert_eq!(resolved.kind, ViaKind::Through);
        assert_eq!(resolved.drill, r.min_via_drill);
        assert_eq!(resolved.diameter, r.via_diameter());
    }

    #[test]
    fn diagonal_routing_enabled_by_default() {
        assert!(DesignRules::default().diagonal_routing);
    }

    #[test]
    fn hdi_policy_keeps_the_span_and_uses_laser_microvias() {
        let r = DesignRules {
            via_policy: ViaPolicy::Hdi,
            ..DesignRules::default()
        };
        let resolved = r.resolve_via(LayerId(0), LayerId(1), 4);
        assert_eq!((resolved.from.0, resolved.to.0), (0, 1));
        assert_eq!(resolved.kind, ViaKind::Micro);
        assert_eq!(resolved.drill, r.microvia_drill);
        assert_eq!(resolved.diameter, r.microvia_diameter());

        let buried = r.resolve_via(LayerId(1), LayerId(2), 4);
        assert_eq!(buried.kind, ViaKind::Buried);
        assert_eq!(buried.drill, r.min_via_drill);
    }

    #[test]
    fn dielectric_grade_ordering_matches_stability_tiers() {
        assert!(DielectricGrade::Cog.meets_minimum(DielectricGrade::X7r));
        assert!(DielectricGrade::X7r.meets_minimum(DielectricGrade::X7r));
        assert!(!DielectricGrade::Z5u.meets_minimum(DielectricGrade::X7r));
        assert!(!DielectricGrade::Y5v.meets_minimum(DielectricGrade::X7r));
        assert!(DielectricGrade::Unknown.meets_minimum(DielectricGrade::Cog));
        assert!(DielectricGrade::Y5v.meets_minimum(DielectricGrade::Unknown));
    }
}
