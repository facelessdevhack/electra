//! Co-optimization tunables ([`CoOpt`]), extension hooks ([`CoOptHooks`]), and per-role
//! footprint power dissipation model.

use aequitas::systems::si::quantities::Power;
use electra_board::{
    audit::{AuditPolicy, FaultReport},
    board::Board,
    geom::{GridSpec, Nm},
    place::{AnnealParams, Axis, Component, FootprintDef, PlaceConfig, PlaceWeights, Role},
    rules::{CreepageRule, DesignRules},
};

/// Tunables for the adversarial place↔route co-optimization loop.
#[derive(Debug, Clone, Copy)]
pub struct CoOpt {
    /// Maximum annealed feedback rounds after the seed floorplan has been judged once.
    pub rounds: usize,
    /// Stop early after this many rounds with no improvement in the best score.
    pub patience: usize,
    /// Placement configuration.
    pub place: PlaceConfig,
    /// Annealing schedule per round.
    pub anneal: AnnealParams,
    /// High-voltage creepage rule for routing cost.
    pub creepage: CreepageRule,
    /// Weight of creepage violations in routing cost.
    pub creepage_weight: f64,
    /// Weight of layer affinity in routing cost.
    pub affinity_weight: f64,
    /// Weight of the fed-back congestion and weakness field in the next placement.
    pub feedback_weight: f64,
    /// Weight of the solved thermal hotspot field folded into placement feedback.
    pub thermal_weight: f64,
    /// Weight of the EMI hotspot field (HV↔LV pad proximity) folded into placement feedback.
    pub emi_weight: f64,
    /// Weight of the component-density field (courtyard area diffused by Poisson) folded into
    /// placement feedback.
    pub density_weight: f64,
    /// Per-footprint steady-state dissipation sourcing the in-loop thermal-feedback field.
    pub dissipation: fn(&FootprintDef) -> Power,
    /// Distribute identical active-IC footprint groups into a regular grid before round 0.
    pub seed_groups: bool,
    /// Maximum PathFinder negotiation iterations per routing round.
    pub pathfinder_max_iter: usize,
}

/// Domain-specific post-audit callback invoked during [`crate::pipeline::cooptimize_with`] to
/// overlay extra violation hotspots and `risk_score` terms onto each round's [`FaultReport`].
pub type DomainAuditHook =
    fn(&Board<GridSpec>, &[Component], &[FootprintDef], &DesignRules, &mut FaultReport);

/// Static-dispatch domain audit overlay injected into
/// [`crate::pipeline::cooptimize_with_audit`] and its layer/area search wrappers.
pub trait DomainAudit {
    /// Overlay domain-specific violation hotspots and `risk_score` terms onto `report`.
    fn overlay(
        &self,
        board: &Board<GridSpec>,
        comps: &[Component],
        lib: &[FootprintDef],
        rules: &DesignRules,
        report: &mut FaultReport,
    );
}

/// Zero-sized no-op [`DomainAudit`] implementation.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoDomainAudit;

impl DomainAudit for NoDomainAudit {
    #[inline]
    fn overlay(
        &self,
        _board: &Board<GridSpec>,
        _comps: &[Component],
        _lib: &[FootprintDef],
        _rules: &DesignRules,
        _report: &mut FaultReport,
    ) {
    }
}

impl<F> DomainAudit for F
where
    F: Fn(&Board<GridSpec>, &[Component], &[FootprintDef], &DesignRules, &mut FaultReport),
{
    #[inline]
    fn overlay(
        &self,
        board: &Board<GridSpec>,
        comps: &[Component],
        lib: &[FootprintDef],
        rules: &DesignRules,
        report: &mut FaultReport,
    ) {
        self(board, comps, lib, rules, report);
    }
}

impl DomainAudit for Option<DomainAuditHook> {
    #[inline]
    fn overlay(
        &self,
        board: &Board<GridSpec>,
        comps: &[Component],
        lib: &[FootprintDef],
        rules: &DesignRules,
        report: &mut FaultReport,
    ) {
        if let Some(hook) = self {
            hook(board, comps, lib, rules, report);
        }
    }
}

/// Caller-supplied policy and domain-audit overlay hooks for
/// [`crate::pipeline::cooptimize_with`] and its layer/area search wrappers.
#[derive(Debug, Clone, Default)]
pub struct CoOptHooks {
    /// Audit policy applied to each round's routed board (high-speed prefixes, clock tokens,
    /// AC coupling, and galvanic isolation policies).
    pub audit_policy: AuditPolicy,
    /// Optional domain-specific post-audit callback that overlays extra violation hotspots and
    /// `risk_score` terms onto each round's [`FaultReport`].
    pub domain_audit: Option<DomainAuditHook>,
}

#[must_use]
fn role_dissipation(role: Role) -> Power {
    match role {
        Role::ActiveIc => Power::from_base(1.0),
        Role::Power => Power::from_base(0.5),
        Role::Decoupling | Role::Passive | Role::Connector => Power::from_base(0.0),
    }
}

/// Default per-footprint steady-state dissipation estimate based on [`FootprintDef::role`].
#[must_use]
pub fn role_footprint_dissipation(fp: &FootprintDef) -> Power {
    role_dissipation(fp.role)
}

impl Default for CoOpt {
    fn default() -> Self {
        CoOpt {
            rounds: 4,
            patience: 2,
            place: PlaceConfig {
                board: (Nm::from_mm(100.0), Nm::from_mm(80.0)),
                margin: Nm::from_mm(1.0),
                thermal_spacing: Nm::from_mm(14.0),
                courtyard_clearance: Nm::from_mm(1.0),
                weights: PlaceWeights::default(),
                isolation_axis: Axis::X,
            },
            anneal: AnnealParams {
                steps: 16_000,
                ..Default::default()
            },
            creepage: CreepageRule::holohv(),
            creepage_weight: 60.0,
            affinity_weight: 2.0,
            feedback_weight: 0.05,
            thermal_weight: 8.0,
            emi_weight: 6.0,
            density_weight: 10.0,
            dissipation: role_footprint_dissipation,
            seed_groups: true,
            pathfinder_max_iter: 40,
        }
    }
}
