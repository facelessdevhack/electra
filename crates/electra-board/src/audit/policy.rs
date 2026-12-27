//! Audit policies and field-physics extension hooks.

use crate::board::Board;
use crate::geom::{GridSpec, Point};
use crate::place::{Component, FootprintDef};
use crate::rules::DesignRules;
use crate::verify::{AcCouplingPolicy, IsolationPolicy};

/// Policy configuring net classification and verification thresholds for [`crate::audit::audit_with_policy`].
///
/// The [`Default`] policy uses general PCB rules:
/// - High-speed nets are [`crate::board::NetClassKind::Hv`] nets and differential-pair members.
/// - `high_speed_prefixes` is empty (`&[]`).
/// - `clock_tokens` is `&["CLK", "_CLK", "CLOCK"]`.
/// - `ac_coupling` and `isolation` use their respective general defaults.
#[derive(Debug, Clone, PartialEq)]
pub struct AuditPolicy {
    /// Additional net-name prefixes treated as high-speed alongside [`crate::board::NetClassKind::Hv`]
    /// and differential-pair members.
    pub high_speed_prefixes: &'static [&'static str],
    /// Case-insensitive tokens identifying clock-like nets (default `&["CLK", "_CLK", "CLOCK"]`).
    pub clock_tokens: &'static [&'static str],
    /// Policy for parasitic coplanar AC coupling verification.
    pub ac_coupling: AcCouplingPolicy,
    /// Policy for schematic galvanic isolation BFS verification.
    pub isolation: IsolationPolicy,
}

impl Default for AuditPolicy {
    fn default() -> Self {
        Self {
            high_speed_prefixes: &[],
            clock_tokens: &["CLK", "_CLK", "CLOCK"],
            ac_coupling: AcCouplingPolicy::default(),
            isolation: IsolationPolicy::default(),
        }
    }
}

/// Extension hook for field-physics-coupled board audits implemented downstream in
/// `electra-board-field`.
///
/// `electra-board` intentionally excludes electromagnetic and lumped-RLGC field solvers
/// (microstrip impedance, commutation-loop inductance, and capacitive drive current). Callers
/// using [`crate::audit::audit`] or [`crate::audit::audit_with_policy`] receive [`NoFieldAudit`]
/// by default; `electra-board-field` supplies `ElectraFieldAudit` through
/// [`crate::audit::audit_with_field`].
pub trait FieldAudit {
    /// Detect antenna-net traces whose microstrip impedance deviates from the design-rule target.
    fn antenna_impedance_mismatch(
        &self,
        board: &Board<GridSpec>,
        rules: &DesignRules,
        policy: &AuditPolicy,
    ) -> (usize, Vec<Point>);

    /// Detect decoupling capacitors whose IC commutation loop exceeds `rules.max_decoupling_loop_area`.
    fn decoupling_loop_area(
        &self,
        comps: &[Component],
        lib: &[FootprintDef],
        rules: &DesignRules,
    ) -> (usize, Vec<Point>);

    /// Detect active ICs or power converters whose associated decoupling reservoir cannot supply `I_dd`.
    fn charge_reservoir(
        &self,
        comps: &[Component],
        lib: &[FootprintDef],
        rules: &DesignRules,
    ) -> (usize, Vec<Point>);
}

/// Default no-op [`FieldAudit`] used when no field-physics solver is attached.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoFieldAudit;

impl FieldAudit for NoFieldAudit {
    fn antenna_impedance_mismatch(
        &self,
        _board: &Board<GridSpec>,
        _rules: &DesignRules,
        _policy: &AuditPolicy,
    ) -> (usize, Vec<Point>) {
        (0, Vec::new())
    }

    fn decoupling_loop_area(
        &self,
        _comps: &[Component],
        _lib: &[FootprintDef],
        _rules: &DesignRules,
    ) -> (usize, Vec<Point>) {
        (0, Vec::new())
    }

    fn charge_reservoir(
        &self,
        _comps: &[Component],
        _lib: &[FootprintDef],
        _rules: &DesignRules,
    ) -> (usize, Vec<Point>) {
        (0, Vec::new())
    }
}
