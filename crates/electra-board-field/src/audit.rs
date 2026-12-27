//! Field-physics-coupled board audit detectors and [`ElectraFieldAudit`].

use aequitas::systems::si::quantities::Dimensionless;
use electra_board::{
    audit::{AuditPolicy, FaultReport, FieldAudit, audit_with_field},
    board::Board,
    geom::{GridSpec, Nm, Point},
    place::{Component, FootprintDef, Role},
    rules::DesignRules,
};

use crate::si_emi::{capacitive_drive_current, commutation_loops, microstrip_impedance};

/// Field-physics-coupled [`FieldAudit`] implementation backed by [`crate::si_emi`].
#[derive(Debug, Clone, Copy, Default)]
pub struct ElectraFieldAudit;

impl FieldAudit for ElectraFieldAudit {
    fn antenna_impedance_mismatch(
        &self,
        board: &Board<GridSpec>,
        rules: &DesignRules,
        _policy: &AuditPolicy,
    ) -> (usize, Vec<Point>) {
        detect_antenna_impedance_mismatch(board, rules)
    }

    fn decoupling_loop_area(
        &self,
        comps: &[Component],
        lib: &[FootprintDef],
        rules: &DesignRules,
    ) -> (usize, Vec<Point>) {
        detect_decoupling_loop_area_violations(comps, lib, rules)
    }

    fn charge_reservoir(
        &self,
        comps: &[Component],
        lib: &[FootprintDef],
        rules: &DesignRules,
    ) -> (usize, Vec<Point>) {
        detect_charge_reservoir_violations(comps, lib, rules)
    }
}

/// Detect antenna-connected traces (`ANT*` net names) whose microstrip impedance deviates from
/// `rules.antenna_impedance` by more than `rules.antenna_impedance_tolerance`.
///
/// Vacuous (`(0, [])`) when `rules.antenna_impedance <= 0` or `rules.dielectric_height <= 0`.
#[must_use]
pub fn detect_antenna_impedance_mismatch(
    board: &Board<GridSpec>,
    rules: &DesignRules,
) -> (usize, Vec<Point>) {
    let target = rules.antenna_impedance.into_base();
    let tol = rules.antenna_impedance_tolerance.into_base();
    let h = rules.dielectric_height.into_base();
    if !(target.is_finite() && target > 0.0 && h.is_finite() && h > 0.0) {
        return (0, Vec::new());
    }

    let mut count = 0;
    let mut pts = Vec::new();
    let er = Dimensionless::from_base(rules.dielectric_er.into_base().max(1.0));

    for t in &board.tracks {
        let net_idx = t.net.0 as usize;
        if net_idx >= board.nets.len() {
            continue;
        }
        let name = &board.nets[net_idx].name;
        if !name.to_ascii_uppercase().starts_with("ANT") {
            continue;
        }
        let z = microstrip_impedance(t.width.length(), rules.dielectric_height, er).into_base();
        if (z - target).abs() > tol {
            count += 1;
            pts.push(Point::new(
                Nm((t.start.x.0 + t.end.x.0) / 2),
                Nm((t.start.y.0 + t.end.y.0) / 2),
            ));
        }
    }
    (count, pts)
}

/// Detect decoupling capacitors whose commutation loop area exceeds `rules.max_decoupling_loop_area`.
#[must_use]
pub fn detect_decoupling_loop_area_violations(
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
) -> (usize, Vec<Point>) {
    let max_area = rules.max_decoupling_loop_area.into_base();
    let mut count = 0;
    let mut pts = Vec::new();
    for loop_geom in commutation_loops(comps, lib) {
        if loop_geom.area.into_base() > max_area {
            count += 1;
            pts.push(loop_geom.at);
        }
    }
    (count, pts)
}

/// Detect active ICs or power converters whose associated decoupling capacitors cannot supply
/// `lib[comp.fp].i_dd` via `Σ C_k · dV / dt`.
///
/// Vacuous for components with `i_dd <= 0`, or when `rules.ic_switching_dv <= 0` or
/// `rules.ic_switching_risetime <= 0`.
#[must_use]
pub fn detect_charge_reservoir_violations(
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
) -> (usize, Vec<Point>) {
    let dv = rules.ic_switching_dv;
    let dt = rules.ic_switching_risetime;
    let have_transient = dv.into_base() > 0.0 && dt.into_base() > 0.0;
    let mut count = 0;
    let mut pts = Vec::new();

    for (ic_idx, comp) in comps.iter().enumerate() {
        if comp.fp >= lib.len() || !matches!(lib[comp.fp].role, Role::ActiveIc | Role::Power) {
            continue;
        }
        let i_dd = lib[comp.fp].i_dd.into_base();
        if i_dd <= 0.0 || !have_transient {
            continue;
        }

        let mut i_supply = 0.0;
        for cap in comps {
            if cap.fp >= lib.len() || cap.assoc_ic != Some(ic_idx) {
                continue;
            }
            if !matches!(lib[cap.fp].role, Role::Decoupling) {
                continue;
            }
            let c = lib[cap.fp].capacitance;
            if c.into_base() <= 0.0 {
                continue;
            }
            i_supply += capacitive_drive_current(c, dv, dt).into_base();
        }

        if i_supply + 1.0e-12 < i_dd {
            count += 1;
            let hotspot = lib[comp.fp]
                .pads
                .iter()
                .position(|p| p.power_pin)
                .map(|k| comp.pad_pos(lib, k))
                .unwrap_or(comp.placement.pos);
            pts.push(hotspot);
        }
    }

    (count, pts)
}

/// Run the full adversarial manufacturing and field-physics audit using [`AuditPolicy::default`]
/// and [`ElectraFieldAudit`].
#[must_use]
pub fn audit(
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
) -> FaultReport {
    audit_with_policy(board, comps, lib, rules, &AuditPolicy::default())
}

/// Run the full adversarial manufacturing and field-physics audit under `policy` and
/// [`ElectraFieldAudit`].
#[must_use]
pub fn audit_with_policy(
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    policy: &AuditPolicy,
) -> FaultReport {
    audit_with_field(board, comps, lib, rules, policy, &ElectraFieldAudit)
}
