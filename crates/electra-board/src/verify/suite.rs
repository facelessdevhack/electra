//! Unified board-level verification suite aggregator.

use std::collections::HashMap;
use std::hash::BuildHasher;

use crate::audit::{AuditPolicy, FaultReport, FieldAudit, NoFieldAudit, audit_with_field};
use crate::board::Board;
use crate::geom::GridSpec;
use crate::place::component::Component;
use crate::place::footprint::FootprintDef;
use crate::rules::DesignRules;

use super::ac_coupling::{AcCouplingReport, parasitic_ac_coupling_check_with};
use super::assembly::{AssemblyReport, assembly};
use super::bom::{BomReport, bom};
use super::erc::{ErcReport, PinList, erc};
use super::isolation::{IsolationReport, schematic_isolation_bfs_with};
use super::keepin::{KeepinReport, keepin};
use super::lvs::{LvsReport, lvs};

/// Board-level verification result across every geometry, connectivity, and netlist sign-off axis
/// (excluding downstream field-physics checks owned by `electra-board-field`).
#[derive(Debug, Clone)]
pub struct BoardVerification {
    /// Netlist electrical-rule check.
    pub erc: ErcReport,
    /// Layout-versus-schematic connectivity check.
    pub lvs: LvsReport,
    /// Physical/manufacturing design-rule check (routed-copper audit).
    pub drc: FaultReport,
    /// Package/courtyard assembly spacing validation.
    pub assembly: AssemblyReport,
    /// Board-edge keep-in validation.
    pub keepin: KeepinReport,
    /// Bill-of-materials validation.
    pub bom: BomReport,
    /// Schematic galvanic isolation validation.
    pub isolation: IsolationReport,
    /// Parasitic high-frequency AC coupling check.
    pub ac_coupling: AcCouplingReport,
    /// True iff every axis passes (`erc`, `lvs`, `assembly`, `keepin`, `bom`, `drc_clean`,
    /// `isolation`, `ac_coupling`).
    pub all_pass: bool,
}

impl BoardVerification {
    /// True iff the routed-copper DRC found no hard manufacturing fault.
    #[must_use]
    pub fn drc_clean(&self) -> bool {
        self.drc.hard_drc_clean()
    }
}

/// Run every board-level verification axis using [`AuditPolicy::default`] and [`NoFieldAudit`].
#[must_use]
pub fn verify_board(
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    symbol_pin_maps: &HashMap<String, PinList, impl BuildHasher>,
) -> BoardVerification {
    verify_board_with_policy(
        board,
        comps,
        lib,
        rules,
        symbol_pin_maps,
        &AuditPolicy::default(),
        &NoFieldAudit,
    )
}

/// Run every board-level verification axis under a caller-supplied [`AuditPolicy`] and
/// [`FieldAudit`] implementation.
#[must_use]
pub fn verify_board_with_policy(
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    symbol_pin_maps: &HashMap<String, PinList, impl BuildHasher>,
    policy: &AuditPolicy,
    field_audit: &(impl FieldAudit + ?Sized),
) -> BoardVerification {
    let erc = erc(board, comps, lib, symbol_pin_maps);
    let lvs = lvs(board);
    let drc = audit_with_field(board, comps, lib, rules, policy, field_audit);
    let assembly = assembly(comps, lib, rules.assembly_clearance);
    let keepin = keepin(board, comps, lib, rules.edge_clearance);
    let bom = bom(comps, lib);
    let isolation = schematic_isolation_bfs_with(board, comps, lib, &policy.isolation);
    let ac_coupling = parasitic_ac_coupling_check_with(board, &policy.ac_coupling);
    let drc_clean = drc.hard_drc_clean();
    BoardVerification {
        all_pass: erc.pass
            && lvs.pass
            && assembly.pass
            && keepin.pass
            && bom.pass
            && drc_clean
            && isolation.pass
            && ac_coupling.pass,
        erc,
        lvs,
        drc,
        assembly,
        keepin,
        bom,
        isolation,
        ac_coupling,
    }
}
