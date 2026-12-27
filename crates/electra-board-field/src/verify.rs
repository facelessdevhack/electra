//! Unified board + field-physics verification aggregator.

use std::collections::HashMap;
use std::hash::BuildHasher;

use electra_board::{
    audit::{AuditPolicy, FaultReport},
    board::Board,
    geom::GridSpec,
    place::{Component, FootprintDef},
    rules::DesignRules,
    verify::{
        AcCouplingReport, AssemblyReport, BomReport, ErcReport, IsolationReport, KeepinReport,
        LvsReport, PinList, verify_board_with_policy,
    },
};

use crate::audit::ElectraFieldAudit;
use crate::validate::PhysicsReport;

/// Full verification result across every geometry, connectivity, netlist, and physics sign-off
/// axis. [`Self::all_pass`] is the overall merge gate.
#[derive(Debug, Clone)]
pub struct Verification {
    /// Netlist electrical-rule check.
    pub erc: ErcReport,
    /// Layout-versus-schematic connectivity check.
    pub lvs: LvsReport,
    /// Physical/manufacturing design-rule check (routed-copper audit with field checks).
    pub drc: FaultReport,
    /// Package/courtyard assembly spacing validation.
    pub assembly: AssemblyReport,
    /// Board-edge keep-in validation.
    pub keepin: KeepinReport,
    /// Whole-design physics validation.
    pub physics: PhysicsReport,
    /// Bill-of-materials validation.
    pub bom: BomReport,
    /// Schematic galvanic isolation validation.
    pub isolation: IsolationReport,
    /// Parasitic high-frequency AC coupling check.
    pub ac_coupling: AcCouplingReport,
    /// True iff every axis passes (`erc`, `lvs`, `assembly`, `keepin`, `bom`, `physics`,
    /// `drc_clean`, `isolation`, `ac_coupling`).
    pub all_pass: bool,
}

impl Verification {
    /// True iff the routed-copper DRC found no hard manufacturing fault.
    #[must_use]
    pub fn drc_clean(&self) -> bool {
        self.drc.hard_drc_clean()
    }
}

/// Run every board and field-coupled verification axis on a routed board and its source netlist,
/// folding in `physics` so [`Verification::all_pass`] covers every sign-off gate.
#[must_use]
pub fn verify_all(
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    physics: PhysicsReport,
    symbol_pin_maps: &HashMap<String, PinList, impl BuildHasher>,
    policy: &AuditPolicy,
) -> Verification {
    let bv = verify_board_with_policy(
        board,
        comps,
        lib,
        rules,
        symbol_pin_maps,
        policy,
        &ElectraFieldAudit,
    );
    Verification {
        all_pass: bv.all_pass && physics.all_pass,
        erc: bv.erc,
        lvs: bv.lvs,
        drc: bv.drc,
        assembly: bv.assembly,
        keepin: bv.keepin,
        physics,
        bom: bv.bom,
        isolation: bv.isolation,
        ac_coupling: bv.ac_coupling,
    }
}
