//! Co-optimization outcome type [`CoOptResult`].

use electra_board::{
    audit::FaultReport,
    board::Board,
    geom::GridSpec,
    place::{Component, FootprintDef, component_clearance_violations},
    verify::lvs,
};

use super::config::CoOpt;

/// Outcome of [`crate::pipeline::cooptimize()`].
#[derive(Debug, Clone)]
pub struct CoOptResult {
    /// Best routed board.
    pub board: Board<GridSpec>,
    /// Component placement that produced the best board.
    pub comps: Vec<Component>,
    /// Adversarial critic report on the best board.
    pub report: FaultReport,
    /// Whether the best routing is legal (no over-capacity grid nodes).
    pub legal: bool,
    /// Whether the best routing connected every net cleanly.
    pub complete: bool,
    /// Co-optimization rounds executed.
    pub rounds_run: usize,
    /// Total copper layers available in the board stack.
    pub layer_count: usize,
    /// Distinct copper layers carrying routed copper (`<= layer_count`).
    pub layers_used: usize,
}

impl CoOptResult {
    /// True only when the routed result passes completeness, legality, hard internal DRC,
    /// component courtyard clearance, and LVS connectivity.
    #[must_use]
    pub fn manufacturing_clean(&self, lib: &[FootprintDef], cfg: &CoOpt) -> bool {
        self.complete
            && self.legal
            && self.report.hard_drc_clean()
            && component_clearance_violations(&self.comps, lib, cfg.place.courtyard_clearance)
                .is_empty()
            && lvs(&self.board).pass
    }

    /// Human-readable reasons why [`Self::manufacturing_clean`] would reject this result.
    #[must_use]
    pub fn manufacturing_blockers(&self, lib: &[FootprintDef], cfg: &CoOpt) -> Vec<&'static str> {
        let mut blockers = Vec::new();
        if !self.complete {
            blockers.push("incomplete LVS connectivity");
        }
        if !self.legal {
            blockers.push("illegal routed capacity");
        }
        if !self.report.hard_drc_clean() {
            blockers.push("hard internal DRC violations");
        }
        if !component_clearance_violations(&self.comps, lib, cfg.place.courtyard_clearance)
            .is_empty()
        {
            blockers.push("component courtyard clearance violations");
        }
        if !lvs(&self.board).pass {
            blockers.push("LVS opens or shorts");
        }
        blockers
    }
}
