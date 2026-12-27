//! Automatic, self-contained board verification checks.
//!
//! Covers netlist ERC, layout-versus-schematic connectivity extraction (LVS), package assembly
//! clearances and 3D model envelopes, BOM sanity, board-edge keep-in, decoupling capacitor
//! proximity, schematic galvanic isolation BFS, and parasitic coplanar AC coupling.

pub mod ac_coupling;
pub mod assembly;
pub mod bom;
pub mod decoupling;
pub mod erc;
pub mod isolation;
pub mod keepin;
pub mod lvs;
pub mod suite;

pub use ac_coupling::{
    AcCouplingPolicy, AcCouplingReport, AcCouplingViolation, parasitic_ac_coupling_check,
    parasitic_ac_coupling_check_with,
};
pub use assembly::{AssemblyReport, AssemblySideViolation, OversizedModel, assembly};
pub use bom::{BomReport, bom};
pub use decoupling::{DecouplingReport, decoupling_proximity};
pub use erc::{ErcReport, PinList, erc};
pub use isolation::{
    IsolationPolicy, IsolationReport, IsolationViolation, schematic_isolation_bfs,
    schematic_isolation_bfs_with,
};
pub use keepin::{KeepinReport, keepin};
pub use lvs::{LvsReport, lvs};
pub use suite::{BoardVerification, verify_board, verify_board_with_policy};
