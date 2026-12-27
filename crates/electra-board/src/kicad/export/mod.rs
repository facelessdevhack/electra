//! KiCad project, board, schematic, and design-rules file emission.

pub mod dru;
pub mod pcb;
pub mod pro;
pub mod project;
pub mod sch;

pub use dru::write_kicad_dru;
pub use pcb::{
    save_kicad_pcb, save_kicad_pcb_flagged, save_kicad_pcb_flagged_with_options,
    save_kicad_pcb_with_options, write_kicad_pcb, write_kicad_pcb_with_options,
};
pub use pro::{escape_json_string, write_kicad_pro};
pub use project::{
    save_kicad_project, save_kicad_project_flagged, save_kicad_project_flagged_with_options,
    save_kicad_project_with_options,
};
pub use sch::{
    save_kicad_sch, save_kicad_sch_with_options, write_kicad_sch, write_kicad_sch_with_options,
};

/// Configurable metadata stamped into emitted KiCad files.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KiCadExportOptions {
    /// Generator string stamped into `(generator "...")` and default library prefix.
    pub generator: String,
    /// KiCad `.kicad_pcb` schema version date (e.g. `"20241229"` or `"20240108"`).
    pub pcb_version: String,
    /// KiCad `.kicad_sch` schema version date (e.g. `"20250114"` or `"20231120"`).
    pub sch_version: String,
}

impl Default for KiCadExportOptions {
    fn default() -> Self {
        Self {
            generator: "electra".to_owned(),
            pcb_version: "20241229".to_owned(),
            sch_version: "20250114".to_owned(),
        }
    }
}

pub(super) struct UuidSeq(pub(super) u64);

impl UuidSeq {
    pub(super) fn next(&mut self) -> String {
        self.0 += 1;
        super::sequence_uuid(self.0)
    }
}
