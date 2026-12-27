//! KiCad project emission — saves `<stem>.kicad_pcb`, `<stem>.kicad_dru`, and
//! `<stem>.kicad_pro` together.

use std::path::Path;

use super::KiCadExportOptions;
use super::dru::write_kicad_dru;
use super::pcb::{save_kicad_pcb_flagged_with_options, save_kicad_pcb_with_options};
use super::pro::write_kicad_pro;
use crate::board::Board;
use crate::geom::GridSpec;
use crate::place::component::Component;
use crate::place::footprint::FootprintDef;
use crate::rules::{CreepageRule, DesignRules};

fn write_sidecars(
    pcb_path: &Path,
    rules: &DesignRules,
    creepage: &CreepageRule,
) -> std::io::Result<()> {
    let stem = pcb_path
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or_else(|| {
            std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                format!("non-UTF-8 PCB path stem: {}", pcb_path.display()),
            )
        })?;
    let dir = pcb_path.parent().unwrap_or(Path::new("."));
    std::fs::write(
        dir.join(format!("{stem}.kicad_dru")),
        write_kicad_dru(rules, creepage),
    )?;
    std::fs::write(
        dir.join(format!("{stem}.kicad_pro")),
        write_kicad_pro(stem, rules),
    )?;
    Ok(())
}

/// Write a complete KiCad project triple — `<stem>.kicad_pcb`, `<stem>.kicad_dru`, and
/// `<stem>.kicad_pro` — into the directory of `pcb_path`.
///
/// # Errors
///
/// Returns an I/O error if writing any file fails or `pcb_path` has a non-UTF-8 filename stem.
pub fn save_kicad_project(
    pcb_path: &Path,
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    creepage: &CreepageRule,
) -> std::io::Result<()> {
    save_kicad_project_with_options(
        pcb_path,
        board,
        comps,
        lib,
        rules,
        creepage,
        &KiCadExportOptions::default(),
    )
}

/// Write a complete KiCad project triple using explicit [`KiCadExportOptions`].
///
/// # Errors
///
/// Returns an I/O error if writing any file fails or `pcb_path` has a non-UTF-8 filename stem.
pub fn save_kicad_project_with_options(
    pcb_path: &Path,
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    creepage: &CreepageRule,
    options: &KiCadExportOptions,
) -> std::io::Result<()> {
    save_kicad_pcb_with_options(pcb_path, board, comps, lib, rules, options)?;
    write_sidecars(pcb_path, rules, creepage)
}

/// Write a failed-gate KiCad project triple with a `DRC FAIL` banner on `F.Fab`.
///
/// # Errors
///
/// Returns an I/O error if writing any file fails or `pcb_path` has a non-UTF-8 filename stem.
pub fn save_kicad_project_flagged(
    pcb_path: &Path,
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    creepage: &CreepageRule,
    label: &str,
) -> std::io::Result<()> {
    save_kicad_project_flagged_with_options(
        pcb_path,
        board,
        comps,
        lib,
        rules,
        creepage,
        label,
        &KiCadExportOptions::default(),
    )
}

/// Write a failed-gate KiCad project triple using explicit [`KiCadExportOptions`].
///
/// # Errors
///
/// Returns an I/O error if writing any file fails or `pcb_path` has a non-UTF-8 filename stem.
#[allow(clippy::too_many_arguments)]
pub fn save_kicad_project_flagged_with_options(
    pcb_path: &Path,
    board: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    creepage: &CreepageRule,
    label: &str,
    options: &KiCadExportOptions,
) -> std::io::Result<()> {
    save_kicad_pcb_flagged_with_options(pcb_path, board, comps, lib, rules, label, options)?;
    write_sidecars(pcb_path, rules, creepage)
}
