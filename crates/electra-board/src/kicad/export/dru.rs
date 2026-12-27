//! `.kicad_dru` emission — KiCad custom design rules.

use std::fmt::Write as _;

use crate::rules::{CreepageRule, DesignRules, ViaPolicy};

/// Emit a KiCad custom design-rules (`.kicad_dru`) file matching [`DesignRules`] and
/// [`CreepageRule`].
#[must_use]
pub fn write_kicad_dru(rules: &DesignRules, creepage: &CreepageRule) -> String {
    let mut s = String::new();
    s.push_str("(version 1)\n");
    let _ = writeln!(
        s,
        "(rule \"track_min\" (constraint track_width (min {:.3}mm)))",
        rules.min_track.to_mm()
    );
    let _ = writeln!(
        s,
        "(rule \"clearance_min\" (constraint clearance (min {:.3}mm)))",
        rules.min_clearance.to_mm()
    );
    let _ = writeln!(
        s,
        "(rule \"hole_clearance_min\" (constraint hole_clearance (min {:.3}mm)))",
        rules.hole_clearance().to_mm()
    );
    if rules.via_policy == ViaPolicy::Hdi {
        let _ = writeln!(
            s,
            "(rule \"hole_min\" (condition \"(A.Type == 'via' && A.Via_Type != 'Micro') || A.Type == 'pad'\") (constraint hole_size (min {:.3}mm)))",
            rules.min_via_drill.to_mm()
        );
        let _ = writeln!(
            s,
            "(rule \"microvia_hole_min\" (condition \"A.Type == 'via' && A.Via_Type == 'Micro'\") (constraint hole_size (min {:.3}mm)))",
            rules.microvia_drill.to_mm()
        );
        let _ = writeln!(
            s,
            "(rule \"annular_min\" (condition \"(A.Type == 'via' && A.Via_Type != 'Micro') || A.Type == 'pad'\") (constraint annular_width (min {:.3}mm)))",
            rules.min_annular.to_mm()
        );
        let _ = writeln!(
            s,
            "(rule \"microvia_annular_min\" (condition \"A.Type == 'via' && A.Via_Type == 'Micro'\") (constraint annular_width (min {:.3}mm)))",
            rules.microvia_annular.to_mm()
        );
        let _ = writeln!(
            s,
            "(rule \"via_min\" (condition \"A.Type == 'via' && A.Via_Type != 'Micro'\") (constraint via_diameter (min {:.3}mm)))",
            rules.via_diameter().to_mm()
        );
        let _ = writeln!(
            s,
            "(rule \"microvia_min\" (condition \"A.Type == 'via' && A.Via_Type == 'Micro'\") (constraint via_diameter (min {:.3}mm)))",
            rules.microvia_diameter().to_mm()
        );
    } else {
        let _ = writeln!(
            s,
            "(rule \"via_min\" (constraint via_diameter (min {:.3}mm)))",
            rules.via_diameter().to_mm()
        );
        let _ = writeln!(
            s,
            "(rule \"hole_min\" (constraint hole_size (min {:.3}mm)))",
            rules.min_via_drill.to_mm()
        );
        let _ = writeln!(
            s,
            "(rule \"annular_min\" (constraint annular_width (min {:.3}mm)))",
            rules.min_annular.to_mm()
        );
    }
    let _ = writeln!(
        s,
        "(rule \"HV_creepage\" (condition \"A.NetClass == 'HV' && B.NetClass != 'HV'\") (constraint clearance (min {:.3}mm)))",
        creepage.hv_clearance.to_mm()
    );
    s
}
