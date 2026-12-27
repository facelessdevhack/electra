//! `.kicad_pro` emission — minimal KiCad project descriptor without external JSON deps.

use std::fmt::Write as _;

use crate::rules::DesignRules;

/// Escape and quote `text` as a JSON string literal (matching `electra-review`'s JSON writer).
#[must_use]
pub fn escape_json_string(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c < ' ' => {
                let _ = write!(out, "\\u{:04x}", u32::from(c));
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// Emit a minimal KiCad project (`.kicad_pro`) for `basename` that declares library-sync checks
/// as ignored and exports the committed [`DesignRules`] floors.
#[must_use]
pub fn write_kicad_pro(basename: &str, rules: &DesignRules) -> String {
    let r = rules;
    let filename = escape_json_string(&format!("{basename}.kicad_pro"));
    format!(
        concat!(
            "{{\n",
            "  \"board\": {{\n",
            "    \"design_settings\": {{\n",
            "      \"rule_severities\": {{\n",
            "        \"lib_footprint_issues\": \"ignore\",\n",
            "        \"lib_footprint_mismatch\": \"ignore\"\n",
            "      }},\n",
            "      \"rules\": {{\n",
            "        \"min_clearance\": {:.3},\n",
            "        \"min_copper_edge_clearance\": {:.3},\n",
            "        \"min_hole_clearance\": {:.3},\n",
            "        \"min_hole_to_hole\": {:.3},\n",
            "        \"min_microvia_diameter\": {:.3},\n",
            "        \"min_microvia_drill\": {:.3},\n",
            "        \"min_through_hole_diameter\": {:.3},\n",
            "        \"min_track_width\": {:.3},\n",
            "        \"min_via_annular_width\": {:.3},\n",
            "        \"min_via_diameter\": {:.3}\n",
            "      }}\n",
            "    }}\n",
            "  }},\n",
            "  \"erc\": {{\n",
            "    \"rule_severities\": {{\n",
            "      \"lib_symbol_issues\": \"ignore\"\n",
            "    }}\n",
            "  }},\n",
            "  \"meta\": {{\n",
            "    \"filename\": {filename},\n",
            "    \"version\": 3\n",
            "  }}\n",
            "}}\n",
        ),
        r.min_clearance.to_mm(),
        r.edge_clearance.to_mm(),
        r.hole_clearance().to_mm(),
        r.min_via_drill.to_mm(),
        r.microvia_diameter().to_mm(),
        r.microvia_drill.to_mm(),
        r.min_via_drill.to_mm(),
        r.min_track.to_mm(),
        r.min_annular.to_mm(),
        r.via_diameter().to_mm(),
        filename = filename,
    )
}
