//! Fabrication-readiness verification (imported exact footprints vs. synthesized abstractions).

use std::collections::BTreeSet;

use crate::place::component::Component;
use crate::place::footprint::FootprintDef;

/// Fabrication-readiness findings over the placed components.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct FabReadiness {
    /// Components placed on a real (imported, pin-named) manufacturer footprint.
    pub exact: usize,
    /// Components placed on a synthesized abstraction footprint (no pin map).
    pub abstraction: usize,
    /// Distinct abstraction footprint names still in use.
    pub abstraction_footprints: Vec<String>,
    /// True only when every component is on a real footprint and at least one component exists.
    pub ready: bool,
}

/// Whether `fp` carries pin identifiers (`pad_names`), distinguishing real imported footprints
/// from synthesized abstractions.
#[must_use]
pub fn is_exact_footprint(fp: &FootprintDef) -> bool {
    !fp.pad_names.is_empty()
}

/// Assess whether the placed design is fabrication-ready (all components on exact imported
/// footprints).
#[must_use]
pub fn fabrication_readiness(comps: &[Component], lib: &[FootprintDef]) -> FabReadiness {
    let mut r = FabReadiness::default();
    let mut seen: BTreeSet<usize> = BTreeSet::new();
    for c in comps {
        let fp = &lib[c.fp];
        if is_exact_footprint(fp) {
            r.exact += 1;
        } else {
            r.abstraction += 1;
            if seen.insert(c.fp) {
                r.abstraction_footprints.push(fp.name.clone());
            }
        }
    }
    r.ready = r.abstraction == 0 && r.exact > 0;
    r
}
