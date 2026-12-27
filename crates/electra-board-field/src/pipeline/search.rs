//! Min-layer and min-area outer search wrappers over [`cooptimize_with_audit`].

use electra_board::{
    audit::AuditPolicy,
    board::Board,
    geom::{GridSpec, Nm},
    place::{Component, FootprintDef},
    rules::DesignRules,
};

use super::config::{CoOpt, CoOptHooks, DomainAudit, NoDomainAudit};
use super::cooptimize::cooptimize_with_audit;
use super::metrics::component_clearance_clean;
use super::result::CoOptResult;

/// Find the fewest copper layers in `layer_options` (tried in order) that route the design
/// complete, legal, hard-DRC-clean, and courtyard-clearance-clean using [`CoOptHooks::default`].
#[must_use]
pub fn cooptimize_min_layers(
    nets_template: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    cfg: &CoOpt,
    layer_options: &[usize],
) -> Option<CoOptResult> {
    cooptimize_min_layers_with_audit(
        nets_template,
        comps,
        lib,
        rules,
        cfg,
        &AuditPolicy::default(),
        &NoDomainAudit,
        layer_options,
    )
}

/// Find the fewest copper layers in `layer_options` (tried in order) that route the design
/// complete, legal, hard-DRC-clean, and courtyard-clearance-clean under custom [`CoOptHooks`].
#[must_use]
pub fn cooptimize_min_layers_with(
    nets_template: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    cfg: &CoOpt,
    hooks: &CoOptHooks,
    layer_options: &[usize],
) -> Option<CoOptResult> {
    cooptimize_min_layers_with_audit(
        nets_template,
        comps,
        lib,
        rules,
        cfg,
        &hooks.audit_policy,
        &hooks.domain_audit,
        layer_options,
    )
}

/// Find the fewest copper layers in `layer_options` (tried in order) that route the design
/// complete, legal, hard-DRC-clean, and courtyard-clearance-clean under a static-dispatch
/// [`DomainAudit`].
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn cooptimize_min_layers_with_audit<D: DomainAudit>(
    nets_template: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    cfg: &CoOpt,
    audit_policy: &AuditPolicy,
    domain_audit: &D,
    layer_options: &[usize],
) -> Option<CoOptResult> {
    let mut last: Option<CoOptResult> = None;
    for &nl in layer_options {
        let mut tmpl = nets_template.clone();
        tmpl.spec.nlayers = nl;
        let r = cooptimize_with_audit(
            &tmpl,
            comps.to_vec(),
            lib,
            rules,
            cfg,
            audit_policy,
            domain_audit,
        );
        if r.complete
            && r.legal
            && r.report.hard_drc_clean()
            && component_clearance_clean(&r, lib, cfg)
        {
            return Some(r);
        }
        let better = last
            .as_ref()
            .map(|p| {
                (
                    r.complete,
                    r.legal,
                    component_clearance_clean(&r, lib, cfg),
                    r.report.hard_drc_clean(),
                    std::cmp::Reverse((r.report.risk_score * 1000.0) as i64),
                ) > (
                    p.complete,
                    p.legal,
                    component_clearance_clean(p, lib, cfg),
                    p.report.hard_drc_clean(),
                    std::cmp::Reverse((p.report.risk_score * 1000.0) as i64),
                )
            })
            .unwrap_or(true);
        if better {
            last = Some(r);
        }
    }
    last
}

/// Find the smallest board size in `sizes` (sorted smallest-area first) that routes complete,
/// legal, hard-DRC-clean, and courtyard-clearance-clean using [`CoOptHooks::default`].
#[must_use]
pub fn cooptimize_min_area(
    nets_template: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    cfg: &CoOpt,
    sizes: &[(Nm, Nm)],
) -> Option<CoOptResult> {
    cooptimize_min_area_with_audit(
        nets_template,
        comps,
        lib,
        rules,
        cfg,
        &AuditPolicy::default(),
        &NoDomainAudit,
        sizes,
    )
}

/// Find the smallest board size in `sizes` (sorted smallest-area first) that routes complete,
/// legal, hard-DRC-clean, and courtyard-clearance-clean under custom [`CoOptHooks`].
#[must_use]
pub fn cooptimize_min_area_with(
    nets_template: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    cfg: &CoOpt,
    hooks: &CoOptHooks,
    sizes: &[(Nm, Nm)],
) -> Option<CoOptResult> {
    cooptimize_min_area_with_audit(
        nets_template,
        comps,
        lib,
        rules,
        cfg,
        &hooks.audit_policy,
        &hooks.domain_audit,
        sizes,
    )
}

/// Find the smallest board size in `sizes` (sorted smallest-area first) that routes complete,
/// legal, hard-DRC-clean, and courtyard-clearance-clean under a static-dispatch [`DomainAudit`].
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn cooptimize_min_area_with_audit<D: DomainAudit>(
    nets_template: &Board<GridSpec>,
    comps: &[Component],
    lib: &[FootprintDef],
    rules: &DesignRules,
    cfg: &CoOpt,
    audit_policy: &AuditPolicy,
    domain_audit: &D,
    sizes: &[(Nm, Nm)],
) -> Option<CoOptResult> {
    let mut order: Vec<(Nm, Nm)> = sizes.to_vec();
    order.sort_by_key(|(w, h)| w.0.saturating_mul(h.0));
    let mut best: Option<CoOptResult> = None;
    for (w, h) in order {
        let Ok(spec) = GridSpec::cover(w, h, nets_template.spec.pitch, nets_template.spec.nlayers)
        else {
            continue;
        };
        let mut tmpl = Board::new(spec);
        for n in &nets_template.nets {
            tmpl.add_net(n.name.clone(), n.class);
        }
        let mut c = *cfg;
        c.place.board = (w, h);
        let r = cooptimize_with_audit(
            &tmpl,
            comps.to_vec(),
            lib,
            rules,
            &c,
            audit_policy,
            domain_audit,
        );
        if r.complete
            && r.legal
            && r.report.hard_drc_clean()
            && component_clearance_clean(&r, lib, &c)
        {
            return Some(r);
        }
        let better = best
            .as_ref()
            .map(|p| {
                (
                    r.complete,
                    r.legal,
                    component_clearance_clean(&r, lib, &c),
                    r.report.hard_drc_clean(),
                    std::cmp::Reverse(r.report.risk_score as i64),
                ) > (
                    p.complete,
                    p.legal,
                    component_clearance_clean(p, lib, &c),
                    p.report.hard_drc_clean(),
                    std::cmp::Reverse(p.report.risk_score as i64),
                )
            })
            .unwrap_or(true);
        if better {
            best = Some(r);
        }
    }
    best
}
