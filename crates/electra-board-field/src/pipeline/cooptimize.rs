//! Adversarial place↔route co-optimization loop ([`cooptimize()`] / [`cooptimize_with()`]) and
//! its min-layer / min-area search wrappers.

use std::collections::{BTreeSet, HashMap};

use aequitas::systems::si::quantities::{Length, Power, ThermalConductivity};
use electra_board::{
    audit::{FaultReport, emi_hotspots, rasterize_hotspots_radius, weakness_field},
    board::{Board, NetId},
    cost::PhysicsCost,
    dfm::{
        PadObstacle, chamfer_diagonal_traps, dedup_vias, merge_collinear,
        miter_right_angle_corners, remove_orphan_copper, resolve_diagonal_via_clearance,
        split_track_body_junctions,
    },
    geom::{GridSpec, Nm, Point},
    pipeline::{
        apply_emi_pair_repulsion, block_component_bodies, block_mechanical,
        pad_entry_stubs_for_components, place_to_board, seed_symmetric_groups,
    },
    place::{
        Component, CongestionField, FootprintDef, anneal, component_clearance_violations, energy,
    },
    route::{Grid, NodeId, PathFinderParams, Router},
    rules::DesignRules,
    verify::lvs,
};

use crate::audit::audit_with_policy;
use crate::thermal::{HeatTransferCoefficient, solve_board};

use super::config::{CoOpt, CoOptHooks};
use super::result::CoOptResult;

fn footprint_area_mm2(fp: &FootprintDef) -> f64 {
    let (w, h) = fp.courtyard;
    w.to_mm() * h.to_mm()
}

/// Distinct copper layers carrying tracks or vias on a board.
#[must_use]
pub fn layers_used(board: &Board<GridSpec>) -> usize {
    let mut seen = BTreeSet::new();
    for t in &board.tracks {
        seen.insert(t.layer.0);
    }
    for v in &board.vias {
        seen.insert(v.from.0);
        seen.insert(v.to.0);
    }
    seen.len()
}

/// Count different-net copper occupying the same routing grid cell/layer, or different-net vias
/// occupying the same via column.
#[must_use]
pub fn grid_occupancy_shorts(board: &Board<GridSpec>) -> usize {
    let mut occupied: HashMap<(usize, usize, u16), NetId> = HashMap::new();
    let spec = board.spec;
    let mut shorts = 0;
    let mut mark = |occupied: &mut HashMap<(usize, usize, u16), NetId>,
                    point: Point,
                    layer: u16,
                    net: NetId| {
        let (ix, iy) = spec.cell_of(point);
        match occupied.insert((ix, iy, layer), net) {
            Some(previous) if previous != net => shorts += 1,
            _ => {}
        }
    };
    for track in &board.tracks {
        mark(&mut occupied, track.start, track.layer.0, track.net);
        mark(&mut occupied, track.end, track.layer.0, track.net);
    }

    let mut via_columns: HashMap<(usize, usize), NetId> = HashMap::new();
    for via in &board.vias {
        let (ix, iy) = spec.cell_of(via.pos);
        match via_columns.insert((ix, iy), via.net) {
            Some(previous) if previous != via.net => shorts += 1,
            _ => {}
        }
    }

    shorts
}

fn placement_clearance_clean(comps: &[Component], lib: &[FootprintDef], clearance: Nm) -> bool {
    component_clearance_violations(comps, lib, clearance).is_empty()
}

fn component_clearance_clean(r: &CoOptResult, lib: &[FootprintDef], cfg: &CoOpt) -> bool {
    placement_clearance_clean(&r.comps, lib, cfg.place.courtyard_clearance)
}

/// Steepest-descent area-density equalisation along `-∇ψ` (ePlace / RePlAce), gated by
/// placement energy and courtyard clearance.
pub fn apply_density_equalization(
    spec: GridSpec,
    comps: &mut [Component],
    lib: &[FootprintDef],
    movable: &[usize],
    cfg: &CoOpt,
) {
    if spec.is_empty() {
        return;
    }
    let w_mm = cfg.place.board.0.to_mm();
    let h_mm = cfg.place.board.1.to_mm();
    let m_mm = cfg.place.margin.to_mm();
    let pitch_mm = spec.pitch.to_mm().max(1e-6);
    let k_eff = ThermalConductivity::from_base(20.0);
    let thickness = Length::from_base(1.6e-3);
    let h_conv = HeatTransferCoefficient::from_base(10.0);

    for step in 0..24 {
        let dfield = solve_board(
            spec,
            comps,
            lib,
            |fp| Power::from_base(footprint_area_mm2(fp)),
            k_eff,
            thickness,
            h_conv,
            150,
        );
        let dpeak = dfield.peak().into_base();
        if !dpeak.is_finite() || dpeak <= 0.0 {
            break;
        }
        let step_mm = 3.0 / (1.0 + 0.12 * step as f64);
        let obj = |cs: &[Component]| -> f64 {
            let e = energy(cs, lib, &cfg.place, None).total;
            let psi: f64 = cs
                .iter()
                .map(|c| {
                    let (ix, iy) = spec.cell_of(c.placement.pos);
                    dfield.temp_rise[iy * spec.nx + ix].into_base() / dpeak
                })
                .sum();
            e + cfg.density_weight * psi * 3.0
        };
        let mut cur_obj = obj(comps);
        for &idx in movable {
            let Some(comp) = comps.get(idx) else {
                continue;
            };
            let Some(fp) = lib.get(comp.fp) else {
                continue;
            };
            let prev = comp.placement;
            let (ix, iy) = spec.cell_of(prev.pos);
            let ix0 = ix.saturating_sub(1);
            let ix1 = (ix + 1).min(spec.nx - 1);
            let iy0 = iy.saturating_sub(1);
            let iy1 = (iy + 1).min(spec.ny - 1);
            let gx = (dfield.temp_rise[iy * spec.nx + ix1].into_base()
                - dfield.temp_rise[iy * spec.nx + ix0].into_base())
                / ((ix1.saturating_sub(ix0)).max(1) as f64 * pitch_mm);
            let gy = (dfield.temp_rise[iy1 * spec.nx + ix].into_base()
                - dfield.temp_rise[iy0 * spec.nx + ix].into_base())
                / ((iy1.saturating_sub(iy0)).max(1) as f64 * pitch_mm);
            let gmag = (gx * gx + gy * gy).sqrt();
            if gmag <= 1e-9 {
                continue;
            }
            let (cw, ch) = prev.rot.apply_size(fp.courtyard);
            let hw = cw.to_mm() * 0.5;
            let hh = ch.to_mm() * 0.5;
            let lo_x = m_mm + hw;
            let hi_x = w_mm - m_mm - hw;
            let lo_y = m_mm + hh;
            let hi_y = h_mm - m_mm - hh;
            let nx =
                (prev.pos.x.to_mm() - (gx / gmag) * step_mm).clamp(lo_x.min(hi_x), hi_x.max(lo_x));
            let ny =
                (prev.pos.y.to_mm() - (gy / gmag) * step_mm).clamp(lo_y.min(hi_y), hi_y.max(lo_y));
            comps[idx].placement.pos = Point::new(Nm::from_mm(nx), Nm::from_mm(ny));
            let cand_obj = obj(comps);
            if cand_obj < cur_obj
                && placement_clearance_clean(comps, lib, cfg.place.courtyard_clearance)
            {
                cur_obj = cand_obj;
            } else {
                comps[idx].placement = prev;
            }
        }
    }
}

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
    cooptimize_min_layers_with(
        nets_template,
        comps,
        lib,
        rules,
        cfg,
        &CoOptHooks::default(),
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
    let mut last: Option<CoOptResult> = None;
    for &nl in layer_options {
        let mut tmpl = nets_template.clone();
        tmpl.spec.nlayers = nl;
        let r = cooptimize_with(&tmpl, comps.to_vec(), lib, rules, cfg, hooks);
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
    cooptimize_min_area_with(
        nets_template,
        comps,
        lib,
        rules,
        cfg,
        &CoOptHooks::default(),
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
        let r = cooptimize_with(&tmpl, comps.to_vec(), lib, rules, &c, hooks);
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

/// Run the adversarial place↔route co-optimization loop using [`CoOptHooks::default`].
///
/// # Panics
///
/// Panics if internally generated grid fields have inconsistent lengths.
#[must_use]
pub fn cooptimize(
    nets_template: &Board<GridSpec>,
    comps: Vec<Component>,
    lib: &[FootprintDef],
    rules: &DesignRules,
    cfg: &CoOpt,
) -> CoOptResult {
    cooptimize_with(
        nets_template,
        comps,
        lib,
        rules,
        cfg,
        &CoOptHooks::default(),
    )
}

/// Run the adversarial place↔route co-optimization loop under custom [`CoOptHooks`], coupling
/// routing congestion, critic weakness (including any caller domain-audit overlay), thermal
/// hotspots, EMI proximity, and component area density back into placement.
///
/// # Panics
///
/// Panics if internally generated grid fields have inconsistent lengths.
#[must_use]
pub fn cooptimize_with(
    nets_template: &Board<GridSpec>,
    mut comps: Vec<Component>,
    lib: &[FootprintDef],
    rules: &DesignRules,
    cfg: &CoOpt,
    hooks: &CoOptHooks,
) -> CoOptResult {
    let spec = nets_template.spec;
    let movable: Vec<usize> = (0..comps.len()).filter(|&i| !comps[i].locked).collect();
    let mut feedback: Option<CongestionField> = None;

    type Score = (
        bool,
        bool,
        bool,
        bool,
        bool,
        std::cmp::Reverse<i64>,
        std::cmp::Reverse<i64>,
        std::cmp::Reverse<i64>,
        std::cmp::Reverse<i64>,
    );
    let mut best: Option<(Board<GridSpec>, Vec<Component>, FaultReport, Score)> = None;
    let mut stale = 0usize;
    let mut rounds_run = 0usize;

    if cfg.seed_groups {
        seed_symmetric_groups(&mut comps, lib, &movable, &cfg.place);
    }

    let k_eff = ThermalConductivity::from_base(20.0);
    let thickness = Length::from_base(1.6e-3);
    let h_conv = HeatTransferCoefficient::from_base(10.0);

    for round in 0..=cfg.rounds {
        rounds_run += 1;
        if round > 0 && cfg.emi_weight > 0.0 {
            apply_emi_pair_repulsion(
                nets_template,
                &mut comps,
                lib,
                &movable,
                &cfg.place,
                Nm::from_mm(6.0),
            );
        }
        if round > 0 {
            anneal(
                &mut comps,
                lib,
                &cfg.place,
                &movable,
                &cfg.anneal,
                feedback.as_ref(),
            );
            if cfg.density_weight > 0.0 {
                apply_density_equalization(spec, &mut comps, lib, &movable, cfg);
            }
        }

        let mut rb = nets_template.clone();
        let inputs = place_to_board(&mut rb, &comps, lib, rules);
        let cost = PhysicsCost::new(
            spec,
            &rb,
            rules,
            cfg.creepage,
            cfg.creepage_weight,
            cfg.affinity_weight,
        );
        let mut grid = Grid::new(spec);
        grid.set_diagonal_routing(rules.diagonal_routing);
        let sep = rules.signal_track.0 + rules.min_clearance.0;
        let clearance_cells = (sep + spec.pitch.0 - 1) / spec.pitch.0;
        grid.set_clearance_radius((clearance_cells - 1).max(0) as usize);
        grid.set_via_clearance_limit(rules.via_diameter() + rules.min_clearance);
        let widest_track = rules
            .signal_track
            .0
            .max(rules.hv_track.0)
            .max(rules.power_track.0);
        grid.reserve_edge(Nm(rules.edge_clearance.0 + widest_track / 2));
        block_component_bodies(&mut grid, &comps, lib, spec, rules);
        block_mechanical(&mut grid, spec);
        for v in &rb.vias {
            let (ix, iy) = spec.cell_of(v.pos);
            grid.set_via(NodeId(spec.node_index(ix, iy, 0)), v.net.0 as i32);
        }

        let mut router = Router::new(grid, cost).with_params(PathFinderParams {
            max_iter: cfg.pathfinder_max_iter,
            ..Default::default()
        });
        let outcome = router.route_with_obstacles(&inputs.terminals, &inputs.obstacles);
        router.apply_to_board(&mut rb, &inputs.terminals, &outcome, rules);

        dedup_vias(&mut rb, |lo, hi| rules.resolve_via(lo, hi, spec.nlayers));
        merge_collinear(&mut rb);
        chamfer_diagonal_traps(&mut rb);
        merge_collinear(&mut rb);
        resolve_diagonal_via_clearance(&mut rb, rules.min_clearance);
        merge_collinear(&mut rb);

        let dfm_obstacles: Vec<PadObstacle> = comps
            .iter()
            .filter(|c| c.fp < lib.len())
            .flat_map(|c| {
                let fp = &lib[c.fp];
                fp.pads.iter().enumerate().map(move |(k, pad)| {
                    let (pw, ph) = c.placement.rot.apply_size(pad.size);
                    let half_diag = ((pw.0 as f64).hypot(ph.0 as f64) * 0.5).ceil() as i64;
                    PadObstacle {
                        pos: c.pad_pos(lib, k),
                        radius: Nm(half_diag),
                        net: c.nets.get(k).copied().flatten(),
                    }
                })
            })
            .collect();
        miter_right_angle_corners(
            &mut rb,
            rules.signal_track,
            &dfm_obstacles,
            rules.min_clearance,
        );
        split_track_body_junctions(&mut rb);
        pad_entry_stubs_for_components(&mut rb, &comps, lib, rules);
        split_track_body_junctions(&mut rb);
        remove_orphan_copper(&mut rb);

        let mut report = audit_with_policy(&rb, &comps, lib, rules, &hooks.audit_policy);
        if let Some(domain_audit) = hooks.domain_audit {
            domain_audit(&rb, &comps, lib, rules, &mut report);
        }
        let cong = router.grid().congestion_field();
        let weak = weakness_field(&report, spec, 1.0);

        let tfield = solve_board(
            spec,
            &comps,
            lib,
            cfg.dissipation,
            k_eff,
            thickness,
            h_conv,
            150,
        );
        let tpeak = tfield.peak().into_base();
        let thermal_per_column: Vec<f32> = if tpeak > 0.0 {
            tfield
                .temp_rise
                .iter()
                .map(|rise| (rise.into_base() / tpeak) as f32)
                .collect()
        } else {
            vec![0.0; spec.nx * spec.ny]
        };

        let emi_points = emi_hotspots(&rb, Nm::from_mm(6.0));
        let emi = rasterize_hotspots_radius(&emi_points, spec, Nm::from_mm(3.0), 1.0);

        let dfield = solve_board(
            spec,
            &comps,
            lib,
            |fp| Power::from_base(footprint_area_mm2(fp)),
            k_eff,
            thickness,
            h_conv,
            150,
        );
        let dpeak = dfield.peak().into_base();
        let density_per_column: Vec<f32> = if dpeak > 0.0 {
            dfield
                .temp_rise
                .iter()
                .map(|d| (d.into_base() / dpeak) as f32)
                .collect()
        } else {
            vec![0.0; spec.nx * spec.ny]
        };

        let fw = cfg.feedback_weight as f32;
        let tw = cfg.thermal_weight as f32;
        let ew = cfg.emi_weight as f32;
        let dw = cfg.density_weight as f32;
        let per_column: Vec<f32> = (0..cong.len())
            .map(|i| {
                cong[i] * fw
                    + weak.per_column[i] * 40.0 * fw
                    + thermal_per_column[i] * tw
                    + emi.per_column[i] * ew
                    + density_per_column[i] * dw
            })
            .collect();
        feedback = Some(CongestionField {
            spec,
            per_column,
            weight: 1.0,
        });

        let tpeak_term = if cfg.thermal_weight > 0.0 {
            std::cmp::Reverse((tpeak * 1000.0) as i64)
        } else {
            std::cmp::Reverse(0)
        };
        let emi_term = if cfg.emi_weight > 0.0 {
            std::cmp::Reverse(emi_points.len() as i64)
        } else {
            std::cmp::Reverse(0)
        };
        let density_term = if cfg.density_weight > 0.0 {
            std::cmp::Reverse((dpeak * 1000.0) as i64)
        } else {
            std::cmp::Reverse(0)
        };

        let connected = lvs(&rb).opens.is_empty();
        let score: Score = (
            connected,
            outcome.legal,
            placement_clearance_clean(&comps, lib, cfg.place.courtyard_clearance),
            grid_occupancy_shorts(&rb) == 0,
            report.hard_drc_clean(),
            emi_term,
            tpeak_term,
            std::cmp::Reverse((report.risk_score * 1000.0) as i64),
            density_term,
        );
        let improved = best.as_ref().map(|(_, _, _, s)| score > *s).unwrap_or(true);
        if improved {
            best = Some((rb, comps.clone(), report, score));
            stale = 0;
        } else {
            stale += 1;
            if stale >= cfg.patience {
                break;
            }
        }
    }

    let (board, comps, report, score) =
        best.expect("invariant: at least round 0 executes in cooptimize");
    let used = layers_used(&board);
    CoOptResult {
        board,
        comps,
        report,
        legal: score.1,
        complete: score.0,
        rounds_run,
        layer_count: spec.nlayers,
        layers_used: used,
    }
}
