//! Placement/routing quality metrics and ePlace/RePlAce density equalization.

use std::collections::{BTreeSet, HashMap};

use aequitas::systems::si::quantities::{Length, Power, ThermalConductivity};
use electra_board::{
    board::{Board, NetId},
    geom::{GridSpec, Nm, Point},
    place::{Component, FootprintDef, component_clearance_violations, energy},
};

use crate::thermal::{HeatTransferCoefficient, solve_board};

use super::config::CoOpt;
use super::result::CoOptResult;

pub(super) fn footprint_area_mm2(fp: &FootprintDef) -> f64 {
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

pub(super) fn placement_clearance_clean(
    comps: &[Component],
    lib: &[FootprintDef],
    clearance: Nm,
) -> bool {
    component_clearance_violations(comps, lib, clearance).is_empty()
}

pub(super) fn component_clearance_clean(
    r: &CoOptResult,
    lib: &[FootprintDef],
    cfg: &CoOpt,
) -> bool {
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
