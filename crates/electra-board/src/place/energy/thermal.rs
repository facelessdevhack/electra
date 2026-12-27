//! Thermal-spread and airflow-blockage energy terms.

use std::collections::BTreeMap;

use super::config::{EnergyTerms, PlaceConfig};
use super::geom::{nearest_board_edge_point, segment_intersects_rect};
use crate::geom::{Nm, Point};
use crate::place::Role;
use crate::place::component::Component;
use crate::place::footprint::FootprintDef;

#[allow(clippy::too_many_arguments)]
pub(super) fn accumulate_thermal(
    t: &mut EnergyTerms,
    active: &[Point],
    comps: &[Component],
    lib: &[FootprintDef],
    cfg: &PlaceConfig,
    w: f64,
    h: f64,
    half_clear: Nm,
) {
    let ts = cfg.thermal_spacing.to_mm();
    for i in 0..active.len() {
        for j in (i + 1)..active.len() {
            let d = active[i].euclid_nm(active[j]) * 1.0e-6;
            t.thermal += (ts - d).max(0.0);
        }
    }

    let board_diag = (w * w + h * h).sqrt();
    {
        let mut fp_positions: BTreeMap<usize, Vec<Point>> = BTreeMap::new();
        for c in comps {
            if matches!(lib[c.fp].role, Role::ActiveIc) {
                fp_positions.entry(c.fp).or_default().push(c.placement.pos);
            }
        }
        for positions in fp_positions.values() {
            if positions.len() < 2 {
                continue;
            }
            let mut min_d = f64::INFINITY;
            for i in 0..positions.len() {
                for j in (i + 1)..positions.len() {
                    let d = positions[i].euclid_nm(positions[j]) * 1.0e-6;
                    min_d = min_d.min(d);
                }
            }
            t.ic_spread += board_diag / (min_d + 1.0);
        }
    }

    for (hot_idx, hot) in comps.iter().enumerate() {
        if !matches!(lib[hot.fp].role, Role::ActiveIc | Role::Power) {
            continue;
        }
        let inlet = nearest_board_edge_point(hot.placement.pos, w, h);
        for (block_idx, blocker) in comps.iter().enumerate() {
            if hot_idx == block_idx || !matches!(lib[blocker.fp].role, Role::Connector) {
                continue;
            }
            if segment_intersects_rect(
                inlet,
                hot.placement.pos,
                blocker.courtyard(lib).inflate(half_clear),
            ) {
                t.airflow_blockage += 1.0;
            }
        }
    }
}
