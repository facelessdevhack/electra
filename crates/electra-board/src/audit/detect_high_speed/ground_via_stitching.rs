//! Ground-via stitching density and signal-via return-count violation detectors.

use crate::audit::net_util::{high_speed_net_set, is_clock_like_net};
use crate::audit::policy::AuditPolicy;
use crate::board::{Board, NetClassKind};
use crate::geom::MeasuredNm;
use crate::geom::{Nm, Point};
use crate::rules::DesignRules;

pub(crate) fn detect_ground_via_stitching_violations<S>(
    board: &Board<S>,
    rules: &DesignRules,
    policy: &AuditPolicy,
) -> (usize, Vec<Point>) {
    let spacing_nm = rules.max_ground_via_stitching_spacing.measured();
    if spacing_nm <= MeasuredNm::ZERO {
        return (0, Vec::new());
    }

    let hs_nets = high_speed_net_set(board, policy);
    let ground_via_pts: Vec<Point> = board
        .vias
        .iter()
        .filter(|v| board.class_of(v.net) == NetClassKind::Ground)
        .map(|v| v.pos)
        .collect();

    let mut count = 0;
    let mut pts = Vec::new();

    for t in &board.tracks {
        if !hs_nets.contains(&t.net) && !is_clock_like_net(board, t.net, policy) {
            continue;
        }
        let seg_len = t.start.distance(t.end);
        let n_samples = ((seg_len.ratio(spacing_nm * 0.5)).ceil() as usize).max(1);
        let mut failed_at: Option<Point> = None;
        for i in 0..=n_samples {
            let frac = i as f64 / n_samples as f64;
            let sample = Point::new(
                Nm((t.start.x.0 as f64 + (t.end.x.0 - t.start.x.0) as f64 * frac) as i64),
                Nm((t.start.y.0 as f64 + (t.end.y.0 - t.start.y.0) as f64 * frac) as i64),
            );
            let nearest = ground_via_pts
                .iter()
                .fold(MeasuredNm::INFINITY, |acc, &g| acc.min(sample.distance(g)));
            if nearest > spacing_nm {
                failed_at = Some(sample);
                break;
            }
        }
        if let Some(vp) = failed_at {
            count += 1;
            pts.push(vp);
        }
    }
    (count, pts)
}

pub(crate) fn detect_high_speed_via_return_count_violations<S>(
    board: &Board<S>,
    rules: &DesignRules,
    policy: &AuditPolicy,
) -> (usize, Vec<Point>) {
    if rules.min_signal_via_return_count == 0 {
        return (0, Vec::new());
    }
    let hs_nets = high_speed_net_set(board, policy);
    let max_dist = rules.high_speed_transition_ground_via_distance.measured();
    let min_count = rules.min_signal_via_return_count;

    let ground_transition_vias: Vec<Point> = board
        .vias
        .iter()
        .filter(|v| v.from != v.to && board.class_of(v.net) == NetClassKind::Ground)
        .map(|v| v.pos)
        .collect();

    let mut count = 0;
    let mut pts = Vec::new();

    for via in &board.vias {
        if via.from == via.to
            || (!hs_nets.contains(&via.net) && !is_clock_like_net(board, via.net, policy))
        {
            continue;
        }
        let return_count = ground_transition_vias
            .iter()
            .filter(|&&g| via.pos.distance(g) <= max_dist)
            .count();
        if return_count < min_count {
            count += 1;
            pts.push(via.pos);
        }
    }
    (count, pts)
}
