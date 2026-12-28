//! Transmission-line length (λ/10 rule) violation detector.

use std::collections::BTreeMap;

use aequitas::systems::si::constants::SPEED_OF_LIGHT;

use crate::audit::net_util::{high_speed_net_set, is_clock_like_net, track_midpoint};
use crate::audit::policy::AuditPolicy;
use crate::board::{Board, NetId};
use crate::geom::{MeasuredNm, Point};
use crate::rules::DesignRules;
use aequitas::systems::si::{quantities::Length, units::Nanometer};

pub(crate) fn detect_transmission_line_length_violations<S>(
    board: &Board<S>,
    rules: &DesignRules,
    policy: &AuditPolicy,
) -> (usize, Vec<Point>) {
    let freq = rules.high_speed_frequency.into_base();
    if freq <= 0.0 {
        return (0, Vec::new());
    }
    let hs_nets = high_speed_net_set(board, policy);
    let er_eff = rules.dielectric_er.into_base().max(1.0);
    let limit: Length = SPEED_OF_LIGHT / (rules.high_speed_frequency * 10.0 * er_eff.sqrt());
    let lambda_10_nm = MeasuredNm::from_nm(limit.in_unit::<Nanometer>());

    let mut nets: BTreeMap<NetId, (MeasuredNm, Point)> = BTreeMap::new();
    for t in &board.tracks {
        if !hs_nets.contains(&t.net) && !is_clock_like_net(board, t.net, policy) {
            continue;
        }
        let entry = nets
            .entry(t.net)
            .or_insert((MeasuredNm::ZERO, track_midpoint(t)));
        entry.0 = entry.0 + t.start.distance(t.end);
    }

    let mut count = 0;
    let mut pts = Vec::new();
    for (total_nm, hotspot) in nets.values() {
        if *total_nm > lambda_10_nm {
            count += 1;
            pts.push(*hotspot);
        }
    }
    (count, pts)
}
