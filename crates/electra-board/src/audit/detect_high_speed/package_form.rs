//! Through-hole / leaded package violation detector for high-speed nets.

use crate::audit::net_util::{high_speed_net_set, is_clock_like_net};
use crate::audit::policy::AuditPolicy;
use crate::board::Board;
use crate::geom::Point;
use crate::place::{Component, FootprintDef, PackageFormFactor, Role};

pub(crate) fn detect_through_hole_high_speed_violations<S>(
    board: &Board<S>,
    comps: &[Component],
    lib: &[FootprintDef],
    policy: &AuditPolicy,
) -> (usize, Vec<Point>) {
    let hs_nets = high_speed_net_set(board, policy);
    let mut count = 0;
    let mut pts = Vec::new();

    for comp in comps {
        if comp.fp >= lib.len() {
            continue;
        }
        let fp = &lib[comp.fp];
        if fp.package_form_factor != PackageFormFactor::ThroughHole {
            continue;
        }
        let flagged_by_role = matches!(fp.role, Role::ActiveIc | Role::Decoupling);
        let flagged_by_net = comp.nets.iter().any(|n| {
            n.is_some_and(|id| hs_nets.contains(&id) || is_clock_like_net(board, id, policy))
        });

        if flagged_by_role || flagged_by_net {
            count += 1;
            pts.push(comp.placement.pos);
        }
    }
    (count, pts)
}
