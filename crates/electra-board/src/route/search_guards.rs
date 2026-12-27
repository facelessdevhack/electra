//! Diagonal-routing geometry guards for the A* search.
//!
//! These predicates detect physically invalid diagonal moves and via placements that the
//! occupancy bit-field cannot catch — specifically, cases where a diagonal segment's interior
//! geometry would clip a foreign net's track corner or via column, even though neither node
//! of the diagonal is occupied by the foreign net.

use crate::geom::dist_point_seg_nm;
use crate::route::grid::{Grid, NO_OWNER, NO_VIA, NodeId};

/// Centerline-distance budget (in nanometres, as `i64`) used by the converse diagonal-track /
/// via-placement guard in [`via_clips_foreign_diagonal_track`].
pub(super) const DIAGONAL_VIA_CLEARANCE_BUDGET_NM: i64 = 435_000;

/// Guard: a diagonal move from `u` to `v` would cross the interior of a foreign net's
/// axis-aligned track edge.
pub(super) fn diagonal_crosses_foreign_edge(
    grid: &Grid,
    u: (usize, usize, usize),
    v: (usize, usize, usize),
    net_id: i32,
) -> bool {
    if u.2 != v.2 || u.0 == v.0 || u.1 == v.1 {
        return false;
    }
    let spec = grid.spec();
    let a = NodeId(spec.node_index(u.0, v.1, u.2));
    let b = NodeId(spec.node_index(v.0, u.1, u.2));
    let owner_a = grid.owner(a);
    owner_a != NO_OWNER && owner_a != net_id && owner_a == grid.owner(b)
}

/// Guard: a diagonal move from `u` to `v` passes beside a foreign via column at one of the
/// two intermediate corner cells.
pub(super) fn diagonal_passes_foreign_via_corner(
    grid: &Grid,
    u: (usize, usize, usize),
    v: (usize, usize, usize),
    net_id: i32,
) -> bool {
    if u.2 != v.2 || u.0 == v.0 || u.1 == v.1 {
        return false;
    }
    let spec = grid.spec();
    let corners = [
        NodeId(spec.node_index(u.0, v.1, u.2)),
        NodeId(spec.node_index(v.0, u.1, u.2)),
    ];
    corners.iter().any(|&corner| {
        let owner = grid.via_owner(corner);
        owner != NO_VIA && owner != net_id
    })
}

/// Converse guard for the foreign-diagonal ↔ via-placement case the corner-cell check cannot
/// gate. Checks the four cardinal neighbour pairs `(W↔N, N↔E, E↔S, S↔W)` around column `v`
/// for a same-foreign-net diagonal segment closer than `budget_nm`.
pub(super) fn via_clips_foreign_diagonal_track(
    grid: &Grid,
    v: (usize, usize, usize),
    net_id: i32,
    budget_nm: i64,
) -> bool {
    let (cx, cy, cl) = v;
    let spec = grid.spec();
    if cl >= spec.nlayers {
        return false;
    }
    let nx = spec.nx as i64;
    let ny = spec.ny as i64;
    let cx_i = cx as i64;
    let cy_i = cy as i64;
    let pairs = [
        (cx_i - 1, cy_i, cx_i, cy_i + 1), // W ↔ N
        (cx_i, cy_i + 1, cx_i + 1, cy_i), // N ↔ E
        (cx_i + 1, cy_i, cx_i, cy_i - 1), // E ↔ S
        (cx_i, cy_i - 1, cx_i - 1, cy_i), // S ↔ W
    ];
    for (ax, ay, bx, by) in pairs {
        if ax < 0 || bx < 0 || ay < 0 || by < 0 || ax >= nx || bx >= nx || ay >= ny || by >= ny {
            continue;
        }
        let n_a = NodeId(spec.node_index(ax as usize, ay as usize, cl));
        let n_b = NodeId(spec.node_index(bx as usize, by as usize, cl));
        let owner_a = grid.owner(n_a);
        let owner_b = grid.owner(n_b);
        if owner_a == NO_OWNER || owner_b == NO_OWNER || owner_a != owner_b || owner_a == net_id {
            continue;
        }
        let p_a = spec.point_of(ax as usize, ay as usize);
        let p_b = spec.point_of(bx as usize, by as usize);
        let p_col = spec.point_of(cx, cy);
        let d_nm = dist_point_seg_nm(p_col, p_a, p_b) as i64;
        if d_nm < budget_nm {
            return true;
        }
    }
    false
}

/// Guard: a diagonal move from `u` to `v` passes beside a foreign track at one of the two
/// intermediate corner cells.
pub(super) fn diagonal_passes_foreign_track_corner(
    grid: &Grid,
    u: (usize, usize, usize),
    v: (usize, usize, usize),
    net_id: i32,
) -> bool {
    if u.2 != v.2 || u.0 == v.0 || u.1 == v.1 {
        return false;
    }
    let spec = grid.spec();
    let corners = [
        NodeId(spec.node_index(u.0, v.1, u.2)),
        NodeId(spec.node_index(v.0, u.1, u.2)),
    ];
    corners.iter().any(|&corner| {
        let owner = grid.owner(corner);
        owner != NO_OWNER && owner != net_id
    })
}
