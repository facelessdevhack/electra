//! Track and via emission from a [`RouteOutcome`] onto a [`Board<GridSpec>`], plus via-column helpers.

use std::collections::{BTreeMap, BTreeSet, HashSet};

use crate::board::{Board, LayerId, Track, Via};
use crate::cost::RoutingCost;
use crate::dfm::ResolvedVia;
use crate::geom::GridSpec;
use crate::route::grid::NodeId;
use crate::route::pathfinder::{NetRoute, NetTerminals, RouteOutcome, Router};
use crate::rules::DesignRules;

/// The endpoints of a route's via edges (layer-changing edges), reported on the
/// lower-indexed node so the via's column can be claimed / released.
pub(super) fn via_nodes(route: &NetRoute, spec: &GridSpec) -> Vec<NodeId> {
    route
        .edges
        .iter()
        .filter_map(|&(a, b)| {
            let (_, _, la) = spec.node_coords(a.0);
            let (_, _, lb) = spec.node_coords(b.0);
            (la != lb).then_some(a)
        })
        .collect()
}

/// The "shadow" nodes of a route's vias: every layer-node in a via's column that the
/// route does not already occupy.
pub(super) fn via_shadow_nodes(route: &NetRoute, spec: &GridSpec) -> Vec<NodeId> {
    let own: HashSet<NodeId> = route.nodes.iter().copied().collect();
    let mut cols: BTreeSet<usize> = BTreeSet::new();
    for vn in via_nodes(route, spec) {
        let (ix, iy, _) = spec.node_coords(vn.0);
        cols.insert(iy * spec.nx + ix);
    }
    let mut out = Vec::new();
    for col in cols {
        let (ix, iy) = (col % spec.nx, col / spec.nx);
        for layer in 0..spec.nlayers {
            let n = NodeId(spec.node_index(ix, iy, layer));
            if !own.contains(&n) {
                out.push(n);
            }
        }
    }
    out
}

impl<C: RoutingCost> Router<C> {
    /// Emit the routed tracks and vias of an outcome onto a board, using the design-rule
    /// widths and via policy.
    pub fn apply_to_board(
        &self,
        board: &mut Board<GridSpec>,
        nets: &[NetTerminals],
        outcome: &RouteOutcome,
        rules: &DesignRules,
    ) {
        let spec = *self.grid.spec();
        for (net, route) in nets.iter().zip(&outcome.routes) {
            let width = rules.track_for(net.class);
            let mut col_span: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
            let mut via_cols: BTreeSet<usize> = BTreeSet::new();
            for &n in &route.nodes {
                let (ix, iy, l) = spec.node_coords(n.0);
                let e = col_span.entry(iy * spec.nx + ix).or_insert((l, l));
                e.0 = e.0.min(l);
                e.1 = e.1.max(l);
            }
            for &(a, b) in &route.edges {
                let (ax, ay, al) = spec.node_coords(a.0);
                let (bx, by, bl) = spec.node_coords(b.0);
                if al == bl {
                    board.tracks.push(Track {
                        start: spec.point_of(ax, ay),
                        end: spec.point_of(bx, by),
                        width,
                        layer: LayerId(al as u16),
                        net: net.net,
                    });
                } else {
                    via_cols.insert(ay * spec.nx + ax);
                }
            }
            for col in via_cols {
                let (ix, iy) = (col % spec.nx, col / spec.nx);
                let (lo, hi) = col_span.get(&col).copied().unwrap_or((0, spec.nlayers - 1));
                let ResolvedVia {
                    from,
                    to,
                    kind,
                    drill,
                    diameter,
                } = rules.resolve_via(LayerId(lo as u16), LayerId(hi as u16), spec.nlayers);
                board.vias.push(Via {
                    pos: spec.point_of(ix, iy),
                    drill,
                    diameter,
                    net: net.net,
                    from,
                    to,
                    kind,
                    filled: false,
                });
            }
        }
    }
}
