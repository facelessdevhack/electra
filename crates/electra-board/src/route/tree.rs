//! Prim-style (power / ground) + chain-tip (signal / HV) tree-growth helpers for the
//! PathFinder routing loop.

use std::collections::HashSet;

use crate::board::NetClassKind;
use crate::cost::RoutingCost;
use crate::route::grid::NodeId;
use crate::route::pathfinder::{NetRoute, NetTerminals, Router};
use crate::route::search::{Scratch, grow_tree};

impl<C: RoutingCost> Router<C> {
    /// Route a single net. Power / ground nets use Prim-style tree growth. Signal / HV nets use
    /// chain-tip growth so multi-terminal high-speed nets prefer daisy-chain topology over stubs.
    pub(super) fn route_one(
        &self,
        net: &NetTerminals,
        forbidden: &HashSet<NodeId>,
        via_forbidden: &HashSet<NodeId>,
        present: f64,
        scratch: &mut Scratch,
    ) -> NetRoute {
        let mut route = NetRoute::default();
        if net.terminal_groups.is_empty() {
            route.connected = true;
            return route;
        }
        let mut tree: HashSet<NodeId> = HashSet::new();
        for &node in &net.terminal_groups[0] {
            if tree.insert(node) {
                route.nodes.push(node);
            }
        }

        let mut remaining_groups: Vec<usize> = (1..net.terminal_groups.len()).collect();
        let mut chain_sources: HashSet<NodeId> = tree.clone();
        let high_speed_chain = matches!(net.class, NetClassKind::Hv | NetClassKind::Signal);
        route.connected = true;

        while !remaining_groups.is_empty() {
            let remaining: HashSet<NodeId> = remaining_groups
                .iter()
                .flat_map(|&group| net.terminal_groups[group].iter().copied())
                .filter(|node| !tree.contains(node))
                .collect();
            if remaining.is_empty() {
                break;
            }
            let sources = if high_speed_chain {
                &chain_sources
            } else {
                &tree
            };
            let chain_forbidden;
            let search_forbidden = if high_speed_chain {
                chain_forbidden = {
                    let mut f = forbidden.clone();
                    for node in tree.difference(&chain_sources) {
                        f.insert(*node);
                    }
                    f
                };
                &chain_forbidden
            } else {
                forbidden
            };
            let path = grow_tree(
                &self.grid,
                &self.cost,
                net.class,
                net.net.0 as i32,
                sources,
                &remaining,
                search_forbidden,
                via_forbidden,
                present,
                scratch,
            );
            let Some(path) = path else {
                route.connected = false;
                break;
            };
            for w in path.windows(2) {
                let (a, b) = (w[0], w[1]);
                route.edges.push((a, b));
                if tree.insert(b) {
                    route.nodes.push(b);
                }
            }
            let mut reached_groups = Vec::new();
            remaining_groups.retain(|&group| {
                let reached = net.terminal_groups[group]
                    .iter()
                    .any(|node| tree.contains(node));
                if reached {
                    reached_groups.push(group);
                    for &node in &net.terminal_groups[group] {
                        if tree.insert(node) {
                            route.nodes.push(node);
                        }
                    }
                }
                !reached
            });
            if high_speed_chain && let Some(&group) = reached_groups.first() {
                chain_sources = net.terminal_groups[group].iter().copied().collect();
            }
        }
        route
    }
}
