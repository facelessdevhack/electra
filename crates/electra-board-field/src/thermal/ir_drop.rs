//! IR-drop solver on a routed power net.

use std::collections::HashMap;

use aequitas::systems::si::quantities::{ElectricCurrent, ElectricPotential};
use electra_ac::conductor::Resistivity;
use electra_board::board::{Board, NetId};
use electra_board::geom::{GridSpec, Point};

use crate::ampacity::track_resistance;

/// Worst-case IR drop on a routed power net.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IrDrop {
    /// The power net analysed.
    pub net: NetId,
    /// Largest node-to-supply voltage drop.
    pub max_drop: ElectricPotential,
}

fn key(p: Point) -> (i64, i64) {
    (p.x.0, p.y.0)
}

/// Estimate IR drop on `net`: `supply` is the reference node, and `load_current` is split evenly
/// across the net's degree-1 leaf nodes.
///
/// Returns `None` if `net` has no routed tracks or `supply` is not on the routed graph.
#[must_use]
pub fn ir_drop(
    board: &Board<GridSpec>,
    net: NetId,
    supply: Point,
    load_current: ElectricCurrent,
    copper_oz: f64,
    resistivity: Resistivity,
    iters: usize,
) -> Option<IrDrop> {
    let mut nodes: HashMap<(i64, i64), usize> = HashMap::new();
    let idx = |k: (i64, i64), n: &mut HashMap<(i64, i64), usize>| -> usize {
        let len = n.len();
        *n.entry(k).or_insert(len)
    };

    let mut edges: Vec<(usize, usize, f64)> = Vec::new();
    let mut degree: HashMap<usize, u32> = HashMap::new();
    for t in &board.tracks {
        if t.net != net {
            continue;
        }
        let len = t.start.euclid(t.end);
        if len.into_base() <= 0.0 {
            continue;
        }
        let r = track_resistance(len, t.width.length(), copper_oz, resistivity).into_base();
        if !(r.is_finite() && r > 0.0) {
            continue;
        }
        let g = r.recip();
        let a = idx(key(t.start), &mut nodes);
        let b = idx(key(t.end), &mut nodes);
        edges.push((a, b, g));
        *degree.entry(a).or_default() += 1;
        *degree.entry(b).or_default() += 1;
    }
    if nodes.is_empty() {
        return None;
    }
    let n = nodes.len();
    let supply_node = *nodes.get(&key(supply))?;

    let leaves: Vec<usize> = (0..n)
        .filter(|&i| i != supply_node && degree.get(&i).copied().unwrap_or(0) <= 1)
        .collect();
    let per_leaf = if leaves.is_empty() {
        0.0
    } else {
        load_current.into_base() / leaves.len() as f64
    };
    let mut inj = vec![0.0_f64; n];
    for &l in &leaves {
        inj[l] = -per_leaf;
    }

    let mut gsum = vec![0.0_f64; n];
    for &(a, b, g) in &edges {
        gsum[a] += g;
        gsum[b] += g;
    }
    let mut adj_offsets = vec![0usize; n + 1];
    for &(a, b, _) in &edges {
        adj_offsets[a + 1] += 1;
        adj_offsets[b + 1] += 1;
    }
    for node in 0..n {
        adj_offsets[node + 1] += adj_offsets[node];
    }
    let adjacency_len = adj_offsets[n];
    let mut adj_neighbours = vec![0usize; adjacency_len];
    let mut adj_weights = vec![0.0_f64; adjacency_len];
    let mut cursor = adj_offsets[..n].to_vec();
    for &(a, b, g) in &edges {
        adj_neighbours[cursor[a]] = b;
        adj_weights[cursor[a]] = g;
        cursor[a] += 1;
        adj_neighbours[cursor[b]] = a;
        adj_weights[cursor[b]] = g;
        cursor[b] += 1;
    }

    let mut v = vec![0.0_f64; n];
    for _ in 0..iters {
        for i in 0..n {
            if i == supply_node || gsum[i] <= 0.0 {
                continue;
            }
            let mut sum = inj[i];
            for edge in adj_offsets[i]..adj_offsets[i + 1] {
                sum += adj_weights[edge] * v[adj_neighbours[edge]];
            }
            v[i] = sum / gsum[i];
        }
    }

    let max_drop_v = v.iter().copied().fold(0.0_f64, |m, x| m.max(-x));
    Some(IrDrop {
        net,
        max_drop: ElectricPotential::from_base(max_drop_v),
    })
}
