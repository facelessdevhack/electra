//! Track-geometry DFM passes: collinear merge, body-junction splits, and dangling-stub trimming.

use std::collections::{BTreeMap, HashMap};

use super::{pad_touches_layer, via_touches_layer};
use crate::board::{Board, LayerId, NetId, Track};
use crate::geom::{Nm, Point, orient};

/// Merge runs of collinear, same-`(net, layer, width)` axis-aligned track
/// segments into one segment each.
///
/// Copper is the set union of the original intervals — identical area with
/// fewer vertices. Diagonal and zero-length segments are passed through
/// untouched. Output order is deterministic (sorted by group key, then interval
/// start). Returns the number of segments removed.
pub fn merge_collinear<S>(board: &mut Board<S>) -> usize {
    // Group key: (net, layer, width, orientation [0 = horizontal, 1 = vertical], fixed coordinate).
    type Key = (u32, u16, i64, u8, i64);
    let mut groups: BTreeMap<Key, Vec<(i64, i64)>> = BTreeMap::new();
    let mut out: Vec<Track> = Vec::new();
    let before = board.tracks.len();

    for t in board.tracks.drain(..) {
        let horiz = t.start.y.0 == t.end.y.0 && t.start.x.0 != t.end.x.0;
        let vert = t.start.x.0 == t.end.x.0 && t.start.y.0 != t.end.y.0;
        if horiz {
            let (lo, hi) = (t.start.x.0.min(t.end.x.0), t.start.x.0.max(t.end.x.0));
            groups
                .entry((t.net.0, t.layer.0, t.width.0, 0, t.start.y.0))
                .or_default()
                .push((lo, hi));
        } else if vert {
            let (lo, hi) = (t.start.y.0.min(t.end.y.0), t.start.y.0.max(t.end.y.0));
            groups
                .entry((t.net.0, t.layer.0, t.width.0, 1, t.start.x.0))
                .or_default()
                .push((lo, hi));
        } else {
            out.push(t);
        }
    }

    for ((net, layer, width, orientation, fixed), mut intervals) in groups {
        intervals.sort_unstable();
        let mut cur = intervals[0];
        let mut merged: Vec<(i64, i64)> = Vec::new();
        for &(lo, hi) in &intervals[1..] {
            if lo <= cur.1 {
                cur.1 = cur.1.max(hi);
            } else {
                merged.push(cur);
                cur = (lo, hi);
            }
        }
        merged.push(cur);

        for (lo, hi) in merged {
            let (start, end) = if orientation == 0 {
                (Point::new(Nm(lo), Nm(fixed)), Point::new(Nm(hi), Nm(fixed)))
            } else {
                (Point::new(Nm(fixed), Nm(lo)), Point::new(Nm(fixed), Nm(hi)))
            };
            out.push(Track {
                start,
                end,
                width: Nm(width),
                layer: LayerId(layer),
                net: NetId(net),
            });
        }
    }

    board.tracks = out;
    before.saturating_sub(board.tracks.len())
}

/// Split a same-net, same-layer segment whenever another track endpoint lands
/// strictly on its interior.
///
/// This preserves copper area exactly while turning implicit T-junctions into
/// explicit shared endpoints for downstream DRC and DFM checks. Returns the
/// total number of interior splits inserted.
pub fn split_track_body_junctions<S>(board: &mut Board<S>) -> usize {
    let mut split_points: Vec<Vec<Point>> = vec![Vec::new(); board.tracks.len()];
    for (endpoint_idx, endpoint_track) in board.tracks.iter().enumerate() {
        for endpoint in [endpoint_track.start, endpoint_track.end] {
            for (body_idx, body_track) in board.tracks.iter().enumerate() {
                if endpoint_idx == body_idx
                    || endpoint_track.net != body_track.net
                    || endpoint_track.layer != body_track.layer
                    || !point_on_segment_interior(endpoint, body_track.start, body_track.end)
                {
                    continue;
                }
                split_points[body_idx].push(endpoint);
            }
        }
    }

    let mut split_count = 0usize;
    let mut out = Vec::with_capacity(board.tracks.len());
    for (track, mut points) in board.tracks.drain(..).zip(split_points) {
        if points.is_empty() {
            out.push(track);
            continue;
        }
        points.sort_by_key(|p| track_order_key(track.start, track.end, *p));
        points.dedup();

        let mut chain = Vec::with_capacity(points.len() + 2);
        chain.push(track.start);
        chain.extend(points);
        chain.push(track.end);

        for pair in chain.windows(2) {
            let start = pair[0];
            let end = pair[1];
            if start != end {
                out.push(Track {
                    start,
                    end,
                    width: track.width,
                    layer: track.layer,
                    net: track.net,
                });
            }
        }
        split_count += chain.len().saturating_sub(2);
    }

    board.tracks = out;
    split_count
}

fn point_on_segment_interior(p: Point, a: Point, b: Point) -> bool {
    p != a
        && p != b
        && orient(a, b, p) == 0
        && p.x.0 >= a.x.0.min(b.x.0)
        && p.x.0 <= a.x.0.max(b.x.0)
        && p.y.0 >= a.y.0.min(b.y.0)
        && p.y.0 <= a.y.0.max(b.y.0)
}

fn track_order_key(a: Point, b: Point, p: Point) -> i128 {
    let dx = (i128::from(b.x.0) - i128::from(a.x.0)).abs();
    let dy = (i128::from(b.y.0) - i128::from(a.y.0)).abs();
    if dx >= dy {
        if b.x.0 >= a.x.0 {
            i128::from(p.x.0)
        } else {
            -i128::from(p.x.0)
        }
    } else if b.y.0 >= a.y.0 {
        i128::from(p.y.0)
    } else {
        -i128::from(p.y.0)
    }
}

/// Remove dangling track stubs (floating degree-1 ends).
///
/// A track endpoint `(x, y, layer, net)` with degree 1 that lies farther than
/// `anchor_tolerance` from every same-net pad accessible on `layer` and every
/// same-net via spanning `layer` is peeled back iteratively until stable.
/// Returns the total number of track segments removed.
pub fn trim_dangling_stubs<S>(board: &mut Board<S>, anchor_tolerance: Nm) -> usize {
    let tol = anchor_tolerance.0.max(0) as f64;
    let is_anchor = |p: Point, layer: LayerId, net: NetId| {
        board.pads.iter().any(|pad| {
            pad.net == Some(net) && pad_touches_layer(pad, layer) && pad.pos.euclid_nm(p) <= tol
        }) || board
            .vias
            .iter()
            .any(|v| v.net == net && via_touches_layer(v, layer) && v.pos.euclid_nm(p) <= tol)
    };

    let key = |p: Point, layer: LayerId, net: NetId| (p.x.0, p.y.0, layer.0, net.0);
    let mut removed_total = 0usize;
    loop {
        let mut deg: HashMap<(i64, i64, u16, u32), u32> = HashMap::new();
        for t in &board.tracks {
            *deg.entry(key(t.start, t.layer, t.net)).or_default() += 1;
            *deg.entry(key(t.end, t.layer, t.net)).or_default() += 1;
        }
        let before = board.tracks.len();
        board.tracks.retain(|t| {
            let dangling =
                |p: Point| deg[&key(p, t.layer, t.net)] == 1 && !is_anchor(p, t.layer, t.net);
            !(dangling(t.start) || dangling(t.end))
        });
        let removed = before - board.tracks.len();
        removed_total += removed;
        if removed == 0 {
            break;
        }
    }
    removed_total
}
