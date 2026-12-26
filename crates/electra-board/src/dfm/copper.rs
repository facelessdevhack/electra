//! Copper-area DFM passes: clearance-bounded widening, quietest layer, and ground pour.

use std::collections::BTreeSet;

use super::{BoardBounds, pad_touches_layer, via_touches_layer};
use crate::board::{Board, LayerId, NetId, Track, Zone, ZoneFill};
use crate::geom::{Nm, Point, convex_hull, dist_point_seg_nm, dist_seg_seg_nm};

/// Widen routed tracks toward `target_width_of(net)` wherever clearance allows.
///
/// Plane-backed nets (those already owning a [`Zone`]) are skipped. A track is
/// only ever widened, never narrowed. The widened half-width is bounded by
/// `edge_clearance` inside `bounds`, and by `min_clearance` to every foreign
/// track on the same layer (using the neighbour's own widened target width),
/// every foreign via spanning the layer, and every foreign pad touching the
/// layer (with conservative radius `pad_radius`). Returns the number of tracks
/// widened.
pub fn widen_tracks<S>(
    board: &mut Board<S>,
    bounds: BoardBounds,
    target_width_of: impl Fn(NetId) -> Nm,
    min_clearance: Nm,
    edge_clearance: Nm,
    pad_radius: Nm,
) -> usize {
    let clr = min_clearance.0.max(0) as f64;
    let pad_r = pad_radius.0.max(0) as f64;
    let plane_nets: BTreeSet<u32> = board.zones.iter().map(|z| z.net.0).collect();
    let mut widened = 0usize;

    for i in 0..board.tracks.len() {
        let t = board.tracks[i];
        if plane_nets.contains(&t.net.0) {
            continue;
        }
        let target = target_width_of(t.net).0 as f64;
        let cur = t.width.0 as f64;
        if target <= cur {
            continue;
        }

        let mut max_half = track_edge_half_limit(bounds, &t, edge_clearance);
        for j in 0..board.tracks.len() {
            let o = board.tracks[j];
            if o.net == t.net || o.layer != t.layer {
                continue;
            }
            let o_target = if plane_nets.contains(&o.net.0) {
                o.width.0 as f64
            } else {
                target_width_of(o.net).0.max(o.width.0) as f64
            };
            let d = dist_seg_seg_nm(t.start, t.end, o.start, o.end);
            max_half = max_half.min(d - o_target * 0.5 - clr);
        }
        for v in &board.vias {
            if v.net == t.net || !via_touches_layer(v, t.layer) {
                continue;
            }
            let d = dist_point_seg_nm(v.pos, t.start, t.end);
            max_half = max_half.min(d - v.diameter.0 as f64 * 0.5 - clr);
        }
        for p in &board.pads {
            if p.net == Some(t.net) || !pad_touches_layer(p, t.layer) {
                continue;
            }
            let d = dist_point_seg_nm(p.pos, t.start, t.end);
            max_half = max_half.min(d - pad_r - clr);
        }

        let new_w = target.min(2.0 * max_half).max(cur);
        if new_w > cur + 1.0 {
            board.tracks[i].width = Nm(new_w.floor() as i64);
            widened += 1;
        }
    }
    widened
}

fn track_edge_half_limit(bounds: BoardBounds, t: &Track, edge_clearance: Nm) -> f64 {
    let min_x = bounds.min.x.0.min(bounds.max.x.0);
    let max_x = bounds.min.x.0.max(bounds.max.x.0);
    let min_y = bounds.min.y.0.min(bounds.max.y.0);
    let max_y = bounds.min.y.0.max(bounds.max.y.0);
    [
        i128::from(t.start.x.0.min(t.end.x.0)) - i128::from(min_x),
        i128::from(t.start.y.0.min(t.end.y.0)) - i128::from(min_y),
        i128::from(max_x) - i128::from(t.start.x.0.max(t.end.x.0)),
        i128::from(max_y) - i128::from(t.start.y.0.max(t.end.y.0)),
    ]
    .into_iter()
    .min()
    .unwrap_or(0) as f64
        - edge_clearance.0.max(0) as f64
}

/// Return the copper layer carrying the least total routed track length.
///
/// Ties break toward the lowest layer index. Returns `LayerId(0)` when
/// `nlayers == 0`.
#[must_use]
pub fn quietest_layer<S>(board: &Board<S>, nlayers: usize) -> LayerId {
    if nlayers == 0 {
        return LayerId(0);
    }
    let mut len = vec![0.0_f64; nlayers];
    for t in &board.tracks {
        let l = usize::from(t.layer.0);
        if l < len.len() {
            len[l] += t.start.euclid_nm(t.end);
        }
    }
    let idx = len
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(b.1).then_with(|| a.0.cmp(&b.0)))
        .map(|(i, _)| i)
        .unwrap_or(0);
    LayerId(idx as u16)
}

/// Add a thermal-relief `ground`-net copper [`Zone`] on `layer`.
///
/// Inner layers (`0 < layer < nlayers - 1`) receive the full board rectangle
/// inset by `inset`. Outer layers pour over the convex hull of `ground` pads
/// and vias inflated radially outward from its centroid by `hull_margin` and
/// clamped to the inset board rectangle, falling back to the inset rectangle
/// when fewer than three non-collinear ground features exist. Returns `false`
/// (adding no zone) if the inset rectangle is empty.
pub fn ground_pour<S>(
    board: &mut Board<S>,
    bounds: BoardBounds,
    nlayers: usize,
    ground: NetId,
    inset: Nm,
    hull_margin: Nm,
    layer: LayerId,
) -> bool {
    let min_x = bounds.min.x.0.min(bounds.max.x.0) + inset.0;
    let max_x = bounds.min.x.0.max(bounds.max.x.0) - inset.0;
    let min_y = bounds.min.y.0.min(bounds.max.y.0) + inset.0;
    let max_y = bounds.min.y.0.max(bounds.max.y.0) - inset.0;
    if min_x >= max_x || min_y >= max_y {
        return false;
    }

    let rect = || {
        vec![
            Point::new(Nm(min_x), Nm(min_y)),
            Point::new(Nm(max_x), Nm(min_y)),
            Point::new(Nm(max_x), Nm(max_y)),
            Point::new(Nm(min_x), Nm(max_y)),
        ]
    };
    let clamp = |p: Point| Point::new(Nm(p.x.0.clamp(min_x, max_x)), Nm(p.y.0.clamp(min_y, max_y)));

    let is_inner = layer.0 > 0 && usize::from(layer.0) + 1 < nlayers;
    let polygon = if is_inner {
        rect()
    } else {
        let mut feats: Vec<Point> = board
            .pads
            .iter()
            .filter(|p| p.net == Some(ground))
            .map(|p| p.pos)
            .collect();
        feats.extend(board.vias.iter().filter(|v| v.net == ground).map(|v| v.pos));

        let hull = convex_hull(&feats);
        if hull.len() >= 3 {
            let n = hull.len() as f64;
            let cx = hull.iter().map(|p| p.x.0 as f64).sum::<f64>() / n;
            let cy = hull.iter().map(|p| p.y.0 as f64).sum::<f64>() / n;
            let grow = hull_margin.0.max(0) as f64;
            hull.into_iter()
                .map(|p| {
                    let dx = p.x.0 as f64 - cx;
                    let dy = p.y.0 as f64 - cy;
                    let d = (dx * dx + dy * dy).sqrt().max(1.0);
                    clamp(Point::new(
                        Nm((p.x.0 as f64 + dx / d * grow).round() as i64),
                        Nm((p.y.0 as f64 + dy / d * grow).round() as i64),
                    ))
                })
                .collect()
        } else {
            rect()
        }
    };

    board.zones.push(Zone {
        net: ground,
        layer,
        polygon,
        fill: ZoneFill::ThermalRelief,
    });
    true
}
