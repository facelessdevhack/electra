//! Pre-routing coupling signals: HV-to-LV pad proximity, flight-line crossings, and the
//! shared point-copper model.

use crate::audit::fault_report::is_hv;
use crate::board::{Board, NetId};
use crate::geom::MeasuredNm;
use crate::geom::{Nm, Point, segments_cross};

/// HV↔LV pad pairs closer than `coupling` — EMI aggressor↔victim zones the next placement should
/// pull apart.
#[must_use]
pub fn emi_hotspots<S>(board: &Board<S>, coupling: Nm) -> Vec<Point> {
    let m = coupling.measured();
    let pads: Vec<(Point, bool)> = board
        .pads
        .iter()
        .filter_map(|p| p.net.map(|n| (p.pos, is_hv(board, n))))
        .collect();
    let mut pts = Vec::new();
    for i in 0..pads.len() {
        let (pi, hi) = pads[i];
        for &(pj, hj) in pads.iter().skip(i + 1) {
            if hi == hj {
                continue;
            }
            if pi.distance(pj) < m {
                pts.push(Point::new(
                    Nm((pi.x.0 + pj.x.0) / 2),
                    Nm((pi.y.0 + pj.y.0) / 2),
                ));
            }
        }
    }
    pts
}

/// Minimum spanning tree (Prim) over a net's pads, returned as flight-line segments.
pub(crate) fn net_flight_lines(points: &[Point]) -> Vec<(Point, Point)> {
    if points.len() < 2 {
        return Vec::new();
    }
    let n = points.len();
    let mut in_tree = vec![false; n];
    in_tree[0] = true;
    let mut edges = Vec::with_capacity(n - 1);
    for _ in 1..n {
        let mut best: Option<(MeasuredNm, usize, usize)> = None;
        for (i, &pi) in points.iter().enumerate() {
            if !in_tree[i] {
                continue;
            }
            for (j, &pj) in points.iter().enumerate() {
                if in_tree[j] {
                    continue;
                }
                let d = pi.distance(pj);
                if best.is_none_or(|(bd, _, _)| d < bd) {
                    best = Some((d, i, j));
                }
            }
        }
        let (_, i, j) = best.expect("invariant: a non-tree node exists while edges remain");
        in_tree[j] = true;
        edges.push((points[i], points[j]));
    }
    edges
}

/// Count proper crossings between flight lines of *different* nets, returning crossing midpoints.
pub(crate) fn flight_crossings<S>(board: &Board<S>) -> (usize, Vec<Point>) {
    let mut segs: Vec<(Point, Point, NetId, bool)> = Vec::new();
    for net in &board.nets {
        let pts: Vec<Point> = board.pads_of(net.id).map(|p| p.pos).collect();
        let hv = is_hv(board, net.id);
        for (a, b) in net_flight_lines(&pts) {
            segs.push((a, b, net.id, hv));
        }
    }
    let mut count = 0;
    let mut pts = Vec::new();
    for i in 0..segs.len() {
        for j in (i + 1)..segs.len() {
            if segs[i].2 == segs[j].2 {
                continue;
            }
            if segments_cross(segs[i].0, segs[i].1, segs[j].0, segs[j].1) {
                count += 1;
                let m = Point::new(
                    Nm((segs[i].0.x.0 + segs[i].1.x.0 + segs[j].0.x.0 + segs[j].1.x.0) / 4),
                    Nm((segs[i].0.y.0 + segs[i].1.y.0 + segs[j].0.y.0 + segs[j].1.y.0) / 4),
                );
                pts.push(m);
            }
        }
    }
    (count, pts)
}

/// Point copper features — via and pad centres, each a copper disc of `radius` existing only on
/// the inclusive layer span `[lo, hi]`.
pub(crate) fn point_features<S>(board: &Board<S>) -> Vec<PointFeature> {
    let mut f = Vec::new();
    for v in &board.vias {
        let (lo, hi) = (v.from.0.min(v.to.0), v.from.0.max(v.to.0));
        f.push(PointFeature {
            pos: v.pos,
            net: v.net,
            hv: is_hv(board, v.net),
            radius: v.diameter.measured() * 0.5,
            lo,
            hi,
        });
    }
    for p in &board.pads {
        if let Some(n) = p.net {
            let lo = p.layers.iter().map(|l| l.0).min().unwrap_or(0);
            let hi = p.layers.iter().map(|l| l.0).max().unwrap_or(0);
            f.push(PointFeature {
                pos: p.pos,
                net: n,
                hv: is_hv(board, n),
                radius: MeasuredNm::ZERO,
                lo,
                hi,
            });
        }
    }
    f
}

/// A via/pad copper feature for clearance checks.
pub(crate) struct PointFeature {
    /// Centre of the feature.
    pub pos: Point,
    /// Owning net.
    pub net: NetId,
    /// Whether the net is high-voltage.
    pub hv: bool,
    /// Copper radius in nanometres.
    pub radius: MeasuredNm,
    /// Lowest copper layer the feature occupies.
    pub lo: u16,
    /// Highest copper layer the feature occupies.
    pub hi: u16,
}

impl PointFeature {
    /// Whether this feature's copper overlaps `layer`.
    #[must_use]
    pub fn on_layer(&self, layer: u16) -> bool {
        self.lo <= layer && layer <= self.hi
    }

    /// Whether this feature's layer span overlaps `other`'s.
    #[must_use]
    pub fn spans_overlap(&self, other: &PointFeature) -> bool {
        self.lo <= other.hi && other.lo <= self.hi
    }
}
