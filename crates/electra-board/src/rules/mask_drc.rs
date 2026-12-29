//! MEMS and superconducting quantum mask Design Rule Checking (DRC).
//!
//! Checks foundry-level photolithography, e-beam lift-off, and sacrificial-release constraints
//! over GDSII mask layers (`GdsCell` / `GdsElement`):
//! - Minimum feature width (e.g. Dolan-bridge Josephson junction fingers, CPW center trace).
//! - Minimum gap / space between disjoint features on the same layer (etch trench / CPW slot).
//! - Minimum enclosure / overlap of an inner layer inside an outer layer (top electrode inside
//!   CMUT/PMUT cavity membrane, via/airbridge pad landing).
//! - MEMS sacrificial release etch-hole spacing (maximum distance from any membrane point to the
//!   nearest etch hole must not exceed the isotropic etch undercut radius `r_undercut`).
//! - Acute-angle vertex check (sharp corners `< min_angle_deg` cause e-beam resist lift-off
//!   tearing and stress concentration in suspended MEMS diaphragms).
//! - Quantum airbridge / crossover clearance check across crossing layers.
use crate::fabrication::gdsii::{GdsCell, GdsElement};
use crate::geom::{Nm, Point, dist_seg_seg, length_from_nm};
use aequitas::systems::si::quantities::Length;
use std::f64::consts::PI;

/// Rule category for a mask DRC violation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaskViolationKind {
    /// Feature width is below the layer minimum width.
    MinWidth,
    /// Edge-to-edge gap between two features on the same layer is below minimum space.
    MinSpace,
    /// Inner-layer feature violates minimum enclosure inside its parent outer-layer feature.
    MinEnclosure,
    /// MEMS membrane region exceeds maximum undercut distance from any etch-release hole.
    EtchUndercutExceeded,
    /// Polygon vertex forms an acute angle below the lithography lift-off threshold.
    AcuteAngle,
    /// Airbridge / crossover span clearance is below the required minimum.
    AirbridgeClearance,
}

/// One detected MEMS or quantum mask DRC violation.
#[derive(Clone, Debug, PartialEq)]
pub struct MaskViolation {
    /// Violated rule category.
    pub kind: MaskViolationKind,
    /// Primary GDSII layer involved.
    pub layer: i16,
    /// Measured physical value (length in meters, or angle in degrees for [`MaskViolationKind::AcuteAngle`]).
    pub measured: f64,
    /// Required rule threshold (same units as `measured`).
    pub required: f64,
    /// Human-readable description of the violation location and detail.
    pub message: String,
}

/// Enclosure rule requiring every feature on `inner_layer` to lie at least `min_enclosure`
/// inside at least one bounding region on `outer_layer`.
#[derive(Clone, Copy, Debug)]
pub struct EnclosureRule {
    /// Outer enclosing layer (e.g. cavity/membrane layer).
    pub outer_layer: i16,
    /// Inner enclosed layer (e.g. top electrode or contact landing).
    pub inner_layer: i16,
    /// Minimum edge-to-edge enclosure margin (`Nm`).
    pub min_enclosure: Nm,
}

/// MEMS sacrificial release rule checking that every sampled point of a membrane polygon on
/// `membrane_layer` is within `max_undercut` of an etch-release hole on `etch_hole_layer`.
#[derive(Clone, Copy, Debug)]
pub struct EtchReleaseRule {
    /// Suspended membrane / sacrificial cavity layer.
    pub membrane_layer: i16,
    /// Etch-hole mask layer.
    pub etch_hole_layer: i16,
    /// Maximum isotropic sacrificial undercut distance (`Nm`).
    pub max_undercut: Nm,
}

/// Rule deck for MEMS & superconducting quantum chip mask DRC.
#[derive(Clone, Debug, Default)]
pub struct MaskDesignRules {
    /// Per-layer `(layer, min_width)` rules.
    pub min_widths: Vec<(i16, Nm)>,
    /// Per-layer `(layer, min_space)` rules.
    pub min_spaces: Vec<(i16, Nm)>,
    /// Inter-layer enclosure/overlap rules.
    pub enclosures: Vec<EnclosureRule>,
    /// Optional MEMS sacrificial etch-release undercut rule.
    pub etch_release: Option<EtchReleaseRule>,
    /// Minimum interior polygon vertex angle in degrees (e.g. `45.0` or `60.0` deg; `0` disables).
    pub min_angle_deg: f64,
    /// Optional `(bridge_layer, underpass_layer, min_clearance)` airbridge pier-to-trace clearance.
    pub airbridge_rules: Vec<(i16, i16, Nm)>,
}

/// Run all enabled MEMS/quantum mask DRC checks on `cell` and return every violation found.
#[must_use]
pub fn check_mask_drc(cell: &GdsCell, rules: &MaskDesignRules) -> Vec<MaskViolation> {
    let mut violations = Vec::new();

    // 1. Minimum feature width (PATH width and BOUNDARY shortest bounding-box span / opposite-edge gap).
    for &(layer, min_w) in &rules.min_widths {
        let req_m = length_from_nm(min_w.0 as f64).into_base();
        for (idx, elem) in cell.elements.iter().enumerate() {
            match elem {
                GdsElement::Path {
                    layer: l, width, ..
                } if *l == layer => {
                    if (*width as i64) < min_w.0 {
                        violations.push(MaskViolation {
                            kind: MaskViolationKind::MinWidth,
                            layer,
                            measured: length_from_nm(*width as f64).into_base(),
                            required: req_m,
                            message: format!(
                                "path #{idx} on layer {layer} width {width} nm < {} nm",
                                min_w.0
                            ),
                        });
                    }
                }
                GdsElement::Boundary {
                    layer: l, points, ..
                } if *l == layer => {
                    if let Some(w_nm) = polygon_min_width_nm(points)
                        && w_nm + 0.5 < min_w.0 as f64
                    {
                        violations.push(MaskViolation {
                            kind: MaskViolationKind::MinWidth,
                            layer,
                            measured: length_from_nm(w_nm).into_base(),
                            required: req_m,
                            message: format!(
                                "boundary #{idx} on layer {layer} width {w_nm:.1} nm < {} nm",
                                min_w.0
                            ),
                        });
                    }
                }
                _ => {}
            }
        }
    }

    // 2. Minimum same-layer space between disjoint features.
    for &(layer, min_s) in &rules.min_spaces {
        let req_m = length_from_nm(min_s.0 as f64).into_base();
        let features: Vec<(usize, Vec<Point>, f64)> = cell
            .elements
            .iter()
            .enumerate()
            .filter_map(|(i, e)| element_segments_and_halfwidth(e, layer).map(|(p, hw)| (i, p, hw)))
            .collect();
        for a in 0..features.len() {
            for b in (a + 1)..features.len() {
                let d_nm = polyline_pair_distance_nm(&features[a].1, &features[b].1)
                    - features[a].2
                    - features[b].2;
                if d_nm + 0.5 < min_s.0 as f64 {
                    violations.push(MaskViolation {
                        kind: MaskViolationKind::MinSpace,
                        layer,
                        measured: length_from_nm(d_nm.max(0.0)).into_base(),
                        required: req_m,
                        message: format!(
                            "elements #{} and #{} on layer {layer} gap {:.1} nm < {} nm",
                            features[a].0,
                            features[b].0,
                            d_nm.max(0.0),
                            min_s.0
                        ),
                    });
                }
            }
        }
    }

    // 3. Inter-layer enclosure rules (inner bbox must lie strictly inside at least one outer bbox by >= min_enclosure).
    for rule in &rules.enclosures {
        let req_m = length_from_nm(rule.min_enclosure.0 as f64).into_base();
        let outers: Vec<[i64; 4]> = cell
            .elements
            .iter()
            .filter_map(|e| element_bbox(e, rule.outer_layer))
            .collect();
        for (idx, elem) in cell.elements.iter().enumerate() {
            let Some(ib) = element_bbox(elem, rule.inner_layer) else {
                continue;
            };
            let mut best_margin = f64::NEG_INFINITY;
            for ob in &outers {
                let m = (ib[0] - ob[0])
                    .min(ob[2] - ib[2])
                    .min(ib[1] - ob[1])
                    .min(ob[3] - ib[3]) as f64;
                if m > best_margin {
                    best_margin = m;
                }
            }
            if best_margin + 0.5 < rule.min_enclosure.0 as f64 {
                violations.push(MaskViolation {
                    kind: MaskViolationKind::MinEnclosure,
                    layer: rule.inner_layer,
                    measured: length_from_nm(best_margin).into_base(),
                    required: req_m,
                    message: format!(
                        "element #{idx} on layer {} enclosure inside layer {} is {best_margin:.1} nm < {} nm",
                        rule.inner_layer, rule.outer_layer, rule.min_enclosure.0
                    ),
                });
            }
        }
    }

    // 4. MEMS sacrificial etch-release undercut check.
    if let Some(etch) = rules.etch_release {
        let req_m = length_from_nm(etch.max_undercut.0 as f64).into_base();
        let hole_centers: Vec<(f64, f64)> = cell
            .elements
            .iter()
            .filter_map(|e| element_bbox(e, etch.etch_hole_layer))
            .map(|b| (0.5 * (b[0] + b[2]) as f64, 0.5 * (b[1] + b[3]) as f64))
            .collect();
        for (idx, elem) in cell.elements.iter().enumerate() {
            let Some(mb) = element_bbox(elem, etch.membrane_layer) else {
                continue;
            };
            // Sample a 9x9 grid across the membrane bounding box and measure worst distance to nearest etch hole.
            let mut worst_dist = 0.0_f64;
            for iy in 0..=8 {
                let y = mb[1] as f64 + (mb[3] - mb[1]) as f64 * (iy as f64 / 8.0);
                for ix in 0..=8 {
                    let x = mb[0] as f64 + (mb[2] - mb[0]) as f64 * (ix as f64 / 8.0);
                    let d = hole_centers
                        .iter()
                        .map(|&(hx, hy)| (x - hx).hypot(y - hy))
                        .fold(f64::INFINITY, f64::min);
                    if d > worst_dist {
                        worst_dist = d;
                    }
                }
            }
            if worst_dist > etch.max_undercut.0 as f64 + 0.5 {
                violations.push(MaskViolation {
                    kind: MaskViolationKind::EtchUndercutExceeded,
                    layer: etch.membrane_layer,
                    measured: if worst_dist.is_finite() {
                        length_from_nm(worst_dist).into_base()
                    } else {
                        f64::INFINITY
                    },
                    required: req_m,
                    message: format!(
                        "membrane #{idx} on layer {} max undercut distance {:.1} nm > {} nm",
                        etch.membrane_layer, worst_dist, etch.max_undercut.0
                    ),
                });
            }
        }
    }

    // 5. Acute-angle lithography / lift-off hazard check.
    if rules.min_angle_deg > 0.0 {
        for (idx, elem) in cell.elements.iter().enumerate() {
            if let GdsElement::Boundary { layer, points, .. } = elem {
                let ring = strip_closing_vertex(points);
                let n = ring.len();
                if n < 3 {
                    continue;
                }
                for i in 0..n {
                    let prev = ring[(i + n - 1) % n];
                    let curr = ring[i];
                    let next = ring[(i + 1) % n];
                    let v1 = ((prev.0 - curr.0) as f64, (prev.1 - curr.1) as f64);
                    let v2 = ((next.0 - curr.0) as f64, (next.1 - curr.1) as f64);
                    let l1 = v1.0.hypot(v1.1);
                    let l2 = v2.0.hypot(v2.1);
                    if l1 < 1.0 || l2 < 1.0 {
                        continue;
                    }
                    let cos_a = ((v1.0 * v2.0 + v1.1 * v2.1) / (l1 * l2)).clamp(-1.0, 1.0);
                    let deg = cos_a.acos() * (180.0 / PI);
                    if deg + 1e-6 < rules.min_angle_deg {
                        violations.push(MaskViolation {
                            kind: MaskViolationKind::AcuteAngle,
                            layer: *layer,
                            measured: deg,
                            required: rules.min_angle_deg,
                            message: format!(
                                "boundary #{idx} vertex {i} on layer {layer} angle {deg:.1} deg < {:.1} deg",
                                rules.min_angle_deg
                            ),
                        });
                    }
                }
            }
        }
    }

    // 6. Quantum airbridge pier-to-underpass clearance check.
    for &(bridge_layer, under_layer, min_clr) in &rules.airbridge_rules {
        let req_m = length_from_nm(min_clr.0 as f64).into_base();
        let bridges: Vec<(usize, Vec<Point>, f64)> = cell
            .elements
            .iter()
            .enumerate()
            .filter_map(|(i, e)| {
                element_segments_and_halfwidth(e, bridge_layer).map(|(p, hw)| (i, p, hw))
            })
            .collect();
        let unders: Vec<(usize, Vec<Point>, f64)> = cell
            .elements
            .iter()
            .enumerate()
            .filter_map(|(i, e)| {
                element_segments_and_halfwidth(e, under_layer).map(|(p, hw)| (i, p, hw))
            })
            .collect();
        for b in &bridges {
            for u in &unders {
                let d_nm = polyline_pair_distance_nm(&b.1, &u.1) - b.2 - u.2;
                if d_nm + 0.5 < min_clr.0 as f64 {
                    violations.push(MaskViolation {
                        kind: MaskViolationKind::AirbridgeClearance,
                        layer: bridge_layer,
                        measured: length_from_nm(d_nm.max(0.0)).into_base(),
                        required: req_m,
                        message: format!(
                            "airbridge pier #{} (layer {bridge_layer}) to underpass #{} (layer {under_layer}) clearance {:.1} nm < {} nm",
                            b.0,
                            u.0,
                            d_nm.max(0.0),
                            min_clr.0
                        ),
                    });
                }
            }
        }
    }

    violations
}

/// Helper converting an Aequitas [`Length`] to integer [`Nm`] for rule construction.
#[must_use]
pub fn length_to_nm(length: Length) -> Nm {
    Nm((length.into_base() * 1e9).round() as i64)
}

fn strip_closing_vertex(pts: &[(i32, i32)]) -> &[(i32, i32)] {
    if pts.len() >= 2 && pts.first() == pts.last() {
        &pts[..pts.len() - 1]
    } else {
        pts
    }
}

fn polygon_min_width_nm(pts: &[(i32, i32)]) -> Option<f64> {
    let ring = strip_closing_vertex(pts);
    if ring.len() < 3 {
        return None;
    }
    let mut min_x = i64::MAX;
    let mut max_x = i64::MIN;
    let mut min_y = i64::MAX;
    let mut max_y = i64::MIN;
    for &(x, y) in ring {
        min_x = min_x.min(x as i64);
        max_x = max_x.max(x as i64);
        min_y = min_y.min(y as i64);
        max_y = max_y.max(y as i64);
    }
    let mut best = ((max_x - min_x).min(max_y - min_y)) as f64;
    // Also check shortest edge length for non-axis-aligned rectangles/strips.
    for i in 0..ring.len() {
        let a = ring[i];
        let b = ring[(i + 1) % ring.len()];
        let len = ((b.0 - a.0) as f64).hypot((b.1 - a.1) as f64);
        if len > 0.0 && len < best {
            best = len;
        }
    }
    Some(best)
}

fn element_bbox(elem: &GdsElement, target_layer: i16) -> Option<[i64; 4]> {
    let (pts, pad) = match elem {
        GdsElement::Boundary { layer, points, .. } if *layer == target_layer => {
            (points.as_slice(), 0_i64)
        }
        GdsElement::Path {
            layer,
            width,
            points,
            ..
        } if *layer == target_layer => (points.as_slice(), (*width as i64) / 2),
        _ => return None,
    };
    if pts.is_empty() {
        return None;
    }
    let mut min_x = i64::MAX;
    let mut max_x = i64::MIN;
    let mut min_y = i64::MAX;
    let mut max_y = i64::MIN;
    for &(x, y) in pts {
        min_x = min_x.min(x as i64 - pad);
        max_x = max_x.max(x as i64 + pad);
        min_y = min_y.min(y as i64 - pad);
        max_y = max_y.max(y as i64 + pad);
    }
    Some([min_x, min_y, max_x, max_y])
}

fn element_segments_and_halfwidth(
    elem: &GdsElement,
    target_layer: i16,
) -> Option<(Vec<Point>, f64)> {
    match elem {
        GdsElement::Boundary { layer, points, .. }
            if *layer == target_layer && points.len() >= 3 =>
        {
            let mut v: Vec<Point> = points
                .iter()
                .map(|&(x, y)| Point::new(Nm(x as i64), Nm(y as i64)))
                .collect();
            if v.first() != v.last() {
                v.push(v[0]);
            }
            Some((v, 0.0))
        }
        GdsElement::Path {
            layer,
            width,
            points,
            ..
        } if *layer == target_layer && points.len() >= 2 => {
            let v: Vec<Point> = points
                .iter()
                .map(|&(x, y)| Point::new(Nm(x as i64), Nm(y as i64)))
                .collect();
            Some((v, 0.5 * (*width as f64)))
        }
        _ => None,
    }
}

fn polyline_pair_distance_nm(a: &[Point], b: &[Point]) -> f64 {
    let mut best = f64::INFINITY;
    for wa in a.windows(2) {
        for wb in b.windows(2) {
            let d = dist_seg_seg(wa[0], wa[1], wb[0], wb[1]).into_base() * 1e9;
            if d < best {
                best = d;
            }
        }
    }
    best
}
