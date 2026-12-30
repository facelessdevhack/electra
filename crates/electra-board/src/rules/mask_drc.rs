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
                    let abs_w = (*width as i64).abs();
                    if abs_w < min_w.0 {
                        violations.push(MaskViolation {
                            kind: MaskViolationKind::MinWidth,
                            layer,
                            measured: length_from_nm(abs_w as f64).into_base(),
                            required: req_m,
                            message: format!(
                                "path #{idx} on layer {layer} width {abs_w} nm < {} nm",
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

    // 2. Minimum same-layer space between disjoint features (including nested/overlapping polygons).
    struct SpaceFeature<'a> {
        elem_idx: usize,
        polyline: Vec<Point>,
        half_width: f64,
        polygon: Option<&'a [(i32, i32)]>,
    }
    for &(layer, min_s) in &rules.min_spaces {
        let req_m = length_from_nm(min_s.0 as f64).into_base();
        let features: Vec<SpaceFeature<'_>> = cell
            .elements
            .iter()
            .enumerate()
            .filter_map(|(i, e)| {
                let (polyline, half_width) = element_segments_and_halfwidth(e, layer)?;
                let polygon = match e {
                    GdsElement::Boundary { points, .. } => Some(strip_closing_vertex(points)),
                    _ => None,
                };
                Some(SpaceFeature {
                    elem_idx: i,
                    polyline,
                    half_width,
                    polygon,
                })
            })
            .collect();
        for a in 0..features.len() {
            for b in (a + 1)..features.len() {
                let nested = features[a].polygon.is_some_and(|ring| {
                    features[b]
                        .polyline
                        .iter()
                        .any(|p| point_in_polygon((p.x.0 as f64, p.y.0 as f64), ring))
                }) || features[b].polygon.is_some_and(|ring| {
                    features[a]
                        .polyline
                        .iter()
                        .any(|p| point_in_polygon((p.x.0 as f64, p.y.0 as f64), ring))
                });
                let d_nm = if nested {
                    0.0
                } else {
                    polyline_pair_distance_nm(&features[a].polyline, &features[b].polyline)
                        - features[a].half_width
                        - features[b].half_width
                };
                if d_nm + 0.5 < min_s.0 as f64 {
                    violations.push(MaskViolation {
                        kind: MaskViolationKind::MinSpace,
                        layer,
                        measured: length_from_nm(d_nm.max(0.0)).into_base(),
                        required: req_m,
                        message: format!(
                            "elements #{} and #{} on layer {layer} gap {:.1} nm < {} nm",
                            features[a].elem_idx,
                            features[b].elem_idx,
                            d_nm.max(0.0),
                            min_s.0
                        ),
                    });
                }
            }
        }
    }

    // 3. Inter-layer enclosure rules (exact polygon containment + boundary margin for BOUNDARY
    //    outer features including concave polygons via vertices, edge midpoints, and exact
    //    inner-edge to outer-boundary segment distances/intersections; bbox fallback for PATH outers).
    for rule in &rules.enclosures {
        let req_m = length_from_nm(rule.min_enclosure.0 as f64).into_base();
        let outers: Vec<(&GdsElement, [i64; 4])> = cell
            .elements
            .iter()
            .filter_map(|e| element_bbox(e, rule.outer_layer).map(|b| (e, b)))
            .collect();
        for (idx, elem) in cell.elements.iter().enumerate() {
            let Some(ib) = element_bbox(elem, rule.inner_layer) else {
                continue;
            };
            let inner_pts = element_sample_points_with_midpoints(elem);
            let inner_segs = element_edge_segments(elem);
            let inner_ring = match elem {
                GdsElement::Boundary { points, .. } => {
                    let r = strip_closing_vertex(points);
                    (r.len() >= 3).then_some(r)
                }
                _ => None,
            };
            let inner_hw = match elem {
                GdsElement::Path { width, .. } => 0.5 * (*width as f64).abs(),
                _ => 0.0,
            };
            let mut best_margin = f64::NEG_INFINITY;
            for &(outer_elem, ob) in &outers {
                let m = match outer_elem {
                    GdsElement::Boundary { points, .. } => {
                        let ring = strip_closing_vertex(points);
                        if ring.len() >= 3 {
                            let mut worst = f64::INFINITY;
                            for &(px, py) in &inner_pts {
                                let d = dist_point_polygon_boundary_nm((px, py), ring);
                                let signed = if point_in_polygon((px, py), ring) {
                                    d - inner_hw
                                } else {
                                    -d - inner_hw
                                };
                                if signed < worst {
                                    worst = signed;
                                }
                            }
                            // Check exact segment-to-outer-boundary distances and intersections so
                            // concave outer notches encroaching on or crossing an inner edge are
                            // caught even when all inner vertices lie strictly inside!
                            let n_out = ring.len();
                            for &(ia, ib_pt) in &inner_segs {
                                for e in 0..n_out {
                                    let oa = Point::new(Nm(ring[e].0 as i64), Nm(ring[e].1 as i64));
                                    let ob_pt = Point::new(
                                        Nm(ring[(e + 1) % n_out].0 as i64),
                                        Nm(ring[(e + 1) % n_out].1 as i64),
                                    );
                                    let seg_d =
                                        dist_seg_seg(ia, ib_pt, oa, ob_pt).into_base() * 1e9;
                                    let margin = seg_d - inner_hw;
                                    if margin < worst {
                                        worst = margin;
                                    }
                                }
                            }
                            // Also check if any concave outer vertex or edge midpoint penetrates
                            // strictly inside the inner polygon (catches zero-margin enclosure
                            // violations where an outer notch pokes into the inner region without
                            // touching any inner vertex or edge midpoint!).
                            if let Some(in_ring) = inner_ring {
                                for e in 0..n_out {
                                    let oa = (ring[e].0 as f64, ring[e].1 as f64);
                                    let ob_f = (
                                        ring[(e + 1) % n_out].0 as f64,
                                        ring[(e + 1) % n_out].1 as f64,
                                    );
                                    let omid = (0.5 * (oa.0 + ob_f.0), 0.5 * (oa.1 + ob_f.1));
                                    for pt in [oa, omid] {
                                        if point_in_polygon(pt, in_ring) {
                                            let pen = dist_point_polygon_boundary_nm(pt, in_ring);
                                            if pen > 0.5 && -pen < worst {
                                                worst = -pen;
                                            }
                                        }
                                    }
                                }
                            }
                            worst
                        } else {
                            f64::NEG_INFINITY
                        }
                    }
                    _ => (ib[0] - ob[0])
                        .min(ob[2] - ib[2])
                        .min(ib[1] - ob[1])
                        .min(ob[3] - ib[3]) as f64,
                };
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

    // 4. MEMS sacrificial etch-release undercut check (adaptive polygon-masked grid
    //    nx/ny = ceil(bbox_dim / (0.25 * max_undercut)) clamped to [16, 128] per axis plus
    //    vertices and edge midpoints so high-aspect-ratio beams never miss under-etched zones).
    if let Some(etch) = rules.etch_release {
        let req_m = length_from_nm(etch.max_undercut.0 as f64).into_base();
        let step_target = (0.25 * etch.max_undercut.0 as f64).max(1.0);
        let holes: Vec<(&GdsElement, [i64; 4])> = cell
            .elements
            .iter()
            .filter_map(|e| element_bbox(e, etch.etch_hole_layer).map(|b| (e, b)))
            .collect();
        for (idx, elem) in cell.elements.iter().enumerate() {
            let Some(mb) = element_bbox(elem, etch.membrane_layer) else {
                continue;
            };
            let mem_ring = match elem {
                GdsElement::Boundary { points, .. } => {
                    let r = strip_closing_vertex(points);
                    (r.len() >= 3).then_some(r)
                }
                _ => None,
            };
            let bw_x = (mb[2] - mb[0]).max(0) as f64;
            let bw_y = (mb[3] - mb[1]).max(0) as f64;
            // Adaptive aspect-ratio-aware grid: aim for `0.25 * max_undercut` spacing per axis
            // with minimum 16 divisions and total budget <= 16,384 cells so even 100:1 thin beams
            // resolve every narrow under-etched gap without excessive work.
            let nx_want = ((bw_x / step_target).ceil() as usize).clamp(16, 1024);
            let ny_want = ((bw_y / step_target).ceil() as usize).clamp(16, 1024);
            let (nx, ny) = if nx_want * ny_want <= 16_384 {
                (nx_want, ny_want)
            } else {
                let scale = (16_384.0 / (nx_want as f64 * ny_want as f64)).sqrt();
                (
                    ((nx_want as f64 * scale).floor() as usize).clamp(16, 1024),
                    ((ny_want as f64 * scale).floor() as usize).clamp(16, 1024),
                )
            };
            let mut sample_pts: Vec<(f64, f64)> = Vec::with_capacity((nx + 1) * (ny + 1));
            if let Some(ring) = mem_ring {
                let rn = ring.len();
                for i in 0..rn {
                    let a = ring[i];
                    let b = ring[(i + 1) % rn];
                    sample_pts.push((a.0 as f64, a.1 as f64));
                    sample_pts.push((
                        0.5 * (a.0 as f64 + b.0 as f64),
                        0.5 * (a.1 as f64 + b.1 as f64),
                    ));
                }
            }
            for iy in 0..=ny {
                let y = mb[1] as f64 + bw_y * (iy as f64 / ny as f64);
                for ix in 0..=nx {
                    let x = mb[0] as f64 + bw_x * (ix as f64 / nx as f64);
                    if mem_ring.is_none_or(|ring| point_in_polygon((x, y), ring)) {
                        sample_pts.push((x, y));
                    }
                }
            }
            let mut worst_dist = 0.0_f64;
            for &(x, y) in &sample_pts {
                let d = holes
                    .iter()
                    .map(|&(h_elem, hb)| match h_elem {
                        GdsElement::Boundary { points, .. } => {
                            let hr = strip_closing_vertex(points);
                            if hr.len() >= 3 {
                                if point_in_polygon((x, y), hr) {
                                    0.0
                                } else {
                                    dist_point_polygon_boundary_nm((x, y), hr)
                                }
                            } else {
                                f64::INFINITY
                            }
                        }
                        _ => {
                            let hx = 0.5 * (hb[0] + hb[2]) as f64;
                            let hy = 0.5 * (hb[1] + hb[3]) as f64;
                            (x - hx).hypot(y - hy)
                        }
                    })
                    .fold(f64::INFINITY, f64::min);
                if d > worst_dist {
                    worst_dist = d;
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

    // 6. Quantum airbridge pier-to-underpass clearance check (including nested/overlapping polygons).
    for &(bridge_layer, under_layer, min_clr) in &rules.airbridge_rules {
        let req_m = length_from_nm(min_clr.0 as f64).into_base();
        let collect_layer = |target_layer: i16| -> Vec<SpaceFeature<'_>> {
            cell.elements
                .iter()
                .enumerate()
                .filter_map(|(i, e)| {
                    let (polyline, half_width) = element_segments_and_halfwidth(e, target_layer)?;
                    let polygon = match e {
                        GdsElement::Boundary { points, .. } => Some(strip_closing_vertex(points)),
                        _ => None,
                    };
                    Some(SpaceFeature {
                        elem_idx: i,
                        polyline,
                        half_width,
                        polygon,
                    })
                })
                .collect()
        };
        let bridges = collect_layer(bridge_layer);
        let unders = collect_layer(under_layer);
        for b in &bridges {
            for u in &unders {
                let nested = b.polygon.is_some_and(|ring| {
                    element_sample_points_with_midpoints(&cell.elements[u.elem_idx])
                        .into_iter()
                        .any(|pt| point_in_polygon(pt, ring))
                }) || u.polygon.is_some_and(|ring| {
                    element_sample_points_with_midpoints(&cell.elements[b.elem_idx])
                        .into_iter()
                        .any(|pt| point_in_polygon(pt, ring))
                });
                let d_nm = if nested {
                    0.0
                } else {
                    polyline_pair_distance_nm(&b.polyline, &u.polyline)
                        - b.half_width
                        - u.half_width
                };
                if d_nm + 0.5 < min_clr.0 as f64 {
                    violations.push(MaskViolation {
                        kind: MaskViolationKind::AirbridgeClearance,
                        layer: bridge_layer,
                        measured: length_from_nm(d_nm.max(0.0)).into_base(),
                        required: req_m,
                        message: format!(
                            "airbridge pier #{} (layer {bridge_layer}) to underpass #{} (layer {under_layer}) clearance {:.1} nm < {} nm",
                            b.elem_idx,
                            u.elem_idx,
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

/// Minimum physical feature width of a closed polygon via rotating-caliper projection span
/// across all edge normals (exact for convex shapes including rotated strips and tessellated
/// circular membranes without falsely flagging short chord edges), augmented with inward
/// vertex-to-non-adjacent-edge thickness checks for concave polygons (L/U/annular shapes).
fn polygon_min_width_nm(pts: &[(i32, i32)]) -> Option<f64> {
    let ring = strip_closing_vertex(pts);
    let n = ring.len();
    if n < 3 {
        return None;
    }
    let mut best = f64::INFINITY;
    // 1. Rotating-caliper minimum breadth across every edge normal direction.
    for i in 0..n {
        let a = ring[i];
        let b = ring[(i + 1) % n];
        let ex = (b.0 - a.0) as f64;
        let ey = (b.1 - a.1) as f64;
        let elen = ex.hypot(ey);
        if elen < 1e-9 {
            continue;
        }
        let nx = -ey / elen;
        let ny = ex / elen;
        let mut p_min = f64::INFINITY;
        let mut p_max = f64::NEG_INFINITY;
        for &(vx, vy) in ring {
            let proj = (vx as f64) * nx + (vy as f64) * ny;
            p_min = p_min.min(proj);
            p_max = p_max.max(proj);
        }
        let span = p_max - p_min;
        if span > 0.0 && span < best {
            best = span;
        }
    }

    // 2. If concave, also measure minimum inward distance from vertices to non-adjacent edges.
    let mut has_pos = false;
    let mut has_neg = false;
    for i in 0..n {
        let p0 = ring[(i + n - 1) % n];
        let p1 = ring[i];
        let p2 = ring[(i + 1) % n];
        let cross = ((p1.0 - p0.0) as f64) * ((p2.1 - p1.1) as f64)
            - ((p1.1 - p0.1) as f64) * ((p2.0 - p1.0) as f64);
        if cross > 1e-6 {
            has_pos = true;
        } else if cross < -1e-6 {
            has_neg = true;
        }
    }
    if has_pos && has_neg {
        for i in 0..n {
            let v = (ring[i].0 as f64, ring[i].1 as f64);
            for e in 0..n {
                let e_next = (e + 1) % n;
                if e == i || e_next == i {
                    continue;
                }
                let a = (ring[e].0 as f64, ring[e].1 as f64);
                let b = (ring[e_next].0 as f64, ring[e_next].1 as f64);
                let (d, closest) = dist_point_seg_with_closest_nm(v, a, b);
                if d > 1e-6 && d < best {
                    let mid = (0.5 * (v.0 + closest.0), 0.5 * (v.1 + closest.1));
                    if point_in_polygon(mid, ring) {
                        best = d;
                    }
                }
            }
        }
    }
    best.is_finite().then_some(best)
}

fn element_sample_points_with_midpoints(elem: &GdsElement) -> Vec<(f64, f64)> {
    match elem {
        GdsElement::Boundary { points, .. } => {
            let ring = strip_closing_vertex(points);
            let n = ring.len();
            let mut out = Vec::with_capacity(2 * n);
            for i in 0..n {
                let a = ring[i];
                let b = ring[(i + 1) % n];
                out.push((a.0 as f64, a.1 as f64));
                out.push((
                    0.5 * (a.0 as f64 + b.0 as f64),
                    0.5 * (a.1 as f64 + b.1 as f64),
                ));
            }
            out
        }
        GdsElement::Path { points, .. } => {
            let mut out = Vec::with_capacity(2 * points.len());
            for &(x, y) in points {
                out.push((x as f64, y as f64));
            }
            for w in points.windows(2) {
                out.push((
                    0.5 * (w[0].0 as f64 + w[1].0 as f64),
                    0.5 * (w[0].1 as f64 + w[1].1 as f64),
                ));
            }
            out
        }
        _ => Vec::new(),
    }
}

fn element_edge_segments(elem: &GdsElement) -> Vec<(Point, Point)> {
    match elem {
        GdsElement::Boundary { points, .. } => {
            let ring = strip_closing_vertex(points);
            let n = ring.len();
            (0..n)
                .map(|i| {
                    let a = ring[i];
                    let b = ring[(i + 1) % n];
                    (
                        Point::new(Nm(a.0 as i64), Nm(a.1 as i64)),
                        Point::new(Nm(b.0 as i64), Nm(b.1 as i64)),
                    )
                })
                .collect()
        }
        GdsElement::Path { points, .. } => points
            .windows(2)
            .map(|w| {
                (
                    Point::new(Nm(w[0].0 as i64), Nm(w[0].1 as i64)),
                    Point::new(Nm(w[1].0 as i64), Nm(w[1].1 as i64)),
                )
            })
            .collect(),
        _ => Vec::new(),
    }
}

/// Ray-casting point-in-polygon test (inclusive of boundary edges).
fn point_in_polygon(pt: (f64, f64), ring: &[(i32, i32)]) -> bool {
    let n = ring.len();
    if n < 3 {
        return false;
    }
    let (px, py) = pt;
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (ring[i].0 as f64, ring[i].1 as f64);
        let (xj, yj) = (ring[j].0 as f64, ring[j].1 as f64);
        // Check if on edge segment within 0.5 nm.
        let (d, _) = dist_point_seg_with_closest_nm(pt, (xi, yi), (xj, yj));
        if d <= 0.5 {
            return true;
        }
        let intersects = ((yi > py) != (yj > py)) && (px < (xj - xi) * (py - yi) / (yj - yi) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn dist_point_seg_with_closest_nm(
    p: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
) -> (f64, (f64, f64)) {
    let abx = b.0 - a.0;
    let aby = b.1 - a.1;
    let len2 = abx * abx + aby * aby;
    let t = if len2 <= 1e-18 {
        0.0
    } else {
        (((p.0 - a.0) * abx + (p.1 - a.1) * aby) / len2).clamp(0.0, 1.0)
    };
    let cx = a.0 + t * abx;
    let cy = a.1 + t * aby;
    ((p.0 - cx).hypot(p.1 - cy), (cx, cy))
}

fn dist_point_polygon_boundary_nm(pt: (f64, f64), ring: &[(i32, i32)]) -> f64 {
    let n = ring.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let a = (ring[i].0 as f64, ring[i].1 as f64);
        let b = (ring[(i + 1) % n].0 as f64, ring[(i + 1) % n].1 as f64);
        let (d, _) = dist_point_seg_with_closest_nm(pt, a, b);
        if d < best {
            best = d;
        }
    }
    best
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
        } if *layer == target_layer => (points.as_slice(), (*width as i64).abs() / 2),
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
            Some((v, 0.5 * (*width as f64).abs()))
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
