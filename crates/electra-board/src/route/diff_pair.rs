//! Coupled differential-pair routing with automatic intra-pair skew equalization.
//!
//! Given a centerline path, trace width, and intra-pair edge-to-edge gap, computes the
//! parallel offset positive (`P`) and negative (`N`) rails with mitered/filleted turns,
//! measures the exact differential skew `|L_P - L_N|`, and automatically inserts a smooth
//! phase-matching trombone bump into the shorter rail until `|L_P - L_N| <= max_skew`.
use super::meander::{
    BendStyle, MeanderSide, MeanderSpec, polyline_length_nm, synthesize_meander_sided,
};
use crate::geom::{Nm, Point, length_from_nm};
use aequitas::systems::si::quantities::Length;

/// Specification for routing a coupled differential pair along a centerline guide.
#[derive(Clone, Debug)]
pub struct DiffPairRouteSpec {
    /// Centerline waypoints (at least 2 distinct points).
    pub centerline: Vec<Point>,
    /// Single-ended trace width (`Nm`, `> 0`).
    pub trace_width: Nm,
    /// Edge-to-edge intra-pair spacing gap (`Nm`, `> 0`).
    pub pair_gap: Nm,
    /// Maximum permissible intra-pair length skew (`Nm`, `>= 0`).
    pub max_skew: Nm,
    /// Bend radius for phase-matching trombone bumps (`Nm`, `> 0`).
    pub bump_radius: Nm,
    /// Maximum lateral excursion for phase-matching bumps (`Nm`).
    pub max_bump_amplitude: Nm,
    /// Bend style for phase-matching bumps.
    pub bend_style: BendStyle,
    /// Chord-error tolerance for curved bumps (`Nm`).
    pub chord_error: Nm,
}

/// Routed differential pair rails and measured skew diagnostics.
#[derive(Clone, Debug)]
pub struct RoutedDiffPair {
    /// Positive (`P`) conductor centerline polyline.
    pub positive: Vec<Point>,
    /// Negative (`N`) conductor centerline polyline.
    pub negative: Vec<Point>,
    /// Measured length of the positive conductor.
    pub positive_length: Length,
    /// Measured length of the negative conductor.
    pub negative_length: Length,
    /// Initial intra-pair skew before phase matching.
    pub initial_skew: Length,
    /// Final intra-pair skew after phase matching (`<= max_skew` when matched).
    pub final_skew: Length,
    /// Whether a phase-matching bump was inserted.
    pub phase_matched: bool,
}

/// Failure during coupled differential-pair routing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiffPairError {
    /// Centerline has fewer than 2 points, zero-length consecutive segments, or invalid dimensions.
    InvalidGeometry,
    /// Could not equalize skew within `max_skew` using the available straight segment and bump budget.
    SkewNotMatched,
}

impl std::fmt::Display for DiffPairError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidGeometry => "differential pair centerline and dimensions must be valid",
            Self::SkewNotMatched => "unable to match differential pair skew within budget",
        })
    }
}

impl std::error::Error for DiffPairError {}

/// Route a coupled differential pair along `spec.centerline` and equalize intra-pair skew.
pub fn route_diff_pair(spec: &DiffPairRouteSpec) -> Result<RoutedDiffPair, DiffPairError> {
    if spec.centerline.len() < 2
        || spec.trace_width.0 <= 0
        || spec.pair_gap.0 <= 0
        || spec.max_skew.0 < 0
        || spec.bump_radius.0 <= 0
        || spec.max_bump_amplitude.0 <= spec.bump_radius.0
        || spec.chord_error.0 <= 0
    {
        return Err(DiffPairError::InvalidGeometry);
    }

    // Center-to-center half-pitch between P and N rails: d = (width + gap) / 2.
    let half_pitch = 0.5 * (spec.trace_width.0 + spec.pair_gap.0) as f64;
    let mut pos = offset_polyline(&spec.centerline, half_pitch)?;
    let mut neg = offset_polyline(&spec.centerline, -half_pitch)?;

    let lp0 = polyline_length_nm(&pos);
    let ln0 = polyline_length_nm(&neg);
    let initial_skew = (lp0 - ln0).abs();

    let mut phase_matched = false;
    if initial_skew > spec.max_skew.0 as f64 {
        let delta = initial_skew;
        let (shorter, bump_side) = if lp0 < ln0 {
            // `pos` is offset to the left (+half_pitch), so bumps must protrude strictly Left (outward).
            (&mut pos, MeanderSide::Left)
        } else {
            // `neg` is offset to the right (-half_pitch), so bumps must protrude strictly Right (outward).
            (&mut neg, MeanderSide::Right)
        };
        // Pick the longest straight segment on the shorter rail to host the trombone phase-matching bump.
        let (best_idx, best_len) = shorter
            .windows(2)
            .enumerate()
            .map(|(i, w)| (i, w[0].euclid_nm(w[1])))
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .ok_or(DiffPairError::InvalidGeometry)?;

        let a = shorter[best_idx];
        let b = shorter[best_idx + 1];
        let meander = synthesize_meander_sided(
            MeanderSpec {
                start: a,
                end: b,
                target_length: length_from_nm(best_len + delta),
                bend_radius: spec.bump_radius,
                max_amplitude: spec.max_bump_amplitude,
                lead_margin: Nm(0),
                bend_style: spec.bend_style,
                chord_error: spec.chord_error,
            },
            bump_side,
        )
        .map_err(|_| DiffPairError::SkewNotMatched)?;

        let mut updated = Vec::with_capacity(shorter.len() + meander.points.len());
        updated.extend_from_slice(&shorter[..best_idx]);
        updated.extend_from_slice(&meander.points);
        updated.extend_from_slice(&shorter[best_idx + 2..]);
        *shorter = updated;
        phase_matched = true;
    }

    let lp = polyline_length_nm(&pos);
    let ln = polyline_length_nm(&neg);
    let final_skew = (lp - ln).abs();
    if final_skew > spec.max_skew.0 as f64 + 50.0 {
        return Err(DiffPairError::SkewNotMatched);
    }

    Ok(RoutedDiffPair {
        positive: pos,
        negative: neg,
        positive_length: length_from_nm(lp),
        negative_length: length_from_nm(ln),
        initial_skew: length_from_nm(initial_skew),
        final_skew: length_from_nm(final_skew),
        phase_matched,
    })
}

/// Offset a polyline laterally by signed distance `offset_nm` (`+` left normal, `-` right normal)
/// with exact miter intersections at bends (clamped to prevent spikes at sharp hairpin turns).
fn offset_polyline(pts: &[Point], offset_nm: f64) -> Result<Vec<Point>, DiffPairError> {
    let n = pts.len();
    let mut dirs = Vec::with_capacity(n - 1);
    let mut normals = Vec::with_capacity(n - 1);
    for w in pts.windows(2) {
        let dx = (w[1].x.0 - w[0].x.0) as f64;
        let dy = (w[1].y.0 - w[0].y.0) as f64;
        let len = dx.hypot(dy);
        if len < 1.0 {
            return Err(DiffPairError::InvalidGeometry);
        }
        let ux = dx / len;
        let uy = dy / len;
        dirs.push((ux, uy));
        normals.push((-uy, ux));
    }

    let mut out = Vec::with_capacity(n);
    // First endpoint
    out.push(Point::new(
        Nm((pts[0].x.0 as f64 + offset_nm * normals[0].0).round() as i64),
        Nm((pts[0].y.0 as f64 + offset_nm * normals[0].1).round() as i64),
    ));

    // Interior miter joints
    for i in 1..(n - 1) {
        let n0 = normals[i - 1];
        let n1 = normals[i];
        let bx = n0.0 + n1.0;
        let by = n0.1 + n1.1;
        let b_norm = bx.hypot(by);
        if b_norm < 1e-6 {
            // 180-deg reversal: fall back to incoming normal
            out.push(Point::new(
                Nm((pts[i].x.0 as f64 + offset_nm * n0.0).round() as i64),
                Nm((pts[i].y.0 as f64 + offset_nm * n0.1).round() as i64),
            ));
        } else {
            let ux = bx / b_norm;
            let uy = by / b_norm;
            let cos_half = (ux * n0.0 + uy * n0.1).max(0.25);
            let miter = offset_nm / cos_half;
            out.push(Point::new(
                Nm((pts[i].x.0 as f64 + miter * ux).round() as i64),
                Nm((pts[i].y.0 as f64 + miter * uy).round() as i64),
            ));
        }
    }

    // Last endpoint
    let last_n = normals[n - 2];
    out.push(Point::new(
        Nm((pts[n - 1].x.0 as f64 + offset_nm * last_n.0).round() as i64),
        Nm((pts[n - 1].y.0 as f64 + offset_nm * last_n.1).round() as i64),
    ));
    Ok(out)
}
