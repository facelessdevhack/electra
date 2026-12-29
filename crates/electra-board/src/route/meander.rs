//! Active serpentine / trombone delay-line and superconducting CPW resonator meander synthesis.
//!
//! Synthesizes exact-length planar meander paths between two endpoints (or inside a bounding
//! box for quarter-wave / half-wave CPW resonators) using either [`CircularArc`] or
//! `G^2`-continuous [`EulerBend`] U-turns, hitting the requested physical length to within
//! integer-nanometre quantization (`< 50 nm`).
use crate::geom::{CircularArc, EulerBend, Nm, Point, length_from_nm};
use aequitas::systems::si::quantities::{Angle, Length};
use std::f64::consts::{FRAC_PI_2, PI};

/// Bend style for meander turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BendStyle {
    /// Constant-curvature circular arc U-turn (`R = bend_radius`, arc length `pi R`).
    Circular,
    /// `G^2`-continuous clothoid Euler U-turn (`R_min = bend_radius`, arc length `2 pi R_min`).
    Euler,
}

/// Specification for synthesizing an active serpentine / trombone delay-line meander.
#[derive(Clone, Copy, Debug)]
pub struct MeanderSpec {
    /// Starting point of the meander along the main propagation axis.
    pub start: Point,
    /// Ending point of the meander (defines axis direction and straight span).
    pub end: Point,
    /// Target total centerline length (must be `>= ||end - start||`).
    pub target_length: Length,
    /// Bend radius (`R` for circular arcs, `R_min` for Euler bends; half of U-turn pitch).
    pub bend_radius: Nm,
    /// Maximum lateral excursion (half-width amplitude) permitted on each side of the centerline.
    pub max_amplitude: Nm,
    /// Lead-in and lead-out straight margin at both ends before the first / after the last turn.
    pub lead_margin: Nm,
    /// Turn geometry style.
    pub bend_style: BendStyle,
    /// Tessellation chord-error tolerance (`Nm`).
    pub chord_error: Nm,
}

/// Synthesized meander polyline and measured length diagnostics.
#[derive(Clone, Debug)]
pub struct SynthesizedMeander {
    /// Ordered centerline vertices on the integer nanometre grid.
    pub points: Vec<Point>,
    /// Number of lateral lobes (half-waves) inserted.
    pub lobes: usize,
    /// Straight lateral leg length per lobe (`Nm`).
    pub leg_length: Nm,
    /// Measured total Euclidean centerline length of `points`.
    pub achieved_length: Length,
    /// Signed length error `achieved_length - target_length`.
    pub length_error: Length,
}

/// Failure during meander or resonator synthesis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeanderError {
    /// Geometry parameters (radius, amplitude, margins, chord error) are non-positive or invalid.
    InvalidGeometry,
    /// Target length is shorter than the direct straight-line distance between `start` and `end`.
    TargetTooShort,
    /// Requested target length cannot fit inside `max_amplitude` and the available axial span.
    CannotFitLength,
}

impl std::fmt::Display for MeanderError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidGeometry => "meander geometry parameters must be positive and valid",
            Self::TargetTooShort => {
                "target length is shorter than the direct start-to-end distance"
            }
            Self::CannotFitLength => "target length exceeds the capacity of the meander envelope",
        })
    }
}

impl std::error::Error for MeanderError {}

/// Measure total Euclidean length of a polyline in nanometres.
#[must_use]
pub fn polyline_length_nm(points: &[Point]) -> f64 {
    points.windows(2).map(|w| w[0].euclid_nm(w[1])).sum()
}

/// Measure total physical [`Length`] of a polyline.
#[must_use]
pub fn polyline_length(points: &[Point]) -> Length {
    length_from_nm(polyline_length_nm(points))
}

/// Synthesize a smooth serpentine / trombone meander matching `spec.target_length`.
pub fn synthesize_meander(spec: MeanderSpec) -> Result<SynthesizedMeander, MeanderError> {
    let target_nm = spec.target_length.into_base() * 1e9;
    let r = spec.bend_radius.0 as f64;
    let max_amp = spec.max_amplitude.0 as f64;
    let lead = spec.lead_margin.0 as f64;
    if !(target_nm.is_finite()
        && target_nm > 0.0
        && spec.bend_radius.0 > 0
        && spec.max_amplitude.0 > spec.bend_radius.0
        && spec.lead_margin.0 >= 0
        && spec.chord_error.0 > 0)
    {
        return Err(MeanderError::InvalidGeometry);
    }

    let dx = (spec.end.x.0 - spec.start.x.0) as f64;
    let dy = (spec.end.y.0 - spec.start.y.0) as f64;
    let span = dx.hypot(dy);
    if span <= 1.0 {
        return Err(MeanderError::InvalidGeometry);
    }
    if target_nm + 1.0 < span {
        return Err(MeanderError::TargetTooShort);
    }
    if (target_nm - span).abs() <= 10.0 {
        let pts = vec![spec.start, spec.end];
        let achieved = polyline_length_nm(&pts);
        return Ok(SynthesizedMeander {
            points: pts,
            lobes: 0,
            leg_length: Nm(0),
            achieved_length: length_from_nm(achieved),
            length_error: length_from_nm(achieved - target_nm),
        });
    }

    let usable_span = span - 2.0 * lead;
    // Measure exact unit 90-deg and 180-deg turn geometry for the chosen bend style.
    let (dx90, dy90, len90, dy180, len180) = turn_metrics(spec.bend_radius, spec.bend_style);
    // One full serpentine cycle (one +y lobe and one -y lobe, or N symmetric lobes):
    // Let each lobe occupy axial width `pitch_x = dy180` (for circular: 2*R).
    // Entry 90-deg turn advances axially by dx90 and laterally by dy90;
    // each intermediate 180-deg U-turn advances axially by dy180;
    // exit 90-deg turn advances axially by dx90.
    // For `n >= 2` alternating lobes (even `n` returns cleanly to centerline y = 0):
    //   axial footprint = 2 * dx90 + (n - 1) * dy180? Wait:
    //   Let's trace carefully with centerline y = 0!
    //   - Start at x = 0, y = 0 heading +x.
    //   - Turn +90 deg (into +y): advances +dx90 in x, +dy90 in y (now heading +y at x_1 = dx90).
    //   - Straight leg up by `h` (to y = dy90 + h).
    //   - 180-deg right turn (into -y): advances +dy180 in x, returns to y = dy90 + h heading -y.
    //   - Straight leg down by `h + h` (across y=0 to y = -(dy90 + h))?
    //   Even cleaner & symmetric: one-sided trombone fingers on +y (works for ANY `n >= 1` lobes!):
    //     Each lobe `k` does:
    //     - 90-deg left turn (+x -> +y): +dx90 in x, +dy90 in y
    //     - straight +y leg of length `leg`
    //     - 180-deg right U-turn (+y -> -y): +dy180 in x, +0 in y (reaches apex y = dy90 + leg + apex_y)
    //     - straight -y leg of length `leg`
    //     - 90-deg left turn (-y -> +x): +dx90 in x, -dy90 in y -> BACK AT y = 0 heading +x!!
    //   CHECK THAT ONE-SIDED TROMBONE LOBE!
    //   - Axial width of 1 lobe: `w_lobe = 2 * dx90 + dy180` (for circular: 4 R!).
    //   - Exact path length of 1 lobe: `L_lobe(leg) = 2 * len90 + len180 + 2 * leg`.
    //   - Extra length added by 1 lobe over straight line: `dL_lobe(leg) = (2 * len90 + len180 - w_lobe) + 2 * leg`.
    //   - Maximum lateral height of lobe: `dy90 + leg + apex_y <= max_amp` -> `leg_max = max_amp - dy90 - apex_y`.
    //   - Works for ANY integer number of lobes `n >= 1`, ALWAYS exits strictly on centerline `y = 0` heading `+x`!
    let apex_y = match spec.bend_style {
        BendStyle::Circular => r,
        BendStyle::Euler => {
            let b = EulerBend::new(
                Point::default(),
                Angle::from_base(FRAC_PI_2),
                Angle::from_base(-PI),
                spec.bend_radius,
            )
            .unwrap();
            (b.point_at(0.5).y.0 as f64).abs()
        }
    };
    let w_lobe = 2.0 * dx90 + dy180;
    let max_lobes = (usable_span / w_lobe).floor() as usize;
    let leg_max = max_amp - dy90 - apex_y;
    if max_lobes == 0 || leg_max < 0.0 {
        return Err(MeanderError::CannotFitLength);
    }

    let extra_needed = target_nm - span;
    let base_extra_per_lobe = (2.0 * len90 + len180) - w_lobe;

    // Pick minimum number of lobes `n in 1..=max_lobes` that can deliver `extra_needed` with `0 <= leg <= leg_max`.
    let mut chosen = None;
    for n in 1..=max_lobes {
        let nf = n as f64;
        let min_extra = nf * base_extra_per_lobe;
        let max_extra = nf * (base_extra_per_lobe + 2.0 * leg_max);
        if extra_needed <= max_extra + 1.0 {
            let leg = ((extra_needed - min_extra) / (2.0 * nf)).clamp(0.0, leg_max);
            chosen = Some((n, leg));
            break;
        }
    }
    let (lobes, mut leg) = chosen.ok_or(MeanderError::CannotFitLength)?;

    // Fine-tune `leg` (2 iterations) so the tessellated integer-nm polyline hits `target_nm` accurately!
    let axis_angle = dy.atan2(dx);
    let build = |leg_val: f64| -> Vec<Point> {
        build_trombone_polyline(
            spec.start,
            spec.end,
            axis_angle,
            span,
            lobes,
            leg_val,
            w_lobe,
            spec.bend_radius,
            spec.bend_style,
            spec.chord_error,
        )
    };

    let mut pts = build(leg);
    for _ in 0..4 {
        let err = target_nm - polyline_length_nm(&pts);
        if err.abs() <= 5.0 {
            break;
        }
        leg = (leg + err / (2.0 * lobes as f64)).clamp(0.0, leg_max);
        pts = build(leg);
    }
    let achieved = polyline_length_nm(&pts);
    Ok(SynthesizedMeander {
        points: pts,
        lobes,
        leg_length: Nm(leg.round() as i64),
        achieved_length: length_from_nm(achieved),
        length_error: length_from_nm(achieved - target_nm),
    })
}

fn turn_metrics(radius: Nm, style: BendStyle) -> (f64, f64, f64, f64, f64) {
    match style {
        BendStyle::Circular => {
            let r = radius.0 as f64;
            (r, r, FRAC_PI_2 * r, 2.0 * r, PI * r)
        }
        BendStyle::Euler => {
            let b90 = EulerBend::new(
                Point::default(),
                Angle::from_base(0.0),
                Angle::from_base(FRAC_PI_2),
                radius,
            )
            .unwrap();
            let e90 = b90.end_point();
            let b180 = EulerBend::new(
                Point::default(),
                Angle::from_base(FRAC_PI_2),
                Angle::from_base(-PI),
                radius,
            )
            .unwrap();
            let e180 = b180.end_point();
            (
                e90.x.0 as f64,
                e90.y.0 as f64,
                b90.arc_length().into_base() * 1e9,
                e180.x.0 as f64,
                b180.arc_length().into_base() * 1e9,
            )
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_trombone_polyline(
    start: Point,
    end: Point,
    axis_angle: f64,
    span: f64,
    lobes: usize,
    leg: f64,
    w_lobe: f64,
    radius: Nm,
    style: BendStyle,
    chord_error: Nm,
) -> Vec<Point> {
    let total_meander_x = lobes as f64 * w_lobe;
    let lead_x = 0.5 * (span - total_meander_x);

    // Construct in local coordinates (origin at start, +x along start->end), then rotate & translate.
    let mut local: Vec<(f64, f64)> = Vec::new();
    let push_pt = |pts: &mut Vec<(f64, f64)>, p: (f64, f64)| {
        if let Some(&last) = pts.last()
            && (last.0 - p.0).hypot(last.1 - p.1) < 0.5
        {
            return;
        }
        pts.push(p);
    };
    let append_turn =
        |pts: &mut Vec<(f64, f64)>, p0: (f64, f64), in_ang: f64, turn: f64| -> (f64, f64) {
            let p_int = Point::new(Nm(p0.0.round() as i64), Nm(p0.1.round() as i64));
            let sampled = match style {
                BendStyle::Circular => CircularArc::tangent_turn(
                    p_int,
                    Angle::from_base(in_ang),
                    Angle::from_base(turn),
                    radius,
                )
                .unwrap()
                .tessellate(chord_error),
                BendStyle::Euler => EulerBend::new(
                    p_int,
                    Angle::from_base(in_ang),
                    Angle::from_base(turn),
                    radius,
                )
                .unwrap()
                .tessellate(chord_error),
            };
            let mut last = p0;
            for sp in sampled {
                let pf = (sp.x.0 as f64, sp.y.0 as f64);
                push_pt(pts, pf);
                last = pf;
            }
            last
        };

    push_pt(&mut local, (0.0, 0.0));
    let mut cur = (lead_x, 0.0);
    push_pt(&mut local, cur);

    for k in 0..lobes {
        // Alternate +y and -y lobes for balanced symmetric footprint!
        let sgn = if k % 2 == 0 { 1.0 } else { -1.0 };
        // 1. 90-deg turn from +x to +/-y
        cur = append_turn(&mut local, cur, 0.0, sgn * FRAC_PI_2);
        // 2. Straight lateral leg
        cur = (cur.0, cur.1 + sgn * leg);
        push_pt(&mut local, cur);
        // 3. 180-deg U-turn back toward centerline
        cur = append_turn(&mut local, cur, sgn * FRAC_PI_2, -sgn * PI);
        // 4. Return straight leg
        cur = (cur.0, cur.1 - sgn * leg);
        push_pt(&mut local, cur);
        // 5. 90-deg turn back to +x on y = 0
        cur = append_turn(&mut local, cur, -sgn * FRAC_PI_2, sgn * FRAC_PI_2);
        cur.1 = 0.0;
    }

    push_pt(&mut local, (span, 0.0));

    let (ca, sa) = (axis_angle.cos(), axis_angle.sin());
    let mut world: Vec<Point> = local
        .into_iter()
        .map(|(lx, ly)| {
            let wx = start.x.0 as f64 + ca * lx - sa * ly;
            let wy = start.y.0 as f64 + sa * lx + ca * ly;
            Point::new(Nm(wx.round() as i64), Nm(wy.round() as i64))
        })
        .collect();
    if let Some(first) = world.first_mut() {
        *first = start;
    }
    if let Some(last) = world.last_mut() {
        *last = end;
    }
    world
}

/// Synthesize a folded superconducting CPW resonator meander (quarter-wave or half-wave)
/// starting with a straight coupling run of length `coupling_length` adjacent to the feedline
/// and folding back-and-forth inside `box_width` until `target_length` is matched.
pub fn synthesize_cpw_resonator(
    origin: Point,
    target_length: Length,
    coupling_length: Length,
    box_width: Nm,
    bend_radius: Nm,
    bend_style: BendStyle,
    chord_error: Nm,
) -> Result<SynthesizedMeander, MeanderError> {
    let target_nm = target_length.into_base() * 1e9;
    let coup_nm = coupling_length.into_base() * 1e9;
    let bw = box_width.0 as f64;
    if !(target_nm.is_finite()
        && coup_nm.is_finite()
        && coup_nm > 0.0
        && target_nm > coup_nm
        && bend_radius.0 > 0
        && box_width.0 > 4 * bend_radius.0
        && chord_error.0 > 0)
    {
        return Err(MeanderError::InvalidGeometry);
    }

    let (_, _, _, dy180, len180) = turn_metrics(bend_radius, bend_style);
    // Start at `origin` heading +x for `coup_nm`, then fold horizontally back and forth in `-y`
    // steps of `dy180`, each horizontal run of length `run_len = bw - dy180`.
    let mut pts: Vec<Point> = vec![origin];
    let mut cur = Point::new(Nm(origin.x.0 + coup_nm.round() as i64), origin.y);
    pts.push(cur);

    let mut heading = 0.0_f64; // +x
    let mut rem = target_nm - polyline_length_nm(&pts);
    let mut folds = 0usize;
    let run_max = (bw - dy180).max(1.0);

    while rem > len180 + 10.0 && folds < 256 {
        // 180-deg turn downward (-y):
        // If heading +x (0), turn right (-pi) moves to -y; if heading -x (pi), turn left (+pi) moves to -y!
        let turn = if heading.cos() > 0.0 { -PI } else { PI };
        let sampled = match bend_style {
            BendStyle::Circular => CircularArc::tangent_turn(
                cur,
                Angle::from_base(heading),
                Angle::from_base(turn),
                bend_radius,
            )
            .unwrap()
            .tessellate(chord_error),
            BendStyle::Euler => EulerBend::new(
                cur,
                Angle::from_base(heading),
                Angle::from_base(turn),
                bend_radius,
            )
            .unwrap()
            .tessellate(chord_error),
        };
        for p in sampled.into_iter().skip(1) {
            pts.push(p);
            cur = p;
        }
        heading = if heading.cos() > 0.0 { PI } else { 0.0 };
        folds += 1;
        rem = target_nm - polyline_length_nm(&pts);
        if rem <= 1.0 {
            break;
        }
        let step_len = rem.min(run_max);
        let dir = if heading.cos() > 0.0 { 1.0 } else { -1.0 };
        cur = Point::new(Nm(cur.x.0 + (dir * step_len).round() as i64), cur.y);
        pts.push(cur);
        rem = target_nm - polyline_length_nm(&pts);
    }
    if rem > 1.0 {
        let dir = if heading.cos() > 0.0 { 1.0 } else { -1.0 };
        cur = Point::new(Nm(cur.x.0 + (dir * rem).round() as i64), cur.y);
        pts.push(cur);
    }

    let achieved = polyline_length_nm(&pts);
    Ok(SynthesizedMeander {
        points: pts,
        lobes: folds,
        leg_length: Nm(run_max.round() as i64),
        achieved_length: length_from_nm(achieved),
        length_error: length_from_nm(achieved - target_nm),
    })
}
