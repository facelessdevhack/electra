//! Board-geometry physics checks: HV creepage spacing, ampacity headroom, shared `core_checks`,
//! HDI via census, micro-via aspect ratio check, and net length / group skew.

use crate::ampacity::CopperWeight;
use aequitas::systems::si::{
    quantities::{Dimensionless, ElectricCurrent, Length, TemperatureDifference},
    units::Millimeter,
};
use electra_board::{
    board::{Board, NetClassKind, NetId, ViaKind},
    geom::{GridSpec, Point},
    rules::DesignRules,
};

use crate::ampacity::ipc2221_min_width;

use super::check::{Bound, Check};

/// Smallest edge/centre spacing between copper features of two *different* nets where at least
/// one is high-voltage ([`NetClassKind::Hv`]).
///
/// Considers pad-to-pad and pad/via-to-via centres, exempting same-component pad pairs closer
/// than 1.0 mm. Returns `+∞` when no cross-net HV pair exists.
#[must_use]
pub fn min_hv_spacing(board: &Board<GridSpec>) -> Length {
    let is_hv = |n: NetId| matches!(board.class_of(n), NetClassKind::Hv);
    let mut feats: Vec<(Point, NetId, bool)> = Vec::new();
    for p in &board.pads {
        if let Some(n) = p.net {
            feats.push((p.pos, n, false));
        }
    }
    for v in &board.vias {
        feats.push((v.pos, v.net, true));
    }
    let mut min_m = f64::INFINITY;
    for i in 0..feats.len() {
        let (pi, ni, is_via_i) = feats[i];
        for &(pj, nj, is_via_j) in feats.iter().skip(i + 1) {
            if ni == nj || !(is_hv(ni) || is_hv(nj)) {
                continue;
            }
            let d_m = pi.euclid(pj).into_base();
            if !is_via_i && !is_via_j && d_m < Length::from_unit::<Millimeter>(1.).into_base() {
                continue;
            }
            if d_m < min_m {
                min_m = d_m;
            }
        }
    }
    Length::from_base(min_m)
}

/// Worst-case ampacity headroom across all current-carrying non-plane nets:
/// `min_net (narrowest_routed_width − IPC2221_required_width)`.
///
/// Negative values indicate an under-sized track; `+∞` indicates no carrying non-plane net has
/// routed tracks.
#[must_use]
pub fn worst_ampacity_margin(
    board: &Board<GridSpec>,
    current_of: impl Fn(NetId) -> ElectricCurrent,
    temp_rise: TemperatureDifference,
    copper: CopperWeight,
) -> Length {
    let mut worst_m = f64::INFINITY;
    for net in &board.nets {
        let current = current_of(net.id);
        if current.into_base() <= 0.0 {
            continue;
        }
        if board.zones.iter().any(|z| z.net == net.id) {
            continue;
        }
        let actual_m = board
            .tracks
            .iter()
            .filter(|t| t.net == net.id)
            .map(|t| t.width.length().into_base())
            .fold(f64::INFINITY, f64::min);
        if !actual_m.is_finite() {
            continue;
        }
        let required_m = ipc2221_min_width(current, temp_rise, copper, true).into_base();
        worst_m = worst_m.min(actual_m - required_m);
    }
    Length::from_base(worst_m)
}

/// Five core physics checks shared across board designs: thermal rise, ampacity headroom, copper
/// imbalance, via-adjacency count, and dangling track ends.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn core_checks(
    peak_rise: TemperatureDifference,
    dt_max: TemperatureDifference,
    ampacity_margin: Length,
    copper_imbalance: Dimensionless,
    copper_imbalance_max: Dimensionless,
    via_adjacency: usize,
    dangling: usize,
) -> Vec<Check> {
    vec![
        Check::Rise(Bound::upper("thermal rise", peak_rise, dt_max)),
        Check::Length(Bound::lower(
            "ampacity headroom",
            ampacity_margin,
            Length::default(),
        )),
        Check::Fraction(Bound::upper(
            "copper imbalance",
            copper_imbalance,
            copper_imbalance_max,
        )),
        Check::Count(Bound::upper("via-adjacency", via_adjacency, 0)),
        Check::Count(Bound::upper("dangling ends", dangling, 0)),
    ]
}

/// Census of via construction classes on a board.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ViaCensus {
    /// Full-stack mechanically-drilled vias.
    pub through: usize,
    /// Outer-to-inner mechanically-drilled vias.
    pub blind: usize,
    /// Inner-to-inner mechanically-drilled vias.
    pub buried: usize,
    /// Laser-drilled adjacent-layer build-up (HDI) micro-vias.
    pub micro: usize,
    /// Vias sitting in a pad, filled and plated over (VIPPO).
    pub vippo: usize,
}

/// Tally the board's vias by construction class and VIPPO fill status.
#[must_use]
pub fn via_census(board: &Board<GridSpec>) -> ViaCensus {
    let mut c = ViaCensus::default();
    for v in &board.vias {
        match v.kind {
            ViaKind::Through => c.through += 1,
            ViaKind::Blind => c.blind += 1,
            ViaKind::Buried => c.buried += 1,
            ViaKind::Micro => c.micro += 1,
        }
        if v.filled {
            c.vippo += 1;
        }
    }
    c
}

/// HDI manufacturability check for micro-via aspect ratio (`build_up / rules.microvia_drill`).
///
/// Passes vacuously (`0.0 <= rules.max_microvia_ar`) when the board contains no micro-vias.
#[must_use]
pub fn microvia_aspect_check(
    board: &Board<GridSpec>,
    rules: &DesignRules,
    build_up: Length,
) -> Check {
    let has_micro = board.vias.iter().any(|v| matches!(v.kind, ViaKind::Micro));
    let drill_m = rules.microvia_drill.length().into_base();
    let mut ar = if has_micro && drill_m > 0.0 {
        build_up.into_base() / drill_m
    } else if has_micro {
        f64::INFINITY
    } else {
        0.0
    };
    if ar > rules.max_microvia_ar && ar <= rules.max_microvia_ar + 1e-9 {
        ar = rules.max_microvia_ar;
    }
    Check::Ratio(Bound::upper(
        "microvia aspect ratio",
        Dimensionless::from_base(ar),
        Dimensionless::from_base(rules.max_microvia_ar),
    ))
}

/// Total routed copper length on `net` (sum of its track-segment lengths).
#[must_use]
pub fn net_length(board: &Board<GridSpec>, net: NetId) -> Length {
    let total_m: f64 = board
        .tracks
        .iter()
        .filter(|t| t.net == net)
        .map(|t| t.start.euclid(t.end).into_base())
        .sum();
    Length::from_base(total_m)
}

/// Length skew (`max - min`) across the routed nets in `nets`.
///
/// Returns zero when fewer than two nets in `nets` have non-zero routed copper.
#[must_use]
pub fn group_skew(board: &Board<GridSpec>, nets: &[NetId]) -> Length {
    let lens: Vec<f64> = nets
        .iter()
        .map(|&n| net_length(board, n).into_base())
        .filter(|&l| l > 0.0)
        .collect();
    if lens.len() < 2 {
        return Length::default();
    }
    let max = lens.iter().copied().fold(0.0_f64, f64::max);
    let min = lens.iter().copied().fold(f64::INFINITY, f64::min);
    Length::from_base(max - min)
}
