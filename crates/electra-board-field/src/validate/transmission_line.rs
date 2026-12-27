//! Transmission-line length checks (`λ / 10` threshold) for high-frequency signal traces.

use aequitas::systems::si::{
    constants::SPEED_OF_LIGHT,
    quantities::{Dimensionless, Frequency, Length},
};
use electra_board::{
    board::{Board, NetId},
    geom::GridSpec,
};

use super::board_checks::net_length;

/// Default FR4 nominal relative permittivity (`ε_r = 4.5`).
const FR4_EPSILON_R: f64 = 4.5;

/// Maximum routed length `λ / 10 = c₀ / (10 · f · √ε_r)` before a trace must be treated as a
/// transmission line.
///
/// Returns `+∞` for non-positive frequency, and defaults `epsilon_r` to `4.5` (FR4) when `None`.
#[must_use]
pub fn transmission_line_threshold(freq: Frequency, epsilon_r: Option<Dimensionless>) -> Length {
    let f = freq.into_base();
    if !(f.is_finite() && f > 0.0) {
        return Length::from_base(f64::INFINITY);
    }
    let er = epsilon_r.map_or(FR4_EPSILON_R, |e| e.into_base());
    let er_eff = if er.is_finite() && er > 0.0 {
        er
    } else {
        FR4_EPSILON_R
    };
    let c0 = *SPEED_OF_LIGHT.as_base();
    Length::from_base(c0 / (10.0 * f * er_eff.sqrt()))
}

/// A net whose routed length exceeds the `λ / 10` transmission-line threshold.
#[derive(Debug, Clone, PartialEq)]
pub struct TransmissionLineViolation {
    /// Violating net identifier.
    pub net: NetId,
    /// Net name for reporting.
    pub net_name: String,
    /// Total routed length of the net.
    pub length: Length,
    /// `λ / 10` threshold length.
    pub threshold: Length,
}

impl TransmissionLineViolation {
    /// True when the net's routed length exceeds the threshold.
    #[must_use]
    pub fn is_violation(&self) -> bool {
        self.length.into_base() > self.threshold.into_base()
    }

    /// Excess length over the threshold (negative when within budget).
    #[must_use]
    pub fn excess(&self) -> Length {
        Length::from_base(self.length.into_base() - self.threshold.into_base())
    }
}

/// Check every routed net in `signal_nets` (or all nets in `board` when `signal_nets` is empty)
/// against the `λ / 10` transmission-line threshold at `freq`.
#[must_use]
pub fn check_transmission_line_lengths(
    board: &Board<GridSpec>,
    freq: Frequency,
    signal_nets: &[NetId],
    epsilon_r: Option<Dimensionless>,
) -> Vec<TransmissionLineViolation> {
    let threshold = transmission_line_threshold(freq, epsilon_r);
    let nets_to_check: Vec<NetId> = if signal_nets.is_empty() {
        board.nets.iter().map(|n| n.id).collect()
    } else {
        signal_nets.to_vec()
    };
    nets_to_check
        .into_iter()
        .filter_map(|net| {
            let length = net_length(board, net);
            if length.into_base() <= 0.0 {
                return None;
            }
            let net_name = board
                .nets
                .get(net.0 as usize)
                .map(|n| n.name.clone())
                .unwrap_or_default();
            Some(TransmissionLineViolation {
                net,
                net_name,
                length,
                threshold,
            })
        })
        .filter(TransmissionLineViolation::is_violation)
        .collect()
}
