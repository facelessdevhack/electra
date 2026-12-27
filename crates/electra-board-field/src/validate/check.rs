//! Validation primitives: [`Check`] and [`PhysicsReport`].

/// One validated quantity: a measured `value` against a `limit`, with the direction of "good" and
/// a signed headroom `margin`.
#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    /// What is being checked.
    pub name: &'static str,
    /// Measured value.
    pub value: f64,
    /// Limit the value is compared against.
    pub limit: f64,
    /// Unit string for reporting.
    pub unit: &'static str,
    /// Whether the check passes.
    pub pass: bool,
    /// Signed headroom in `unit` (positive = margin to spare, negative = violation magnitude).
    pub margin: f64,
}

impl Check {
    /// A check that passes when `value <= limit` (an upper bound, e.g. temperature rise, IR drop).
    #[must_use]
    pub fn upper(name: &'static str, value: f64, limit: f64, unit: &'static str) -> Self {
        Check {
            name,
            value,
            limit,
            unit,
            pass: value <= limit,
            margin: limit - value,
        }
    }

    /// A check that passes when `value >= limit` (a lower bound, e.g. clearance, track width).
    #[must_use]
    pub fn lower(name: &'static str, value: f64, limit: f64, unit: &'static str) -> Self {
        Check {
            name,
            value,
            limit,
            unit,
            pass: value >= limit,
            margin: value - limit,
        }
    }
}

/// Whole-design physics report aggregating a list of [`Check`]s.
#[derive(Debug, Clone, PartialEq)]
pub struct PhysicsReport {
    /// Individual checks.
    pub checks: Vec<Check>,
    /// True iff every check passes.
    pub all_pass: bool,
}

impl PhysicsReport {
    /// Build a report from a set of checks.
    #[must_use]
    pub fn new(checks: Vec<Check>) -> Self {
        let all_pass = checks.iter().all(|c| c.pass);
        PhysicsReport { checks, all_pass }
    }
}
