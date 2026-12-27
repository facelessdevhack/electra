//! Validation primitives: [`Check`] and [`PhysicsReport`].

use aequitas::systems::si::{
    quantities::{Dimensionless, Length, TemperatureDifference},
    units::Millimeter,
};

/// One measurement and a same-quantity limit. The bound determines the
/// direction of comparison. Units are chosen only for presentation.
///
/// ```compile_fail,E0308
/// use aequitas::systems::si::quantities::{Length, TemperatureDifference};
/// use electra_board_field::validate::Bound;
/// let _ = Bound::upper("rise", TemperatureDifference::from_base(10.), Length::from_base(1.));
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bound<Q> {
    name: &'static str,
    value: Q,
    limit: Q,
    upper: bool,
}

impl<Q: Copy + PartialOrd> Bound<Q> {
    /// Inclusive upper limit.
    #[must_use]
    pub fn upper(name: &'static str, value: Q, limit: Q) -> Self {
        Self {
            name,
            value,
            limit,
            upper: true,
        }
    }

    /// Inclusive lower limit.
    #[must_use]
    pub fn lower(name: &'static str, value: Q, limit: Q) -> Self {
        Self {
            name,
            value,
            limit,
            upper: false,
        }
    }

    /// Compare before rounding or display conversion. NaN fails in either direction.
    #[must_use]
    pub fn passes(&self) -> bool {
        if self.upper {
            self.value <= self.limit
        } else {
            self.value >= self.limit
        }
    }
}

impl<D> Bound<aequitas::Quantity<f64, D>>
where
    aequitas::Quantity<f64, D>: std::ops::Sub<Output = aequitas::Quantity<f64, D>>,
{
    /// Signed headroom, positive when the constraint is satisfied strictly.
    #[must_use]
    pub fn margin(&self) -> aequitas::Quantity<f64, D> {
        if self.upper {
            self.limit - self.value
        } else {
            self.value - self.limit
        }
    }

    fn display(
        &self,
        unit: &'static str,
        convert: impl Fn(aequitas::Quantity<f64, D>) -> f64,
    ) -> Readout {
        Readout {
            name: self.name,
            value: convert(self.value),
            limit: convert(self.limit),
            margin: convert(self.margin()),
            unit,
        }
    }
}

impl Bound<usize> {
    /// Signed count headroom without unsigned underflow or f64 rounding.
    #[must_use]
    pub fn margin(&self) -> i128 {
        let delta = self.limit as i128 - self.value as i128;
        if self.upper { delta } else { -delta }
    }
}

/// Board measurements accepted by a heterogeneous report.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Check {
    /// Temperature rise, displayed in K.
    Rise(Bound<TemperatureDifference>),
    /// Distance or signed length margin, displayed in mm.
    Length(Bound<Length>),
    /// Fractional share.
    Fraction(Bound<Dimensionless>),
    /// Dimensionless ratio without a unit-interval constraint.
    Ratio(Bound<Dimensionless>),
    /// Exact counts widened for signed differences.
    Count(Bound<usize>),
}

/// Presentation values only. This type cannot enter a physics report.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Readout {
    /// Name of the measured property.
    pub name: &'static str,
    /// Measured value.
    pub value: f64,
    /// Threshold in the same display unit.
    pub limit: f64,
    /// Signed headroom.
    pub margin: f64,
    /// Display unit shared by all three readings.
    pub unit: &'static str,
}

impl Check {
    /// Compare typed operands in their native representation.
    #[must_use]
    pub fn passes(&self) -> bool {
        match self {
            Self::Rise(b) => b.passes(),
            Self::Length(b) => b.passes(),
            Self::Fraction(b) | Self::Ratio(b) => b.passes(),
            Self::Count(b) => b.passes(),
        }
    }

    /// Convert once at the reporting boundary.
    #[must_use]
    pub fn readout(&self) -> Readout {
        match self {
            Self::Rise(b) => b.display("K", |v| v.into_base()),
            Self::Length(b) => b.display("mm", |v| v.in_unit::<Millimeter>()),
            Self::Fraction(b) => b.display("frac", |v| v.into_base()),
            Self::Ratio(b) => b.display("ratio", |v| v.into_base()),
            Self::Count(b) => Readout {
                name: b.name,
                unit: "count",
                value: b.value as f64,
                limit: b.limit as f64,
                margin: b.margin() as f64,
            },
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
        let all_pass = checks.iter().all(Check::passes);
        PhysicsReport { checks, all_pass }
    }
}
