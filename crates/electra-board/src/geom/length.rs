//! Board length in integer nanometres.
use aequitas::systems::si::{
    dimensions,
    quantities::Length,
    units::{Meter, Millimeter, Nanometer},
};
use aequitas::unit::{
    LinearUnit,
    prefixes::{Micro, Prefixed},
};
use std::ops::{Add, Mul, Neg, Sub};

/// Micrometre, `10⁻⁶ m`.
type Micrometre = Prefixed<Micro, Meter>;

/// Metres per one of unit `U`.
///
/// Millimetre and nanometre also read a position, so `U::SCALE` needs the
/// length dimension named.
fn metres_per<U: LinearUnit<dimensions::Length>>() -> f64 {
    U::SCALE
}

/// A length in **nanometres**. `#[repr(transparent)]` so it is zero-overhead over
/// `i64` — a 1:1 match for KiCad's internal board-coordinate integer. Re-exported
/// by [`crate::geom`] so all `crate::geom::Nm` references compile unchanged.
#[repr(transparent)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Nm(pub i64);

impl Nm {
    /// Construct from millimetres, rounding to the nearest nanometre.
    ///
    /// The scale is `Millimeter::SCALE / Nanometer::SCALE`, which is the exact
    /// binary64 value `10⁶`. Half-nanometre ties round away from zero, the
    /// same way `f64::round` does.
    #[inline]
    #[must_use]
    pub fn from_mm(mm: f64) -> Self {
        let nanometres_per_millimetre = metres_per::<Millimeter>() / metres_per::<Nanometer>();
        Nm((mm * nanometres_per_millimetre).round() as i64)
    }

    /// Construct from microns, rounding to the nearest nanometre.
    ///
    /// One micrometre is one thousand nanometres. The direct quotient of the
    /// micrometre and nanometre scales is `999.9999999999999` in binary64, so
    /// halfway cases would move. `(nm per mm) × (m per mm)` recovers the exact
    /// integer `1000` because `10⁶ × 10⁻³ = 10³` is exact.
    #[inline]
    #[must_use]
    pub fn from_um(um: f64) -> Self {
        let nanometres_per_micrometre =
            (metres_per::<Millimeter>() / metres_per::<Nanometer>()) * metres_per::<Millimeter>();
        Nm((um * nanometres_per_micrometre).round() as i64)
    }

    /// Value in millimetres (f64). The escape hatch for display / emission /
    /// plotting / division by a non-`Nm` quantity.
    #[inline]
    #[must_use]
    pub fn to_mm(self) -> f64 {
        (self.0 as f64) * (metres_per::<Nanometer>() / metres_per::<Millimeter>())
    }

    /// Value in microns (f64).
    #[inline]
    #[must_use]
    pub fn to_um(self) -> f64 {
        (self.0 as f64) * (metres_per::<Nanometer>() / metres_per::<Micrometre>())
    }

    /// The same length as a physical quantity.
    #[inline]
    #[must_use]
    pub fn length(self) -> Length {
        length_from_nm(self.0 as f64)
    }

    /// Round a physical length to the nearest nanometre. A length that is not finite
    /// or does not fit the coordinate range returns `None`.
    #[inline]
    #[must_use]
    pub fn from_length(length: Length) -> Option<Self> {
        let nm = length.in_unit::<Nanometer>().round();
        // 2^63 is exact in f64. The largest i64 is not.
        (nm >= i64::MIN as f64 && nm < -(i64::MIN as f64)).then_some(Nm(nm as i64))
    }

    /// Absolute value.
    #[inline]
    #[must_use]
    pub fn abs(self) -> Self {
        Nm(self.0.abs())
    }
}

/// Measured distances stay in nanometres until the result, so that comparisons with an
/// integer rule are exact.
#[inline]
pub(crate) fn length_from_nm(nm: f64) -> Length {
    Length::from_unit::<Nanometer>(nm)
}

impl Add for Nm {
    type Output = Nm;
    #[inline]
    fn add(self, rhs: Nm) -> Nm {
        Nm(self.0 + rhs.0)
    }
}
impl Sub for Nm {
    type Output = Nm;
    #[inline]
    fn sub(self, rhs: Nm) -> Nm {
        Nm(self.0 - rhs.0)
    }
}
impl Mul<i64> for Nm {
    type Output = Nm;
    #[inline]
    fn mul(self, rhs: i64) -> Nm {
        Nm(self.0 * rhs)
    }
}
impl Neg for Nm {
    type Output = Nm;
    #[inline]
    fn neg(self) -> Nm {
        Nm(-self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn millimetre_and_micrometre_counts_match_the_previous_rounding() {
        let millimetres: [f64; 9] = [
            -1.5,
            -0.5,
            0.0,
            0.5,
            60.0,
            80.0,
            0.000_000_5,
            1234.567,
            -0.499_999_5,
        ];
        for mm in millimetres {
            let historical = (mm * 1.0e6).round() as i64;
            assert_eq!(Nm::from_mm(mm).0, historical, "mm {mm}");
        }
        let microns: [f64; 7] = [-1999.9995, -0.5, 0.0, 0.5, 35.0, 1_234.5, 1.0e6];
        for um in microns {
            let historical = (um * 1.0e3).round() as i64;
            assert_eq!(Nm::from_um(um).0, historical, "um {um}");
        }
    }

    #[test]
    fn display_units_and_si_length_match_one_scale_multiply() {
        let samples = [0, 1, -1, 3, 500_000, 1_234_567, 60_000_000, 100_000_000];
        for nm in samples {
            let coordinate = Nm(nm);
            let nanometres = nm as f64;
            assert_eq!(coordinate.to_mm(), nanometres * 1.0e-6, "mm {nm}");
            assert_eq!(coordinate.to_um(), nanometres * 1.0e-3, "um {nm}");
            assert_eq!(
                coordinate.length().into_base(),
                nanometres * 1.0e-9,
                "m {nm}"
            );
        }
    }

    #[test]
    fn micrometre_composition_is_exactly_one_thousand_nanometres() {
        let nanometres_per_micrometre =
            (metres_per::<Millimeter>() / metres_per::<Nanometer>()) * metres_per::<Millimeter>();
        assert_eq!(nanometres_per_micrometre, 1_000.0);
        assert_eq!(
            metres_per::<Millimeter>() / metres_per::<Nanometer>(),
            1.0e6
        );
        assert_eq!(
            metres_per::<Nanometer>() / metres_per::<Millimeter>(),
            1.0e-6
        );
        assert_eq!(
            metres_per::<Nanometer>() / metres_per::<Micrometre>(),
            1.0e-3
        );
    }
}
