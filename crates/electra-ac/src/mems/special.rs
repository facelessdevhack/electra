//! Pure-Rust Bessel (`J0`, `J1`, exponentially scaled `I0`, `I1`) and Struve (`H1`)
//! special functions used by MEMS plate/membrane resonance and acoustic radiation ports.
use std::f64::consts::{FRAC_2_PI, FRAC_PI_4, PI};

/// Hankel asymptotic `(P_nu(x), Q_nu(x))` for `J_nu(x)` / `Y_nu(x)` (`mu = 4 nu^2`, `x >= 20`).
fn hankel_pq(mu: f64, x: f64) -> (f64, f64) {
    let inv8 = 1.0 / (8.0 * x);
    let mut p = 1.0;
    let mut q = 0.0;
    let mut a = 1.0;
    let mut prev_abs = f64::INFINITY;
    for k in 1..=20 {
        let odd = (2 * k - 1) as f64;
        let next_a = a * (mu - odd * odd) * inv8 / (k as f64);
        if next_a.abs() > prev_abs {
            break;
        }
        prev_abs = next_a.abs();
        a = next_a;
        match k % 4 {
            1 => q += a,
            2 => p -= a,
            3 => q -= a,
            0 => p += a,
            _ => unreachable!(),
        }
        if prev_abs <= 1e-16 {
            break;
        }
    }
    (p, q)
}

/// Bessel function of the first kind `J_0(x)` for real `x >= 0`.
#[must_use]
pub(crate) fn bessel_j0(x: f64) -> f64 {
    let x = x.abs();
    if x < 12.0 {
        let mut term = 1.0;
        let mut sum = 1.0;
        let x2_4 = -0.25 * x * x;
        for k in 1..=100 {
            let kf = k as f64;
            term *= x2_4 / (kf * kf);
            sum += term;
            if term.abs() <= 1e-16 * sum.abs() {
                break;
            }
        }
        sum
    } else {
        let (p0, q0) = hankel_pq(0.0, x);
        let theta = x - FRAC_PI_4;
        (FRAC_2_PI / x).sqrt() * (p0 * theta.cos() - q0 * theta.sin())
    }
}

/// Bessel function of the first kind `J_1(x)` for real `x >= 0`.
#[must_use]
pub(crate) fn bessel_j1(x: f64) -> f64 {
    let sign = if x < 0.0 { -1.0 } else { 1.0 };
    let x = x.abs();
    let val = if x < 12.0 {
        let mut term = 0.5 * x;
        let mut sum = term;
        let x2_4 = -0.25 * x * x;
        for k in 1..=100 {
            let kf = k as f64;
            term *= x2_4 / (kf * (kf + 1.0));
            sum += term;
            if term.abs() <= 1e-16 * sum.abs() {
                break;
            }
        }
        sum
    } else {
        let (p1, q1) = hankel_pq(4.0, x);
        let theta = x - 3.0 * FRAC_PI_4;
        (FRAC_2_PI / x).sqrt() * (p1 * theta.cos() - q1 * theta.sin())
    };
    sign * val
}

/// Exponentially scaled modified Bessel function `e^{-x} I_0(x)` for `x >= 0`.
/// Avoids overflow for arbitrarily large arguments (e.g., high tensile residual stress).
#[must_use]
pub(crate) fn bessel_i0_scaled(x: f64) -> f64 {
    let x = x.abs();
    if x < 18.0 {
        let mut term = 1.0;
        let mut sum = 1.0;
        let x2_4 = 0.25 * x * x;
        for k in 1..=80 {
            let kf = k as f64;
            term *= x2_4 / (kf * kf);
            sum += term;
            if term <= 1e-16 * sum {
                break;
            }
        }
        sum * (-x).exp()
    } else {
        // Asymptotic expansion: e^{-x} I_0(x) ~ (2 pi x)^{-1/2} * sum_k ((2k-1)!!)^2 / (k! (8x)^k)
        let inv8 = 1.0 / (8.0 * x);
        let mut term = 1.0;
        let mut sum = 1.0;
        for k in 1..=12 {
            let num = (2 * k - 1) as f64;
            term *= (num * num) * inv8 / (k as f64);
            sum += term;
            if term.abs() <= 1e-15 * sum.abs() {
                break;
            }
        }
        sum / (2.0 * PI * x).sqrt()
    }
}

/// Exponentially scaled modified Bessel function `e^{-x} I_1(x)` for `x >= 0`.
#[must_use]
pub(crate) fn bessel_i1_scaled(x: f64) -> f64 {
    let x = x.abs();
    if x < 18.0 {
        let mut term = 0.5 * x;
        let mut sum = term;
        let x2_4 = 0.25 * x * x;
        for k in 1..=80 {
            let kf = k as f64;
            term *= x2_4 / (kf * (kf + 1.0));
            sum += term;
            if term <= 1e-16 * sum {
                break;
            }
        }
        sum * (-x).exp()
    } else {
        // Asymptotic expansion: e^{-x} I_1(x) ~ (2 pi x)^{-1/2} * sum_k a_k / (8x)^k
        // with a_0 = 1, a_k = a_{k-1} * (4 - (2k-1)^2) / (-k).
        let inv8 = 1.0 / (8.0 * x);
        let mut term = 1.0;
        let mut sum = 1.0;
        for k in 1..=12 {
            let m = (2 * k - 1) as f64;
            term *= -(4.0 - m * m) * inv8 / (k as f64);
            sum += term;
            if term.abs() <= 1e-15 * sum.abs() {
                break;
            }
        }
        sum / (2.0 * PI * x).sqrt()
    }
}

/// Struve function `H_1(x)` for real `x >= 0`.
///
/// Uses the exact power series for `x < 16` and the Neumann/Hankel asymptotic
/// relation `H_1(x) = Y_1(x) + (2/pi) * (1 + 1/x^2 - 3/x^4 + 45/x^6 - ...)` for large `x`.
#[must_use]
pub(crate) fn struve_h1(x: f64) -> f64 {
    let x = x.abs();
    if x == 0.0 {
        return 0.0;
    }
    if x < 14.0 {
        // H_1(x) = (2/pi) * sum_{k=0}^inf (-1)^k * (x/2)^{2k+2} / (Gamma(k + 3/2) * Gamma(k + 5/2))
        // Term k=0: 2 x^2 / (3 pi).
        let mut term = (2.0 / (3.0 * PI)) * x * x;
        let mut sum = term;
        let x2 = x * x;
        for k in 1..=100 {
            let d1 = (2 * k + 1) as f64;
            let d2 = (2 * k + 3) as f64;
            term *= -x2 / (d1 * d2);
            sum += term;
            if term.abs() <= 1e-16 * sum.abs() {
                break;
            }
        }
        sum
    } else {
        // Y_1(x) asymptotic + Struve asymptotic polynomial.
        let (p1, q1) = hankel_pq(4.0, x);
        let theta = x - 3.0 * FRAC_PI_4;
        let y1 = (FRAC_2_PI / x).sqrt() * (p1 * theta.sin() + q1 * theta.cos());

        let inv_x2 = 1.0 / (x * x);
        // Asymptotic sum: 1 + x^{-2} - 3 x^{-4} + 45 x^{-6} - ...
        // Recurrence: t_1 = x^{-2}, t_k = -t_{k-1} * (2k - 3) * (2k - 1) * x^{-2} (optimal truncation).
        let mut asym = 1.0 + inv_x2;
        let mut t = inv_x2;
        for k in 2..=20 {
            let next = -t * ((2 * k - 3) * (2 * k - 1)) as f64 * inv_x2;
            if next.abs() > t.abs() {
                break;
            }
            asym += next;
            t = next;
            if t.abs() <= 1e-16 {
                break;
            }
        }
        y1 + FRAC_2_PI * asym
    }
}

/// Baffled circular piston radiation resistance factor `R_1(x) = 1 - 2 J_1(x) / x`.
#[must_use]
pub(crate) fn piston_r1(x: f64) -> f64 {
    let x = x.abs();
    if x < 1e-4 {
        let x2 = x * x;
        x2 * (0.125 - x2 / 192.0)
    } else {
        1.0 - 2.0 * bessel_j1(x) / x
    }
}

/// Baffled circular piston radiation reactance factor `X_1(x) = 2 H_1(x) / x`.
#[must_use]
pub(crate) fn piston_x1(x: f64) -> f64 {
    let x = x.abs();
    if x < 1e-4 {
        let x2 = x * x;
        (4.0 / (3.0 * PI)) * x * (1.0 - x2 / 15.0)
    } else {
        2.0 * struve_h1(x) / x
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bessel_and_struve_match_reference_values() {
        // First zero of J_0: 2.4048255576957728
        assert!(bessel_j0(2.404_825_557_695_773).abs() < 1e-14);
        // First zero of J_1: 3.8317059702075123
        assert!(bessel_j1(3.831_705_970_207_512).abs() < 1e-14);
        // Continuity across asymptotic crossover at x = 12 for J0, J1
        assert!((bessel_j0(11.9999) - bessel_j0(12.0001)).abs() < 1e-4);
        assert!((bessel_j1(11.9999) - bessel_j1(12.0001)).abs() < 1e-4);
        // Reference J0(15) = -0.014224472826780774, J1(15) = 0.20510403861352277
        assert!((bessel_j0(15.0) - (-0.014_224_472_826_780_774)).abs() < 1e-11);
        assert!((bessel_j1(15.0) - 0.205_104_038_613_522_77).abs() < 1e-11);
        // Scaled I0, I1 at x = 20: e^{-20} I0(20) = 0.08978031188506024
        assert!((bessel_i0_scaled(20.0) - 0.089_780_311_885_060_24).abs() < 1e-10);
        // Scaled I0, I1 stay finite at x = 5000
        assert!(bessel_i0_scaled(5000.0).is_finite() && bessel_i0_scaled(5000.0) > 0.0);
        assert!(bessel_i1_scaled(5000.0).is_finite() && bessel_i1_scaled(5000.0) > 0.0);
        // Reference Struve H1 values verified via series and DLMF 11.5.1 integral
        assert!((struve_h1(1.0) - 0.198_457_336_201_944_42).abs() < 1e-13);
        assert!((struve_h1(2.0) - 0.646_763_728_283_562_1).abs() < 1e-13);
        assert!((struve_h1(20.0) - 0.472_688_184_339_552_84).abs() < 1e-9);
        assert!((struve_h1(25.0) - 0.538_802_803_203_629_7).abs() < 1e-5);
    }
}
