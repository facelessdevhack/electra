//! Hanger / notch superconducting microwave resonator scattering model and
//! diameter-corrected parameter extraction (Khalil et al. 2012; Probst et al. 2015).
//!
//! Transmission through a side-coupled (hanger / notch) resonator on a feedline:
//! ```text
//! S_21(f) = a * exp(j (alpha - 2 pi f tau)) * [ 1 - (Q_l / |Q_c|) exp(j phi) / (1 + 2 j Q_l (f/f_r - 1)) ]
//! ```
//! where the loaded quality factor satisfies the diameter-corrected relation
//! `1 / Q_l = 1 / Q_i + Re(exp(j phi) / |Q_c|) = 1 / Q_i + cos(phi) / |Q_c|`.
//!
//! References:
//! - M. S. Khalil et al., *J. Appl. Phys.* 111:054510 (2012).
//! - S. Probst et al., *Rev. Sci. Instrum.* 86:024706 (2015).
use crate::{Capacitance, Complex64, Dimensionless, ElectricalImpedance, Frequency, Time};
use std::error::Error;
use std::f64::consts::{PI, TAU};
use std::fmt;

/// Invalid resonator parameters or failed S21 fit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResonatorError {
    /// Resonant frequency, quality factors, or coupling parameters are invalid.
    InvalidParameter,
    /// Not enough valid frequency samples to extract resonator parameters.
    InsufficientData,
    /// Circle/Lorentzian fit failed to converge to a physical resonance.
    FitFailed,
}

impl fmt::Display for ResonatorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidParameter => "resonator parameters must be finite and physically valid",
            Self::InsufficientData => {
                "at least 5 frequency samples are required for resonator fitting"
            }
            Self::FitFailed => "hanger resonator parameter extraction failed to converge",
        })
    }
}

impl Error for ResonatorError {}

/// Hanger (notch) resonator parameters including feedline impedance-mismatch asymmetry `phi`.
#[derive(Clone, Copy, Debug)]
pub struct HangerResonator {
    /// Resonant frequency `f_r`.
    pub resonant_frequency: Frequency,
    /// Internal (unloaded) quality factor `Q_i > 0`.
    pub internal_q: f64,
    /// Magnitude of complex coupling quality factor `|Q_c| > 0`.
    pub coupling_q_mag: f64,
    /// Impedance-mismatch asymmetry phase `phi` in radians (`|phi| < pi/2`).
    pub mismatch_phase_rad: f64,
    /// Feedline insertion amplitude scale `a > 0` (`1.0` for lossless calibrated line).
    pub feedline_gain: f64,
    /// Feedline constant phase offset `alpha` (rad).
    pub feedline_phase_rad: f64,
    /// Feedline cable electrical delay `tau`.
    pub electrical_delay: Time,
}

impl HangerResonator {
    /// Construct a calibrated lossless-feedline hanger resonator (`gain = 1, alpha = 0, tau = 0`).
    pub fn new(
        resonant_frequency: Frequency,
        internal_q: f64,
        coupling_q_mag: f64,
        mismatch_phase_rad: f64,
    ) -> Result<Self, ResonatorError> {
        let res = Self {
            resonant_frequency,
            internal_q,
            coupling_q_mag,
            mismatch_phase_rad,
            feedline_gain: 1.0,
            feedline_phase_rad: 0.0,
            electrical_delay: Time::from_base(0.0),
        };
        res.validate()?;
        Ok(res)
    }

    /// Construct a capacitively coupled quarter-wave (`lambda / 4`) hanger resonator from
    /// resonator characteristic impedance `z_res`, feedline impedance `z_feed`, coupling
    /// capacitance `c_c`, and internal quality factor `q_i`.
    ///
    /// Coupling quality factor: `Q_c = pi / (2 omega_r^2 C_c^2 Z_res Z_feed)` (for a two-sided
    /// feedline seeing `Z_feed / 2` in parallel, `Q_c = pi / (omega_r^2 C_c^2 Z_res Z_feed)` —
    /// specifically `kappa_ext = omega_r^2 C_c^2 (Z_feed / 2) / (pi / (4 omega_r Z_res))`
    /// `= (2 / pi) omega_r^3 C_c^2 Z_res Z_feed => Q_c = pi / (2 omega_r^2 C_c^2 Z_res Z_feed)`).
    pub fn quarter_wave_coupled(
        resonant_frequency: Frequency,
        internal_q: f64,
        coupling_capacitance: Capacitance,
        resonator_impedance: ElectricalImpedance,
        feedline_impedance: ElectricalImpedance,
    ) -> Result<Self, ResonatorError> {
        let fr = resonant_frequency.into_base();
        let cc = coupling_capacitance.into_base();
        let zr = resonator_impedance.into_base();
        let zf = feedline_impedance.into_base();
        if !(fr.is_finite()
            && fr > 0.0
            && cc.is_finite()
            && cc > 0.0
            && zr.is_finite()
            && zr > 0.0
            && zf.is_finite()
            && zf > 0.0)
        {
            return Err(ResonatorError::InvalidParameter);
        }
        let omega = TAU * fr;
        let qc = PI / (2.0 * omega * omega * cc * cc * zr * zf);
        Self::new(resonant_frequency, internal_q, qc, 0.0)
    }

    /// Construct a capacitively coupled half-wave (`lambda / 2`) hanger resonator.
    ///
    /// Coupling quality factor is twice that of a `lambda/4` resonator with the same `C_c`
    /// (`Q_c = pi / (omega_r^2 C_c^2 Z_res Z_feed)`).
    pub fn half_wave_coupled(
        resonant_frequency: Frequency,
        internal_q: f64,
        coupling_capacitance: Capacitance,
        resonator_impedance: ElectricalImpedance,
        feedline_impedance: ElectricalImpedance,
    ) -> Result<Self, ResonatorError> {
        let mut r = Self::quarter_wave_coupled(
            resonant_frequency,
            internal_q,
            coupling_capacitance,
            resonator_impedance,
            feedline_impedance,
        )?;
        r.coupling_q_mag *= 2.0;
        Ok(r)
    }

    /// Validate all fields.
    pub fn validate(&self) -> Result<(), ResonatorError> {
        let fr = self.resonant_frequency.into_base();
        let tau = self.electrical_delay.into_base();
        if !(fr.is_finite()
            && fr > 0.0
            && self.internal_q.is_finite()
            && self.internal_q > 0.0
            && self.coupling_q_mag.is_finite()
            && self.coupling_q_mag > 0.0
            && self.mismatch_phase_rad.is_finite()
            && self.mismatch_phase_rad.abs() < 0.5 * PI
            && self.feedline_gain.is_finite()
            && self.feedline_gain > 0.0
            && self.feedline_phase_rad.is_finite()
            && tau.is_finite())
        {
            return Err(ResonatorError::InvalidParameter);
        }
        Ok(())
    }

    /// Real part of inverse coupling quality factor `Re(1 / Q_c) = cos(phi) / |Q_c|`.
    #[must_use]
    pub fn coupling_q_real_inv(&self) -> f64 {
        self.mismatch_phase_rad.cos() / self.coupling_q_mag
    }

    /// Loaded quality factor `Q_l = (1 / Q_i + cos(phi) / |Q_c|)^{-1}`.
    #[must_use]
    pub fn loaded_q(&self) -> f64 {
        (self.internal_q.recip() + self.coupling_q_real_inv()).recip()
    }

    /// Full-width at half-maximum linewidth `kappa / (2 pi) = f_r / Q_l`.
    #[must_use]
    pub fn linewidth(&self) -> Frequency {
        Frequency::from_base(self.resonant_frequency.into_base() / self.loaded_q())
    }

    /// Photon ring-down time `tau_p = Q_l / (2 pi f_r)`.
    #[must_use]
    pub fn ringdown_time(&self) -> Time {
        Time::from_base(self.loaded_q() / (TAU * self.resonant_frequency.into_base()))
    }

    /// Evaluate complex forward transmission `S_21(f)`.
    #[must_use]
    pub fn s21(&self, frequency: Frequency) -> Complex64 {
        let f = frequency.into_base();
        let fr = self.resonant_frequency.into_base();
        let ql = self.loaded_q();
        let phase_bg = self.feedline_phase_rad - TAU * f * self.electrical_delay.into_base();
        let bg = Complex64::new(phase_bg.cos(), phase_bg.sin()) * self.feedline_gain;
        let num = Complex64::new(self.mismatch_phase_rad.cos(), self.mismatch_phase_rad.sin())
            * (ql / self.coupling_q_mag);
        let den = Complex64::new(1.0, 2.0 * ql * (f / fr - 1.0));
        bg * (Complex64::new(1.0, 0.0) - num / den)
    }

    /// Dimensionless notch depth ratio `|S_21(f_r)| / a` on resonance (for `phi = 0`, equals `Q_l / Q_i`).
    #[must_use]
    pub fn resonance_transmission_ratio(&self) -> Dimensionless {
        let s = self.s21(self.resonant_frequency);
        Dimensionless::from_base(s.norm() / self.feedline_gain)
    }
}

/// Fitted hanger-resonator parameters returned by [`fit_hanger_s21`].
#[derive(Clone, Copy, Debug)]
pub struct ResonatorFit {
    /// Extracted resonant frequency `f_r`.
    pub resonant_frequency: Frequency,
    /// Extracted loaded quality factor `Q_l`.
    pub loaded_q: f64,
    /// Extracted diameter-corrected internal quality factor `Q_i`.
    pub internal_q: f64,
    /// Extracted complex coupling quality factor magnitude `|Q_c|`.
    pub coupling_q_mag: f64,
    /// Extracted impedance-mismatch asymmetry phase `phi` (rad).
    pub mismatch_phase_rad: f64,
    /// RMS complex residual over the input samples.
    pub rms_residual: f64,
}

/// Extract `(f_r, Q_l, Q_i, |Q_c|, phi)` from calibrated complex hanger `S_21(f)` samples
/// (after removing cable delay, so off-resonant `S_21 -> 1`) via the exact Khalil/Probst
/// diameter-correction algebraic circle & Lorentzian fit.
///
/// Rewrites `1 - S_21(f) = (Q_l / |Q_c|) e^{j phi} / (1 + 2 j Q_l (f/f_r - 1))`, so
/// `w(f) = 1 / (1 - S_21(f)) = (|Q_c| / Q_l) e^{-j phi} * (1 + 2 j Q_l (f/f_r - 1))`
/// is an **exact complex affine function** of frequency `f`: `w(f) = c_0 + c_1 * f`!
/// Complex linear least squares on `w(f)` weighted by `|1 - S_21|^2` recovers all five
/// parameters in closed form to near machine precision!
pub fn fit_hanger_s21(samples: &[(Frequency, Complex64)]) -> Result<ResonatorFit, ResonatorError> {
    if samples.len() < 5 {
        return Err(ResonatorError::InsufficientData);
    }
    // Verify finite data and center frequency for numerical conditioning.
    let mut f_mean = 0.0;
    for &(f, s) in samples {
        let hz = f.into_base();
        if !(hz.is_finite() && hz > 0.0 && s.re.is_finite() && s.im.is_finite()) {
            return Err(ResonatorError::InvalidParameter);
        }
        f_mean += hz;
    }
    f_mean /= samples.len() as f64;

    // Weighted linear least squares on w(df) = 1 / (1 - S_21) = a + b * df, where df = (f - f_mean) / f_mean,
    // weighted by W_i = |1 - S_21|^4 (so the residual in w is equivalent to unweighted residual in S_21!).
    let mut s_w = 0.0;
    let mut s_wx = 0.0;
    let mut s_wxx = 0.0;
    let mut s_wy = Complex64::new(0.0, 0.0);
    let mut s_wxy = Complex64::new(0.0, 0.0);

    for &(f, s) in samples {
        let d = Complex64::new(1.0, 0.0) - s;
        let d2 = d.norm_sqr();
        if d2 < 1e-24 {
            continue;
        }
        let x = (f.into_base() - f_mean) / f_mean;
        let y = Complex64::new(1.0, 0.0) / d;
        let w = d2 * d2;
        s_w += w;
        s_wx += w * x;
        s_wxx += w * x * x;
        s_wy += y * w;
        s_wxy += y * (w * x);
    }

    let det = s_w * s_wxx - s_wx * s_wx;
    if !(det.is_finite() && det > 1e-30) {
        return Err(ResonatorError::FitFailed);
    }
    // Normal equations: [s_w, s_wx; s_wx, s_wxx] [a; b] = [s_wy; s_wxy].
    let a = (s_wy * s_wxx - s_wxy * s_wx) / det;
    let b = (s_wxy * s_w - s_wy * s_wx) / det;

    // Recall w(f) = z0 * (1 + 2 j Q_l (f - f_r) / f_r)
    //            = z0 * [1 + 2 j Q_l (f_mean - f_r) / f_r] + z0 * (2 j Q_l f_mean / f_r) * x
    // So:
    //   b = j * z0 * (2 Q_l f_mean / f_r)  =>  z0 = -j * b / (2 Q_l f_mean / f_r)
    //   a / b = [1 / (2 j Q_l) + (f_mean - f_r) / f_r] * (f_r / f_mean)
    //         = (f_mean - f_r) / f_mean - j * f_r / (2 Q_l f_mean).
    if b.norm_sqr() < 1e-30 {
        return Err(ResonatorError::FitFailed);
    }
    let ratio = a / b;
    // Re(a / b) = 1 - f_r / f_mean => f_r = f_mean * (1 - Re(a / b)).
    // Im(a / b) = -f_r / (2 Q_l f_mean) => Q_l = -f_r / (2 f_mean * Im(a / b)).
    let fr = f_mean * (1.0 - ratio.re);
    let ql = -fr / (2.0 * f_mean * ratio.im);
    if !(fr.is_finite() && fr > 0.0 && ql.is_finite() && ql > 0.0) {
        return Err(ResonatorError::FitFailed);
    }
    // z0 = (|Q_c| / Q_l) e^{-j phi} = -j * b * f_r / (2 Q_l f_mean).
    let scale = fr / (2.0 * ql * f_mean);
    let z0 = Complex64::new(b.im * scale, -b.re * scale);
    let qc_mag = z0.norm() * ql;
    let phi = (-z0.im).atan2(z0.re);
    let inv_qi = ql.recip() - phi.cos() / qc_mag;
    if !(qc_mag.is_finite() && qc_mag > 0.0 && inv_qi.is_finite() && inv_qi > 0.0) {
        return Err(ResonatorError::FitFailed);
    }
    let qi = inv_qi.recip();

    // Compute RMS complex S_21 residual.
    let model = HangerResonator::new(Frequency::from_base(fr), qi, qc_mag, phi)?;
    let mut err2 = 0.0;
    for &(f, s) in samples {
        err2 += (model.s21(f) - s).norm_sqr();
    }
    let rms_residual = (err2 / samples.len() as f64).sqrt();

    Ok(ResonatorFit {
        resonant_frequency: Frequency::from_base(fr),
        loaded_q: ql,
        internal_q: qi,
        coupling_q_mag: qc_mag,
        mismatch_phase_rad: phi,
        rms_residual,
    })
}

/// Fitted hanger-resonator and uncalibrated feedline background parameters returned by
/// [`fit_hanger_s21_with_background`].
#[derive(Clone, Copy, Debug)]
pub struct BackgroundResonatorFit {
    /// Extracted resonant frequency `f_r`.
    pub resonant_frequency: Frequency,
    /// Extracted loaded quality factor `Q_l`.
    pub loaded_q: f64,
    /// Extracted diameter-corrected internal quality factor `Q_i`.
    pub internal_q: f64,
    /// Extracted complex coupling quality factor magnitude `|Q_c|`.
    pub coupling_q_mag: f64,
    /// Extracted impedance-mismatch asymmetry phase `phi` (rad).
    pub mismatch_phase_rad: f64,
    /// Extracted feedline insertion amplitude scale `a > 0`.
    pub feedline_gain: f64,
    /// Extracted feedline constant phase offset `alpha` wrapped to `(-pi, pi]` (rad).
    pub feedline_phase_rad: f64,
    /// Extracted feedline cable electrical delay `tau`.
    pub electrical_delay: Time,
    /// RMS complex `S_21` residual over the input samples.
    pub rms_residual: f64,
}

impl BackgroundResonatorFit {
    /// Construct a [`HangerResonator`] from the fitted parameters.
    #[must_use]
    pub fn to_resonator(&self) -> HangerResonator {
        HangerResonator {
            resonant_frequency: self.resonant_frequency,
            internal_q: self.internal_q,
            coupling_q_mag: self.coupling_q_mag,
            mismatch_phase_rad: self.mismatch_phase_rad,
            feedline_gain: self.feedline_gain,
            feedline_phase_rad: self.feedline_phase_rad,
            electrical_delay: self.electrical_delay,
        }
    }
}

/// Extract cable delay `tau`, insertion amplitude `a`, background phase `alpha`, and
/// diameter-corrected `(f_r, Q_l, Q_i, |Q_c|, phi)` directly from an uncalibrated VNA
/// `S_21(f)` sweep:
/// ```text
/// S_21(f) = a * exp(j (alpha - 2 pi f tau)) * [ 1 - (Q_l / |Q_c|) e^{j phi} / (1 + 2 j Q_l (f/f_r - 1)) ]
/// ```
///
/// Uses wing-slope unwrapped phase estimation (immune to `2 pi` overcoupled resonance wraps)
/// followed by variable-projection complex rational least squares and 1D Gauss–Newton
/// refinement over `tau`.
pub fn fit_hanger_s21_with_background(
    samples: &[(Frequency, Complex64)],
) -> Result<BackgroundResonatorFit, ResonatorError> {
    if samples.len() < 7 {
        return Err(ResonatorError::InsufficientData);
    }
    let mut sorted: Vec<(f64, Complex64)> = Vec::with_capacity(samples.len());
    for &(f, s) in samples {
        let hz = f.into_base();
        if !(hz.is_finite() && hz > 0.0 && s.re.is_finite() && s.im.is_finite()) {
            return Err(ResonatorError::InvalidParameter);
        }
        sorted.push((hz, s));
    }
    sorted.sort_by(|a, b| a.0.total_cmp(&b.0));

    let n = sorted.len();
    let f_min = sorted[0].0;
    let f_max = sorted[n - 1].0;
    let span = f_max - f_min;
    if !(span > 0.0 && span.is_finite()) {
        return Err(ResonatorError::InvalidParameter);
    }
    let f_mean = sorted.iter().map(|&(f, _)| f).sum::<f64>() / n as f64;

    // 1. Estimate initial cable delay tau_0 from linear phase slopes on the outer frequency wings
    //    separately (immune to 2*pi phase wraps across an overcoupled resonance!).
    let wing = (n / 5).clamp(2, n / 2);
    let slope_of = |slice: &[(f64, Complex64)]| -> Option<f64> {
        if slice.len() < 2 {
            return None;
        }
        let mut phases = Vec::with_capacity(slice.len());
        let mut prev = slice[0].1.im.atan2(slice[0].1.re);
        phases.push(prev);
        for &(_, s) in &slice[1..] {
            let raw = s.im.atan2(s.re);
            let mut delta = raw - prev;
            while delta > PI {
                delta -= TAU;
            }
            while delta < -PI {
                delta += TAU;
            }
            prev += delta;
            phases.push(prev);
        }
        let m = slice.len() as f64;
        let fm = slice.iter().map(|&(f, _)| f).sum::<f64>() / m;
        let pm = phases.iter().sum::<f64>() / m;
        let mut num = 0.0;
        let mut den = 0.0;
        for (&(f, _), &p) in slice.iter().zip(&phases) {
            let df = f - fm;
            num += df * (p - pm);
            den += df * df;
        }
        (den > 0.0).then_some(num / den)
    };
    let s_left = slope_of(&sorted[..wing]);
    let s_right = slope_of(&sorted[n - wing..]);
    let tau_init = match (s_left, s_right) {
        (Some(a), Some(b)) => -0.5 * (a + b) / TAU,
        (Some(a), None) | (None, Some(a)) => -a / TAU,
        (None, None) => 0.0,
    };

    // Inner variable-projection solver: for a fixed cable delay `tau`, solve the exact 3x3
    // complex linear system for Z(x) = C_bg + R / (x - p) with 2 Sanathanan-Koerner IRLS passes.
    let eval_tau = |tau: f64| -> Option<(BackgroundResonatorFit, Vec<Complex64>)> {
        let mut z_rot = Vec::with_capacity(n);
        let mut xs = Vec::with_capacity(n);
        for &(f, s) in &sorted {
            let df = f - f_mean;
            let ang = TAU * df * tau;
            let rot = Complex64::new(ang.cos(), ang.sin());
            z_rot.push(s * rot);
            xs.push(df / f_mean);
        }

        let mut weights = vec![1.0_f64; n];
        let mut u = [Complex64::new(0.0, 0.0); 3];
        for pass in 0..3 {
            // Normal equations A^H W A u = A^H W b where row_i = [x_i, 1, Z_i], b_i = x_i * Z_i.
            let mut ata = [[Complex64::new(0.0, 0.0); 3]; 3];
            let mut atb = [Complex64::new(0.0, 0.0); 3];
            for i in 0..n {
                let row = [
                    Complex64::new(xs[i], 0.0),
                    Complex64::new(1.0, 0.0),
                    z_rot[i],
                ];
                let rhs = z_rot[i] * xs[i];
                let w = weights[i];
                for r in 0..3 {
                    let rc = row[r].conj() * w;
                    atb[r] += rc * rhs;
                    for c in 0..3 {
                        ata[r][c] += rc * row[c];
                    }
                }
            }
            u = solve_complex_3x3(ata, atb)?;
            if pass < 2 {
                let pole = u[2];
                for i in 0..n {
                    let d2 = (Complex64::new(xs[i], 0.0) - pole).norm_sqr().max(1e-24);
                    weights[i] = 1.0 / d2;
                }
            }
        }

        let c_bg_centered = u[0];
        let pole = u[2];
        let r_res = u[1] + pole * c_bg_centered;
        let a_gain = c_bg_centered.norm();
        if !(a_gain.is_finite() && a_gain > 0.0) {
            return None;
        }
        let fr = f_mean * (1.0 + pole.re);
        let ql = fr / (2.0 * f_mean * pole.im);
        if !(fr.is_finite() && fr > 0.0 && ql.is_finite() && ql > 0.0) {
            return None;
        }
        // d_0 = (Q_l / |Q_c|) e^{j phi} = -j * (R / C_bg) * (2 Q_l f_mean / f_r).
        let rc = r_res / c_bg_centered;
        let fac = (2.0 * ql * f_mean) / fr;
        let d0 = Complex64::new(rc.im * fac, -rc.re * fac);
        let d0_mag = d0.norm();
        if !(d0_mag.is_finite() && d0_mag > 1e-15) {
            return None;
        }
        let qc_mag = ql / d0_mag;
        let phi = d0.im.atan2(d0.re);
        if !(phi.is_finite() && phi.abs() < 0.5 * PI) {
            return None;
        }
        let inv_qi = ql.recip() - phi.cos() / qc_mag;
        if !(inv_qi.is_finite() && inv_qi > 0.0) {
            return None;
        }
        let qi = inv_qi.recip();

        // Recover absolute feedline phase alpha = arg(C_bg_centered) + 2 pi f_mean tau (mod 2 pi).
        let alpha_centered = c_bg_centered.im.atan2(c_bg_centered.re);
        let cycles = f_mean * tau;
        let frac_cycles = cycles - cycles.floor();
        let alpha = wrap_angle_pi(alpha_centered + TAU * frac_cycles);

        // Compute residuals against the exact centered S_21 model (avoiding large-phase cancellation).
        let mut residuals = Vec::with_capacity(n);
        let mut err2 = 0.0;
        for &(f, s) in &sorted {
            let df = f - f_mean;
            let phase_bg = alpha_centered - TAU * df * tau;
            let bg = Complex64::new(phase_bg.cos(), phase_bg.sin()) * a_gain;
            let den = Complex64::new(1.0, 2.0 * ql * (f / fr - 1.0));
            let s_hat = bg * (Complex64::new(1.0, 0.0) - d0 / den);
            let r = s_hat - s;
            err2 += r.norm_sqr();
            residuals.push(r);
        }
        let rms_residual = (err2 / n as f64).sqrt();

        Some((
            BackgroundResonatorFit {
                resonant_frequency: Frequency::from_base(fr),
                loaded_q: ql,
                internal_q: qi,
                coupling_q_mag: qc_mag,
                mismatch_phase_rad: phi,
                feedline_gain: a_gain,
                feedline_phase_rad: alpha,
                electrical_delay: Time::from_base(tau),
                rms_residual,
            },
            residuals,
        ))
    };

    // 2. Coarse bracket + golden-section search around `tau_init` (and `0.0` fallback) to land
    //    inside the quadratic basin of the global minimum.
    let tau_scale = 0.25 / span;
    let mut best_tau = tau_init;
    let mut best_rms = eval_tau(tau_init)
        .map(|(f, _)| f.rms_residual)
        .unwrap_or(f64::INFINITY);

    for candidate in [
        0.0,
        tau_init - tau_scale,
        tau_init - 0.25 * tau_scale,
        tau_init + 0.25 * tau_scale,
        tau_init + tau_scale,
    ] {
        if let Some((f, _)) = eval_tau(candidate)
            && f.rms_residual < best_rms
        {
            best_rms = f.rms_residual;
            best_tau = candidate;
        }
    }

    // Golden-section narrowing on [best_tau - half_w, best_tau + half_w].
    let mut lo = best_tau - tau_scale;
    let mut hi = best_tau + tau_scale;
    let phi_g = 0.5 * (5.0_f64.sqrt() - 1.0);
    let mut x1 = hi - phi_g * (hi - lo);
    let mut x2 = lo + phi_g * (hi - lo);
    let mut f1 = eval_tau(x1)
        .map(|(f, _)| f.rms_residual)
        .unwrap_or(f64::INFINITY);
    let mut f2 = eval_tau(x2)
        .map(|(f, _)| f.rms_residual)
        .unwrap_or(f64::INFINITY);
    for _ in 0..35 {
        if f1 < f2 {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - phi_g * (hi - lo);
            f1 = eval_tau(x1)
                .map(|(f, _)| f.rms_residual)
                .unwrap_or(f64::INFINITY);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + phi_g * (hi - lo);
            f2 = eval_tau(x2)
                .map(|(f, _)| f.rms_residual)
                .unwrap_or(f64::INFINITY);
        }
    }
    let tau_gs = 0.5 * (lo + hi);
    if let Some((f, _)) = eval_tau(tau_gs)
        && f.rms_residual < best_rms
    {
        best_tau = tau_gs;
        best_rms = f.rms_residual;
    }

    // 3. Variable-projection 1D Gauss-Newton polish on the complex residual vector r(tau)
    //    for machine-precision delay and phase recovery!
    let mut tau = best_tau;
    let (mut cur_fit, mut cur_res) = eval_tau(tau).ok_or(ResonatorError::FitFailed)?;
    let _ = best_rms;
    for _ in 0..15 {
        if cur_fit.rms_residual < 1e-14 {
            break;
        }
        let h = (1e-8 / (TAU * span)).max(1e-18 * tau.abs().max(1e-12));
        let (Some((_, rp)), Some((_, rm))) = (eval_tau(tau + h), eval_tau(tau - h)) else {
            break;
        };
        let mut jt_r = 0.0;
        let mut jt_j = 0.0;
        for i in 0..n {
            let dr = (rp[i] - rm[i]) / (2.0 * h);
            let r = cur_res[i];
            jt_r += dr.re * r.re + dr.im * r.im;
            jt_j += dr.norm_sqr();
        }
        if !(jt_j > 0.0 && jt_j.is_finite()) {
            break;
        }
        let step = -jt_r / jt_j;
        if !step.is_finite() || step.abs() <= 1e-22 {
            break;
        }
        let mut alpha_ls = 1.0;
        let mut improved = false;
        for _ in 0..12 {
            let cand_tau = tau + alpha_ls * step;
            if let Some((cand_fit, cand_res)) = eval_tau(cand_tau)
                && cand_fit.rms_residual < cur_fit.rms_residual
            {
                tau = cand_tau;
                cur_fit = cand_fit;
                cur_res = cand_res;
                improved = true;
                break;
            }
            alpha_ls *= 0.5;
        }
        if !improved {
            break;
        }
    }

    // Recompute exact RMS residual directly through `HangerResonator::s21` for consistency.
    let model = cur_fit.to_resonator();
    model.validate()?;
    let mut err2 = 0.0;
    for &(f, s) in samples {
        err2 += (model.s21(f) - s).norm_sqr();
    }
    cur_fit.rms_residual = (err2 / samples.len() as f64).sqrt();
    Ok(cur_fit)
}

fn wrap_angle_pi(angle: f64) -> f64 {
    let mut a = (angle + PI).rem_euclid(TAU) - PI;
    if a <= -PI {
        a += TAU;
    }
    a
}

#[allow(clippy::needless_range_loop)]
fn solve_complex_3x3(mut a: [[Complex64; 3]; 3], mut b: [Complex64; 3]) -> Option<[Complex64; 3]> {
    for col in 0..3 {
        let mut piv = col;
        let mut piv_norm = a[col][col].norm_sqr();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            let n2 = row[col].norm_sqr();
            if n2 > piv_norm {
                piv_norm = n2;
                piv = r;
            }
        }
        if !(piv_norm > 1e-36 && piv_norm.is_finite()) {
            return None;
        }
        if piv != col {
            a.swap(col, piv);
            b.swap(col, piv);
        }
        let diag = a[col][col];
        for r in (col + 1)..3 {
            let factor = a[r][col] / diag;
            a[r][col] = Complex64::new(0.0, 0.0);
            for c in (col + 1)..3 {
                a[r][c] -= factor * a[col][c];
            }
            b[r] -= factor * b[col];
        }
    }
    let mut x = [Complex64::new(0.0, 0.0); 3];
    for r in (0..3).rev() {
        let mut sum = b[r];
        for c in (r + 1)..3 {
            sum -= a[r][c] * x[c];
        }
        x[r] = sum / a[r][r];
        if !(x[r].re.is_finite() && x[r].im.is_finite()) {
            return None;
        }
    }
    Some(x)
}
