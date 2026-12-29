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
