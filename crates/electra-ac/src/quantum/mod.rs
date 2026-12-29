//! Superconducting quantum microwave resonator and Black-Box Quantization (BBQ) analysis.
//!
//! - [`resonator`]: Hanger/notch resonator `S_21(f)` modeling and Khalil/Probst diameter-corrected
//!   parameter extraction (`f_r, Q_l, Q_i, |Q_c|, phi`).
//! - [`bbq`]: Black-Box Quantization (Nigg et al. 2012) Hamiltonian, Kerr matrix (`chi_mm`,
//!   `chi_mn`), Energy Participation Ratio (`EPR`), and Purcell `T_1` extraction built on
//!   [`crate::vector_fit`].

pub mod bbq;
pub mod resonator;

pub use bbq::{
    BbqError, BbqHamiltonian, BbqMode, extract_bbq_from_admittance, extract_bbq_from_rational,
};
pub use resonator::{
    BackgroundResonatorFit, HangerResonator, ResonatorError, ResonatorFit, fit_hanger_s21,
    fit_hanger_s21_with_background,
};
