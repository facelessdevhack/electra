//! Values that a simulation takes for granted.
//!
//! Two solvers that share an assumed value agree on a wrong result. A list of these values with
//! the range that real parts have shows which of them the result hangs on, before a number is
//! passed on.
use crate::{Basis, Finding, Level, Measure, Report, Verdict};

/// One input of a simulation.
#[derive(Clone, Debug, PartialEq)]
pub struct Input {
    /// What the value is, such as `output capacitance of a transistor`.
    pub what: String,
    /// The value that the simulation uses.
    pub value: Measure,
    /// Where it comes from. Only one with [`Basis::Assumed`] is varied.
    pub basis: Basis,
    /// Least and largest value that a real part can have, if somebody looked.
    pub range: Option<[f64; 2]>,
}

/// Vary each assumed input over its range and state those that move a result by more than `limit`
/// of its nominal value.
///
/// `solve` receives the inputs in SI base units in the given order and returns the results in the
/// order of `results`. An assumed input without a range is an open finding, and so is one whose
/// range leaves out the value itself.
///
/// ```
/// use electra_circuit::transient::Capacitance;
/// use electra_review::{Basis, Input, review_inputs};
/// let farad = Capacitance::from_base;
/// let inputs = [
///     Input {
///         what: "capacitance of the load".into(),
///         value: farad(470e-12).into(),
///         basis: Basis::Conditions,
///         range: None,
///     },
///     Input {
///         what: "output capacitance of the switch".into(),
///         value: farad(30e-12).into(),
///         basis: Basis::Assumed("usual for a small transistor"),
///         range: Some([10e-12, 300e-12]),
///     },
/// ];
/// // Energy that both take from a supply of 24 V.
/// let report = review_inputs(&inputs, &["energy"], 0.1, |x| Some(vec![576. * (x[0] + x[1])]));
/// assert_eq!(report.findings.len(), 1);
/// assert_eq!(report.findings[0].rule, "assumed-value");
/// ```
#[must_use]
pub fn review_inputs(
    inputs: &[Input],
    results: &[&str],
    limit: f64,
    mut solve: impl FnMut(&[f64]) -> Option<Vec<f64>>,
) -> Report {
    let mut report = Report {
        parts: inputs.len(),
        ..Report::default()
    };
    let values: Vec<f64> = inputs.iter().map(|i| i.value.value()).collect();
    let mut solve = |x: &[f64]| solve(x).filter(|y| y.iter().all(|v| !v.is_nan()));
    let nominal = solve(&values).filter(|y| y.iter().all(|v| v.is_finite()));
    for (k, input) in inputs.iter().enumerate() {
        let Basis::Assumed(why) = input.basis else {
            continue;
        };
        let new = |level, verdict, message: String, advice: &str| Finding {
            rule: "assumed-value",
            level,
            verdict,
            parts: Vec::new(),
            nets: Vec::new(),
            message,
            advice: advice.to_owned(),
            evidence: Vec::new(),
            gains: Vec::new(),
        };
        let what = &input.what;
        let within = |r: &[f64; 2]| r[0] <= values[k] && values[k] <= r[1] && r[0] < r[1];
        let Some(range) = input.range.filter(within) else {
            let text = format!("Nobody has stated how far the {what} can be from its value.");
            let advice = "Give the range of real parts, from data sheets that can do the job.";
            let finding = new(Level::Warning, Verdict::Open, text, advice);
            report
                .findings
                .push(finding.because(what, input.value, input.basis.clone()));
            continue;
        };
        // The result that moves most, with the value of the input that moves it.
        let mut most: Option<(f64, usize, f64)> = None;
        let mut fails = nominal.is_none();
        for end in range {
            let mut other = values.clone();
            other[k] = end;
            let moved = solve(&other);
            let (Some(nominal), Some(moved)) = (&nominal, moved) else {
                fails = true;
                continue;
            };
            fails |= nominal.len() != moved.len();
            for (n, (a, b)) in nominal.iter().zip(&moved).enumerate() {
                let change = if a == b { 0. } else { (b - a) / a.abs() };
                if most.is_none_or(|m| change.abs() > m.0.abs()) {
                    most = Some((change, n, end));
                }
            }
        }
        if fails {
            let text = format!("The simulation has no solution over the range of the {what}.");
            let advice = "Find the value at which it ends, and choose a part on the right side.";
            let finding = new(Level::Error, Verdict::Review, text, advice);
            let finding = finding.because(what, input.value, input.basis.clone());
            report.findings.push(finding);
            continue;
        }
        let Some((change, n, end)) = most.filter(|m| m.0.abs() > limit) else {
            continue;
        };
        let name = results.get(n).copied().unwrap_or("result");
        let text = format!("The {name} hangs on the {what}, which is assumed.");
        let advice = "Take the value from the part that will be used, or show the result for both \
                      ends of the range.";
        let finding = new(Level::Warning, Verdict::Review, text, advice)
            .because(what, input.value, Basis::Assumed(why))
            .because(
                "value at the end of its range",
                input.value.of(end),
                Basis::Conditions,
            )
            .because(
                format!("change of the {name}"),
                Measure::share(change),
                Basis::Simulated,
            );
        report.findings.push(finding);
    }
    debug_assert!(report.findings.iter().all(Finding::honest));
    report
}
