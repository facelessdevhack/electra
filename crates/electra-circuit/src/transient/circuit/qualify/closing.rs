//! Voltage against which each switch closes, and how much it moves around that instant.
use super::{
    super::{CircuitError, Conduction, Node, Run, Switch, SwitchedCircuit, phase::Row},
    Timeline,
    stress::follow,
};
use crate::{
    ElectricPotential,
    transient::{ModeError, Time},
};
use std::collections::VecDeque;

/// Parts of the span in which the voltage is followed.
const PARTS: f64 = 16.;

/// Magnitude of the voltage across a switch at the instant at which it turns on.
///
/// The charge of the node behind an open switch often rings. The switch then closes against
/// little or much of this voltage, depending on the phase, and each closing turns the
/// energy of the difference into heat. A nominal run shows one phase only. The tolerance of an
/// inductor, of a capacitance or of a driver gives another one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Closing {
    /// The switch.
    pub switch: Switch,
    /// Instant of the pattern. Of a periodic pattern it lies within the first period.
    pub at: Time,
    /// Voltage just before.
    pub voltage: ElectricPotential,
    /// Least and largest voltage that the switch would meet if it closed up to the span
    /// earlier or later. The largest is infinite if a coil would be left without a path.
    pub range: [ElectricPotential; 2],
}
impl Closing {
    /// Largest difference between the voltage and one within the span.
    #[must_use]
    pub fn change(&self) -> ElectricPotential {
        let [low, high] = self.range;
        (self.voltage - low).max(high - self.voltage)
    }
}

/// Least and largest magnitude of a voltage in a piece of its curve.
fn magnitudes([low, high]: [f64; 2]) -> [f64; 2] {
    let least = if low <= 0. && high >= 0. {
        0.
    } else {
        low.abs().min(high.abs())
    };
    [least, low.abs().max(high.abs())]
}

/// Voltage of one open switch over the last span.
#[derive(Clone, Default)]
struct Past {
    /// End of each piece with its least and largest magnitude.
    pieces: VecDeque<(f64, [f64; 2])>,
    /// Magnitude at the end of the last one.
    last: f64,
}

/// Advance a run and hand every piece of the voltage across the given switches to `each`,
/// with the place of the switch, the end of the piece since the start, its magnitudes and the
/// magnitude at its end.
fn watch<'a, const STATES: usize>(
    run: &mut Run<'a, STATES>,
    gates: &Conduction,
    duration: Time,
    ends: &[[Node; 2]],
    step: Time,
    mut each: impl FnMut(usize, f64, [f64; 2], f64),
) -> Result<(), CircuitError> {
    let mut result = Ok(());
    let mut from = 0.;
    let mut passed = vec![0.; ends.len()];
    let ended = run.advance(gates, duration, |interval| {
        if result.is_err() {
            return;
        }
        let rows = ends.iter().map(|&[a, b]| {
            let output = interval.phase.voltage(a, b)?;
            Ok((*output.weight(), output.offset()))
        });
        passed.fill(from);
        result = rows
            .collect::<Result<Vec<Row<STATES>>, CircuitError>>()
            .and_then(|rows| {
                follow(&interval, &rows, step, |n, piece| {
                    passed[n] += piece.length;
                    let magnitudes = magnitudes(piece.extremes());
                    each(n, passed[n], magnitudes, piece.ends[1].abs());
                })
            });
        from += interval.duration.into_base();
    });
    result.and(ended)
}

impl<const STATES: usize> SwitchedCircuit<STATES> {
    /// Voltage against which each switch closes in a gate pattern, and its range within
    /// `span` before and after. Set the span to the time by which the tolerances of the parts
    /// and of the driver can move the edge against the voltage: a ring of five periods of
    /// 25 ns moves by 6 ns if its inductor is off by a tenth.
    ///
    /// `start` is the state at time zero. For a periodic pattern it has to be the steady one,
    /// for example of [`Self::periodic`]. What comes after an edge is a run in which only this
    /// switch stays open.
    ///
    /// ```
    /// # use electra_circuit::{ElectricPotential, ElectricalImpedance};
    /// # use electra_circuit::transient::{Capacitance, Inductance, Time};
    /// use electra_circuit::transient::circuit::{GROUND, SwitchedNetlist};
    /// use electra_circuit::transient::circuit::qualify::{Timeline, Window};
    /// // 10 V on 100 pF ring in 1 uH: a period of 62.8 ns. The switch closes at the first zero.
    /// let ns = |t: f64| Time::from_base(t * 1e-9);
    /// let mut net = SwitchedNetlist::new();
    /// let node = net.node();
    /// net.inductor(node, GROUND, Inductance::from_base(1e-6))?;
    /// let charge = net.capacitor(node, GROUND, Capacitance::from_base(100e-12))?;
    /// let switch = net.switch(node, GROUND, ElectricalImpedance::from_base(1.))?;
    /// let gates = Timeline::new(&[Window { switch, on: ns(15.708), off: ns(30.) }])?;
    /// let circuit = net.prepare::<2>()?;
    /// let mut start = circuit.rest();
    /// circuit.set_voltage(&mut start, charge, ElectricPotential::from_base(10.))?;
    ///
    /// let closing = circuit.closings(&gates, start, ns(5.236))?[0];
    /// assert!(closing.voltage.into_base() < 1e-3);
    /// // A twelfth of a period earlier or later it is half of the peak.
    /// assert!((closing.change().into_base() - 5.).abs() < 1e-2);
    /// # Ok::<(), electra_circuit::transient::circuit::CircuitError>(())
    /// ```
    pub fn closings(
        &self,
        gates: &Timeline,
        start: [f64; STATES],
        span: Time,
    ) -> Result<Vec<Closing>, CircuitError> {
        let width = span.into_base();
        if !(width > 0. && width.is_finite()) {
            return Err(ModeError::Interval.into());
        }
        let step = Time::from_base(width / PARTS);
        let steps = gates.steps();
        let patterns: Vec<Conduction> = steps.iter().map(|s| self.gates(&s.0)).collect();
        let count = self.parts.switches.len();
        let ends: Vec<[Node; 2]> = (0..count)
            .filter_map(|k| self.parts.nodes_of(Switch(k)))
            .collect();
        // The first period of a periodic pattern only fills the past of its first edges.
        let turns = if gates.is_periodic() { 2 } else { 1 };
        let walk = || (0..turns).flat_map(|turn| (0..steps.len()).map(move |n| (turn, n)));
        // Switches that turn on at the start of a step. A one-shot pattern has no edge at zero.
        let new = |turn: usize, n: usize| -> Vec<Switch> {
            let before = match n {
                0 if turn == 0 => return Vec::new(),
                0 => &steps[steps.len() - 1].0,
                _ => &steps[n - 1].0,
            };
            let closed = steps[n].0.iter().copied();
            closed.filter(|s| !before.contains(s)).collect()
        };
        // A piece of the curve begins where the span of each edge begins.
        let mut starts = Vec::new();
        let mut now = 0.;
        for (turn, n) in walk() {
            if turn + 1 == turns && !new(turn, n).is_empty() {
                starts.push(now - width);
            }
            now += steps[n].1.into_base();
        }
        let same = 1e-6 * step.into_base();
        let mut past = vec![Past::default(); count];
        let mut closings = Vec::new();
        let mut run = self.run(start)?;
        now = 0.;
        let mut at = Time::default();
        for (turn, n) in walk() {
            let (closed, duration) = &steps[n];
            if n == 0 {
                at = Time::default();
            }
            for switch in new(turn, n).into_iter().filter(|_| turn + 1 == turns) {
                let own = &past[switch.0];
                let recent = own.pieces.iter().filter(|p| p.0 > now - width + same);
                let mut range = recent.fold([own.last; 2], |[low, high], (_, [a, b])| {
                    [low.min(*a), high.max(*b)]
                });
                match self.later(&steps, n, turns == 2, switch, *run.state(), span) {
                    Ok([low, high]) => range = [range[0].min(low), range[1].max(high)],
                    Err(CircuitError::InterruptedCurrent) => range[1] = f64::INFINITY,
                    Err(error) => return Err(error),
                }
                closings.push(Closing {
                    switch,
                    at,
                    voltage: ElectricPotential::from_base(own.last),
                    range: range.map(ElectricPotential::from_base),
                });
            }
            for switch in closed {
                past[switch.0].pieces.clear();
            }
            let open: Vec<usize> = (0..count)
                .filter(|k| !closed.contains(&Switch(*k)))
                .collect();
            let own: Vec<[Node; 2]> = open.iter().map(|&k| ends[k]).collect();
            let end = now + duration.into_base();
            let inside = |t: &f64| now + same < *t && *t < end - same;
            let mut marks: Vec<f64> = starts.iter().copied().filter(inside).collect();
            marks.push(end);
            for mark in marks {
                let part = Time::from_base(mark - now);
                watch(
                    &mut run,
                    &patterns[n],
                    part,
                    &own,
                    step,
                    |k, t, both, last| {
                        let past = &mut past[open[k]];
                        past.pieces.push_back((now + t, both));
                        past.last = last;
                        while past
                            .pieces
                            .front()
                            .is_some_and(|p| p.0 < now + t - 2. * width)
                        {
                            past.pieces.pop_front();
                        }
                    },
                )?;
                now = mark;
            }
            at += *duration;
        }
        Ok(closings)
    }

    /// Least and largest voltage across a switch over a span from the start of a step in which
    /// it stays open.
    fn later(
        &self,
        steps: &[(Vec<Switch>, Time)],
        first: usize,
        periodic: bool,
        switch: Switch,
        state: [f64; STATES],
        span: Time,
    ) -> Result<[f64; 2], CircuitError> {
        let ends = [self
            .parts
            .nodes_of(switch)
            .ok_or(CircuitError::Connection)?];
        let step = Time::from_base(span.into_base() / PARTS);
        let mut range = [f64::INFINITY, 0.];
        let mut run = self.run(state)?;
        let mut left = span;
        let mut n = first;
        while left > Time::default() {
            let Some((closed, duration)) = steps.get(n) else {
                if !periodic {
                    break;
                }
                n = 0;
                continue;
            };
            let closed: Vec<Switch> = closed.iter().copied().filter(|s| *s != switch).collect();
            let duration = duration.min(left);
            let pattern = self.gates(&closed);
            watch(
                &mut run,
                &pattern,
                duration,
                &ends,
                step,
                |_, _, both, _| {
                    range = [range[0].min(both[0]), range[1].max(both[1])];
                },
            )?;
            left -= duration;
            n += 1;
        }
        Ok(range)
    }
}
