//! Paths that the connections alone decide.
use super::super::{GROUND, Inductor, Node, Switch, SwitchedNetlist, netlist::Link};
use crate::{
    ElectricCurrent, ElectricPotential, ElectricalImpedance,
    transient::{Capacitance, Inductance},
};

/// What counts as a plain connection in the search for paths.
///
/// The inductance of a layout delays a short circuit by nanoseconds and does not
/// prevent it, and neither does a damping resistor beside it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wiring {
    /// Largest inductance that counts as a wire.
    pub inductance: Inductance,
    /// Largest resistance that counts as a wire.
    pub resistance: ElectricalImpedance,
}
impl Default for Wiring {
    /// 10 nH and 10 Ω.
    fn default() -> Self {
        Self {
            inductance: Inductance::from_base(10e-9),
            resistance: ElectricalImpedance::from_base(10.),
        }
    }
}

/// Smallest set of switches that joins two supply levels when all of them are closed.
#[derive(Clone, Debug, PartialEq)]
pub struct Short {
    /// The switches, in construction order. Empty if diodes alone join the levels.
    pub closed: Vec<Switch>,
    /// Level that delivers the current.
    pub from: Node,
    /// Level that takes it.
    pub to: Node,
    /// Voltage between the levels less the drops of the diodes on the way.
    pub voltage: ElectricPotential,
}

/// End of a coil that has no path for the current of the coil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stranded {
    /// The coil.
    pub coil: Inductor,
    /// The end without a path.
    pub node: Node,
    /// The current flows from the coil into this node, and not out of it.
    pub into: bool,
    /// Inductance of the coil.
    pub inductance: Inductance,
    /// Capacitance that the current charges instead. Curved capacitors count with
    /// their smallest value.
    pub capacitance: Capacitance,
}
impl Stranded {
    /// Change of the node voltage when the coil empties a current into the capacitance,
    /// `I sqrt(L / C)`. Infinite without a capacitance.
    ///
    /// The other end counts as held. It is an estimate for the choice of the cases to
    /// simulate, and a lower bound as long as no diode catches the node on the way.
    #[must_use]
    pub fn rise(&self, current: ElectricCurrent) -> ElectricPotential {
        let ratio = self.inductance.into_base() / self.capacitance.into_base();
        ElectricPotential::from_base(current.into_base().abs() * ratio.sqrt())
    }
}

/// One way for a current from the first to the second node.
#[derive(Clone, Copy)]
struct Way {
    from: usize,
    to: usize,
    /// Switch that has to be closed.
    switch: Option<usize>,
    drop: f64,
}

/// A path found so far: the switches it needs, sorted, and the drops on it.
#[derive(Clone, PartialEq)]
struct Label {
    needs: Vec<usize>,
    drop: f64,
}
impl Label {
    fn along(&self, way: &Way) -> Self {
        let mut needs = self.needs.clone();
        if let Some(switch) = way.switch
            && let Err(at) = needs.binary_search(&switch)
        {
            needs.insert(at, switch);
        }
        let drop = self.drop + way.drop;
        Self { needs, drop }
    }
    /// Needs nothing beyond the other and loses no more.
    fn covers(&self, other: &Self) -> bool {
        self.drop <= other.drop && within(&self.needs, &other.needs)
    }
}

/// Whether every member of a sorted list is in another.
fn within(few: &[usize], many: &[usize]) -> bool {
    few.iter().all(|x| many.binary_search(x).is_ok())
}

impl SwitchedNetlist {
    /// Every way that a current can take without an inductor above the limit.
    fn ways(&self, wiring: &Wiring) -> Vec<Way> {
        let mut ways = Vec::new();
        let mut both = |ends: [usize; 2], switch| {
            for [from, to] in [ends, [ends[1], ends[0]]] {
                ways.push(Way {
                    from,
                    to,
                    switch,
                    drop: 0.,
                });
            }
        };
        let least = wiring.resistance.into_base().recip();
        for part in self
            .resistors
            .iter()
            .filter(|r| r.value.into_base() >= least)
        {
            both(part.ends, None);
        }
        for part in self
            .inductors
            .iter()
            .filter(|l| l.value.into_base() <= wiring.inductance.into_base())
        {
            both(part.ends, None);
        }
        for (k, part) in self.switches.iter().enumerate() {
            both(part.ends, Some(k));
        }
        ways.extend(self.diodes.iter().map(|part| Way {
            from: part.ends[0],
            to: part.ends[1],
            switch: None,
            drop: part.value.drop.into_base(),
        }));
        ways
    }

    /// Voltage of every node that voltage sources tie to the reference.
    fn held(&self) -> Vec<Option<f64>> {
        let mut held = vec![None; self.nodes + 1];
        held[GROUND.0] = Some(0.);
        let mut open: Vec<&Link<ElectricPotential>> = self.voltages.iter().collect();
        loop {
            let before = open.len();
            open.retain(|part| {
                let ([a, b], v) = (part.ends, part.value.into_base());
                match (held[a], held[b]) {
                    (Some(x), None) => held[b] = Some(x - v),
                    (None, Some(x)) => held[a] = Some(x + v),
                    (Some(_), Some(_)) => {}
                    (None, None) => return true,
                }
                false
            });
            if open.len() == before {
                return held;
            }
        }
    }

    /// Smallest sets of switches that join two levels held by voltage sources without
    /// a coil between them. A diode counts in its own direction only, so the two
    /// transistors of a pair that blocks both ways are told apart.
    ///
    /// These are the sets that an interlock must keep from closing together. Any other
    /// overlap is harmless in this respect. A level that a large capacitor holds has to
    /// be given as a source. The sets are sorted by their switches.
    #[must_use]
    pub fn shorts(&self, wiring: &Wiring) -> Vec<Short> {
        let (ways, held) = (self.ways(wiring), self.held());
        let mut found: Vec<(Label, Short)> = Vec::new();
        for (from, start) in held.iter().enumerate() {
            let Some(start) = *start else { continue };
            let mut labels: Vec<Vec<Label>> = vec![Vec::new(); held.len()];
            let mut open = vec![(
                from,
                Label {
                    needs: Vec::new(),
                    drop: 0.,
                },
            )];
            while let Some((node, label)) = open.pop() {
                for way in ways.iter().filter(|w| w.from == node && w.to != from) {
                    let next = label.along(way);
                    if let Some(level) = held[way.to] {
                        let voltage = start - level - next.drop;
                        if voltage > 0. {
                            let short = Short {
                                closed: next.needs.iter().map(|&k| Switch(k)).collect(),
                                from: Node(from),
                                to: Node(way.to),
                                voltage: ElectricPotential::from_base(voltage),
                            };
                            found.push((next, short));
                        }
                        continue;
                    }
                    let known = &mut labels[way.to];
                    if known.iter().any(|l| l.covers(&next)) {
                        continue;
                    }
                    known.retain(|l| !next.covers(l));
                    known.push(next.clone());
                    open.push((way.to, next));
                }
            }
        }
        // The highest voltage first, so that it stays for a set that joins several levels.
        found.sort_by(|(a, x), (b, y)| {
            let voltage = y.voltage.into_base().total_cmp(&x.voltage.into_base());
            a.needs.cmp(&b.needs).then(voltage)
        });
        found.dedup_by(|(a, _), (b, _)| a.needs == b.needs);
        let least = |needs: &[usize]| {
            let smaller = |l: &Label| l.needs.len() < needs.len() && within(&l.needs, needs);
            !found.iter().any(|(l, _)| smaller(l))
        };
        found
            .iter()
            .filter(|(label, _)| least(&label.needs))
            .map(|(_, short)| short.clone())
            .collect()
    }

    /// Ends of a coil whose current has no path to a held level while only `closed` are
    /// closed, for a current into the end and for one out of it. An end that a diode or
    /// the reverse conduction of a transistor catches is not in the list.
    ///
    /// Call it for every gate state of a pattern, for the state in which all switches
    /// are open, and for the states of a stop.
    #[must_use]
    pub fn stranded(&self, coil: Inductor, closed: &[Switch], wiring: &Wiring) -> Vec<Stranded> {
        let Some(part) = self.inductors.get(coil.0) else {
            return Vec::new();
        };
        let (ways, held) = (self.ways(wiring), self.held());
        let usable = |w: &&Way| w.switch.is_none_or(|k| closed.contains(&Switch(k)));
        let ways: Vec<Way> = ways.iter().filter(usable).copied().collect();
        let mut list = Vec::new();
        for (node, into) in part.ends.iter().flat_map(|&n| [(n, true), (n, false)]) {
            let mut reached = vec![false; held.len()];
            reached[node] = true;
            let mut open = vec![node];
            while let Some(at) = open.pop() {
                for way in &ways {
                    let [near, far] = if into {
                        [way.from, way.to]
                    } else {
                        [way.to, way.from]
                    };
                    if near == at && !reached[far] {
                        reached[far] = true;
                        open.push(far);
                    }
                }
            }
            if reached.iter().zip(&held).any(|(r, h)| *r && h.is_some()) {
                continue;
            }
            let crossing = |ends: [usize; 2]| reached[ends[0]] != reached[ends[1]];
            let capacitance: Capacitance = self
                .capacitors
                .iter()
                .filter(|c| crossing(c.ends))
                .fold(Capacitance::default(), |sum, c| sum + c.value);
            list.push(Stranded {
                coil,
                node: Node(node),
                into,
                inductance: part.value,
                capacitance,
            });
        }
        list
    }
}
