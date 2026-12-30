use super::{AcDeck, ParseError};
use crate::{
    names::Folded,
    netlist::{
        Cards,
        number::magnitude,
        title::{hint, title},
        value::{Unit, is_unit_token, parse_plain_number},
    },
};
use electra_ac::{
    Capacitance, ElectricPotential, ElectricalImpedance, Inductance,
    nodal::{PassiveBranch, PassiveElement},
};
use std::collections::{HashMap, HashSet};

/// Parse flat R/C/L cards and ground-referenced `Vname p n [DC value] [waveform] AC
/// magnitude [degrees]` sources. The DC value and the waveform have no effect. The first line can be a title, by the
/// rule of [`Circuit::title`](crate::Circuit::title). Node and element names are ASCII case-insensitive. Values accept
/// the same SI scale factors as DC decks. Frequency is supplied at assembly.
pub fn parse_ac(text: &str) -> Result<AcDeck, ParseError> {
    parse(text).map_err(|e| hint(e, text))
}

fn parse(text: &str) -> Result<AcDeck, ParseError> {
    let mut ids = HashMap::from([(Folded("0"), 0), (Folded("gnd"), 0)]);
    let mut devices = HashSet::new();
    let title = title(text);
    let mut deck = AcDeck {
        title: title.map(Into::into),
        names: vec!["0".into()],
        boundary: vec![Some(ElectricPotential::default())],
        branches: Vec::new(),
    };
    let mut ended = false;
    for (line, card) in Cards::read(text, title.is_some())?.iter() {
        let error = |s| ParseError::new(line, s);
        let fields: Vec<&str> = card.split_whitespace().collect();
        let Some(&name) = fields.first() else {
            continue;
        };
        if ended {
            return Err(error("unexpected content after .end"));
        }
        if name.eq_ignore_ascii_case(".end") && fields.len() == 1 {
            ended = true;
            continue;
        }
        let kind = name.as_bytes()[0].to_ascii_uppercase();
        if !matches!(kind, b'R' | b'C' | b'L' | b'V') {
            return Err(error(
                "expected R, C, L, ground-referenced AC voltage source or .end",
            ));
        }
        if !devices.insert(Folded(name)) {
            return Err(error("duplicate element name"));
        }
        let mut idx = 1usize;
        let mut node = || {
            let label = fields
                .get(idx)
                .copied()
                .ok_or_else(|| error("missing endpoint"))?;
            idx += 1;
            let id = *ids.entry(Folded(label)).or_insert_with(|| {
                let id = deck.names.len();
                deck.names.push(label.to_owned());
                deck.boundary.push(None);
                id
            });
            Ok::<_, ParseError>(id)
        };
        let (a, b) = (node()?, node()?);
        if kind == b'V' {
            super::source::prescribe(a, b, &fields[idx..], line, &mut deck.boundary)?;
            continue;
        }
        let rest = &fields[idx..];
        let unit = match kind {
            b'R' => Some(Unit::Ohm),
            b'C' => Some(Unit::Farad),
            b'L' => Some(Unit::Henry),
            _ => None,
        };
        let x = match (unit, rest) {
            (Some(u), [token]) => u.number(token).map_err(|e| ParseError::new(line, e))?,
            (Some(u), [num, unit_tok])
                if parse_plain_number(num).is_some() && is_unit_token(unit_tok) =>
            {
                u.number_spaced(num, unit_tok)
                    .map_err(|e| ParseError::new(line, e))?
            }
            (Some(_), [_, _, ..]) => return Err(error("unexpected trailing field")),
            _ => value(rest.first().copied(), line)?,
        };
        let element = match kind {
            b'R' => PassiveElement::resistor(ElectricalImpedance::from_base(x)),
            b'C' => PassiveElement::capacitor(Capacitance::from_base(x)),
            _ => PassiveElement::inductor(Inductance::from_base(x)),
        }
        .map_err(|e| ParseError::new(line, e.to_string()))?;
        deck.branches
            .push((line, PassiveBranch::new(a, b, element)));
    }
    if deck.branches.is_empty() {
        return Err(ParseError::new(1, "AC deck requires a passive branch"));
    }
    Ok(deck)
}

fn value(token: Option<&str>, line: usize) -> Result<f64, ParseError> {
    token
        .and_then(magnitude)
        .ok_or_else(|| ParseError::new(line, "invalid or missing numeric value"))
}
