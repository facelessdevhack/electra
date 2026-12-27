//! Import pin name↔number maps from KiCad `.kicad_sym` symbol files.
//!
//! A `.kicad_mod` footprint carries pad numbers and physical geometry, while a `.kicad_sym`
//! schematic symbol maps each pad number to its electrical function name (`"1" → "IN0"`,
//! `"33" → "VPP"`). [`SymbolPinMap`] preserves file order so repeated power/ground names
//! (e.g. multiple `GND` pads) can all be queried via [`SymbolPinMap::numbers_of`].

use super::sexpr::{next, split};
use super::sheet::unquote;
use std::fmt;
use std::path::{Path, PathBuf};

/// Pin name↔number map for one KiCad symbol (a part's function pinout).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SymbolPinMap {
    /// `(function name, pad number)` pairs in file order. A name may repeat (e.g. several `GND` pins).
    pub pins: Vec<(String, String)>,
}

impl SymbolPinMap {
    /// The first pad number carrying function `name`, if any.
    #[must_use]
    pub fn number_of(&self, name: &str) -> Option<&str> {
        self.pins
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, num)| num.as_str())
    }

    /// Every pad number carrying function `name` (a power/ground net spans many pins).
    #[must_use]
    pub fn numbers_of(&self, name: &str) -> Vec<&str> {
        self.pins
            .iter()
            .filter(|(n, _)| n == name)
            .map(|(_, num)| num.as_str())
            .collect()
    }

    /// The function name on pad `number`, if any.
    #[must_use]
    pub fn name_of(&self, number: &str) -> Option<&str> {
        self.pins
            .iter()
            .find(|(_, num)| num == number)
            .map(|(n, _)| n.as_str())
    }

    /// Number of pins in the map.
    #[must_use]
    pub fn len(&self) -> usize {
        self.pins.len()
    }

    /// Whether the map contains no pin entries.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.pins.is_empty()
    }
}

/// Error returned when parsing or importing a KiCad `.kicad_sym` symbol pin map.
#[derive(Debug)]
pub enum SymbolParseError {
    /// Reading the `.kicad_sym` file from disk failed.
    Io {
        /// File path that failed to read.
        path: PathBuf,
        /// Underlying standard library I/O error.
        source: std::io::Error,
    },
    /// The input contains malformed S-expression syntax or an unclosed quoted token.
    Parse {
        /// True UTF-8 byte offset in the source string where the error occurred.
        offset: usize,
        /// Human-readable description of the syntax error.
        message: String,
    },
    /// The input parsed as valid S-expressions but produced zero pin entries.
    NoPins {
        /// Source file path when imported from disk, or `None` for in-memory source strings.
        path: Option<PathBuf>,
    },
}

impl SymbolParseError {
    /// Return the UTF-8 byte offset if this is a [`SymbolParseError::Parse`] error.
    #[must_use]
    pub fn offset(&self) -> Option<usize> {
        match self {
            Self::Parse { offset, .. } => Some(*offset),
            Self::Io { .. } | Self::NoPins { .. } => None,
        }
    }

    /// Return the diagnostic message if this is a [`SymbolParseError::Parse`] error.
    #[must_use]
    pub fn message(&self) -> Option<&str> {
        match self {
            Self::Parse { message, .. } => Some(message.as_str()),
            Self::Io { .. } | Self::NoPins { .. } => None,
        }
    }
}

impl fmt::Display for SymbolParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io { path, source } => {
                write!(f, "failed to read {}: {source}", path.display())
            }
            Self::Parse { offset, message } => {
                write!(f, "malformed input near byte {offset}: {message}")
            }
            Self::NoPins { path: Some(path) } => {
                write!(f, "parsed symbol has no pin entries ({})", path.display())
            }
            Self::NoPins { path: None } => {
                write!(f, "parsed symbol has no pin entries")
            }
        }
    }
}

impl std::error::Error for SymbolParseError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io { source, .. } => Some(source),
            Self::Parse { .. } | Self::NoPins { .. } => None,
        }
    }
}

/// Compute the exact UTF-8 byte offset and diagnostic message for a failing S-expression slice.
///
/// Called only when `super::sexpr::next` reports a syntax failure on `tail` (which starts at
/// `base_offset` within the original source string, at parenthesis depth 0). Uses `char_indices`
/// so multi-byte UTF-8 sequences report true byte offsets rather than scalar indices, and reports
/// the opening `"` byte offset for unclosed quoted string tokens.
fn diagnose_tail_error(tail: &str, base_offset: usize, total_len: usize) -> SymbolParseError {
    let mut chars = tail.char_indices().peekable();
    let mut depth = 0usize;
    while let Some((pos, c)) = chars.next() {
        match c {
            '(' => depth += 1,
            ')' => {
                if depth == 0 {
                    return SymbolParseError::Parse {
                        offset: base_offset + pos,
                        message: "unexpected closing paren — no open list".to_owned(),
                    };
                }
                depth -= 1;
            }
            '"' => {
                let mut closed = false;
                while let Some((_, q)) = chars.next() {
                    if q == '\\' {
                        let _ = chars.next();
                    } else if q == '"' {
                        closed = true;
                        break;
                    }
                }
                if !closed {
                    return SymbolParseError::Parse {
                        offset: base_offset + pos,
                        message: "unclosed quoted token".to_owned(),
                    };
                }
            }
            _ => {}
        }
    }
    if depth > 0 {
        SymbolParseError::Parse {
            offset: total_len,
            message: "input ended before top-level s-expression closed".to_owned(),
        }
    } else {
        SymbolParseError::Parse {
            offset: base_offset,
            message: "malformed s-expression".to_owned(),
        }
    }
}

fn byte_offset(base: &str, slice: &str, bom_offset: usize) -> usize {
    bom_offset + (slice.as_ptr() as usize - base.as_ptr() as usize)
}

fn first_atom(
    mut body: &str,
    base: &str,
    bom_offset: usize,
) -> Result<Option<String>, SymbolParseError> {
    let tok = match next(&mut body) {
        Ok(tok) => tok,
        Err(_) => {
            return Err(diagnose_tail_error(
                body,
                byte_offset(base, body, bom_offset),
                bom_offset + base.len(),
            ));
        }
    };
    Ok(tok.filter(|t| !t.starts_with('(')).map(unquote))
}

fn extract_pin(
    mut body: &str,
    base: &str,
    bom_offset: usize,
    pins: &mut Vec<(String, String)>,
) -> Result<(), SymbolParseError> {
    let mut name: Option<String> = None;
    let mut number: Option<String> = None;
    loop {
        let before = body;
        let node = match next(&mut body) {
            Ok(Some(node)) => node,
            Ok(None) => break,
            Err(_) => {
                return Err(diagnose_tail_error(
                    before,
                    byte_offset(base, before, bom_offset),
                    bom_offset + base.len(),
                ));
            }
        };
        if !node.starts_with('(') {
            continue;
        }
        let (tag, inner) = split(node).map_err(|err| SymbolParseError::Parse {
            offset: byte_offset(base, node, bom_offset),
            message: err.to_string(),
        })?;
        match tag {
            "name" if name.is_none() => {
                name = first_atom(inner, base, bom_offset)?;
            }
            "number" if number.is_none() => {
                number = first_atom(inner, base, bom_offset)?;
            }
            _ => {}
        }
    }
    if let (Some(n), Some(num)) = (name, number) {
        pins.push((n, num));
    }
    Ok(())
}

fn collect_pins(
    mut tail: &str,
    base: &str,
    bom_offset: usize,
    pins: &mut Vec<(String, String)>,
) -> Result<(), SymbolParseError> {
    loop {
        let before = tail;
        let node = match next(&mut tail) {
            Ok(Some(node)) => node,
            Ok(None) => break,
            Err(_) => {
                return Err(diagnose_tail_error(
                    before,
                    byte_offset(base, before, bom_offset),
                    bom_offset + base.len(),
                ));
            }
        };
        if !node.starts_with('(') {
            continue;
        }
        let (tag, inner) = split(node).map_err(|err| SymbolParseError::Parse {
            offset: byte_offset(base, node, bom_offset),
            message: err.to_string(),
        })?;
        if tag == "pin" {
            extract_pin(inner, base, bom_offset, pins)?;
        } else {
            if tag.starts_with('(') {
                collect_pins(tag, base, bom_offset, pins)?;
            }
            collect_pins(inner, base, bom_offset, pins)?;
        }
    }
    Ok(())
}

/// Parse a pin name↔number map from KiCad `.kicad_sym` S-expression source text.
///
/// Accepts full KiCad symbol libraries (v6 through v10) as well as standalone `(pin ...)`
/// S-expression fragments, extracting `(name ...)` and `(number ...)` pairs in file order.
///
/// # Errors
///
/// Returns [`SymbolParseError::Parse`] with an exact UTF-8 byte offset when the source
/// contains an unclosed quoted string, an unexpected closing parenthesis, an unclosed list, or
/// an empty list `()`, and [`SymbolParseError::NoPins`] when the input is syntactically valid
/// S-expressions but defines no pins.
pub fn parse_symbol_pinmap(source: &str) -> Result<SymbolPinMap, SymbolParseError> {
    let (bom_offset, body) = match source.strip_prefix('\u{feff}') {
        Some(rest) => ('\u{feff}'.len_utf8(), rest),
        None => (0, source),
    };
    let mut pins = Vec::new();
    collect_pins(body, body, bom_offset, &mut pins)?;
    if pins.is_empty() {
        return Err(SymbolParseError::NoPins { path: None });
    }
    Ok(SymbolPinMap { pins })
}

/// Import a pin name↔number map from a `.kicad_sym` file on disk.
///
/// # Errors
///
/// Returns [`SymbolParseError::Io`] if reading `path` fails, [`SymbolParseError::Parse`] with an
/// exact UTF-8 byte offset if the file contains malformed S-expressions or unclosed quotes, or
/// [`SymbolParseError::NoPins`] if the parsed file contains no pin entries.
pub fn import_symbol_pinmap(path: impl AsRef<Path>) -> Result<SymbolPinMap, SymbolParseError> {
    let path_buf = path.as_ref().to_path_buf();
    let text = std::fs::read_to_string(&path_buf).map_err(|source| SymbolParseError::Io {
        path: path_buf.clone(),
        source,
    })?;
    parse_symbol_pinmap(&text).map_err(|err| match err {
        SymbolParseError::NoPins { .. } => SymbolParseError::NoPins {
            path: Some(path_buf),
        },
        other => other,
    })
}
