//! Expressions of KiCad files, borrowed from the text, and the values that they hold.
use crate::geom::{Nm, Point};
use std::fmt;
use std::io::{Error, ErrorKind, Result as IoResult};

/// Error returned when parsing an S-expression AST with [`parse_sexpr`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SexprError {
    /// True UTF-8 byte offset in the source string where the syntax error occurred.
    pub offset: usize,
    /// Human-readable description of the syntax error.
    pub message: String,
}

impl fmt::Display for SexprError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "malformed S-expression near byte {}: {}",
            self.offset, self.message
        )
    }
}

impl std::error::Error for SexprError {}

/// A parsed S-expression node: an atom (bare or quoted token) or a parenthesised list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Sexpr {
    /// A bare word or quoted string token.
    Atom(String),
    /// A parenthesised `( ... )` list.
    List(Vec<Sexpr>),
}

impl Sexpr {
    /// Return the list elements if `self` is [`Sexpr::List`], otherwise `None`.
    #[must_use]
    pub fn as_list(&self) -> Option<&[Sexpr]> {
        match self {
            Sexpr::List(v) => Some(v),
            Sexpr::Atom(_) => None,
        }
    }

    /// Return the atom string if `self` is [`Sexpr::Atom`], otherwise `None`.
    #[must_use]
    pub fn as_atom(&self) -> Option<&str> {
        match self {
            Sexpr::Atom(s) => Some(s),
            Sexpr::List(_) => None,
        }
    }

    /// Return the head keyword of a list (`(head ...)`), if `self` is a list whose first item is
    /// an atom.
    #[must_use]
    pub fn head(&self) -> Option<&str> {
        self.as_list()?.first()?.as_atom()
    }
}

/// Tokenise and parse one top-level S-expression into a [`Sexpr`] AST.
///
/// Tracks exact UTF-8 byte offsets via `src.char_indices()` so multi-byte characters report the
/// true byte index in [`SexprError::offset`].
///
/// # Errors
///
/// Returns [`SexprError`] when an unexpected `)` appears with no open list, a quoted string literal
/// is not closed before EOF, or the input ends before the top-level list closes.
pub fn parse_sexpr(src: &str) -> std::result::Result<Sexpr, SexprError> {
    let mut chars = src.char_indices().peekable();
    let mut stack: Vec<Vec<Sexpr>> = Vec::new();
    let mut cur: Option<Vec<Sexpr>> = None;
    while let Some(&(_pos, c)) = chars.peek() {
        match c {
            '(' => {
                chars.next();
                if let Some(c) = cur.take() {
                    stack.push(c);
                }
                cur = Some(Vec::new());
            }
            ')' => {
                let (pos, _) = chars.next().expect("invariant: peek() returned Some");
                let Some(done) = cur.take() else {
                    return Err(SexprError {
                        offset: pos,
                        message: "unexpected closing paren — no open list".to_owned(),
                    });
                };
                let node = Sexpr::List(done);
                match stack.pop() {
                    Some(mut parent) => {
                        parent.push(node);
                        cur = Some(parent);
                    }
                    None => return Ok(node),
                }
            }
            '"' => {
                chars.next();
                let mut s = String::new();
                let mut closed = false;
                while let Some(&(_pos, c)) = chars.peek() {
                    chars.next();
                    if c == '\\' {
                        if let Some(&(_, e)) = chars.peek() {
                            chars.next();
                            s.push(e);
                        }
                    } else if c == '"' {
                        closed = true;
                        break;
                    } else {
                        s.push(c);
                    }
                }
                if !closed {
                    return Err(SexprError {
                        offset: src.len(),
                        message: "unclosed string literal".to_owned(),
                    });
                }
                if let Some(list) = cur.as_mut() {
                    list.push(Sexpr::Atom(s));
                }
            }
            c if c.is_whitespace() || (cur.is_none() && c == '\u{feff}') => {
                chars.next();
            }
            _ => {
                let mut s = String::new();
                while let Some(&(_pos, c)) = chars.peek() {
                    if c == '(' || c == ')' || c == '"' || c.is_whitespace() {
                        break;
                    }
                    s.push(c);
                    chars.next();
                }
                if let Some(list) = cur.as_mut() {
                    list.push(Sexpr::Atom(s));
                }
            }
        }
    }
    Err(SexprError {
        offset: src.len(),
        message: "input ended before top-level s-expression closed".to_owned(),
    })
}

/// Find the first direct child list of `node` whose head equals `key`.
#[must_use]
pub fn child<'a>(node: &'a Sexpr, key: &str) -> Option<&'a Sexpr> {
    node.as_list()?.iter().find(|c| c.head() == Some(key))
}

/// Parse an `f64` from the atom at position `i` of `list`.
#[must_use]
pub fn num(list: &[Sexpr], i: usize) -> Option<f64> {
    list.get(i)?.as_atom()?.parse::<f64>().ok()
}

/// Parse a KiCad nested `(key (xyz x y z))` vector.
#[must_use]
pub fn xyz_child(node: &Sexpr, key: &str) -> Option<(f64, f64, f64)> {
    let xyz = child(child(node, key)?, "xyz")?;
    let list = xyz.as_list()?;
    Some((num(list, 1)?, num(list, 2)?, num(list, 3)?))
}

pub(super) fn invalid(reason: &str) -> Error {
    Error::new(ErrorKind::InvalidData, reason)
}

pub(super) fn next<'a>(tail: &mut &'a str) -> IoResult<Option<&'a str>> {
    let source = tail.trim_start_matches(|c: char| c.is_ascii_whitespace());
    if source.is_empty() {
        *tail = source;
        return Ok(None);
    }
    let bytes = source.as_bytes();
    let mut i = 0;
    let mut depth = 0usize;
    loop {
        match bytes[i] {
            b'(' => {
                depth += 1;
                i += 1;
            }
            b')' => {
                depth = depth
                    .checked_sub(1)
                    .ok_or_else(|| invalid("unexpected closing parenthesis"))?;
                i += 1;
            }
            b'"' => {
                i += 1;
                loop {
                    match bytes.get(i) {
                        Some(b'\\') => i += 2,
                        Some(b'"') => {
                            i += 1;
                            break;
                        }
                        Some(_) => i += 1,
                        None => return Err(invalid("unterminated string")),
                    }
                }
            }
            b if b.is_ascii_whitespace() => i += 1,
            _ => {
                i += 1;
                while i < bytes.len()
                    && !bytes[i].is_ascii_whitespace()
                    && !b"()\"".contains(&bytes[i])
                {
                    i += 1;
                }
            }
        }
        if depth == 0 {
            break;
        }
        if i >= bytes.len() {
            return Err(invalid("unterminated expression"));
        }
    }
    *tail = &source[i..];
    Ok(Some(&source[..i]))
}

pub(super) fn split(expr: &str) -> IoResult<(&str, &str)> {
    let mut inner = expr
        .strip_prefix('(')
        .and_then(|v| v.strip_suffix(')'))
        .ok_or_else(|| invalid("expected list"))?;
    let tag = next(&mut inner)?.ok_or_else(|| invalid("missing list tag"))?;
    Ok((tag, inner))
}

/// Visit the lists inside a body.
pub(super) fn lists<'a>(
    mut body: &'a str,
    mut visit: impl FnMut(&'a str, &'a str) -> IoResult<()>,
) -> IoResult<()> {
    while let Some(node) = next(&mut body)? {
        if node.starts_with('(') {
            let (tag, inner) = split(node)?;
            visit(tag, inner)?;
        }
    }
    Ok(())
}

pub(super) fn unquote(token: &str) -> String {
    let inner = token.strip_prefix('"').and_then(|s| s.strip_suffix('"'));
    let Some(inner) = inner else {
        return token.into();
    };
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    while let Some(c) = chars.next() {
        out.push(match c {
            '\\' => match chars.next() {
                Some('n') => '\n',
                Some('t') => '\t',
                Some('r') => '\r',
                Some(other) => other,
                None => break,
            },
            c => c,
        });
    }
    out
}

/// The text as a quoted string of a file.
pub(crate) fn quote(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match c {
            '"' | '\\' => out.extend(['\\', c]),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// Next word or string.
pub(super) fn text(body: &mut &str, what: &str) -> IoResult<String> {
    let token = next(body)?.filter(|token| !token.starts_with('('));
    token
        .map(unquote)
        .ok_or_else(|| invalid(&format!("expected {what}")))
}

/// Next number, below a kilometre in size where it is a length.
pub(super) fn real(body: &mut &str) -> IoResult<f64> {
    let token = next(body)?.ok_or_else(|| invalid("expected a number"))?;
    token
        .parse()
        .ok()
        .filter(|value: &f64| value.is_finite() && value.abs() < 1e6)
        .ok_or_else(|| invalid(&format!("invalid number '{token}'")))
}

pub(super) fn length(body: &mut &str) -> IoResult<Nm> {
    real(body).map(Nm::from_mm)
}

pub(super) fn point(body: &mut &str) -> IoResult<Point> {
    Ok(Point::new(length(body)?, length(body)?))
}

/// Position with an angle in degrees, which is zero if the file states none.
pub(super) fn placement(
    mut body: &str,
) -> IoResult<(Point, aequitas::systems::si::quantities::Angle)> {
    use aequitas::systems::si::{quantities::Angle, units::Degree};
    let point = point(&mut body)?;
    let mut rest = body;
    let angle = match next(&mut rest)? {
        Some(token) if token != "unlocked" => real(&mut body)?,
        _ => 0.,
    };
    Ok((point, Angle::from_unit::<Degree>(angle)))
}
