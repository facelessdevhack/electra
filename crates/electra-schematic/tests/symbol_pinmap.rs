//! Parity and byte-offset tests for [`electra_schematic::kicad::symbol`].

use electra_schematic::PinMap;
use electra_schematic::kicad::symbol::{
    SymbolParseError, SymbolPinMap, import_symbol_pinmap, parse_symbol_pinmap,
};
use std::error::Error as _;
use std::io::Write as _;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

fn unique_temp_path(stem: &str) -> PathBuf {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let id = COUNTER.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!(
        "electra_schematic_symbol_{}_{}_{}.kicad_sym",
        std::process::id(),
        id,
        stem
    ))
}

struct TempFile(PathBuf);

impl TempFile {
    fn write(stem: &str, bytes: &[u8]) -> Self {
        let path = unique_temp_path(stem);
        let mut file = std::fs::File::create(&path).expect("create temp symbol file");
        file.write_all(bytes).expect("write temp symbol file");
        Self(path)
    }

    fn path(&self) -> &std::path::Path {
        &self.0
    }
}

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

#[test]
fn preserves_existing_electra_schematic_pinmap_type() {
    let mut legacy = PinMap::new();
    legacy.insert(1, "IN0".to_owned());
    legacy.insert(2, "GND".to_owned());
    assert_eq!(legacy.get(&1).map(String::as_str), Some("IN0"));
    assert_eq!(legacy.len(), 2);
}

#[test]
fn symbol_pinmap_name_and_number_round_trip_lookup() {
    let pm = SymbolPinMap {
        pins: vec![
            ("VPP".to_owned(), "1".to_owned()),
            ("GND".to_owned(), "2".to_owned()),
            ("IN".to_owned(), "3".to_owned()),
        ],
    };
    assert_eq!(pm.number_of("VPP"), Some("1"));
    assert_eq!(pm.number_of("GND"), Some("2"));
    assert_eq!(pm.number_of("IN"), Some("3"));
    assert_eq!(pm.name_of("1"), Some("VPP"));
    assert_eq!(pm.name_of("2"), Some("GND"));
    assert_eq!(pm.name_of("3"), Some("IN"));
    assert_eq!(pm.number_of("NOPE"), None);
    assert_eq!(pm.name_of("99"), None);
    assert_eq!(pm.len(), 3);
    assert!(!pm.is_empty());
}

#[test]
fn symbol_pinmap_numbers_of_includes_all_pads_with_same_name() {
    let pm = SymbolPinMap {
        pins: vec![
            ("GND".to_owned(), "5".to_owned()),
            ("VPP".to_owned(), "1".to_owned()),
            ("GND".to_owned(), "6".to_owned()),
            ("GND".to_owned(), "7".to_owned()),
        ],
    };
    assert_eq!(pm.numbers_of("GND"), vec!["5", "6", "7"]);
    assert_eq!(pm.numbers_of("VPP"), vec!["1"]);
    assert!(pm.numbers_of("NOPE").is_empty());
}

#[test]
fn symbol_pinmap_empty_map_reports_empty_state() {
    let pm = SymbolPinMap::default();
    assert_eq!(pm.len(), 0);
    assert!(pm.is_empty());
    assert!(pm.number_of("ANY").is_none());
    assert!(pm.numbers_of("ANY").is_empty());
    assert!(pm.name_of("1").is_none());
}

#[test]
fn unclosed_quoted_name_token_reports_byte_offset_of_open_quote() {
    // 11 bytes precede the opening `"` of the unclosed name: `(pin (name "`
    let file = TempFile::write("unclosed_name", b"(pin (name \"missing-end)");
    let err = import_symbol_pinmap(file.path()).expect_err("unclosed quoted name must fail");
    match &err {
        SymbolParseError::Parse { offset, message } => {
            assert_eq!(
                *offset, 11,
                "byte offset must point at the opening `\"` of the unclosed name token (got {offset})"
            );
            assert!(
                message.contains("unclosed quoted token"),
                "message names the failure mode: {message}"
            );
        }
        other => panic!("unclosed quoted name token must produce Parse; got {other:?}"),
    }
    assert_eq!(err.offset(), Some(11));
    assert!(err.to_string().contains("near byte 11"));
}

#[test]
fn unclosed_quoted_number_token_reports_byte_offset_of_open_quote() {
    // 24 bytes precede the opening `"` of the unclosed number: `(pin (name "A") (number "`
    let file = TempFile::write("unclosed_number", b"(pin (name \"A\") (number \"B)");
    let err = import_symbol_pinmap(file.path()).expect_err("unclosed quoted number must fail");
    match &err {
        SymbolParseError::Parse { offset, message } => {
            assert_eq!(
                *offset, 24,
                "byte offset must point at the opening `\"` of the unclosed number token (got {offset})"
            );
            assert!(
                message.contains("unclosed quoted token"),
                "message names the failure mode: {message}"
            );
        }
        other => panic!("unclosed quoted number token must produce Parse; got {other:?}"),
    }
}

#[test]
fn parse_unclosed_paren_offset_points_at_offender() {
    let input = "a)";
    let err = parse_symbol_pinmap(input).expect_err("rogue closer must fail");
    match &err {
        SymbolParseError::Parse { offset, message } => {
            assert_eq!(*offset, 1, "byte offset must point at the offending `)`");
            assert!(
                message.contains("unexpected closing paren"),
                "message names the failure mode: {message}"
            );
        }
        other => panic!("rogue `)` must produce Parse; got {other:?}"),
    }
    let display = err.to_string();
    assert!(
        display.contains("near byte 1"),
        "Display carries the offset: {display}"
    );
}

#[test]
fn parse_eof_before_top_level_reports_input_len() {
    let input = "(footprint"; // 10 bytes, no closing `)`
    let err = parse_symbol_pinmap(input).expect_err("EOF before close must fail");
    match &err {
        SymbolParseError::Parse { offset, message } => {
            assert_eq!(
                *offset,
                input.len(),
                "offset must be source.len() (input exhausted): got {offset}"
            );
            assert!(
                message.contains("input ended before top-level s-expression closed"),
                "message names the failure mode: {message}"
            );
        }
        other => panic!("EOF-before-close must produce Parse; got {other:?}"),
    }
}

#[test]
fn parse_unicode_byte_offset_differs_from_char_offset() {
    let input = "\u{03bc})"; // 3 bytes: [0xCE, 0xBC, 0x29]
    assert_eq!(input.len(), 3, "µ must be 2 bytes in UTF-8");
    let err =
        parse_symbol_pinmap(input).expect_err("rogue `)` after a 2-byte UTF-8 char must fail");
    match &err {
        SymbolParseError::Parse { offset, message } => {
            assert_eq!(
                *offset, 2,
                "byte offset must be 2 (true UTF-8 byte position), NOT 1 (char ordinal)"
            );
            assert!(
                message.contains("unexpected closing paren"),
                "message names the failure mode: {message}"
            );
        }
        other => panic!("must produce Parse; got {other:?}"),
    }
}

#[test]
fn parse_unclosed_quote_after_unicode_reports_utf8_byte_offset() {
    let input = "(\u{03bc} \"abc"; // `(` (1) + `µ` (2) + ` ` (1) = byte 4 for opening `"`
    let err = parse_symbol_pinmap(input).expect_err("unclosed quote must fail");
    match &err {
        SymbolParseError::Parse { offset, message } => {
            assert_eq!(*offset, 4, "opening `\"` starts at UTF-8 byte offset 4");
            assert!(message.contains("unclosed quoted token"));
        }
        other => panic!("must produce Parse; got {other:?}"),
    }
}

#[test]
fn parse_bom_and_trailing_malformed_token_preserve_exact_byte_offsets() {
    let bom_err = parse_symbol_pinmap("\u{feff}(pin (name \"missing-end)")
        .expect_err("unclosed quote after BOM must fail");
    assert_eq!(bom_err.offset(), Some(14));

    let empty_list = parse_symbol_pinmap("  ()").expect_err("empty list must fail");
    assert_eq!(empty_list.offset(), Some(2));

    let trailing_input = "(pin (name \"A\") (number \"1\")))";
    let trailing_close = parse_symbol_pinmap(trailing_input).expect_err("trailing `)` fails");
    assert_eq!(trailing_close.offset(), Some(trailing_input.len() - 1));
}

#[test]
fn no_pins_error_for_valid_pinless_symbol_library() {
    let empty_lib = "(kicad_symbol_lib (version 20211014) (generator kicad_symbol_editor))";
    let err = parse_symbol_pinmap(empty_lib).expect_err("pinless library must fail");
    assert!(matches!(err, SymbolParseError::NoPins { path: None }));

    let file = TempFile::write("empty_lib", empty_lib.as_bytes());
    let file_err = import_symbol_pinmap(file.path()).expect_err("pinless file must fail");
    match file_err {
        SymbolParseError::NoPins { path } => {
            assert_eq!(path.as_deref(), Some(file.path()));
        }
        other => panic!("expected NoPins with path, got {other:?}"),
    }
}

#[test]
fn import_missing_file_returns_io_error_with_source() {
    let missing = unique_temp_path("does_not_exist");
    let err = import_symbol_pinmap(&missing).expect_err("missing file must fail");
    match &err {
        SymbolParseError::Io { path, source } => {
            assert_eq!(path, &missing);
            assert_eq!(source.kind(), std::io::ErrorKind::NotFound);
        }
        other => panic!("expected Io error, got {other:?}"),
    }
    assert!(
        err.source()
            .and_then(|s| s.downcast_ref::<std::io::Error>())
            .is_some(),
        "Error::source() must expose the underlying std::io::Error"
    );
}

#[test]
fn parses_kicad_v6_symbol_library_and_preserves_order() {
    let tc8020 = r#"(kicad_symbol_lib (version 20211014) (generator kicad_symbol_editor)
  (symbol "TC8020K6-G" (pin_names (offset 0.254)) (in_bom yes) (on_board yes)
    (property "Reference" "U" (id 0) (at 20.32 10.16 0)
      (effects (font (size 1.524 1.524)))
    )
    (symbol "TC8020K6-G_0_1"
      (pin bidirectional line (at 0 0 0) (length 7.62)
        (name "GN1" (effects (font (size 1.27 1.27))))
        (number "1" (effects (font (size 1.27 1.27))))
      )
      (pin no_connect line (at 0 -5.08 0) (length 7.62)
        (name "NC" (effects (font (size 1.27 1.27))))
        (number "3" (effects (font (size 1.27 1.27))))
      )
      (pin no_connect line (at 0 -12.7 0) (length 7.62)
        (name "NC" (effects (font (size 1.27 1.27))))
        (number "6" (effects (font (size 1.27 1.27))))
      )
      (pin bidirectional line (at 0 -15.24 0) (length 7.62)
        (name "DP1" (effects (font (size 1.27 1.27))))
        (number "41" (effects (font (size 1.27 1.27))))
      )
      (pin bidirectional line (at 0 -17.78 0) (length 7.62)
        (name "DN1" (effects (font (size 1.27 1.27))))
        (number "42" (effects (font (size 1.27 1.27))))
      )
      (pin bidirectional line (at 0 -20.32 0) (length 7.62)
        (name "SP1" (effects (font (size 1.27 1.27))))
        (number "47" (effects (font (size 1.27 1.27))))
      )
      (pin bidirectional line (at 0 -22.86 0) (length 7.62)
        (name "SN1" (effects (font (size 1.27 1.27))))
        (number "51" (effects (font (size 1.27 1.27))))
      )
      (pin bidirectional line (at 0 -25.4 0) (length 7.62)
        (name "GP1" (effects (font (size 1.27 1.27))))
        (number "55" (effects (font (size 1.27 1.27))))
      )
    )
  )
)"#;

    let file = TempFile::write("tc8020", tc8020.as_bytes());
    let pins = import_symbol_pinmap(file.path()).expect("valid KiCad v6 symbol must import");
    assert_eq!(pins.len(), 8);
    assert_eq!(pins.number_of("GN1"), Some("1"));
    assert_eq!(pins.number_of("GP1"), Some("55"));
    assert_eq!(pins.number_of("DP1"), Some("41"));
    assert_eq!(pins.number_of("DN1"), Some("42"));
    assert_eq!(pins.number_of("SP1"), Some("47"));
    assert_eq!(pins.number_of("SN1"), Some("51"));
    assert_eq!(pins.numbers_of("NC"), vec!["3", "6"]);
    assert_eq!(pins.name_of("1"), Some("GN1"));
    assert_eq!(pins.name_of("3"), Some("NC"));
    assert_eq!(pins.name_of("55"), Some("GP1"));
}

#[test]
fn handles_reversed_number_before_name_escaped_quotes_and_alternates() {
    let sym = r#"(kicad_symbol_lib (version 20241209) (generator "kicad_symbol_editor")
  (symbol "PART"
    (symbol "PART_1_1"
      (pin input line (at 0 0 0) (length 2.54)
        (number "A1" (effects (font (size 1.27 1.27))))
        (name "SIG\"0" (effects (font (size 1.27 1.27))))
        (alternate "ALT_FN" bidirectional line)
      )
      (pin passive line (at 0 -2.54 0) (length 2.54)
        (name "~")
        (number 2)
      )
    )
  )
)"#;
    let pins = parse_symbol_pinmap(sym).expect("must parse number-before-name and escapes");
    assert_eq!(pins.len(), 2);
    assert_eq!(pins.number_of("SIG\"0"), Some("A1"));
    assert_eq!(pins.name_of("A1"), Some("SIG\"0"));
    assert_eq!(pins.name_of("2"), Some("~"));
    assert_eq!(pins.number_of("ALT_FN"), None);
}
