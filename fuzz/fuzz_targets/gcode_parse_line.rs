//! Fuzz `gcode_parser::parse_line` with arbitrary text.
//!
//! Oracles beyond "never panics":
//! - command letters and parameter letters are case-insensitive, so the line
//!   and its ASCII-uppercased form must parse to the same command;
//! - everything after `;` is a comment, so appending one must not change the
//!   result.
#![no_main]
#![forbid(unsafe_code)]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let Ok(line) = core::str::from_utf8(data) else {
        return;
    };

    let parsed = format!("{:?}", gcode_parser::parse_line(line));

    if !line.contains(';') {
        let upper = line.to_ascii_uppercase();
        assert_eq!(
            parsed,
            format!("{:?}", gcode_parser::parse_line(&upper)),
            "case changed the parse of {line:?}"
        );
    }

    let commented = format!("{line};X1 G1 M112");
    assert_eq!(
        parsed,
        format!("{:?}", gcode_parser::parse_line(&commented)),
        "a trailing comment changed the parse of {line:?}"
    );
});
