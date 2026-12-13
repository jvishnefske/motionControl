//! Fuzz `sdcard::reader::LineReader` the way the SD-card print path uses it:
//! chunked bytes in, complete lines out, each line handed to the G-code parser.
//!
//! Oracles:
//! - split invariance: feeding the file in arbitrary chunks yields exactly the
//!   lines that feeding it in one piece does;
//! - every delivered line is non-empty, at most 256 bytes and free of line
//!   terminators.
#![no_main]
#![forbid(unsafe_code)]

use arbitrary::Arbitrary;
use libfuzzer_sys::fuzz_target;
use sdcard::reader::LineReader;

#[derive(Debug, Arbitrary)]
struct Input {
    /// Chunk lengths used to split `file`; cycled, a zero means one byte.
    splits: Vec<u8>,
    file: Vec<u8>,
}

fn read_all(file: &[u8], splits: &[u8]) -> Vec<String> {
    let mut reader = LineReader::new();
    let mut lines = Vec::new();
    let mut rest = file;
    let mut i = 0;
    while !rest.is_empty() {
        let want = if splits.is_empty() {
            rest.len()
        } else {
            usize::from(splits[i % splits.len()]).max(1)
        };
        let (chunk, tail) = rest.split_at(want.min(rest.len()));
        reader.feed(chunk, |line| lines.push(line.to_owned()));
        rest = tail;
        i += 1;
    }
    reader.flush(|line| lines.push(line.to_owned()));
    lines
}

fuzz_target!(|input: Input| {
    let whole = read_all(&input.file, &[]);
    let chunked = read_all(&input.file, &input.splits);
    assert_eq!(whole, chunked, "chunking changed the lines read");

    for line in &whole {
        assert!(!line.is_empty());
        assert!(line.len() <= 256, "line longer than the reader's buffer");
        assert!(!line.contains(['\n', '\r']));
        let _ = gcode_parser::parse_line(line);
    }
});
