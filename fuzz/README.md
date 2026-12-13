# Fuzzing

libFuzzer targets (via [cargo-fuzz](https://github.com/rust-fuzz/cargo-fuzz)) for the
code that reads untrusted G-code: files on the SD card and lines from the console.

| Target | Entry point | Oracles |
| --- | --- | --- |
| `gcode_parse_line` | `gcode_parser::parse_line` | no panic; ASCII case does not change the parse; a trailing `;` comment does not change the parse |
| `dispatch_plan` | `dispatcher::dispatch_line` feeding `motion_planner::MotionPlanner` the way `firmware/src/main.rs` does | no panic, integer overflow included (fuzz builds keep debug assertions) |
| `sdcard_line_reader` | `sdcard::reader::LineReader::feed`/`flush`, each line into `parse_line` | split invariance (any chunking yields the same lines); lines are non-empty, at most 256 bytes, no `\r`/`\n` |

`fuzz/` is its own Cargo workspace on nightly (`fuzz/rust-toolchain.toml`); the firmware
workspace stays on stable. `.cargo/config.toml` defaults to the thumbv7em firmware target,
so always pass the host target.

## Run locally

```bash
rustup toolchain install nightly --profile minimal
cargo install cargo-fuzz --locked
cd fuzz
cargo fuzz run --target x86_64-unknown-linux-gnu gcode_parse_line -- -max_total_time=60 -dict=gcode.dict
```

Swap in `dispatch_plan` or `sdcard_line_reader` for the other targets. A crash is written
to `fuzz/artifacts/<target>/`; reproduce it with
`cargo fuzz run --target x86_64-unknown-linux-gnu <target> fuzz/artifacts/<target>/<file>`,
fix the library code, and add the input as a unit test next to the code it broke.

## Corpus

`corpus/<target>/seed-*` are checked-in seeds taken from the repo's tests and
`firmware/src/main.rs`'s default config. Everything else the fuzzer adds is ignored by git.

## CI

`.github/workflows/fuzz.yml` runs every target for 60 s on pull requests and pushes to
`main`, for 10 minutes daily (with corpus minimization), and on demand
(`workflow_dispatch`, seconds per target as input). The corpus is kept in the Actions
cache so scheduled runs build on each other; crashes are uploaded as the
`fuzz-artifacts-<target>` artifact.
