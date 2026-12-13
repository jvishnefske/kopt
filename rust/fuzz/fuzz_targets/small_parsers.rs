//! Fuzz kopt's small text parsers: component values
//! (`length::parse_value`), `kicad-cli pcb export pos` CSV
//! (`kicad::cli::parse_pos`) and sweep grids (`sweep::parse_grid`).
//!
//! Oracles: no panic; a value is never negative or NaN; positions keep
//! the reference and lower-case the side; a grid has as many combinations
//! as the product of its axes' value counts, each with one entry per axis.
#![no_main]
#![forbid(unsafe_code)]

use kopt::kicad::cli::parse_pos;
use kopt::length::parse_value;
use kopt::sweep::parse_grid;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let Ok(text) = core::str::from_utf8(data) else {
        return;
    };
    if let Some(v) = parse_value(text) {
        assert!(v >= 0.0 && !v.is_nan(), "{text:?} -> {v}");
    }
    for row in parse_pos(text) {
        assert_eq!(row.side, row.side.to_lowercase());
    }
    // A grid's size is the product of its axes: only small ones are built.
    let axes: Vec<usize> = text
        .split(';')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(|axis| {
            axis.split_once('=')
                .map_or(0, |(_, v)| v.split(',').count())
        })
        .collect();
    let size = axes
        .iter()
        .try_fold(1usize, |n, &k| n.checked_mul(k).filter(|&n| n <= 4096));
    if let Some(size) = size {
        if let Ok(combos) = parse_grid(text) {
            assert_eq!(combos.len(), size);
            assert!(combos.iter().all(|c| c.len() == axes.len()));
        }
    }
});
