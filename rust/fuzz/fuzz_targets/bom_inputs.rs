//! Fuzz the BOM check's readers in `kopt::power::bom`: the kicadsexpr
//! netlist (`parse_netlist`), the board's footprints (`parse_board`) and
//! the offline class table CSV (`parse_table`).
//!
//! Oracles: no panic; every part read has a non-empty reference; board
//! parts have a side.
#![no_main]
#![forbid(unsafe_code)]

use kopt::power::bom::{parse_board, parse_netlist, parse_table};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let Some((&selector, rest)) = data.split_first() else {
        return;
    };
    let Ok(text) = core::str::from_utf8(rest) else {
        return;
    };
    match selector % 3 {
        0 => {
            if let Ok(parts) = parse_netlist(text, "LCSC") {
                assert!(parts.iter().all(|p| !p.reference.is_empty()));
            }
        }
        1 => {
            if let Ok(parts) = parse_board(text, "LCSC") {
                assert!(parts
                    .iter()
                    .all(|p| !p.reference.is_empty() && p.side.is_some()));
            }
        }
        _ => {
            if let Ok(table) = parse_table(text) {
                assert!(table.rows.keys().all(|k| !k.is_empty()));
            }
        }
    }
});
