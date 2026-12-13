//! Fuzz `kopt::power::raster::Dump::parse`, kopt's own JSON reader for the
//! `power_dump` file the KiCad helper writes.
//!
//! Oracle: no panic (malformed input is an error).
#![no_main]
#![forbid(unsafe_code)]

use kopt::power::raster::Dump;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let Ok(text) = core::str::from_utf8(data) else {
        return;
    };
    let _ = Dump::parse(text);
});
