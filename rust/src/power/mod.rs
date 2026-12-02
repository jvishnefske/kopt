//! Power rails (P3b / P4): IPC-2221 sizing ([`ipc`]), the copper neck analysis behind `kopt check power`
//! ([`raster`], [`neck`], [`viaflow`], [`check`]), the BOM check ([`bom`]) and the board edits of `kopt power`
//! (`rules`, `widen`, `strips`, `pour`).
pub mod bom;
pub mod check;
pub mod edit;
pub mod ipc;
pub mod neck;
pub mod pour;
pub mod raster;
pub mod rules;
pub mod strips;
pub mod viaflow;
pub mod widen;
