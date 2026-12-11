//! kopt: KiCad PCB autorouter. The engine (geometry, rules, exact obstacle model, the router zoo and its presets,
//! explode-route-compact placement), the `kopt` CLI (`cli`), the board checks (`check`) and the KiCad bridge
//! (`kicad`: kicad-cli for DRC / refill / parity, the embedded pcbnew helper for extract / apply).
pub mod check;
pub mod cli;
pub mod config;
pub mod explode;
pub mod place;
pub mod placement;
pub mod power;
pub mod geom;
pub mod kicad;
pub mod length;
pub mod model;
pub mod obstacles;
pub mod rank;
pub mod route;
pub mod rules;
pub mod runner;
pub mod sexpr;
pub mod sweep;
pub mod telemetry;
pub mod tune;
pub mod zoo;
