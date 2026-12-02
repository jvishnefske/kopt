//! `kopt config`: `--schema` (JSON Schema of kopt.toml), `show` (effective config), `check [FILE]`.
use clap::{Args, Subcommand};
use std::path::PathBuf;

use super::common::load_config;
use super::Global;
use crate::config::Config;

#[derive(Args, Debug)]
pub struct ConfigArgs {
    /// print the JSON Schema of kopt.toml
    #[arg(long)]
    pub schema: bool,
    #[command(subcommand)]
    pub cmd: Option<ConfigCmd>,
}

#[derive(Subcommand, Debug)]
pub enum ConfigCmd {
    /// the effective config (defaults filled in) as TOML (or JSON with --json)
    Show {
        /// find kopt.toml next to this board
        board: Option<PathBuf>,
    },
    /// validate a file (unknown keys, patterns, enumerated values); exit 1 when invalid
    Check { file: PathBuf },
}

pub fn run(g: &Global, a: ConfigArgs) -> anyhow::Result<i32> {
    if a.schema {
        println!("{}", serde_json::to_string_pretty(&Config::schema())?);
        return Ok(0);
    }
    match a.cmd {
        Some(ConfigCmd::Show { board }) => {
            let c = load_config(g, board.as_deref())?;
            if g.json {
                println!("{}", serde_json::to_string_pretty(&c)?);
            } else {
                println!("# {}\n{}", c.path.as_deref().unwrap_or("defaults (no kopt.toml)"), toml::to_string_pretty(&c)?);
            }
            Ok(0)
        }
        Some(ConfigCmd::Check { file }) => match Config::load(Some(&file)).and_then(|mut c| c.validate().map(|_| c)) {
            Ok(_) => {
                println!("{}: ok", file.display());
                Ok(0)
            }
            Err(e) => {
                println!("{}: {e:#}", file.display());
                Ok(1)
            }
        },
        None => anyhow::bail!("kopt config --schema | show [BOARD] | check FILE"),
    }
}
