//! Length / skew (Phase 3): rule groups over the shared length model (`crate::length`), the `length` check of
//! `kopt check`, the accordion / trombone tuner of `kopt tune`, and its shortening half (`shorten`: re-route the
//! over-long members, `kopt tune --shorten`).
pub mod check;
pub mod rules;
pub mod shorten;
pub mod tuner;

use std::path::{Path, PathBuf};

use crate::config::{Config, LengthCfg};
use crate::kicad::Kicad;
use crate::model::Model;

/// The rule set of a run: `--rules FILE` (already put into `[check.length] rules`), else the config's `[length]`.
/// A relative `rules` path is relative to the config file's directory (else the current directory).
pub fn rule_set(cfg: &Config) -> anyhow::Result<(LengthCfg, Option<PathBuf>)> {
    match &cfg.check.length.rules {
        Some(r) => {
            let p = Path::new(r);
            let p = if p.is_relative() {
                cfg.path.as_deref().and_then(|c| Path::new(c).parent()).map(|d| d.join(p)).filter(|q| q.exists()).unwrap_or_else(|| p.to_path_buf())
            } else {
                p.to_path_buf()
            };
            Ok((LengthCfg::load_pack(&p)?, Some(p)))
        }
        None => {
            anyhow::ensure!(!cfg.length.group.is_empty(), "no length rules: give --rules FILE.toml (e.g. rules/ddr3-imx6.toml) or a [[length.group]] in kopt.toml");
            Ok((cfg.length.clone(), None))
        }
    }
}

/// The board model of a (staged) board through the KiCad helper's extract.
pub fn extract(k: &Kicad, board: &Path, out: &Path) -> anyhow::Result<Model> {
    k.helper()?.extract(board, out)?;
    Model::load(out)
}
