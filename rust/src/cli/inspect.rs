//! `kopt inspect BOARD`: what kopt sees (port of `kopt/cli.py cmd_inspect` on the Rust model).
use clap::Args;
use serde_json::{json, Value};
use std::path::PathBuf;

use super::common::{kicad, load_config, say, write_json};
use super::Global;
use crate::config::Config;
use crate::kicad::project::{resolve_board, stage, Work};
use crate::kicad::Kicad;
use crate::model::Model;
use crate::zoo::{derive, ir, presets, score, Board, Budget, Ctx};

#[derive(Args, Debug)]
pub struct InspectArgs {
    /// the board (.kicad_pcb / .kicad_pro / directory); or a model JSON with --model
    pub board: Option<PathBuf>,
    /// read this model JSON instead of extracting the board (no KiCad needed)
    #[arg(long)]
    pub model: Option<PathBuf>,
    /// also write the extracted model JSON here
    #[arg(long)]
    pub model_out: Option<PathBuf>,
    /// where kicad-cli and KiCad's Python were found (and their versions)
    #[arg(long)]
    pub tools: bool,
}

/// Extract `board` into a model with the helper (staged copy).
pub fn extract(k: &Kicad, board: &std::path::Path) -> anyhow::Result<Model> {
    let w = Work::new(None, false)?;
    let stem = board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "board".into());
    let s = stage(board, None, &w.path("in"), &stem, false)?;
    let p = w.path("model.json");
    k.helper()?.extract(&s, &p)?;
    Model::load(&p)
}

pub fn tools(k: &Kicad) -> Value {
    let cli = k.cli().map(|c| json!({"path": c.path, "source": c.source})).unwrap_or_else(|e| json!({"error": format!("{e:#}")}));
    let ver = k.version().unwrap_or_default();
    let py = match k.helper() {
        Ok(h) => json!({"python": h.python.python, "source": h.python.source, "helper_dir": h.dir, "version": h.version().unwrap_or_else(|e| json!({"error": format!("{e:#}")}))}),
        Err(e) => json!({"error": format!("{e:#}")}),
    };
    json!({"kicad_cli": cli, "kicad_cli_version": ver, "kicad_python": py})
}

/// The summary of a model.
pub fn summary(m: &Model, cfg: &Config) -> Value {
    let b = Board::new(m.clone());
    let ctx = Ctx::new(cfg.clone(), 0, Budget::unlimited());
    let rules = ctx.rules(&b);
    let s = score::fast(&b, &ctx);
    let pads = presets::pads(&b);
    let regions = ir::regions::derive(m, &rules, &ir::regions::params_of(&cfg.rules));
    let kinds = derive::net_kinds(m);
    let mut kc: std::collections::BTreeMap<String, usize> = Default::default();
    for k in kinds.values() {
        *kc.entry(format!("{k:?}")).or_insert(0) += 1;
    }
    json!({
        "board": m.board, "kicad": m.kicad,
        "layers": m.layers.iter().map(|l| l.name.clone()).collect::<Vec<_>>(),
        "routing_layers": derive::routing_layers(m), "plane_layers": derive::plane_layers(m),
        "footprints": m.footprints.len(), "pads": pads,
        "bottom_footprints": m.footprints.iter().filter(|f| f.side == "B").map(|f| f.reference.clone()).collect::<Vec<_>>(),
        "nets": m.nets.len(), "signal_nets": derive::signal_nets(m).len(), "zone_nets": m.zone_nets(), "net_kinds": kc,
        "tracks": m.tracks.len(), "vias": m.vias.len(), "zones": m.zones.len(),
        "netclasses": m.netclasses.keys().collect::<Vec<_>>(), "dru_rules": m.dru.len(), "board_rules": m.rules,
        "config_regions": cfg.rules.region.len(),
        "derived_regions": regions.packages.iter().map(|d| json!({"ref": d.reference, "kind": format!("{:?}", d.kind), "pads": d.pads, "width": d.width})).collect::<Vec<_>>(),
        "preset_best": super::route::picked_entry("best", pads),
        "budget_size": crate::zoo::arena::BudgetSpec::Size.units_of(&b),
        "score": {"unrouted": s.unrouted, "signal_unrouted": s.signal_unrouted, "zone_unrouted": s.zone_unrouted, "vias": s.vias, "illegal": s.illegal},
    })
}

pub fn run(g: &Global, a: InspectArgs) -> anyhow::Result<i32> {
    let board = a.board.as_deref().map(resolve_board).transpose()?;
    let cfg = load_config(g, board.as_deref())?;
    let k = kicad(g, &cfg);
    let mut out = json!({});
    if a.tools {
        out["tools"] = tools(&k);
    }
    let m = match (&a.model, &board) {
        (Some(p), _) => Some(Model::load(p)?),
        (None, Some(b)) => {
            say(g, format!("extract {}", b.display()));
            Some(extract(&k, b)?)
        }
        (None, None) if a.tools => None,
        _ => anyhow::bail!("kopt inspect BOARD (or --model M.json, or --tools)"),
    };
    if let Some(m) = &m {
        if let Some(p) = &a.model_out {
            write_json(p, m)?;
        }
        out["model"] = summary(m, &cfg);
        out["config"] = json!(cfg.path);
    }
    println!("{}", serde_json::to_string_pretty(&out)?);
    Ok(0)
}
