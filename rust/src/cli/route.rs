//! `kopt route BOARD`: the zoo path of `scripts/zoo_truth.py` as one command.
//!
//! 1. stage the input (board + `.kicad_pro` + `.kicad_dru`, E68) in a work directory; the input is never written
//!    unless `--in-place`;
//! 2. extract the model with pcbnew (`kopt-kicad extract`, zones refilled in memory);
//! 3. run the preset in-process (`arena::run_one`: the guarded zoo run, `zoo run --algo <preset>` bit for bit);
//! 4. optional `--nets RE` scope: copper changes on other nets are reverted, then the legality guard drops what
//!    that makes illegal;
//! 5. write-back edits (`zoo::writeback`, self-check must be all zero);
//! 6. apply them with pcbnew on a staged copy (`kopt-kicad apply`: teardrops + `rs_bridge.apply_edits`);
//! 7. refill with KiCad itself (`kicad-cli pcb drc --refill-zones --save-board`; E56);
//! 8. gate against the staged input: KiCad DRC (no new violation signature) and KiCad unrouted (<= the input's);
//! 9. on pass: `--out` (a new file; the input's project files are copied next to it when missing) or `--in-place`
//!    (backup `X.kicad_pcb.kopt-<ts>.bak`, atomic replace). A KiCad lock (`~X.kicad_pcb.lck`) on the target refuses
//!    the write unless `--force` (E43).
//!
//! `--no-apply --emit-edits E.json` stops after step 5 (the KiCad plugin applies the edits through the IPC API).
use clap::Args;
use serde_json::{json, Value};
use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::Arc;

use super::common::{kicad, load_config, parse_duration, say, write_json};
use super::Global;
use crate::check::{self, Ctx, Limits, Status};
use crate::config::{net_match, rx};
use super::apply::{resolve_target, write_out};
use crate::kicad::project::{resolve_board, stage, Work};
use crate::model::Model;
use crate::zoo::arena::{self, BudgetSpec, RunCfg};
use crate::zoo::guard::NeverWorse;
use crate::zoo::presets;
use crate::zoo::registry::{registry, Entry};
use crate::zoo::stages::part_band::PartBand;
use crate::zoo::stages::place_opt::PlaceOpt;
use crate::zoo::stages::post_opt::PostOpt;
use crate::zoo::stages::bus::BusFlow;
use crate::zoo::stages::spread::Spread;
use crate::zoo::{Kind, Pipeline, Stage};
use crate::zoo::{Board, Budget, IrCache};

#[derive(Args, Debug, Clone)]
pub struct RouteArgs {
    /// the board (.kicad_pcb, .kicad_pro or project directory)
    pub board: PathBuf,
    /// best | fast | classic (or any registered zoo entry); default [route] preset, else best
    #[arg(long)]
    pub preset: Option<String>,
    /// work units: size (by pads x copper layers; default), auto (by pads) or a number such as 2e8
    #[arg(long)]
    pub budget: Option<String>,
    /// wall-clock deadline (90, 60s, 2m); without it the budget alone ends the run (reproducible)
    #[arg(long, value_parser = parse_duration)]
    pub time: Option<f64>,
    /// write back only changes on nets matching this (anchored regex, @file)
    #[arg(long)]
    pub nets: Option<String>,
    /// copper layers the router may route on, comma separated (default [route] layers, else the derived routing layers)
    #[arg(long, value_delimiter = ',')]
    pub layers: Option<Vec<String>>,
    #[arg(long)]
    pub seed: Option<u64>,
    /// write the routed board here (never the input)
    #[arg(long, conflicts_with = "in_place")]
    pub out: Option<PathBuf>,
    /// replace the input board (a backup is kept)
    #[arg(long)]
    pub in_place: bool,
    /// write even when KiCad holds a lock on the target, and even when the gate fails
    #[arg(long)]
    pub force: bool,
    /// also write the write-back edits JSON here
    #[arg(long)]
    pub emit_edits: Option<PathBuf>,
    /// stop after the write-back edits (no board is written; with --emit-edits)
    #[arg(long)]
    pub no_apply: bool,
    /// skip the KiCad gate (DRC / unrouted)
    #[arg(long)]
    pub no_gate: bool,
    /// never-worse guard: soft | strict | off (default [route] never_worse, else soft)
    #[arg(long)]
    pub never_worse: Option<String>,
    /// rounds of DRC repair: nets with new DRC violations go back to their input copper, then the gate runs again
    #[arg(long, default_value_t = 5)]
    pub repair: usize,
    /// work directory (kept); default a temp dir removed on success
    #[arg(long)]
    pub work: Option<PathBuf>,
    #[arg(long)]
    pub keep_work: bool,
    /// spread movable footprints apart before routing (`spread-place`; options in [spread]; default [route] spread)
    #[arg(long)]
    pub spread: bool,
    /// rubber-band the new tracks after routing (`rubber-band`: taut any-angle string pulling, clearances kept;
    /// default [route] rubber_band)
    #[arg(long)]
    pub rubber_band: bool,
    /// optimise the placement before routing (`place-opt`: extra-space pre-optimisation, critical loops; options in
    /// [place] / [loops]; default [route] place)
    #[arg(long)]
    pub place: bool,
    /// after routing, rubber-band the components too (`rubber-band-parts`: movable parts slide to shorten their new
    /// tracks and critical loops, the tracks follow; then the tracks again; implies --rubber-band; default [route]
    /// rubber_band_parts)
    #[arg(long)]
    pub rubber_band_parts: bool,
    /// route the `[[bus]]` nets with their topology first (`bus-topology`: fly-by daisy chains, point-to-point lanes,
    /// per-bus layers and stub limit), then the preset on the rest; the bus nets keep the bus route (`--preset
    /// noop`: the buses only; default [route] bus)
    #[arg(long)]
    pub bus: bool,
}

/// Budget weight of `spread-place` against the router's 95 when `--spread` wraps a preset.
pub const SPREAD_SHARE: u64 = 5;
/// Budget weight of `place-opt` when `--place` wraps a preset (the router gets the rest of 100).
pub const PLACE_SHARE: u64 = 10;
/// What the router leaves `rubber-band` when `--rubber-band` wraps a preset, in `cost_units` of its board.
pub const RUBBER_BAND_FUND: u64 = 12;
/// What the steps before leave `rubber-band-parts`, in `cost_units` of its board (its obstacle build, the legality
/// guard and two fast scores take about 6 of them per attempt; the slides the rest).
pub const PART_BAND_FUND: u64 = 64;
/// Percent of the router's budget that `bus-topology` takes when `--bus` wraps a preset.
pub const BUS_SHARE: u64 = 50;

/// What `kopt route` wraps around the preset.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flow {
    pub spread: bool,
    pub place: bool,
    pub rubber_band: bool,
    pub rubber_band_parts: bool,
    /// millimetres of `[place] max_move` that `place-opt` leaves to `rubber-band-parts` when both run
    pub leave: f64,
    /// `bus-topology` before the preset, bus nets kept (`--bus`)
    pub bus: bool,
}

impl Flow {
    /// The flow of the flags (or `[route]` keys). With both `place` and `rubber_band_parts`, the part rubber band
    /// gets `[place] band_max_move`, at most half of `[place] max_move`, and `place-opt` the rest: together they
    /// stay within `max_move`.
    pub fn new(cfg: &crate::config::Config, a: &RouteArgs) -> anyhow::Result<Flow> {
        let r = &cfg.route;
        let parts = a.rubber_band_parts || r.rubber_band_parts;
        let place = a.place || r.place;
        let p = crate::placement::PlaceParams::new(cfg)?;
        let leave = if place && parts { p.band_max_move.min(p.max_move / 2.0) } else { 0.0 };
        let bus = a.bus || r.bus;
        anyhow::ensure!(!bus || !cfg.bus.buses().is_empty(), "--bus (or [route] bus) needs [[bus]] entries in kopt.toml");
        Ok(Flow { spread: a.spread || r.spread, place, rubber_band: a.rubber_band || r.rubber_band || parts, rubber_band_parts: parts, leave, bus })
    }

    pub fn any(&self) -> bool {
        self.spread || self.place || self.rubber_band || self.rubber_band_parts || self.bus
    }

    /// footprints may move
    pub fn moves_parts(&self) -> bool {
        self.spread || self.place || self.rubber_band_parts
    }

    fn before(&self) -> String {
        format!("{}{}{}", if self.spread { "spread-place+" } else { "" }, if self.place { "place-opt+" } else { "" }, if self.bus { "bus-topology+" } else { "" })
    }

    fn after(&self) -> String {
        format!("{}{}", if self.rubber_band { "+rubber-band" } else { "" }, if self.rubber_band_parts { "+rubber-band-parts+rubber-band" } else { "" })
    }
}

/// `entry` alone, or wrapped as `spread-place` -> entry (its own seed) -> `rubber-band` (funded) when asked.
pub fn wrap_placement(entry: &Entry, spread: bool, rubber_band: bool) -> Entry {
    wrap_flow(entry, &Flow { spread, rubber_band, ..Default::default() })
}

/// `entry` alone, or wrapped as `spread-place` -> `place-opt` -> entry (its own seed) -> `rubber-band` ->
/// `rubber-band-parts` -> `rubber-band` (the three closing steps funded), each only when asked.
pub fn wrap_flow(entry: &Entry, f: &Flow) -> Entry {
    if !f.any() {
        return entry.clone();
    }
    let name = format!("{}{}{}", f.before(), entry.name, f.after());
    let mut p = Pipeline::new(&name, Kind::Route);
    let mut left = 100;
    if f.spread {
        p = p.then(Spread::default(), SPREAD_SHARE);
        left -= SPREAD_SHARE;
    }
    if f.place {
        p = p.then(PlaceOpt { name: "place-opt".into(), leave: f.leave }, PLACE_SHARE);
        left -= PLACE_SHARE;
    }
    let router: Arc<dyn Stage> = if f.bus { Arc::new(BusFlow { name: format!("bus-topology+{}", entry.name), inner: entry.stage.clone(), share: BUS_SHARE }) } else { entry.stage.clone() };
    p = p.then_same_seed(router, left);
    if f.rubber_band {
        p = p.then_funded(Arc::new(PostOpt::rubber_band()), RUBBER_BAND_FUND);
    }
    if f.rubber_band_parts {
        let limit = f.place.then_some(f.leave);
        p = p.then_funded(Arc::new(PartBand { name: "rubber-band-parts".into(), limit }), PART_BAND_FUND);
        p = p.then_funded(Arc::new(PostOpt::rubber_band()), RUBBER_BAND_FUND);
    }
    Entry { name, kind: Kind::Route, algo: entry.algo, about: format!("{} with placement / rubber band stages", entry.about), source: entry.source.clone(), stage: Arc::new(p) }
}

/// The entry a preset runs on a board of `pads` pads (`best`'s size guard).
pub fn picked_entry(preset: &str, pads: usize) -> String {
    match presets::PRESETS.iter().find(|p| p.0 == preset) {
        Some(("best", _)) if pads > presets::BEST_MAX_PADS => presets::BEST_LARGE.into(),
        Some((_, e)) => e.to_string(),
        None => preset.to_string(),
    }
}

/// `--nets` scope: the output's copper on matching nets, the input's on every other net (teardrops likewise).
pub fn scope_nets(input: &Model, output: &Model, re: &regex::Regex) -> Model {
    merge_nets(input, output, &|n: &str| net_match(re, n))
}

/// The output's copper on nets where `take(net)`, the input's on every other net (teardrops likewise).
pub fn merge_nets(input: &Model, output: &Model, take: &dyn Fn(&str) -> bool) -> Model {
    let m = take;
    let mut r = input.clone();
    r.tracks = input.tracks.iter().filter(|t| !m(&t.net)).chain(output.tracks.iter().filter(|t| m(&t.net))).cloned().collect();
    r.vias = input.vias.iter().filter(|v| !m(&v.net)).chain(output.vias.iter().filter(|v| m(&v.net))).cloned().collect();
    r.zones = input.zones.iter().filter(|z| !(z.teardrop && m(&z.net))).chain(output.zones.iter().filter(|z| z.teardrop && m(&z.net))).cloned().collect();
    r
}

fn dist_seg(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
    (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
}

/// A DRC repair spot: drop new copper of `net` (None: of any net) within `r` mm of (x, y).
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Spot {
    pub net: Option<String>,
    pub x: f64,
    pub y: f64,
    pub r: f64,
}

/// Exact spots: a violation item's position is a track's start or a via's centre (2 um).
pub const SPOT_EXACT: f64 = 2e-3;

/// Remove from `m` the tracks and vias that are new against `input` and lie at one of `spots` (a track within `r`
/// of the spot, a via whose centre is). Returns how many.
pub fn drop_new_at(input: &Model, m: &mut Model, spots: &[Spot]) -> usize {
    if spots.is_empty() {
        return 0;
    }
    let (nt, nv) = crate::zoo::stages::prune_stubs2::new_copper(input, m);
    let net_ok = |s: &Spot, n: &str| s.net.as_deref().map(|x| x == n).unwrap_or(true);
    let hit_t = |t: &crate::model::Track| spots.iter().any(|s| net_ok(s, &t.net) && dist_seg((s.x, s.y), t.a, t.b) <= s.r + t.w / 2.0 * (s.net.is_none() as i32 as f64));
    let hit_v = |v: &crate::model::Via| spots.iter().any(|s| net_ok(s, &v.net) && (s.x - v.x).hypot(s.y - v.y) <= s.r + v.d / 2.0 * (s.net.is_none() as i32 as f64));
    let n0 = m.tracks.len() + m.vias.len();
    let mut i = 0;
    m.tracks.retain(|t| {
        let keep = !(nt[i] && hit_t(t));
        i += 1;
        keep
    });
    let mut j = 0;
    m.vias.retain(|v| {
        let keep = !(nv[j] && hit_v(v));
        j += 1;
        keep
    });
    n0 - m.tracks.len() - m.vias.len()
}

/// Net names of DRC violation items (`Track [/PST0] on Top_layer, ...`, `Pad 1 [GND] of U1 ...`).
pub fn violation_nets(new_violations: &Value) -> BTreeSet<String> {
    let mut s = BTreeSet::new();
    for v in new_violations.as_array().into_iter().flatten() {
        for it in v["items"].as_array().into_iter().flatten() {
            let d = it.as_str().unwrap_or("");
            if let (Some(i), Some(j)) = (d.find('['), d.find(']')) {
                if j > i + 1 && !d[i + 1..j].starts_with("<no net>") {
                    s.insert(d[i + 1..j].to_string());
                }
            }
        }
    }
    s
}

fn check_total(v: &Value) -> i64 {
    ["added_tracks", "removed_tracks", "added_vias", "removed_vias", "moved"].iter().map(|k| v[*k].as_i64().unwrap_or(0)).sum()
}

pub fn run(g: &Global, a: RouteArgs) -> anyhow::Result<i32> {
    let t0 = std::time::Instant::now();
    let board = resolve_board(&a.board)?;
    let cfg = load_config(g, Some(&board))?;
    let preset = a.preset.clone().unwrap_or_else(|| cfg.route.preset.clone());
    let budget_s = a.budget.clone().unwrap_or_else(|| cfg.route.budget.clone());
    let wall = a.time.or(cfg.route.wall);
    let seed = a.seed.unwrap_or(cfg.route.seed);
    let nets = a.nets.clone().or_else(|| cfg.route.nets.clone());
    let nw_s = a.never_worse.clone().unwrap_or_else(|| cfg.route.never_worse.clone());
    let never_worse = <NeverWorse as clap::ValueEnum>::from_str(&nw_s, true).map_err(|e| anyhow::anyhow!("--never-worse {nw_s}: {e}"))?;
    let spec = BudgetSpec::parse(&budget_s)?;
    let entry = registry().get(&preset).ok_or_else(|| anyhow::anyhow!("unknown preset {preset:?}: best | fast | classic (or a `kopt zoo list` entry)"))?;
    let flow = Flow::new(&cfg, &a)?;
    // `--nets` keeps the input's footprints: routes to moved pads would be written to the old places
    anyhow::ensure!(!(flow.moves_parts() && nets.is_some()), "--spread / --place / --rubber-band-parts move footprints and do not combine with --nets (or [route] nets)");
    let entry = &wrap_flow(entry, &flow);
    let nets_re = nets.as_deref().map(rx).transpose()?;

    // where the result goes (checked before any work: a lock or a bad target fails fast)
    let target = out_target(&board, a.no_apply, a.in_place, a.out.as_ref(), a.force)?;

    let k = kicad(g, &cfg);
    let work = Work::new(a.work.as_deref(), a.keep_work)?;
    let stem = board.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_else(|| "board".into());
    let staged_in = stage(&board, None, &work.path("in"), &stem, false)?;

    // 2. extract
    say(g, format!("extract {}", board.display()));
    let raw_p = work.path("raw.json");
    k.helper()?.extract(&staged_in, &raw_p)?;
    if let Some(allow) = a.layers.clone().or_else(|| cfg.route.layers.clone()) {
        // `[route] layers` allowlist: the other copper layers are flagged `no_route` in the model itself, so every
        // stage (which all ask `derive::routing_layers`) sees the same layer set
        let mut raw: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&raw_p)?)?;
        crate::zoo::derive::apply_route_layers(&mut raw, &allow)?;
        std::fs::write(&raw_p, serde_json::to_string(&raw)?)?;
        say(g, format!("route: layers {}", allow.join(", ")));
    }
    let b = Board::load(&raw_p)?;
    // the write-back base: the model as extracted (KiCad's own track uuids), not the canonical one (see KicadRaw)
    let kraw = Model::load(&raw_p)?;
    let pads = presets::pads(&b);
    let units = spec.units_of(&b);
    let picked = picked_entry(&preset, pads);

    // 3. zoo run (the arena's guarded run: same record and hash as `kopt zoo run --algo <preset>`)
    let picked = if flow.any() { format!("{}{picked}{}", flow.before().replace('+', " -> "), flow.after().replace('+', " -> ")) } else { picked };
    say(g, format!("route: preset {preset} -> {picked} ({pads} pads), budget {budget_s} = {units} units{}, seed {seed}", wall.map(|w| format!(", wall {w} s")).unwrap_or_default()));
    let rc = RunCfg { cfg: Arc::new(cfg.clone()), budget: units, wall_s: wall, never_worse };
    let ir = Arc::new(IrCache::new());
    let (rec, out_b, _raw) = arena::run_one(entry, &stem, &b, seed, &rc, &ir);
    anyhow::ensure!(!rec.failed, "the {preset} run failed: {:?}", rec.events);
    say(g, format!("route: fast unrouted {} -> {} in {:.1} s", rec.input_score.unrouted, rec.score.unrouted, rec.wall_s));

    let mut rep = json!({"status": "ok", "board": board.display().to_string(), "preset": preset, "entry": picked, "pads": pads,
        "budget": budget_s, "units": units, "used": rec.used, "seed": seed, "wall": wall, "nets": nets,
        "board_in": rec.board_in, "board_out": rec.board_out, "route_s": rec.wall_s, "illegal": rec.score.illegal});
    if flow.place || flow.rubber_band_parts {
        // what the placement stages did: moved parts, critical loops before and after, board usage
        let pr = crate::placement::report(b.model(), out_b.model(), &cfg)?;
        say(g, format!("placement: {} parts moved ({} mm in total, at most {} mm), critical loops {} -> {} mm", pr["moved"], pr["total_mm"], pr["max_mm"], pr["loops"]["before"]["total"]["length_mm"], pr["loops"]["after"]["total"]["length_mm"]));
        rep["place"] = pr;
        rep["place_stages"] = json!(rec.log.iter().filter(|e| e["event"] == json!("place") || e["event"] == json!("band")).collect::<Vec<_>>());
    }
    let d = Deliver { target, in_place: a.in_place, force: a.force, emit_edits: a.emit_edits.clone(), no_apply: a.no_apply, no_gate: a.no_gate, repair: a.repair, revert_only: false };
    let (code, rep) = deliver(g, &d, &cfg, &k, work, &board, &stem, &staged_in, &b, &kraw, out_b.model(), nets_re.as_ref(), seed, rep, t0)?;
    finish(g, rep, code)
}

/// Where a result goes (checked before any work: a lock or a bad target fails fast): None with `no_apply`, the
/// input with `in_place`, else `--out` (a .kicad_pcb that is not the input).
pub fn out_target(board: &std::path::Path, no_apply: bool, in_place: bool, out: Option<&PathBuf>, force: bool) -> anyhow::Result<Option<PathBuf>> {
    if no_apply {
        anyhow::ensure!(!in_place && out.is_none(), "--no-apply writes no board: drop --out / --in-place");
        return Ok(None);
    }
    Ok(Some(resolve_target(board, out.map(|p| p.as_path()), in_place, force, "give --out OUT.kicad_pcb or --in-place (or --no-apply --emit-edits E.json)")?))
}

/// How [`deliver`] writes and gates a candidate.
pub struct Deliver {
    /// where the result goes (None with `no_apply`)
    pub target: Option<PathBuf>,
    pub in_place: bool,
    pub force: bool,
    pub emit_edits: Option<PathBuf>,
    pub no_apply: bool,
    pub no_gate: bool,
    /// rounds of DRC repair
    pub repair: usize,
    /// repair by reverting whole nets only (no spot drops: `kopt tune`, where dropping a piece of a meander opens
    /// the net)
    pub revert_only: bool,
}

/// The write-back base: the board as extracted (KiCad's own track uuids). The canonical model of [`Board`] merges
/// collinear pieces and splits at junctions under content-derived uuids KiCad does not know: a write-back against it
/// cannot rip the KiCad pieces of a merged (or split) track that the candidate replaced (they stay on the board as
/// stale copper, e.g. shortcutting a meander). Both `kopt route` and `kopt tune` pass the extracted model (P5: `kopt
/// route` wrote back against the canonical one until 0.2.0; test `route_writeback_rips_replaced_merged_track`).
pub type KicadRaw<'a> = &'a Model;

/// Steps 4-9 of `kopt route` for any candidate `out` of the input board `b`: `--nets` scope, write-back edits,
/// apply on a staged copy, KiCad refill, gate against the staged input (KiCad DRC new errors, unrouted), DRC
/// repair rounds, then write `--out` / `--in-place`. `kopt tune` delivers its tuned model the same way.
#[allow(clippy::too_many_arguments)]
pub fn deliver(g: &Global, a: &Deliver, cfg: &crate::config::Config, k: &crate::kicad::Kicad, work: Work, board: &std::path::Path, stem: &str, staged_in: &std::path::Path, b: &Board, kicad_raw: KicadRaw, out: &Model, nets_re: Option<&regex::Regex>, seed: u64, mut rep: Value, t0: std::time::Instant) -> anyhow::Result<(i32, Value)> {
    let wb_raw = kicad_raw;
    let target = a.target.clone();
    let input_fast = crate::zoo::score::fast(b, &crate::zoo::Ctx::new(cfg.clone(), seed, Budget::unlimited()));
    // 4.-8.: scope, write-back, apply, refill, gate; on new DRC violations, revert the nets they name to their
    // input copper (legality guard again) and gate once more, at most `--repair` times
    let zctx = crate::zoo::Ctx::new(cfg.clone(), seed, Budget::unlimited());
    let mut reverted: BTreeSet<String> = BTreeSet::new();
    let mut spots: Vec<Spot> = vec![];
    let mut pass = true;
    let mut staged_out = PathBuf::new();
    let gw = work.path("gate");
    std::fs::create_dir_all(&gw)?;
    // acceptance: no new DRC *error* (new warnings, e.g. dangling-track churn, are reported, not gating)
    let mut ctx = Ctx::new(staged_in.to_path_buf(), Some(staged_in.to_path_buf()), cfg, k, gw, Limits { drc_errors_only: true, ..Limits::default() });
    for round in 0..=a.repair {
        let take = |n: &str| nets_re.as_ref().map(|re| net_match(re, n)).unwrap_or(true) && !reverted.contains(n);
        let out_model = if nets_re.is_none() && reverted.is_empty() && spots.is_empty() {
            out.clone()
        } else if a.revert_only {
            // whole nets back to their input copper (as extracted: the write-back base); nothing new to guard
            say(g, format!("repair: {} nets reverted to their input copper", reverted.len()));
            merge_nets(wb_raw, out, &take)
        } else {
            let mut m = merge_nets(b.model(), out, &take);
            let dropped = drop_new_at(b.model(), &mut m, &spots);
            let nb = Board::new(m);
            let (mut legal, ev) = crate::zoo::guard::legality(b, &nb, &zctx.rules(&nb));
            if dropped > 0 || !ev.is_empty() {
                // what the drops and the guard leave dangling (new copper only; the input's copper is never pruned)
                let (nt, nv) = crate::zoo::stages::prune_stubs2::new_copper(b.model(), legal.model());
                legal = crate::zoo::stages::prune_stubs2::prune_board(&legal, &zctx, crate::zoo::stages::prune_stubs2::Scope::Dangling, Some((&nt, &nv)), "repair-prune");
            }
            if !spots.is_empty() || !reverted.is_empty() {
                say(g, format!("repair: dropped {dropped} new tracks / vias at {} violation spots, {} nets reverted ({} legality events)", spots.len(), reverted.len(), ev.len()));
            }
            legal.model().clone()
        };
        let fast = crate::zoo::score::fast(&Board::new(out_model.clone()), &zctx);
        rep["fast"] = json!({"before": input_fast.unrouted, "after": fast.unrouted, "vias": fast.vias});
        rep["unrouted"] = json!({"before": input_fast.unrouted, "after": fast.unrouted, "source": "fast"});
        if round > 0 {
            say(g, format!("repair round {round}: fast unrouted {}", fast.unrouted));
        }

        // 5. write-back
        let (ed, tds) = crate::zoo::writeback::writeback(wb_raw, &out_model);
        let chk = crate::zoo::writeback::check(wb_raw, &out_model, &ed);
        let mut ev = serde_json::to_value(&ed)?;
        ev["rip_teardrops"] = json!(tds);
        let edits_p = work.path("edits.json");
        write_json(&edits_p, &ev)?;
        if let Some(p) = &a.emit_edits {
            write_json(p, &ev)?;
        }
        let segs: usize = ed.routes.values().map(|x| x.segs.len()).sum();
        let vias: usize = ed.routes.values().map(|x| x.vias.len()).sum();
        anyhow::ensure!(check_total(&chk) == 0, "write-back self-check failed: {chk}");
        rep["writeback"] = json!({"rip_uuids": ed.rip_uuids.len(), "segs": segs, "vias": vias, "moves": ed.moves.len(), "rip_teardrops": tds.len(), "check": check_total(&chk)});
        rep["edits"] = json!(a.emit_edits.as_ref().map(|p| p.display().to_string()).unwrap_or_else(|| edits_p.display().to_string()));
        if a.no_apply {
            rep["wall_s"] = json!(t0.elapsed().as_secs_f64());
            return Ok((0, rep));
        }

        // 6. apply, 7. refill (a fresh staged copy each round)
        say(g, format!("apply {segs} segments, {vias} vias, {} rips", ed.rip_uuids.len()));
        staged_out = stage(board, None, &work.path(&format!("out{round}")), stem, false)?;
        rep["applied"] = k.helper()?.apply(&staged_out, &edits_p, &staged_out)?;
        say(g, "refill (kicad-cli)");
        k.refill(&staged_out, &work.path(&format!("refill{round}.drc.json")))?;

        // 8. gate (the input's DRC / unrouted are computed once and kept across rounds)
        if a.no_gate {
            break;
        }
        say(g, "gate: KiCad DRC + unrouted against the input");
        ctx.reset_board(staged_out.clone());
        let o = check::run(&ctx, &check::select(&["drc".into(), "unrouted".into()])?, &staged_out, Some(staged_in));
        let mut new_spots: Vec<Vec<(String, f64, f64)>> = vec![];
        let round_model = out_model.clone();
        let mut drc_nets: BTreeSet<String> = BTreeSet::new();
        for c in &o.checks {
            if c.name == "unrouted" {
                rep["unrouted"] = json!({"before": c.metrics["base"], "after": c.metrics["unrouted"], "source": c.metrics["source"]});
            }
            if c.name == "drc" {
                rep["drc"] = c.metrics.clone();
                if c.status == Status::Fail {
                    drc_nets = violation_nets(&c.details["new_violations"]);
                    if let (Ok(r0), Ok(r1)) = (ctx.drc(crate::check::Which::Base), ctx.drc(crate::check::Which::Board)) {
                        let mut allow = cfg.check.drc.ignore_types.clone();
                        allow.extend(cfg.gate.allow_drc_types.iter().cloned());
                        new_spots = crate::kicad::drc::new_items(&r0, &r1, &allow).iter().filter(|v| v.severity == "error").map(|v| v.items.iter().filter_map(crate::kicad::drc::item_net_pos).collect()).collect();
                    }
                }
            }
        }
        pass = o.checks.iter().all(|c| c.status == Status::Pass);
        rep["gate"] = serde_json::to_value(&o.checks)?;
        rep["gate_pass"] = json!(pass);
        // only nets the route changed can be reverted
        let ripped = |u: &Option<String>| u.as_ref().map(|u| ed.rip_uuids.contains(u)).unwrap_or(false);
        let changed: BTreeSet<String> = ed.routes.keys().cloned()
            .chain(wb_raw.tracks.iter().filter(|t| ripped(&t.uuid)).map(|t| t.net.clone()))
            .chain(wb_raw.vias.iter().filter(|v| ripped(&v.uuid)).map(|v| v.net.clone()))
            .collect();
        if pass || round == a.repair {
            break;
        }
        // surgical first: the new copper at the violation spots; whole nets only when a round left nothing to drop
        // there (never a zone net: reverting a plane net undoes most of a route)
        // a spot on new copper of its own net drops that copper; otherwise (a starved thermal, a crowded pad) new
        // copper of any net around it goes, 0.5 mm, then 1 and 2 mm while the violation stays (a large pad)
        let mut grew = 0;
        if a.revert_only {
            new_spots.clear();
        }
        for items in new_spots {
            // the items of this violation that lie on new copper of their own net: drop just those
            let exact: Vec<Spot> = items.iter().map(|(n, x, y)| Spot { net: Some(n.clone()), x: *x, y: *y, r: SPOT_EXACT })
                .filter(|sp| sp.net.as_ref().map(|n| changed.contains(n)).unwrap_or(false) && drop_new_at(b.model(), &mut round_model.clone(), std::slice::from_ref(sp)) > 0)
                .collect();
            if !exact.is_empty() {
                for sp in exact {
                    if !spots.contains(&sp) {
                        spots.push(sp);
                        grew += 1;
                    }
                }
                continue;
            }
            // none (a starved thermal, a crowded pad): new copper of any net around the items
            for (_, x, y) in items {
                let same = |q: &Spot| q.net.is_none() && (q.x - x).abs() < 1e-6 && (q.y - y).abs() < 1e-6;
                match spots.iter_mut().find(|q| same(q)) {
                    Some(q) if q.r < 2.0 => {
                        q.r *= 2.0;
                        grew += 1;
                    }
                    Some(_) => {}
                    None => {
                        spots.push(Spot { net: None, x, y, r: 0.5 });
                        grew += 1;
                    }
                }
            }
        }
        if grew > 0 {
            say(g, format!("repair {}: {grew} new / widened DRC violation spots", round + 1));
            continue;
        }
        let zone_nets = b.model().zone_nets();
        let fresh: Vec<String> = drc_nets.into_iter().filter(|n| changed.contains(n) && !reverted.contains(n) && !zone_nets.contains(n)).collect();
        if fresh.is_empty() {
            break;
        }
        say(g, format!("repair {}: reverting {} nets with new DRC violations: {}", round + 1, fresh.len(), fresh.join(", ")));
        reverted.extend(fresh);
    }
    rep["repair"] = json!({"spots": spots, "reverted_nets": reverted});

    // 9. write
    let target = target.expect("checked above");
    if pass || a.force {
        if let Some(bk) = write_out(board, &staged_out, &target, a.in_place)? {
            rep["backup"] = json!(bk.display().to_string());
        }
        rep["out"] = json!(target.display().to_string());
    } else {
        rep["status"] = json!("gate_fail");
        rep["out"] = Value::Null;
        rep["candidate"] = json!(staged_out.display().to_string());
        let mut w = work;
        w.keep = true;
        rep["work"] = json!(w.dir.display().to_string());
    }
    rep["wall_s"] = json!(t0.elapsed().as_secs_f64());
    Ok((if pass { 0 } else { 1 }, rep))
}

pub(crate) fn finish(g: &Global, rep: Value, code: i32) -> anyhow::Result<i32> {
    if g.json {
        println!("{}", serde_json::to_string_pretty(&rep)?);
    } else {
        println!(
            "{}: {} {} -> unrouted {} -> {} ({}), DRC new {}, write-back {} segs / {} vias, {:.0} s{}",
            rep["status"].as_str().unwrap_or("?"),
            rep["preset"].as_str().unwrap_or("?"),
            rep["entry"].as_str().unwrap_or("?"),
            rep["unrouted"]["before"],
            rep["unrouted"]["after"],
            rep["unrouted"]["source"].as_str().unwrap_or("?"),
            rep["drc"]["new"],
            rep["writeback"]["segs"],
            rep["writeback"]["vias"],
            rep["wall_s"].as_f64().unwrap_or(0.0),
            rep["out"].as_str().map(|o| format!(" -> {o}")).or_else(|| rep["candidate"].as_str().map(|c| format!("; not written (candidate {c})"))).unwrap_or_default()
        );
    }
    Ok(code)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;

    #[test]
    fn best_size_guard_entry() {
        assert_eq!(picked_entry("best", 100), "pfan-tail-fx-r5p");
        assert_eq!(picked_entry("best", presets::BEST_MAX_PADS + 1), presets::BEST_LARGE);
        assert_eq!(picked_entry("fast", 99999), "portfolio-merge-esc4-pfan-tail60");
        assert_eq!(picked_entry("classic", 1), "pathfinder-v1");
        assert_eq!(picked_entry("greedy-lee", 1), "greedy-lee");
    }

    #[test]
    fn placement_wrap_is_identity_without_flags_and_runs_guarded_with_them() {
        let e = registry().get("greedy-lee").unwrap();
        let bare = wrap_placement(e, false, false);
        assert!(Arc::ptr_eq(&bare.stage, &e.stage) && bare.name == "greedy-lee");
        assert!(Arc::ptr_eq(&wrap_flow(e, &Flow::default()).stage, &e.stage));
        let w = wrap_placement(e, true, true);
        assert_eq!(w.name, "spread-place+greedy-lee+rubber-band");
        let rc = RunCfg { cfg: Arc::new(crate::config::Config::default()), budget: 20_000_000, wall_s: None, never_worse: NeverWorse::Soft };
        for (name, m) in fixtures::all() {
            let b = Board::new(m);
            let ir = Arc::new(IrCache::new());
            let (rec, out, _) = arena::run_one(&w, name, &b, 0, &rc, &ir);
            assert!(!rec.failed, "{name}: {:?}", rec.events);
            assert_eq!(rec.score.illegal, 0, "{name}");
            let (_, ev) = crate::zoo::guard::legality(&b, &out, &crate::zoo::Ctx::plain(0).rules(&out));
            assert!(ev.is_empty(), "{name}: {ev:?}");
        }
    }

    /// The full flow (`--place --rubber-band-parts`) runs guarded on every fixture; the flags and `[route]` keys
    /// give the same flow, and the two placement stages share `[place] max_move`.
    #[test]
    fn place_flow_wraps_and_runs_guarded() {
        use clap::Parser;
        #[derive(Parser)]
        struct W {
            #[command(flatten)]
            a: RouteArgs,
        }
        let args = |s: &str| W::try_parse_from(s.split_whitespace()).unwrap().a;
        let cfg = crate::config::Config::default();
        let f = Flow::new(&cfg, &args("x b.kicad_pcb --place --rubber-band-parts")).unwrap();
        assert_eq!(f, Flow { spread: false, place: true, rubber_band: true, rubber_band_parts: true, leave: 0.5, bus: false });
        assert!(f.moves_parts() && f.any());
        let mut c2 = crate::config::Config::parse("[route]\nplace = true\nrubber_band_parts = true\n[place]\nmax_move = 10\nband_max_move = 2\n").unwrap();
        c2.validate().unwrap();
        let f2 = Flow::new(&c2, &args("x b.kicad_pcb")).unwrap();
        assert_eq!((f2.place, f2.rubber_band_parts, f2.rubber_band, f2.leave), (true, true, true, 2.0));
        assert_eq!(Flow::new(&cfg, &args("x b.kicad_pcb --rubber-band-parts")).unwrap().leave, 0.0);
        let plain = Flow::new(&cfg, &args("x b.kicad_pcb --rubber-band")).unwrap();
        assert!(!plain.moves_parts() && plain.rubber_band && !plain.rubber_band_parts);
        let e = registry().get("greedy-lee").unwrap();
        let w = wrap_flow(e, &f2);
        assert_eq!(w.name, "place-opt+greedy-lee+rubber-band+rubber-band-parts+rubber-band");
        assert_eq!(wrap_flow(e, &Flow { spread: true, place: true, ..Default::default() }).name, "spread-place+place-opt+greedy-lee");
        let mut c3 = c2.clone();
        c3.place.movable = Some(".*".into());
        let rc = RunCfg { cfg: Arc::new(c3), budget: 30_000_000, wall_s: None, never_worse: NeverWorse::Soft };
        for (name, m) in fixtures::all() {
            let b = Board::new(m);
            let ir = Arc::new(IrCache::new());
            let (rec, out, _) = arena::run_one(&w, name, &b, 0, &rc, &ir);
            assert!(!rec.failed, "{name}: {:?}", rec.events);
            assert_eq!(rec.score.illegal, 0, "{name}");
            assert!(rec.score.unrouted <= rec.input_score.unrouted, "{name}");
            let (_, ev) = crate::zoo::guard::legality(&b, &out, &crate::zoo::Ctx::plain(0).rules(&out));
            assert!(ev.is_empty(), "{name}: {ev:?}");
            // the report of the run
            let pr = crate::placement::report(b.model(), out.model(), &rc.cfg).unwrap();
            assert!(pr["max_mm"].as_f64().unwrap() <= 10.0 + 1e-6, "{name}: {pr}");
        }
    }

    #[test]
    fn nets_scope_keeps_other_nets() {
        let input = fixtures::routed();
        let mut output = input.clone();
        output.tracks.clear();
        output.vias.clear();
        let re = rx("NOTHING").unwrap();
        let s = scope_nets(&input, &output, &re);
        assert_eq!(s.tracks.len(), input.tracks.len(), "no net matches: the input's copper");
        let all = rx(".*").unwrap();
        let s = scope_nets(&input, &output, &all);
        assert!(s.tracks.is_empty() && s.vias.is_empty(), "every net matches: the output's copper");
    }

    #[test]
    fn drops_only_new_copper_at_spots() {
        let input = fixtures::routed();
        let mut out = input.clone();
        let mut t = input.tracks[0].clone();
        t.a = (t.a.0 + 0.5, t.a.1 + 0.5);
        t.b = (t.b.0 + 0.5, t.b.1 + 0.5);
        t.uuid = None;
        out.tracks.push(t.clone());
        let old = input.tracks[0].clone();
        // a spot on the old track only: nothing dropped (the input's copper stays)
        let spot = |n: &str, x: f64, y: f64| Spot { net: Some(n.to_string()), x, y, r: SPOT_EXACT };
        assert_eq!(drop_new_at(&input, &mut out.clone(), &[spot(&old.net, old.a.0, old.a.1)]), 0);
        // a spot on the new track (its start), other net: nothing; same net: dropped
        assert_eq!(drop_new_at(&input, &mut out.clone(), &[spot("OTHER", t.a.0, t.a.1)]), 0);
        let mut m = out.clone();
        assert_eq!(drop_new_at(&input, &mut m, &[spot(&t.net, t.a.0, t.a.1)]), 1);
        assert_eq!(m.tracks.len(), input.tracks.len());
        // an area spot (any net) near the new track drops it; far away it does not
        let l = (t.b.0 - t.a.0).hypot(t.b.1 - t.a.1).max(1e-9);
        let (nx, ny) = (-(t.b.1 - t.a.1) / l, (t.b.0 - t.a.0) / l);
        let off = 0.3 + t.w / 2.0;
        let area = |r: f64| Spot { net: None, x: t.a.0 + nx * off, y: t.a.1 + ny * off, r };
        assert_eq!(drop_new_at(&input, &mut out.clone(), &[area(0.1)]), 0);
        assert_eq!(drop_new_at(&input, &mut out.clone(), &[area(0.5)]), 1);
    }

    /// P5 regression: `kopt route` wrote back against the canonical model, whose merged / split tracks carry content
    /// uuids KiCad does not know, so a replaced merged track was never ripped (stale copper). The write-back base is
    /// the model as extracted (`KicadRaw`): applied to the KiCad board (rips by KiCad uuid), the edits give exactly
    /// the candidate.
    #[test]
    fn route_writeback_rips_replaced_merged_track() {
        use crate::zoo::{canon, writeback};
        let tr = |a: (f64, f64), b: (f64, f64), u: &str| -> crate::model::Track { serde_json::from_value(json!({"net": "SIG1", "layer": "F.Cu", "a": [a.0, a.1], "b": [b.0, b.1], "w": 0.2, "uuid": u})).unwrap() };
        let dogleg = |m: &mut Model, pts: &[(f64, f64)]| {
            for w in pts.windows(2) {
                let mut t = tr(w[0], w[1], "");
                t.uuid = None;
                m.tracks.push(t);
            }
        };
        // KiCad's raw copper: (case 1) two collinear pieces the canonical form merges; (case 2) one track with a
        // stub ending in its interior, which the canonical form splits there
        let mut merged = fixtures::two_nets();
        merged.tracks = vec![tr((10.825, 10.0), (15.0, 10.0), "k1"), tr((15.0, 10.0), (19.175, 10.0), "k2")];
        let mut split = fixtures::two_nets();
        split.tracks = vec![tr((10.825, 10.0), (19.175, 10.0), "t"), tr((15.0, 10.0), (15.0, 13.0), "s")];
        for (case, raw) in [("merged", merged), ("split", split)] {
            let b = Board::new(raw.clone());
            let cm = b.model();
            // the candidate (as a zoo run returns it: canonical): the straight run from x 15 to the R2 pad replaced
            // by a dogleg; in case 1 that is part of one merged canonical track unknown to KiCad
            let mut out = cm.clone();
            let ids: Vec<&str> = raw.tracks.iter().filter_map(|t| t.uuid.as_deref()).collect();
            if case == "merged" {
                assert_eq!(cm.tracks.len(), 1, "the canonical form merges k1 + k2");
                assert!(!ids.contains(&cm.tracks[0].uuid.as_deref().unwrap()), "under a content uuid");
                out.tracks.clear();
                dogleg(&mut out, &[(10.825, 10.0), (15.0, 10.0), (16.0, 12.0), (18.0, 12.0), (19.175, 10.0)]);
            } else {
                assert_eq!(cm.tracks.len(), 3, "the canonical form splits t at the stub");
                out.tracks.retain(|t| !(t.a.0 >= 15.0 - 1e-9 && t.b.0 > 15.0 + 1e-9 && (t.a.1 - 10.0).abs() < 1e-9));
                dogleg(&mut out, &[(15.0, 10.0), (16.0, 12.0), (18.0, 12.0), (19.175, 10.0)]);
            }
            let out = canon::canon(&out);
            // KiCad applies rips by uuid: what stays of the board after the edits
            let on_kicad = |base: &Model| canon::canon(&raw.apply(&writeback::writeback(base, &out).0));
            let stale = |m: &Model| canon::diff(m, &out);
            // the old base (canonical) leaves the replaced straight copper on the board
            let d = stale(&on_kicad(cm));
            assert!(!d.removed_tracks.is_empty() || !d.added_tracks.is_empty(), "{case}: the canonical base must show the bug");
            // the extracted base (what `kopt route` passes now) rips the KiCad pieces and gives the candidate exactly
            let (ed, _) = writeback::writeback(&raw, &out);
            let d = stale(&on_kicad(&raw));
            assert!(d.removed_tracks.is_empty() && d.added_tracks.is_empty(), "{case}: stale copper {d:?}");
            assert_eq!(check_total(&writeback::check(&raw, &out, &ed)), 0);
            // k1 (= the dogleg's first piece) stays; the KiCad piece under the replaced run goes
            let want: Vec<&str> = if case == "merged" { vec!["k2"] } else { vec!["t"] };
            let mut got: Vec<&str> = ed.rip_uuids.iter().map(|s| s.as_str()).collect();
            got.sort();
            assert_eq!(got, want, "{case}: rips by KiCad uuid");
        }
    }

    #[test]
    fn nets_of_violations() {
        let v = json!([{"items": ["Track [/PST0] on Top_layer, length 0.7179 mm", "Via [/PST1] on Top_layer - B.Cu"]}, {"items": ["Pad 1 [Net-(U1-Pad3)] of U1 on F.Cu", "Hole of H1 [<no net>]"]}]);
        let n: Vec<String> = violation_nets(&v).into_iter().collect();
        assert_eq!(n, ["/PST0", "/PST1", "Net-(U1-Pad3)"]);
    }

    #[test]
    fn writeback_check_total() {
        assert_eq!(check_total(&json!({"added_tracks": 0, "removed_tracks": 0, "added_vias": 0, "removed_vias": 0, "moved": 0})), 0);
        assert_eq!(check_total(&json!({"added_tracks": 1, "moved": 2})), 3);
    }
}
