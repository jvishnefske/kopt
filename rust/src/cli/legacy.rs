//! The legacy `kopt-rs` command tree (pre-zoo engine commands), reachable as `kopt legacy ...` and as the `kopt-rs`
//! binary (top level, unchanged for external scripts and `zoo battle` harnesses).
//!
//! kopt-rs CLI. KiCad I/O stays in python: input is the BoardModel JSON (`kopt inspect` -> work/model.json, or
//! `python -m kopt.rs_bridge model board.kicad_pcb model.json`), output is an edits JSON that
//! `python -m kopt.rs_bridge apply` writes onto the board with kopt.writer.

use clap::{Args, Parser, Subcommand};
use serde_json::{json, Map, Value};
use std::collections::{BTreeMap, HashSet};
use std::path::PathBuf;

use crate::config::Config;
use crate::explode::{self, ExplodeOpts};
use crate::model::Model;
use crate::obstacles::{Obstacles, Routes};
use crate::rank::Metrics;
use crate::route::conn;
use crate::route::general::{self, Edits, RouteOpts};
use crate::rules::{lattice_tables, Rules};
use crate::runner::{install_sigint, Runner};
use crate::telemetry::Trial;
use crate::sweep;

#[derive(Parser)]
#[command(name = "kopt-rs", about = "Rust engine of kopt (router, explode-route-compact placement)", version)]
pub struct LegacyCli {
    #[command(subcommand)]
    pub cmd: LegacyCmd,
}

#[derive(Args, Clone)]
pub struct Common {
    /// BoardModel JSON (kopt.model export)
    #[arg(long)]
    model: PathBuf,
    /// kopt.toml
    #[arg(long)]
    config: Option<PathBuf>,
    /// edits JSON to write (default <work>/edits.json)
    #[arg(long)]
    out: Option<PathBuf>,
    #[arg(long, default_value = "work-rs")]
    work: PathBuf,
    #[arg(long, default_value_t = 600.0)]
    time_limit: f64,
    #[arg(long, default_value_t = 60.0)]
    tick: f64,
    #[arg(long, default_value_t = 30.0)]
    progress: f64,
    #[arg(long)]
    stall: Option<f64>,
    #[arg(long)]
    target: Option<String>,
    #[arg(long)]
    rank: Option<String>,
    #[arg(long, default_value = "")]
    no_worse: String,
    #[arg(long)]
    resume: bool,
    #[arg(long, default_value_t = 0)]
    seed: u64,
    #[arg(long)]
    threads: Option<usize>,
    #[arg(long)]
    json_report: Option<PathBuf>,
    #[arg(long)]
    quiet: bool,
    #[arg(long)]
    no_telemetry: bool,
    /// work-unit budget (search node expansions, as `zoo run --budget`): the run stops once it is spent, so a seed
    /// gives the same result on any machine. Off by default
    #[arg(long)]
    work_budget: Option<f64>,
}

#[derive(Args, Clone)]
pub struct RouteArgs {
    #[arg(long)]
    nets: Option<String>,
    #[arg(long)]
    netclass: Vec<String>,
    #[arg(long)]
    skip_nets: Option<String>,
    #[arg(long)]
    include_zone_nets: bool,
    #[arg(long, default_value = "none")]
    rip: String,
    #[arg(long)]
    layers: Option<String>,
    #[arg(long)]
    pitch: Option<f64>,
    #[arg(long, default_value_t = 10.0)]
    via_cost: f64,
    #[arg(long)]
    layer_dirs: Option<String>,
    #[arg(long, default_value_t = 60)]
    iterations: usize,
    #[arg(long, default_value_t = 0.5)]
    pres_fac: f64,
    #[arg(long, default_value_t = 1.6)]
    pres_growth: f64,
    #[arg(long, default_value_t = 1.0)]
    hist_fac: f64,
    #[arg(long, default_value_t = 0.3)]
    bend_cost: f64,
    /// hard per-pad via limit; 1 is the design rule, 2 is the explicit override (never set automatically)
    #[arg(long, default_value_t = 1)]
    max_vias_per_pad: usize,
    /// zone fills: `ignore` (default) routes through copper pours, as the router always has; `obstacle` treats the
    /// filled zone polygons of the model as copper of their net, so foreign nets keep clear of them (DESIGN section 9)
    #[arg(long, default_value = "ignore")]
    zone_fills: String,
    /// grow connections with ant-colony walks first (PathFinder fallback)
    #[arg(long)]
    aco: bool,
    #[arg(long, default_value_t = 16)]
    aco_ants: usize,
    /// conflict legalizer: mis (default, DESIGN section 12) drops the highest-degree conflict net; drop-all drops every net in conflict
    /// greedily until no overused cell is left (DESIGN-AUTOROUTER section 12)
    #[arg(long, default_value = "mis")]
    legalizer: String,
    /// remove existing copper of no value before routing (audit-copper prune set), emitted as rip_uuids
    #[arg(long)]
    prune: bool,
    /// `--rip blockers`: most foreign nets ripped per round
    #[arg(long, default_value_t = 8)]
    blocker_cap: usize,
    /// `--rip blockers`: seconds of the first round (existing copper kept) and of each later round
    #[arg(long, default_value_t = 150.0)]
    blocker_first_s: f64,
    #[arg(long, default_value_t = 110.0)]
    blocker_round_s: f64,
    /// `--rip blockers`: iterations of the first round / of each later round. When set, rounds end by iteration
    /// count (not seconds) and every failed net is probed, so a seed gives the same result on any machine
    #[arg(long, default_value_t = 0)]
    blocker_first_iters: usize,
    #[arg(long, default_value_t = 0)]
    blocker_round_iters: usize,
    /// `--rip blockers`: what a round takes over from the best round so far: none | hist | state
    #[arg(long, default_value = "none")]
    blocker_keep: String,
    /// `--rip blockers`: do not search a net again that failed in the round before unless one of its blockers was
    /// ripped since
    #[arg(long)]
    blocker_skip_dead: bool,
    /// route a net as far as it goes when some of its terminals are walled in (the connections made still count)
    #[arg(long)]
    partial: bool,
    /// completion pass: nets dropped by the conflict legalizer are routed once more around the kept nets
    #[arg(long)]
    complete: bool,
    /// set by `route --diagnose DIR`: write DIR/diagnose.json (not a flag of its own)
    #[arg(skip)]
    diagnose: Option<PathBuf>,
}

impl RouteArgs {
    fn opts(&self, seed: u64) -> RouteOpts {
        RouteOpts {
            nets: self.nets.clone(),
            netclass: self.netclass.clone(),
            skip_nets: self.skip_nets.clone(),
            include_zone_nets: self.include_zone_nets,
            rip: self.rip.clone(),
            layers: self.layers.clone(),
            pitch: self.pitch,
            via_cost: self.via_cost,
            layer_dirs: self.layer_dirs.clone(),
            iterations: self.iterations,
            pres_fac: self.pres_fac,
            pres_growth: self.pres_growth,
            hist_fac: self.hist_fac,
            bend_cost: self.bend_cost,
            max_vias_per_pad: self.max_vias_per_pad,
            seed,
            aco: self.aco,
            aco_ants: self.aco_ants,
            legalizer: self.legalizer.clone(),
            diagnose: self.diagnose.is_some(),
            prune: self.prune,
            partial: self.partial,
            complete: self.complete,
            ..Default::default()
        }
    }
}

#[derive(Subcommand)]
pub enum LegacyCmd {
    /// general (PathFinder) router
    Route {
        #[command(flatten)]
        c: Common,
        #[command(flatten)]
        r: RouteArgs,
        /// step-0 diagnostics: write DIR/diagnose.json (reason classes of failed nets, conflict graph, stage timings)
        #[arg(long)]
        diagnose: Option<PathBuf>,
    },
    /// explode bodies F x apart, route everything, then compact with physics + push/shove re-routing
    Explode {
        #[command(flatten)]
        c: Common,
        #[command(flatten)]
        r: RouteArgs,
        /// explosion factor on the space between rigid bodies
        #[arg(long, default_value_t = 4.0)]
        factor: f64,
        /// compaction stages (scale schedule from factor down)
        #[arg(long, default_value_t = 12)]
        stages: usize,
        /// physics relaxation steps per stage
        #[arg(long, default_value_t = 200)]
        physics_steps: usize,
        /// keep footprints matching this regex fixed (locked footprints always are)
        #[arg(long)]
        freeze: Option<String>,
        /// write a rectangular outline around the compacted content (margin mm)
        #[arg(long)]
        outline_margin: Option<f64>,
        /// do not fan out zone-net pads to planes with vias
        #[arg(long)]
        no_fanout: bool,
    },
    /// in-process hyperparameter sweep of the general router: grid axes run in parallel threads of this process
    Sweep {
        #[command(flatten)]
        c: Common,
        #[command(flatten)]
        r: RouteArgs,
        /// axes, e.g. "pres_fac=0.5,1,2;hist_fac=1,3"
        #[arg(long)]
        grid: String,
        /// configurations routed at once (threads)
        #[arg(long, default_value_t = 4)]
        par: usize,
        /// time limit per configuration, s
        #[arg(long, default_value_t = 300.0)]
        per_time: f64,
        /// directory: one work dir per configuration plus sweep.json
        #[arg(long)]
        sweep_dir: PathBuf,
    },
    /// simulated annealing over the router hyperparameters; independent chains run in parallel threads
    Anneal {
        #[command(flatten)]
        c: Common,
        #[command(flatten)]
        r: RouteArgs,
        /// parallel annealing chains (threads)
        #[arg(long, default_value_t = 4)]
        chains: usize,
        /// proposals per chain (after the start point)
        #[arg(long, default_value_t = 10)]
        steps: usize,
        /// routing time limit per evaluation, s
        #[arg(long, default_value_t = 180.0)]
        per_time: f64,
        /// initial temperature (cost units: unrouted connections)
        #[arg(long, default_value_t = 20.0)]
        t0: f64,
        /// geometric cooling per step
        #[arg(long, default_value_t = 0.7)]
        cooling: f64,
        /// proposal width in log/linear units
        #[arg(long, default_value_t = 0.3)]
        step_scale: f64,
        /// directory: one work dir per evaluation plus anneal.json
        #[arg(long)]
        sweep_dir: PathBuf,
    },
    /// random search over whole router configurations (hyperparameters + layer directions + pitch), parallel threads
    Random {
        #[command(flatten)]
        c: Common,
        #[command(flatten)]
        r: RouteArgs,
        /// random configurations (the router default is always run as well)
        #[arg(long, default_value_t = 12)]
        samples: usize,
        #[arg(long, default_value_t = 4)]
        par: usize,
        #[arg(long, default_value_t = 150.0)]
        per_time: f64,
        #[arg(long)]
        sweep_dir: PathBuf,
    },
    /// classify every existing track and via (floating, dangling, redundant, bridge; zone fills count as
    /// connectivity) and write audit.json with counts per class, the joint prune set and the overlap with blockers
    /// placement shove (DESIGN-AUTOROUTER section 14): plane fan-out vias for zone-net pads that KiCad reports
    /// unconnected, and small rigid moves of passives (attached copper dragged, neighbours pushed) where no via fits.
    /// Writes an edits file (moves, copper_moves, rip_uuids, routes) and a report
    Place {
        #[arg(long)]
        model: PathBuf,
        /// edits JSON to write
        #[arg(long)]
        out: PathBuf,
        /// report JSON to write
        #[arg(long)]
        report: PathBuf,
        /// the placed model JSON to write (optional)
        #[arg(long)]
        out_model: Option<PathBuf>,
        /// footprints that may move (regex on the reference; bottom-side, locked and through-hole ones never do)
        #[arg(long, default_value = r"^(C|R|L|FB|D|TP)\d+$")]
        movable: String,
        #[arg(long)]
        freeze: Option<String>,
        /// largest translation of a moved footprint, mm
        #[arg(long, default_value_t = 1.0)]
        max_move: f64,
        /// largest growth of a moved signal pad's distance to its nearest same-net pad, mm
        #[arg(long, default_value_t = 1.0)]
        max_stretch: f64,
        #[arg(long)]
        no_fanout: bool,
        #[arg(long)]
        no_shove: bool,
        #[arg(long, default_value_t = 1.0)]
        fanout_reach: f64,
        /// only these footprints' pads get fan-out vias (regex)
        #[arg(long)]
        fanout_refs: Option<String>,
        /// no fan-out on footprints with more pads than this (0 = no limit)
        #[arg(long, default_value_t = 0)]
        fanout_max_pads: usize,
        #[arg(long, default_value_t = 0.5)]
        thermal_keep: f64,
        #[arg(long, default_value_t = 0.1)]
        step: f64,
        /// pads never fanned out, comma separated REF.num (hand-off gate feedback)
        #[arg(long, default_value = "")]
        skip_pads: String,
        /// where no via fits, join the pad to plane-connected copper of its net within this distance by one
        /// straight track, mm (0 = off)
        #[arg(long, default_value_t = 0.0)]
        join_reach: f64,
        /// signal-net shove before the fan-out: move passives so that nets which do not connect on the static
        /// router masks become connectable
        #[arg(long)]
        signal: bool,
        /// router layers for the signal probes (default: the board's routing layers, every copper layer but planes)
        #[arg(long)]
        layers: Option<String>,
        #[arg(long, default_value_t = 900.0)]
        signal_budget: f64,
        /// kopt.toml: its [[rules.region]] width / via / vip apply to pads inside the region (fan-out v2)
        #[arg(long)]
        config: Option<PathBuf>,
        /// fan-out v2 (DESIGN-AUTOROUTER section 15): candidate sites per group and a min-cost assignment instead of
        /// first fit; region via / width inside a config region, maze stubs, via in pad
        #[arg(long)]
        assign: bool,
        /// longest maze stub of fan-out v2, mm (0 = none)
        #[arg(long, default_value_t = 0.0)]
        maze_cap: f64,
        /// smaller vias tried outside the regions after the class via: "d,drill;d,drill"
        #[arg(long, default_value = "")]
        fanout_vias: String,
        /// via in pad outside the regions for these footprints (regex, top side only), as the last resort
        #[arg(long)]
        vip_refs: Option<String>,
        /// via in pad size "d,drill" (default: the smallest legal through via of the board's rules)
        #[arg(long)]
        vip_via: Option<String>,
        /// fan-out with rip (after --assign): a group with no free site may rip up to this many signal nets whose
        /// copper covers its only site (their tracks and vias are removed; the router re-routes them). 0 = off
        #[arg(long, default_value_t = 0)]
        rip_fanout: usize,
        /// fan-out with rip: only nets with at most this many pads are ripped (0 = no limit)
        #[arg(long, default_value_t = 0)]
        rip_max_pads: usize,
        /// pads fan-out v2 looks at: all | outside (not in a config region) | region
        #[arg(long, default_value = "all")]
        fanout_scope: String,
        /// inside a region try only a via in the pad (takes no pocket or channel from the signal escape)
        #[arg(long)]
        region_vip_only: bool,
    },
    /// step 0 of DESIGN-AUTOROUTER section 15 (no routing, nothing changed): per unconnected signal net, whether it
    /// connects with the class rules and with the config regions' width / via (exact check); per unconnected zone-net
    /// pad group, which fan-out method would connect it. Writes the JSON report and prints the counts
    DiagnoseRegions {
        #[arg(long)]
        model: PathBuf,
        /// kopt.toml with [[rules.region]]
        #[arg(long)]
        config: PathBuf,
        #[arg(long)]
        out: PathBuf,
        /// router layers (default: the board's routing layers, every copper layer but planes)
        #[arg(long)]
        layers: Option<String>,
        /// the safer region via tried next to the region's own: "d,drill" (default: the smallest legal through via)
        #[arg(long)]
        region_alt: Option<String>,
        /// fan-out vias tried outside the regions: "d,drill;d,drill" (default: the board's legal through vias, the
        /// class via first, then the smallest)
        #[arg(long)]
        alt_vias: Option<String>,
        #[arg(long, default_value_t = 2.0)]
        fanout_reach: f64,
        #[arg(long, default_value_t = 0.5)]
        thermal_keep: f64,
        /// longest maze stub, mm
        #[arg(long, default_value_t = 3.0)]
        maze_cap: f64,
    },
    /// split existing tracks where another track of their net ends on them mid-segment (same copper; KiCad's
    /// dangling-track test then sees short branches as connected); writes an edits file
    Tidy {
        #[arg(long)]
        model: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// nets that have more missing connections than on a reference board (ripped and not fully routed again) get
    /// their copper of the reference back where it is still exact-legal; writes edits and a report
    Restore {
        /// the board as it is now
        #[arg(long)]
        model: PathBuf,
        /// the reference board (e.g. the live board the pipeline started from)
        #[arg(long)]
        reference: PathBuf,
        #[arg(long)]
        out: PathBuf,
        #[arg(long)]
        report: PathBuf,
        #[arg(long)]
        config: Option<PathBuf>,
    },
    AuditCopper {
        #[arg(long)]
        model: PathBuf,
        /// audit.json to write
        #[arg(long)]
        out: PathBuf,
        /// diagnose.json of a `route --diagnose` run: overlap of its FreeForeign blockers with the classes
        #[arg(long)]
        blockers: Option<PathBuf>,
    },
    /// topology stage: rectilinear MST per net over pad centres (reference length, no constraints)
    Topo {
        #[arg(long)]
        model: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// router zoo: algorithms as pure Board -> Board stages, guarded runs, battles (docs/design/DESIGN-ZOO.md)
    Zoo {
        #[command(subcommand)]
        cmd: crate::zoo::cli::ZooCmd,
    },
    /// print lattice spacing tables from rules (parity with python rules.lattice_tables)
    Tables {
        #[arg(long)]
        step: f64,
        #[arg(long)]
        w: f64,
        #[arg(long)]
        clr: f64,
        #[arg(long)]
        via_d: f64,
        #[arg(long)]
        via_drill: f64,
        #[arg(long)]
        hole_clr: f64,
        #[arg(long)]
        h2h: f64,
    },
}

/// `kopt-rs ARGS` (the legacy binary and the `kopt-rs` argv[0] alias of `kopt`).
pub fn kopt_rs_main() -> i32 {
    dispatch(LegacyCli::parse().cmd)
}

/// Run one legacy command; returns the process exit code.
pub fn dispatch(cmd: LegacyCmd) -> i32 {
    let argv: Vec<String> = std::env::args().collect();
    match cmd {
        LegacyCmd::Zoo { cmd } => crate::zoo::cli::main(cmd),
        LegacyCmd::Topo { model, out } => {
            let m = match Model::load(&model) {
                Ok(m) => m,
                Err(e) => {
                    eprintln!("model: {e:#}");
                    std::process::exit(2)
                }
            };
            let tops = crate::route::topology::topologies(&m, &general::RouteOpts::default());
            let total: f64 = tops.iter().map(|t| t.1).sum();
            let nets: Vec<Value> = tops.iter().map(|(n, l, e)| json!({"net": n, "mst_mm": l, "edges": e})).collect();
            std::fs::write(&out, serde_json::to_vec_pretty(&json!({"total_mst_mm": total, "nets": nets})).unwrap()).unwrap();
            println!("nets {} total_mst_mm {:.1}", tops.len(), total);
            0
        }
        LegacyCmd::Place { model, out, report, out_model, movable, freeze, max_move, max_stretch, no_fanout, no_shove, fanout_reach, fanout_refs, fanout_max_pads, thermal_keep, step, skip_pads, join_reach, signal, layers, signal_budget, config, assign, maze_cap, fanout_vias, vip_refs, vip_via, rip_fanout, rip_max_pads, fanout_scope, region_vip_only } => {
            let pair = |t: &str| -> (f64, f64) {
                let v: Vec<f64> = t.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                (v[0], v[1])
            };
            // board-derived defaults (layers, via in pad) only when a flag is omitted and the option is used
            let derived = if (signal && layers.is_none()) || vip_via.is_none() {
                match Model::load(&model).and_then(|m| Ok((Config::load(config.as_deref())?, m))) {
                    Ok((cfg, m)) => Some(BoardDefaults::of(&m, &cfg)),
                    Err(e) => {
                        eprintln!("place: {e:#}");
                        std::process::exit(1)
                    }
                }
            } else {
                None
            };
            let layers = layers.unwrap_or_else(|| derived.as_ref().map(|d| d.layers.join(",")).unwrap_or_default());
            let vip_via = match (vip_via.as_deref(), &derived) {
                (Some(v), _) => pair(v),
                (None, Some(d)) => d.smallest_via(),
                (None, None) => unreachable!("derived when vip_via is omitted"),
            };
            let o = crate::place::PlaceOpts { movable, freeze, max_move, max_stretch, fanout: !no_fanout, shove: !no_shove, fanout_reach, fanout_refs, fanout_max_pads, thermal_keep, step,
                skip_pads: skip_pads.split(',').filter(|x| !x.is_empty()).map(|x| x.to_string()).collect(), join_reach,
                assign, maze_cap, fanout_vias: fanout_vias.split(';').filter(|x| !x.is_empty()).map(pair).collect(), vip_refs, vip_via, rip_fanout, rip_max_pads, scope: fanout_scope, region_vip_only, ..Default::default() };
            let sig = signal.then(|| crate::place::SignalOpts { layers: layers.split(',').map(|x| x.to_string()).collect(), route: RouteOpts { layers: Some(layers.clone()), ..Default::default() }, budget_s: signal_budget });
            match cmd_place(&model, &out, &report, out_model.as_deref(), o, sig, config.as_deref()) {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("place: {e:#}");
                    1
                }
            }
        }
        LegacyCmd::DiagnoseRegions { model, config, out, layers, region_alt, alt_vias, fanout_reach, thermal_keep, maze_cap } => {
            let pair = |t: &str| -> (f64, f64) {
                let v: Vec<f64> = t.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                (v[0], v[1])
            };
            let run = || -> anyhow::Result<()> {
                let m = Model::load(&model)?;
                let cfg = Config::load(Some(&config))?;
                let d = BoardDefaults::of(&m, &cfg);
                let layers: Vec<String> = match &layers {
                    Some(l) => l.split(',').map(|x| x.to_string()).collect(),
                    None => d.layers.clone(),
                };
                let region_alt = region_alt.as_deref().map(pair).unwrap_or_else(|| d.smallest_via());
                let o = RouteOpts { layers: Some(layers.join(",")), ..Default::default() };
                let po = crate::place::PlaceOpts { fanout_reach, thermal_keep, ..Default::default() };
                let alts: Vec<(f64, f64)> = match &alt_vias {
                    Some(a) => a.split(';').filter(|x| !x.is_empty()).map(pair).collect(),
                    None => d.vias.clone(),
                };
                let rep = crate::route::diagnose::region_report(&m, &cfg, &o, &layers, region_alt, &alts, &po, maze_cap);
                std::fs::write(&out, serde_json::to_vec_pretty(&rep)?)?;
                let mut short = rep.clone();
                short.as_object_mut().unwrap().remove("signal_nets");
                short["zone"].as_object_mut().unwrap().remove("groups");
                println!("{}", serde_json::to_string_pretty(&short)?);
                Ok(())
            };
            match run() {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("diagnose-regions: {e:#}");
                    1
                }
            }
        }
        LegacyCmd::Tidy { model, out } => match Model::load(&model).and_then(|m| {
            let (ed, n) = general::tidy(&m);
            std::fs::write(&out, serde_json::to_vec(&ed)?)?;
            println!("{}", json!({"tracks_split": n, "halves": ed.routes.values().map(|r| r.segs.len()).sum::<usize>()}));
            Ok(())
        }) {
            Ok(()) => 0,
            Err(e) => {
                eprintln!("tidy: {e:#}");
                1
            }
        },
        LegacyCmd::Restore { model, reference, out, report, config } => {
            let run = || -> anyhow::Result<()> {
                let m = Model::load(&model)?;
                let m0 = Model::load(&reference)?;
                let rules = Rules::new(&m, &Config::load(config.as_deref())?);
                let sel = general::select_nets(&m, &RouteOpts::default());
                let (ed, rep) = general::restore(&m, &m0, &rules, &sel);
                std::fs::write(&out, serde_json::to_vec(&ed)?)?;
                std::fs::write(&report, serde_json::to_vec_pretty(&rep)?)?;
                println!("{}", json!({"worse_than_reference": rep["worse_than_reference"], "restored": rep["restored"], "unrouted_before": rep["unrouted_before"], "unrouted_after": rep["unrouted_after"]}));
                Ok(())
            };
            match run() {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("restore: {e:#}");
                    1
                }
            }
        }
        LegacyCmd::AuditCopper { model, out, blockers } => match cmd_audit(&model, &out, blockers.as_deref()) {
            Ok(()) => 0,
            Err(e) => {
                eprintln!("audit-copper: {e:#}");
                1
            }
        },
        LegacyCmd::Tables { step, w, clr, via_d, via_drill, hole_clr, h2h } => {
            let t = lattice_tables(step, step, w, w, clr, via_d, via_drill, hole_clr, h2h);
            println!("{}", json!({"tt": t.tt, "t45": t.t45, "vt": t.vt, "vv": t.vv, "R_vt": t.r_vt, "R_vv": t.r_vv}));
            0
        }
        LegacyCmd::Anneal { c, r, chains, steps, per_time, t0, cooling, step_scale, sweep_dir } => { let seed = c.seed; cmd_anneal(&c, &r, sweep::AnnealOpts { chains, steps, per_time, t0, cooling, step_scale, seed }, &sweep_dir) }
        LegacyCmd::Random { c, r, samples, par, per_time, sweep_dir } => cmd_random(&c, &r, samples, par, per_time, &sweep_dir),
        LegacyCmd::Sweep { c, r, grid, par, per_time, sweep_dir } => cmd_sweep(&c, &r, &grid, par, per_time, &sweep_dir),
        LegacyCmd::Route { c, mut r, diagnose } => {
            r.diagnose = diagnose;
            run_cmd("route", &argv, &c, |cfg, m, run, trial| cmd_route(&r, cfg, m, run, trial))
        }
        LegacyCmd::Explode { c, r, factor, stages, physics_steps, freeze, outline_margin, no_fanout } => {
            let eo = ExplodeOpts { factor, stages, physics_steps, freeze, outline_margin, fanout: !no_fanout, route: r.opts(c.seed) };
            run_cmd("explode", &argv, &c, |cfg, m, run, trial| explode::run(m, cfg, &eo, run, trial))
        }
    }
}

type CmdOut = anyhow::Result<(Value, Option<Value>, Option<Value>, Edits)>;

fn run_cmd(name: &str, argv: &[String], c: &Common, f: impl FnOnce(&Config, &Model, &mut Runner, &mut Trial) -> CmdOut) -> i32 {
    if let Some(t) = c.threads {
        let _ = rayon::ThreadPoolBuilder::new().num_threads(t).build_global();
    }
    install_sigint();
    let cfg = match Config::load(c.config.as_deref()) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("config: {e}");
            return 2;
        }
    };
    let m = match Model::load(&c.model) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("model {}: {e}", c.model.display());
            return 2;
        }
    };
    let explicit: Vec<String> = argv.iter().filter(|a| a.starts_with("--")).map(|a| a.trim_start_matches("--").split('=').next().unwrap().replace('-', "_")).collect();
    let mut params = Map::new();
    let mut i = 2;
    while i < argv.len() {
        if let Some(k) = argv[i].strip_prefix("--") {
            let key = k.replace('-', "_");
            if i + 1 < argv.len() && !argv[i + 1].starts_with("--") {
                let v = &argv[i + 1];
                params.insert(key, v.parse::<f64>().map(|x| json!(x)).unwrap_or_else(|_| json!(v)));
                i += 2;
                continue;
            }
            params.insert(key, json!(true));
        }
        i += 1;
    }
    let mut trial = Trial::new(name, argv, Value::Object(params), explicit);
    if c.no_telemetry {
        trial.root = None;
    }
    trial.set_context(&m, &cfg, &c.model, &c.work);
    let order = c.rank.clone().or_else(|| cfg.rank.order.clone());
    let mut run = match Runner::new(&c.work, order.as_deref(), c.time_limit, c.tick, c.progress, c.stall, c.quiet) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("work dir: {e}");
            return 2;
        }
    };
    if let Some(u) = c.work_budget {
        run.meter = Some(crate::zoo::budget::Budget::new(u as u64, None));
    }
    run.target = crate::rank::parse_target(c.target.as_deref());
    run.no_worse = c.no_worse.split(',').filter(|x| !x.is_empty()).map(|x| x.to_string()).collect();
    run.seed = c.seed;
    run.args = json!({"argv": argv});
    run.set_phase(name);
    trial.attach(&run.order);
    if c.resume {
        run.load_resume();
    }
    let res = f(&cfg, &m, &mut run, &mut trial);
    run.close();
    let mut result = Map::new();
    result.insert("stop_reason".into(), json!(run.final_reason));
    result.insert("regressions".into(), json!(run.regressions));
    result.insert("time_limit".into(), json!(run.time_limit));
    result.insert("tick".into(), json!(run.tick));
    if let Some(b) = &run.best {
        result.insert("best_key".into(), json!(b.key));
        result.insert("best_metrics".into(), json!(b.metrics));
        result.insert("best_label".into(), json!(b.label));
    }
    match res {
        Ok((report, nets, moves, edits)) => {
            let out = c.out.clone().unwrap_or_else(|| c.work.join("edits.json"));
            if let Err(e) = std::fs::write(&out, serde_json::to_vec_pretty(&edits).unwrap()) {
                eprintln!("write {}: {e}", out.display());
            }
            result.insert("report".into(), report.clone());
            result.insert("published".into(), json!(out.display().to_string()));
            if let Some(p) = &c.json_report {
                let _ = std::fs::write(p, serde_json::to_vec_pretty(&report).unwrap());
            }
            if !c.quiet {
                println!("{}", serde_json::to_string_pretty(&report).unwrap());
            }
            if let Some(d) = trial.finish(0, None, result, nets, moves) {
                if !c.quiet {
                    eprintln!("[telemetry] trial {} -> {}", trial.id, d.display());
                }
            }
            0
        }
        Err(e) => {
            let s = format!("{e:#}");
            trial.finish(1, Some(s.clone()), result, None, None);
            eprintln!("error: {s}");
            1
        }
    }
}

fn cmd_route(ra: &RouteArgs, cfg: &Config, m: &Model, run: &mut Runner, _trial: &mut Trial) -> CmdOut {
    let o = ra.opts(run.seed);
    if o.legalizer != "drop-all" && o.legalizer != "mis" {
        anyhow::bail!("--legalizer: unknown mode {} (drop-all|mis)", o.legalizer);
    }
    let fills = match ra.zone_fills.as_str() {
        "ignore" => false,
        "obstacle" => true,
        other => anyhow::bail!("--zone-fills: unknown mode {other} (ignore|obstacle)"),
    };
    let rules = Rules::new(m, cfg);
    let sel = general::select_nets(m, &o);
    if sel.is_empty() {
        anyhow::bail!("no nets selected");
    }
    let pruned: std::sync::Arc<HashSet<String>> = std::sync::Arc::new(if o.prune {
        crate::route::audit::audit(m, &HashSet::new()).prune_uuids().into_iter().collect()
    } else {
        HashSet::new()
    });
    let blockers = o.rip == "blockers";
    let mut layers: Vec<String> = o.layers.as_deref().map(|s| s.split(',').filter(|x| !x.is_empty()).map(|x| x.to_string()).collect()).unwrap_or_default();
    if layers.is_empty() {
        layers = m.layer_names();
    }
    let selset: HashSet<String> = sel.iter().cloned().collect();
    let rip_nets = if o.rip == "none" || blockers { vec![] } else { sel.clone() };
    let mode = if blockers { "none".to_string() } else { o.rip.clone() };
    let make3 = |routes: &Routes, mt: &Metrics, uu: &[String]| Edits { engine: "kopt-rs".into(), rip_nets: rip_nets.clone(), rip_mode: mode.clone(), rip_uuids: uu.to_vec(), routes: routes.clone(), metrics: mt.clone(), no_merge: true, ..Default::default() };
    let pads = {
        let o0 = Obstacles::with_fills(m, &rules, &|_| false, false, false);
        general::pad_sites(&o0)
    };
    {
        // checkpoint guard: independent connectivity re-score of the written edits; the obstacles are rebuilt from
        // the edits' own rip mode and rip_uuids (they change per round with --rip blockers)
        let (sel2, m2, rip_mode, selset2, rules2) = (sel.clone(), m.clone(), mode.clone(), selset.clone(), Rules::new(m, cfg));
        let (pads2, max_pads2) = (pads.clone(), o.max_vias_per_pad);
        run.rescore = Some(Box::new(move |p: &std::path::Path| {
            let ed: Edits = match std::fs::read(p).ok().and_then(|b| serde_json::from_slice(&b).ok()) {
                Some(e) => e,
                None => return [("unrouted".to_string(), f64::INFINITY)].into_iter().collect(),
            };
            let rip = general::rip_with_uuids(general::rip_predicate(&rip_mode, &sel2), std::sync::Arc::new(ed.rip_uuids.iter().cloned().collect()));
            let obs2 = Obstacles::with_fills(&m2, &rules2, &*rip, true, fills);
            let per = conn::unrouted(&obs2, &ed.routes, &sel2, &BTreeMap::new());
            general::route_metrics(&m2, &*rip, &selset2, &ed.routes, per.values().sum(), per.len(), &pads2, max_pads2)
        }));
    }
    let (res, rip_uuids, rounds) = if blockers {
        if !["none", "hist", "state"].contains(&ra.blocker_keep.as_str()) {
            anyhow::bail!("--blocker-keep: unknown mode {} (none|hist|state)", ra.blocker_keep);
        }
        let bc = general::BlockerCfg { cap: ra.blocker_cap, first_round_s: ra.blocker_first_s, round_s: ra.blocker_round_s,
            first_round_iters: ra.blocker_first_iters, round_iters: ra.blocker_round_iters, keep: ra.blocker_keep.clone(), skip_dead: ra.blocker_skip_dead };
        general::route_blockers(m, &rules, &sel, &layers, &o, run, &pruned, fills, m.outline_bbox, &bc, &make3)
    } else {
        let mut uv: Vec<String> = pruned.iter().cloned().collect();
        uv.sort();
        let rip = general::rip_with_uuids(general::rip_predicate(&o.rip, &sel), pruned.clone());
        let obs = Obstacles::with_fills(m, &rules, &*rip, true, fills);
        let mk = |r: &Routes, mt: &Metrics| make3(r, mt, &uv);
        (general::route(m, &rules, &obs, &sel, &layers, &o, run, &*rip, m.outline_bbox, &mk), uv, vec![])
    };
    let rip = general::rip_with_uuids(general::rip_predicate(&mode, &sel), std::sync::Arc::new(rip_uuids.iter().cloned().collect()));
    let obs = Obstacles::with_fills(m, &rules, &*rip, true, fills);
    if let (Some(dir), Some(d)) = (&ra.diagnose, &res.diag) {
        std::fs::create_dir_all(dir)?;
        std::fs::write(dir.join("diagnose.json"), serde_json::to_vec_pretty(d)?)?;
    }
    let per = conn::unrouted(&obs, &res.routes, &sel, &BTreeMap::new());
    let mut nets = Map::new();
    for n in &sel {
        let r = res.routes.get(n);
        nets.insert(n.clone(), json!({"class": m.nets.get(n).map(|x| x.class.clone()), "unrouted": per.get(n).copied().unwrap_or(0),
            "routed": !per.contains_key(n), "segments": r.map(|x| x.segs.len()).unwrap_or(0), "vias": r.map(|x| x.vias.len()).unwrap_or(0),
            "length": r.map(|x| x.segs.iter().map(|s| crate::geom::dist(s.a, s.b)).sum::<f64>()).unwrap_or(0.0)}));
    }
    let mt = general::route_metrics(m, &*rip, &selset, &res.routes, per.values().sum(), per.len(), &pads, o.max_vias_per_pad);
    let mut report = res.report.clone();
    report["metrics"] = json!(mt);
    report["engine"] = json!("kopt-rs");
    report["pruned"] = json!(pruned.len());
    report["rip_uuids"] = json!(rip_uuids.len());
    if blockers {
        report["blocker_rounds"] = json!(rounds);
    }
    Ok((report, Some(Value::Object(nets)), None, make3(&res.routes, &mt, &rip_uuids)))
}

fn cmd_sweep(c: &Common, r: &RouteArgs, grid: &str, par: usize, per_time: f64, out: &PathBuf) -> i32 {
    let cfg = match Config::load(c.config.as_deref()) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("config: {e}");
            return 2;
        }
    };
    let m = match Model::load(&c.model) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("model {}: {e}", c.model.display());
            return 2;
        }
    };
    let combos = match sweep::parse_grid(grid) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("grid: {e}");
            return 2;
        }
    };
    let _ = std::fs::create_dir_all(out);
    let t0 = std::time::Instant::now();
    eprintln!("sweep: {} configurations, {} threads, {:.0}s each", combos.len(), par, per_time);
    let res = sweep::sweep(&m, &cfg, &r.opts(c.seed), &combos, out, par, per_time);
    for o in &res {
        println!("{}", serde_json::to_string(o).unwrap_or_default());
    }
    let _ = std::fs::write(out.join("sweep.json"), serde_json::to_string_pretty(&res).unwrap_or_default());
    eprintln!("sweep done in {:.1}s; best: {:?}", t0.elapsed().as_secs_f64(), res.first().map(|o| (o.unrouted, o.vias, o.length, &o.combo)));
    0
}

fn cmd_anneal(c: &Common, r: &RouteArgs, ao: sweep::AnnealOpts, out: &PathBuf) -> i32 {
    let cfg = match Config::load(c.config.as_deref()) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("config: {e}");
            return 2;
        }
    };
    let m = match Model::load(&c.model) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("model {}: {e}", c.model.display());
            return 2;
        }
    };
    let _ = std::fs::create_dir_all(out);
    let t0 = std::time::Instant::now();
    eprintln!("anneal: {} chains x {} steps, {:.0}s per evaluation, T0={} cooling={}", ao.chains, ao.steps, ao.per_time, ao.t0, ao.cooling);
    let res = sweep::anneal(&m, &cfg, &r.opts(c.seed), out, &ao);
    for o in res.iter().take(20) {
        println!("{}", serde_json::to_string(o).unwrap_or_default());
    }
    let _ = std::fs::write(out.join("anneal.json"), serde_json::to_string_pretty(&res).unwrap_or_default());
    eprintln!("anneal done in {:.1}s; best: {:?}", t0.elapsed().as_secs_f64(), res.first().map(|o| (o.unrouted, o.vias, o.length, &o.combo)));
    0
}

fn cmd_random(c: &Common, r: &RouteArgs, samples: usize, par: usize, per_time: f64, out: &PathBuf) -> i32 {
    let cfg = match Config::load(c.config.as_deref()) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("config: {e}");
            return 2;
        }
    };
    let m = match Model::load(&c.model) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("model {}: {e}", c.model.display());
            return 2;
        }
    };
    let _ = std::fs::create_dir_all(out);
    let t0 = std::time::Instant::now();
    let res = sweep::random_search(&m, &cfg, &r.opts(c.seed), out, samples, par, per_time, c.seed);
    let _ = std::fs::write(out.join("random.json"), serde_json::to_string_pretty(&res).unwrap_or_default());
    let base = res.iter().find(|o| o.desc == "default");
    eprintln!("random search done in {:.1}s", t0.elapsed().as_secs_f64());
    if let Some(b) = base {
        eprintln!("default: unrouted={} vias={} length={:.1}", b.unrouted, b.vias, b.length);
    }
    if let Some(b) = res.first() {
        eprintln!("best:    unrouted={} vias={} length={:.1}  {}", b.unrouted, b.vias, b.length, b.desc);
    }
    0
}

fn cmd_place(model: &std::path::Path, out: &std::path::Path, report: &std::path::Path, out_model: Option<&std::path::Path>, o: crate::place::PlaceOpts, sig: Option<crate::place::SignalOpts>, config: Option<&std::path::Path>) -> anyhow::Result<()> {
    let m = Model::load(model)?;
    let rules = Rules::new(&m, &Config::load(config)?);
    let (ed, rep, m2) = crate::place::run_with(&m, &rules, o, sig.as_ref())?;
    std::fs::write(out, serde_json::to_vec(&ed)?)?;
    std::fs::write(report, serde_json::to_vec_pretty(&rep)?)?;
    if let Some(p) = out_model {
        std::fs::write(p, serde_json::to_vec(&m2)?)?;
    }
    let sg = &rep["signal"];
    println!("{}", json!({"zone_unrouted_before": rep["zone_unrouted_before"], "zone_unrouted_after": rep["zone_unrouted_after"], "stats": rep["stats"], "edits": rep["edits"], "time_s": rep["time_s"],
        "signal": {"static_failed_before": sg["static_failed_before"], "static_failed_after": sg["static_failed_after"], "moves_accepted": sg["moves_accepted"], "time_s": sg["time_s"]}}));
    Ok(())
}

fn cmd_audit(model: &std::path::Path, out: &std::path::Path, blockers: Option<&std::path::Path>) -> anyhow::Result<()> {
    use crate::route::audit;
    let m = Model::load(model)?;
    let (worst, all_blk) = match blockers {
        Some(p) => audit::read_blockers(&serde_json::from_slice(&std::fs::read(p)?)?),
        None => (Default::default(), Default::default()),
    };
    let prefer: HashSet<String> = all_blk.iter().cloned().collect();
    let t0 = std::time::Instant::now();
    let a = audit::audit(&m, &prefer);
    let sel: HashSet<String> = general::select_nets(&m, &RouteOpts::default()).into_iter().collect();
    let cls = |u: &str| a.class_of(u).map(|c| serde_json::to_value(c).unwrap());
    // blockers: worst blocker per failed net (kind, class when it is an existing track/via), and all blocker items
    let mut worst_by: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    let mut worst_rows = vec![];
    for (n, w) in &worst {
        let kind = w["kind"].as_str().unwrap_or("?").to_string();
        let c = w["uuid"].as_str().and_then(|u| cls(u)).and_then(|v| v.as_str().map(|x| x.to_string())).unwrap_or_else(|| "n/a".into());
        *worst_by.entry(kind.clone()).or_default().entry(c.clone()).or_default() += 1;
        worst_rows.push(json!({"net": n, "kind": kind, "uuid": w["uuid"], "class": c, "prune": w["uuid"].as_str().map(|u| a.items.iter().any(|i| i.uuid == u && i.prune))}));
    }
    let mut all_by: BTreeMap<String, usize> = BTreeMap::new();
    let mut all_prune = 0;
    for u in &all_blk {
        let c = cls(u).and_then(|v| v.as_str().map(|x| x.to_string())).unwrap_or_else(|| "not_in_model".into());
        *all_by.entry(c).or_default() += 1;
        if a.items.iter().any(|i| &i.uuid == u && i.prune) {
            all_prune += 1;
        }
    }
    let res = json!({
        "model": model.display().to_string(),
        "tracks": m.tracks.len(), "vias": m.vias.len(),
        "all": a.counts(&|_| true),
        "selected_nets": a.counts(&|i| sel.contains(&i.net)),
        "zone_nets": a.counts(&|i| i.zone_net),
        "other_nets": a.counts(&|i| !i.zone_net && !sel.contains(&i.net)),
        "blockers": {"source": blockers.map(|p| p.display().to_string()), "worst_per_net": worst_by, "worst_rows": worst_rows,
                      "all_blocker_items": all_blk.len(), "all_by_class": all_by, "all_in_prune_set": all_prune},
        "prune_uuids": a.prune_uuids(),
        "items": a.items,
        "time_s": (t0.elapsed().as_secs_f64() * 100.0).round() / 100.0,
    });
    std::fs::write(out, serde_json::to_vec_pretty(&res)?)?;
    println!("{}", serde_json::to_string_pretty(&json!({"all": res["all"], "selected_nets": res["selected_nets"], "zone_nets": res["zone_nets"],
        "other_nets": res["other_nets"], "blockers": {"worst_per_net": res["blockers"]["worst_per_net"], "all_by_class": res["blockers"]["all_by_class"],
        "all_in_prune_set": all_prune}, "time_s": res["time_s"]}))?);
    Ok(())
}

/// Defaults that `place` / `diagnose-regions` derive from the board when a flag is omitted (no board-specific
/// constants): the routing layers (`zoo::derive::routing_layers`: every copper layer but planes) and the legal
/// through vias of the default net class (`fanout_v3::via_sizes`: the class via raised to the board minimums,
/// then the smallest legal via).
struct BoardDefaults {
    layers: Vec<String>,
    vias: Vec<(f64, f64)>,
    /// the default class via (legalised), for boards whose rules allow no through via
    class_via: (f64, f64),
}

impl BoardDefaults {
    fn of(m: &Model, cfg: &Config) -> BoardDefaults {
        let rules = Rules::new(m, cfg);
        BoardDefaults { layers: crate::zoo::derive::routing_layers(m), vias: crate::zoo::stages::fanout_v3::via_sizes(m, &rules, ""), class_via: rules.via("") }
    }
    /// the smallest legal through via (d, drill); the class via when no through via is legal
    fn smallest_via(&self) -> (f64, f64) {
        self.vias.iter().copied().min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1))).unwrap_or(self.class_via)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Omitted `--layers` / via flags come from the board: its routing layers and its legal through vias.
    #[test]
    fn board_defaults_come_from_the_board() {
        for (name, m) in crate::zoo::fixtures::all() {
            let d = BoardDefaults::of(&m, &Config::default());
            assert_eq!(d.layers, crate::zoo::derive::routing_layers(&m), "{name}");
            assert!(!d.layers.is_empty(), "{name}");
            let v = d.smallest_via();
            assert!(v.0 > v.1 && v.1 > 0.0, "{name}: {v:?}");
            assert!(d.vias.iter().all(|x| x.0 >= v.0), "{name}: {:?}", d.vias);
        }
    }
}
