//! In-process hyperparameter sweep for the general (PathFinder) router.
//!
//! Each configuration of the grid runs as its own routing job. Up to `par` jobs run at once on scoped OS threads
//! inside this one process. Nothing is shared between jobs except the read-only model and kopt.toml config: each
//! lane (thread) owns its jobs, every job builds its own rules, obstacle model and runner, and results come back
//! through the thread join (no mutex, no atomic work counter).
//!
//! Grid syntax:  "pres_fac=0.5,1,2;hist_fac=1,3"   (cartesian product of the axes)
//! Axes: pres_fac, pres_growth, hist_fac, via_cost, bend_cost, iterations, pitch.
//! Ranking: (unrouted connections, vias, length), the same order as the router's own rank without DRC.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{anyhow, bail, Result};
use serde::Serialize;

use crate::config::Config;
use crate::model::Model;
use crate::obstacles::Obstacles;
use crate::route::conn;
use crate::route::general::{self, Edits, RouteOpts};
use crate::rules::Rules;
use crate::runner::Runner;

pub type Combo = Vec<(String, f64)>;

/// Runs `f` over `items` on `par` lanes (scoped threads). Item i goes to lane i % par and each lane runs its items in
/// order, so no lane shares anything with another; results are returned lane by lane. Every job has a fixed time
/// budget, so a static split balances the lanes as well as a shared queue would.
fn fan_out<T: Send, R: Send>(items: Vec<T>, par: usize, f: impl Fn(usize, T) -> R + Sync) -> Vec<R> {
    let n = par.max(1).min(items.len().max(1));
    let mut lanes: Vec<Vec<(usize, T)>> = (0..n).map(|_| Vec::new()).collect();
    for (i, it) in items.into_iter().enumerate() {
        lanes[i % n].push((i, it));
    }
    let f = &f;
    std::thread::scope(|s| {
        let hs: Vec<_> = lanes
            .into_iter()
            .map(|lane| s.spawn(move || lane.into_iter().map(|(i, it)| f(i, it)).collect::<Vec<R>>()))
            .collect();
        hs.into_iter().flat_map(|h| h.join().expect("sweep lane panicked")).collect()
    })
}

/// Cartesian product of "key=v1,v2;key2=v3" axes. An empty spec gives one empty combination.
pub fn parse_grid(spec: &str) -> Result<Vec<Combo>> {
    let mut combos: Vec<Combo> = vec![vec![]];
    for part in spec.split(';').map(str::trim).filter(|s| !s.is_empty()) {
        let (k, v) = part.split_once('=').ok_or_else(|| anyhow!("bad sweep axis '{part}' (want key=v1,v2)"))?;
        let vals: Vec<f64> = v.split(',').map(|x| x.trim().parse::<f64>()).collect::<std::result::Result<_, _>>()
            .map_err(|e| anyhow!("axis '{k}': {e}"))?;
        let mut next = Vec::with_capacity(combos.len() * vals.len());
        for c in &combos {
            for &val in &vals {
                let mut c2 = c.clone();
                c2.push((k.trim().to_string(), val));
                next.push(c2);
            }
        }
        combos = next;
    }
    Ok(combos)
}

/// Set one router option from a sweep axis.
pub fn apply(o: &mut RouteOpts, key: &str, v: f64) -> Result<()> {
    match key {
        "pres_fac" => o.pres_fac = v,
        "pres_growth" => o.pres_growth = v,
        "hist_fac" => o.hist_fac = v,
        "via_cost" => o.via_cost = v,
        "bend_cost" => o.bend_cost = v,
        "iterations" => o.iterations = v as usize,
        "pitch" => o.pitch = Some(v),
        other => bail!("unknown sweep axis '{other}'"),
    }
    Ok(())
}

#[derive(Serialize, Clone, Debug)]
pub struct Outcome {
    pub config: usize,
    pub desc: String,
    pub combo: Vec<(String, f64)>,
    pub unrouted: usize,
    pub vias: usize,
    pub length: f64,
    pub stop_reason: Option<String>,
}

/// One routing job: build everything fresh on the calling thread and route with the combo's options.
fn run_one(m: &Model, cfg: &Config, base: &RouteOpts, idx: usize, combo: &Combo, work: &Path, time_limit: f64) -> Result<Outcome> {
    let mut o = base.clone();
    for (k, v) in combo {
        apply(&mut o, k, *v)?;
    }
    let desc = combo.iter().map(|(k, v)| format!("{k}={v:.3}")).collect::<Vec<_>>().join(" ");
    run_opts(m, cfg, &o, idx, desc, combo.clone(), work, time_limit)
}

/// Route once with fully specified options (any algorithm / hyperparameter combination).
pub fn run_opts(m: &Model, cfg: &Config, o: &RouteOpts, idx: usize, desc: String, combo: Combo, work: &Path, time_limit: f64) -> Result<Outcome> {
    let o = o.clone();
    let rules = Rules::new(m, cfg);
    let sel = general::select_nets(m, &o);
    if sel.is_empty() {
        bail!("no nets selected");
    }
    let rip = general::rip_predicate(&o.rip, &sel);
    let obs = Obstacles::new(m, &rules, &*rip, true);
    let mut layers: Vec<String> = o
        .layers
        .as_deref()
        .map(|s| s.split(',').filter(|x| !x.is_empty()).map(|x| x.to_string()).collect())
        .unwrap_or_default();
    if layers.is_empty() {
        layers = m.layer_names();
    }
    let mut run = Runner::new(work, None, time_limit, 60.0, 30.0, None, true)?;
    let make = |_: &_, _: &_| Edits::default();
    let res = general::route(m, &rules, &obs, &sel, &layers, &o, &mut run, &*rip, m.outline_bbox, &make);
    let per: BTreeMap<String, usize> = conn::unrouted(&obs, &res.routes, &sel, &BTreeMap::new());
    let unrouted: usize = per.values().sum();
    let vias: usize = res.routes.values().map(|r| r.vias.len()).sum();
    let length: f64 = res
        .routes
        .values()
        .flat_map(|r| r.segs.iter())
        .map(|s| crate::geom::dist(s.a, s.b))
        .sum();
    run.close();
    Ok(Outcome {
        config: idx,
        desc,
        combo,
        unrouted,
        vias,
        length,
        stop_reason: run.final_reason.clone(),
    })
}

/// Run all combinations, at most `par` at a time, in scoped threads of this process. Results sorted best first.
pub fn sweep(m: &Model, cfg: &Config, base: &RouteOpts, combos: &[Combo], out_dir: &Path, par: usize, time_limit: f64) -> Vec<Outcome> {
    let mut v: Vec<Outcome> = fan_out(combos.iter().enumerate().collect(), par, |_, (i, combo)| {
        let work = out_dir.join(format!("cfg{i:03}"));
        match run_one(m, cfg, base, i, combo, &work, time_limit) {
            Ok(o) => Some(o),
            Err(e) => {
                eprintln!("config {i} {combo:?}: {e}");
                None
            }
        }
    })
    .into_iter()
    .flatten()
    .collect();
    v.sort_by(|a, b| {
        (a.unrouted, a.vias)
            .cmp(&(b.unrouted, b.vias))
            .then(a.length.partial_cmp(&b.length).unwrap_or(std::cmp::Ordering::Equal))
    });
    v
}

// ---------------------------------------------------------------- simulated annealing over router hyperparameters

/// Search-space bounds: (name, lo, hi, log-scale).
const SPACE: [(&str, f64, f64, bool); 5] = [
    ("pres_fac", 0.1, 10.0, true),
    ("pres_growth", 1.05, 4.0, true),
    ("hist_fac", 0.1, 10.0, true),
    ("via_cost", 1.0, 50.0, true),
    ("bend_cost", 0.01, 2.0, true),
];

/// Small deterministic PRNG (xorshift64*), so no extra crate is needed.
pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// uniform in [0, 1)
    pub fn unif(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// standard normal (Box-Muller)
    pub fn normal(&mut self) -> f64 {
        let u1 = self.unif().max(1e-12);
        let u2 = self.unif();
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }
}

/// Scalar cost to minimise: unrouted connections dominate, then vias, then length (as a tie-break).
pub fn cost(o: &Outcome) -> f64 {
    o.unrouted as f64 + 0.05 * o.vias as f64 + 1e-4 * o.length
}

/// Perturb every parameter with a Gaussian step in its (log or linear) space; clamp to bounds.
fn neighbour(x: &[f64; 5], rng: &mut Rng, scale: f64) -> [f64; 5] {
    let mut y = *x;
    for (i, &(_, lo, hi, log)) in SPACE.iter().enumerate() {
        if log {
            let v = (y[i].ln() + scale * rng.normal()).clamp(lo.ln(), hi.ln());
            y[i] = v.exp();
        } else {
            y[i] = (y[i] + scale * (hi - lo) * rng.normal()).clamp(lo, hi);
        }
    }
    y
}

fn to_combo(x: &[f64; 5]) -> Combo {
    SPACE.iter().zip(x.iter()).map(|(s, &v)| (s.0.to_string(), v)).collect()
}

#[derive(Clone, Debug)]
pub struct AnnealOpts {
    pub chains: usize,
    pub steps: usize,
    pub per_time: f64,
    pub t0: f64,
    pub cooling: f64,
    pub step_scale: f64,
    pub seed: u64,
}

/// Simulated annealing: independent chains run on scoped threads of this process. Each chain starts from the
/// router's default hyperparameters, proposes Gaussian moves, accepts worse moves with probability
/// exp(-delta/T) and cools T geometrically. Returns every evaluation, best first.
pub fn anneal(m: &Model, cfg: &Config, base: &RouteOpts, out_dir: &Path, o: &AnnealOpts) -> Vec<Outcome> {
    let start = [base.pres_fac, base.pres_growth, base.hist_fac, base.via_cost, base.bend_cost];
    let chains: Vec<usize> = (0..o.chains.max(1)).collect();
    // one lane per chain; each chain returns its own evaluations
    let mut v: Vec<Outcome> = fan_out(chains.clone(), chains.len(), |_, c| {
        let mut all = Vec::new();
        let mut rng = Rng::new(o.seed.wrapping_add(c as u64 * 7919));
        let mut x = start;
        let mut cur: Option<f64> = None;
        let mut temp = o.t0;
        for step in 0..=o.steps {
            let cand = if cur.is_none() { x } else { neighbour(&x, &mut rng, o.step_scale) };
            let idx = c * 100_000 + step;
            let work = out_dir.join(format!("chain{c:02}_s{step:04}"));
            let out = match run_one(m, cfg, base, idx, &to_combo(&cand), &work, o.per_time) {
                Ok(out) => out,
                Err(e) => {
                    eprintln!("chain {c} step {step}: {e}");
                    continue;
                }
            };
            let f = cost(&out);
            let accept = match cur {
                None => true,
                Some(fc) => f <= fc || rng.unif() < (-(f - fc) / temp.max(1e-9)).exp(),
            };
            eprintln!("chain {c} step {step:3} T={temp:7.3} cost={f:9.3} unrouted={} vias={} {} {}",
                out.unrouted, out.vias,
                if accept { "accept" } else { "reject" },
                if cur.is_none() { "(start)" } else { "" });
            if accept {
                x = cand;
                cur = Some(f);
            }
            all.push(out);
            temp *= o.cooling;
        }
        all
    })
    .into_iter()
    .flatten()
    .collect();
    v.sort_by(|a, b| cost(a).partial_cmp(&cost(b)).unwrap_or(std::cmp::Ordering::Equal));
    v
}


// ---------------------------------------------------------------- random search over router configurations

/// Random search: samples whole configurations (continuous hyperparameters plus structural choices: per-layer
/// preferred directions and grid pitch), routes them on scoped threads, and ranks them with the default first.
pub fn random_search(m: &Model, cfg: &Config, base: &RouteOpts, out_dir: &Path, n: usize, par: usize, per_time: f64, seed: u64) -> Vec<Outcome> {
    const DIRS: [Option<&str>; 4] = [
        None,
        Some("F.Cu=h,In1.Cu=v,In4.Cu=h,B.Cu=v"),
        Some("F.Cu=v,In1.Cu=h,In4.Cu=v,B.Cu=h"),
        Some("F.Cu=h,In1.Cu=h,In4.Cu=h,B.Cu=h"),
    ];
    const PITCH: [Option<f64>; 4] = [None, Some(0.08), Some(0.095), Some(0.12)];
    let mut rng = Rng::new(seed);
    let mut cands: Vec<(RouteOpts, String)> = vec![(base.clone(), "default".to_string())];
    for _ in 0..n {
        let mut o = base.clone();
        o.pres_growth = 1.3 + 1.7 * rng.unif();
        o.hist_fac = (0.3f64.ln() + (3.0f64.ln() - 0.3f64.ln()) * rng.unif()).exp();
        o.via_cost = (3.0f64.ln() + (30.0f64.ln() - 3.0f64.ln()) * rng.unif()).exp();
        o.bend_cost = 0.1 + 0.9 * rng.unif();
        let di = (rng.next_u64() % DIRS.len() as u64) as usize;
        let pi = (rng.next_u64() % PITCH.len() as u64) as usize;
        o.layer_dirs = DIRS[di].map(|s| s.to_string());
        o.pitch = PITCH[pi];
        let desc = format!(
            "pg={:.2} hf={:.2} vc={:.1} bc={:.2} dirs={} pitch={}",
            o.pres_growth, o.hist_fac, o.via_cost, o.bend_cost,
            DIRS[di].unwrap_or("none"),
            o.pitch.map(|p| format!("{p}")).unwrap_or_else(|| "auto".into())
        );
        cands.push((o, desc));
    }
    let mut v: Vec<Outcome> = fan_out(cands, par, |i, (o, desc)| {
        let work = out_dir.join(format!("rand{i:03}"));
        match run_opts(m, cfg, &o, i, desc.clone(), Vec::new(), &work, per_time) {
            Ok(out) => {
                eprintln!("[{i:2}] unrouted={:4} vias={:4} length={:9.1}  {}", out.unrouted, out.vias, out.length, desc);
                Some(out)
            }
            Err(e) => {
                eprintln!("[{i}] {desc}: {e}");
                None
            }
        }
    })
    .into_iter()
    .flatten()
    .collect();
    v.sort_by(|a, b| cost(a).partial_cmp(&cost(b)).unwrap_or(std::cmp::Ordering::Equal));
    v
}
