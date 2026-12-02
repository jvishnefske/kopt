//! Trial telemetry (port of kopt/telemetry.py, schema 1): every run writes one trial record that
//! `kopt telemetry list|export` (python) reads unchanged.
//!
//!   $KOPT_TELEMETRY (default $XDG_DATA_HOME/kopt/telemetry = ~/.local/share/kopt/telemetry)
//!     trials.jsonl, trials/<id>/trial.json, progress.jsonl.gz, nets.json.gz, moves.json.gz

use flate2::write::GzEncoder;
use serde_json::{json, Map, Value};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use crate::config::Config;
use crate::model::Model;
use crate::rank::Metrics;
use crate::rules::Rules;

pub const SCHEMA: i64 = 1;

pub fn store_dir() -> Option<PathBuf> {
    match std::env::var("KOPT_TELEMETRY") {
        Ok(v) if ["off", "0", "no", "false"].contains(&v.to_lowercase().as_str()) => None,
        Ok(v) if !v.is_empty() => Some(PathBuf::from(v)),
        _ => {
            let base = std::env::var("XDG_DATA_HOME").map(PathBuf::from).unwrap_or_else(|_| {
                PathBuf::from(std::env::var("HOME").unwrap_or_else(|_| ".".into())).join(".local/share")
            });
            Some(base.join("kopt").join("telemetry"))
        }
    }
}

pub fn sha256_file(p: &Path) -> Option<String> {
    let b = fs::read(p).ok()?;
    let mut h = Sha256::new();
    h.update(&b);
    Some(format!("{:x}", h.finalize()))
}

/// UTC civil time from the unix clock (no chrono dependency).
fn civil(secs: i64) -> (i64, u32, u32, u32, u32, u32) {
    let days = secs.div_euclid(86400);
    let rem = secs.rem_euclid(86400);
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d, (rem / 3600) as u32, ((rem % 3600) / 60) as u32, (rem % 60) as u32)
}

fn now_secs() -> i64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0)
}

pub fn iso_now() -> String {
    let (y, mo, d, h, mi, s) = civil(now_secs());
    format!("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}", y, mo, d, h, mi, s)
}

fn trial_id() -> String {
    let (y, mo, d, h, mi, s) = civil(now_secs());
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.subsec_nanos()).unwrap_or(0);
    let mut hsh = Sha256::new();
    hsh.update(format!("{}{}{}", nanos, std::process::id(), now_secs()));
    let hex = format!("{:x}", hsh.finalize());
    format!("{:04}{:02}{:02}T{:02}{:02}{:02}-{}", y, mo, d, h, mi, s, &hex[..8])
}

/// (self cpu s, children cpu s, peak rss MB) from /proc.
pub fn cpu_times() -> (f64, f64, f64) {
    let stat = fs::read_to_string("/proc/self/stat").unwrap_or_default();
    let after = stat.rsplit_once(')').map(|x| x.1).unwrap_or("");
    let f: Vec<f64> = after.split_whitespace().map(|x| x.parse().unwrap_or(0.0)).collect();
    // fields after ')' start at field 3 (state); utime=14, stime=15, cutime=16, cstime=17 (1-based)
    let g = |i: usize| f.get(i - 3).copied().unwrap_or(0.0) / 100.0;
    let rss = fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| s.lines().find(|l| l.starts_with("VmHWM")).and_then(|l| l.split_whitespace().nth(1).and_then(|x| x.parse::<f64>().ok())))
        .unwrap_or(0.0)
        / 1024.0;
    (g(14) + g(15), g(16) + g(17), (rss * 10.0).round() / 10.0)
}

fn numeric(m: &Metrics) -> Value {
    Value::Object(m.iter().filter(|(k, _)| !k.starts_with('_')).map(|(k, v)| (k.clone(), json!(v))).collect())
}

/// Board features that make trials comparable across projects (same keys as the python version).
pub fn instance_features(m: &Model, cfg: &Config) -> Map<String, Value> {
    let mut f = Map::new();
    let [x0, y0, x1, y1] = m.outline_bbox;
    let (w, h) = (x1 - x0, y1 - y0);
    f.insert("width".into(), json!((w * 1000.0).round() / 1000.0));
    f.insert("height".into(), json!((h * 1000.0).round() / 1000.0));
    f.insert("area".into(), json!((w * h * 100.0).round() / 100.0));
    f.insert("outlines".into(), json!(m.outline.len()));
    f.insert("outline_vertices".into(), json!(m.outline.iter().map(|o| o.outer.len()).sum::<usize>()));
    f.insert("layers".into(), json!(m.layers.len()));
    f.insert("thickness".into(), json!(m.thickness));
    let npads: Vec<usize> = m.footprints.iter().map(|fp| fp.pads.len()).collect();
    let pads: usize = npads.iter().sum();
    f.insert("footprints".into(), json!(m.footprints.len()));
    f.insert("pads".into(), json!(pads));
    f.insert("max_pads".into(), json!(npads.iter().max().copied().unwrap_or(0)));
    f.insert("smd".into(), json!(m.footprints.iter().filter(|fp| fp.attrs.smd).count()));
    f.insert("tht".into(), json!(m.footprints.iter().filter(|fp| fp.attrs.tht).count()));
    f.insert("bottom".into(), json!(m.footprints.iter().filter(|fp| fp.side == "B").count()));
    f.insert("locked".into(), json!(m.footprints.iter().filter(|fp| fp.locked).count()));
    f.insert("pad_density_cm2".into(), json!(((pads as f64) / (w * h / 100.0).max(1e-9) * 1000.0).round() / 1000.0));
    let (mut big, mut fine) = (0, 0);
    let mut pitches = vec![];
    for fp in &m.footprints {
        let mut ps: Vec<(f64, f64)> = fp.pads.iter().filter(|p| !p.layers.is_empty()).map(|p| (p.x, p.y)).collect();
        if ps.len() < 2 {
            continue;
        }
        ps.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mut best = f64::INFINITY;
        for i in 0..ps.len() {
            for j in (i + 1)..(i + 12).min(ps.len()) {
                best = best.min(crate::geom::dist(ps[i], ps[j]));
            }
        }
        if best.is_finite() {
            pitches.push(best);
            if best <= 0.5 + 1e-6 {
                fine += 1;
            }
        }
        let xs: BTreeSet<i64> = ps.iter().map(|p| (p.0 * 100.0).round() as i64).collect();
        let ys: BTreeSet<i64> = ps.iter().map(|p| (p.1 * 100.0).round() as i64).collect();
        if ps.len() >= 36 && xs.len() >= 6 && ys.len() >= 6 {
            big += 1;
        }
    }
    f.insert("area_array_parts".into(), json!(big));
    f.insert("fine_pitch_parts".into(), json!(fine));
    f.insert("min_pitch".into(), json!(pitches.iter().cloned().fold(f64::INFINITY, f64::min).min(1e9)));
    let pc = m.pad_counts();
    let mut fan: Vec<usize> = pc.values().filter(|&&k| k >= 2).cloned().collect();
    fan.sort();
    let zn = m.zone_nets();
    f.insert("nets".into(), json!(m.nets.len()));
    f.insert("nets_multi".into(), json!(fan.len()));
    f.insert("zone_nets".into(), json!(pc.iter().filter(|(n, &k)| k >= 2 && zn.contains(*n)).count()));
    f.insert("two_pin_nets".into(), json!(fan.iter().filter(|&&k| k == 2).count()));
    f.insert("max_fanout".into(), json!(fan.last().copied().unwrap_or(0)));
    f.insert("mean_fanout".into(), json!(if fan.is_empty() { 0.0 } else { fan.iter().sum::<usize>() as f64 / fan.len() as f64 }));
    f.insert("connections".into(), json!(fan.iter().map(|k| k - 1).sum::<usize>()));
    f.insert("netclasses".into(), json!(m.netclasses.len()));
    let r = Rules::new(m, cfg);
    let nets: Vec<&String> = m.nets.keys().collect();
    if !nets.is_empty() {
        f.insert("min_clearance".into(), json!(nets.iter().map(|n| r.clearance(Some(n), None)).fold(f64::INFINITY, f64::min)));
        f.insert("min_track".into(), json!(nets.iter().map(|n| r.width(n)).fold(f64::INFINITY, f64::min)));
        f.insert("min_via".into(), json!(nets.iter().map(|n| r.via(n).0).fold(f64::INFINITY, f64::min)));
    }
    f.insert("via_types".into(), json!(r.via_types.join(",")));
    f.insert("copper_edge".into(), json!(r.copper_edge));
    f.insert("hole_clearance".into(), json!(r.hole_clearance));
    let names: BTreeSet<&str> = m.nets.keys().map(|s| s.as_str()).collect();
    let dp = names.iter().filter(|n| n.ends_with("_P") && names.contains(format!("{}_N", &n[..n.len() - 2]).as_str())).count();
    f.insert("diff_pairs".into(), json!(dp));
    f.insert("rule_areas".into(), json!(m.rule_areas.len()));
    f.insert("zones".into(), json!(m.zones.len()));
    f.insert("tracks".into(), json!(m.tracks.len()));
    f.insert("vias".into(), json!(m.vias.len()));
    let hp = hpwl(m);
    f.insert("hpwl".into(), json!(hp));
    f.insert("hpwl_density".into(), json!(((hp / (w * h).max(1e-9)) * 10000.0).round() / 10000.0));
    f
}

pub fn hpwl(m: &Model) -> f64 {
    let mut pts: BTreeMap<&str, Vec<(f64, f64)>> = BTreeMap::new();
    for f in &m.footprints {
        for p in &f.pads {
            if !p.net.is_empty() {
                pts.entry(&p.net).or_default().push((p.x, p.y));
            }
        }
    }
    let mut tot = 0.0;
    for ps in pts.values() {
        if ps.len() < 2 {
            continue;
        }
        let (mut a, mut b, mut c, mut d) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for p in ps {
            a = a.min(p.0);
            b = b.max(p.0);
            c = c.min(p.1);
            d = d.max(p.1);
        }
        tot += (b - a) + (d - c);
    }
    (tot * 10000.0).round() / 10000.0
}

pub struct Trial {
    pub root: Option<PathBuf>,
    pub id: String,
    t0: Instant,
    cpu0: (f64, f64, f64),
    pub rec: Map<String, Value>,
    pub work: Option<PathBuf>,
    curve: Vec<Value>,
    events: BTreeMap<String, u64>,
}

impl Trial {
    pub fn new(cmd: &str, argv: &[String], params: Value, explicit: Vec<String>) -> Trial {
        let mut rec = Map::new();
        let id = trial_id();
        rec.insert("schema".into(), json!(SCHEMA));
        rec.insert("id".into(), json!(id));
        rec.insert("started".into(), json!(iso_now()));
        rec.insert("parent".into(), json!(std::env::var("KOPT_PARENT_TRIAL").ok()));
        let mut group = Map::new();
        for (k, e) in [("step", "KOPT_PIPELINE_STEP"), ("variant", "KOPT_VARIANT"), ("run", "KOPT_PIPELINE_RUN")] {
            if let Ok(v) = std::env::var(e) {
                group.insert(k.into(), json!(v));
            }
        }
        rec.insert("group".into(), Value::Object(group));
        rec.insert("cmd".into(), json!(cmd));
        rec.insert("argv".into(), json!(argv));
        rec.insert("params".into(), params);
        rec.insert("params_explicit".into(), json!(explicit));
        rec.insert("engine".into(), json!("kopt-rs"));
        Trial { root: store_dir(), id, t0: Instant::now(), cpu0: cpu_times(), rec, work: None, curve: vec![], events: BTreeMap::new() }
    }

    pub fn set_context(&mut self, m: &Model, cfg: &Config, model_path: &Path, work: &Path) {
        self.work = Some(work.to_path_buf());
        let blob = cfg.raw.clone().unwrap_or(Value::Null);
        let mut h = Sha256::new();
        h.update(blob.to_string());
        self.rec.insert("config".into(), json!({"path": cfg.path, "sha256": format!("{:x}", h.finalize()), "values": blob}));
        let board = Path::new(&m.board);
        self.rec.insert("project".into(), json!({"model": model_path.display().to_string(), "board": m.board,
            "work": work.display().to_string(), "board_sha256": if board.exists() { sha256_file(board) } else { sha256_file(model_path) }}));
        self.rec.insert("instance".into(), Value::Object(instance_features(m, cfg)));
        self.rec.insert(
            "env".into(),
            json!({"kopt": env!("CARGO_PKG_VERSION"), "engine": "kopt-rs", "cpu_count": std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1),
                   "rayon_threads": rayon::current_num_threads(), "platform": std::env::consts::OS, "kicad": m.kicad}),
        );
    }

    pub fn set_instance_extra(&mut self, k: &str, v: Value) {
        if let Some(Value::Object(i)) = self.rec.get_mut("instance") {
            i.insert(k.into(), v);
        }
    }

    pub fn attach(&mut self, order: &[(String, f64)]) {
        let o: Vec<String> = order.iter().map(|(n, s)| if *s < 0.0 { format!("-{}", n) } else { n.clone() }).collect();
        self.rec.insert("rank_order".into(), json!(o));
    }

    pub fn on_event(&mut self, e: &str) {
        *self.events.entry(e.to_string()).or_insert(0) += 1;
    }

    pub fn on_offer(&mut self, verdict: &str, key: &[f64], m: &Metrics, label: &str, t: f64) {
        let (s, c, _) = cpu_times();
        let cpu = s + c - self.cpu0.0 - self.cpu0.1;
        self.curve.push(json!({"t": (t * 1000.0).round() / 1000.0, "cpu": (cpu * 1000.0).round() / 1000.0, "event": verdict,
                               "key": key, "label": label, "metrics": numeric(m)}));
    }

    pub fn on_rescore(&mut self, key: &[f64], m: &Metrics, t: f64) {
        self.curve.push(json!({"t": (t * 1000.0).round() / 1000.0, "event": "rescore", "key": key, "metrics": numeric(m)}));
    }

    pub fn on_job(&mut self, job: Value) {
        self.rec.entry("jobs").or_insert(json!([])).as_array_mut().unwrap().push(job);
    }

    /// Write the record. `result` holds stop_reason, best_key, best_metrics, ... ;
    /// `nets` (per-net outcomes) and `moves` go to gzipped side files.
    pub fn finish(&mut self, exit_code: i32, error: Option<String>, result: Map<String, Value>, nets: Option<Value>, moves: Option<Value>) -> Option<PathBuf> {
        let root = self.root.clone()?;
        let (s, c, rss) = cpu_times();
        self.rec.insert("ended".into(), json!(iso_now()));
        self.rec.insert("exit_code".into(), json!(exit_code));
        let status = if crate::runner::interrupted() { "interrupted" } else if error.is_some() { "error" } else if exit_code == 0 { "ok" } else { "fail" };
        self.rec.insert("status".into(), json!(status));
        if let Some(e) = error {
            self.rec.insert("error".into(), json!(e));
        }
        self.rec.insert("resources".into(), json!({"wall": (self.t0.elapsed().as_secs_f64() * 1000.0).round() / 1000.0,
            "cpu_self": ((s - self.cpu0.0) * 1000.0).round() / 1000.0, "cpu_children": ((c - self.cpu0.1) * 1000.0).round() / 1000.0,
            "rss_self_mb": rss, "rss_children_mb": 0.0}));
        self.rec.insert("curve".into(), json!(self.curve));
        self.rec.entry("jobs").or_insert(json!([]));
        self.rec.insert("events".into(), json!(self.events));
        let mut result = result;
        if let Some(Value::Object(n)) = &nets {
            result.insert("nets_routed".into(), json!(n.values().filter(|v| v["routed"].as_bool() == Some(true)).count()));
            result.insert("nets_total".into(), json!(n.len()));
        }
        if let Some(Value::Object(mv)) = &moves {
            result.insert("footprints_moved".into(), json!(mv.len()));
        }
        self.rec.insert("result".into(), Value::Object(result));
        let tdir = root.join("trials").join(&self.id);
        fs::create_dir_all(&tdir).ok()?;
        if let Some(n) = nets {
            gz(&tdir.join("nets.json.gz"), &n);
        }
        if let Some(mv) = moves {
            gz(&tdir.join("moves.json.gz"), &mv);
        }
        if let Some(w) = &self.work {
            if let Ok(b) = fs::read(w.join("progress.jsonl")) {
                if let Ok(f) = fs::File::create(tdir.join("progress.jsonl.gz")) {
                    let mut e = GzEncoder::new(f, flate2::Compression::default());
                    let _ = e.write_all(&b);
                    let _ = e.finish();
                }
            }
            let _ = fs::write(w.join("trial.json"), json!({"id": self.id, "store": tdir}).to_string());
        }
        let tmp = tdir.join("trial.json.tmp");
        fs::write(&tmp, serde_json::to_vec_pretty(&Value::Object(self.rec.clone())).ok()?).ok()?;
        fs::rename(&tmp, tdir.join("trial.json")).ok()?;
        let r = &self.rec["result"];
        let summary = json!({"id": self.id, "parent": self.rec["parent"], "group": self.rec["group"], "cmd": self.rec["cmd"],
            "status": status, "started": self.rec["started"], "wall": self.rec["resources"]["wall"],
            "board_sha256": self.rec.get("project").map(|p| p["board_sha256"].clone()), "best_key": r.get("best_key"),
            "stop_reason": r.get("stop_reason"), "engine": "kopt-rs"});
        let mut f = fs::OpenOptions::new().create(true).append(true).open(root.join("trials.jsonl")).ok()?;
        writeln!(f, "{}", summary).ok()?;
        Some(tdir)
    }
}

fn gz(p: &Path, v: &Value) {
    if let Ok(f) = fs::File::create(p) {
        let mut e = GzEncoder::new(f, flate2::Compression::default());
        let _ = e.write_all(v.to_string().as_bytes());
        let _ = e.finish();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn civil_time() {
        assert_eq!(civil(0), (1970, 1, 1, 0, 0, 0));
        assert_eq!(civil(951782400), (2000, 2, 29, 0, 0, 0));
    }
    #[test]
    fn writes_python_compatible_record() {
        let d = std::env::temp_dir().join(format!("kopt-rs-tel-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        let mut t = Trial::new("route", &["route".into()], json!({"via_cost": 7.0}), vec!["via_cost".into()]);
        t.root = Some(d.clone());
        let m = crate::obstacles::tests::syn_model();
        t.set_context(&m, &Config::default(), Path::new("model.json"), &d.join("w"));
        let mm: Metrics = [("unrouted".to_string(), 0.0)].into_iter().collect();
        t.on_offer("improved", &[0.0], &mm, "x", 0.5);
        let mut r = Map::new();
        r.insert("stop_reason".into(), json!("done"));
        let td = t.finish(0, None, r, Some(json!({"SIG1": {"routed": true}})), None).unwrap();
        let rec: Value = serde_json::from_str(&fs::read_to_string(td.join("trial.json")).unwrap()).unwrap();
        for k in ["schema", "id", "params", "params_explicit", "instance", "env", "curve", "result", "resources", "status"] {
            assert!(rec.get(k).is_some(), "{}", k);
        }
        assert_eq!(rec["result"]["nets_routed"], json!(1));
        assert_eq!(rec["instance"]["footprints"], json!(2));
        assert!(fs::read_to_string(d.join("trials.jsonl")).unwrap().contains(&t.id));
    }
}
