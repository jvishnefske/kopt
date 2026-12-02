//! Anytime loop machinery (port of kopt/runner.py).
//!
//!  * time slicing: `slice()` never exceeds --tick (no silent call longer than one tick)
//!  * heartbeat: the writer thread writes a line at least every --progress s
//!  * no shared state: the progress file, phase and best key are owned by the writer thread alone; the router
//!    sends it messages through a channel (a queue), and the trial is owned by the runner
//!  * progress: stderr + <work>/progress.jsonl (same record shape as python: t, phase, event, ..., best_key)
//!  * checkpoint: best.json + best artifact via tmp + rename, only when the rank key improves or ties;
//!    then re-scored: a re-score worse than the previous checkpoint rolls back (regression event)
//!  * stop: time limit, stall, target, Ctrl-C (first: finish the slice and keep the best; second: abort)

use serde_json::{json, Map, Value};
use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::sync::OnceLock;
use std::thread;
use std::time::{Duration, Instant};

use crate::rank::{self, Metrics};
use crate::telemetry::Trial;

static INTERRUPTS: AtomicUsize = AtomicUsize::new(0);
static HANDLER: OnceLock<()> = OnceLock::new();

pub fn install_sigint() {
    HANDLER.get_or_init(|| {
        let _ = ctrlc::set_handler(|| {
            let n = INTERRUPTS.fetch_add(1, Ordering::SeqCst);
            if n >= 1 {
                eprintln!("second Ctrl-C: aborting");
                std::process::exit(130);
            }
            eprintln!("Ctrl-C: finishing the current slice, keeping the best result (again to abort)");
        });
    });
}

pub fn interrupted() -> bool {
    INTERRUPTS.load(Ordering::SeqCst) > 0
}

/// Messages from the router to the writer thread (the only consumer of the progress file).
enum Msg {
    Line { event: String, kv: Map<String, Value> },
    Phase(String),
    BestKey(Vec<f64>),
}

/// State owned by the writer thread alone.
struct Writer {
    jsonl: File,
    last_line: Instant,
    phase: String,
    best_key: Option<Vec<f64>>,
    quiet: bool,
    t0: Instant,
    time_limit: f64,
}

impl Writer {
    fn line(&mut self, event: &str, kv: &Map<String, Value>) {
        let t = self.t0.elapsed().as_secs_f64();
        let mut rec = Map::new();
        rec.insert("t".into(), json!((t * 100.0).round() / 100.0));
        rec.insert("phase".into(), json!(self.phase));
        rec.insert("event".into(), json!(event));
        for (k, v) in kv {
            rec.insert(k.clone(), v.clone());
        }
        if let Some(k) = &self.best_key {
            rec.entry("best_key").or_insert(json!(k));
        }
        let _ = writeln!(self.jsonl, "{}", Value::Object(rec));
        let _ = self.jsonl.flush();
        self.last_line = Instant::now();
        if !self.quiet {
            let extra: Vec<String> = kv.iter().map(|(k, v)| format!("{}={}", k, fmt(v))).collect();
            eprintln!("[{:8.1}s] {:10} {:10} {}", t, self.phase, event, extra.join(" "));
        }
    }

    /// heartbeat line when nothing has been written for `progress` seconds
    fn heartbeat(&mut self, progress: f64) {
        if self.last_line.elapsed().as_secs_f64() >= progress {
            let rem = (self.time_limit - self.t0.elapsed().as_secs_f64()).max(0.0);
            let mut kv = Map::new();
            kv.insert("remaining".into(), json!((rem * 10.0).round() / 10.0));
            self.line("heartbeat", &kv);
        }
    }

    /// Runs until every sender is dropped; queued messages are written first.
    fn run(mut self, rx: mpsc::Receiver<Msg>, progress: f64, poll: Duration) {
        loop {
            match rx.recv_timeout(poll) {
                Ok(Msg::Line { event, kv }) => self.line(&event, &kv),
                Ok(Msg::Phase(p)) => self.phase = p,
                Ok(Msg::BestKey(k)) => self.best_key = Some(k),
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => break,
            }
            self.heartbeat(progress);
        }
    }
}

#[derive(Clone, Debug)]
pub struct Best {
    pub metrics: Metrics,
    pub key: Vec<f64>,
    pub state: Value,
    pub label: String,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Verdict {
    Improved,
    Tie,
}

pub type Materialize = Box<dyn Fn(&Path) -> anyhow::Result<()>>;
pub type Rescore = Box<dyn Fn(&Path) -> Metrics>;

pub struct Runner {
    pub work: PathBuf,
    pub order: Vec<(String, f64)>,
    pub t0: Instant,
    pub time_limit: f64,
    pub tick: f64,
    pub progress_s: f64,
    pub stall: Option<f64>,
    pub ckpt_every: f64,
    pub target: std::collections::BTreeMap<String, f64>,
    pub no_worse: Vec<String>,
    pub rescore: Option<Rescore>,
    pub args: Value,
    pub seed: u64,
    pub best: Option<Best>,
    pub best_t: Instant,
    pub ckpt_key: Option<Vec<f64>>,
    pub last_ckpt: Option<Instant>,
    pub dirty: bool,
    pub materialize: Option<Materialize>,
    pub regressions: usize,
    pub artifact: String,
    pub trial: Option<Trial>,
    pub final_reason: Option<String>,
    /// work-unit budget (zoo): the router's searches charge it, and the run stops ("budget") once it is spent.
    /// None = no work limit (the CLI default unless --work-budget is given)
    pub meter: Option<std::sync::Arc<crate::zoo::budget::Budget>>,
    tx: Option<Sender<Msg>>,
    writer: Option<thread::JoinHandle<()>>,
}

fn fmt(v: &Value) -> String {
    match v {
        Value::Number(n) => {
            if let Some(f) = n.as_f64() {
                if f.fract() == 0.0 && f.abs() < 1e15 {
                    format!("{}", f as i64)
                } else {
                    format!("{:.4}", f)
                }
            } else {
                n.to_string()
            }
        }
        Value::String(s) => s.clone(),
        other => other.to_string(),
    }
}


impl Runner {
    #[allow(clippy::too_many_arguments)]
    pub fn new(work: &Path, order: Option<&str>, time_limit: f64, tick: f64, progress: f64, stall: Option<f64>, quiet: bool) -> anyhow::Result<Runner> {
        fs::create_dir_all(work)?;
        let jsonl = OpenOptions::new().create(true).append(true).open(work.join("progress.jsonl"))?;
        let t0 = Instant::now();
        let poll = Duration::from_secs_f64((progress / 4.0).clamp(0.05, 1.0));
        let (tx, rx) = mpsc::channel();
        let writer = Writer { jsonl, last_line: Instant::now(), phase: String::new(), best_key: None, quiet, t0, time_limit };
        let wh = thread::spawn(move || writer.run(rx, progress, poll));
        Ok(Runner {
            work: work.to_path_buf(),
            order: rank::parse(order),
            t0,
            time_limit,
            tick,
            progress_s: progress,
            stall,
            ckpt_every: 60.0,
            target: Default::default(),
            no_worse: vec![],
            rescore: None,
            args: Value::Null,
            seed: 0,
            best: None,
            best_t: Instant::now(),
            ckpt_key: None,
            last_ckpt: None,
            dirty: false,
            materialize: None,
            regressions: 0,
            artifact: "best.edits.json".into(),
            trial: None,
            final_reason: None,
            meter: None,
            tx: Some(tx),
            writer: Some(wh),
        })
    }

    /// A runner without a work directory: no progress file, no writer thread, no checkpoints, no files at all.
    /// The routing core uses it as before (offers, stop reasons, the deadline); this is how a zoo stage runs the
    /// router (`zoo::algos::pathfinder_v1`). The best offer is kept in memory (`best`) only.
    pub fn detached(order: Option<&str>, time_limit: f64, seed: u64) -> Runner {
        Runner {
            work: PathBuf::new(),
            order: rank::parse(order),
            t0: Instant::now(),
            time_limit,
            tick: 60.0,
            progress_s: 30.0,
            stall: None,
            ckpt_every: f64::INFINITY,
            target: Default::default(),
            no_worse: vec![],
            rescore: None,
            args: Value::Null,
            seed,
            best: None,
            best_t: Instant::now(),
            ckpt_key: None,
            last_ckpt: None,
            dirty: false,
            materialize: None,
            regressions: 0,
            artifact: String::new(),
            trial: None,
            final_reason: None,
            meter: None,
            tx: None,
            writer: None,
        }
    }

    /// true for a runner made by `detached` (nothing is ever written)
    pub fn is_detached(&self) -> bool {
        self.work.as_os_str().is_empty()
    }

    fn send(&self, m: Msg) {
        if let Some(tx) = &self.tx {
            let _ = tx.send(m);
        }
    }

    pub fn set_phase(&self, p: &str) {
        self.send(Msg::Phase(p.to_string()));
    }

    pub fn elapsed(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }

    pub fn log(&mut self, event: &str, kv: Value) {
        if let Some(t) = self.trial.as_mut() {
            t.on_event(event);
        }
        let map = match kv {
            Value::Object(m) => m,
            Value::Null => Map::new(),
            other => {
                let mut m = Map::new();
                m.insert("value".into(), other);
                m
            }
        };
        self.send(Msg::Line { event: event.to_string(), kv: map });
    }

    pub fn remaining(&self) -> f64 {
        (self.time_limit - self.elapsed()).max(0.0)
    }

    /// Seconds for the next solver call: never more than one tick.
    pub fn slice(&self, want: Option<f64>) -> f64 {
        let s = self.tick.min(self.remaining());
        want.map(|w| w.min(s)).unwrap_or(s)
    }

    pub fn stop_reason(&self) -> Option<String> {
        if interrupted() {
            return Some("interrupt".into());
        }
        if self.meter.as_ref().map(|m| m.exhausted()).unwrap_or(false) {
            return Some("budget".into());
        }
        if self.remaining() <= 0.0 {
            return Some("time".into());
        }
        if let Some(b) = &self.best {
            if rank::target_met(&b.metrics, &self.target) {
                return Some("target".into());
            }
        }
        if let Some(s) = self.stall {
            if self.best_t.elapsed().as_secs_f64() > s {
                return Some("stall".into());
            }
        }
        None
    }

    pub fn should_stop(&self) -> bool {
        self.stop_reason().is_some()
    }

    /// Offer a candidate: accepted when its key improves or ties and no --no-worse metric worsens.
    pub fn offer(&mut self, metrics: Metrics, state: Value, materialize: Option<Materialize>, label: &str) -> Option<Verdict> {
        let k = rank::key(&metrics, &self.order);
        if let Some(b) = &self.best {
            if rank::cmp_keys(&k, &b.key) == std::cmp::Ordering::Greater {
                return None;
            }
            if !self.no_worse.is_empty() {
                let bad = rank::worse_on(&metrics, &b.metrics, &self.no_worse);
                if !bad.is_empty() {
                    self.log("reject", json!({"why": "no-worse", "metrics_worse": bad, "label": label}));
                    return None;
                }
            }
        }
        let verdict = match &self.best {
            None => Verdict::Improved,
            Some(b) if rank::cmp_keys(&k, &b.key) == std::cmp::Ordering::Less => Verdict::Improved,
            _ => Verdict::Tie,
        };
        let elapsed = self.elapsed();
        if let Some(t) = self.trial.as_mut() {
            t.on_offer(if verdict == Verdict::Improved { "improved" } else { "tie" }, &k, &metrics, label, elapsed);
        }
        self.best = Some(Best { metrics: metrics.clone(), key: k.clone(), state, label: label.to_string() });
        if let Some(m) = materialize {
            self.materialize = Some(m);
        }
        self.dirty = true;
        if verdict == Verdict::Improved {
            self.best_t = Instant::now();
            self.send(Msg::BestKey(k.clone()));
            let mut kv = Map::new();
            kv.insert("key".into(), json!(k));
            kv.insert("label".into(), json!(label));
            for (n, _) in &self.order {
                kv.insert(n.clone(), json!(metrics.get(n)));
            }
            self.log("improved", Value::Object(kv));
            self.flush_checkpoint();
        } else if self.last_ckpt.map(|t| t.elapsed().as_secs_f64() >= self.ckpt_every).unwrap_or(true) {
            self.flush_checkpoint();
        }
        Some(verdict)
    }

    pub fn flush_checkpoint(&mut self) {
        if self.is_detached() {
            self.dirty = false;
            return;
        }
        let best = match (&self.best, self.dirty) {
            (Some(b), true) => b.clone(),
            _ => return,
        };
        let bj = self.work.join("best.json");
        let ba = self.work.join(&self.artifact);
        let (pj, pa) = (self.work.join("best.json.prev"), self.work.join(format!("{}.prev", self.artifact)));
        if bj.exists() {
            let _ = fs::copy(&bj, &pj);
        }
        if ba.exists() {
            let _ = fs::copy(&ba, &pa);
        }
        let rec = json!({"metrics": best.metrics, "key": best.key, "order": self.order, "label": best.label,
                         "args": self.args, "seed": self.seed, "t": (self.elapsed() * 100.0).round() / 100.0, "state": best.state});
        let tmp = self.work.join("best.json.tmp");
        if fs::write(&tmp, serde_json::to_vec(&rec).unwrap()).is_err() {
            return;
        }
        if let Some(m) = &self.materialize {
            let tmpa = self.work.join(format!("{}.tmp", self.artifact));
            if let Err(e) = m(&tmpa) {
                self.log("error", json!({"materialize": e.to_string()}));
                return;
            }
            let _ = fs::rename(&tmpa, &ba);
        }
        let _ = fs::rename(&tmp, &bj);
        self.dirty = false;
        self.last_ckpt = Some(Instant::now());
        if let (Some(rs), true) = (&self.rescore, ba.exists()) {
            let m2 = rs(&ba);
            let k2 = rank::key(&m2, &self.order);
            let elapsed = self.elapsed();
            if let Some(t) = self.trial.as_mut() {
                t.on_rescore(&k2, &m2, elapsed);
            }
            if let Some(prev) = &self.ckpt_key {
                if rank::cmp_keys(&k2, prev) == std::cmp::Ordering::Greater {
                    self.regressions += 1;
                    self.log("regression", json!({"error": "checkpoint re-score worse than previous checkpoint; rolled back",
                                                   "rescored": k2, "previous": prev}));
                    if pa.exists() {
                        let _ = fs::rename(&pa, &ba);
                    }
                    if pj.exists() {
                        let _ = fs::rename(&pj, &bj);
                    }
                    return;
                }
            }
            if k2 != best.key {
                self.log("rescore", json!({"note": "re-scored key differs from in-search key", "rescored": k2, "search": best.key}));
            }
            self.ckpt_key = Some(k2);
        } else {
            self.ckpt_key = Some(best.key.clone());
        }
        self.log("checkpoint", json!({"path": bj.display().to_string()}));
    }

    pub fn load_resume(&mut self) -> Option<Value> {
        let p = self.work.join("best.json");
        let rec: Value = serde_json::from_str(&fs::read_to_string(p).ok()?).ok()?;
        let metrics: Metrics = serde_json::from_value(rec["metrics"].clone()).ok()?;
        let key = rank::key(&metrics, &self.order);
        self.best = Some(Best { metrics, key: key.clone(), state: rec["state"].clone(), label: "resume".into() });
        self.ckpt_key = Some(key.clone());
        self.log("resume", json!({"key": key}));
        Some(rec)
    }

    /// Drops the sender (the writer drains its queue and exits), then waits for it.
    fn stop_writer(&mut self) {
        self.tx.take();
        if let Some(h) = self.writer.take() {
            let _ = h.join();
        }
    }

    pub fn close(&mut self) {
        if self.final_reason.is_none() {
            self.final_reason = Some(self.stop_reason().unwrap_or_else(|| "done".into()));
        }
        self.flush_checkpoint();
        self.stop_writer();
    }
}

impl Drop for Runner {
    fn drop(&mut self) {
        self.stop_writer();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmpdir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("kopt-rs-test-{}-{}", name, std::process::id()));
        let _ = fs::remove_dir_all(&d);
        fs::create_dir_all(&d).unwrap();
        d
    }
    fn m(u: f64) -> Metrics {
        [("unrouted".to_string(), u)].into_iter().collect()
    }
    fn mat(text: &'static str) -> Option<Materialize> {
        Some(Box::new(move |p: &Path| Ok(fs::write(p, text)?)))
    }

    #[test]
    fn monotone_and_guard_rollback() {
        let d = tmpdir("guard");
        let mut r = Runner::new(&d, Some("unrouted"), 10.0, 60.0, 30.0, None, true).unwrap();
        r.rescore = Some(Box::new(|p: &Path| m(fs::read_to_string(p).unwrap().trim().parse().unwrap())));
        assert_eq!(r.offer(m(5.0), Value::Null, mat("5"), ""), Some(Verdict::Improved));
        assert_eq!(r.offer(m(7.0), Value::Null, mat("7"), ""), None);
        assert_eq!(fs::read_to_string(d.join("best.edits.json")).unwrap(), "5");
        // in-search key says 3, the written artifact re-scores 9 -> regression, roll back
        assert_eq!(r.offer(m(3.0), Value::Null, mat("9"), ""), Some(Verdict::Improved));
        assert_eq!(fs::read_to_string(d.join("best.edits.json")).unwrap(), "5");
        assert_eq!(r.regressions, 1);
        r.close();
        let log = fs::read_to_string(d.join("progress.jsonl")).unwrap();
        assert!(log.contains("\"regression\""));
    }

    #[test]
    fn no_worse_tie_stall_target() {
        let d = tmpdir("nw");
        let mut r = Runner::new(&d, Some("unrouted,vias"), 100.0, 60.0, 30.0, Some(0.3), true).unwrap();
        r.no_worse = vec!["drc".into()];
        let mm = |u: f64, v: f64, drc: f64| -> Metrics { [("unrouted".into(), u), ("vias".into(), v), ("drc".into(), drc)].into_iter().collect() };
        assert_eq!(r.offer(mm(2., 5., 0.), Value::Null, None, ""), Some(Verdict::Improved));
        assert_eq!(r.offer(mm(1., 5., 1.), Value::Null, None, ""), None);
        assert_eq!(r.offer(mm(2., 5., 0.), Value::Null, None, ""), Some(Verdict::Tie));
        assert!(r.stop_reason().is_none());
        thread::sleep(Duration::from_millis(400));
        assert_eq!(r.stop_reason().as_deref(), Some("stall"));
        r.target = rank::parse_target(Some("unrouted=0"));
        r.offer(mm(0., 5., 0.), Value::Null, None, "");
        assert_eq!(r.stop_reason().as_deref(), Some("target"));
        r.close();
    }

    #[test]
    fn heartbeat_cadence() {
        let d = tmpdir("hb");
        let mut r = Runner::new(&d, None, 60.0, 10.0, 0.5, None, true).unwrap();
        thread::sleep(Duration::from_millis(2200));
        r.close();
        let ts: Vec<f64> = fs::read_to_string(d.join("progress.jsonl"))
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str::<Value>(l).unwrap()["t"].as_f64().unwrap())
            .collect();
        assert!(ts.len() >= 3, "{:?}", ts);
        let gaps: Vec<f64> = ts.windows(2).map(|w| w[1] - w[0]).collect();
        assert!(gaps.iter().all(|g| *g <= 0.8), "{:?}", gaps);
    }

    #[test]
    fn slice_and_resume() {
        let d = tmpdir("resume");
        let mut r = Runner::new(&d, Some("unrouted"), 1000.0, 10.0, 30.0, None, true).unwrap();
        assert_eq!(r.slice(None), 10.0);
        assert_eq!(r.slice(Some(3.0)), 3.0);
        r.offer(m(4.0), json!({"x": 1}), None, "");
        r.close();
        let mut r2 = Runner::new(&d, Some("unrouted"), 10.0, 10.0, 30.0, None, true).unwrap();
        let rec = r2.load_resume().unwrap();
        assert_eq!(rec["state"], json!({"x": 1}));
        assert_eq!(r2.offer(m(6.0), Value::Null, None, ""), None);
        r2.close();
    }
}
