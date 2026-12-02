//! Flows that put the pattern fan-out stages (`dogbone-fanout`, `ring-fanout`, `connector-fanout`,
//! `unblock-escape`, `prune-stubs2`; `zoo/stages/pattern_fanout.rs`, `unblock_escape.rs`, `prune_stubs2.rs`) into
//! the standard wrapper (`arena::STD_WRAP`: escape-flow, ?zone-connect-vias, router:3, ?zone-connect,
//! ?complete:1, prune-stubs, ?zone-connect, tidy) around `pathfinder-v1`, before / after / instead of
//! `escape-flow`, and the wrapper with only the geometric prune added (the controls are `pathfinder-v1+w` of
//! `zoo battle --wrap std`, and these against each other):
//!
//! * `pfan-before`: pattern stages (dogbone, ring), unblock-escape, then escape-flow for what they leave;
//! * `pfan-after`: escape-flow first, then the pattern stages and unblock-escape for what it leaves;
//! * `pfan-instead`: the pattern stages and unblock-escape, no escape-flow;
//! * `pfan-prune2`: the standard wrapper with `prune-stubs2` after `prune-stubs` (the prune fix alone);
//! * `pfan-std`: the standard wrapper as it is (= `pathfinder-v1+w`).
//!
//! Every variant but `pfan-std` runs `prune-stubs2` after `prune-stubs` and once more after `tidy`.

use std::sync::Arc;

use crate::zoo::algos::pathfinder_v1::PathfinderV1;
use crate::zoo::registry::Registry;
use crate::zoo::stages::complete::Complete;
use crate::zoo::stages::escape_flow::{EscapeFlow, PruneStubs};
use crate::zoo::stages::pattern_fanout::PatternFanout;
use crate::zoo::stages::prune_stubs2::PruneStubs2;
use crate::zoo::stages::tidy::Tidy;
use crate::zoo::stages::unblock_escape::UnblockEscape;
use crate::zoo::stages::zone_connect::ZoneConnect;
use crate::zoo::{Kind, Pipeline, Stage};

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Where {
    Before,
    After,
    Instead,
    /// escape-flow only (the wrapper), plus prune-stubs2
    None,
    /// the standard wrapper as it is (control)
    Std,
}

fn patterns() -> Vec<(Arc<dyn Stage>, u64)> {
    // connector-fanout is left out: its vias are taken by the router where a surface route would do (A/B in the
    // report), so it costs vias without unrouted gains
    vec![(Arc::new(PatternFanout::dogbone()), 0), (Arc::new(PatternFanout::ring()), 0), (Arc::new(UnblockEscape::default()), 1)]
}

/// The standard wrapper around `router` with the pattern stages placed per `w`.
pub fn flow(name: &str, router: Arc<dyn Stage>, w: Where) -> Pipeline {
    let mut p = Pipeline::new(name, Kind::Route);
    let pre: Vec<(Arc<dyn Stage>, u64)> = match w {
        Where::Before => {
            let mut v = patterns();
            v.push((Arc::new(EscapeFlow::default()), 0));
            v
        }
        Where::After => {
            let mut v: Vec<(Arc<dyn Stage>, u64)> = vec![(Arc::new(EscapeFlow::default()), 0)];
            v.extend(patterns());
            v
        }
        Where::Instead => patterns(),
        Where::None | Where::Std => vec![(Arc::new(EscapeFlow::default()), 0)],
    };
    for (s, share) in pre {
        p = p.then_arc(s, share);
    }
    let zcv: Arc<dyn Stage> = Arc::new(ZoneConnect { name: "zone-connect-vias".into(), tracks: false, ..Default::default() });
    let zc = || -> Arc<dyn Stage> { Arc::new(ZoneConnect::default()) };
    let mut p = p.judged(vec![zcv], 0).then_arc(router, 3).judged(vec![zc()], 0).judged(vec![Arc::new(Complete::default())], 1).then(PruneStubs, 0);
    if w != Where::Std {
        p = p.then(PruneStubs2, 0);
    }
    let p = p.judged(vec![zc()], 0).then(Tidy, 0);
    // once more after the last zone-connect / tidy, which can leave short tails of their own
    if w != Where::Std {
        p.then(PruneStubs2, 0)
    } else {
        p
    }
}

pub fn register(r: &mut Registry) {
    let pf = || -> Arc<dyn Stage> { Arc::new(PathfinderV1::default()) };
    r.algo(flow("pfan-before", pf(), Where::Before), "std wrapper (pathfinder-v1) with dogbone / ring fan-out and unblock-escape before escape-flow, prune-stubs2 at the end");
    #[cfg(feature = "zoo-research")]
    r.algo(flow("pfan-after", pf(), Where::After), "std wrapper (pathfinder-v1) with escape-flow first, then dogbone / ring fan-out and unblock-escape, prune-stubs2");
    #[cfg(feature = "zoo-research")]
    r.algo(flow("pfan-instead", pf(), Where::Instead), "std wrapper (pathfinder-v1) with dogbone / ring fan-out and unblock-escape instead of escape-flow, prune-stubs2");
    #[cfg(feature = "zoo-research")]
    r.algo(flow("pfan-std", pf(), Where::Std), "the standard wrapper around pathfinder-v1, as `pathfinder-v1+w` (control of the pfan-* flows)");
    #[cfg(feature = "zoo-research")]
    r.algo(flow("pfan-prune2", pf(), Where::None), "std wrapper (pathfinder-v1) with prune-stubs2 after prune-stubs (control of the pfan-* flows)");
}

#[cfg(test)]
mod tests {
    use crate::model::Model;
    use crate::zoo::ir::escape::PkgKind;
    use crate::zoo::stages::pattern_fanout::{detect_connectors, detect_pkgs, Env};
    use crate::zoo::{score, Board, Ctx};

    /// Escaped pads per package kind (array, ring, connector): pads of a scored net with copper of their net or a
    /// complete net, and the number of pads of these packages.
    pub fn escaped(b: &Board, ctx: &Ctx) -> [(usize, usize); 3] {
        let m: &Model = b.model();
        let env = Env::new(b, ctx);
        let mut out = [(0, 0); 3];
        let count = |fp: usize, pads: &[usize], layer: &str| -> (usize, usize) {
            let f = &m.footprints[fp];
            let sel: Vec<usize> = pads.iter().cloned().filter(|&i| env.kind(&f.pads[i].net).is_some()).collect();
            let e = sel.iter().filter(|&&i| !env.open.contains(&f.pads[i].net) || env.pad_has_copper(m, &f.pads[i], layer)).count();
            (e, sel.len())
        };
        for p in detect_pkgs(m) {
            let k = if p.kind == PkgKind::Array { 0 } else { 1 };
            let pads: Vec<usize> = p.pads.iter().map(|q| q.pad).collect();
            let (e, n) = count(p.fp, &pads, &p.layer);
            out[k].0 += e;
            out[k].1 += n;
        }
        for c in detect_connectors(m) {
            let pads: Vec<usize> = c.rows.iter().flat_map(|r| r.2.iter().cloned()).collect();
            let (e, n) = count(c.fp, &pads, &c.layer);
            out[2].0 += e;
            out[2].1 += n;
        }
        out
    }

    /// Evidence helper (not a unit test): `PF_EVAL=a.json,b.json cargo test --release pf_eval -- --ignored
    /// --nocapture` prints escaped pads (array / ring / connector), vias and fast unrouted after each pre-stage chain.
    #[test]
    #[ignore]
    fn pf_eval() {
        let files = std::env::var("PF_EVAL").unwrap_or_default();
        let budget: u64 = std::env::var("PF_BUDGET").ok().and_then(|s| s.parse::<f64>().ok()).map(|x| x as u64).unwrap_or(50_000_000);
        let reg = crate::zoo::registry::registry();
        let chains: Vec<(&str, Vec<&str>)> = vec![
            ("input", vec![]),
            ("escape-flow", vec!["escape-flow"]),
            ("patterns", vec!["dogbone-fanout", "ring-fanout", "connector-fanout", "unblock-escape"]),
            ("patterns+ef", vec!["dogbone-fanout", "ring-fanout", "connector-fanout", "unblock-escape", "escape-flow"]),
            ("ef+patterns", vec!["escape-flow", "dogbone-fanout", "ring-fanout", "connector-fanout", "unblock-escape"]),
            ("ef+dogbone", vec!["escape-flow", "dogbone-fanout"]),
            ("dogbone", vec!["dogbone-fanout"]),
            ("ring", vec!["ring-fanout"]),
            ("connector", vec!["connector-fanout"]),
        ];
        for f in files.split(',').filter(|s| !s.is_empty()) {
            let b = Board::load(std::path::Path::new(f)).unwrap();
            for (label, ch) in &chains {
                let ctx = Ctx::new(crate::config::Config::default(), 0, crate::zoo::Budget::new(budget, None));
                let mut cur = b.clone();
                let t0 = std::time::Instant::now();
                for s in ch {
                    cur = reg.get(s).unwrap().stage.run(&cur, &ctx).unwrap();
                    if std::env::var("PF_DUMP").is_ok() {
                        let rt = Board::new(serde_json::from_str(&serde_json::to_string(cur.model()).unwrap()).unwrap());
                        println!("PFHASH {label} {s} {} roundtrip {}", cur.hex(), rt.hex());
                    }
                }
                let wall = t0.elapsed().as_secs_f64();
                let e = escaped(&cur, &Ctx::plain(0));
                let sc = score::fast(&cur, &Ctx::plain(0));
                let (_, ev) = crate::zoo::guard::legality(&b, &cur, &Ctx::plain(0).rules(&cur));
                if !ev.is_empty() {
                    println!("PFILLEGAL {:?}", ev.iter().take(3).collect::<Vec<_>>());
                    if let Ok(d) = std::env::var("PF_DUMP") {
                        std::fs::write(format!("{d}/{label}.json"), serde_json::to_string(cur.model()).unwrap()).unwrap();
                        let mut c2 = b.clone();
                        for s in &ch[..ch.len() - 1] {
                            c2 = reg.get(s).unwrap().stage.run(&c2, &ctx).unwrap();
                        }
                        std::fs::write(format!("{d}/{label}-prev.json"), serde_json::to_string(c2.model()).unwrap()).unwrap();
                    }
                    if std::env::var("PF_DEBUG").is_ok() {
                        for n in std::env::var("PF_DEBUG").unwrap().split(',') {
                            for t in cur.model().tracks.iter().filter(|t| t.net == n) {
                                println!("PFDBG {n} {:?} {:?} {} {} {:?}", t.a, t.b, t.w, t.layer, t.uuid);
                            }
                            for v in cur.model().vias.iter().filter(|v| v.net == n) {
                                println!("PFDBG {n} via {} {}", v.x, v.y);
                            }
                        }
                    }
                }
                println!("PF {} | {:<12} | array {}/{} ring {}/{} conn {}/{} | vias {} unrouted {} | illegal {} | used {} | {:.1}s", std::path::Path::new(f).file_name().unwrap().to_string_lossy(), label, e[0].0, e[0].1, e[1].0, e[1].1, e[2].0, e[2].1, sc.vias, sc.unrouted, ev.len(), ctx.budget.used(), wall);
            }
        }
    }
}
