//! `auto-*`: fixed pipelines found by an offline search over compositions `pre* x router x post*` of registered
//! stages (`auto_search`, an `#[ignore]` test driven by `cargo test --release auto_search -- --ignored
//! --nocapture`): every template of `TEMPLATES` (pre / post stages around `@`, the router; `?` judged, `:n` budget
//! share; the package escape `escape-flow` on or off is one of the searched choices) with every router of
//! `ROUTERS`, on the **train split only** (ripped + half states), fast scorer, reduced budget `SEARCH_BUDGET`.
//! Over-fitting is estimated inside train: the boards are split into `FOLDS` folds by board family; per fold the
//! search is repeated on the other folds (in-fold) and its top compositions are scored on the held-out fold
//! (out-of-fold). The registered `auto-N` are the compositions with the best mean out-of-fold rank whose in-fold
//! selection also held out-of-fold (see `archive/zoo-portfolio/auto-search.json` and the report).

#[cfg_attr(not(feature = "zoo-research"), allow(unused_imports))]
use crate::zoo::algos::portfolio::Lazy;
use crate::zoo::registry::Registry;

/// (name, template) of the searched compositions. `esc` = with `escape-flow` (and `prune-stubs` after the router).
pub const TEMPLATES: [(&str, &str); 5] = [
    ("std", "escape-flow,?zone-connect-vias,@:3,?zone-connect,?complete:1,prune-stubs,?zone-connect,tidy"),
    ("noesc", "?zone-connect-vias,@:3,?zone-connect,?complete:1,?zone-connect,tidy"),
    ("twice", "escape-flow,?zone-connect-vias,@:2,?zone-connect,?@:1,?complete:1,prune-stubs,?zone-connect,tidy"),
    ("topo-post", "escape-flow,?zone-connect-vias,@:3,?zone-connect,?topo-rubberband:1,?complete:1,prune-stubs,?zone-connect,tidy"),
    ("topo-post-noesc", "?zone-connect-vias,@:3,?zone-connect,?topo-rubberband:1,?complete:1,?zone-connect,tidy"),
];

/// (cut from 8 routers x 7 templates after the first 700 jobs: the search would not finish in reasonable wall time on
/// the shared machine; `line-probe`, `sa-order`, `multilevel` and the `zcfirst` / `twice-noesc` templates dropped)
pub const ROUTERS: [&str; 5] = ["tile-solve", "topo-rubberband", "lagrangian", "astar-ripup", "pathfinder-v1"];

/// work units per search job (a quarter of the ranked standard)
pub const SEARCH_BUDGET: u64 = 50_000_000;
pub const FOLDS: usize = 4;

/// The spec of composition (template, router) for `portfolio::resolve`.
pub fn spec(t: &str, r: &str) -> String {
    let tm = TEMPLATES.iter().find(|x| x.0 == t).map(|x| x.1).unwrap_or(t);
    format!("{tm}|{r}")
}

/// The registered auto pipelines: (name, template, router), from the search (`archive/zoo-portfolio/auto-search.json`,
/// 58 train boards, 23 families, 25 compositions, budget 5e7). Rule: in the in-fold top 5 of at least 3 of the 4
/// folds *and* in the out-of-fold top 5 of at least 3 folds, then by overall mean rank.
/// * `auto-1` = `topo-post` + `tile-solve`: overall 1st (0.370 vs 0.487 for the standard wrapper `std` + tile-solve);
///   in-fold 1st / 1st / 1st / 3rd, out-of-fold position 4 / 3 / 7 / 1;
/// * `auto-2` = `topo-post-noesc` + `tile-solve`: overall 3rd; in-fold 4th / 2nd / 2nd / 2nd, out-of-fold 2 / 4 / 5 / 14.
/// Not registered: `topo-post-noesc` + `pathfinder-v1` (overall 2nd, out-of-fold 1 / 2 / 4 but in-fold winner of fold 3
/// and 19th of 25 out-of-fold there: the clearest over-fit), `topo-post` + `pathfinder-v1` (out-of-fold 9 / 11 / 4).
pub const AUTO: [(&str, &str, &str); 2] = [("auto-1", "topo-post", "tile-solve"), ("auto-2", "topo-post-noesc", "tile-solve")];

/// Closing step of the registered auto pipelines (Round 3 T1 `finish-prune`): `prune-stubs2`, funded (the steps
/// before leave it a reserve, `Pipeline::then_funded`), after the template's last `tidy`. The template's own
/// `prune-stubs` sits before a `zone-connect` and is starved with the rest when `complete` spends what is left.
/// Not part of `spec` (the search compositions and `select-by-features` stay as searched).
pub const AUTO_CLOSE: &str = "prune-stubs2!";

/// The spec of the registered auto pipeline (template, router): `spec` with `AUTO_CLOSE` at the end of the template.
pub fn registered_spec(t: &str, r: &str) -> String {
    let tm = TEMPLATES.iter().find(|x| x.0 == t).map(|x| x.1).unwrap_or(t);
    format!("{tm},{AUTO_CLOSE}|{r}")
}

#[cfg_attr(not(feature = "zoo-research"), allow(unused_variables))]
pub fn register(r: &mut Registry) {
    #[cfg(feature = "zoo-research")]
    for (name, t, router) in AUTO {
        r.algo(Lazy::new(name, &registered_spec(t, router)), &format!("auto-pipeline search result: template {t} with router {router}, funded prune-stubs2 at the end"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::algos::portfolio::resolve;
    use crate::zoo::algos::select_features::offline::{evidence, family, train};
    use crate::zoo::arena::{self, BattleCfg, BudgetSpec, RunCfg, RunRecord};
    use crate::zoo::registry::Entry;
    use crate::zoo::Kind;
    use std::collections::{BTreeMap, BTreeSet};

    /// Board ids the search leaves out: `KOPT_SKIP_BOARDS` (comma separated), else the near-duplicate states of the
    /// one project that had five of them in the original train split (two kept; one family either way).
    fn skip_boards() -> Vec<String> {
        std::env::var("KOPT_SKIP_BOARDS")
            .map(|s| s.split(',').filter(|x| !x.is_empty()).map(String::from).collect())
            .unwrap_or_else(|_| ["rex-1423@as-is", "rex-pre-blockers@as-is", "rex-pre-place@as-is"].map(String::from).to_vec())
    }
    use std::sync::Arc;

    #[test]
    #[cfg(feature = "zoo-research")] // the searched routers include research ones (lagrangian)
    fn every_composition_resolves() {
        for (t, _) in TEMPLATES {
            for r in ROUTERS {
                assert!(resolve(&spec(t, r)).is_ok(), "{t} {r}");
            }
        }
        for (_, t, r) in AUTO {
            assert!(resolve(&registered_spec(t, r)).is_ok(), "{t} {r}");
            assert!(registered_spec(t, r).ends_with(&format!(",{AUTO_CLOSE}|{r}")));
        }
    }

    pub fn cname(t: &str, r: &str) -> String {
        format!("c.{t}.{r}")
    }

    /// Runs (or resumes) the search battle and returns its records.
    pub fn search_records(par: usize) -> Vec<RunRecord> {
        let mut boards = train("ripped");
        boards.extend(train("half"));
        let skip = skip_boards();
        boards.retain(|b| !skip.contains(&b.id));
        let entries: Vec<Entry> = TEMPLATES
            .iter()
            .flat_map(|(t, _)| ROUTERS.iter().map(move |r| (*t, *r)))
            .map(|(t, r)| Entry { name: cname(t, r), kind: Kind::Route, algo: true, about: spec(t, r), source: "auto-search".into(), stage: resolve(&spec(t, r)).unwrap() })
            .collect();
        let refs: Vec<&Entry> = entries.iter().collect();
        let rc = RunCfg { cfg: Arc::new(crate::config::Config::default()), budget: SEARCH_BUDGET, wall_s: Some(arena::STD_WALL_CAP_S), never_worse: crate::zoo::guard::NeverWorse::Soft };
        let bc = BattleCfg { budget: BudgetSpec::Fixed(SEARCH_BUDGET), par, progress: true, records: Some(evidence().join("zoo-portfolio/search-records.jsonl")) };
        let (recs, _) = arena::battle_corpus(&boards, &refs, &[0], &rc, &bc).unwrap();
        recs
    }

    /// The search and its fold validation. `KOPT_PAR` jobs at a time (default 6).
    #[test]
    #[ignore]
    fn auto_search() {
        let par = std::env::var("KOPT_PAR").ok().and_then(|s| s.parse().ok()).unwrap_or(6);
        let recs = search_records(par);
        let report = analyse(&recs);
        println!("{}", serde_json::to_string_pretty(&report).unwrap());
        std::fs::write(evidence().join("zoo-portfolio/auto-search.json"), serde_json::to_string_pretty(&report).unwrap()).unwrap();
    }

    /// Per board: normalised rank of every composition (ties share the mean rank).
    pub fn board_ranks(recs: &[RunRecord]) -> (BTreeMap<String, BTreeMap<String, f64>>, BTreeMap<String, String>) {
        let mut by: BTreeMap<String, Vec<&RunRecord>> = BTreeMap::new();
        let mut fam = BTreeMap::new();
        for r in recs {
            by.entry(r.board.clone()).or_default().push(r);
            if let Some(m) = &r.meta {
                fam.insert(r.board.clone(), family(m));
            }
        }
        let mut out = BTreeMap::new();
        for (b, rs) in by {
            let keys: Vec<Vec<f64>> = rs.iter().map(|r| r.score.key()).collect();
            let nr = crate::zoo::algos::select_features::offline::norm_ranks(&keys);
            out.insert(b, rs.iter().zip(nr).map(|(r, x)| (r.algo.clone(), x)).collect());
        }
        (out, fam)
    }

    pub fn analyse(recs: &[RunRecord]) -> serde_json::Value {
        let (ranks, fam) = board_ranks(recs);
        let algos: BTreeSet<String> = recs.iter().map(|r| r.algo.clone()).collect();
        // only boards on which every composition ran
        let boards: Vec<String> = ranks.iter().filter(|(_, m)| m.len() == algos.len()).map(|(b, _)| b.clone()).collect();
        let fams: Vec<String> = boards.iter().map(|b| fam.get(b).cloned().unwrap_or_default()).collect::<BTreeSet<_>>().into_iter().collect();
        let fold_of = |b: &str| fams.iter().position(|f| Some(f) == fam.get(b)).unwrap_or(0) % FOLDS;
        let mean_rank = |a: &str, bs: &[&String]| bs.iter().map(|b| ranks[*b][a]).sum::<f64>() / bs.len().max(1) as f64;
        let unr = |a: &str, bs: &[&String]| bs.iter().map(|b| recs.iter().find(|r| &r.board == *b && r.algo == a).map(|r| r.score.unrouted).unwrap_or(0)).sum::<usize>();
        let all: Vec<&String> = boards.iter().collect();
        let mut overall: Vec<(String, f64, usize)> = algos.iter().map(|a| (a.clone(), mean_rank(a, &all), unr(a, &all))).collect();
        overall.sort_by(|x, y| x.1.partial_cmp(&y.1).unwrap().then(x.0.cmp(&y.0)));
        let mut folds = vec![];
        let mut oof_of: BTreeMap<String, Vec<f64>> = BTreeMap::new();
        for k in 0..FOLDS {
            let inf: Vec<&String> = boards.iter().filter(|b| fold_of(b) != k).collect();
            let out: Vec<&String> = boards.iter().filter(|b| fold_of(b) == k).collect();
            let mut ins: Vec<(String, f64)> = algos.iter().map(|a| (a.clone(), mean_rank(a, &inf))).collect();
            ins.sort_by(|x, y| x.1.partial_cmp(&y.1).unwrap().then(x.0.cmp(&y.0)));
            let mut outs: Vec<(String, f64)> = algos.iter().map(|a| (a.clone(), mean_rank(a, &out))).collect();
            outs.sort_by(|x, y| x.1.partial_cmp(&y.1).unwrap().then(x.0.cmp(&y.0)));
            let pos = |a: &str| outs.iter().position(|x| x.0 == a).unwrap() + 1;
            for (a, x) in &outs {
                oof_of.entry(a.clone()).or_default().push(*x);
            }
            folds.push(serde_json::json!({
                "fold": k, "held_out_families": fams.iter().enumerate().filter(|(i, _)| i % FOLDS == k).map(|x| x.1.clone()).collect::<Vec<_>>(),
                "held_out_boards": out.len(),
                "in_fold_top5": ins.iter().take(5).map(|(a, x)| serde_json::json!({"algo": a, "in_rank": x, "out_rank": mean_rank(a, &out), "out_position": pos(a), "out_unrouted": unr(a, &out)})).collect::<Vec<_>>(),
                "out_of_fold_best": outs.iter().take(3).map(|(a, x)| serde_json::json!({"algo": a, "out_rank": x})).collect::<Vec<_>>(),
                "std_wrapped_best_in_fold": ins.iter().find(|x| x.0.starts_with("c.std.")).map(|(a, _)| serde_json::json!({"algo": a, "out_rank": mean_rank(a, &out), "out_position": pos(a)})),
            }));
        }
        // escape on / off: per router, the boards where the escape template wins against the same template without it
        let mut esc = vec![];
        for r in ROUTERS {
            let (a, b) = (format!("c.std.{r}"), format!("c.noesc.{r}"));
            let (mut w, mut l, mut t) = (vec![], vec![], 0);
            for bd in &boards {
                let ka = recs.iter().find(|x| &x.board == bd && x.algo == a).map(|x| x.score.key());
                let kb = recs.iter().find(|x| &x.board == bd && x.algo == b).map(|x| x.score.key());
                if let (Some(ka), Some(kb)) = (ka, kb) {
                    match crate::rank::cmp_keys(&ka, &kb) {
                        std::cmp::Ordering::Less => w.push(bd.clone()),
                        std::cmp::Ordering::Greater => l.push(bd.clone()),
                        _ => t += 1,
                    }
                }
            }
            esc.push(serde_json::json!({"router": r, "escape_better_on": w, "escape_worse_on": l, "ties": t}));
        }
        serde_json::json!({
            "budget": SEARCH_BUDGET, "boards": boards.len(), "families": fams.len(), "compositions": algos.len(),
            "overall": overall.iter().map(|(a, x, u)| serde_json::json!({"algo": a, "mean_rank": x, "unrouted": u, "oof_ranks": oof_of.get(a)})).collect::<Vec<_>>(),
            "folds": folds,
            "escape_vs_noescape": esc,
        })
    }
}
