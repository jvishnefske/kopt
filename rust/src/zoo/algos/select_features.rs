//! `select-by-features`: pick one registered pipeline per board from a handful of scale-free board features, by
//! nearest centroid (z-scored features; one centroid per pipeline, the mean of the train boards that pipeline won).
//!
//! Features (`features`), all scale-free:
//! 0. `log2` of the number of routing layers;
//! 1. pad density in routing-pitch units: `log10(pads * p^2 / board area)`, `p` = min track + min clearance;
//! 2. share of the connections that belong to zone nets;
//! 3. dense area arrays present (`Escape` IR detection: 1 / 0);
//! 4. finest area-array pitch / `p` (no array: `NO_PITCH`);
//! 5. finest perimeter-ring (QFN / QFP / SO) pitch / `p` (none: `NO_PITCH`);
//! 6. share of the connections already made on the input (pre-routed copper);
//! 7. mean pins per multi-pin net.
//!
//! Fitted on the train split's baseline records (`archive/zoo-baseline/records-*.jsonl`, budget 2e8) with
//! leave-one-family-out validation (`lofo` test, `#[ignore]`; table in `archive/zoo-portfolio/`). The registry gets
//! `select-by-features` only when `REGISTER` is set: it is set only if the selector beat the best single pipeline
//! out-of-fold (see the module constants and the report).

use std::collections::BTreeMap;
use std::sync::Arc;

use crate::zoo::algos::portfolio::Lazy;
use crate::zoo::ir::escape::{self, PkgKind};
use crate::zoo::registry::Registry;
use crate::zoo::{cost_units, derive, score, Board, Ctx, Kind, Stage};

pub const NF: usize = 8;
/// feature value "no such package" for the pitch features (in routing pitches)
pub const NO_PITCH: f64 = 8.0;
pub const FEATURE_NAMES: [&str; NF] = ["log2_layers", "log10_pad_density", "zone_conn_share", "has_array", "array_pitch", "ring_pitch", "prerouted_share", "pins_per_net"];

/// The scale-free features of a board (see the module doc). Costs one fast score and one pass over the pads.
pub fn features(b: &Board, ctx: &Ctx) -> [f64; NF] {
    let m = b.model();
    let rules = ctx.rules(b);
    let layers = derive::routing_layers(m).len().max(1) as f64;
    let nets: Vec<&String> = m.nets.keys().collect();
    let min_t = nets.iter().map(|n| rules.width(n)).fold(f64::INFINITY, f64::min);
    let min_c = nets.iter().map(|n| rules.clearance(Some(n), None)).fold(f64::INFINITY, f64::min);
    let p = if (min_t + min_c).is_finite() && min_t + min_c > 0.0 { min_t + min_c } else { 0.35 };
    let pads: usize = m.footprints.iter().map(|f| f.pads.len()).sum();
    let [x0, y0, x1, y1] = m.outline_bbox;
    let area = ((x1 - x0) * (y1 - y0)).max(1e-6);
    let dens = ((pads as f64 * p * p) / area).max(1e-9).log10();
    let pc = m.pad_counts();
    let zn: std::collections::BTreeSet<String> = derive::zone_nets_scored(m).into_iter().collect();
    let multi: Vec<(&String, usize)> = pc.iter().filter(|(n, &k)| k >= 2 && !n.is_empty()).map(|(n, &k)| (n, k)).collect();
    let conns: usize = multi.iter().map(|(_, k)| k - 1).sum();
    let zconns: usize = multi.iter().filter(|(n, _)| zn.contains(*n)).map(|(_, k)| k - 1).sum();
    let zshare = if conns == 0 { 0.0 } else { zconns as f64 / conns as f64 };
    let pkgs = escape::detect(m);
    let pitch_of = |k: PkgKind| pkgs.iter().filter(|q| q.kind == k).map(|q| q.pitch.0.min(q.pitch.1) / p).fold(NO_PITCH, f64::min);
    let has_array = pkgs.iter().any(|q| q.kind == PkgKind::Array) as u8 as f64;
    let s = score::fast(b, ctx);
    let pre = if conns == 0 { 1.0 } else { (1.0 - s.unrouted as f64 / conns as f64).clamp(0.0, 1.0) };
    let ppn = if multi.is_empty() { 0.0 } else { multi.iter().map(|(_, k)| *k as f64).sum::<f64>() / multi.len() as f64 };
    [layers.log2(), dens, zshare, has_array, pitch_of(PkgKind::Array).min(NO_PITCH), pitch_of(PkgKind::Ring).min(NO_PITCH), pre, ppn]
}

/// A fitted nearest-centroid selector.
#[derive(Clone, Debug)]
pub struct Model {
    pub mean: [f64; NF],
    pub sd: [f64; NF],
    /// (pipeline, centroid in z units), in fallback order (best single first)
    pub centroids: Vec<(String, [f64; NF])>,
}

impl Model {
    pub fn z(&self, f: &[f64; NF]) -> [f64; NF] {
        let mut z = [0.0; NF];
        for i in 0..NF {
            z[i] = (f[i] - self.mean[i]) / self.sd[i].max(1e-9);
        }
        z
    }
    /// The pipeline of the nearest centroid (ties: the earlier one).
    pub fn pick(&self, f: &[f64; NF]) -> &str {
        let z = self.z(f);
        let d = |c: &[f64; NF]| (0..NF).map(|i| (z[i] - c[i]).powi(2)).sum::<f64>();
        let mut best = 0;
        for i in 1..self.centroids.len() {
            if d(&self.centroids[i].1) < d(&self.centroids[best].1) - 1e-12 {
                best = i;
            }
        }
        &self.centroids[best].0
    }
}

/// Fit: z-score over `rows` (features, per-candidate rank key), centroid per candidate = mean z of the boards it is
/// best on (lexicographic key, ties to the earlier candidate). `cands` in fallback order. Candidates that win no
/// board get no centroid.
pub fn fit(rows: &[([f64; NF], Vec<Vec<f64>>)], cands: &[String]) -> Model {
    let n = rows.len().max(1) as f64;
    let mut mean = [0.0; NF];
    let mut sd = [0.0; NF];
    for (f, _) in rows {
        for i in 0..NF {
            mean[i] += f[i] / n;
        }
    }
    for (f, _) in rows {
        for i in 0..NF {
            sd[i] += (f[i] - mean[i]).powi(2) / n;
        }
    }
    for s in sd.iter_mut() {
        *s = s.sqrt().max(1e-6);
    }
    let mut m = Model { mean, sd, centroids: vec![] };
    let mut acc: BTreeMap<usize, ([f64; NF], usize)> = BTreeMap::new();
    for (f, keys) in rows {
        let mut w = 0;
        for j in 1..keys.len() {
            if crate::rank::cmp_keys(&keys[j], &keys[w]) == std::cmp::Ordering::Less {
                w = j;
            }
        }
        let z = m.z(f);
        let e = acc.entry(w).or_insert(([0.0; NF], 0));
        for i in 0..NF {
            e.0[i] += z[i];
        }
        e.1 += 1;
    }
    for (j, (s, k)) in acc {
        let mut c = [0.0; NF];
        for i in 0..NF {
            c[i] = s[i] / k as f64;
        }
        m.centroids.push((cands[j].clone(), c));
    }
    // fallback order: as in cands
    m.centroids.sort_by_key(|(nm, _)| cands.iter().position(|c| c == nm).unwrap_or(usize::MAX));
    m
}

/// Whether the selector beat the best single pipeline out-of-fold (set from the `lofo` test's result; see the
/// report). When false the stage is not registered.
///
/// Result (`select_lofo`, 23 families): on the **baseline** records (budget 2e8, 8 wrapped routers / flows) the selector
/// loses out-of-fold (mean rank 0.479 vs 0.388 for the best single, unrouted 2082 vs 1836: not registered on that
/// candidate set); on the **auto-search** records (budget 5e7, the 8 best compositions) it wins out-of-fold (0.502
/// vs 0.544, unrouted 1317 vs 1567; oracle 1166). Registered with the auto-search model (`fitted`).
pub const REGISTER: bool = true;

pub struct SelectByFeatures {
    pub name: String,
    pub model: Model,
    stages: Vec<(String, Arc<Lazy>)>,
}

impl SelectByFeatures {
    pub fn new(name: &str, model: Model) -> SelectByFeatures {
        let stages = model.centroids.iter().map(|(n, _)| (n.clone(), Arc::new(Lazy::new(n, &to_spec(n))))).collect();
        SelectByFeatures { name: name.into(), model, stages }
    }
}

impl Stage for SelectByFeatures {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        if self.stages.is_empty() || derive::scored_nets(b.model()).is_empty() {
            return Ok(b.clone());
        }
        crate::zoo::algos::portfolio::charge(ctx, cost_units(b));
        let f = features(b, ctx);
        let pick = self.model.pick(&f).to_string();
        ctx.event(&self.name, "pick", serde_json::json!({"pipeline": pick, "features": f.to_vec()}));
        let st = &self.stages.iter().find(|(n, _)| *n == pick).unwrap().1;
        st.run(b, ctx)
    }
}

pub fn register(r: &mut Registry) {
    if REGISTER {
        r.algo(SelectByFeatures::new("select-by-features", fitted()), "nearest-centroid choice of one pipeline per board from scale-free board features (fitted on train)");
    }
}

/// The model fitted on the whole train split: the auto-search records (`archive/zoo-portfolio/select-lofo-search.json`,
/// 58 boards, budget 5e7), candidates = the 8 best compositions of the search (`c.<template>.<router>`, see
/// `auto_pipeline`); one candidate (`c.topo-post.topo-rubberband`) wins no board and has no centroid.
pub fn fitted() -> Model {
    Model {
        mean: [1.26710091545396, -1.9444899119946109, 0.33703059474959524, 0.22413793103448282, 7.002420948400079, 3.4836814187467042, 0.36246027866244895, 4.587105326460712],
        sd: [0.44127495530573435, 0.3005978610097033, 0.27647229501734166, 0.4170133318085457, 1.923379624413524, 2.8394201426633434, 0.3143971340802418, 3.6498055736729107],
        centroids: vec![
            ("c.topo-post-noesc.pathfinder-v1".into(), [0.012473215552395321, 0.30945319193601695, 0.2678612482449485, -0.0045938790588596935, 0.053984222962603, 0.1398270387871732, 0.3240230524697582, 0.4200220698602398]),
            ("c.topo-post.tile-solve".into(), [-0.10170233477366498, -0.4525775145895381, -0.19821198868997458, -0.004593879058859761, 0.031630075390201934, -0.4600876952215013, -0.7220591495553892, -0.13715151109279755]),
            ("c.topo-post-noesc.tile-solve".into(), [0.5662945102269297, 1.0274802738279487, 0.7694828944052086, 1.380920045093187, -1.6533506171932817, -0.2883152889144033, 0.0037269500071143826, 0.29745954459285473]),
            ("c.topo-post.pathfinder-v1".into(), [1.6608671662280399, 0.03631581948341599, 0.7933380478514593, -0.53748384988657, 0.5186594673966676, -0.6722774979506868, 1.1223645200301833, 0.07619541087360295]),
            ("c.topo-post.astar-ripup".into(), [-0.605293620774152, -0.35447388934217855, -0.12304433559790237, -0.53748384988657, 0.5186594673966676, 0.11533330078363369, -0.1950317444813035, -0.21343717508926313]),
            ("c.twice.topo-rubberband".into(), [-0.19326438677375357, -0.37245392102750396, -0.22015695558640272, -0.10148296466389799, 0.17687296043725517, 0.03556305234851971, -0.11514882784192283, -0.2920535356468684]),
            ("c.topo-post-noesc.astar-ripup".into(), [0.15009330822657846, -0.08903493712801208, -0.5157109889596546, -0.27103886447271486, 0.21697855832642846, 0.3077662690661323, 0.19632377334941845, -0.4010835582139048]),
        ],
    }
}

/// `c.<template>.<router>` (auto-search composition names) to a member spec; anything else as it is.
fn to_spec(n: &str) -> String {
    match n.strip_prefix("c.").and_then(|r| r.split_once('.')) {
        Some((t, r)) => crate::zoo::algos::auto_pipeline::spec(t, r),
        None => n.to_string(),
    }
}

// ------------------------------------------------------------------------------------------------- offline (tests)

#[cfg(test)]
pub(crate) mod offline {
    use super::*;
    use crate::zoo::arena::{read_records, RunRecord};
    use crate::zoo::corpus::{self, BoardMeta, Select};
    use std::path::PathBuf;

    pub fn corpus_dir() -> PathBuf {
        std::env::var("KOPT_CORPUS").map(PathBuf::from).unwrap_or_else(|_| PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../corpus/cache"))
    }

    pub fn evidence() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../evidence")
    }

    /// Train boards of `state` (never another split).
    pub fn train(state: &str) -> Vec<BoardMeta> {
        corpus::scan(&corpus_dir(), &Select { split: Some("train".into()), state: Some(state.into()), ..Default::default() }).unwrap_or_default()
    }

    /// The family a board belongs to (cross-state: one board in two states is one family).
    pub fn family(m: &BoardMeta) -> String {
        m.family.clone().unwrap_or_else(|| m.name.clone())
    }

    /// Features of every train board (ripped + half), cached in `archive/zoo-portfolio/features.json`.
    pub fn all_features() -> BTreeMap<String, (BoardMeta, [f64; NF])> {
        let path = evidence().join("zoo-portfolio/features.json");
        let mut out: BTreeMap<String, (BoardMeta, [f64; NF])> = BTreeMap::new();
        let cached: BTreeMap<String, Vec<f64>> = std::fs::read_to_string(&path).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_default();
        let mut metas = train("ripped");
        metas.extend(train("half"));
        use rayon::prelude::*;
        let rows: Vec<(String, BoardMeta, [f64; NF])> = metas
            .par_iter()
            .filter_map(|m| {
                if let Some(v) = cached.get(&m.id) {
                    let mut f = [0.0; NF];
                    f.copy_from_slice(&v[..NF]);
                    return Some((m.id.clone(), m.clone(), f));
                }
                let b = Board::load(std::path::Path::new(&m.path)).ok()?;
                let f = features(&b, &Ctx::plain(0));
                Some((m.id.clone(), m.clone(), f))
            })
            .collect();
        for (id, m, f) in rows {
            out.insert(id, (m, f));
        }
        let dump: BTreeMap<&String, Vec<f64>> = out.iter().map(|(k, v)| (k, v.1.to_vec())).collect();
        let _ = std::fs::create_dir_all(path.parent().unwrap());
        let _ = std::fs::write(&path, serde_json::to_string_pretty(&dump).unwrap());
        out
    }

    /// Baseline records of both states, by (board, algo).
    pub fn baseline() -> BTreeMap<(String, String), RunRecord> {
        let mut out = BTreeMap::new();
        for st in ["ripped", "half"] {
            for r in read_records(&evidence().join(format!("zoo-baseline/records-{st}.jsonl"))) {
                out.insert((r.board.clone(), r.algo.clone()), r);
            }
        }
        out
    }

    /// Normalised rank of each candidate per board, among `cands` only (ties share the mean rank).
    pub fn norm_ranks(keys: &[Vec<f64>]) -> Vec<f64> {
        let n = keys.len();
        (0..n)
            .map(|i| {
                let less = (0..n).filter(|&j| crate::rank::cmp_keys(&keys[j], &keys[i]) == std::cmp::Ordering::Less).count();
                let eq = (0..n).filter(|&j| crate::rank::cmp_keys(&keys[j], &keys[i]) == std::cmp::Ordering::Equal).count();
                let rank = less as f64 + (eq as f64 + 1.0) / 2.0;
                if n > 1 { (rank - 1.0) / (n - 1) as f64 } else { 0.0 }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::offline::*;
    use super::*;

    #[test]
    fn features_are_finite_on_fixtures() {
        for (n, m) in crate::zoo::fixtures::all() {
            let f = features(&Board::new(m), &Ctx::plain(0));
            assert!(f.iter().all(|x| x.is_finite()), "{n}: {f:?}");
        }
    }

    #[test]
    fn fitted_candidates_resolve() {
        let m = fitted();
        assert!(!m.centroids.is_empty());
        for (n, _) in &m.centroids {
            assert!(crate::zoo::algos::portfolio::resolve(&to_spec(n)).is_ok(), "{n}");
        }
        let f = features(&Board::new(crate::zoo::fixtures::ball_field()), &Ctx::plain(0));
        assert!(m.centroids.iter().any(|c| c.0 == m.pick(&f)));
    }

    #[test]
    fn nearest_centroid_picks_the_nearest() {
        let rows = vec![([0.0; NF], vec![vec![1.0], vec![2.0]]), ([1.0; NF], vec![vec![2.0], vec![1.0]])];
        let m = fit(&rows, &["a".into(), "b".into()]);
        assert_eq!(m.pick(&[0.1; NF]), "a");
        assert_eq!(m.pick(&[0.9; NF]), "b");
    }

    /// The candidate pipelines: the strongest wrapped routers and flows of the baseline.
    pub const CANDS: [&str; 8] = ["tile-solve+w", "topo-rubberband+w", "lagrangian+w", "astar-ripup+w", "sa-order+w", "line-probe+w", "line-probe-then-pathfinder", "incumbent-v2"];

    /// Escape on / off by features, on the auto-search records (`archive/zoo-portfolio/search-records.jsonl`,
    /// budget 5e7): per router, template `std` (with `escape-flow`) vs `noesc` (the same without it); per board the
    /// features of boards where escape helped / hurt, and a leave-one-family-out nearest-centroid choice between the
    /// two against "always the better one on the training folds".
    /// `cargo test --release escape_lofo -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn escape_lofo() {
        let feats = all_features();
        let recs = crate::zoo::arena::read_records(&evidence().join("zoo-portfolio/search-records.jsonl"));
        let get = |b: &str, a: &str| recs.iter().find(|r| r.board == b && r.algo == a);
        let mut out = vec![];
        let (mut tot_sel, mut tot_one, mut tot_orc) = (0usize, 0usize, 0usize);
        let (mut r_sel, mut r_one, mut n_all) = (0.0, 0.0, 0usize);
        for router in crate::zoo::algos::auto_pipeline::ROUTERS {
            let cands = vec![format!("c.std.{router}"), format!("c.noesc.{router}")];
            let mut rows = vec![];
            for (id, (m, f)) in &feats {
                let (Some(a), Some(b)) = (get(id, &cands[0]), get(id, &cands[1])) else { continue };
                rows.push((id.clone(), family(m), *f, vec![a.score.key(), b.score.key()], vec![a.score.unrouted, b.score.unrouted]));
            }
            if rows.is_empty() {
                continue;
            }
            // features where escape helped / hurt
            let (mut help, mut hurt) = (vec![], vec![]);
            for r in &rows {
                match crate::rank::cmp_keys(&r.3[0], &r.3[1]) {
                    std::cmp::Ordering::Less => help.push(r),
                    std::cmp::Ordering::Greater => hurt.push(r),
                    _ => {}
                }
            }
            let fmean = |v: &Vec<&(String, String, [f64; NF], Vec<Vec<f64>>, Vec<usize>)>| (0..NF).map(|i| v.iter().map(|r| r.2[i]).sum::<f64>() / v.len().max(1) as f64).collect::<Vec<f64>>();
            let fams: std::collections::BTreeSet<String> = rows.iter().map(|r| r.1.clone()).collect();
            let (mut sel_u, mut one_u, mut orc_u, mut sel_r, mut one_r) = (0usize, 0usize, 0usize, 0.0, 0.0);
            for fam in &fams {
                let tr: Vec<_> = rows.iter().filter(|r| &r.1 != fam).collect();
                let wins0 = tr.iter().filter(|r| crate::rank::cmp_keys(&r.3[0], &r.3[1]) != std::cmp::Ordering::Greater).count();
                let single = if 2 * wins0 >= tr.len() { 0 } else { 1 };
                let order = if single == 0 { vec![0, 1] } else { vec![1, 0] };
                let ordered: Vec<String> = order.iter().map(|&j| cands[j].clone()).collect();
                let model = fit(&tr.iter().map(|r| (r.2, order.iter().map(|&j| r.3[j].clone()).collect())).collect::<Vec<_>>(), &ordered);
                for r in rows.iter().filter(|r| &r.1 == fam) {
                    let pj = cands.iter().position(|c| c == model.pick(&r.2)).unwrap();
                    let nr = norm_ranks(&r.3);
                    let oj = if crate::rank::cmp_keys(&r.3[0], &r.3[1]) == std::cmp::Ordering::Greater { 1 } else { 0 };
                    sel_u += r.4[pj];
                    one_u += r.4[single];
                    orc_u += r.4[oj];
                    sel_r += nr[pj];
                    one_r += nr[single];
                }
            }
            tot_sel += sel_u;
            tot_one += one_u;
            tot_orc += orc_u;
            r_sel += sel_r;
            r_one += one_r;
            n_all += rows.len();
            out.push(serde_json::json!({"router": router, "boards": rows.len(), "escape_helps": help.len(), "escape_hurts": hurt.len(),
                "helps_on": help.iter().map(|r| r.0.clone()).collect::<Vec<_>>(), "hurts_on": hurt.iter().map(|r| r.0.clone()).collect::<Vec<_>>(),
                "feature_mean_helps": fmean(&help), "feature_mean_hurts": fmean(&hurt),
                "lofo": {"centroid_unrouted": sel_u, "centroid_mean_rank": sel_r / rows.len() as f64, "single_unrouted": one_u, "single_mean_rank": one_r / rows.len() as f64, "oracle_unrouted": orc_u}}));
        }
        let res = serde_json::json!({"features": FEATURE_NAMES, "per_router": out, "pooled": {"boards": n_all, "centroid_unrouted": tot_sel, "single_unrouted": tot_one, "oracle_unrouted": tot_orc, "centroid_mean_rank": r_sel / n_all.max(1) as f64, "single_mean_rank": r_one / n_all.max(1) as f64}});
        println!("{}", serde_json::to_string_pretty(&res).unwrap());
        let _ = std::fs::write(evidence().join("zoo-portfolio/escape-lofo.json"), serde_json::to_string_pretty(&res).unwrap());
    }

    /// Leave-one-family-out validation of the selector against the best single pipeline (chosen on the training
    /// folds), on the baseline records. `cargo test --release select_lofo -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn select_lofo() {
        let feats = all_features();
        // KOPT_SELECT_SRC=search: the auto-search records (budget 5e7) and its 8 best compositions as candidates
        let search = std::env::var("KOPT_SELECT_SRC").map(|v| v == "search").unwrap_or(false);
        let (base, cands): (BTreeMap<(String, String), crate::zoo::arena::RunRecord>, Vec<String>) = if search {
            let recs = crate::zoo::arena::read_records(&evidence().join("zoo-portfolio/search-records.jsonl"));
            let rep: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(evidence().join("zoo-portfolio/auto-search.json")).unwrap()).unwrap();
            let c: Vec<String> = rep["overall"].as_array().unwrap().iter().take(8).map(|x| x["algo"].as_str().unwrap().to_string()).collect();
            (recs.into_iter().map(|r| ((r.board.clone(), r.algo.clone()), r)).collect(), c)
        } else {
            (baseline(), CANDS.iter().map(|s| s.to_string()).collect())
        };
        // boards with a record for every candidate
        let mut rows: Vec<(String, String, [f64; NF], Vec<Vec<f64>>, Vec<usize>)> = vec![];
        for (id, (m, f)) in &feats {
            let recs: Option<Vec<&crate::zoo::arena::RunRecord>> = cands.iter().map(|a| base.get(&(id.clone(), a.clone()))).collect();
            let Some(recs) = recs else { continue };
            let keys: Vec<Vec<f64>> = recs.iter().map(|r| r.score.key()).collect();
            rows.push((id.clone(), family(m), *f, keys, recs.iter().map(|r| r.score.unrouted).collect()));
        }
        let fams: std::collections::BTreeSet<String> = rows.iter().map(|r| r.1.clone()).collect();
        let mut table = vec![];
        let (mut sel_rank, mut one_rank, mut orc_rank, mut knn_rank) = (vec![], vec![], vec![], vec![]);
        let (mut sel_u, mut one_u, mut orc_u, mut knn_u) = (0usize, 0usize, 0usize, 0usize);
        for fam in &fams {
            let tr: Vec<&(String, String, [f64; NF], Vec<Vec<f64>>, Vec<usize>)> = rows.iter().filter(|r| &r.1 != fam).collect();
            let te: Vec<&(String, String, [f64; NF], Vec<Vec<f64>>, Vec<usize>)> = rows.iter().filter(|r| &r.1 == fam).collect();
            // best single on the training folds (mean normalised rank among the candidates)
            let mut mr = vec![0.0; cands.len()];
            for r in &tr {
                for (j, x) in norm_ranks(&r.3).iter().enumerate() {
                    mr[j] += x / tr.len() as f64;
                }
            }
            let mut order: Vec<usize> = (0..cands.len()).collect();
            order.sort_by(|&a, &b| mr[a].partial_cmp(&mr[b]).unwrap().then(a.cmp(&b)));
            let single = order[0];
            let ordered: Vec<String> = order.iter().map(|&j| cands[j].clone()).collect();
            let fit_rows: Vec<([f64; NF], Vec<Vec<f64>>)> = tr.iter().map(|r| (r.2, order.iter().map(|&j| r.3[j].clone()).collect())).collect();
            let model = fit(&fit_rows, &ordered);
            for r in &te {
                let nr = norm_ranks(&r.3);
                let pick = model.pick(&r.2).to_string();
                let pj = cands.iter().position(|c| *c == pick).unwrap();
                // kNN (k = 5, z space of the model): candidate with the best mean rank among the neighbours
                let z = model.z(&r.2);
                let mut nb: Vec<(f64, usize)> = tr.iter().enumerate().map(|(i, t)| ((0..NF).map(|k| (model.z(&t.2)[k] - z[k]).powi(2)).sum::<f64>(), i)).collect();
                nb.sort_by(|a, b| a.partial_cmp(b).unwrap());
                let mut kr = vec![0.0; cands.len()];
                for (_, i) in nb.iter().take(5) {
                    for (j, x) in norm_ranks(&tr[*i].3).iter().enumerate() {
                        kr[j] += x;
                    }
                }
                let kj = (0..cands.len()).min_by(|&a, &b| kr[a].partial_cmp(&kr[b]).unwrap().then(order.iter().position(|&o| o == a).cmp(&order.iter().position(|&o| o == b)))).unwrap();
                let oj = (0..cands.len()).min_by(|&a, &b| crate::rank::cmp_keys(&r.3[a], &r.3[b]).then(a.cmp(&b))).unwrap();
                sel_rank.push(nr[pj]);
                one_rank.push(nr[single]);
                orc_rank.push(nr[oj]);
                knn_rank.push(nr[kj]);
                sel_u += r.4[pj];
                one_u += r.4[single];
                orc_u += r.4[oj];
                knn_u += r.4[kj];
                table.push(serde_json::json!({"board": r.0, "family": fam, "single": cands[single], "single_unrouted": r.4[single], "single_rank": nr[single],
                    "centroid_pick": pick, "centroid_unrouted": r.4[pj], "centroid_rank": nr[pj], "knn_pick": cands[kj], "knn_unrouted": r.4[kj], "knn_rank": nr[kj], "oracle": cands[oj], "oracle_unrouted": r.4[oj]}));
            }
        }
        let mean = |v: &Vec<f64>| v.iter().sum::<f64>() / v.len().max(1) as f64;
        let summary = serde_json::json!({
            "boards": rows.len(), "families": fams.len(), "candidates": cands,
            "metric": if search { "normalised rank among the candidates (0 best), auto-search records at budget 5e7; unrouted summed" } else { "normalised rank among the candidates (0 best), baseline records at budget 2e8; unrouted summed" },
            "best_single_oof": {"mean_rank": mean(&one_rank), "unrouted": one_u},
            "nearest_centroid_oof": {"mean_rank": mean(&sel_rank), "unrouted": sel_u},
            "knn5_oof": {"mean_rank": mean(&knn_rank), "unrouted": knn_u},
            "oracle": {"mean_rank": mean(&orc_rank), "unrouted": orc_u},
        });
        println!("{}", serde_json::to_string_pretty(&summary).unwrap());
        for t in &table {
            println!("{t}");
        }
        // the model on all of train (to paste into `fitted` if it wins)
        let mut mr = vec![0.0; cands.len()];
        for r in &rows {
            for (j, x) in norm_ranks(&r.3).iter().enumerate() {
                mr[j] += x / rows.len() as f64;
            }
        }
        let mut order: Vec<usize> = (0..cands.len()).collect();
        order.sort_by(|&a, &b| mr[a].partial_cmp(&mr[b]).unwrap().then(a.cmp(&b)));
        let ordered: Vec<String> = order.iter().map(|&j| cands[j].clone()).collect();
        let full = fit(&rows.iter().map(|r| (r.2, order.iter().map(|&j| r.3[j].clone()).collect())).collect::<Vec<_>>(), &ordered);
        println!("full-train model: {full:?}");
        let out = evidence().join(if search { "zoo-portfolio/select-lofo-search.json" } else { "zoo-portfolio/select-lofo.json" });
        let _ = std::fs::write(out, serde_json::to_string_pretty(&serde_json::json!({"summary": summary, "per_board": table, "full_model": format!("{full:?}"), "train_mean_rank": order.iter().map(|&j| (cands[j].clone(), mr[j])).collect::<Vec<_>>()})).unwrap());
    }
}
