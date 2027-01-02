//! `z3-global` (Route) and `escape-then-z3-global`: Z3 path selection on the tile graph (`zoo/ir/global_graph.rs`),
//! then detailed maze routing inside the chosen corridors.
//!
//! Needs the cargo feature `smt` (build: see `zoo/algos/z3_window.rs`); without it nothing is registered.
//!
//! 1. **Incumbent**: negotiated-congestion global routing (PathFinder, as `global-corridor`: costs
//!    `base (1 + history) (1 + pres overflow)`, `iters` passes) gives one tile path per two-pin connection
//!    (`GlobalGraph::decompose`, Prim order) and the history prices.
//! 2. **Candidates** per connection (at most `k`, distinct): the incumbent's path; the shortest path under the
//!    history prices; one per routing layer with the other layers' edges priced x4 (layer patterns); and penalty
//!    diversification (the resources of the paths found so far priced x2, searched again).
//! 3. **Z3** chooses one candidate per connection: lexicographic MaxSAT (`GMode::MaxSat`, `Optimize`): min overflow
//!    (unary: for a resource with residual capacity `c` and candidate literals `L`, soft `atmost(L, c + t)` for
//!    every `t`), then min vias, then min length (tiles); `GMode::Tighten` is the same by bound tightening from the
//!    incumbent with unary overflow counters. Connections are solved in batches of `batch` (spatial order: Morton
//!    code of the connection's midpoint tile), each in a fresh context with `rlimit`; the usage of the connections
//!    outside the batch is fixed (decided batches: their choice; later batches: the incumbent); up to `passes`
//!    passes over all batches while one improves. A batch result is kept only when it is lexicographically better
//!    than the current choice on that batch. Measured (rex-pre-regions, ulx3s, hackrf, a 0.8 mm BGA; k = 6): batches of 10
//!    are solved to optimality in < 1.6M rlimit (MaxSAT mean 0.07-0.18M), batches of 20-80 hit 2-8M rlimit UNKNOWN
//!    and improve less; MaxSAT is cheaper than tightening at equal result, hence the defaults.
//! 4. **Detailed**: nets in `general::net_order` (seeded), the maze search of `greedy-lee` (copied from
//!    `global-corridor`, where it is private) restricted to the chosen tiles on their layers, then +1 tile on every
//!    layer, +3 tiles, then unrestricted; a level is kept when all components join and the copper is legal against
//!    the board and the nets kept so far (`check_new_copper`).
//!
//! Departures: the overflow is counted per connection, not per net (two connections of one net sharing a tile edge
//! count twice) — conservative; detailed routing is sequential (no rip-up), the `complete` pass in the wrapped
//! variant routes what the corridors could not.

use crate::zoo::registry::Registry;

pub fn register(r: &mut Registry) {
    #[cfg(feature = "smt")]
    imp::register(r);
    #[cfg(not(feature = "smt"))]
    let _ = r;
}

#[cfg(feature = "smt")]
pub use imp::*;

#[cfg(feature = "smt")]
mod imp {
    use std::cmp::Reverse;
    use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

    use rayon::prelude::*;
    use z3::ast::Bool;
    use z3::{Optimize, Params, SatResult, Symbol};

    use crate::geom::merge_collinear;
    use crate::obstacles::{check_new_copper, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg};
    use crate::route::grid::{Grid, FREE};
    use crate::route::{conn, general};
    use crate::zoo::algos::global_corridor::GlobalCorridor;
    use crate::zoo::budget::Budget;
    use crate::zoo::ir::global_graph::{GlobalGraph, GlobalParams, Res, Usage};
    use crate::zoo::ir::grid::GridParams;
    use crate::zoo::ir::obstacles::ObsParams;
    use crate::zoo::registry::Registry;
    use crate::zoo::stages::complete::Complete;
    use crate::zoo::stages::escape_flow::{EscapeFlow, PruneStubs};
    use crate::zoo::stages::tidy::Tidy;
    use crate::zoo::{derive, mix_seed, score, Board, Ctx, Kind, Pipeline, Stage};

    pub fn register(r: &mut Registry) {
        r.algo(Z3Global::default(), "global routing on the tile graph: Z3 MaxSAT picks one of k candidate tile paths per connection (overflow, vias, length) in rlimit-bounded batches, PathFinder plan as incumbent; maze routing in the corridors; needs --features smt");
        r.algo(
            Pipeline::new("escape-then-z3-global", Kind::Route).then(EscapeFlow::default(), 0).then(Z3Global::default(), 3).then(Complete::default(), 1).then(PruneStubs, 0).then(Tidy, 0),
            "escape-flow, z3-global, complete, prune-stubs, tidy; needs --features smt",
        );
        r.algo(
            Pipeline::new("escape-then-global-corridor", Kind::Route).then(EscapeFlow::default(), 0).then(GlobalCorridor::default(), 3).then(Complete::default(), 1).then(PruneStubs, 0).then(Tidy, 0),
            "escape-flow, global-corridor, complete, prune-stubs, tidy (control of escape-then-z3-global, registered with it)",
        );
    }

    pub const RLIMIT_PER_UNIT: u64 = 4;
    const NONE: usize = usize::MAX;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum GMode {
        /// bound tightening from the incumbent (unary overflow counters)
        Tighten,
        /// `Optimize` with lexicographic soft groups
        MaxSat,
    }

    pub struct Z3Global {
        pub mode: GMode,
        pub via_cost: f64,
        pub tile_tracks: usize,
        /// PathFinder passes of the incumbent
        pub iters: usize,
        /// candidates per connection
        pub k: usize,
        /// connections per Z3 batch
        pub batch: usize,
        /// rlimit per batch
        pub rlimit: u64,
        /// passes over all batches (while one improves)
        pub passes: usize,
        /// share of the budget for the global phase (incumbent + candidates + Z3)
        pub global_share: f64,
    }

    impl Default for Z3Global {
        fn default() -> Self {
            Z3Global { mode: GMode::MaxSat, via_cost: 10.0, tile_tracks: 10, iters: 6, k: 6, batch: 10, rlimit: 2_000_000, passes: 3, global_share: 0.25 }
        }
    }

    // ------------------------------------------------------------------------------------------------ tile search

    /// Dijkstra on the tile graph from `src` to any of `tgt` with per-resource costs; None: unreachable or budget out.
    fn search(gg: &GlobalGraph, src: &[usize], tgt: &BTreeSet<usize>, cost: &dyn Fn(Res, usize) -> f64, budget: &Budget) -> (Option<Vec<usize>>, bool) {
        let nn = gg.n_nodes();
        let mut dist = vec![f64::INFINITY; nn];
        let mut prev = vec![NONE; nn];
        let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
        for &s in src {
            dist[s] = 0.0;
            heap.push(Reverse((0, s)));
        }
        let mut pops = 0u64;
        let mut found = NONE;
        let mut out = false;
        while let Some(Reverse((pq, u))) = heap.pop() {
            if pq > (dist[u] * 1e6) as u64 {
                continue;
            }
            pops += 1;
            if pops % 256 == 0 && !budget.spend(256) {
                out = true;
                break;
            }
            if tgt.contains(&u) {
                found = u;
                break;
            }
            for (v, r) in gg.neighbors(u) {
                let nd = dist[u] + cost(r, v);
                if nd < dist[v] {
                    dist[v] = nd;
                    prev[v] = u;
                    heap.push(Reverse(((nd * 1e6) as u64, v)));
                }
            }
        }
        budget.spend(pops % 256);
        if found == NONE {
            return (None, out);
        }
        let mut p = vec![found];
        while prev[*p.last().unwrap()] != NONE {
            p.push(prev[*p.last().unwrap()]);
        }
        p.reverse();
        (Some(p), out)
    }

    fn base_cost(r: Res) -> f64 {
        match r {
            Res::Edge(_) => 1.0,
            Res::Via(_) => 0.5,
        }
    }

    /// Distinct resources of one path.
    fn res_of(gg: &GlobalGraph, p: &[usize]) -> Vec<Res> {
        gg.path_res(&[p.to_vec()])
    }

    /// One two-pin connection of a net.
    #[derive(Clone, Debug)]
    pub struct Connection {
        pub net: String,
        pub src: Vec<usize>,
        pub dst: Vec<usize>,
        /// candidate tile paths (0: the incumbent when there is one)
        pub cands: Vec<Vec<usize>>,
        pub res: Vec<Vec<Res>>,
        pub vias: Vec<u32>,
        pub len: Vec<u32>,
        pub inc: Option<usize>,
    }

    /// PathFinder incumbent: per net, its connections with the incumbent path; and the history prices.
    fn incumbent(gg: &GlobalGraph, nets: &[String], iters: usize, budget: &Budget) -> (BTreeMap<String, Vec<(usize, usize, Option<Vec<usize>>)>>, Usage) {
        let mut use_ = gg.base.clone();
        let mut hist = Usage::zero(gg);
        let mut pres = 1.0;
        let mut plan: BTreeMap<String, (Vec<(usize, usize, Option<Vec<usize>>)>, Vec<Res>)> = BTreeMap::new();
        'outer: for it in 0..iters.max(1) {
            for n in nets {
                if let Some((_, res)) = plan.get(n) {
                    if it > 0 && res.iter().all(|&r| use_.over(gg, r) == 0) {
                        continue;
                    }
                    let res = res.clone();
                    use_.add_all(&res, -1);
                }
                let ts = &gg.terms[n];
                let mut tree: BTreeSet<usize> = BTreeSet::new();
                let conns = gg.decompose(n);
                if let Some(&(i, _)) = conns.first() {
                    tree.extend(ts[i].nodes.iter().cloned());
                }
                let mut out = vec![];
                let mut paths = vec![];
                for (i, j) in conns {
                    if ts[j].nodes.iter().any(|x| tree.contains(x)) {
                        tree.extend(ts[j].nodes.iter().cloned());
                        continue;
                    }
                    let tgt: BTreeSet<usize> = ts[j].nodes.iter().cloned().collect();
                    let src: Vec<usize> = tree.iter().cloned().collect();
                    let cost = |r: Res, _v: usize| {
                        let cap = gg.capacity(r);
                        let ov = (use_.get(r) + 1 - cap).max(0) as f64;
                        let mut c = base_cost(r) * (1.0 + hist.get(r) as f64) * (1.0 + pres * ov);
                        if cap <= 0 {
                            c += 4.0;
                        }
                        c
                    };
                    let (p, oob) = search(gg, &src, &tgt, &cost, budget);
                    if oob {
                        break 'outer;
                    }
                    if let Some(p) = &p {
                        tree.extend(p.iter().cloned());
                        paths.push(p.clone());
                    }
                    tree.extend(ts[j].nodes.iter().cloned());
                    out.push((i, j, p));
                }
                let res = gg.path_res(&paths);
                use_.add_all(&res, 1);
                plan.insert(n.clone(), (out, res));
            }
            if use_.total_overflow(gg) == 0 {
                break;
            }
            for e in 0..use_.edge.len() {
                if use_.over(gg, Res::Edge(e)) > 0 {
                    hist.edge[e] += 1;
                }
            }
            for t in 0..use_.via.len() {
                if use_.over(gg, Res::Via(t)) > 0 {
                    hist.via[t] += 1;
                }
            }
            pres *= 2.0;
        }
        (plan.into_iter().map(|(n, (c, _))| (n, c)).collect(), hist)
    }

    /// Candidate paths of one connection.
    fn candidates(gg: &GlobalGraph, c: &mut Connection, hist: &Usage, k: usize, budget: &Budget) {
        let tgt: BTreeSet<usize> = c.dst.iter().cloned().collect();
        let mut seen: BTreeSet<Vec<usize>> = c.cands.iter().cloned().collect();
        let mut push = |c: &mut Connection, p: Vec<usize>| {
            if c.cands.len() < k && seen.insert(p.clone()) {
                c.cands.push(p);
            }
        };
        let h = |r: Res| 1.0 + hist.get(r) as f64;
        let (p, _) = search(gg, &c.src, &tgt, &|r, _| base_cost(r) * h(r), budget);
        if let Some(p) = p {
            push(c, p);
        }
        for l in 0..gg.nl {
            if c.cands.len() >= k {
                break;
            }
            let (p, _) = search(gg, &c.src, &tgt, &|r, v| base_cost(r) * h(r) * if gg.unnode(v).0 != l { 4.0 } else { 1.0 }, budget);
            if let Some(p) = p {
                push(c, p);
            }
        }
        let mut pen: BTreeMap<Res, f64> = BTreeMap::new();
        for _ in 0..k {
            if c.cands.len() >= k {
                break;
            }
            for p in &c.cands {
                for r in res_of(gg, p) {
                    *pen.entry(r).or_insert(1.0) *= 2.0;
                }
            }
            let (p, _) = search(gg, &c.src, &tgt, &|r, _| base_cost(r) * h(r) * pen.get(&r).copied().unwrap_or(1.0), budget);
            match p {
                Some(p) if !c.cands.contains(&p) => push(c, p),
                _ => break,
            }
        }
        c.res = c.cands.iter().map(|p| res_of(gg, p)).collect();
        c.vias = c.cands.iter().map(|p| p.windows(2).filter(|w| gg.unnode(w[0]).0 != gg.unnode(w[1]).0).count() as u32).collect();
        c.len = c.cands.iter().map(|p| p.len() as u32).collect();
    }

    // ------------------------------------------------------------------------------------------------ Z3 batch

    #[derive(Clone, Debug)]
    pub struct BatchOut {
        pub status: SatResult,
        pub sel: Option<Vec<usize>>,
        pub rlimit_used: u64,
        pub wall_s: f64,
    }

    /// (overflow, vias, length) of a batch selection with the usage of everything else fixed.
    pub fn batch_obj(gg: &GlobalGraph, conns: &[&Connection], sel: &[usize], fixed: &Usage) -> (i64, u64, u64) {
        let mut u = fixed.clone();
        let mut touched = BTreeSet::new();
        for (c, &s) in conns.iter().zip(sel) {
            u.add_all(&c.res[s], 1);
            touched.extend(c.res[s].iter().cloned());
        }
        // overflow on the resources the batch may use, beyond what the fixed usage already overflows
        let mut ov = 0i64;
        for c in conns {
            for rs in &c.res {
                touched.extend(rs.iter().cloned());
            }
        }
        for r in touched {
            let cap = gg.capacity(r);
            ov += ((u.get(r) - cap).max(0) - (fixed.get(r) - cap).max(0)) as i64;
        }
        let v: u64 = conns.iter().zip(sel).map(|(c, &s)| c.vias[s] as u64).sum();
        let l: u64 = conns.iter().zip(sel).map(|(c, &s)| c.len[s] as u64).sum();
        (ov, v, l)
    }

    fn seed_params(seed: u64) -> Params {
        let mut prm = Params::new();
        let sd = (seed % 1_000_000_007) as u32;
        prm.set_u32("random_seed", sd);
        prm.set_u32("smt.random_seed", sd);
        prm.set_u32("sat.random_seed", sd);
        prm
    }

    /// The choice variables of connection `i`, one per candidate path: `x{i}_{j}`.
    fn cand_vars(i: usize, n: usize) -> Vec<Bool> {
        let mut v = Vec::with_capacity(n);
        for j in 0..n {
            v.push(Bool::new_const(format!("x{i}_{j}")));
        }
        v
    }

    fn rlimit_of(st: &z3::Statistics) -> u64 {
        match st.value("rlimit count") {
            Some(z3::StatisticsValue::UInt(v)) => v as u64,
            Some(z3::StatisticsValue::Double(v)) => v as u64,
            None => 0,
        }
    }

    /// Bound tightening from the incumbent `cur`: overflow (unary counters per resource), then vias, then length.
    pub fn solve_batch_tighten(gg: &GlobalGraph, conns: &[&Connection], fixed: &Usage, cur: &[usize], rlimit: u64, seed: u64) -> BatchOut {
        let mut zc = z3::Config::new();
        zc.set_param_value("rlimit", &rlimit.to_string());
        let t0 = std::time::Instant::now();
        let mut o = z3::with_z3_config(&zc, || {
            let sv = z3::Solver::new_for_logic("QF_FD").unwrap_or_else(z3::Solver::new);
            let _ = sv.set_params(&seed_params(seed));
            let x: Vec<Vec<Bool>> = conns.iter().enumerate().map(|(i, c)| cand_vars(i, c.cands.len())).collect();
            for xs in &x {
                sv.assert(&Bool::or(xs));
                if xs.len() >= 2 {
                    sv.assert(&z3::ast::atmost(xs.iter(), 1));
                }
            }
            let mut by_res: BTreeMap<Res, Vec<(usize, usize)>> = BTreeMap::new();
            for (i, c) in conns.iter().enumerate() {
                for (j, rs) in c.res.iter().enumerate() {
                    for &r in rs {
                        by_res.entry(r).or_default().push((i, j));
                    }
                }
            }
            let mut ov: Vec<Bool> = vec![];
            for (ri, (r, v)) in by_res.iter().enumerate() {
                let resid = (gg.capacity(*r) - fixed.get(*r)).max(0) as usize;
                let users: BTreeSet<usize> = v.iter().map(|x| x.0).collect();
                if users.len() <= resid {
                    continue;
                }
                let t = users.len() - resid;
                let os: Vec<Bool> = (0..t).map(|k| Bool::new_const(format!("o{ri}_{k}"))).collect();
                // sum x <= resid + sum o  <=>  sum x + sum !o <= resid + t
                let nos: Vec<Bool> = os.iter().map(|b| b.not()).collect();
                let mut terms: Vec<(&Bool, i32)> = v.iter().map(|&(i, j)| (&x[i][j], 1)).collect();
                terms.extend(nos.iter().map(|b| (b, 1)));
                sv.assert(&Bool::pb_le(&terms, (resid + t) as i32));
                for k in 1..t {
                    sv.assert(&os[k].implies(&os[k - 1]));
                }
                ov.extend(os);
            }
            let vl: Vec<(&Bool, i32)> = conns.iter().enumerate().flat_map(|(i, c)| (0..c.cands.len()).filter(move |&j| c.vias[j] > 0).map(move |j| (i, j, c.vias[j]))).map(|(i, j, v)| (&x[i][j], v as i32)).collect();
            let ll: Vec<(&Bool, i32)> = conns.iter().enumerate().flat_map(|(i, c)| (0..c.cands.len()).map(move |j| (i, j, c.len[j]))).map(|(i, j, l)| (&x[i][j], l as i32)).collect();
            let read = |sv: &z3::Solver| -> Vec<usize> {
                let m = sv.get_model().unwrap();
                x.iter().map(|xs| xs.iter().position(|b| m.eval(b, true).and_then(|r| r.as_bool()).unwrap_or(false)).unwrap_or(0)).collect()
            };
            let mut sel = cur.to_vec();
            let mut status = SatResult::Sat;
            let mut lvl = 0;
            for phase in 0..3 {
                loop {
                    let (o_, v_, l_) = batch_obj(gg, conns, &sel, fixed);
                    let val = [o_ as i64, v_ as i64, l_ as i64][phase];
                    if val <= 0 || (phase == 2 && val as usize <= conns.len()) {
                        break;
                    }
                    let u = rlimit_of(&sv.get_statistics());
                    if u >= rlimit {
                        status = SatResult::Unknown;
                        break;
                    }
                    sv.push();
                    match phase {
                        0 => sv.assert(&z3::ast::atmost(ov.iter(), (val - 1) as u32)),
                        1 => sv.assert(&Bool::pb_le(&vl, (val - 1) as i32)),
                        _ => sv.assert(&Bool::pb_le(&ll, (val - 1) as i32)),
                    }
                    let mut lp = Params::new();
                    lp.set_u32("rlimit", (rlimit - u).min(u32::MAX as u64) as u32);
                    let _ = sv.set_params(&lp);
                    let r = sv.check();
                    if r == SatResult::Sat {
                        let ns = read(&sv);
                        let _ = sv.pop(1);
                        // the unary counters may over-count: keep only real improvements
                        if batch_obj(gg, conns, &ns, fixed) < batch_obj(gg, conns, &sel, fixed) {
                            sel = ns;
                        } else {
                            break;
                        }
                    } else {
                        let _ = sv.pop(1);
                        if r == SatResult::Unknown {
                            status = SatResult::Unknown;
                        }
                        break;
                    }
                }
                if status == SatResult::Unknown {
                    break;
                }
                let (o_, v_, _) = batch_obj(gg, conns, &sel, fixed);
                sv.push();
                lvl += 1;
                match phase {
                    0 => sv.assert(&z3::ast::atmost(ov.iter(), o_ as u32)),
                    1 => sv.assert(&Bool::pb_le(&vl, v_ as i32)),
                    _ => {}
                }
            }
            let _ = sv.pop(lvl);
            BatchOut { status, sel: Some(sel), rlimit_used: rlimit_of(&sv.get_statistics()), wall_s: 0.0 }
        });
        o.wall_s = t0.elapsed().as_secs_f64();
        o
    }

    pub fn solve_batch(gg: &GlobalGraph, conns: &[&Connection], fixed: &Usage, rlimit: u64, seed: u64) -> BatchOut {
        let mut zc = z3::Config::new();
        zc.set_param_value("rlimit", &rlimit.to_string());
        let t0 = std::time::Instant::now();
        let mut o = z3::with_z3_config(&zc, || {
            let opt = Optimize::new();
            let mut prm = Params::new();
            let sd = (seed % 1_000_000_007) as u32;
            prm.set_u32("random_seed", sd);
            prm.set_u32("smt.random_seed", sd);
            prm.set_u32("sat.random_seed", sd);
            let _ = opt.set_params(&prm);
            let x: Vec<Vec<Bool>> = conns.iter().enumerate().map(|(i, c)| cand_vars(i, c.cands.len())).collect();
            for xs in &x {
                opt.assert(&Bool::or(xs));
                if xs.len() >= 2 {
                    opt.assert(&z3::ast::atmost(xs.iter(), 1));
                }
            }
            let mut by_res: BTreeMap<Res, Vec<(usize, usize)>> = BTreeMap::new();
            for (i, c) in conns.iter().enumerate() {
                for (j, rs) in c.res.iter().enumerate() {
                    for &r in rs {
                        by_res.entry(r).or_default().push((i, j));
                    }
                }
            }
            let g = |n: &str| Some(Symbol::String(n.into()));
            for (r, v) in &by_res {
                let resid = (gg.capacity(*r) - fixed.get(*r)).max(0) as usize;
                // the most connections that can use r at once: one per connection
                let users: BTreeSet<usize> = v.iter().map(|x| x.0).collect();
                if users.len() <= resid {
                    continue;
                }
                let lits: Vec<&Bool> = v.iter().map(|&(i, j)| &x[i][j]).collect();
                for t in resid..users.len() {
                    opt.assert_soft(&z3::ast::atmost(lits.iter().cloned(), t as u32), 1u64, g("a_overflow"));
                }
            }
            for (i, c) in conns.iter().enumerate() {
                for j in 0..c.cands.len() {
                    if c.vias[j] > 0 {
                        opt.assert_soft(&x[i][j].not(), c.vias[j] as u64, g("b_vias"));
                    }
                }
            }
            for (i, c) in conns.iter().enumerate() {
                for j in 0..c.cands.len() {
                    opt.assert_soft(&x[i][j].not(), c.len[j].max(1) as u64, g("c_len"));
                }
            }
            let st = opt.check(&[]);
            let sel = opt.get_model().map(|m| {
                x.iter().map(|xs| xs.iter().position(|b| m.eval(b, true).and_then(|r| r.as_bool()).unwrap_or(false)).unwrap_or(0)).collect::<Vec<usize>>()
            });
            let used = match opt.get_statistics().value("rlimit count") {
                Some(z3::StatisticsValue::UInt(v)) => v as u64,
                Some(z3::StatisticsValue::Double(v)) => v as u64,
                None => 0,
            };
            BatchOut { status: st, sel, rlimit_used: used, wall_s: 0.0 }
        });
        o.wall_s = t0.elapsed().as_secs_f64();
        o
    }

    fn morton(x: usize, y: usize) -> u64 {
        let mut m = 0u64;
        for b in 0..20 {
            m |= (((x >> b) & 1) as u64) << (2 * b);
            m |= (((y >> b) & 1) as u64) << (2 * b + 1);
        }
        m
    }

    /// Global phase result: chosen tile paths per net, plus statistics.
    pub struct Plan {
        pub paths: BTreeMap<String, Vec<Vec<usize>>>,
        pub stats: serde_json::Value,
    }

    pub fn global_plan(gg: &GlobalGraph, order: &[String], z: &Z3Global, budget: &std::sync::Arc<Budget>, seed: u64) -> Plan {
        let nets: Vec<String> = order.iter().filter(|n| gg.terms.get(*n).map(|t| t.len() >= 2).unwrap_or(false)).cloned().collect();
        let ib = budget.sub((budget.remaining() as f64 * 0.4) as u64);
        let (inc, hist) = incumbent(gg, &nets, z.iters, &ib);
        // connections in net order
        let mut conns: Vec<Connection> = vec![];
        for n in &nets {
            let Some(cs) = inc.get(n) else { continue };
            let ts = &gg.terms[n];
            for (i, j, p) in cs {
                let mut c = Connection { net: n.clone(), src: ts[*i].nodes.clone(), dst: ts[*j].nodes.clone(), cands: vec![], res: vec![], vias: vec![], len: vec![], inc: None };
                if let Some(p) = p {
                    c.cands.push(p.clone());
                    c.inc = Some(0);
                }
                conns.push(c);
            }
        }
        let cb = budget.sub((budget.remaining() as f64 * 0.5) as u64);
        let k = z.k;
        conns.par_iter_mut().for_each(|c| candidates(gg, c, &hist, k, &cb));
        // drop connections without any candidate
        conns.retain(|c| !c.cands.is_empty());
        let mut sel: Vec<usize> = conns.iter().map(|c| c.inc.unwrap_or(0)).collect();
        let mut usage = gg.base.clone();
        for (c, &s) in conns.iter().zip(&sel) {
            usage.add_all(&c.res[s], 1);
        }
        let inc_over = usage.total_overflow(gg);
        // batches in spatial order
        let mut idx: Vec<usize> = (0..conns.len()).collect();
        let key = |c: &Connection| {
            let (_, ax, ay) = gg.unnode(c.src[0]);
            let (_, bx, by) = gg.unnode(c.dst[0]);
            morton((ax + bx) / 2, (ay + by) / 2)
        };
        idx.sort_by_key(|&i| (key(&conns[i]), i));
        let batch = z.batch.max(1);
        let mut st = vec![];
        let (mut improved, mut kept_inc, mut unknown, mut rl_total) = (0, 0, 0, 0u64);
        let chunks: Vec<&[usize]> = idx.chunks(batch).collect();
        let nch = chunks.len();
        let mut pass_improved = false;
        for (bi, chunk) in (0..z.passes.max(1) * nch).map(|i| (i, chunks[i % nch])) {
            if bi > 0 && bi % nch == 0 {
                if !pass_improved {
                    break;
                }
                pass_improved = false;
            }
            if budget.exhausted() {
                break;
            }
            let rl = z.rlimit.min(budget.remaining().saturating_mul(RLIMIT_PER_UNIT));
            if rl < 10_000 {
                break;
            }
            let cs: Vec<&Connection> = chunk.iter().map(|&i| &conns[i]).collect();
            let mut fixed = usage.clone();
            for &i in chunk {
                fixed.add_all(&conns[i].res[sel[i]], -1);
            }
            let cur: Vec<usize> = chunk.iter().map(|&i| sel[i]).collect();
            let o = match z.mode {
                GMode::Tighten => solve_batch_tighten(gg, &cs, &fixed, &cur, rl, mix_seed(seed, bi as u64)),
                GMode::MaxSat => solve_batch(gg, &cs, &fixed, rl, mix_seed(seed, bi as u64)),
            };
            rl_total += o.rlimit_used;
            budget.spend(o.rlimit_used.min(rl) / RLIMIT_PER_UNIT + chunk.len() as u64);
            let before = batch_obj(gg, &cs, &cur, &fixed);
            let ncand: usize = cs.iter().map(|c| c.cands.len()).sum();
            let mut after = before;
            if o.status == SatResult::Unknown {
                unknown += 1;
            }
            if let Some(ns) = &o.sel {
                let a = batch_obj(gg, &cs, ns, &fixed);
                if a < before {
                    after = a;
                    improved += 1;
                    pass_improved = true;
                    for (p, &i) in chunk.iter().enumerate() {
                        sel[i] = ns[p];
                    }
                } else {
                    kept_inc += 1;
                }
            } else {
                kept_inc += 1;
            }
            usage = fixed;
            for &i in chunk {
                usage.add_all(&conns[i].res[sel[i]], 1);
            }
            st.push(serde_json::json!({"conns": chunk.len(), "cands": ncand, "status": format!("{:?}", o.status), "rlimit": o.rlimit_used, "wall_s": o.wall_s, "before": [before.0, before.1, before.2], "after": [after.0, after.1, after.2]}));
        }
        let mut paths: BTreeMap<String, Vec<Vec<usize>>> = BTreeMap::new();
        for (c, &s) in conns.iter().zip(&sel) {
            paths.entry(c.net.clone()).or_default().push(c.cands[s].clone());
        }
        let stats = serde_json::json!({"conns": conns.len(), "incumbent_overflow": inc_over, "final_overflow": usage.total_overflow(gg), "batches": st.len(), "improved": improved, "kept_incumbent": kept_inc, "unknown": unknown, "rlimit": rl_total, "batch_detail": st});
        Plan { paths, stats }
    }

    // ------------------------------------------------------------------------------------------------ detailed (copy of global-corridor's private maze)

    struct Maze<'a> {
        g: &'a Grid,
        wall_t: Vec<bool>,
        wall_v: Vec<bool>,
        dist: Vec<f64>,
        prev: Vec<usize>,
        tgt: Vec<bool>,
        corr: Vec<bool>,
        restrict: bool,
    }

    impl<'a> Maze<'a> {
        fn usable(&self, k: usize, ni: i32, f: usize) -> bool {
            let v = self.g.mask[k][f];
            (v == FREE || v == ni) && !self.wall_t[f]
        }
        fn allowed(&self, k: usize, ni: i32, f: usize) -> bool {
            self.usable(k, ni, f) && (!self.restrict || self.corr[f] || self.tgt[f])
        }
        fn via_ok(&self, k: usize, ni: i32, c: usize) -> bool {
            let v = self.g.vmask[k][c];
            (v == FREE || v == ni) && !self.wall_v[c]
        }
        fn search(&mut self, k: usize, ni: i32, src: &[usize], via_cost: f64, ctx: &Ctx) -> Option<Vec<usize>> {
            let g = self.g;
            let (nx, ny, nl) = (g.nx, g.ny, g.l);
            let plane = nx * ny;
            let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
            let mut seen: Vec<usize> = vec![];
            for &s in src {
                self.dist[s] = 0.0;
                self.prev[s] = NONE;
                seen.push(s);
                heap.push(Reverse((0, s)));
            }
            let mut found = NONE;
            let mut pops = 0u64;
            while let Some(Reverse((_, u))) = heap.pop() {
                pops += 1;
                if pops % 1024 == 0 && !ctx.budget.spend(1024) {
                    break;
                }
                if self.tgt[u] {
                    found = u;
                    break;
                }
                let (l, y, x) = g.unflat(u);
                let du = self.dist[u];
                let mut relax = |v: usize, c: f64, this: &mut Self, heap: &mut BinaryHeap<Reverse<(u64, usize)>>| {
                    if du + c < this.dist[v] {
                        if this.dist[v].is_infinite() {
                            seen.push(v);
                        }
                        this.dist[v] = du + c;
                        this.prev[v] = u;
                        heap.push(Reverse((((du + c) * 1e6) as u64, v)));
                    }
                };
                for (dy, dx, c) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                    if yy < 0 || xx < 0 || yy >= ny as i64 || xx >= nx as i64 {
                        continue;
                    }
                    let v = g.flat(l, yy as usize, xx as usize);
                    if self.allowed(k, ni, v) {
                        relax(v, c, self, &mut heap);
                    }
                }
                let p = y * nx + x;
                if self.via_ok(k, ni, p) {
                    for l2 in 0..nl {
                        let v = l2 * plane + p;
                        if l2 != l && self.allowed(k, ni, v) {
                            relax(v, via_cost, self, &mut heap);
                        }
                    }
                }
            }
            ctx.budget.spend(pops % 1024);
            let path = (found != NONE).then(|| {
                let mut p = vec![found];
                while self.prev[*p.last().unwrap()] != NONE {
                    p.push(self.prev[*p.last().unwrap()]);
                }
                p.reverse();
                p
            });
            for v in seen {
                self.dist[v] = f64::INFINITY;
                self.prev[v] = NONE;
            }
            path
        }
        #[allow(clippy::type_complexity)]
        fn wall(&mut self, cells: &[usize], vias: &[usize], kernels: &(Vec<(i64, i64)>, Vec<(i64, i64)>, Vec<(i64, i64)>)) {
            let g = self.g;
            let (nx, ny) = (g.nx as i64, g.ny as i64);
            let (kt, kvt, kvv) = kernels;
            let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
            for &f in cells {
                let (l, y, x) = g.unflat(f);
                for &(dy, dx) in kt {
                    if inb(y as i64 + dy, x as i64 + dx) {
                        self.wall_t[g.flat(l, (y as i64 + dy) as usize, (x as i64 + dx) as usize)] = true;
                    }
                }
                for &(dy, dx) in kvt {
                    if inb(y as i64 + dy, x as i64 + dx) {
                        self.wall_v[((y as i64 + dy) * nx + x as i64 + dx) as usize] = true;
                    }
                }
            }
            for &c in vias {
                let (y, x) = ((c / g.nx) as i64, (c % g.nx) as i64);
                for &(dy, dx) in kvt {
                    if inb(y + dy, x + dx) {
                        for l in 0..g.l {
                            self.wall_t[g.flat(l, (y + dy) as usize, (x + dx) as usize)] = true;
                        }
                    }
                }
                for &(dy, dx) in kvv {
                    if inb(y + dy, x + dx) {
                        self.wall_v[((y + dy) * nx + x + dx) as usize] = true;
                    }
                }
            }
        }
        fn join(&mut self, k: usize, ni: i32, comps: &[BTreeSet<usize>], via_cost: f64, ctx: &Ctx) -> Vec<Vec<usize>> {
            let mut comps: Vec<&BTreeSet<usize>> = comps.iter().collect();
            let mut tree: Vec<usize> = comps.remove(0).iter().cloned().collect();
            let mut paths = vec![];
            while !comps.is_empty() {
                for c in &comps {
                    c.iter().for_each(|&f| self.tgt[f] = true);
                }
                let path = self.search(k, ni, &tree, via_cost, ctx);
                for c in &comps {
                    c.iter().for_each(|&f| self.tgt[f] = false);
                }
                let Some(path) = path else { break };
                let end = *path.last().unwrap();
                let j = comps.iter().position(|c| c.contains(&end)).unwrap();
                tree.extend(path.iter().cloned());
                tree.extend(comps.remove(j).iter().cloned());
                paths.push(path);
            }
            paths
        }
    }

    fn realise(g: &Grid, k: usize, paths: &[Vec<usize>]) -> NetRoute {
        let mut segs = vec![];
        let mut vias: Vec<NewVia> = vec![];
        for p in paths {
            let mut run: Vec<(f64, f64)> = vec![];
            let mut run_l = usize::MAX;
            let mut run_w = 0.0;
            let flush = |run: &mut Vec<(f64, f64)>, l: usize, w: f64, segs: &mut Vec<Seg>| {
                if run.len() >= 2 {
                    for s in merge_collinear(run).windows(2) {
                        segs.push(Seg { layer: g.layers[l].clone(), a: s[0], b: s[1], w });
                    }
                }
                run.clear();
            };
            for w in p.windows(2) {
                let ((l0, y0, x0), (l1, y1, x1)) = (g.unflat(w[0]), g.unflat(w[1]));
                if l0 != l1 {
                    flush(&mut run, run_l, run_w, &mut segs);
                    let (d, dr) = g.via_at(k, y1 * g.nx + x1);
                    let xy = g.xy(y1, x1);
                    if !vias.iter().any(|v| v.xy == xy) {
                        vias.push(NewVia { xy, d, drill: dr, layers: None });
                    }
                    continue;
                }
                let sw = g.seg_w(k, w[0], w[1]);
                if l0 != run_l || (sw - run_w).abs() > 1e-12 {
                    let last = run.last().copied();
                    flush(&mut run, run_l, run_w, &mut segs);
                    if let Some(q) = last {
                        if l0 == run_l {
                            run.push(q);
                        }
                    }
                }
                if run.is_empty() {
                    run.push(g.xy(y0, x0));
                }
                run.push(g.xy(y1, x1));
                run_l = l0;
                run_w = sw;
            }
            flush(&mut run, run_l, run_w, &mut segs);
        }
        NetRoute { segs: general::split_at_junctions(&segs), vias }
    }

    impl Stage for Z3Global {
        fn name(&self) -> &str {
            "z3-global"
        }
        fn kind(&self) -> Kind {
            Kind::Route
        }
        fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
            let m = b.model();
            let rules = ctx.rules(b);
            let open = score::fast(b, ctx);
            let nets: Vec<String> = derive::signal_nets(m).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
            if nets.is_empty() {
                return Ok(b.clone());
            }
            let layers = derive::routing_layers(m);
            if layers.is_empty() {
                return Ok(b.clone());
            }
            let order = general::net_order(m, &nets, ctx.seed);
            let gg = ctx.ir::<GlobalGraph>(b, &GlobalParams { layers: layers.clone(), pitch: None, tile_tracks: self.tile_tracks, fills: false });
            let gb = ctx.budget.sub(((ctx.budget.remaining() as f64) * self.global_share) as u64);
            let t0 = std::time::Instant::now();
            let plan = global_plan(&gg, &order, self, &gb, ctx.seed);
            ctx.event(self.name(), "global", serde_json::json!({"stats": plan.stats, "planned": plan.paths.len(), "nets": order.len(), "used": gb.used(), "wall_s": t0.elapsed().as_secs_f64()}));

            let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
            let g = ctx.ir::<Grid>(b, &GridParams { nets: nets.clone(), layers, pitch: None, obs: ObsParams::default() });
            let kernels = g.kernels(&rules);
            let size = g.l * g.ny * g.nx;
            let mut mz = Maze { g: &g, wall_t: vec![false; size], wall_v: vec![false; g.ny * g.nx], dist: vec![f64::INFINITY; size], prev: vec![NONE; size], tgt: vec![false; size], corr: vec![false; size], restrict: false };
            let mut kept = Routes::new();
            let plane = g.nx * g.ny;
            let mut lv_stats: BTreeMap<String, usize> = BTreeMap::new();
            for n in order {
                if ctx.budget.exhausted() {
                    break;
                }
                let (k, ni) = (g.cls_of[&n], g.ni[&n]);
                let items: Vec<&crate::obstacles::Item> = obs.items.iter().filter(|it| it.net == n).collect();
                let mut comps: Vec<BTreeSet<usize>> = vec![];
                for comp in conn::components(&items) {
                    let mut cs = BTreeSet::new();
                    for &i in &comp {
                        let it = items[i];
                        if it.kind == ItemKind::Hole {
                            continue;
                        }
                        if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                            cs.extend(g.copper_cells(it, li).into_iter().filter(|&f| mz.usable(k, ni, f)));
                        }
                    }
                    if !cs.is_empty() {
                        comps.push(cs);
                    }
                }
                if comps.len() < 2 {
                    continue;
                }
                let nodes: Vec<usize> = plan.paths.get(&n).map(|ps| ps.iter().flatten().cloned().collect::<BTreeSet<usize>>().into_iter().collect()).unwrap_or_default();
                let mut levels: Vec<Option<(usize, bool)>> = vec![];
                if !nodes.is_empty() {
                    levels.extend([Some((0, false)), Some((1, true)), Some((3, true))]);
                }
                levels.push(None);
                let mut best: Option<(usize, NetRoute, Vec<Vec<usize>>, String)> = None;
                for lv in levels {
                    if ctx.budget.exhausted() {
                        break;
                    }
                    let cells = match lv {
                        Some((mg, all)) => gg.corridor(&g, &nodes, mg, all),
                        None => vec![],
                    };
                    cells.iter().for_each(|&f| mz.corr[f] = true);
                    mz.restrict = lv.is_some();
                    let paths = mz.join(k, ni, &comps, self.via_cost, ctx);
                    cells.iter().for_each(|&f| mz.corr[f] = false);
                    mz.restrict = false;
                    if paths.is_empty() || best.as_ref().map(|b| b.0 >= paths.len()).unwrap_or(false) {
                        continue;
                    }
                    let route = realise(&g, k, &paths);
                    let mut trial = kept.clone();
                    trial.insert(n.clone(), route.clone());
                    if !check_new_copper(&obs, &trial, &rules).is_empty() {
                        continue;
                    }
                    let full = paths.len() + 1 == comps.len();
                    best = Some((paths.len(), route, paths, format!("{lv:?}")));
                    if full {
                        break;
                    }
                }
                let Some((_, route, paths, lv)) = best else { continue };
                *lv_stats.entry(lv).or_default() += 1;
                let cells: Vec<usize> = paths.iter().flatten().cloned().collect();
                let vias: Vec<usize> = paths.iter().flat_map(|p| p.windows(2).filter(|w| w[0] / plane != w[1] / plane).map(|w| w[1] % plane)).collect();
                mz.wall(&cells, &vias, &kernels);
                kept.insert(n.clone(), route);
            }
            ctx.event(self.name(), "detailed", serde_json::json!({"levels": lv_stats, "nets": kept.len()}));
            let ed = general::Edits { engine: "z3-global".into(), rip_mode: "none".into(), routes: kept, no_merge: true, ..Default::default() };
            Ok(b.apply(&ed))
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::zoo::fixtures;

        #[test]
        fn routes_the_crossing_board_deterministically() {
            let b = Board::new(fixtures::crossing());
            let run = || {
                let ctx = Ctx::new(Default::default(), 3, Budget::new(20_000_000, None));
                Z3Global::default().run(&b, &ctx).unwrap()
            };
            let (o1, o2) = (run(), run());
            assert_eq!(o1.hash(), o2.hash());
            let ctx = Ctx::plain(0);
            assert!(score::fast(&o1, &ctx).unrouted < score::fast(&b, &ctx).unrouted);
        }

        #[test]
        fn z3_batch_never_worse_than_incumbent() {
            let b = Board::new(fixtures::crossing());
            let ctx = Ctx::plain(0);
            let gg = ctx.ir::<GlobalGraph>(&b, &GlobalParams::default());
            let nets = derive::signal_nets(b.model());
            let plan = global_plan(&gg, &nets, &Z3Global::default(), &Budget::unlimited(), 1);
            for n in &nets {
                if gg.terms[n].len() >= 2 {
                    assert!(plan.paths.contains_key(n), "{n} planned");
                }
            }
            let st = &plan.stats;
            assert!(st["final_overflow"].as_i64().unwrap() <= st["incumbent_overflow"].as_i64().unwrap());
        }

        /// `Z3G_MODEL=b.json cargo test --release --features smt z3_global_events -- --ignored --nocapture`
        #[test]
        #[ignore]
        fn z3_global_events() {
            let Ok(path) = std::env::var("Z3G_MODEL") else { return };
            let b = Board::load(std::path::Path::new(&path)).unwrap();
            let sink = std::sync::Arc::new(crate::zoo::MemSink::default());
            let c0 = Ctx::new(Default::default(), 0, Budget::new(200_000_000, None));
            let ctx = Ctx { log: sink.clone(), ..c0 };
            let t0 = std::time::Instant::now();
            let out = Z3Global::default().run(&b, &ctx).unwrap();
            println!("wall {:.2}s used {} unrouted {} -> {}", t0.elapsed().as_secs_f64(), ctx.budget.used(), score::fast(&b, &ctx).unrouted, score::fast(&out, &ctx).unrouted);
            for e in sink.0.lock().unwrap().iter() {
                let mut e = e.clone();
                if let Some(d) = e.pointer_mut("/kv/stats/batch_detail") {
                    let v = d.as_array().cloned().unwrap_or_default();
                    *d = serde_json::Value::Array(v.into_iter().take(4).collect());
                }
                println!("{}", serde_json::to_string(&e).unwrap());
            }
        }

        /// Scaling: `Z3G_MODEL=b.json cargo test --release --features smt z3_global_scaling -- --ignored --nocapture`
        #[test]
        #[ignore]
        fn z3_global_scaling() {
            let Ok(path) = std::env::var("Z3G_MODEL") else { return };
            let b = Board::load(std::path::Path::new(&path)).unwrap();
            let ctx = Ctx::plain(0);
            let m = b.model();
            let open = score::fast(&b, &ctx);
            let nets: Vec<String> = derive::signal_nets(m).into_iter().filter(|n| open.per_net.contains_key(n)).collect();
            let order = general::net_order(m, &nets, 0);
            let gg = ctx.ir::<GlobalGraph>(&b, &GlobalParams { layers: derive::routing_layers(m), pitch: None, tile_tracks: 10, fills: false });
            let batches: Vec<usize> = std::env::var("Z3G_BATCHES").ok().map(|s| s.split(',').map(|x| x.parse().unwrap()).collect()).unwrap_or(vec![30, 60, 120, 240]);
            let ks: Vec<usize> = std::env::var("Z3G_KS").ok().map(|s| s.split(',').map(|x| x.parse().unwrap()).collect()).unwrap_or(vec![4, 6]);
            let rl: u64 = std::env::var("Z3G_RLIMIT").ok().map(|s| s.parse().unwrap()).unwrap_or(4_000_000);
            for &k in &ks {
                for &bt in &batches {
                    let mode = if std::env::var("Z3G_MODE").map(|m| m == "maxsat").unwrap_or(false) { GMode::MaxSat } else { GMode::Tighten };
                    let z = Z3Global { k, batch: bt, rlimit: rl, mode, ..Default::default() };
                    let t0 = std::time::Instant::now();
                    let p = global_plan(&gg, &order, &z, &Budget::unlimited(), 0);
                    let s = &p.stats;
                    let det = s["batch_detail"].as_array().unwrap();
                    let walls: Vec<f64> = det.iter().map(|d| d["wall_s"].as_f64().unwrap()).collect();
                    let rls: Vec<u64> = det.iter().map(|d| d["rlimit"].as_u64().unwrap()).collect();
                    let unk = det.iter().filter(|d| d["status"] != "Sat").count();
                    println!("k {k} batch {bt} rlimit {rl}: conns {} batches {} overflow {} -> {} improved {} unknown {} rlimit max {} mean {:.0} z3 wall max {:.2}s sum {:.2}s total {:.2}s", s["conns"], det.len(), s["incumbent_overflow"], s["final_overflow"], s["improved"], unk, rls.iter().max().unwrap_or(&0), rls.iter().sum::<u64>() as f64 / rls.len().max(1) as f64, walls.iter().cloned().fold(0.0, f64::max), walls.iter().sum::<f64>(), t0.elapsed().as_secs_f64());
                    for d in det.iter().take(3) {
                        println!("   {}", d);
                    }
                }
            }
        }
    }
}
