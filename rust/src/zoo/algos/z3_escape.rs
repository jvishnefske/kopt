//! `z3-escape` (Pre) and `z3-escape-then-pathfinder` (Route): Z3 on the coarse escape form of dense pad arrays.
//!
//! Needs the cargo feature `smt` (build: see `zoo/algos/z3_window.rs`); without it nothing is registered.
//!
//! **Packages.** A footprint whose pads (one copper side, >= 9 of them) lie on a regular lattice (pitch = the
//! smallest gap between distinct pad rows / columns, rows x cols >= 3 x 3, at least 40 % of the lattice occupied) is
//! a dense array; rings (QFN / QFP) come out as arrays with an empty centre.
//!
//! **Model** (per package, exact on this coarse form). Per pad that has no copper of its net yet and belongs to an
//! incomplete net: `via` (a through via in the pad, allowed on any pad, legal against the fixed copper by a direct
//! check), or an outer-layer escape in one of the 4 directions (N/S/E/W), or nothing. An outer-layer escape of the pad
//! at (r, c) towards W runs in the channel between rows r and r+1 (or r-1 and r: both channels are offered) and
//! crosses the channel sections c-1 .. 0; every channel section has a capacity: the tracks of the board's width and
//! clearance that fit between two pads (`floor((pitch - pad - clr) / (w + clr))`; pads of the outer ring need no
//! section). Opposite directions in one channel share the sections they both cross (tracks of one channel never
//! cross each other when they keep the order in which they enter: planarity holds by construction). Via sites are
//! exclusive (via-to-via clearance between the pads' centres). Pads of zone nets need a via (their plane is an inner
//! layer). Objective: max escaped pads, then min vias.
//!
//! **Realisation** (Pre stage): only the vias are copper (the outer-layer escapes are what the router after this stage
//! is left to do; the model guarantees the capacity for them). All vias are checked with `check_new_copper`; a net
//! whose via fails is dropped. Departure from the textbook escape (layer x channel per pad): with through vias only,
//! "which inner layer" is the router's choice after the via, so the layer variable reduces to outer vs via.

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
    use std::collections::{BTreeMap, BTreeSet};

    use z3::ast::Bool;
    use z3::{Params, SatResult, Solver};

    use crate::model::Model;
    use crate::obstacles::{check_new_copper, NetRoute, NewVia, Obstacles, Routes};
    use crate::route::general;
    use crate::rules::Rules;
    use crate::zoo::algos::pathfinder_v1::PathfinderV1;
    use crate::zoo::ir::obstacles::ObsParams;
    use crate::zoo::registry::Registry;
    use crate::zoo::{derive, mix_seed, score, Board, Ctx, Kind, Pipeline, Stage};

    pub fn register(r: &mut Registry) {
        r.stage(Z3Escape::default(), "Z3 escape planning of dense pad arrays (outer-layer channel capacity vs via in pad, plane pads need a via); places the vias; needs --features smt");
        r.algo(Pipeline::new("z3-escape-then-pathfinder", Kind::Route).then(Z3Escape::default(), 0).then(PathfinderV1::default(), 1), "z3-escape, then pathfinder-v1; needs --features smt");
    }

    /// rlimit per budget unit (as z3-window)
    const RLIMIT_PER_UNIT: u64 = 8;

    pub struct Z3Escape {
        pub rlimit: u64,
    }

    impl Default for Z3Escape {
        fn default() -> Self {
            Z3Escape { rlimit: 5_000_000 }
        }
    }

    /// A dense pad array of one footprint.
    #[derive(Debug, Clone)]
    pub struct Pkg {
        pub fp: usize,
        pub pitch: f64,
        pub rows: usize,
        pub cols: usize,
        /// (pad index in the footprint, row, col)
        pub pads: Vec<(usize, usize, usize)>,
    }

    fn lattice(vals: &[f64], tol: f64) -> Vec<f64> {
        let mut v: Vec<f64> = vals.to_vec();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mut out: Vec<f64> = vec![];
        for x in v {
            if out.last().map(|l| x - l > tol).unwrap_or(true) {
                out.push(x);
            }
        }
        out
    }

    /// Dense arrays of the board (footprints in their order).
    pub fn packages(m: &Model) -> Vec<Pkg> {
        let mut out = vec![];
        for (fi, fp) in m.footprints.iter().enumerate() {
            let pads: Vec<usize> = (0..fp.pads.len()).filter(|&i| !fp.pads[i].layers.is_empty() && fp.pads[i].drill == 0.0).collect();
            if pads.len() < 9 {
                continue;
            }
            let size = pads.iter().map(|&i| fp.pads[i].w.min(fp.pads[i].h)).fold(f64::INFINITY, f64::min);
            let tol = (size * 0.25).max(1e-3);
            let xs = lattice(&pads.iter().map(|&i| fp.pads[i].x).collect::<Vec<_>>(), tol);
            let ys = lattice(&pads.iter().map(|&i| fp.pads[i].y).collect::<Vec<_>>(), tol);
            if xs.len() < 3 || ys.len() < 3 {
                continue;
            }
            let step = |v: &[f64]| v.windows(2).map(|w| w[1] - w[0]).fold(f64::INFINITY, f64::min);
            let pitch = step(&xs).min(step(&ys));
            // a regular lattice: every row / column offset is a multiple of the pitch
            let reg = |v: &[f64]| v.iter().all(|x| { let k = (x - v[0]) / pitch; (k - k.round()).abs() < 0.15 });
            if !(reg(&xs) && reg(&ys)) || pitch <= size {
                continue;
            }
            let cols = ((xs[xs.len() - 1] - xs[0]) / pitch).round() as usize + 1;
            let rows = ((ys[ys.len() - 1] - ys[0]) / pitch).round() as usize + 1;
            if !(pads.len() * 10 >= rows * cols * 4 || pads.len() * 2 >= 2 * (rows + cols) - 4) || rows * cols > 100_000 {
                continue;
            }
            let pl: Vec<(usize, usize, usize)> = pads.iter().map(|&i| (i, ((fp.pads[i].y - ys[0]) / pitch).round() as usize, ((fp.pads[i].x - xs[0]) / pitch).round() as usize)).collect();
            out.push(Pkg { fp: fi, pitch, rows, cols, pads: pl });
        }
        out
    }

    /// Decision per pad.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Esc {
        None,
        Via,
        /// outer-layer escape: direction (0 N, 1 S, 2 W, 3 E) and channel side (0: towards lower index, 1: higher)
        Outer(u8, u8),
    }

    /// Coarse escape problem of one package.
    #[derive(Clone, Debug)]
    pub struct EscProb {
        pub rows: usize,
        pub cols: usize,
        /// pads to decide: (row, col, needs via (plane), via legal)
        pub pads: Vec<(usize, usize, bool, bool)>,
        /// occupied lattice positions (any pad: the outer ring is where the array ends)
        pub occ: BTreeSet<(usize, usize)>,
        /// tracks per channel section
        pub cap: usize,
        /// pairs of pads (indices into pads) whose vias conflict
        pub via_conf: Vec<(usize, usize)>,
    }

    #[derive(Clone, Debug)]
    pub struct EscOut {
        pub status: SatResult,
        pub dec: Vec<Esc>,
        pub escaped: usize,
        pub vias: usize,
        pub rlimit_used: u64,
    }

    fn rlimit_count(s: &Solver) -> u64 {
        match s.get_statistics().value("rlimit count") {
            Some(z3::StatisticsValue::UInt(v)) => v as u64,
            Some(z3::StatisticsValue::Double(v)) => v as u64,
            None => 0,
        }
    }

    /// Solve the escape problem (fresh context, rlimit-bounded, seeded).
    pub fn solve(p: &EscProb, rlimit: u64, seed: u64) -> EscOut {
        let mut zc = z3::Config::new();
        zc.set_param_value("rlimit", &rlimit.to_string());
        z3::with_z3_config(&zc, || solve_ctx(p, rlimit, seed))
    }

    fn solve_ctx(p: &EscProb, rlimit: u64, seed: u64) -> EscOut {
        let s = Solver::new_for_logic("QF_FD").unwrap_or_else(Solver::new);
        let mut prm = Params::new();
        let sd = (seed % 1_000_000_007) as u32;
        prm.set_u32("random_seed", sd);
        prm.set_u32("smt.random_seed", sd);
        prm.set_u32("sat.random_seed", sd);
        let _ = s.set_params(&prm);
        let n = p.pads.len();
        // depth to the array edge per direction: the pads crossed are lattice positions between pad and edge
        let mut via: Vec<Option<Bool>> = vec![None; n];
        // outer[i][dir*2+side]
        let mut outer: Vec<Vec<Option<Bool>>> = vec![vec![None; 8]; n];
        // channel sections: horizontal channels between rows h and h+1 (h = -1 .. rows-1), section at column j;
        // vertical channels between cols, section at row j
        let mut hsec: BTreeMap<(i64, usize), Vec<Bool>> = BTreeMap::new();
        let mut vsec: BTreeMap<(i64, usize), Vec<Bool>> = BTreeMap::new();
        let ring = |r: usize, c: usize, dir: u8| -> bool {
            // no pad between (r, c) and the edge in direction dir
            match dir {
                0 => (0..r).all(|y| !p.occ.contains(&(y, c))),
                1 => (r + 1..p.rows).all(|y| !p.occ.contains(&(y, c))),
                2 => (0..c).all(|x| !p.occ.contains(&(r, x))),
                _ => (c + 1..p.cols).all(|x| !p.occ.contains(&(r, x))),
            }
        };
        let mut esc_lits: Vec<Bool> = vec![];
        for (i, &(r, c, plane, vok)) in p.pads.iter().enumerate() {
            if vok {
                via[i] = Some(Bool::new_const(format!("v{i}")));
            }
            let mut opts: Vec<Bool> = via[i].iter().cloned().collect();
            if !plane {
                for dir in 0..4u8 {
                    if ring(r, c, dir) {
                        let b = Bool::new_const(format!("o{i}_{dir}"));
                        outer[i][dir as usize * 2] = Some(b.clone());
                        opts.push(b);
                        continue;
                    }
                    if p.cap == 0 {
                        continue;
                    }
                    for side in 0..2u8 {
                        let b = Bool::new_const(format!("o{i}_{dir}_{side}"));
                        match dir {
                            0 | 1 => {
                                // vertical channel between columns c-1|c (side 0) or c|c+1 (side 1), rows crossed
                                let ch = c as i64 - 1 + side as i64;
                                let rr: Vec<usize> = if dir == 0 { (0..r).collect() } else { (r + 1..p.rows).collect() };
                                for y in rr {
                                    vsec.entry((ch, y)).or_default().push(b.clone());
                                }
                            }
                            _ => {
                                let ch = r as i64 - 1 + side as i64;
                                let cc: Vec<usize> = if dir == 2 { (0..c).collect() } else { (c + 1..p.cols).collect() };
                                for x in cc {
                                    hsec.entry((ch, x)).or_default().push(b.clone());
                                }
                            }
                        }
                        outer[i][dir as usize * 2 + side as usize] = Some(b.clone());
                        opts.push(b);
                    }
                }
            }
            // at most one decision per pad; escaped = any
            if opts.len() >= 2 {
                s.assert(z3::ast::atmost(opts.iter(), 1));
            }
            let e = Bool::new_const(format!("e{i}"));
            if opts.is_empty() {
                s.assert(e.not());
            } else {
                s.assert(e.eq(Bool::or(&opts)));
            }
            esc_lits.push(e);
        }
        for secs in [&hsec, &vsec] {
            for lits in secs.values() {
                if lits.len() > p.cap {
                    s.assert(z3::ast::atmost(lits.iter(), p.cap as u32));
                }
            }
        }
        for &(a, b) in &p.via_conf {
            if let (Some(va), Some(vb)) = (&via[a], &via[b]) {
                s.assert(Bool::or(&[va.not(), vb.not()]));
            }
        }
        let vlits: Vec<Bool> = via.iter().flatten().cloned().collect();
        let read = |s: &Solver| -> (Vec<Esc>, usize, usize) {
            let m = s.get_model().unwrap();
            let val = |b: &Bool| m.eval(b, true).and_then(|r| r.as_bool()).unwrap_or(false);
            let mut dec = vec![Esc::None; n];
            for i in 0..n {
                if via[i].as_ref().map(&val).unwrap_or(false) {
                    dec[i] = Esc::Via;
                }
                for k in 0..8 {
                    if outer[i][k].as_ref().map(&val).unwrap_or(false) {
                        dec[i] = Esc::Outer((k / 2) as u8, (k % 2) as u8);
                    }
                }
            }
            let esc = dec.iter().filter(|d| **d != Esc::None).count();
            let nv = dec.iter().filter(|d| **d == Esc::Via).count();
            (dec, esc, nv)
        };
        let st = s.check();
        if st != SatResult::Sat {
            return EscOut { status: st, dec: vec![Esc::None; n], escaped: 0, vias: 0, rlimit_used: rlimit_count(&s) };
        }
        let (mut dec, mut esc, mut nv) = read(&s);
        // max escaped, then min vias (bound tightening, each check capped by what is left of the rlimit)
        for phase in 0..2 {
            loop {
                let used = rlimit_count(&s);
                if used >= rlimit || (phase == 0 && esc == n) || (phase == 1 && nv == 0) {
                    break;
                }
                s.push();
                if phase == 0 {
                    s.assert(z3::ast::atleast(esc_lits.iter(), esc as u32 + 1));
                } else {
                    s.assert(z3::ast::atmost(vlits.iter(), nv as u32 - 1));
                }
                let mut lp = Params::new();
                lp.set_u32("rlimit", (rlimit - used).min(u32::MAX as u64) as u32);
                let _ = s.set_params(&lp);
                let r = s.check();
                if r == SatResult::Sat {
                    let (d2, e2, v2) = read(&s);
                    dec = d2;
                    esc = e2;
                    nv = v2;
                    let _ = s.pop(1);
                } else {
                    let _ = s.pop(1);
                    break;
                }
            }
            if phase == 0 {
                s.assert(z3::ast::atleast(esc_lits.iter(), esc as u32));
            }
        }
        EscOut { status: SatResult::Sat, dec, escaped: esc, vias: nv, rlimit_used: rlimit_count(&s) }
    }

    /// The escape problem of package `pk` on board `b` (pads to decide: incomplete nets, no copper on the pad yet).
    pub fn esc_prob(b: &Board, rules: &Rules, obs: &Obstacles, pk: &Pkg, open: &BTreeSet<String>) -> (EscProb, Vec<usize>) {
        let m = b.model();
        let fp = &m.footprints[pk.fp];
        let zone = m.zone_nets();
        let sig: BTreeSet<String> = derive::signal_nets(m).into_iter().collect();
        let occ: BTreeSet<(usize, usize)> = pk.pads.iter().map(|&(_, r, c)| (r, c)).collect();
        let has_copper = |x: f64, y: f64, net: &str| {
            m.vias.iter().any(|v| v.net == net && (v.x - x).abs() < 1e-3 && (v.y - y).abs() < 1e-3)
                || m.tracks.iter().any(|t| t.net == net && (((t.a.0 - x).powi(2) + (t.a.1 - y).powi(2)).sqrt() < 1e-3 || ((t.b.0 - x).powi(2) + (t.b.1 - y).powi(2)).sqrt() < 1e-3))
        };
        let mut pads = vec![];
        let mut idx = vec![];
        for &(pi, r, c) in &pk.pads {
            let pd = &fp.pads[pi];
            if pd.net.is_empty() || !open.contains(&pd.net) || !(sig.contains(&pd.net) || zone.contains(&pd.net)) || has_copper(pd.x, pd.y, &pd.net) {
                continue;
            }
            let (d, dr) = rules.via_at(&pd.net, pd.x, pd.y);
            let all: Vec<usize> = (0..obs.layers.len()).collect();
            let vok = rules.via_type_ok("through") && obs.check_via((pd.x, pd.y), d, dr, &pd.net, &all, rules).0;
            pads.push((r, c, zone.contains(&pd.net), vok));
            idx.push(pi);
        }
        let mut via_conf = vec![];
        for a in 0..idx.len() {
            for bb in a + 1..idx.len() {
                let (pa, pb) = (&fp.pads[idx[a]], &fp.pads[idx[bb]]);
                if pa.net == pb.net {
                    continue;
                }
                let (da, _) = rules.via_at(&pa.net, pa.x, pa.y);
                let (db, _) = rules.via_at(&pb.net, pb.x, pb.y);
                let need = da / 2.0 + db / 2.0 + rules.clr(&pa.net, &pb.net).max(rules.hole_to_hole);
                if ((pa.x - pb.x).powi(2) + (pa.y - pb.y).powi(2)).sqrt() < need + 1e-6 {
                    via_conf.push((a, bb));
                }
            }
        }
        let nets: Vec<&String> = pk.pads.iter().map(|&(pi, _, _)| &fp.pads[pi].net).filter(|n| !n.is_empty()).collect();
        // escapes are signal tracks: the thinnest signal width of the package, the widest clearance, the typical pad
        let w = nets.iter().filter(|n| sig.contains(**n)).map(|n| rules.width(n)).fold(f64::INFINITY, f64::min);
        let w = if w.is_finite() { w } else { nets.iter().map(|n| rules.width(n)).fold(0.0, f64::max) };
        let clr = nets.iter().map(|n| rules.clearance(Some(n), None)).fold(0.0, f64::max);
        let mut sizes: Vec<f64> = pk.pads.iter().map(|&(pi, _, _)| fp.pads[pi].w.max(fp.pads[pi].h)).collect();
        sizes.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let pad = sizes.get(sizes.len() / 2).copied().unwrap_or(0.0);
        let gap = pk.pitch - pad;
        let cap = if gap > 2.0 * clr + w { ((gap - clr) / (w + clr)).floor().max(0.0) as usize } else { 0 };
        (EscProb { rows: pk.rows, cols: pk.cols, pads, occ, cap, via_conf }, idx)
    }

    impl Stage for Z3Escape {
        fn name(&self) -> &str {
            "z3-escape"
        }
        fn kind(&self) -> Kind {
            Kind::Pre
        }
        fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
            let m = b.model();
            let s0 = score::fast(b, ctx);
            let open: BTreeSet<String> = s0.per_net.keys().cloned().collect();
            if open.is_empty() {
                return Ok(b.clone());
            }
            let rules = ctx.rules(b);
            let obs = ctx.ir::<Obstacles>(b, &ObsParams::default());
            let mut routes = Routes::new();
            for (k, pk) in packages(m).iter().enumerate() {
                let (p, idx) = esc_prob(b, &rules, &obs, pk, &open);
                if p.pads.is_empty() {
                    continue;
                }
                let rem = ctx.budget.remaining();
                let rl = self.rlimit.min(rem.saturating_mul(RLIMIT_PER_UNIT));
                if rl < 10_000 || !ctx.budget.spend(p.pads.len() as u64) {
                    break;
                }
                let o = solve(&p, rl, mix_seed(ctx.seed, k as u64));
                ctx.budget.spend(o.rlimit_used.min(rl) / RLIMIT_PER_UNIT + 1);
                ctx.event("z3-escape", "package", serde_json::json!({"fp": m.footprints[pk.fp].reference, "rows": pk.rows, "cols": pk.cols, "pads": p.pads.len(), "cap": p.cap, "status": format!("{:?}", o.status), "escaped": o.escaped, "vias": o.vias, "rlimit": o.rlimit_used}));
                let fp = &m.footprints[pk.fp];
                for (i, d) in o.dec.iter().enumerate() {
                    if *d == Esc::Via {
                        let pd = &fp.pads[idx[i]];
                        let (dd, dr) = rules.via_at(&pd.net, pd.x, pd.y);
                        routes.entry(pd.net.clone()).or_insert_with(NetRoute::default).vias.push(NewVia { xy: (pd.x, pd.y), d: dd, drill: dr, layers: None });
                    }
                }
            }
            // legal copper only: drop violating nets until clean
            for _ in 0..routes.len() + 1 {
                let bad = check_new_copper(&obs, &routes, &rules);
                if bad.is_empty() {
                    break;
                }
                for n in bad.keys() {
                    routes.remove(n);
                }
            }
            if routes.is_empty() {
                return Ok(b.clone());
            }
            let ed = general::Edits { engine: "z3-escape".into(), rip_mode: "none".into(), routes, no_merge: true, ..Default::default() };
            let nb = b.try_apply(&ed)?;
            // never worse
            let s1 = score::fast(&nb, ctx);
            if s1.per_net.keys().any(|n| !s0.per_net.contains_key(n)) {
                return Ok(b.clone());
            }
            Ok(nb)
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        fn grid_prob(n: usize, cap: usize) -> EscProb {
            let mut pads = vec![];
            let mut occ = BTreeSet::new();
            for r in 0..n {
                for c in 0..n {
                    occ.insert((r, c));
                    pads.push((r, c, (r + c) % 7 == 0, true));
                }
            }
            EscProb { rows: n, cols: n, pads, occ, cap, via_conf: vec![] }
        }

        #[test]
        fn small_array_all_escape() {
            let p = grid_prob(4, 1);
            let o = solve(&p, 5_000_000, 1);
            assert_eq!(o.escaped, 16);
            // outer ring 12 pads escape on the outer layer, inner 4 through one track per channel section
            assert!(o.vias <= 4, "{o:?}");
            let o2 = solve(&p, 5_000_000, 1);
            assert_eq!(o.dec, o2.dec);
        }

        #[test]
        fn no_channel_capacity_needs_vias() {
            let p = grid_prob(5, 0);
            let o = solve(&p, 5_000_000, 1);
            assert_eq!(o.escaped, 25);
            // inner 3 x 3 plus the three plane pads of the ring ((r + c) % 7 == 0)
            assert_eq!(o.vias, 12, "{o:?}");
        }

        /// `Z3W_MODEL=b.json cargo test --release --features smt escape_report -- --ignored --nocapture`
        #[test]
        #[ignore]
        fn escape_report() {
            let Ok(path) = std::env::var("Z3W_MODEL") else { return };
            let b = Board::load(std::path::Path::new(&path)).unwrap();
            let ctx = Ctx::plain(0);
            let rules = ctx.rules(&b);
            let obs = ctx.ir::<Obstacles>(&b, &ObsParams::default());
            let open: BTreeSet<String> = score::fast(&b, &ctx).per_net.keys().cloned().collect();
            for pk in packages(b.model()) {
                let (p, _) = esc_prob(&b, &rules, &obs, &pk, &open);
                let t0 = std::time::Instant::now();
                let o = solve(&p, 20_000_000, 1);
                let plane = p.pads.iter().filter(|q| q.2).count();
                let vok = p.pads.iter().filter(|q| q.3).count();
                println!("pkg {} {}x{} pitch {:.3} pads {} decide {} (plane {}, via-legal {}) cap {} -> {:?} escaped {} vias {} rlimit {} wall {:.3}", b.model().footprints[pk.fp].reference, pk.rows, pk.cols, pk.pitch, pk.pads.len(), p.pads.len(), plane, vok, p.cap, o.status, o.escaped, o.vias, o.rlimit_used, t0.elapsed().as_secs_f64());
            }
        }

        #[test]
        fn finds_the_ball_field() {
            let m = crate::zoo::fixtures::ball_field();
            let b = Board::new(m);
            let ps = packages(b.model());
            assert_eq!(ps.len(), 1);
            assert_eq!((ps[0].rows, ps[0].cols), (4, 4));
        }
    }
}
