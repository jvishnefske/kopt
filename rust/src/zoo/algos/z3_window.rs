//! `z3-window` (Post) and `z3-lns` (Route): Z3 as the exact engine on small windows of the routing grid.
//!
//! **Build** (the Z3 code is behind the cargo feature `smt`, off by default; without it this file registers
//! nothing). libz3 comes from nix (the flake's pinned nixpkgs), not from source. The nix libz3 needs the nix glibc,
//! so build with the nix toolchain of the flake's `smt` shell (a system rustc fails to link: GLIBC_2.43 symbols):
//!
//! ```text
//! cd rust && nix develop ..#smt -c cargo build --release -j 4 --features smt
//! cd rust && nix develop ..#smt -c cargo test  --release -j 4 --features smt
//! ```
//! (the shell has cargo, rustc, pkg-config and z3; the z3-sys crate finds libz3 through pkg-config, the binary runs
//! outside the shell because nix's linker wrapper sets the rpath.)
//!
//! **Window.** Around a missing connection (the closest pair of copper components of an incomplete signal net) a
//! rectangle on the board's routing lattice is cut out: unlocked signal tracks with an end inside it are ripped
//! (a track that leaves the rectangle is cut at the border and its outside piece is put back as new copper: its end
//! on the border becomes a terminal), vias inside are ripped, and the window grid (`route::grid::Grid` over the
//! rectangle at the board's pitch, exact masks against all remaining copper of the whole board) is built. Every
//! window net must be reconnected: its components after the rip that were one before it (for the target net also
//! the two sides of the gap) are terminal sets. A net whose split cannot be repaired inside the window (a terminal
//! set without a usable cell, two separate splits) is not ripped. Each net is restricted to its corridor (box of its
//! terminals + `halo` pitches).
//!
//! **Encoding** (default `Enc::DegreeSmt`; measured against `Degree` on the SAT core and the parent-pointer
//! encodings `LevelInt` / `LevelBv`, see the `scaling` / `parallel_probe` / `board_windows` tests): per net, cell
//! variables and edge variables (8-neighbour steps, via steps between adjacent layers); a new track cell has degree
//! 2 (3 for a net with more than two terminal sets), a terminal set is a super node of degree exactly 1 (two sets) or
//! >= 1 (lazy cut constraints until the chosen edges connect all sets: subtour elimination by refinement). Through
//! vias `v[n][site]` (on every `via_stride`-th row and column; an UNSAT answer is re-checked with every site).
//! Clearance between new copper of different nets: track/track with "anchor squares" (each cell marks the s x s
//! anchors that cover it, at most one net per anchor: exact for the usual 3 x 3 kernel, conservative at the corners of
//! larger ones), via/via the same with the via kernel, via/track by per-net via shadows. Objective: all joins (hard:
//! UNSAT proves the window cannot reconnect these terminals), then min vias by bound tightening (anytime). Copper
//! length is minimised outside Z3 (`polish`: per-net shortest path in the room the others leave), because a
//! cardinality bound on cells is what the solver cannot prove (measured: > 2e8 rlimit for an 18-cell path).
//!
//! **Effort is bounded by Z3's `rlimit`** per check (deterministic resource counter; no wall-clock timeouts), with
//! fixed `random_seed` / `smt.random_seed` / `sat.random_seed` from `ctx.seed`, one fresh single-threaded context per
//! window. Windows of a round are solved in parallel (rayon) on the same board and accepted one by one in a fixed
//! order (exact `check_new_copper` on the whole board, then the whole-board fast score must improve
//! lexicographically and no complete net may become incomplete); each window's outcome does not depend on the
//! other windows of its round. The budget is charged `rlimit used / RLIMIT_PER_UNIT` (+ the polish work).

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
    use std::sync::Arc;

    use rayon::prelude::*;
    use z3::ast::{Bool, Int, BV};
    use z3::{Params, SatResult, Solver};

    use crate::geom::{merge_collinear, Shape};
    use crate::obstacles::{check_new_copper, Item, Kind as ItemKind, NetRoute, NewVia, Obstacles, Routes, Seg};
    use crate::route::grid::{Grid, FREE};
    use crate::route::{conn, general};
    use crate::rules::Rules;
    use crate::zoo::algos::pathfinder_v1::PathfinderV1;
    use crate::zoo::ir::obstacles::ObsParams;
    use crate::zoo::registry::Registry;
    use crate::zoo::stages::complete::Complete;
    use crate::zoo::stages::tidy::Tidy;
    use crate::zoo::{derive, mix_seed, score, Board, Ctx, Kind, Pipeline, Stage};

    pub fn register(r: &mut Registry) {
        r.stage(Z3Window::default(), "Z3 exact joint re-solve of small grid windows around failed connections (rip + reconnect all nets in the window); needs --features smt");
        r.algo(lns(), "pathfinder-v1, then Z3 windows on what failed (accepted when the board score improves), complete, tidy; needs --features smt");
    }

    /// `z3-lns`: the hybrid. Budget shares: pathfinder 6, windows 3, completion 1.
    pub fn lns() -> Pipeline {
        Pipeline::new("z3-lns", Kind::Route).then(PathfinderV1::default(), 6).then(Z3Window::default(), 3).then(Complete::default(), 1).then(Tidy, 0)
    }

    // ------------------------------------------------------------------------------------------------------------
    // the abstract window problem (pure data: built from a board or synthetically for tests / scaling)
    // ------------------------------------------------------------------------------------------------------------

    /// Connectivity encoding.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Enc {
        /// parent pointers with integer levels (difference logic)
        LevelInt,
        /// parent pointers with bit-vector levels (bit-blasted)
        LevelBv,
        /// edge variables with path-degree constraints, lazy cuts for multi-terminal nets (Z3's SAT core, QF_FD)
        Degree,
        /// the same on Z3's generic SMT core
        DegreeSmt,
    }

    #[derive(Clone, Debug)]
    pub struct PNet {
        pub name: String,
        /// terminal cell sets (flat window cells); comps[0] is the root, every other must be joined to it
        pub comps: Vec<Vec<usize>>,
    }

    #[derive(Clone, Debug)]
    pub struct Prob {
        pub nx: usize,
        pub ny: usize,
        pub l: usize,
        pub nets: Vec<PNet>,
        /// per net: flat cell usable for its track
        pub usable: Vec<Vec<bool>>,
        /// per net: plane cell usable for its via (its cells on every layer must be usable too)
        pub via_ok: Vec<Vec<bool>>,
        /// exclusion kernels between new copper of two nets (track-track, via-track, via-via)
        pub kt: Vec<(i64, i64)>,
        pub kvt: Vec<(i64, i64)>,
        pub kvv: Vec<(i64, i64)>,
    }

    impl Prob {
        pub fn cells(&self) -> usize {
            self.l * self.nx * self.ny
        }
        /// size measure used to pick windows: usable cell-layers summed over the nets
        pub fn effort(&self) -> usize {
            self.usable.iter().map(|u| u.iter().filter(|&&b| b).count()).sum::<usize>().max(1)
        }

        /// Via sites only on every `k`-th row and column (k <= 1: all sites).
        pub fn via_stride(&mut self, k: usize) {
            if k <= 1 {
                return;
            }
            for v in self.via_ok.iter_mut() {
                for (c, b) in v.iter_mut().enumerate() {
                    if (c / self.nx) % k != 0 || (c % self.nx) % k != 0 {
                        *b = false;
                    }
                }
            }
        }

        /// Restrict every net to its corridor: the bounding box of its terminal cells grown by `halo` cells.
        pub fn corridor(&mut self, halo: usize) {
            let plane = self.nx * self.ny;
            for (i, n) in self.nets.iter().enumerate() {
                let cs = n.comps.iter().flatten().map(|&f| f % plane);
                let (mut y0, mut x0, mut y1, mut x1) = (usize::MAX, usize::MAX, 0, 0);
                for c in cs {
                    let (y, x) = (c / self.nx, c % self.nx);
                    y0 = y0.min(y);
                    x0 = x0.min(x);
                    y1 = y1.max(y);
                    x1 = x1.max(x);
                }
                if y0 == usize::MAX {
                    continue;
                }
                let (y0, x0, y1, x1) = (y0.saturating_sub(halo), x0.saturating_sub(halo), y1 + halo, x1 + halo);
                for f in 0..self.cells() {
                    let c = f % plane;
                    let (y, x) = (c / self.nx, c % self.nx);
                    if y < y0 || y > y1 || x < x0 || x > x1 {
                        self.usable[i][f] = false;
                    }
                }
                for c in 0..plane {
                    let (y, x) = (c / self.nx, c % self.nx);
                    if y < y0 || y > y1 || x < x0 || x > x1 {
                        self.via_ok[i][c] = false;
                    }
                }
            }
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Status {
        /// optimum proven (vias and cells)
        Optimal,
        /// feasible, optimisation cut by the rlimit
        Feasible,
        /// the required joins are impossible inside the window
        Unsat,
        /// rlimit hit before any solution
        Unknown,
    }

    #[derive(Clone, Debug, Default)]
    pub struct NetSol {
        /// (cell, parent cell) of the kept tree edges
        pub edges: Vec<(usize, usize)>,
    }

    #[derive(Clone, Debug)]
    pub struct SolveOut {
        pub status: Status,
        pub rlimit_used: u64,
        pub nets: Vec<NetSol>,
        pub vias: usize,
        pub cells: usize,
        pub checks: usize,
        /// wall seconds of the solve (logs and the scaling table only; nothing depends on it)
        pub wall_s: f64,
        /// rlimit counter when the first solution was found (scaling table)
        pub first_rlimit: u64,
    }

    #[derive(Clone, Copy, Debug)]
    pub struct SolveCfg {
        pub rlimit: u64,
        pub seed: u64,
        pub enc: Enc,
    }

    fn sq_side(k: &[(i64, i64)]) -> i64 {
        k.iter().map(|&(a, b)| a.abs().max(b.abs())).max().unwrap_or(0) + 1
    }

    fn rlimit_count(s: &Solver) -> u64 {
        let st = s.get_statistics();
        match st.value("rlimit count") {
            Some(z3::StatisticsValue::UInt(v)) => v as u64,
            Some(z3::StatisticsValue::Double(v)) => v as u64,
            None => 0,
        }
    }

    /// Solve one window problem in a fresh Z3 context, effort bounded by `cfg.rlimit`.
    pub fn solve(p: &Prob, cfg: &SolveCfg) -> SolveOut {
        let t0 = std::time::Instant::now();
        let mut zc = z3::Config::new();
        zc.set_param_value("rlimit", &cfg.rlimit.to_string());
        zc.set_model_generation(true);
        let mut out = z3::with_z3_config(&zc, || if matches!(cfg.enc, Enc::Degree | Enc::DegreeSmt) { solve_degree(p, cfg) } else { solve_in_ctx(p, cfg) });
        if !out.nets.is_empty() {
            polish(p, &mut out);
        }
        out.wall_s = t0.elapsed().as_secs_f64();
        out
    }

    /// Can net `i` alone (all other window nets ignored, fixed copper only) join all its terminal sets? (BFS on its
    /// masks.) An UNSAT window where some net fails this is blocked by fixed copper; otherwise by the interaction.
    pub fn alone_reachable(p: &Prob, i: usize) -> bool {
        let plane = p.nx * p.ny;
        let nc = p.cells();
        let (nx, ny) = (p.nx as i64, p.ny as i64);
        let n = &p.nets[i];
        let mut term = vec![usize::MAX; nc];
        for (j, c) in n.comps.iter().enumerate() {
            for &f in c {
                term[f] = j;
            }
        }
        let ok = |f: usize| p.usable[i][f] || term[f] != usize::MAX;
        let mut seen = vec![false; nc];
        let mut q: Vec<usize> = n.comps.first().cloned().unwrap_or_default();
        q.iter().for_each(|&f| seen[f] = true);
        let mut got: BTreeSet<usize> = BTreeSet::new();
        while let Some(u) = q.pop() {
            if term[u] != usize::MAX {
                got.insert(term[u]);
            }
            let (l, c) = (u / plane, u % plane);
            let (y, x) = ((c / p.nx) as i64, (c % p.nx) as i64);
            let mut nb = vec![];
            for (dy, dx) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)] {
                if y + dy >= 0 && x + dx >= 0 && y + dy < ny && x + dx < nx {
                    nb.push(l * plane + ((y + dy) * nx + x + dx) as usize);
                }
            }
            if p.via_ok[i][c] && (0..p.l).all(|l2| ok(l2 * plane + c)) {
                nb.extend((0..p.l).filter(|&l2| l2 != l).map(|l2| l2 * plane + c));
            }
            for v in nb {
                if !seen[v] && ok(v) {
                    seen[v] = true;
                    q.push(v);
                }
            }
        }
        got.len() == n.comps.len()
    }

    /// Geometry after topology: Z3 proves / finds a joint solution (which net goes where, which vias), but a cardinality
    /// bound on the copper length is the part a SAT core cannot prove (measured: the proof that a straight 18-cell
    /// path cannot be 17 cells long exhausts 2e8 rlimit). So the cells are minimised here instead: every net in turn is
    /// re-routed by a shortest-path search (straight 1, diagonal 1.5, via 10 steps) in the room the other nets' current
    /// copper leaves (exact kernels), joining its terminal sets one by one; the new route replaces the old one only when
    /// it joins all of them. Two passes, fixed net order.
    pub fn polish(p: &Prob, out: &mut SolveOut) {
        let plane = p.nx * p.ny;
        let nc = p.cells();
        let nn = p.nets.len();
        let (nx, ny) = (p.nx as i64, p.ny as i64);
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        // current copper per net: track cells, via sites
        let mut cells: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); nn];
        let mut vias: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); nn];
        let mut is_term = vec![usize::MAX; nc];
        for (i, n) in p.nets.iter().enumerate() {
            for c in &n.comps {
                for &f in c {
                    is_term[f] = i;
                }
            }
        }
        for (i, ns) in out.nets.iter().enumerate() {
            for &(a, b) in &ns.edges {
                for f in [a, b] {
                    if is_term[f] != i {
                        cells[i].insert(f);
                    }
                }
                if a / plane != b / plane {
                    vias[i].insert(a % plane);
                }
            }
        }
        const VIA: f64 = 10.0;
        for _pass in 0..2 {
            for i in 0..nn {
                if p.nets[i].comps.len() < 2 {
                    continue;
                }
                // room left by the other nets
                let mut bt = vec![false; nc];
                let mut bv = vec![false; plane];
                for j in (0..nn).filter(|&j| j != i) {
                    for &f in &cells[j] {
                        let (l, c) = (f / plane, f % plane);
                        let (y, x) = ((c / p.nx) as i64, (c % p.nx) as i64);
                        for &(dy, dx) in &p.kt {
                            if inb(y + dy, x + dx) {
                                bt[l * plane + ((y + dy) * nx + x + dx) as usize] = true;
                            }
                        }
                        for &(dy, dx) in &p.kvt {
                            if inb(y + dy, x + dx) {
                                bv[((y + dy) * nx + x + dx) as usize] = true;
                            }
                        }
                    }
                    for &c in &vias[j] {
                        let (y, x) = ((c / p.nx) as i64, (c % p.nx) as i64);
                        for &(dy, dx) in &p.kvt {
                            if inb(y + dy, x + dx) {
                                for l in 0..p.l {
                                    bt[l * plane + ((y + dy) * nx + x + dx) as usize] = true;
                                }
                            }
                        }
                        for &(dy, dx) in &p.kvv {
                            if inb(y + dy, x + dx) {
                                bv[((y + dy) * nx + x + dx) as usize] = true;
                            }
                        }
                    }
                }
                let ok_t = |f: usize| p.usable[i][f] && !bt[f];
                let ok_v = |c: usize| p.via_ok[i][c] && !bv[c] && (0..p.l).all(|l| ok_t(l * plane + c));
                let comps = &p.nets[i].comps;
                let mut tree: BTreeSet<usize> = comps[0].iter().cloned().collect();
                let mut left: Vec<usize> = (1..comps.len()).collect();
                let mut edges: Vec<(usize, usize)> = vec![];
                let mut nv: BTreeSet<usize> = BTreeSet::new();
                let mut good = true;
                while !left.is_empty() {
                    let mut tgt = vec![usize::MAX; nc];
                    for &k in &left {
                        for &f in &comps[k] {
                            tgt[f] = k;
                        }
                    }
                    let mut dist = vec![f64::INFINITY; nc];
                    let mut prev = vec![usize::MAX; nc];
                    let mut heap = std::collections::BinaryHeap::new();
                    for &f in &tree {
                        dist[f] = 0.0;
                        heap.push(std::cmp::Reverse((0u64, f)));
                    }
                    let mut found = usize::MAX;
                    while let Some(std::cmp::Reverse((dk, u))) = heap.pop() {
                        if (dk as f64) > dist[u] * 1e6 + 0.5 {
                            continue;
                        }
                        if tgt[u] != usize::MAX {
                            found = u;
                            break;
                        }
                        let (l, c) = (u / plane, u % plane);
                        let (y, x) = ((c / p.nx) as i64, (c % p.nx) as i64);
                        let mut step = |v: usize, w: f64, heap: &mut std::collections::BinaryHeap<std::cmp::Reverse<(u64, usize)>>| {
                            let d = dist[u] + w;
                            if d < dist[v] {
                                dist[v] = d;
                                prev[v] = u;
                                heap.push(std::cmp::Reverse(((d * 1e6) as u64, v)));
                            }
                        };
                        for (dy, dx, w) in [(-1i64, 0i64, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, 1.5), (-1, 1, 1.5), (1, -1, 1.5), (1, 1, 1.5)] {
                            if inb(y + dy, x + dx) {
                                let v = l * plane + ((y + dy) * nx + x + dx) as usize;
                                if ok_t(v) || tgt[v] != usize::MAX {
                                    step(v, w, &mut heap);
                                }
                            }
                        }
                        if p.l > 1 && ok_v(c) {
                            for l2 in 0..p.l {
                                if l2 != l {
                                    step(l2 * plane + c, VIA, &mut heap);
                                }
                            }
                        }
                    }
                    if found == usize::MAX {
                        good = false;
                        break;
                    }
                    let k = tgt[found];
                    let mut u = found;
                    while prev[u] != usize::MAX {
                        let pu = prev[u];
                        edges.push((u, pu));
                        if u / plane != pu / plane {
                            nv.insert(u % plane);
                        }
                        tree.insert(u);
                        u = pu;
                    }
                    tree.extend(comps[k].iter().cloned());
                    left.retain(|&q| q != k);
                }
                if !good {
                    continue;
                }
                let new_cells: BTreeSet<usize> = edges.iter().flat_map(|&(a, b)| [a, b]).filter(|&f| is_term[f] != i).collect();
                // keep the better of old and new (vias first, then cells)
                if (nv.len(), new_cells.len()) <= (vias[i].len(), cells[i].len()) {
                    cells[i] = new_cells;
                    vias[i] = nv;
                    out.nets[i].edges = edges;
                }
            }
        }
        out.vias = vias.iter().map(|v| v.len()).sum();
        out.cells = cells.iter().map(|c| c.len()).sum();
    }

    /// Clearance between new copper of different nets. `occ[i][f]`: literals that put new copper of net i at flat
    /// cell f (track cell, or a via of i at its plane cell); `v[i][c]`: via of net i at plane cell c.
    fn add_clearance(s: &Solver, p: &Prob, occ: &[Vec<Vec<Bool>>], v: &[Vec<Option<Bool>>]) {
        let (nx, ny, nl) = (p.nx as i64, p.ny as i64, p.l);
        let plane = p.nx * p.ny;
        let nn = p.nets.len();
        if nn < 2 {
            return;
        }
        let flat = |l: usize, y: i64, x: i64| (l * p.ny + y as usize) * p.nx + x as usize;
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        // track/track: anchor squares (at most one net per anchor)
        let st = sq_side(&p.kt);
        for l in 0..nl {
            for ay in 0..ny + st - 1 {
                for ax in 0..nx + st - 1 {
                    let mut cols: Vec<Bool> = vec![];
                    for i in 0..nn {
                        let mut lits: Vec<&Bool> = vec![];
                        for dy in 0..st {
                            for dx in 0..st {
                                let (y, xx) = (ay - dy, ax - dx);
                                if inb(y, xx) {
                                    lits.extend(occ[i][flat(l, y, xx)].iter());
                                }
                            }
                        }
                        if lits.is_empty() {
                            continue;
                        }
                        cols.push(if lits.len() == 1 { lits[0].clone() } else {
                            let c = Bool::new_const(format!("c{i}_{l}_{ay}_{ax}"));
                            for b in lits {
                                s.assert(b.implies(&c));
                            }
                            c
                        });
                    }
                    if cols.len() >= 2 {
                        s.assert(z3::ast::atmost(cols.iter(), 1));
                    }
                }
            }
        }
        // via/via: anchor squares on the plane
        let sv = sq_side(&p.kvv);
        for ay in 0..ny + sv - 1 {
            for ax in 0..nx + sv - 1 {
                let mut cols: Vec<Bool> = vec![];
                for i in 0..nn {
                    let mut lits: Vec<&Bool> = vec![];
                    for dy in 0..sv {
                        for dx in 0..sv {
                            let (y, xx) = (ay - dy, ax - dx);
                            if inb(y, xx) {
                                lits.extend(v[i][(y * nx + xx) as usize].iter());
                            }
                        }
                    }
                    if lits.is_empty() {
                        continue;
                    }
                    cols.push(if lits.len() == 1 { lits[0].clone() } else {
                        let c = Bool::new_const(format!("w{i}_{ay}_{ax}"));
                        for b in lits {
                            s.assert(b.implies(&c));
                        }
                        c
                    });
                }
                if cols.len() >= 2 {
                    s.assert(z3::ast::atmost(cols.iter(), 1));
                }
            }
        }
        // via/track: the via shadow of net i (plane cells within the via-track kernel) excludes every other net
        for i in 0..nn {
            let mut shadow: Vec<Vec<Bool>> = vec![vec![]; plane];
            for c in 0..plane {
                if let Some(vi) = &v[i][c] {
                    let (cy, cx) = ((c / p.nx) as i64, (c % p.nx) as i64);
                    for &(dy, dx) in &p.kvt {
                        if inb(cy + dy, cx + dx) {
                            shadow[((cy + dy) * nx + cx + dx) as usize].push(vi.clone());
                        }
                    }
                }
            }
            for c in 0..plane {
                if shadow[c].is_empty() {
                    continue;
                }
                let others: Vec<&Bool> = (0..nn).filter(|&j| j != i).flat_map(|j| (0..nl).flat_map(move |l| occ[j][l * plane + c].iter())).collect();
                if others.is_empty() {
                    continue;
                }
                let sh = if shadow[c].len() == 1 { shadow[c][0].clone() } else {
                    let b = Bool::new_const(format!("s{i}_{c}"));
                    for vi in &shadow[c] {
                        s.assert(vi.implies(&b));
                    }
                    b
                };
                for o in others {
                    s.assert(Bool::or(&[sh.not(), o.not()]));
                }
            }
        }
    }

    /// Path-degree encoding: edge variables per net; a new track cell has degree 2 (3 for nets with more than two
    /// terminal sets: Steiner points), a terminal set (super node) degree exactly 1 (two sets) or at least 1; a net
    /// with two terminal sets is then connected exactly, larger nets get lazy cut constraints (subtour elimination)
    /// until their chosen edges connect every terminal set.
    fn solve_degree(p: &Prob, cfg: &SolveCfg) -> SolveOut {
        let (nx, ny, nl) = (p.nx as i64, p.ny as i64, p.l);
        let plane = p.nx * p.ny;
        let nc = p.cells();
        let nn = p.nets.len();
        // pure Boolean + cardinality: the SAT core (QF_FD) unless the generic SMT core is asked for
        let s = if cfg.enc == Enc::DegreeSmt { Solver::new() } else { Solver::new_for_logic("QF_FD").unwrap_or_else(Solver::new) };
        let mut prm = Params::new();
        let seed = (cfg.seed % 1_000_000_007) as u32;
        prm.set_u32("random_seed", seed);
        prm.set_u32("smt.random_seed", seed);
        prm.set_u32("sat.random_seed", seed);
        let _ = s.set_params(&prm);
        let fail = |st: Status, s: &Solver, checks: usize| SolveOut { status: st, rlimit_used: rlimit_count(s), nets: vec![], vias: 0, cells: 0, checks, wall_s: 0.0, first_rlimit: 0 };
        if nn == 0 {
            return fail(Status::Optimal, &s, 0);
        }
        let flat = |l: usize, y: i64, x: i64| (l * p.ny + y as usize) * p.nx + x as usize;
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        // node of a cell per net: comp j -> nc + j, a free cell -> f, else none
        const NO: usize = usize::MAX;
        let mut node: Vec<Vec<usize>> = vec![vec![NO; nc]; nn];
        let mut x: Vec<Vec<Option<Bool>>> = vec![vec![None; nc]; nn];
        let mut v: Vec<Vec<Option<Bool>>> = vec![vec![None; plane]; nn];
        for (i, n) in p.nets.iter().enumerate() {
            for (j, comp) in n.comps.iter().enumerate() {
                for &f in comp {
                    node[i][f] = nc + j;
                }
            }
            for f in 0..nc {
                if p.usable[i][f] && node[i][f] == NO {
                    node[i][f] = f;
                    x[i][f] = Some(Bool::new_const(format!("x{i}_{f}")));
                }
            }
            if nl > 1 {
                for c in 0..plane {
                    if p.via_ok[i][c] && (0..nl).all(|l| node[i][l * plane + c] != NO) {
                        v[i][c] = Some(Bool::new_const(format!("v{i}_{c}")));
                    }
                }
            }
        }
        // edges per net: (cell a, cell b, literal); incident lists per node
        let mut edges: Vec<Vec<(usize, usize, Bool)>> = vec![vec![]; nn];
        for i in 0..nn {
            let ncomp = p.nets[i].comps.len();
            let mut inc: BTreeMap<usize, Vec<Bool>> = BTreeMap::new();
            for f in 0..nc {
                let a = node[i][f];
                if a == NO {
                    continue;
                }
                let l = f / plane;
                let c = f % plane;
                let (y, xx) = ((c / p.nx) as i64, (c % p.nx) as i64);
                let mut nb: Vec<(usize, bool)> = vec![];
                for (dy, dx) in [(0i64, 1i64), (1, 0), (1, 1), (1, -1)] {
                    if inb(y + dy, xx + dx) {
                        nb.push((flat(l, y + dy, xx + dx), false));
                    }
                }
                if l + 1 < nl && v[i][c].is_some() {
                    nb.push(((l + 1) * plane + c, true));
                }
                for (g, via) in nb {
                    let bnode = node[i][g];
                    if bnode == NO || bnode == a {
                        continue;
                    }
                    let e = Bool::new_const(format!("e{i}_{f}_{g}"));
                    for (cell, nd) in [(f, a), (g, bnode)] {
                        if nd < nc {
                            s.assert(e.implies(x[i][cell].as_ref().unwrap()));
                        }
                    }
                    if via {
                        s.assert(e.implies(v[i][c].as_ref().unwrap()));
                    }
                    inc.entry(a).or_default().push(e.clone());
                    inc.entry(bnode).or_default().push(e.clone());
                    edges[i].push((f, g, e));
                }
            }
            for f in 0..nc {
                let Some(xf) = &x[i][f] else { continue };
                match inc.get(&f) {
                    Some(es) if es.len() >= 2 => {
                        s.assert(xf.implies(z3::ast::atleast(es.iter(), 2)));
                        s.assert(xf.implies(z3::ast::atmost(es.iter(), if ncomp > 2 { 3 } else { 2 })));
                    }
                    _ => s.assert(xf.not()),
                }
            }
            for j in 0..ncomp {
                let es = inc.get(&(nc + j)).cloned().unwrap_or_default();
                if es.is_empty() {
                    return fail(Status::Unsat, &s, 0);
                }
                if ncomp == 2 {
                    s.assert(z3::ast::atmost(es.iter(), 1));
                }
                s.assert(Bool::or(&es));
            }
        }
        // clearance
        let occ: Vec<Vec<Vec<Bool>>> = (0..nn).map(|i| (0..nc).map(|f| {
            let mut v2: Vec<Bool> = x[i][f].iter().cloned().collect();
            v2.extend(v[i][f % plane].iter().cloned());
            v2
        }).collect()).collect();
        add_clearance(&s, p, &occ, &v);
        let vlits: Vec<Bool> = v.iter().flatten().flatten().cloned().collect();
        let clits: Vec<Bool> = x.iter().flatten().flatten().cloned().collect();
        // model readout: per net the chosen edges as a forest rooted at comp 0 (dead ends and stray cycles pruned);
        // also the cut constraints of nets whose chosen edges do not connect every terminal set
        let read = |m: &z3::Model| -> (Vec<NetSol>, Vec<Bool>, usize, usize) {
            let val = |b: &Bool| m.eval(b, true).and_then(|r| r.as_bool()).unwrap_or(false);
            let mut nets = vec![NetSol::default(); nn];
            let mut cuts = vec![];
            for i in 0..nn {
                let ncomp = p.nets[i].comps.len();
                let nd = |f: usize| node[i][f];
                let chosen: Vec<(usize, usize)> = edges[i].iter().filter(|e| val(&e.2)).map(|e| (e.0, e.1)).collect();
                // adjacency over nodes: (other node, cell here, cell there)
                let mut adj: BTreeMap<usize, Vec<(usize, usize, usize)>> = BTreeMap::new();
                for &(a, b) in &chosen {
                    adj.entry(nd(a)).or_default().push((nd(b), a, b));
                    adj.entry(nd(b)).or_default().push((nd(a), b, a));
                }
                // BFS from comp 0
                let mut seen: BTreeSet<usize> = BTreeSet::new();
                let mut par: Vec<(usize, usize)> = vec![];
                let mut q = std::collections::VecDeque::new();
                seen.insert(nc);
                q.push_back(nc);
                while let Some(u) = q.pop_front() {
                    for &(w, here, there) in adj.get(&u).map(|v| v.as_slice()).unwrap_or(&[]) {
                        if seen.insert(w) {
                            par.push((there, here));
                            q.push_back(w);
                        }
                    }
                }
                // cuts for unreached terminal sets
                for j in 1..ncomp {
                    if seen.contains(&(nc + j)) {
                        continue;
                    }
                    let mut comp: BTreeSet<usize> = BTreeSet::new();
                    comp.insert(nc + j);
                    let mut q = vec![nc + j];
                    while let Some(u) = q.pop() {
                        for &(w, _, _) in adj.get(&u).map(|v| v.as_slice()).unwrap_or(&[]) {
                            if comp.insert(w) {
                                q.push(w);
                            }
                        }
                    }
                    let out: Vec<Bool> = edges[i].iter().filter(|e| comp.contains(&nd(e.0)) != comp.contains(&nd(e.1))).map(|e| e.2.clone()).collect();
                    cuts.push(if out.is_empty() { Bool::from_bool(false) } else { Bool::or(&out) });
                }
                // prune: keep the edges whose subtree holds a terminal set
                let mut kids: BTreeMap<usize, usize> = BTreeMap::new();
                for &(_, pc) in &par {
                    *kids.entry(pc).or_default() += 1;
                }
                let mut alive: Vec<bool> = vec![true; par.len()];
                loop {
                    let mut changed = false;
                    for k in 0..par.len() {
                        let (ch, pc) = par[k];
                        if alive[k] && nd(ch) < nc && !kids.contains_key(&ch) {
                            alive[k] = false;
                            changed = true;
                            if let Some(c) = kids.get_mut(&pc) {
                                *c -= 1;
                                if *c == 0 {
                                    kids.remove(&pc);
                                }
                            }
                        }
                    }
                    if !changed {
                        break;
                    }
                }
                nets[i].edges = par.iter().zip(alive.iter()).filter(|(_, a)| **a).map(|(e, _)| *e).collect();
            }
            let nv = vlits.iter().filter(|b| val(b)).count();
            let ncell = clits.iter().filter(|b| val(b)).count();
            (nets, cuts, nv, ncell)
        };
        let mut checks = 0usize;
        // check with lazy cuts; Some(solution) when connected, None: unsat / unknown (status)
        let check = |s: &Solver, checks: &mut usize| -> Result<(Vec<NetSol>, usize, usize), SatResult> {
            loop {
                let used = rlimit_count(s);
                if used >= cfg.rlimit {
                    return Err(SatResult::Unknown);
                }
                let mut lp = Params::new();
                lp.set_u32("rlimit", (cfg.rlimit - used).min(u32::MAX as u64) as u32);
                let _ = s.set_params(&lp);
                *checks += 1;
                match s.check() {
                    SatResult::Sat => {}
                    r => return Err(r),
                }
                let Some(m) = s.get_model() else { return Err(SatResult::Unknown) };
                let (nets, cuts, nv, ncell) = read(&m);
                if cuts.is_empty() {
                    return Ok((nets, nv, ncell));
                }
                for c in cuts {
                    s.assert(c);
                }
            }
        };
        let first = check(&s, &mut checks);
        let first_rlimit = rlimit_count(&s);
        let (mut best, mut bv, mut bc) = match first {
            Ok(r) => r,
            Err(SatResult::Unsat) => return fail(Status::Unsat, &s, checks),
            Err(_) => return fail(Status::Unknown, &s, checks),
        };
        let mut optimal = true;
        'phases: for phase in 0..1 {
            let lits = if phase == 0 { &vlits } else { &clits };
            if lits.is_empty() {
                continue;
            }
            let mut step = 1usize.max(if phase == 0 { 1 } else { bc / 8 });
            loop {
                let cur = if phase == 0 { bv } else { bc };
                if cur == 0 {
                    break;
                }
                let target = cur.saturating_sub(step);
                s.push();
                s.assert(z3::ast::atmost(lits.iter(), target as u32));
                match check(&s, &mut checks) {
                    Ok((n, v2, c2)) => {
                        best = n;
                        bv = v2;
                        bc = c2;
                        let _ = s.pop(1);
                    }
                    Err(SatResult::Unsat) => {
                        let _ = s.pop(1);
                        if step == 1 {
                            break;
                        }
                        step = (step / 2).max(1);
                    }
                    Err(_) => {
                        optimal = false;
                        let _ = s.pop(1);
                        break 'phases;
                    }
                }
            }
            s.assert(z3::ast::atmost(lits.iter(), if phase == 0 { bv } else { bc } as u32));
        }
        SolveOut { status: if optimal { Status::Optimal } else { Status::Feasible }, rlimit_used: rlimit_count(&s), nets: best, vias: bv, cells: bc, checks, wall_s: 0.0, first_rlimit }
    }

    fn solve_in_ctx(p: &Prob, cfg: &SolveCfg) -> SolveOut {
        let (nx, ny, nl) = (p.nx as i64, p.ny as i64, p.l);
        let plane = p.nx * p.ny;
        let nc = p.cells();
        let nn = p.nets.len();
        let s = if cfg.enc == Enc::LevelBv { Solver::new_for_logic("QF_FD").unwrap_or_else(Solver::new) } else { Solver::new() };
        let mut prm = Params::new();
        let seed = (cfg.seed % 1_000_000_007) as u32;
        prm.set_u32("random_seed", seed);
        prm.set_u32("smt.random_seed", seed);
        prm.set_u32("sat.random_seed", seed);
        prm.set_u32("threads", 1);
        let _ = s.set_params(&prm);
        let fail = |st: Status, s: &Solver| SolveOut { status: st, rlimit_used: rlimit_count(s), nets: vec![], vias: 0, cells: 0, checks: 0, wall_s: 0.0, first_rlimit: 0 };
        if nn == 0 {
            return fail(Status::Optimal, &s);
        }
        let flat = |l: usize, y: i64, x: i64| (l * p.ny + y as usize) * p.nx + x as usize;
        let inb = |y: i64, x: i64| y >= 0 && x >= 0 && y < ny && x < nx;
        // variables
        let mut x: Vec<Vec<Option<Bool>>> = vec![vec![None; nc]; nn];
        let mut v: Vec<Vec<Option<Bool>>> = vec![vec![None; plane]; nn];
        let mut root = vec![false; nc];
        for (i, n) in p.nets.iter().enumerate() {
            for f in 0..nc {
                if p.usable[i][f] {
                    x[i][f] = Some(Bool::new_const(format!("x{i}_{f}")));
                }
            }
            for c in 0..plane {
                if p.via_ok[i][c] && (0..nl).all(|l| p.usable[i][l * plane + c]) && nl > 1 {
                    v[i][c] = Some(Bool::new_const(format!("v{i}_{c}")));
                }
            }
            for &f in &n.comps[0] {
                root[f] = true;
            }
        }
        // occupancy
        let mut occ: Vec<Option<Bool>> = vec![None; nc];
        for f in 0..nc {
            let xs: Vec<&Bool> = (0..nn).filter_map(|i| x[i][f].as_ref()).collect();
            occ[f] = match xs.len() {
                0 => None,
                1 => Some(xs[0].clone()),
                _ => {
                    let o = Bool::new_const(format!("o{f}"));
                    let xs: Vec<Bool> = xs.into_iter().cloned().collect();
                    s.assert(o.eq(Bool::or(&xs)));
                    Some(o)
                }
            };
        }
        // via occupies its cell on every layer
        let mut vany: Vec<Option<Bool>> = vec![None; plane];
        for c in 0..plane {
            let vs: Vec<Bool> = (0..nn).filter_map(|i| v[i][c].clone()).collect();
            for i in 0..nn {
                if let Some(vi) = &v[i][c] {
                    for l in 0..nl {
                        s.assert(vi.implies(x[i][l * plane + c].as_ref().unwrap()));
                    }
                }
            }
            vany[c] = match vs.len() {
                0 => None,
                1 => Some(vs[0].clone()),
                _ => Some(Bool::or(&vs)),
            };
        }
        if nn > 1 {
            // track/track: anchor squares
            let st = sq_side(&p.kt);
            for l in 0..nl {
                for ay in 0..ny + st - 1 {
                    for ax in 0..nx + st - 1 {
                        let mut cols: Vec<Bool> = vec![];
                        for i in 0..nn {
                            let mut lits = vec![];
                            for dy in 0..st {
                                for dx in 0..st {
                                    let (y, xx) = (ay - dy, ax - dx);
                                    if inb(y, xx) {
                                        if let Some(b) = &x[i][flat(l, y, xx)] {
                                            lits.push(b.clone());
                                        }
                                    }
                                }
                            }
                            if !lits.is_empty() {
                                cols.push(if lits.len() == 1 { lits[0].clone() } else {
                                    let c = Bool::new_const(format!("c{i}_{l}_{ay}_{ax}"));
                                    for b in &lits {
                                        s.assert(b.implies(&c));
                                    }
                                    c
                                });
                            }
                        }
                        if cols.len() >= 2 {
                            s.assert(z3::ast::atmost(cols.iter(), 1));
                        }
                    }
                }
            }
            // via/via: anchor squares on the plane
            let sv = sq_side(&p.kvv);
            for ay in 0..ny + sv - 1 {
                for ax in 0..nx + sv - 1 {
                    let mut cols: Vec<Bool> = vec![];
                    for i in 0..nn {
                        let mut lits = vec![];
                        for dy in 0..sv {
                            for dx in 0..sv {
                                let (y, xx) = (ay - dy, ax - dx);
                                if inb(y, xx) {
                                    if let Some(b) = &v[i][(y * nx + xx) as usize] {
                                        lits.push(b.clone());
                                    }
                                }
                            }
                        }
                        if !lits.is_empty() {
                            cols.push(if lits.len() == 1 { lits[0].clone() } else {
                                let c = Bool::new_const(format!("w{i}_{ay}_{ax}"));
                                for b in &lits {
                                    s.assert(b.implies(&c));
                                }
                                c
                            });
                        }
                    }
                    if cols.len() >= 2 {
                        s.assert(z3::ast::atmost(cols.iter(), 1));
                    }
                }
            }
            // via/track: shadow of net i's vias (plane), forbidden for the tracks of every other net
            for i in 0..nn {
                let mut shadow: Vec<Vec<Bool>> = vec![vec![]; plane];
                for c in 0..plane {
                    if let Some(vi) = &v[i][c] {
                        let (cy, cx) = ((c / p.nx) as i64, (c % p.nx) as i64);
                        for &(dy, dx) in &p.kvt {
                            if inb(cy + dy, cx + dx) {
                                shadow[((cy + dy) * nx + cx + dx) as usize].push(vi.clone());
                            }
                        }
                    }
                }
                for c in 0..plane {
                    if shadow[c].is_empty() {
                        continue;
                    }
                    let others: Vec<&Bool> = (0..nn).filter(|&j| j != i).flat_map(|j| (0..nl).filter_map(move |l| Some((j, l)))).filter_map(|(j, l)| x[j][l * plane + c].as_ref()).collect();
                    if others.is_empty() {
                        continue;
                    }
                    let sh = if shadow[c].len() == 1 { shadow[c][0].clone() } else {
                        let b = Bool::new_const(format!("s{i}_{c}"));
                        for vi in &shadow[c] {
                            s.assert(vi.implies(&b));
                        }
                        b
                    };
                    for o in others {
                        s.assert(Bool::or(&[sh.not(), o.not()]));
                    }
                }
            }
        }
        // connectivity: parent pointers with strictly decreasing levels
        let bits = (usize::BITS - nc.leading_zeros()).max(1);
        let lvl_i: Vec<Option<Int>> = if cfg.enc == Enc::LevelInt { (0..nc).map(|f| (occ[f].is_some() && !root[f]).then(|| Int::new_const(format!("l{f}")))).collect() } else { vec![] };
        let lvl_b: Vec<Option<BV>> = if cfg.enc == Enc::LevelBv { (0..nc).map(|f| (occ[f].is_some() && !root[f]).then(|| BV::new_const(format!("l{f}"), bits))).collect() } else { vec![] };
        let gt = |a: usize, b: usize| -> Bool {
            match cfg.enc {
                Enc::LevelInt => lvl_i[a].as_ref().unwrap().gt(lvl_i[b].as_ref().unwrap()),
                _ => lvl_b[a].as_ref().unwrap().bvugt(lvl_b[b].as_ref().unwrap()),
            }
        };
        if cfg.enc == Enc::LevelInt {
            for b in lvl_i.iter().flatten() {
                s.assert(b.ge(0));
            }
        }
        let mut par: Vec<Vec<(usize, Bool)>> = vec![vec![]; nc];
        const D8: [(i64, i64); 8] = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)];
        for f in 0..nc {
            let Some(of) = &occ[f] else { continue };
            if root[f] {
                continue;
            }
            let l = f / plane;
            let c = f % plane;
            let (y, xx) = ((c / p.nx) as i64, (c % p.nx) as i64);
            let mut opts: Vec<Bool> = vec![];
            for (dy, dx) in D8 {
                if !inb(y + dy, xx + dx) {
                    continue;
                }
                let g = flat(l, y + dy, xx + dx);
                let Some(og) = &occ[g] else { continue };
                let pb = Bool::new_const(format!("p{f}_{g}"));
                s.assert(pb.implies(og));
                if !root[g] {
                    s.assert(pb.implies(gt(f, g)));
                }
                opts.push(pb.clone());
                par[f].push((g, pb));
            }
            if let Some(va) = &vany[c] {
                for l2 in 0..nl {
                    if l2 == l {
                        continue;
                    }
                    let g = l2 * plane + c;
                    let Some(og) = &occ[g] else { continue };
                    let pb = Bool::new_const(format!("p{f}_{g}"));
                    s.assert(pb.implies(og));
                    s.assert(pb.implies(va));
                    if !root[g] {
                        s.assert(pb.implies(gt(f, g)));
                    }
                    opts.push(pb.clone());
                    par[f].push((g, pb));
                }
            }
            if opts.is_empty() {
                s.assert(of.not());
            } else {
                let mut cl = opts.clone();
                cl.push(of.not());
                s.assert(Bool::or(&cl));
            }
        }
        // required joins
        for (i, n) in p.nets.iter().enumerate() {
            for comp in n.comps.iter().skip(1) {
                let lits: Vec<Bool> = comp.iter().filter_map(|&f| x[i][f].clone()).collect();
                if lits.is_empty() {
                    return fail(Status::Unsat, &s);
                }
                s.assert(Bool::or(&lits));
            }
        }
        // objective literals
        let vlits: Vec<Bool> = vany.iter().flatten().cloned().collect();
        let clits: Vec<Bool> = occ.iter().flatten().cloned().collect();
        let mut checks = 0;
        let read = |s: &Solver| -> Option<(Vec<NetSol>, usize, usize)> {
            let m = s.get_model()?;
            let val = |b: &Bool| m.eval(b, true).and_then(|r| r.as_bool()).unwrap_or(false);
            let mut nets = vec![NetSol::default(); nn];
            let mut owner = vec![usize::MAX; nc];
            for i in 0..nn {
                for f in 0..nc {
                    if let Some(b) = &x[i][f] {
                        if val(b) {
                            owner[f] = i;
                        }
                    }
                }
            }
            let mut parent = vec![usize::MAX; nc];
            for f in 0..nc {
                if owner[f] == usize::MAX || root[f] {
                    continue;
                }
                for (g, pb) in &par[f] {
                    if val(pb) {
                        parent[f] = *g;
                        break;
                    }
                }
            }
            // keep the chains from the joined terminals to the root
            let mut keep = vec![false; nc];
            for (i, n) in p.nets.iter().enumerate() {
                for comp in n.comps.iter().skip(1) {
                    for &f in comp {
                        if owner[f] != i {
                            continue;
                        }
                        let mut u = f;
                        while !root[u] && !keep[u] && parent[u] != usize::MAX {
                            keep[u] = true;
                            nets[i].edges.push((u, parent[u]));
                            u = parent[u];
                        }
                        break;
                    }
                }
            }
            let nv = vlits.iter().filter(|b| val(b)).count();
            let ncell = clits.iter().filter(|b| val(b)).count();
            Some((nets, nv, ncell))
        };
        checks += 1;
        let used0 = rlimit_count(&s);
        if used0 >= cfg.rlimit {
            return SolveOut { checks, ..fail(Status::Unknown, &s) };
        }
        let mut lp0 = Params::new();
        lp0.set_u32("rlimit", (cfg.rlimit - used0).min(u32::MAX as u64) as u32);
        let _ = s.set_params(&lp0);
        let r0 = s.check();
        match r0 {
            SatResult::Unsat => return SolveOut { checks, ..fail(Status::Unsat, &s) },
            SatResult::Unknown => return SolveOut { checks, ..fail(Status::Unknown, &s) },
            SatResult::Sat => {}
        }
        let first_rlimit = rlimit_count(&s);
        let Some((mut best, mut bv, mut bc)) = read(&s) else { return fail(Status::Unknown, &s) };
        let mut optimal = true;
        // min vias, then min cells: bound tightening on the incremental solver
        'phases: for phase in 0..1 {
            let lits = if phase == 0 { &vlits } else { &clits };
            if lits.is_empty() {
                continue;
            }
            let mut step = 1usize.max(if phase == 0 { 1 } else { bc / 8 });
            loop {
                let cur = if phase == 0 { bv } else { bc };
                if cur == 0 {
                    break;
                }
                let target = cur.saturating_sub(step);
                s.push();
                s.assert(z3::ast::atmost(lits.iter(), target as u32));
                checks += 1;
                let used = rlimit_count(&s);
                if used >= cfg.rlimit {
                    optimal = false;
                    let _ = s.pop(1);
                    break 'phases;
                }
                let mut lp = Params::new();
                lp.set_u32("rlimit", (cfg.rlimit - used).min(u32::MAX as u64) as u32);
                let _ = s.set_params(&lp);
                let r = s.check();
                match r {
                    SatResult::Sat => {
                        if let Some((n, v2, c2)) = read(&s) {
                            best = n;
                            bv = v2;
                            bc = c2;
                        }
                        let _ = s.pop(1);
                    }
                    SatResult::Unsat => {
                        let _ = s.pop(1);
                        if step == 1 {
                            break;
                        }
                        step = (step / 2).max(1);
                    }
                    SatResult::Unknown => {
                        optimal = false;
                        let _ = s.pop(1);
                        break 'phases;
                    }
                }
            }
            s.assert(z3::ast::atmost(lits.iter(), if phase == 0 { bv } else { bc } as u32));
        }
        SolveOut { status: if optimal { Status::Optimal } else { Status::Feasible }, rlimit_used: rlimit_count(&s), nets: best, vias: bv, cells: bc, checks, wall_s: 0.0, first_rlimit }
    }

    // ------------------------------------------------------------------------------------------------------------
    // windows of a board
    // ------------------------------------------------------------------------------------------------------------

    /// A window cut out of a board: the problem, its grid, the obstacles without the ripped copper.
    pub struct Win {
        pub target: String,
        pub rect: [f64; 4],
        pub g: Grid,
        pub obs: Obstacles,
        pub prob: Prob,
        pub rip: Vec<String>,
        /// class per window net (index into g.classes)
        pub cls: Vec<usize>,
        /// the outside pieces of cut tracks (new copper that goes with the window's routes)
        pub stubs: Routes,
    }

    /// Where the segment from `a` (inside `r`) to `b` (outside) leaves the rectangle.
    fn exit_point(r: &[f64; 4], a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
        let mut t: f64 = 1.0;
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        if dx > 0.0 && b.0 > r[2] {
            t = t.min((r[2] - a.0) / dx);
        }
        if dx < 0.0 && b.0 < r[0] {
            t = t.min((r[0] - a.0) / dx);
        }
        if dy > 0.0 && b.1 > r[3] {
            t = t.min((r[3] - a.1) / dy);
        }
        if dy < 0.0 && b.1 < r[1] {
            t = t.min((r[1] - a.1) / dy);
        }
        crate::geom::snap_pt((a.0 + t * dx, a.1 + t * dy))
    }

    fn inside(r: &[f64; 4], p: (f64, f64)) -> bool {
        p.0 >= r[0] && p.0 <= r[2] && p.1 >= r[1] && p.1 <= r[3]
    }

    fn pad_key(it: &Item) -> Option<String> {
        (it.kind == ItemKind::Pad).then(|| format!("{}|{}|{:?}", it.refd, it.tag.clone().unwrap_or_default(), it.layer))
    }

    /// Pad-bearing copper components of `net` in `obs` (item index lists into `obs.items`).
    fn net_comps(obs: &Obstacles, net: &str) -> Vec<Vec<usize>> {
        let idx: Vec<usize> = (0..obs.items.len()).filter(|&i| obs.items[i].net == net).collect();
        let items: Vec<&Item> = idx.iter().map(|&i| &obs.items[i]).collect();
        conn::components(&items).into_iter().map(|c| c.into_iter().map(|j| idx[j]).collect()).collect()
    }

    /// The two closest points of two components (item centroids of the closest item pair) and their distance.
    fn closest(obs: &Obstacles, a: &[usize], b: &[usize]) -> ((f64, f64), (f64, f64), f64) {
        let mut best = ((0.0, 0.0), (0.0, 0.0), f64::INFINITY);
        for &i in a {
            let ia = &obs.items[i];
            if ia.kind == ItemKind::Hole {
                continue;
            }
            for &j in b {
                let ib = &obs.items[j];
                if ib.kind == ItemKind::Hole {
                    continue;
                }
                let d = ia.shape.distance(&ib.shape) - ia.r - ib.r;
                if d < best.2 {
                    best = (near_pt(&ia.shape, &ib.shape), near_pt(&ib.shape, &ia.shape), d);
                }
            }
        }
        best
    }

    /// The vertex / centroid of `s` closest to `o` (good enough to place a window).
    fn near_pt(s: &Shape, o: &Shape) -> (f64, f64) {
        let pts: Vec<(f64, f64)> = match s {
            Shape::Point(p) => vec![*p],
            Shape::Line(v) => v.clone(),
            Shape::Poly(..) => vec![s.centroid()],
        };
        let d = |p: &(f64, f64)| Shape::Point(*p).distance(o);
        *pts.iter().min_by(|a, b| d(a).partial_cmp(&d(b)).unwrap()).unwrap()
    }

    /// The router's grid pitch for the board's signal nets (half of the smallest width + clearance).
    pub fn board_pitch(rules: &Rules, sig: &BTreeSet<String>) -> f64 {
        let nets: Vec<String> = sig.iter().cloned().collect();
        let p = crate::route::grid::default_pitch(&crate::route::grid::route_classes(rules, &nets).0);
        crate::geom::snap(if p.is_finite() && p > 0.0 { p } else { 0.1 })
    }

    /// A missing connection of a net: the closest pair of its components.
    #[derive(Clone, Debug)]
    pub struct Gap {
        pub net: String,
        pub a: (f64, f64),
        pub b: (f64, f64),
        pub d: f64,
    }

    /// Every incomplete signal net's closest component pair (one gap per net; net order as given).
    pub fn gaps(obs: &Obstacles, nets: &[String]) -> Vec<Gap> {
        let mut out = vec![];
        for n in nets {
            let comps = net_comps(obs, n);
            if comps.len() < 2 {
                continue;
            }
            let mut best: Option<Gap> = None;
            for i in 0..comps.len() {
                for j in i + 1..comps.len() {
                    let (a, b, d) = closest(obs, &comps[i], &comps[j]);
                    if best.as_ref().map(|g| d < g.d).unwrap_or(true) {
                        best = Some(Gap { net: n.clone(), a, b, d });
                    }
                }
            }
            out.extend(best);
        }
        out
    }

    /// Cut the window `rect` (mm) for the gap's net out of board `b`. None: nothing to do / not repairable.
    pub fn build_window(b: &Board, rules: &Rules, obs_full: &Obstacles, layers: &[String], sig: &BTreeSet<String>, gap: &Gap, rect: [f64; 4], pitch: f64) -> Option<Win> {
        let m = b.model();
        // the rectangle on the board's routing lattice (tracks of the router end on lattice points)
        let rect = [(rect[0] / pitch).floor() * pitch, (rect[1] / pitch).floor() * pitch, (rect[2] / pitch).ceil() * pitch, (rect[3] / pitch).ceil() * pitch];
        let rect = rect.map(crate::geom::snap);
        // candidate rip: unlocked signal copper with an end inside the rectangle (a track that leaves it is cut at the
        // border: the outside piece is put back as new copper, its end on the border becomes a terminal)
        let mut rip_nets: BTreeSet<String> = BTreeSet::new();
        for t in &m.tracks {
            if !t.locked && t.uuid.is_some() && sig.contains(&t.net) && (inside(&rect, t.a) || inside(&rect, t.b)) {
                rip_nets.insert(t.net.clone());
            }
        }
        for v in &m.vias {
            if !v.locked && v.uuid.is_some() && sig.contains(&v.net) && inside(&rect, (v.x, v.y)) {
                rip_nets.insert(v.net.clone());
            }
        }
        for _round in 0..4 {
            let mut rip: BTreeSet<String> = BTreeSet::new();
            let mut stubs = Routes::new();
            for t in &m.tracks {
                if !rip_nets.contains(&t.net) || t.locked || t.uuid.is_none() || t.mid.is_some() {
                    continue;
                }
                let (ia, ib) = (inside(&rect, t.a), inside(&rect, t.b));
                if ia && ib {
                    rip.extend(t.uuid.clone());
                } else if ia || ib {
                    let (pin, pout) = if ia { (t.a, t.b) } else { (t.b, t.a) };
                    let q = exit_point(&rect, pin, pout);
                    rip.extend(t.uuid.clone());
                    if crate::geom::dist(q, pout) > 1e-6 {
                        stubs.entry(t.net.clone()).or_default().segs.push(Seg { layer: t.layer.clone(), a: q, b: pout, w: t.w });
                    }
                }
            }
            for v in &m.vias {
                if rip_nets.contains(&v.net) && !v.locked && inside(&rect, (v.x, v.y)) {
                    rip.extend(v.uuid.clone());
                }
            }
            let mut obs = obs_full.clone();
            obs.items.retain(|it| {
                let ripped = matches!(it.kind, ItemKind::Track | ItemKind::Via) || (it.kind == ItemKind::Hole && it.refd.is_empty());
                !(ripped && it.tag.as_ref().map(|t| rip.contains(t)).unwrap_or(false))
            });
            obs.build();
            // the window's view: the stubs as fixed copper
            let mut obs_w = obs.clone();
            obs_w.add(conn::route_items(&obs, &stubs).into_iter().map(|mut it| {
                it.kind = ItemKind::Track;
                it.refd = String::new();
                it
            }).collect());
            let mut nets: Vec<String> = rip_nets.iter().cloned().collect();
            if !nets.contains(&gap.net) {
                nets.push(gap.net.clone());
            }
            nets.sort();
            let g = Grid::new(rect, rules, &obs_w, &nets, layers, Some(pitch));
            let cells = g.l * g.nx * g.ny;
            // terminals per net
            let mut drop: Vec<String> = vec![];
            let mut pnets = vec![];
            let mut usable = vec![];
            let mut via_ok = vec![];
            let mut cls = vec![];
            for n in &nets {
                let (k, ni) = (g.cls_of[n], g.ni[n]);
                let us: Vec<bool> = (0..cells).map(|f| { let v = g.mask[k][f]; v == FREE || v == ni }).collect();
                let vo: Vec<bool> = (0..g.nx * g.ny).map(|c| { let v = g.vmask[k][c]; v == FREE || v == ni }).collect();
                // components before and after the rip, matched by pads
                let before = net_comps(obs_full, n);
                let after = net_comps(&obs_w, n);
                let group_of = |c: &Vec<usize>, o: &Obstacles| -> Option<usize> {
                    let keys: BTreeSet<String> = c.iter().filter_map(|&i| pad_key(&o.items[i])).collect();
                    before.iter().position(|bc| bc.iter().any(|&i| pad_key(&obs_full.items[i]).map(|k| keys.contains(&k)).unwrap_or(false)))
                };
                let ag: Vec<Option<usize>> = after.iter().map(|c| group_of(c, &obs_w)).collect();
                let mut cnt: BTreeMap<usize, usize> = BTreeMap::new();
                for gi in ag.iter().flatten() {
                    *cnt.entry(*gi).or_default() += 1;
                }
                let mut want: BTreeSet<usize> = cnt.iter().filter(|(_, &c)| c >= 2).map(|(g, _)| *g).collect();
                if *n == gap.net {
                    // the gap's two sides
                    for p in [gap.a, gap.b] {
                        if let Some(gi) = before.iter().position(|bc| bc.iter().any(|&i| { let it = &obs_full.items[i]; it.kind != ItemKind::Hole && it.shape.distance(&Shape::Point(p)) - it.r <= 1e-4 })) {
                            want.insert(gi);
                        }
                    }
                } else if want.len() > 1 {
                    drop.push(n.clone());
                    continue;
                }
                let mut comps: Vec<Vec<usize>> = vec![];
                let mut bad = false;
                for (ci, c) in after.iter().enumerate() {
                    if !ag[ci].map(|gi| want.contains(&gi)).unwrap_or(false) {
                        continue;
                    }
                    let mut cs: BTreeSet<usize> = BTreeSet::new();
                    for &i in c {
                        let it = &obs_w.items[i];
                        if it.kind == ItemKind::Hole {
                            continue;
                        }
                        if let Some(li) = it.layer.and_then(|ol| g.lmap.iter().position(|&x| x == ol)) {
                            cs.extend(g.copper_cells(it, li).into_iter().filter(|&f| us[f]));
                        }
                    }
                    if cs.is_empty() {
                        bad = true;
                        break;
                    }
                    comps.push(cs.into_iter().collect());
                }
                if bad || (comps.len() < 2 && *n == gap.net) {
                    if *n == gap.net {
                        return None;
                    }
                    drop.push(n.clone());
                    continue;
                }
                if comps.len() < 2 {
                    // ripped copper was dangling or the split did not involve pads: nothing to reconnect
                    if cnt.values().all(|&c| c <= 1) && !after.is_empty() {
                        // nothing required; the net stays ripped only if its ripped copper joined nothing
                    }
                    comps.clear();
                }
                // root: the largest terminal set
                if let Some(ri) = (0..comps.len()).max_by_key(|&i| (comps[i].len(), usize::MAX - i)) {
                    comps.swap(0, ri);
                }
                pnets.push(PNet { name: n.clone(), comps });
                usable.push(us);
                via_ok.push(vo);
                cls.push(k);
            }
            if !drop.is_empty() {
                for d in drop {
                    rip_nets.remove(&d);
                }
                continue;
            }
            // nets with nothing to reconnect and no ripped copper that mattered stay in as obstacles-free users:
            // drop them from the problem (their ripped copper stays ripped only if it joined nothing)
            let (kt, kvt, kvv) = g.kernels(rules);
            let mut keep = vec![];
            for i in 0..pnets.len() {
                if !pnets[i].comps.is_empty() {
                    keep.push(i);
                }
            }
            let prob = Prob {
                nx: g.nx,
                ny: g.ny,
                l: g.l,
                nets: keep.iter().map(|&i| pnets[i].clone()).collect(),
                usable: keep.iter().map(|&i| usable[i].clone()).collect(),
                via_ok: keep.iter().map(|&i| via_ok[i].clone()).collect(),
                kt,
                kvt,
                kvv,
            };
            let cls = keep.iter().map(|&i| cls[i]).collect();
            return Some(Win { target: gap.net.clone(), rect, g, obs, prob, rip: rip.into_iter().collect(), cls, stubs });
        }
        None
    }

    /// Segments and vias of a window solution (per window net; empty routes are left out).
    pub fn realise(w: &Win, sol: &SolveOut) -> Routes {
        let g = &w.g;
        let mut routes = Routes::new();
        for (i, ns) in sol.nets.iter().enumerate() {
            if ns.edges.is_empty() {
                continue;
            }
            let k = w.cls[i];
            let parent: BTreeMap<usize, usize> = ns.edges.iter().cloned().collect();
            let mut kids: BTreeMap<usize, usize> = BTreeMap::new();
            for (_, p) in &ns.edges {
                *kids.entry(*p).or_default() += 1;
            }
            // chains: from every leaf up to the root or an already walked cell
            let mut done: BTreeSet<usize> = BTreeSet::new();
            let mut paths: Vec<Vec<usize>> = vec![];
            for (&f, _) in parent.iter().filter(|(f, _)| !kids.contains_key(f)) {
                let mut path = vec![f];
                let mut u = f;
                while let Some(&p) = parent.get(&u) {
                    path.push(p);
                    if !done.insert(p) {
                        break;
                    }
                    u = p;
                }
                done.insert(f);
                paths.push(path);
            }
            let mut segs: Vec<Seg> = vec![];
            let mut vias: Vec<NewVia> = vec![];
            for p in &paths {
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
                for wd in p.windows(2) {
                    let ((l0, y0, x0), (l1, y1, x1)) = (g.unflat(wd[0]), g.unflat(wd[1]));
                    if l0 != l1 {
                        flush(&mut run, run_l, run_w, &mut segs);
                        let (d, dr) = g.via_at(k, y1 * g.nx + x1);
                        let xy = g.xy(y1, x1);
                        if !vias.iter().any(|v| v.xy == xy) {
                            vias.push(NewVia { xy, d, drill: dr, layers: None });
                        }
                        continue;
                    }
                    let sw = g.seg_w(k, wd[0], wd[1]);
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
            routes.insert(w.prob.nets[i].name.clone(), NetRoute { segs: general::split_at_junctions(&segs), vias });
        }
        for (n, r) in &w.stubs {
            routes.entry(n.clone()).or_default().segs.extend(r.segs.iter().cloned());
        }
        routes
    }

    // ------------------------------------------------------------------------------------------------------------
    // the stage
    // ------------------------------------------------------------------------------------------------------------

    /// rlimit units per budget unit (calibrated on this machine: Z3 rlimit/s on window problems vs pathfinder
    /// node expansions/s on the train board `rex-pre-regions`; see the report)
    pub const RLIMIT_PER_UNIT: u64 = 4;

    pub struct Z3Window {
        pub enc: Enc,
        /// rlimit of one window (about 1 s of Z3)
        pub rlimit: u64,
        /// largest window: cell-layers x nets
        pub max_effort: usize,
        /// restrict each window net to the box of its terminals grown by this many track pitches (None: whole window)
        pub halo: Option<f64>,
        /// via sites on every k-th row / column of the window grid (fewer via literals: measured 4x faster first
        /// solutions at k = 2)
        pub via_stride: usize,
        /// windows solved per round (fixed: the result must not depend on the thread count)
        pub per_round: usize,
        /// window margin around the gap, in track pitches (w + clearance) of the target net, largest first
        pub margins: Vec<f64>,
        /// at most this many rounds
        pub rounds: usize,
    }

    impl Default for Z3Window {
        fn default() -> Self {
            Z3Window { enc: Enc::DegreeSmt, rlimit: 10_000_000, max_effort: 6_000, halo: Some(3.0), via_stride: 2, per_round: 16, margins: vec![6.0, 3.0, 1.5], rounds: 8 }
        }
    }

    /// Statistics of a run (also returned by `run_stats` for the report and tests).
    #[derive(Clone, Debug, Default, serde::Serialize)]
    pub struct Stats {
        pub gaps: usize,
        pub too_big: usize,
        pub no_window: usize,
        pub solved: usize,
        pub optimal: usize,
        pub feasible: usize,
        pub unsat: usize,
        /// of the UNSAT windows: those where a window net alone cannot join its terminals (fixed copper blocks it)
        pub unsat_alone: usize,
        pub unknown: usize,
        pub illegal: usize,
        pub not_better: usize,
        pub accepted: usize,
        pub rlimit: u64,
        pub z3_wall_s: f64,
        /// gaps (net) that every window size proved infeasible
        pub infeasible_nets: Vec<String>,
    }

    impl Z3Window {
        fn rect_for(&self, g: &Gap, rules: &Rules, mult: f64) -> [f64; 4] {
            let pitch = rules.width(&g.net) + rules.clearance(Some(&g.net), None);
            let m = mult * pitch;
            [g.a.0.min(g.b.0) - m, g.a.1.min(g.b.1) - m, g.a.0.max(g.b.0) + m, g.a.1.max(g.b.1) + m]
        }

        pub fn run_stats(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<(Board, Stats)> {
            let mut st = Stats::default();
            let mut cur = b.clone();
            let m0 = b.model();
            let sig: BTreeSet<String> = derive::signal_nets(m0).into_iter().collect();
            let layers = derive::routing_layers(m0);
            let rules = ctx.rules(b);
            let pitch = board_pitch(&rules, &sig);
            // per gap net: the next margin index to try (gaps solved / proven infeasible at every size drop out)
            let mut level: BTreeMap<String, usize> = BTreeMap::new();
            let mut proven: BTreeSet<String> = BTreeSet::new();
            for round in 0..self.rounds {
                if ctx.budget.exhausted() {
                    break;
                }
                let s0 = score::fast(&cur, ctx);
                let open: Vec<String> = sig.iter().filter(|n| s0.per_net.contains_key(*n)).cloned().collect();
                if open.is_empty() {
                    break;
                }
                let obs = ctx.ir::<Obstacles>(&cur, &ObsParams::default());
                let mut gs = gaps(&obs, &open);
                if round == 0 {
                    st.gaps = gs.len();
                }
                // seeded order
                gs.sort_by_key(|g| (mix_seed(ctx.seed ^ round as u64, g.net.bytes().fold(0u64, |h, c| h.wrapping_mul(131).wrapping_add(c as u64))), g.net.clone()));
                // pick non-overlapping windows
                let sep = rules.max_clearance_all() * 2.0 + 2.0 * rules.width(&gs.first().map(|g| g.net.clone()).unwrap_or_default());
                let mut chosen: Vec<Win> = vec![];
                let mut rects: Vec<[f64; 4]> = vec![];
                for g in &gs {
                    if chosen.len() >= self.per_round {
                        break;
                    }
                    let li = *level.get(&g.net).unwrap_or(&0);
                    if li >= self.margins.len() || proven.contains(&g.net) {
                        continue;
                    }
                    // the largest margin (from the net's level on) whose window fits the effort cap
                    let mut win = None;
                    for (mi, &mult) in self.margins.iter().enumerate().skip(li) {
                        let r = self.rect_for(g, &rules, mult);
                        let p = rules.width(&g.net) + rules.clearance(Some(&g.net), None);
                        let est = (((r[2] - r[0]) / (p / 2.0)) as usize + 1) * (((r[3] - r[1]) / (p / 2.0)) as usize + 1) * layers.len();
                        if est > self.max_effort {
                            continue;
                        }
                        if rects.iter().any(|q| r[0] - sep < q[2] && q[0] < r[2] + sep && r[1] - sep < q[3] && q[1] < r[3] + sep) {
                            break;
                        }
                        if !ctx.budget.spend((est / 16) as u64 + 1) {
                            break;
                        }
                        match build_window(&cur, &rules, &obs, &layers, &sig, g, r, pitch).map(|mut w| {
                            if let Some(h) = self.halo {
                                w.prob.corridor((2.0 * h).ceil() as usize);
                            }
                            w
                        }) {
                            Some(w) if w.prob.effort() <= self.max_effort => {
                                level.insert(g.net.clone(), mi);
                                win = Some(w);
                                break;
                            }
                            Some(_) => continue,
                            None => {
                                st.no_window += 1;
                                level.insert(g.net.clone(), self.margins.len());
                                break;
                            }
                        }
                    }
                    match win {
                        Some(w) => {
                            rects.push(w.rect);
                            chosen.push(w);
                        }
                        None => {
                            if !level.contains_key(&g.net) {
                                st.too_big += 1;
                                level.insert(g.net.clone(), self.margins.len());
                            }
                        }
                    }
                }
                if chosen.is_empty() {
                    break;
                }
                // effort: every window gets the same rlimit, capped so that the round fits the budget
                let rem = ctx.budget.remaining();
                // (a window may be solved twice: an UNSAT on the sparse via lattice is confirmed on every via site)
                let per = (rem / (2 * chosen.len() as u64 + 1)).saturating_mul(RLIMIT_PER_UNIT).min(self.rlimit);
                if per < self.rlimit / 50 {
                    break;
                }
                let cfgs: Vec<SolveCfg> = (0..chosen.len()).map(|i| SolveCfg { rlimit: per, seed: mix_seed(ctx.seed, (round * 1000 + i) as u64), enc: self.enc }).collect();
                let stride = self.via_stride;
                let outs: Vec<SolveOut> = chosen
                    .par_iter()
                    .zip(cfgs.par_iter())
                    .map(|(w, c)| {
                        let mut ps = w.prob.clone();
                        ps.via_stride(stride);
                        let o = solve(&ps, c);
                        if o.status != Status::Unsat || stride <= 1 {
                            return o;
                        }
                        let mut o2 = solve(&w.prob, c);
                        o2.rlimit_used += o.rlimit_used;
                        o2.wall_s += o.wall_s;
                        o2
                    })
                    .collect();
                let mut stop = false;
                for (w, o) in chosen.iter().zip(outs.iter()) {
                    st.rlimit += o.rlimit_used;
                    st.z3_wall_s += o.wall_s;
                    if !ctx.budget.spend(o.rlimit_used / RLIMIT_PER_UNIT + (w.prob.effort() / 4) as u64 + 1) {
                        stop = true;
                    }
                    let li = level.get(&w.target).copied().unwrap_or(0);
                    ctx.event("z3-window", "solve", serde_json::json!({"net": w.target, "status": format!("{:?}", o.status), "cells": w.prob.cells(), "nets": w.prob.nets.len(), "rlimit": o.rlimit_used, "vias": o.vias, "z3_cells": o.cells}));
                    match o.status {
                        Status::Unsat => {
                            st.unsat += 1;
                            if (0..w.prob.nets.len()).any(|i| !alone_reachable(&w.prob, i)) {
                                st.unsat_alone += 1;
                            }
                            // a smaller window cannot do better: this gap needs a bigger change
                            proven.insert(w.target.clone());
                            st.infeasible_nets.push(w.target.clone());
                            continue;
                        }
                        Status::Unknown => {
                            st.unknown += 1;
                            level.insert(w.target.clone(), li + 1);
                            continue;
                        }
                        Status::Optimal => st.optimal += 1,
                        Status::Feasible => st.feasible += 1,
                    }
                    st.solved += 1;
                    let routes = realise(w, o);
                    // exact legality on the whole board (current board without the ripped copper); the windows of a
                    // round are separated, but an earlier accepted window changed the board: recheck against it
                    let obs_now = if Arc::ptr_eq(&ctx.ir::<Obstacles>(&cur, &ObsParams::default()), &obs) { None } else { Some(ctx.ir::<Obstacles>(&cur, &ObsParams::default())) };
                    let base = match &obs_now {
                        None => w.obs.clone(),
                        Some(o2) => {
                            let rip: BTreeSet<&String> = w.rip.iter().collect();
                            let mut ob = (**o2).clone();
                            ob.items.retain(|it| {
                                let ripped = matches!(it.kind, ItemKind::Track | ItemKind::Via) || (it.kind == ItemKind::Hole && it.refd.is_empty());
                                !(ripped && it.tag.as_ref().map(|t| rip.contains(t)).unwrap_or(false))
                            });
                            ob.build();
                            ob
                        }
                    };
                    if !check_new_copper(&base, &routes, &rules).is_empty() {
                        st.illegal += 1;
                        level.insert(w.target.clone(), li + 1);
                        continue;
                    }
                    let ed = general::Edits { engine: "z3-window".into(), rip_mode: "none".into(), rip_uuids: w.rip.clone(), routes, no_merge: true, ..Default::default() };
                    let Ok(nb) = cur.try_apply(&ed) else {
                        st.illegal += 1;
                        continue;
                    };
                    let (sa, sb) = (score::fast(&cur, ctx), score::fast(&nb, ctx));
                    let regressed = sb.per_net.keys().any(|n| !sa.per_net.contains_key(n));
                    if !regressed && sb.cmp(&sa) == std::cmp::Ordering::Less {
                        st.accepted += 1;
                        cur = nb;
                    } else {
                        st.not_better += 1;
                        level.insert(w.target.clone(), li + 1);
                    }
                }
                if stop {
                    break;
                }
            }
            ctx.event("z3-window", "stats", serde_json::to_value(&st).unwrap_or_default());
            Ok((cur, st))
        }
    }

    impl Stage for Z3Window {
        fn name(&self) -> &str {
            "z3-window"
        }
        fn kind(&self) -> Kind {
            Kind::Post
        }
        fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
            Ok(self.run_stats(b, ctx)?.0)
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        /// `n` nets crossing a w x h x l channel left to right at rows given by `rows` (synthetic scaling instance)
        pub fn channel(w: usize, h: usize, l: usize, n: usize, seed: u64) -> Prob {
            let cells = w * h * l;
            let mut nets = vec![];
            let mut used = BTreeSet::new();
            let mut s = seed;
            for i in 0..n {
                // terminals: left column row a, right column row b (rows on a 3-cell lattice so terminals are legal)
                let rows = (h / 3).max(1);
                let pick = |s: &mut u64, used: &mut BTreeSet<(usize, usize)>, side: usize| loop {
                    *s = mix_seed(*s, 1);
                    let r = (*s % rows as u64) as usize * 3 + 1;
                    if used.insert((side, r)) || used.len() > 2 * rows {
                        break r.min(h - 1);
                    }
                };
                let a = pick(&mut s, &mut used, 0);
                let b = pick(&mut s, &mut used, 1);
                let _ = i;
                nets.push(PNet { name: format!("N{i}"), comps: vec![vec![a * w], vec![b * w + w - 1]] });
            }
            let mut usable = vec![vec![true; cells]; n];
            // terminal cells of other nets are not usable (own copper)
            for i in 0..n {
                for j in 0..n {
                    if i != j {
                        for c in &nets[j].comps {
                            for &f in c {
                                for ll in 0..l {
                                    usable[i][ll * w * h + f] = false;
                                }
                                // and their neighbours (clearance to the pad)
                                let (y, x) = (f / w, f % w);
                                for (dy, dx) in [(-1i64, 0i64), (1, 0), (0, 1), (0, -1)] {
                                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                                    if yy >= 0 && xx >= 0 && (yy as usize) < h && (xx as usize) < w {
                                        usable[i][yy as usize * w + xx as usize] = false;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            Prob { nx: w, ny: h, l, nets, usable, via_ok: vec![vec![true; w * h]; n], kt: crate::route::grid::kernel(2.0), kvt: crate::route::grid::kernel(3.0), kvv: crate::route::grid::kernel(3.5) }
        }

        #[test]
        fn single_net_straight() {
            let p = channel(10, 3, 1, 1, 0);
            let o = solve(&p, &SolveCfg { rlimit: 5_000_000, seed: 1, enc: Enc::Degree });
            assert!(matches!(o.status, Status::Optimal | Status::Feasible), "{o:?}");
            assert_eq!((o.vias, o.cells), (0, 8), "{o:?}");
        }

        #[test]
        fn both_encodings_agree_and_are_deterministic() {
            for enc in [Enc::LevelInt, Enc::LevelBv, Enc::Degree] {
                let p = channel(12, 9, 2, 3, 5);
                let c = SolveCfg { rlimit: 50_000_000, seed: 3, enc };
                let a = solve(&p, &c);
                let b = solve(&p, &c);
                assert_eq!(a.status, b.status);
                assert_eq!(a.rlimit_used, b.rlimit_used, "{enc:?}");
                assert_eq!(format!("{:?}", a.nets), format!("{:?}", b.nets));
            }
        }

        #[test]
        fn unsat_when_blocked() {
            let mut p = channel(8, 3, 1, 1, 0);
            for y in 0..3 {
                p.usable[0][y * 8 + 4] = false;
            }
            let o = solve(&p, &SolveCfg { rlimit: 5_000_000, seed: 1, enc: Enc::LevelInt });
            assert_eq!(o.status, Status::Unsat);
        }

        #[test]
        fn rlimit_bounds_effort() {
            let p = channel(30, 30, 2, 6, 9);
            for enc in [Enc::Degree, Enc::LevelInt] {
                // the encoding itself is charged to the rlimit counter too: the cap bounds the search after it
                let enc_only = solve(&p, &SolveCfg { rlimit: 1, seed: 1, enc }).rlimit_used;
                let o = solve(&p, &SolveCfg { rlimit: enc_only + 200_000, seed: 1, enc });
                assert!(o.rlimit_used <= enc_only + 200_000 + 1_000, "{enc:?} {} {}", o.rlimit_used, enc_only);
            }
        }

        /// Real-board windows: `Z3W_MODEL=board.json cargo test --release --features smt board_windows -- --ignored --nocapture`
        /// (one row per gap and margin: window size, nets, status, rlimit, wall; both encodings)
        #[test]
        #[ignore]
        fn board_windows() {
            let Ok(path) = std::env::var("Z3W_MODEL") else { return };
            let rl: u64 = std::env::var("Z3W_RLIMIT").ok().and_then(|v| v.parse().ok()).unwrap_or(10_000_000);
            let maxg: usize = std::env::var("Z3W_GAPS").ok().and_then(|v| v.parse().ok()).unwrap_or(30);
            let b = Board::load(std::path::Path::new(&path)).unwrap();
            let ctx = Ctx::plain(0);
            let rules = ctx.rules(&b);
            let m = b.model();
            let sig: BTreeSet<String> = derive::signal_nets(m).into_iter().collect();
            let layers = derive::routing_layers(m);
            let s0 = score::fast(&b, &ctx);
            let open: Vec<String> = sig.iter().filter(|n| s0.per_net.contains_key(*n)).cloned().collect();
            let obs = ctx.ir::<Obstacles>(&b, &ObsParams::default());
            let gs = gaps(&obs, &open);
            println!("gaps {} (open signal nets {})", gs.len(), open.len());
            println!("net gap_mm margin enc nx ny l nets cells effort status rlimit wall_s checks vias zcells legal");
            let w = Z3Window::default();
            for g in gs.iter().take(maxg) {
                for &mult in &w.margins {
                    let r = w.rect_for(g, &rules, mult);
                    let Some(win) = build_window(&b, &rules, &obs, &layers, &sig, g, r, board_pitch(&rules, &sig)) else {
                        println!("{} {:.2} {mult} - no-window", g.net, g.d);
                        continue;
                    };
                    if win.prob.effort() > 400_000 {
                        println!("{} {:.2} {mult} - too-big {}", g.net, g.d, win.prob.effort());
                        continue;
                    }
                    let mut win = win;
                    let full = win.prob.clone();
                    for (enc, halo) in [(Enc::DegreeSmt, None), (Enc::DegreeSmt, Some(6usize)), (Enc::LevelInt, Some(6))] {
                        win.prob = full.clone();
                        if let Some(h) = halo {
                            win.prob.corridor(h);
                        }
                        win.prob.via_stride(2);
                        let enc_s = format!("{enc:?}{}", halo.map(|h| format!("/h{h}")).unwrap_or_default());
                        let o = solve(&win.prob, &SolveCfg { rlimit: rl, seed: 1, enc });
                        let alone = (0..win.prob.nets.len()).all(|i| alone_reachable(&win.prob, i));
                        let legal = if o.nets.is_empty() { format!("alone_ok={alone}") } else {
                            let routes = realise(&win, &o);
                            check_new_copper(&win.obs, &routes, &rules).is_empty().to_string()
                        };
                        println!("{} {:.2} {mult} {enc_s} {} {} {} {} {} {} {:?} {} {:.3} {} {} {} {legal}", g.net.replace(' ', "_"), g.d, win.g.nx, win.g.ny, win.g.l, win.prob.nets.len(), win.prob.cells(), win.prob.effort(), o.status, o.rlimit_used, o.wall_s, o.checks, o.vias, o.cells);
                    }
                }
            }
        }

        /// straight (non-crossing) nets: the encoding's floor
        pub fn parallel(w: usize, h: usize, l: usize, n: usize) -> Prob {
            let mut p = channel(w, h, l, n, 11);
            for i in 0..n {
                let a = p.nets[i].comps[0][0] / w;
                p.nets[i].comps[1] = vec![a * w + w - 1];
            }
            let mut us = vec![vec![true; w * h * l]; n];
            for i in 0..n {
                for j in 0..n {
                    if i == j {
                        continue;
                    }
                    for c in &p.nets[j].comps {
                        for &f in c {
                            let (y, x) = (f / w, f % w);
                            for dy in -1i64..=1 {
                                for dx in -1i64..=1 {
                                    let (yy, xx) = (y as i64 + dy, x as i64 + dx);
                                    if yy >= 0 && xx >= 0 && (yy as usize) < h && (xx as usize) < w {
                                        for ll in 0..l {
                                            us[i][ll * w * h + yy as usize * w + xx as usize] = false;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            p.usable = us;
            p
        }

        #[test]
        #[ignore]
        fn parallel_probe() {
            for (w, h, l, n, novia) in [(20usize, 20usize, 2usize, 4usize, 2usize), (20, 20, 2, 4, 3), (20, 20, 2, 4, 4), (40, 30, 2, 8, 3)] {
                let mut p = parallel(w, h, l, n);
                p.via_stride(novia);
                println!("case {w}x{h}x{l} n{n} novia {novia}");
                for enc in [Enc::DegreeSmt, Enc::LevelInt] {
                    let e0 = solve(&p, &SolveCfg { rlimit: 1, seed: 1, enc });
                    println!("encode-only {enc:?} rlimit {} wall {:.2}", e0.rlimit_used, e0.wall_s);
                    let o = solve(&p, &SolveCfg { rlimit: 20_000_000, seed: 1, enc });
                    println!("parallel {enc:?} {w}x{h}x{l} n{n}: {:?} first {} rlimit {} wall {:.2} checks {} vias {} cells {}", o.status, o.first_rlimit, o.rlimit_used, o.wall_s, o.checks, o.vias, o.cells);
                }
            }
        }

        /// Stage statistics on a board: `Z3W_MODEL=b.json Z3W_BUDGET=4e7 cargo test --release --features smt stage_stats -- --ignored --nocapture`
        #[test]
        #[ignore]
        fn stage_stats() {
            let Ok(path) = std::env::var("Z3W_MODEL") else { return };
            let budget: f64 = std::env::var("Z3W_BUDGET").ok().and_then(|v| v.parse().ok()).unwrap_or(4e7);
            let b = Board::load(std::path::Path::new(&path)).unwrap();
            let ctx = Ctx::new(crate::config::Config::default(), 0, crate::zoo::Budget::new(budget as u64, None));
            let t0 = std::time::Instant::now();
            let mut zw = Z3Window::default();
            if let Some(v) = std::env::var("Z3W_RL").ok().and_then(|v| v.parse::<f64>().ok()) {
                zw.rlimit = v as u64;
            }
            if let Some(v) = std::env::var("Z3W_EFF").ok().and_then(|v| v.parse::<usize>().ok()) {
                zw.max_effort = v;
            }
            if let Some(v) = std::env::var("Z3W_ENC").ok() {
                zw.enc = match v.as_str() { "level" => Enc::LevelInt, "sat" => Enc::Degree, _ => Enc::DegreeSmt };
            }
            let (out, st) = zw.run_stats(&b, &ctx).unwrap();
            let (a, z) = (score::fast(&b, &ctx), score::fast(&out, &ctx));
            println!("stats {}", serde_json::to_string(&st).unwrap());
            println!("unrouted {} -> {}, vias {} -> {}, used {} of {}, wall {:.1} s", a.unrouted, z.unrouted, a.vias, z.vias, ctx.budget.used(), budget, t0.elapsed().as_secs_f64());
        }

        /// Scaling table: `cargo test --release --features smt scaling -- --ignored --nocapture`
        #[test]
        #[ignore]
        fn scaling() {
            println!("enc w h l nets cells effort status first_rlimit rlimit wall_s checks vias cells_used");
            for enc in [Enc::Degree, Enc::LevelBv, Enc::DegreeSmt, Enc::LevelInt] {
                for &(w, h, l, n) in &[(10, 10, 2, 2), (20, 12, 2, 3), (20, 20, 2, 4), (30, 20, 4, 4), (30, 30, 4, 6), (40, 30, 4, 8), (50, 40, 4, 10)] {
                    let p = channel(w, h, l, n, 11);
                    let o = solve(&p, &SolveCfg { rlimit: 20_000_000, seed: 1, enc });
                    println!("{enc:?} {w} {h} {l} {n} {} {} {:?} {} {} {:.3} {} {} {}", p.cells(), p.effort(), o.status, o.first_rlimit, o.rlimit_used, o.wall_s, o.checks, o.vias, o.cells);
                }
            }
        }
    }
}
