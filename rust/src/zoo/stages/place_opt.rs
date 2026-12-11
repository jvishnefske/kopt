//! `place-opt`: placement optimisation before routing (a `Pre` stage; `kopt place`, `kopt route --place`; options
//! in `[place]`, `[loops]`, `[perimeter]`).
//!
//! Moves (and with `[place] rotate` turns by 90 degree steps) the movable footprints to lower a cost, exactly
//! legal at every step. Who moves, the cost model and the legality check are `crate::placement`'s (shared with
//! `rubber-band-parts`); the legality is `spread-place`'s plus containment in the detected board perimeter.
//!
//! **Cost.** `wirelength_weight x HPWL` of the signal nets with 2 to `max_net_pads` pads, plus the critical
//! loops (`placement::loops`: connector protection, bypass capacitors, converter loops, declared loops; each
//! `weight x (length + area_weight x area)` plus keep-away terms), plus `spread-place`'s routing halo
//! (`max(0, halo_i + halo_j - gap)^2` per pair of parts that see each other).
//!
//! **1. Pre-optimisation with extra space** (`[place] extra_space`, default 1.5; 1 switches it off). The board is
//! virtually enlarged by that factor about its centre: every part keeps its size and its place moves out, so the
//! gaps between parts grow by the factor and nothing is jammed. In that space the movable parts sort themselves:
//! each one, heaviest cost share first, takes the best of its compass steps, its other orientations and the
//! places where one of its loop pads meets the pad it must be near (overlaps only cost the halo term here, and
//! parts may pass each other). The result, shrunk back, is a target place for every part.
//!
//! **2. Legalise and compact.** On the real board each part goes to its target, or to the nearest place around it
//! (rings of half steps, then back along the line to where it was) that is exactly legal and lowers the real
//! cost; a part that finds none stays. Passes repeat while parts move (a part may have to wait for its
//! neighbour).
//!
//! **3. Refine.** Greedy descent on the real board as `spread-place`: compass steps at `step`, `step / 2`,
//! `step / 4`, the other orientations, and slides toward the pads of its loops; the candidates that lower the
//! cost are tried best first and the first legal one is kept.
//!
//! Every accepted move lowers the real cost, so the result is never worse in cost; a part never ends further than
//! `max_move` from where it started. Deterministic: no randomness, no threads, ordered containers. **Never worse**
//! in connectivity as `spread-place`: when the fast scorer finds a net with more missing connections, the moved
//! parts of those nets go back to where they started (with any moved part that is not legal next to them), and
//! the board is scored again (at most 8 times), else the input is returned. When none of a worse net's parts
//! moved, a moved part of another net cut its zone fill: those parts are found by halving and go back.

use std::collections::BTreeSet;

use crate::geom::P;
use crate::model::Footprint;
use crate::obstacles::Item;
use crate::placement::{halo_pen, move_of, posed, posed_box, posed_points, reach, PlaceParams, Placed, Pose, World};
use crate::route::general::Edits;
use crate::rules::Rules;
use crate::zoo::registry::Registry;
use crate::zoo::stages::spread::{bx_gap, fp_box, Bx};
use crate::zoo::{cost_units, score, Board, Ctx, Kind, Stage};

/// Attempts of the never-worse loop (put the footprints of nets that got worse back, score again).
const ATTEMPTS: usize = 8;
/// Best candidates of a part whose legality is checked before giving up on it for the pass.
pub(crate) const TRIES: usize = 64;
pub(crate) const DIRS: [P; 8] = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1.0, 1.0), (-1.0, 0.0), (-1.0, -1.0), (0.0, -1.0), (1.0, -1.0)];

/// The `place-opt` stage. `leave`: millimetres of `[place] max_move` left to a later `rubber-band-parts` of the
/// same run (so both together stay within `max_move`).
pub struct PlaceOpt {
    pub name: String,
    pub leave: f64,
}

impl Default for PlaceOpt {
    fn default() -> Self {
        PlaceOpt { name: "place-opt".into(), leave: 0.0 }
    }
}

pub fn register(r: &mut Registry) {
    r.stage(PlaceOpt::default(), "pre: placement optimisation (extra-space pre-optimisation, critical loops of connector protection / bypass capacitors / converters, weighted HPWL, routing halo; exact courtyard / clearance / perimeter checks), never worse");
}

impl Stage for PlaceOpt {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Pre
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let mut p = PlaceParams::new(&ctx.cfg)?;
        p.max_move = (p.max_move - self.leave).max(0.0);
        place(b, ctx, &p, &self.name)
    }
}

struct Eng<'a> {
    ctx: &'a Ctx,
    p: &'a PlaceParams,
    rules: &'a Rules,
    w: World,
    cur: Vec<Footprint>,
    items: Vec<Vec<Item>>,
    bx: Vec<Bx>,
    pts: Vec<Vec<P>>,
    pose: Vec<Pose>,
    tryable: Vec<bool>,
    reserve: u64,
    accepted: [usize; 3],
}

/// The loop pads of footprint `i` and where each should be: (index into its points, the neighbouring loop node's
/// position). Sorted, without repeats.
pub(crate) fn anchors(w: &World, i: usize, pts: &[Vec<P>]) -> Vec<(usize, P)> {
    let mut out: Vec<(usize, P)> = vec![];
    let n_pts = pts[i].len();
    for &li in &w.cost.fp_loops[i] {
        let l = &w.cost.loops[li];
        let n = l.nodes.len();
        for (k, node) in l.nodes.iter().enumerate() {
            if node.fp != i {
                continue;
            }
            let mut nb = vec![];
            if k > 0 {
                nb.push(k - 1);
            } else if l.closed && n >= 3 {
                nb.push(n - 1);
            }
            if k + 1 < n {
                nb.push(k + 1);
            } else if l.closed && n >= 3 {
                nb.push(0);
            }
            for j in nb {
                let o = &l.nodes[j];
                if o.fp != i {
                    let q = pts[o.fp][o.pad.unwrap_or(pts[o.fp].len() - 1)];
                    out.push((node.pad.unwrap_or(n_pts - 1), q));
                }
            }
        }
    }
    out.sort_by(|a, b| a.0.cmp(&b.0).then(a.1 .0.total_cmp(&b.1 .0)).then(a.1 .1.total_cmp(&b.1 .1)));
    out.dedup();
    out
}

/// The displacements that put a loop pad of `f0` (turned by `k`) on its anchor, then the one that puts the pads
/// nearest to all their anchors (the mean).
pub(crate) fn anchor_moves(f0: &Footprint, k: u8, anchors: &[(usize, P)]) -> Vec<P> {
    if anchors.is_empty() {
        return vec![];
    }
    let p0 = posed_points(f0, Pose { d: (0.0, 0.0), k });
    let mut v: Vec<P> = anchors.iter().map(|&(pi, q)| (q.0 - p0[pi].0, q.1 - p0[pi].1)).collect();
    let n = v.len() as f64;
    let mean = (v.iter().map(|d| d.0).sum::<f64>() / n, v.iter().map(|d| d.1).sum::<f64>() / n);
    v.push(mean);
    v
}

/// `d` pulled back onto the circle of radius `r` when it is outside.
pub(crate) fn clip(d: P, r: f64) -> P {
    let l = d.0.hypot(d.1);
    if l > r && l > 0.0 {
        (d.0 * r / l, d.1 * r / l)
    } else {
        d
    }
}

impl<'a> Eng<'a> {
    fn live(&self) -> bool {
        !self.ctx.budget.exhausted() && self.ctx.budget.remaining() > self.reserve
    }

    fn n(&self) -> usize {
        self.cur.len()
    }

    fn pen(&self, i: usize, b: Bx) -> f64 {
        halo_pen(i, b, &self.bx, &self.w.side_b, &self.w.drill, &self.w.halo)
    }

    /// The full real cost: nets and loops, and the halo of every pair once.
    fn full_cost(&self) -> f64 {
        self.w.cost.total(&self.pts) + (0..self.n()).filter(|&i| self.bx[i][0].is_finite()).map(|i| self.pen(i, self.bx[i])).sum::<f64>() / 2.0
    }

    /// The pose a part may take for a wanted one (edge parts slide; `max_move` holds), or None.
    fn allowed(&self, i: usize, pose: Pose) -> Option<Pose> {
        let pose = self.w.edge_move(i, Pose { d: pose.d, k: pose.k % 4 })?;
        (pose.dist() <= reach(self.p.max_move) + 1e-9 && pose != self.pose[i]).then_some(pose)
    }

    /// Cost change of footprint `i` going to `pose` (nets, loops, halo).
    fn delta(&self, i: usize, pose: Pose) -> f64 {
        self.ctx.budget.spend(1 + (self.n() / 8) as u64 + 4 * self.w.cost.fp_nets[i].len() as u64 + 8 * self.w.cost.fp_loops[i].len() as u64);
        let f0 = &self.w.f0[i];
        let cand = posed_points(f0, pose);
        self.w.cost.delta(i, &self.pts, &cand) + self.pen(i, posed_box(f0, self.w.box0[i], pose)) - self.pen(i, self.bx[i])
    }

    /// Put footprint `i` at `pose` when that is exactly legal.
    fn accept(&mut self, i: usize, pose: Pose) -> bool {
        let f = posed(&self.w.f0[i], pose, &self.w.cu);
        let its = self.w.items_of(&f);
        let (ok, work) = self.w.legal(i, &f, &its, &Placed { cur: &self.cur, items: &self.items, bx: &self.bx }, self.rules);
        self.ctx.budget.spend(work);
        if ok {
            self.put(i, f, its, pose);
        }
        ok
    }

    fn put(&mut self, i: usize, f: Footprint, its: Vec<Item>, pose: Pose) {
        self.bx[i] = fp_box(&f, &self.w.cu);
        self.pts[i] = f.pads.iter().map(|p| (p.x, p.y)).chain(std::iter::once((f.x, f.y))).collect();
        self.items[i] = its;
        self.cur[i] = f;
        self.pose[i] = pose;
    }

    /// Put the footprints `hold` back where they started, and with them every moved footprint that is not legal
    /// next to one put back (its start is legal there: the input was). They are held from then on. Returns how
    /// many went back.
    fn revert(&mut self, hold: &BTreeSet<usize>) -> usize {
        let mut back: Vec<usize> = hold.iter().copied().collect();
        let mut n = 0;
        while !back.is_empty() {
            for &i in &back {
                self.tryable[i] = false;
                if !self.pose[i].is_start() {
                    let f = self.w.f0[i].clone();
                    let its = self.w.items_of(&f);
                    self.put(i, f, its, Pose::default());
                    n += 1;
                }
            }
            back.clear();
            for j in 0..self.n() {
                if !self.pose[j].is_start() {
                    let (ok, work) = self.w.legal(j, &self.cur[j], &self.items[j], &Placed { cur: &self.cur, items: &self.items, bx: &self.bx }, self.rules);
                    self.ctx.budget.spend(work);
                    if !ok {
                        back.push(j);
                    }
                }
            }
        }
        n
    }

    /// The best of `cands` for footprint `i`: those that lower the cost, best first; the first legal one is kept.
    fn take_best(&mut self, i: usize, cands: Vec<Pose>, phase: usize) -> bool {
        let mut scored: Vec<(f64, usize, Pose)> = vec![];
        for (ci, c) in cands.into_iter().enumerate() {
            if !self.live() {
                return false;
            }
            let Some(pose) = self.allowed(i, c) else { continue };
            let x = self.delta(i, pose);
            if x < -1e-9 {
                scored.push((x, ci, pose));
            }
        }
        scored.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        for (_, _, pose) in scored.into_iter().take(TRIES) {
            if !self.live() {
                return false;
            }
            if self.accept(i, pose) {
                self.accepted[phase] += 1;
                return true;
            }
        }
        false
    }

    /// The tryable footprints, heaviest cost share (nets, loops, halo) first; ties by reference, then index.
    fn order(&self) -> Vec<usize> {
        let mut v: Vec<(f64, usize)> = (0..self.n()).filter(|&i| self.tryable[i]).map(|i| (self.w.cost.share(i, &self.pts) + self.pen(i, self.bx[i]), i)).collect();
        v.sort_by(|a, b| b.0.total_cmp(&a.0).then_with(|| self.w.f0[a.1].reference.cmp(&self.w.f0[b.1].reference)).then(a.1.cmp(&b.1)));
        v.into_iter().map(|x| x.1).collect()
    }

    fn rots(&self, i: usize) -> Vec<u8> {
        let k = self.pose[i].k;
        if self.p.rotate && !self.w.edge.contains_key(&i) {
            vec![k, (k + 1) % 4, (k + 2) % 4, (k + 3) % 4]
        } else {
            vec![k]
        }
    }

    /// Phase 1 (module doc): targets from the virtually enlarged board. Returns a pose per footprint.
    fn global(&mut self) -> Vec<Pose> {
        let s = self.p.extra_space;
        let n = self.n();
        let ob = self.w.per.bbox();
        let c = ((ob[0] + ob[2]) / 2.0, (ob[1] + ob[3]) / 2.0);
        let sc = |q: P| (c.0 + s * (q.0 - c.0), c.1 + s * (q.1 - c.1));
        let vbox = [sc((ob[0], ob[1])).0, sc((ob[0], ob[1])).1, sc((ob[2], ob[3])).0, sc((ob[2], ob[3])).1];
        let free: Vec<bool> = (0..n).map(|i| self.tryable[i] && !self.w.edge.contains_key(&i)).collect();
        // a free part is rigid and its origin moves out; a fixed one is scaled with the board
        let shift: Vec<P> = (0..n).map(|i| { let o = (self.w.f0[i].x, self.w.f0[i].y); let v = sc(o); (v.0 - o.0, v.1 - o.1) }).collect();
        let place = |i: usize, pose: Pose| -> (Vec<P>, Bx) {
            let f0 = &self.w.f0[i];
            let pts = posed_points(f0, pose).into_iter().map(|q| (q.0 + shift[i].0, q.1 + shift[i].1)).collect();
            let b = posed_box(f0, self.w.box0[i], pose);
            (pts, [b[0] + shift[i].0, b[1] + shift[i].1, b[2] + shift[i].0, b[3] + shift[i].1])
        };
        let mut vpose: Vec<Pose> = self.pose.clone();
        let mut vpts: Vec<Vec<P>> = vec![];
        let mut vbx: Vec<Bx> = vec![];
        for i in 0..n {
            if free[i] {
                let (p, b) = place(i, vpose[i]);
                vpts.push(p);
                vbx.push(b);
            } else {
                vpts.push(self.pts[i].iter().map(|&q| sc(q)).collect());
                let b = self.bx[i];
                vbx.push(if b[0].is_finite() { let (a, z) = (sc((b[0], b[1])), sc((b[2], b[3]))); [a.0, a.1, z.0, z.1] } else { b });
            }
        }
        let lim = s * reach(self.p.max_move);
        let step = self.p.step;
        let mut accepted = 0;
        for _ in 0..self.p.rounds.min(12) {
            let mut order: Vec<(f64, usize)> = (0..n).filter(|&i| free[i]).map(|i| (self.w.cost.share(i, &vpts), i)).collect();
            order.sort_by(|a, b| b.0.total_cmp(&a.0).then_with(|| self.w.f0[a.1].reference.cmp(&self.w.f0[b.1].reference)).then(a.1.cmp(&b.1)));
            let mut moved = 0;
            for (_, i) in order {
                if !self.live() {
                    self.accepted[0] += accepted;
                    return vpose.iter().map(|v| Pose { d: (v.d.0 / s, v.d.1 / s), k: v.k }).collect();
                }
                let cur = vpose[i];
                let rots: Vec<u8> = if self.p.rotate { vec![cur.k, (cur.k + 1) % 4, (cur.k + 2) % 4, (cur.k + 3) % 4] } else { vec![cur.k] };
                let mut cands: Vec<Pose> = vec![];
                for m in [4.0, 2.0, 1.0] {
                    cands.extend(DIRS.iter().map(|d| Pose { d: (cur.d.0 + d.0 * step * m, cur.d.1 + d.1 * step * m), k: cur.k }));
                }
                cands.extend(rots.iter().skip(1).map(|&k| Pose { d: cur.d, k }));
                let an = anchors(&self.w, i, &vpts);
                for &k in &rots {
                    // the anchors are in the enlarged space, the part's own points too (shifted)
                    for dv in anchor_moves(&self.w.f0[i], k, &an) {
                        let full = (dv.0 - shift[i].0, dv.1 - shift[i].1);
                        for t in [1.0, 0.75, 0.5] {
                            cands.push(Pose { d: (cur.d.0 + t * (full.0 - cur.d.0), cur.d.1 + t * (full.1 - cur.d.1)), k });
                        }
                    }
                }
                let pen_now = halo_pen(i, vbx[i], &vbx, &self.w.side_b, &self.w.drill, &self.w.halo);
                let mut best: Option<(f64, Pose, Vec<P>, Bx)> = None;
                for cnd in cands {
                    let pose = Pose { d: clip(cnd.d, lim), k: cnd.k };
                    if pose == cur {
                        continue;
                    }
                    let (pts, b) = place(i, pose);
                    if b[0] < vbox[0] || b[1] < vbox[1] || b[2] > vbox[2] || b[3] > vbox[3] {
                        continue;
                    }
                    self.ctx.budget.spend(1 + (n / 8) as u64 + 4 * self.w.cost.fp_nets[i].len() as u64 + 8 * self.w.cost.fp_loops[i].len() as u64);
                    let x = self.w.cost.delta(i, &vpts, &pts) + halo_pen(i, b, &vbx, &self.w.side_b, &self.w.drill, &self.w.halo) - pen_now;
                    if x < -1e-9 && best.as_ref().map(|bst| x < bst.0 - 1e-12).unwrap_or(true) {
                        best = Some((x, pose, pts, b));
                    }
                }
                if let Some((_, pose, pts, b)) = best {
                    vpose[i] = pose;
                    vpts[i] = pts;
                    vbx[i] = b;
                    moved += 1;
                }
            }
            accepted += moved;
            if moved == 0 {
                break;
            }
        }
        self.accepted[0] += accepted;
        vpose.iter().map(|v| Pose { d: (v.d.0 / s, v.d.1 / s), k: v.k }).collect()
    }

    /// Phase 2 (module doc): each part to its target or the nearest legal, cost-lowering place around it.
    fn legalize(&mut self, target: &[Pose]) {
        let half = self.p.step / 2.0;
        for _ in 0..3 {
            let mut moved = 0;
            for i in self.order() {
                if !self.live() {
                    return;
                }
                let t = Pose { d: clip(target[i].d, reach(self.p.max_move)), k: target[i].k };
                if t == self.pose[i] {
                    continue;
                }
                let mut cands = vec![t];
                for r in 1..=6 {
                    cands.extend(DIRS.iter().map(|d| Pose { d: (t.d.0 + d.0 * half * f64::from(r), t.d.1 + d.1 * half * f64::from(r)), k: t.k }));
                }
                let from = self.pose[i].d;
                cands.extend([0.75, 0.5, 0.25].map(|f| Pose { d: (from.0 + f * (t.d.0 - from.0), from.1 + f * (t.d.1 - from.1)), k: t.k }));
                if self.take_best_ordered(i, cands) {
                    moved += 1;
                }
            }
            if moved == 0 {
                break;
            }
        }
    }

    /// As `take_best`, but in the order given (nearest to the target first): the first candidate that lowers the
    /// cost and is legal.
    fn take_best_ordered(&mut self, i: usize, cands: Vec<Pose>) -> bool {
        let mut tries = 0;
        for c in cands {
            if !self.live() || tries >= TRIES {
                return false;
            }
            let Some(pose) = self.allowed(i, c) else { continue };
            if self.delta(i, pose) < -1e-9 {
                tries += 1;
                if self.accept(i, pose) {
                    self.accepted[1] += 1;
                    return true;
                }
            }
        }
        false
    }

    /// Phase 3 (module doc): one refinement pass. Returns the number of accepted moves.
    fn refine_pass(&mut self) -> usize {
        let mut n_acc = 0;
        for i in self.order() {
            if !self.live() {
                break;
            }
            let cur = self.pose[i];
            let rots = self.rots(i);
            let mut cands: Vec<Pose> = vec![];
            let an = anchors(&self.w, i, &self.pts);
            for &k in &rots {
                for dv in anchor_moves(&self.w.f0[i], k, &an) {
                    for t in [1.0, 0.85, 0.7, 0.5, 0.25] {
                        cands.push(Pose { d: clip((cur.d.0 + t * (dv.0 - cur.d.0), cur.d.1 + t * (dv.1 - cur.d.1)), reach(self.p.max_move)), k });
                    }
                }
            }
            for m in [1.0, 0.5, 0.25] {
                cands.extend(DIRS.iter().map(|d| Pose { d: (cur.d.0 + d.0 * self.p.step * m, cur.d.1 + d.1 * self.p.step * m), k: cur.k }));
            }
            cands.extend(rots.iter().skip(1).map(|&k| Pose { d: cur.d, k }));
            if self.take_best(i, cands, 2) {
                n_acc += 1;
            }
        }
        n_acc
    }
}

/// The search state at the input placement: every movable footprint that is legal where it is may be tried.
fn engine<'a>(m: &crate::model::Model, ctx: &'a Ctx, p: &'a PlaceParams, rules: &'a Rules, reserve: u64, w: World) -> Eng<'a> {
    let n = m.footprints.len();
    let cur = w.f0.clone();
    let items: Vec<Vec<Item>> = cur.iter().map(|f| w.items_of(f)).collect();
    let bx = w.box0.clone();
    let pts = crate::placement::model_points(m);
    let tryable: Vec<bool> = w.mov.clone();
    let mut e = Eng { ctx, p, rules, w, cur, items, bx, pts, pose: vec![Pose::default(); n], tryable, reserve, accepted: [0; 3] };
    // a footprint moves only from a legal place
    for i in 0..n {
        if e.tryable[i] {
            let (ok, work) = e.w.legal(i, &e.cur[i], &e.items[i], &Placed { cur: &e.cur, items: &e.items, bx: &e.bx }, rules);
            ctx.budget.spend(work);
            e.tryable[i] = ok;
        }
    }
    e
}

/// The search from the input, and its never-worse loop (module doc): the board to return.
fn search(b: &Board, ctx: &Ctx, p: &PlaceParams, rules: &Rules, reserve: u64, name: &str) -> anyhow::Result<Board> {
    let m = b.model();
    let w = World::new(m, rules, &ctx.cfg, p, &|_| false, &|_| false)?;
    ctx.budget.spend(cost_units(b));
    let n = m.footprints.len();
    let none = |why: &str, w: &World| {
        ctx.event(name, "place", serde_json::json!({"why": why, "perimeter": w.per.source, "outline_closed": w.per.closed(), "loops": w.detected.loops.len(), "moved": 0}));
        Ok(b.clone())
    };
    if !w.per.closed() {
        return none("the board outline is open or missing", &w);
    }
    if !w.mov.iter().any(|&x| x) {
        return none("no movable footprint", &w);
    }
    let mut e = engine(m, ctx, p, rules, reserve, w);
    let tryable = e.tryable.iter().filter(|&&x| x).count();
    let (c0, wl0, lc0) = (e.full_cost(), e.w.cost.wirelength(&e.pts), e.w.cost.loops_cost(&e.pts));
    if p.extra_space > 1.0 + 1e-9 && e.live() {
        let target = e.global();
        e.legalize(&target);
    }
    for _ in 0..p.rounds {
        if !e.live() || e.refine_pass() == 0 {
            break;
        }
    }
    let s_in = score::fast(b, ctx);
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0 + 0.0;
    let mut reverted = 0;
    for attempt in 0..ATTEMPTS {
        let (c1, wl1, lc1) = (e.full_cost(), e.w.cost.wirelength(&e.pts), e.w.cost.loops_cost(&e.pts));
        // (after a revert the remaining moves were not chosen for the layout they are left in: the cost is checked)
        let moves: Vec<(usize, Pose)> = if c1 <= c0 + 1e-9 { (0..n).filter(|&i| !e.pose[i].is_start()).map(|i| (i, e.pose[i])).collect() } else { vec![] };
        let mut kv = serde_json::json!({
            "attempt": attempt, "reverted": reverted,
            "movable": e.w.mov.iter().filter(|&&x| x).count(), "tryable": tryable, "moved": moves.len(), "rotated": moves.iter().filter(|m| !m.1.k.is_multiple_of(4)).count(),
            "total_mm": r3(moves.iter().map(|m| m.1.dist()).sum::<f64>()), "max_mm": r3(moves.iter().map(|m| m.1.dist()).fold(0.0, f64::max)),
            "cost": [r3(c0), r3(c1)], "wirelength_mm": [r3(wl0), r3(wl1)], "loops_cost": [r3(lc0), r3(lc1)], "loops": e.w.cost.loops.len(), "loops_board": e.w.detected.loops.len(),
            "accepted": {"extra_space": e.accepted[0], "legalize": e.accepted[1], "refine": e.accepted[2]},
            "perimeter": e.w.per.source, "edge_parts": e.w.edge.len(), "extra_space": p.extra_space, "max_move": p.max_move,
        });
        if moves.is_empty() {
            ctx.event(name, "place", kv);
            return Ok(b.clone());
        }
        let out = b.try_apply(&edits_of(&m.footprints, &moves))?;
        let s_out = score::fast(&out, ctx);
        let worse: BTreeSet<&String> = s_out.per_net.iter().filter(|(n, u)| **u > s_in.per_net.get(*n).copied().unwrap_or(0)).map(|(n, _)| n).collect();
        kv["worse_nets"] = serde_json::json!(worse.len());
        kv["worse"] = serde_json::json!(worse.iter().take(8).map(|n| format!("{n}: {} -> {}", s_in.per_net.get(*n).copied().unwrap_or(0), s_out.per_net[*n])).collect::<Vec<_>>());
        ctx.event(name, "place", kv);
        if worse.is_empty() && s_out.unrouted <= s_in.unrouted {
            return Ok(out);
        }
        // the moved parts of the worse nets go back
        let mut hold: BTreeSet<usize> = moves.iter().map(|x| x.0).filter(|&i| m.footprints[i].pads.iter().any(|pd| worse.contains(&pd.net))).collect();
        if hold.is_empty() {
            // none of them moved: a moved part of another net cut that net's zone fill (the scorer refills around
            // changed copper). Among the moved parts that are, or were, over such a zone, find the ones that do it.
            let over = over_zones(m, &worse, &moves);
            let cands: Vec<(usize, Pose)> = moves.iter().copied().filter(|x| over.contains(&x.0)).collect();
            hold.extend(culprits(b, ctx, &s_in, &worse, cands, reserve)?);
        }
        if hold.is_empty() || ctx.budget.remaining() <= reserve + cost_units(b) {
            break;
        }
        reverted += e.revert(&hold);
    }
    Ok(b.clone())
}

fn edits_of(f0: &[Footprint], mv: &[(usize, Pose)]) -> Edits {
    Edits { engine: "place-opt".into(), rip_mode: "none".into(), moves: mv.iter().map(|&(i, pose)| move_of(&f0[i], pose)).collect(), ..Default::default() }
}

/// The moved footprints that are, or were, over a zone outline (its bounding box) of one of `nets`.
pub(crate) fn over_zones(m: &crate::model::Model, nets: &BTreeSet<&String>, moves: &[(usize, Pose)]) -> Vec<usize> {
    let cu = m.layer_names();
    let grow = |b: Bx, q: &P| [b[0].min(q.0), b[1].min(q.1), b[2].max(q.0), b[3].max(q.1)];
    let zones: Vec<Bx> = m.zones.iter().filter(|z| nets.contains(&z.net)).flat_map(|z| &z.outline).filter(|h| !h.outer.is_empty()).map(|h| h.outer.iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], grow)).collect();
    moves.iter().filter(|&&(i, pose)| {
        let f0 = &m.footprints[i];
        let boxes = [fp_box(f0, &cu), fp_box(&posed(f0, pose, &cu), &cu)];
        zones.iter().any(|z| boxes.iter().any(|b| bx_gap(*b, *z) <= 0.0))
    }).map(|x| x.0).collect()
}

/// Among the moves `cands`, which together make a net of `nets` worse, a small set that does so alone: delta
/// debugging (ddmin) with the fast scorer. The set is cut into chunks; a chunk that is bad alone replaces the set,
/// else a chunk whose removal leaves the rest bad is dropped, else the chunks are halved; it ends when no single
/// move can be dropped or the budget is down to the reserve. The boards scored here are only diagnosed, never
/// returned.
fn culprits(b: &Board, ctx: &Ctx, s_in: &score::Score, nets: &BTreeSet<&String>, cands: Vec<(usize, Pose)>, reserve: u64) -> anyhow::Result<Vec<usize>> {
    let m = b.model();
    let bad = |sub: &[(usize, Pose)]| -> anyhow::Result<bool> {
        ctx.budget.spend(2 * cost_units(b));
        let s = score::fast(&b.try_apply(&edits_of(&m.footprints, sub))?, ctx);
        Ok(nets.iter().any(|n| s.per_net.get(*n).copied().unwrap_or(0) > s_in.per_net.get(*n).copied().unwrap_or(0)))
    };
    let mut set = cands;
    let mut parts = 2;
    'outer: while set.len() > 1 {
        let size = set.len().div_ceil(parts);
        let chunks: Vec<Vec<(usize, Pose)>> = set.chunks(size).map(|c| c.to_vec()).collect();
        for c in &chunks {
            if ctx.budget.remaining() <= reserve + 4 * cost_units(b) {
                break 'outer;
            }
            if bad(c)? {
                set = c.clone();
                parts = 2;
                continue 'outer;
            }
        }
        if chunks.len() > 2 {
            for k in 0..chunks.len() {
                if ctx.budget.remaining() <= reserve + 4 * cost_units(b) {
                    break 'outer;
                }
                let rest: Vec<(usize, Pose)> = chunks.iter().enumerate().filter(|x| x.0 != k).flat_map(|x| x.1.iter().copied()).collect();
                if bad(&rest)? {
                    set = rest;
                    parts = (parts - 1).max(2);
                    continue 'outer;
                }
            }
        }
        if size == 1 {
            break;
        }
        parts = (parts * 2).min(set.len());
    }
    Ok(set.into_iter().map(|x| x.0).collect())
}

/// The placement optimisation of `b` (module doc).
pub fn place(b: &Board, ctx: &Ctx, p: &PlaceParams, name: &str) -> anyhow::Result<Board> {
    let m = b.model();
    if m.footprints.is_empty() || p.max_move <= 0.0 {
        return Ok(b.clone());
    }
    // the two fast scores of the never-worse check and the obstacle build per attempt
    let reserve = 4 * cost_units(b) + 1000;
    if ctx.budget.remaining() <= reserve + cost_units(b) {
        return Ok(b.clone());
    }
    let rules = ctx.rules(b);
    search(b, ctx, p, &rules, reserve, name)
}

// ------------------------------------------------------------------------------------------------ tests

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::config::Config;
    use crate::model::Model;
    use crate::obstacles::pad_items;
    use crate::place::courtyards_overlap;
    use crate::placement::loops::tests::{board, buck_board, multi, protection_board, two};
    use crate::placement::loops::{self, LoopParams};
    use crate::zoo::stages::spread::courtyard_rings;
    use crate::zoo::{fixtures, Budget, MemSink};
    use serde_json::json;
    use std::sync::Arc;

    pub fn cfg(text: &str) -> Config {
        let mut c = Config::parse(text).unwrap();
        c.validate().unwrap();
        c
    }

    pub fn run_with(m: Model, c: Config, seed: u64) -> (Board, Board, Vec<serde_json::Value>) {
        let b = Board::new(m);
        let sink = Arc::new(MemSink::default());
        let mut ctx = Ctx::new(c, seed, Budget::new(200_000_000, None));
        ctx.log = sink.clone();
        let out = PlaceOpt::default().run(&b, &ctx).unwrap();
        let ev = sink.0.lock().unwrap().clone();
        (b, out, ev)
    }

    /// The independent check of a placed board (not the engine's code path): every pair of footprints on a side
    /// has disjoint courtyards, pads of different footprints and nets keep the net-class clearance, every
    /// courtyard corner and pad is inside the rectangular outline (pads by the copper-to-edge distance).
    pub fn assert_placement_legal(m: &Model) {
        let rules = Rules::new(m, &Config::default());
        let cu = m.layer_names();
        let items: Vec<Vec<Item>> = m.footprints.iter().map(|f| f.pads.iter().flat_map(|p| pad_items(f, p, &cu)).collect()).collect();
        for i in 0..m.footprints.len() {
            for j in i + 1..m.footprints.len() {
                let (a, b) = (&m.footprints[i], &m.footprints[j]);
                if a.side == b.side {
                    assert!(!courtyards_overlap(&courtyard_rings(a), &courtyard_rings(b)), "courtyards {} {}", a.reference, b.reference);
                }
                for x in &items[i] {
                    for y in &items[j] {
                        if x.layer.is_some() && x.layer == y.layer && (x.net.is_empty() || x.net != y.net) {
                            let d = x.shape.distance(&y.shape) - x.r - y.r;
                            assert!(d >= rules.clr(&x.net, &y.net) - 1e-6, "pads {}.{:?} {}.{:?}: {d}", a.reference, x.tag, b.reference, y.tag);
                        }
                    }
                }
            }
        }
        let ob = m.outline_bbox;
        for (f, its) in m.footprints.iter().zip(&items) {
            for q in courtyard_rings(f).iter().flatten() {
                assert!(q.0 >= ob[0] - 1e-6 && q.1 >= ob[1] - 1e-6 && q.0 <= ob[2] + 1e-6 && q.1 <= ob[3] + 1e-6, "courtyard of {} outside", f.reference);
            }
            for it in its {
                let (x0, y0, x1, y1) = it.shape.bbox();
                assert!(x0 - it.r >= ob[0] + 0.3 - 1e-6 && y0 - it.r >= ob[1] + 0.3 - 1e-6 && x1 + it.r <= ob[2] - 0.3 + 1e-6 && y1 + it.r <= ob[3] - 0.3 + 1e-6, "edge {}", f.reference);
            }
        }
    }

    pub fn by_ref<'m>(m: &'m Model, r: &str) -> &'m Footprint {
        m.footprints.iter().find(|f| f.reference == r).unwrap()
    }

    fn moved(a: &Model, b: &Model) -> Vec<String> {
        a.footprints.iter().zip(&b.footprints).filter(|(x, y)| (x.x, x.y, x.rot) != (y.x, y.y, y.rot)).map(|(x, _)| x.reference.clone()).collect()
    }

    /// total length (mm) of the loops of `class` detected on `on`, measured on `at`
    fn loops_len(on: &Model, at: &Model, class: &str) -> f64 {
        let p = LoopParams::new(&Config::default()).unwrap();
        let d = loops::detect(on, &p).unwrap();
        loops::report(&d, at, &p)["classes"][class]["total_length_mm"].as_f64().unwrap_or(0.0)
    }

    #[test]
    fn bypass_caps_and_converter_parts_go_to_their_pins() {
        let m = buck_board(false);
        let (b, out, ev) = run_with(m, cfg("[place]\nmax_move = 40\n"), 0);
        assert_ne!(out.hash(), b.hash());
        assert_placement_legal(out.model());
        let (m0, m1) = (b.model(), out.model());
        for class in ["bypass", "converter"] {
            let (l0, l1) = (loops_len(m0, m0, class), loops_len(m0, m1, class));
            assert!(l1 < 0.5 * l0, "{class}: {l0} -> {l1} mm");
        }
        // only C, R, L, D moved (the default movable pattern): the ICs are where they were
        let mv = moved(m0, m1);
        assert!(mv.iter().all(|r| !r.starts_with('U')) && mv.contains(&"C11".to_string()) && mv.contains(&"D8".to_string()), "{mv:?}");
        // C11 sits at its pin now (it started 9 mm away)
        let d = |m: &Model| crate::geom::dist((by_ref(m, "C11").pads[0].x, by_ref(m, "C11").pads[0].y), (by_ref(m, "U1").pads[2].x, by_ref(m, "U1").pads[2].y));
        assert!(d(m0) > 8.0 && d(m1) < 2.5, "{} -> {}", d(m0), d(m1));
        // translations only by default, and the event says what happened
        assert!(m0.footprints.iter().zip(&m1.footprints).all(|(x, y)| x.rot == y.rot && x.side == y.side));
        let kv = &ev.last().unwrap()["kv"];
        assert!(kv["cost"][1].as_f64().unwrap() < 0.6 * kv["cost"][0].as_f64().unwrap(), "{kv}");
        assert!(kv["moved"].as_u64().unwrap() >= 8 && kv["worse_nets"] == json!(0) && kv["loops_board"] == json!(10), "{kv}");
        assert!(kv["accepted"]["extra_space"].as_u64().unwrap() > 0 && kv["accepted"]["legalize"].as_u64().unwrap() > 0, "{kv}");
    }

    #[test]
    fn protection_parts_go_to_the_connector() {
        let m = protection_board();
        let (b, out, _) = run_with(m, cfg("[place]\nmax_move = 60\nmovable = '(D|R|FB|U5).*'\n"), 0);
        assert_placement_legal(out.model());
        let (l0, l1) = (loops_len(b.model(), b.model(), "connector"), loops_len(b.model(), out.model(), "connector"));
        assert!(l1 < 0.4 * l0, "connector protection: {l0} -> {l1} mm");
        // the ESD array is in front of the MCU, and the plain diode D9 has no reason to go anywhere far
        let p = LoopParams::new(&Config::default()).unwrap();
        let d = loops::detect(b.model(), &p).unwrap();
        let rep = loops::report(&d, out.model(), &p);
        assert!(rep["loops"].as_array().unwrap().iter().all(|l| l["order_ok"] != json!(false)), "{}", loops::table(&rep, None));
        assert!(!moved(b.model(), out.model()).contains(&"J1".to_string()));
    }

    #[test]
    fn max_move_movable_freeze_and_locked_hold() {
        let mut m = buck_board(false);
        m.footprints.iter_mut().find(|f| f.reference == "C12").unwrap().locked = true;
        let (b, out, _) = run_with(m, cfg("[place]\nmax_move = 3.0\nfreeze = 'C11'\n[gate]\nmovable = 'C.*'\n"), 0);
        assert_placement_legal(out.model());
        let mv = moved(b.model(), out.model());
        assert!(!mv.is_empty() && mv.iter().all(|r| r.starts_with('C')), "[gate] movable is the default: {mv:?}");
        assert!(!mv.contains(&"C11".to_string()) && !mv.contains(&"C12".to_string()), "{mv:?}");
        for (f0, f1) in b.model().footprints.iter().zip(&out.model().footprints) {
            let d = (f1.x - f0.x).hypot(f1.y - f0.y);
            assert!(d <= 3.0 + 1e-6, "{} moved {d}", f0.reference);
        }
        // max_move 0: nothing moves; `leave` takes from max_move
        let (b, out, _) = run_with(buck_board(false), cfg("[place]\nmax_move = 0\n"), 0);
        assert_eq!(out.hex(), b.hex());
        let b = Board::new(buck_board(false));
        let ctx = Ctx::new(cfg("[place]\nmax_move = 1.0\n"), 0, Budget::new(50_000_000, None));
        let out = PlaceOpt { name: "place-opt".into(), leave: 1.0 }.run(&b, &ctx).unwrap();
        assert_eq!(out.hex(), b.hex());
        let out = PlaceOpt { name: "place-opt".into(), leave: 0.5 }.run(&b, &ctx).unwrap();
        assert!(b.model().footprints.iter().zip(&out.model().footprints).all(|(f0, f1)| (f1.x - f0.x).hypot(f1.y - f0.y) <= 0.5 + 1e-6));
        assert_ne!(out.hex(), b.hex());
    }

    #[test]
    fn rotation_only_when_asked_and_it_helps() {
        // a capacitor lying across its IC's two supply pins the wrong way round: only a half turn fixes it
        let fps = vec![multi("U1", "MCU", 20.0, 20.0, &[("1", "+3V3", ""), ("2", "GND", "")]), two("C1", "100n", 20.5, 21.2, "GND", "+3V3")];
        let (b, out, _) = run_with(board(fps.clone()), cfg("[place]\nmax_move = 3\nextra_space = 1.0\n"), 0);
        assert!(by_ref(out.model(), "C1").rot == 0.0, "no rotation by default");
        let l_tr = loops_len(b.model(), out.model(), "bypass");
        let (b, out, ev) = run_with(board(fps), cfg("[place]\nmax_move = 3\nrotate = true\n"), 0);
        assert_placement_legal(out.model());
        let c1 = by_ref(out.model(), "C1");
        assert_eq!(c1.rot.abs(), 180.0, "{}", ev.last().unwrap()["kv"]);
        assert!(c1.pads[1].x < c1.pads[0].x, "the +3V3 pad is on the +3V3 pin's side now");
        let l_rot = loops_len(b.model(), out.model(), "bypass");
        assert!(l_rot < l_tr - 0.3 && l_rot < 4.6, "turned {l_rot} mm, translated only {l_tr} mm");
        assert_eq!(ev.last().unwrap()["kv"]["rotated"], json!(1));
        // the write-back carries the rotation
        let (ed, _) = crate::zoo::writeback::writeback(b.model(), out.model());
        assert_eq!((ed.moves.len(), ed.moves[0].rot.abs()), (1, 180.0));
    }

    #[test]
    fn extra_space_lets_parts_pass_each_other() {
        // two capacitors in each other's place between two ICs, courtyards touching: neither can step toward its
        // own IC on the real board without first crossing the other
        let fps = |()| {
            vec![
                multi("U1", "A", 10.0, 20.0, &[("1", "VA", ""), ("2", "GND", "")]),
                multi("U2", "B", 22.0, 20.0, &[("1", "VB", ""), ("2", "GND", "")]),
                two("C1", "100n", 19.0, 21.5, "VA", "GND"),
                two("C2", "100n", 13.5, 21.5, "VB", "GND"),
                two("R1", "0R", 16.25, 21.5, "X", "Y"),
                two("R2", "0R", 16.25, 20.4, "X2", "Y2"),
                two("R3", "0R", 16.25, 22.6, "X3", "Y3"),
            ]
        };
        let text = "[place]\nmax_move = 8\nfreeze = 'R.*'\n[loops]\npower = 'V[AB]'\n";
        let (b, out1, ev1) = run_with(board(fps(())), cfg(text), 0);
        let (_, out0, ev0) = run_with(board(fps(())), cfg(&text.replace("max_move = 8", "max_move = 8\nextra_space = 1.0")), 0);
        assert_placement_legal(out1.model());
        assert_placement_legal(out0.model());
        let len = |m: &Model| {
            let p = LoopParams::new(&cfg(text)).unwrap();
            loops::report(&loops::detect(b.model(), &p).unwrap(), m, &p)["classes"]["bypass"]["total_length_mm"].as_f64().unwrap()
        };
        let (l_in, l_pre, l_plain) = (len(b.model()), len(out1.model()), len(out0.model()));
        assert!(l_pre < 0.5 * l_in && l_plain < l_in, "{l_in} -> {l_pre} with extra space, {l_plain} without");
        // the pre-optimisation ran in the first run only, and its targets were legalised
        let (a1, a0) = (&ev1.last().unwrap()["kv"]["accepted"], &ev0.last().unwrap()["kv"]["accepted"]);
        assert!(a1["extra_space"].as_u64().unwrap() >= 2 && a1["legalize"].as_u64().unwrap() >= 2, "{a1}");
        assert_eq!((a0["extra_space"].as_u64(), a0["legalize"].as_u64()), (Some(0), Some(0)));
        // each capacitor crossed to its own IC
        assert!(by_ref(out1.model(), "C1").x < 16.0 && by_ref(out1.model(), "C2").x > 16.5);
    }

    #[test]
    fn perimeter_cutouts_edge_parts_and_open_outlines() {
        use crate::model::EdgeShape;
        let line = |a: (f64, f64), b: (f64, f64)| EdgeShape { kind: "line".into(), pts: vec![a, b], ..Default::default() };
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| vec![line((x0, y0), (x1, y0)), line((x1, y0), (x1, y1)), line((x1, y1), (x0, y1)), line((x0, y1), (x0, y0))];
        // a slot between the capacitor and its IC: the straight way crosses it
        let fps = vec![multi("U1", "MCU", 30.0, 30.0, &[("1", "+3V3", ""), ("2", "GND", "")]), two("C1", "100n", 30.5, 20.0, "+3V3", "GND"), two("J5", "conn", 40.0, 59.2, "S1", "S2"), two("R1", "1k", 60.0, 30.0, "S1", "S2")];
        let mut m = board(fps);
        m.edge_shapes = rect(0.0, 0.0, 80.0, 60.0);
        m.edge_shapes.extend(rect(20.0, 24.0, 40.0, 26.0));
        m.outline[0].holes = vec![vec![(20.0, 24.0), (40.0, 24.0), (40.0, 26.0), (20.0, 26.0)]];
        let c = cfg("[place]\nmax_move = 30\nmovable = '(C|R|J).*'\n");
        let (b, out, ev) = run_with(m.clone(), c.clone(), 0);
        let c1 = by_ref(out.model(), "C1");
        let ring = &courtyard_rings(c1)[0];
        let per = crate::placement::perimeter::Perimeter::detect(out.model(), 0.05);
        assert!(per.contains_ring(ring, 1e-6), "C1 ended on the slot: {ring:?}");
        assert!(ring.iter().all(|q| q.1 < 24.0) || ring.iter().all(|q| q.1 > 26.0));
        assert_eq!(ev.last().unwrap()["kv"]["perimeter"], json!("edge-shapes"));
        // J5 touches the south edge: an edge connector, it stays although `movable` names it
        assert_eq!(ev.last().unwrap()["kv"]["edge_parts"], json!(1));
        assert!(!moved(b.model(), out.model()).contains(&"J5".to_string()));
        // with edge_slide it may slide along the edge toward R1, and only along it
        let (b2, out2, _) = run_with(m.clone(), cfg("[place]\nmax_move = 30\nmovable = '(C|J).*'\nedge_slide = true\n"), 0);
        let (j0, j1) = (by_ref(b2.model(), "J5"), by_ref(out2.model(), "J5"));
        assert!(j1.x > j0.x + 1.0 && (j1.y - j0.y).abs() < 1e-5, "J5 {:?} -> {:?}", (j0.x, j0.y), (j1.x, j1.y));
        // an open outline: nothing moves, and the event says why
        let mut open = m.clone();
        open.edge_shapes.remove(0);
        let (b3, out3, ev3) = run_with(open, c, 0);
        assert_eq!(out3.hex(), b3.hex());
        assert_eq!(ev3.last().unwrap()["kv"]["why"], json!("the board outline is open or missing"));
        // the outline itself is never touched
        assert_eq!(serde_json::to_value(&out.model().outline).unwrap(), serde_json::to_value(&b.model().outline).unwrap());
        assert_eq!(out.model().edge_shapes, b.model().edge_shapes);
    }

    #[test]
    fn parts_with_copper_or_holes_stay() {
        let mut m = buck_board(false);
        // C11 has a track on its pad, C12 is through-hole
        let (x, y) = (by_ref(&m, "C11").pads[0].x, by_ref(&m, "C11").pads[0].y);
        m.tracks = serde_json::from_value(json!([{"net": "+3V3", "layer": "F.Cu", "a": [x, y], "b": [x, y + 3.0], "w": 0.2, "uuid": "t1"}])).unwrap();
        let c12 = m.footprints.iter_mut().find(|f| f.reference == "C12").unwrap();
        c12.pads[0].drill = 0.3;
        c12.pads[0].layers = vec!["F.Cu".into(), "B.Cu".into()];
        let (b, out, _) = run_with(m, cfg("[place]\nmax_move = 40\n"), 0);
        let mv = moved(b.model(), out.model());
        assert!(!mv.is_empty() && !mv.contains(&"C11".to_string()) && !mv.contains(&"C12".to_string()), "{mv:?}");
        assert_eq!(out.model().tracks.len(), 1);
        assert_placement_legal(out.model());
    }

    #[test]
    fn deterministic_seed_free_and_never_worse_on_fixtures() {
        let c = || cfg("[place]\nmax_move = 40\nrotate = true\n");
        let (_, a, _) = run_with(buck_board(false), c(), 0);
        let (_, b, _) = run_with(buck_board(false), c(), 0);
        let (_, d, _) = run_with(buck_board(false), c(), 99);
        assert_eq!(a.hex(), b.hex());
        assert_eq!(a.hex(), d.hex(), "the search uses no randomness");
        let pool = rayon::ThreadPoolBuilder::new().num_threads(3).build().unwrap();
        let e = pool.install(|| run_with(buck_board(false), c(), 0).1);
        assert_eq!(a.hex(), e.hex());
        for (n, m) in fixtures::all() {
            let (b, out, _) = run_with(m, cfg("[place]\nmax_move = 5\nmovable = '.*'\n"), 0);
            let ctx = Ctx::plain(0);
            let (s0, s1) = (score::fast(&b, &ctx), score::fast(&out, &ctx));
            assert!(s1.per_net.iter().all(|(k, u)| *u <= s0.per_net.get(k).copied().unwrap_or(0)), "{n}: a net got worse");
            assert_placement_legal(out.model());
        }
        // a tiny budget returns the input
        let b = Board::new(buck_board(false));
        let out = PlaceOpt::default().run(&b, &Ctx::new(c(), 0, Budget::new(1000, None))).unwrap();
        assert_eq!(out.hex(), b.hex());
    }

    /// The never-worse loop's second resort: parts that moved over (or off) a zone of a net that got worse.
    #[test]
    fn parts_over_a_worse_nets_zone_are_found() {
        let mut m = board(vec![two("C1", "100n", 12.0, 12.0, "A", "B"), two("C2", "100n", 30.0, 30.0, "A", "B"), two("C3", "100n", 50.0, 50.0, "A", "B")]);
        m.zones = serde_json::from_value(json!([{"net": "PWR", "layers": ["F.Cu"], "outline": [{"outer": [[8.0, 8.0], [16.0, 8.0], [16.0, 16.0], [8.0, 16.0]]}]},
            {"net": "OTHER", "layers": ["F.Cu"], "outline": [{"outer": [[48.0, 48.0], [52.0, 48.0], [52.0, 52.0], [48.0, 52.0]]}]}])).unwrap();
        let (pwr, other) = ("PWR".to_string(), "OTHER".to_string());
        // C1 starts over the PWR zone and leaves it; C2 moves onto it; C3 is over another net's zone
        let moves = [(0, Pose { d: (20.0, 0.0), k: 0 }), (1, Pose { d: (-17.0, -17.0), k: 0 }), (2, Pose { d: (0.5, 0.0), k: 0 })];
        assert_eq!(over_zones(&m, &BTreeSet::from([&pwr]), &moves), vec![0, 1]);
        assert_eq!(over_zones(&m, &BTreeSet::from([&other]), &moves), vec![2]);
        assert_eq!(over_zones(&m, &BTreeSet::from([&pwr]), &moves[2..]), Vec::<usize>::new());
        assert!(over_zones(&m, &BTreeSet::new(), &moves).is_empty());
    }

    /// Parts put back take with them the moved parts that are not legal next to them, and stay held.
    #[test]
    fn revert_cascades_to_what_is_no_longer_legal() {
        let b = Board::new(board(vec![two("C1", "100n", 10.0, 10.0, "A", "B"), two("C2", "100n", 20.0, 10.0, "A", "B"), two("C3", "100n", 30.0, 30.0, "A", "B")]));
        let c = cfg("[place]\nmax_move = 40\nmovable = '.*'\n");
        let ctx = Ctx::new(c, 0, Budget::new(200_000_000, None));
        let p = PlaceParams::new(&ctx.cfg).unwrap();
        let rules = ctx.rules(&b);
        let w = World::new(b.model(), &rules, &ctx.cfg, &p, &|_| false, &|_| false).unwrap();
        let mut e = engine(b.model(), &ctx, &p, &rules, 0, w);
        assert_eq!(e.tryable, vec![true, true, true]);
        // C1 leaves, C2 takes its place, C3 moves somewhere free
        assert!(e.accept(0, Pose { d: (0.0, 10.0), k: 0 }));
        assert!(e.accept(1, Pose { d: (-10.0, 0.0), k: 0 }));
        assert!(e.accept(2, Pose { d: (2.0, 0.0), k: 1 }));
        // C1 cannot go back by a move while C2 is there
        assert!(!e.accept(0, Pose::default()));
        assert_eq!(e.revert(&BTreeSet::from([0])), 2, "C1, and C2 which sat on its start");
        assert!(e.pose[0].is_start() && e.pose[1].is_start() && !e.pose[2].is_start());
        assert_eq!(e.tryable, vec![false, false, true]);
        assert_eq!((e.cur[0].x, e.cur[1].x, e.cur[2].x), (10.0, 20.0, 32.0));
        assert_eq!(e.pts[1][0], (b.model().footprints[1].pads[0].x, b.model().footprints[1].pads[0].y));
        // a part that did not move is only held
        assert_eq!(e.revert(&BTreeSet::from([1])), 0);
    }

    /// The one move that breaks a net is found among harmless ones; moves that only break it together come back
    /// whole.
    #[test]
    fn culprits_are_narrowed_by_halves() {
        let b = Board::new(fixtures::routed());
        let m = b.model();
        let ctx = Ctx::new(Config::default(), 0, Budget::new(500_000_000, None));
        let s_in = score::fast(&b, &ctx);
        let net = m.tracks[0].net.clone();
        let on_net: Vec<usize> = (0..m.footprints.len()).filter(|&i| m.footprints[i].pads.iter().any(|p| p.net == net)).collect();
        assert!(on_net.len() >= 2 && s_in.per_net.get(&net).copied().unwrap_or(0) == 0);
        // every footprint "moves" by nothing, one of the routed net's leaves its track
        let still = Pose::default();
        let away = Pose { d: (0.0, 6.0), k: 0 };
        let mut cands: Vec<(usize, Pose)> = (0..m.footprints.len()).map(|i| (i, if i == on_net[1] { away } else { still })).collect();
        for _ in 0..3 {
            cands.extend((0..m.footprints.len()).filter(|i| *i != on_net[1]).map(|i| (i, still)));
        }
        let nets = BTreeSet::from([&net]);
        assert_eq!(culprits(&b, &ctx, &s_in, &nets, cands.clone(), 0).unwrap(), vec![on_net[1]]);
        // nothing in the set is bad: no chunk is, nothing can be dropped, the set comes back as it is
        let harmless: Vec<(usize, Pose)> = cands.iter().copied().filter(|x| x.1 == still).take(4).collect();
        assert_eq!(culprits(&b, &ctx, &s_in, &nets, harmless.clone(), 0).unwrap().len(), harmless.len());
        // both parts of the net leave their track: either move alone is bad, the set is cut down to one of them
        let both: Vec<(usize, Pose)> = (0..m.footprints.len()).map(|i| (i, if on_net.contains(&i) { away } else { still })).collect();
        let got = culprits(&b, &ctx, &s_in, &nets, both, 0).unwrap();
        assert!(got.len() == 1 && on_net.contains(&got[0]), "{got:?}");
        // without budget nothing is scored
        let poor = Ctx::new(Config::default(), 0, Budget::new(10, None));
        assert_eq!(culprits(&b, &poor, &s_in, &nets, cands.clone(), 0).unwrap().len(), cands.len());
    }

    /// Property check: on random boards (an IC row with capacitors scattered around it) the output is always
    /// legal, within max_move, and its cost (recomputed from the models with the input's loops) is not higher.
    #[test]
    fn property_random_boards() {
        let mut s: u64 = 0x9E37_79B9_7F4A_7C15;
        let mut rnd = || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 11) as f64 / (1u64 << 53) as f64
        };
        for case in 0..8 {
            let mut fps = vec![multi("U1", "MCU", 30.0, 30.0, &[("1", "+3V3", ""), ("2", "GND", ""), ("3", "+3V3", ""), ("4", "GND", ""), ("5", "+1V8", ""), ("6", "GND", "")])];
            let n = 3 + (rnd() * 6.0) as usize;
            for k in 0..n {
                let (x, y) = (12.0 + (rnd() * 12.0).floor() * 3.0, 12.0 + (rnd() * 12.0).floor() * 3.0);
                if (y - 30.0).abs() < 1.5 {
                    continue;
                }
                if fps.iter().any(|f| (f["x"].as_f64().unwrap() - x).abs() < 2.5 && (f["y"].as_f64().unwrap() - y).abs() < 1.5) {
                    continue;
                }
                fps.push(two(&format!("C{k}"), "100n", x, y, if k % 3 == 0 { "+1V8" } else { "+3V3" }, "GND"));
            }
            let (b, out, ev) = run_with(board(fps), cfg("[place]\nmax_move = 12\nrotate = true\n"), case);
            assert_placement_legal(out.model());
            // the engine's own cost (nets, loops, halo) never rises
            let kv = &ev.last().unwrap()["kv"];
            assert!(kv["cost"][1].as_f64().unwrap() <= kv["cost"][0].as_f64().unwrap() + 1e-9, "case {case}: {kv}");
            for (f0, f1) in b.model().footprints.iter().zip(&out.model().footprints) {
                assert!((f1.x - f0.x).hypot(f1.y - f0.y) <= 12.0 + 1e-6, "case {case}: {} moved {} ({:?} -> {:?}); {}", f0.reference, (f1.x - f0.x).hypot(f1.y - f0.y), (f0.x, f0.y), (f1.x, f1.y), ev.last().unwrap()["kv"]);
            }
        }
    }
}
