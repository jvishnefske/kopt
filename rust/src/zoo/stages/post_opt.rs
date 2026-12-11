//! Post stages that improve the tie-breakers of the ranking (`vias, skew, bends, length`) on an already routed
//! board without ever making connectivity worse: `via-min`, `straighten`, `skew-tune`, `polish` (all three to a
//! fixpoint), `polish-all` (also the copper of the input board), `rubber-band` (taut any-angle string pulling;
//! `kopt route --rubber-band`), and the flow `incumbent-v2-polish`.
//!
//! ## Transactions
//!
//! Every change is one transaction on one net: remove some of its tracks / vias, add new ones. It is kept only when
//! 1. the board's rank key gets lexicographically better (`vias`, then `skew`, then `bends`, then `length`, computed
//!    exactly as `general::route_metrics` does: bends are degree-2 track joints with a direction change, keyed per
//!    net / layer / point rounded to 0.1 um; skew is the max |length P - length N| over the name-detected pairs of
//!    `route::diffpair::detect`, the very pairs the scorer uses);
//! 2. the new copper is legal (`check_new_copper` against the board, plus the copper this round already added, with
//!    the same obstacle model as the arena's legality guard; new vias not in a pad of their net: no new
//!    `via_violations`), and no new joint of two tracks has an acute angle;
//! 3. the net's connectivity is not finer than before: the partition of its fixed copper (pads, teardrops) into
//!    connected groups under KiCad's anchor rule (`conn::touches`) may only merge, never split.
//!
//! Only unlocked straight tracks and through vias of signal nets (and zone nets without any fill) are touched;
//! nets with a zone fill are left alone (their connectivity runs through last-known fills that KiCad refills).
//! By default only copper that is not in the input board: tracks / vias whose uuid is the content-derived one
//! (`canon::content_uuid`: copper made by zoo stages, or input copper the canonical form re-split); `polish-all`
//! may change any unlocked copper (half-routed states: the human half may be improvable too). A final
//! `score::fast` check returns the input when the output is not at least as good on every key (never seen in the
//! tests; a safety net).
//!
//! ## Moves (per round, in this order; rounds until nothing is accepted or the budget is out)
//!
//! * `via-min`: (a) remove a via alone (stacked / duplicate vias, vias that join copper of one layer only);
//!   (c) move every chain of tracks on one side of a via to the other layer with the same geometry, then drop the
//!   via (the chain's far ends must be on a via or a pad that exists on the new layer, which the connectivity check
//!   decides); (b) rip the via with every chain at it and re-route the pieces it joined with a Lee maze
//!   (`greedy_lee::Maze` on a window grid built from the obstacles near the window only) whose via cost exceeds any
//!   detour inside the window.
//! * `skew-tune`: on the pair with the largest skew, shortcut the longer member (the `straighten` moves on that net
//!   only), then add 90 degree bumps (two legs of height h, h = half the remaining mismatch, halved while blocked) on
//!   straight tracks of the shorter member; each bump costs 4 bends, which the lexicographic order allows since
//!   skew ranks before bends.
//! * `straighten`: per chain (tracks between stops: pads, vias, junctions, width changes) greedy shortcuts: the
//!   vertices i < j are replaced by the 45 degree path `geom::path45` (both orientations), farthest j first;
//!   staircases and U-turns collapse this way (string pulling restricted to octilinear shortcuts between existing
//!   vertices, not a funnel over a corridor: the free space is probed by the exact legality check instead); a chain
//!   with a detour ratio above 1.25 is also re-routed by the maze without vias; dangling chains are removed.
//!   Corner cutting (a 90 degree corner into two 45 degree ones) is not a move: the scorer counts each joint as a
//!   bend, so it always ranks worse.
//! * `rubber-band` (only in the stage of that name): the chains are pulled taut like a rubber band held at its
//!   stops (pads, vias, junctions, width changes), any angle allowed: (a) straight shortcuts between vertices i < j
//!   of a chain, farthest j first; (b) a vertex slides toward the chord of its two neighbours by t = 1, 1/2, 1/4, 1/8
//!   of the way (the length of the two tracks is convex along the slide, so every step shortens them; t = 1 makes
//!   the joint straight and removes a bend). Both are ordinary transactions: kept only when legal (clearances,
//!   edge, keepouts), not finer in connectivity, without an acute joint, and lexicographically better, so a slide
//!   that would add a bend or skew is refused. Repeats per net until nothing is accepted. The stops never move, so
//!   the copper still lands where it did.
//!
//! Budget: one unit per item examined (legality checks, connectivity, metrics), maze expansions as `Maze::search`,
//! the obstacle rebuild of each round as `cost_units`. Deterministic: ordered maps only, no threads of its own.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use rstar::{primitives::GeomWithData, primitives::Rectangle, RTree, AABB};

use crate::geom::{dist, path45, snap_pt, Shape, P};
use crate::model::{Model, Track, Via};
use crate::obstacles::{check_new_copper, track_shape, via_layers, Item, Kind as IKind, NetRoute, NewVia, Obstacles, Routes, Seg};
use crate::route::conn::{touches, Dsu};
use crate::route::general::{Edits, VIA_IN_PAD_MM};
use crate::route::grid::{Grid, BLOCK};
use crate::rules::Rules;
use crate::zoo::algos::greedy_lee::{realise, Maze};
use crate::zoo::canon::{track_uuid, via_uuid};
use crate::zoo::registry::Registry;
use crate::zoo::{cost_units, derive, score, Board, Ctx, Kind, Pipeline, Stage};

/// What a `PostOpt` stage may do.
#[derive(Clone, Debug)]
pub struct PostOpt {
    pub name: String,
    pub vias: bool,
    /// maze re-route of via paths and detours (part of `vias` / `straighten`)
    pub maze: bool,
    pub skew: bool,
    pub straighten: bool,
    /// taut any-angle string pulling of the chains (`rubber-band`)
    pub rubber_band: bool,
    /// also change unlocked copper of the input board (default: only copper made by zoo stages)
    pub all_copper: bool,
    pub max_rounds: usize,
}

impl PostOpt {
    fn base(name: &str) -> PostOpt {
        PostOpt { name: name.into(), vias: false, maze: true, skew: false, straighten: false, rubber_band: false, all_copper: false, max_rounds: 10 }
    }
    pub fn via_min() -> PostOpt {
        PostOpt { vias: true, ..Self::base("via-min") }
    }
    pub fn straighten() -> PostOpt {
        PostOpt { straighten: true, ..Self::base("straighten") }
    }
    pub fn skew_tune() -> PostOpt {
        PostOpt { skew: true, ..Self::base("skew-tune") }
    }
    pub fn polish() -> PostOpt {
        PostOpt { vias: true, skew: true, straighten: true, ..Self::base("polish") }
    }
    pub fn rubber_band() -> PostOpt {
        PostOpt { rubber_band: true, max_rounds: 16, ..Self::base("rubber-band") }
    }
    pub fn polish_all() -> PostOpt {
        PostOpt { all_copper: true, ..Self::polish() }.named("polish-all")
    }
    fn named(mut self, n: &str) -> PostOpt {
        self.name = n.into();
        self
    }
}

/// `incumbent-v2-polish`: `incumbent-v2` with 90 % of the budget and the run's own seed (so that where the incumbent
/// does not use up its part, its board is exactly `incumbent-v2`'s), then `polish` with everything left.
pub struct IncumbentPolish {
    inc: Pipeline,
    polish: PostOpt,
}

pub fn incumbent_polish() -> IncumbentPolish {
    IncumbentPolish { inc: crate::zoo::algos::incumbent_v2::incumbent(), polish: PostOpt::polish() }
}

impl Stage for IncumbentPolish {
    fn name(&self) -> &str {
        "incumbent-v2-polish"
    }
    fn kind(&self) -> Kind {
        Kind::Route
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let part = ((ctx.budget.remaining() as u128 * 9) / 10) as u64;
        let routed = self.inc.run(b, &ctx.with_budget(ctx.budget.sub(part)))?;
        self.polish.run(&routed, ctx)
    }
}

pub fn register(r: &mut Registry) {
    r.stage(PostOpt::via_min(), "post: remove redundant vias, move via-to-via chains to one layer, maze re-route via paths (new copper only)");
    r.stage(PostOpt::straighten(), "post: 45-degree shortcuts of track chains, detour re-route, dangling chain removal (new copper only)");
    r.stage(PostOpt::skew_tune(), "post: shorten the longer member of the worst diff pair, bumps on the shorter one (new copper only)");
    r.stage(PostOpt::polish(), "post: via-min, skew-tune, straighten to a fixpoint (lexicographic transactions, new copper only)");
    r.stage(PostOpt::rubber_band(), "post: rubber band, taut any-angle string pulling of track chains between their stops (shortcuts, vertex slides), clearances kept (new copper only)");
    r.stage(PostOpt::polish_all(), "post: polish that may also change unlocked copper of the input board");
    #[cfg(feature = "zoo-research")]
    r.algo(incumbent_polish(), "incumbent-v2 (90 % of the budget, same seed) then polish with the rest");
}

// ------------------------------------------------------------------------------------------------ net copper

#[derive(Clone, Debug)]
struct Tr {
    a: P,
    b: P,
    l: usize,
    w: f64,
    mid: Option<P>,
    /// index into the round board's `tracks` (None: new)
    orig: Option<usize>,
    fixed: bool,
}

#[derive(Clone, Debug)]
struct Vi {
    xy: P,
    d: f64,
    drill: f64,
    /// obstacle layer indices it spans
    span: Vec<usize>,
    orig: Option<usize>,
    fixed: bool,
}

#[derive(Clone, Debug, Default)]
struct NetC {
    t: Vec<Tr>,
    v: Vec<Vi>,
}

/// a candidate change of one net
#[derive(Default)]
struct Cand {
    rm_t: Vec<usize>,
    rm_v: Vec<usize>,
    add_t: Vec<Tr>,
    add_v: Vec<Vi>,
}

impl NetC {
    fn with(&self, c: &Cand) -> NetC {
        let rt: BTreeSet<usize> = c.rm_t.iter().cloned().collect();
        let rv: BTreeSet<usize> = c.rm_v.iter().cloned().collect();
        let mut t: Vec<Tr> = self.t.iter().enumerate().filter(|(i, _)| !rt.contains(i)).map(|x| x.1.clone()).collect();
        t.extend(c.add_t.iter().cloned());
        let mut v: Vec<Vi> = self.v.iter().enumerate().filter(|(i, _)| !rv.contains(i)).map(|x| x.1.clone()).collect();
        v.extend(c.add_v.iter().cloned());
        NetC { t, v }
    }
}

/// per-net metrics as the scorer computes them: (vias, length, bends)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Met {
    vias: i64,
    len: f64,
    bends: i64,
}

fn k4(p: P) -> (i64, i64) {
    ((p.0 * 1e4).round() as i64, (p.1 * 1e4).round() as i64)
}

fn knm(p: P) -> (i64, i64) {
    ((p.0 * 1e6).round() as i64, (p.1 * 1e6).round() as i64)
}

/// `general::track_stats` of one net (exact port, without the string keys)
fn metrics(nc: &NetC) -> Met {
    let mut ends: BTreeMap<(usize, i64, i64), Vec<(f64, f64)>> = BTreeMap::new();
    let mut len = 0.0;
    for t in &nc.t {
        len += dist(t.a, t.b);
        let (ka, kb) = (k4(t.a), k4(t.b));
        ends.entry((t.l, ka.0, ka.1)).or_default().push((t.b.0 - t.a.0, t.b.1 - t.a.1));
        ends.entry((t.l, kb.0, kb.1)).or_default().push((t.a.0 - t.b.0, t.a.1 - t.b.1));
    }
    let mut bends = 0;
    for ds in ends.values() {
        if ds.len() != 2 {
            continue;
        }
        let ((ax, ay), (bx, by)) = (ds[0], ds[1]);
        let (la, lb) = ((ax * ax + ay * ay).sqrt(), (bx * bx + by * by).sqrt());
        if la < 1e-9 || lb < 1e-9 {
            continue;
        }
        if (ax * bx + ay * by) / (la * lb) > -1.0 + 1e-6 {
            bends += 1;
        }
    }
    Met { vias: nc.v.len() as i64, len, bends }
}

/// rank key of the tie-breakers: (vias, skew, bends, length)
#[derive(Clone, Copy, Debug, PartialEq)]
struct Key {
    vias: i64,
    skew: f64,
    bends: i64,
    len: f64,
}

/// strictly better (never worse on an earlier key; float keys must move by more than noise)
fn better(n: &Key, o: &Key) -> bool {
    if n.vias != o.vias {
        return n.vias < o.vias;
    }
    if n.skew > o.skew + 1e-9 {
        return false;
    }
    if n.skew < o.skew - 1e-7 {
        return true;
    }
    if n.bends != o.bends {
        return n.bends < o.bends;
    }
    n.len < o.len - 1e-7
}

// ------------------------------------------------------------------------------------------------ components

/// connected-component label of every item (KiCad's anchor rule, as `conn::components`, but every item gets a
/// label, also pieces without a pad)
fn labels(items: &[Item]) -> Vec<usize> {
    let n = items.len();
    let mut d = Dsu::new(n);
    let skip = |it: &Item| it.kind == IKind::Hole || matches!(it.refd.as_str(), "spoke" | "graphic" | "nettie");
    let mut key: BTreeMap<String, usize> = BTreeMap::new();
    for (i, it) in items.iter().enumerate() {
        if skip(it) {
            continue;
        }
        let c = it.shape.centroid();
        let k = match it.kind {
            IKind::Pad => Some(format!("pad|{}|{}|{:.4}|{:.4}", it.refd, it.tag.clone().unwrap_or_default(), c.0, c.1)),
            IKind::Via => Some(format!("via|{:.5}|{:.5}", c.0, c.1)),
            _ => None,
        };
        if let Some(k) = k {
            match key.get(&k) {
                Some(&j) => d.union(i, j),
                None => {
                    key.insert(k, i);
                }
            }
        }
    }
    let tree = RTree::bulk_load(
        (0..n)
            .filter(|&i| !skip(&items[i]))
            .map(|i| {
                let (x0, y0, x1, y1) = items[i].shape.bbox();
                let r = items[i].r + 1e-6;
                GeomWithData::new(Rectangle::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r]), i)
            })
            .collect::<Vec<_>>(),
    );
    for i in 0..n {
        let a = &items[i];
        if skip(a) {
            continue;
        }
        let (x0, y0, x1, y1) = a.shape.bbox();
        let r = a.r + 1e-6;
        let mut js: Vec<usize> = tree.locate_in_envelope_intersecting(&AABB::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r])).map(|e| e.data).filter(|&j| j > i).collect();
        js.sort_unstable();
        for j in js {
            let b = &items[j];
            if a.layer != b.layer && a.layer.is_some() && b.layer.is_some() {
                continue;
            }
            if a.shape.distance(&b.shape) - a.r - b.r <= 1e-6 && touches(a, b) {
                d.union(i, j);
            }
        }
    }
    (0..n).map(|i| d.find(i)).collect()
}

/// `after` is not finer than `before` (both: labels of the same fixed items)
fn not_finer(before: &[usize], after: &[usize]) -> bool {
    let mut m: BTreeMap<usize, usize> = BTreeMap::new();
    for (b, a) in before.iter().zip(after) {
        match m.get(b) {
            Some(x) if x != a => return false,
            Some(_) => {}
            None => {
                m.insert(*b, *a);
            }
        }
    }
    true
}

type Rt = RTree<GeomWithData<Rectangle<[f64; 2]>, usize>>;

fn rect_tree(items: &[Item]) -> Rt {
    RTree::bulk_load(
        items
            .iter()
            .enumerate()
            .map(|(i, it)| {
                let (x0, y0, x1, y1) = it.shape.bbox();
                let r = it.r;
                GeomWithData::new(Rectangle::from_corners([x0 - r, y0 - r], [x1 + r, y1 + r]), i)
            })
            .collect::<Vec<_>>(),
    )
}

fn env(b: [f64; 4], g: f64) -> AABB<[f64; 2]> {
    AABB::from_corners([b[0] - g, b[1] - g], [b[2] + g, b[3] + g])
}

fn bbox_pts(pts: impl Iterator<Item = P>) -> [f64; 4] {
    let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for p in pts {
        b[0] = b[0].min(p.0);
        b[1] = b[1].min(p.1);
        b[2] = b[2].max(p.0);
        b[3] = b[3].max(p.1);
    }
    b
}

/// chain of tracks of one layer between stops: `pts[i]`-`pts[i+1]` is track `tr[i]`
#[derive(Clone, Debug)]
struct Chain {
    l: usize,
    w: f64,
    pts: Vec<P>,
    tr: Vec<usize>,
}

// ------------------------------------------------------------------------------------------------ engine

#[derive(Default, Clone)]
struct Counts {
    tried: BTreeMap<&'static str, u64>,
    accepted: BTreeMap<&'static str, u64>,
}

struct Eng<'a> {
    ctx: &'a Ctx,
    opt: &'a PostOpt,
    rules: Arc<Rules>,
    layers: Vec<String>,
    /// routing layers (obstacle indices)
    routing: Vec<usize>,
    obs: Obstacles,
    obs_tree: Rt,
    /// an obstacle model with the board's outline and keepouts but no items (window grids add theirs)
    template: Obstacles,
    /// fixed copper (pads, teardrops) per net
    fixed: BTreeMap<String, Vec<Item>>,
    nets: BTreeMap<String, NetC>,
    part: BTreeMap<String, Vec<usize>>,
    met: BTreeMap<String, Met>,
    /// nets whose metrics the scorer counts
    scored: BTreeSet<String>,
    pairs: Vec<(String, String)>,
    tot: Key,
    added: Routes,
    cnt: Counts,
    /// stop moves when the budget's remaining part drops below this (the final checks)
    reserve: u64,
    /// (net, move, position key) tried and failed this round
    failed: BTreeSet<(String, &'static str, i64, i64, i64)>,
}

/// the point of segment a-b closest to p
fn closest_on_seg(p: P, a: P, b: P) -> P {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-18 {
        return a;
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0);
    (a.0 + t * dx, a.1 + t * dy)
}

fn is_through(v: &Via, layers: &[String]) -> bool {
    via_layers(layers, &v.top, &v.bot).len() == layers.len()
}

impl<'a> Eng<'a> {
    fn new(b: &Board, ctx: &'a Ctx, opt: &'a PostOpt, cnt: Counts, reserve: u64) -> Eng<'a> {
        let m = b.model();
        let rules = ctx.rules(b);
        ctx.budget.spend(cost_units(b));
        let obs = Obstacles::new(m, &rules, &|_| false, true);
        let layers = obs.layers.clone();
        let routing: Vec<usize> = derive::routing_layers(m).iter().filter_map(|l| layers.iter().position(|x| x == l)).collect();
        let stripped = Model { footprints: vec![], tracks: vec![], vias: vec![], zones: vec![], copper: vec![], ..m.clone() };
        let template = Obstacles::new(&stripped, &rules, &|_| false, true);
        let obs_tree = rect_tree(&obs.items);
        let kinds = derive::net_kinds(m);
        let scored: BTreeSet<String> = derive::scored_nets(m).into_iter().collect();
        // nets this stage may change: signal nets and zone nets without fill
        let work: BTreeSet<String> = kinds.iter().filter(|(_, k)| **k != derive::NetKind::Plane).map(|(n, _)| n.clone()).collect();
        // uuids that occur once (a rip by uuid must hit exactly one item)
        let mut uc: BTreeMap<&str, usize> = BTreeMap::new();
        for u in m.tracks.iter().filter_map(|t| t.uuid.as_deref()).chain(m.vias.iter().filter_map(|v| v.uuid.as_deref())) {
            *uc.entry(u).or_default() += 1;
        }
        let uniq = |u: &Option<String>| u.as_deref().map(|u| uc.get(u) == Some(&1)).unwrap_or(false);
        let own_t = |t: &Track| opt.all_copper || t.uuid.as_deref() == Some(track_uuid(t).as_str());
        let own_v = |v: &Via| opt.all_copper || v.uuid.as_deref() == Some(via_uuid(v).as_str());
        let mut nets: BTreeMap<String, NetC> = BTreeMap::new();
        for (i, t) in m.tracks.iter().enumerate() {
            let Some(l) = layers.iter().position(|x| *x == t.layer) else { continue };
            let fixed = !work.contains(&t.net) || t.locked || t.mid.is_some() || !uniq(&t.uuid) || !own_t(t);
            nets.entry(t.net.clone()).or_default().t.push(Tr { a: t.a, b: t.b, l, w: t.w, mid: t.mid, orig: Some(i), fixed });
        }
        for (i, v) in m.vias.iter().enumerate() {
            let fixed = !work.contains(&v.net) || v.locked || !is_through(v, &layers) || !uniq(&v.uuid) || !own_v(v);
            nets.entry(v.net.clone()).or_default().v.push(Vi { xy: (v.x, v.y), d: v.d, drill: v.drill, span: via_layers(&layers, &v.top, &v.bot), orig: Some(i), fixed });
        }
        let mut fixed: BTreeMap<String, Vec<Item>> = BTreeMap::new();
        for it in &obs.items {
            if it.net.is_empty() || !nets.contains_key(&it.net) {
                continue;
            }
            if it.kind == IKind::Pad || (it.refd == "zone" && it.layer.is_some()) {
                fixed.entry(it.net.clone()).or_default().push(it.clone());
            }
        }
        let names: Vec<String> = m.nets.keys().cloned().collect();
        let pairs: Vec<(String, String)> = crate::route::diffpair::detect(&names).into_iter().filter(|(p, n)| scored.contains(p) && scored.contains(n)).collect();
        let mut e = Eng {
            ctx,
            opt,
            rules,
            layers,
            routing,
            obs,
            obs_tree,
            template,
            fixed,
            nets,
            part: BTreeMap::new(),
            met: BTreeMap::new(),
            scored,
            pairs,
            tot: Key { vias: 0, skew: 0.0, bends: 0, len: 0.0 },
            added: Routes::new(),
            cnt,
            reserve,
            failed: BTreeSet::new(),
        };
        let names: Vec<String> = e.nets.keys().cloned().collect();
        for n in &names {
            if e.scored.contains(n) {
                let mt = metrics(&e.nets[n]);
                e.met.insert(n.clone(), mt);
            }
        }
        e.tot = e.total(None);
        e
    }

    fn live(&self) -> bool {
        !self.ctx.budget.exhausted() && self.ctx.budget.remaining() > self.reserve
    }

    /// charge `n` when it fits into what is left (above the reserve), else charge nothing and say no
    fn afford(&self, n: u64) -> bool {
        if n.saturating_add(self.reserve) >= self.ctx.budget.remaining() || n > self.ctx.budget.limit() / 50 + 100_000 {
            return false;
        }
        self.ctx.budget.spend(n)
    }

    #[allow(dead_code)]
    fn spend(&self, n: u64) -> bool {
        self.ctx.budget.spend(n.max(1)) && self.ctx.budget.remaining() > self.reserve
    }

    fn len_of(&self, n: &str, over: Option<(&str, &Met)>) -> f64 {
        match over {
            Some((m, mt)) if m == n => mt.len,
            _ => self.met.get(n).map(|x| x.len).unwrap_or(0.0),
        }
    }

    fn skew(&self, over: Option<(&str, &Met)>) -> f64 {
        self.pairs.iter().map(|(p, n)| (self.len_of(p, over) - self.len_of(n, over)).abs()).fold(0.0, f64::max)
    }

    /// totals with net `over.0`'s metrics replaced
    fn total(&self, over: Option<(&str, &Met)>) -> Key {
        let mut k = Key { vias: 0, skew: self.skew(over), bends: 0, len: 0.0 };
        for (n, mt) in &self.met {
            let mt = match over {
                Some((m, x)) if m == n => x,
                _ => mt,
            };
            k.vias += mt.vias;
            k.bends += mt.bends;
            k.len += mt.len;
        }
        k
    }

    fn items(&self, net: &str, nc: &NetC) -> Vec<Item> {
        let mut out: Vec<Item> = self.fixed.get(net).cloned().unwrap_or_default();
        for t in &nc.t {
            let shape = match t.mid {
                Some(m) => track_shape(&Track { a: t.a, b: t.b, mid: Some(m), ..Default::default() }),
                None => Shape::seg(t.a, t.b),
            };
            out.push(Item { shape, r: t.w / 2.0, net: net.into(), layer: Some(t.l), kind: IKind::Track, refd: String::new(), tag: None, clr: None });
        }
        for v in &nc.v {
            for &l in &v.span {
                out.push(Item { shape: Shape::Point(v.xy), r: v.d / 2.0, net: net.into(), layer: Some(l), kind: IKind::Via, refd: String::new(), tag: None, clr: None });
            }
        }
        out
    }

    /// labels of the net's fixed items under copper `nc`
    fn part_of(&self, net: &str, nc: &NetC) -> Vec<usize> {
        let it = self.items(net, nc);
        self.ctx.budget.spend(4 * it.len() as u64 + 1);
        let nf = self.fixed.get(net).map(|v| v.len()).unwrap_or(0);
        let mut l = labels(&it);
        l.truncate(nf);
        l
    }

    fn part(&mut self, net: &str) -> Vec<usize> {
        if let Some(p) = self.part.get(net) {
            return p.clone();
        }
        let p = self.part_of(net, &self.nets[net]);
        self.part.insert(net.into(), p.clone());
        p
    }

    fn route_of(&self, c: &Cand) -> NetRoute {
        NetRoute {
            segs: c.add_t.iter().map(|t| Seg { layer: self.layers[t.l].clone(), a: t.a, b: t.b, w: t.w }).collect(),
            vias: c.add_v.iter().map(|v| NewVia { xy: v.xy, d: v.d, drill: v.drill, layers: None }).collect(),
        }
    }

    /// exact legality of the candidate's new copper (board + this round's new copper near it)
    fn legal(&self, net: &str, c: &Cand) -> bool {
        if c.add_t.is_empty() && c.add_v.is_empty() {
            return true;
        }
        let r = self.route_of(c);
        // no via in a pad of its net (the scorer's via_violations); vias are new here
        for v in &r.vias {
            let p = Shape::Point(v.xy);
            if self.fixed.get(net).map(|fs| fs.iter().any(|it| it.kind == IKind::Pad && p.distance(&it.shape) - it.r <= VIA_IN_PAD_MM)).unwrap_or(false) {
                return false;
            }
        }
        let bb = bbox_pts(r.segs.iter().flat_map(|s| [s.a, s.b]).chain(r.vias.iter().map(|v| v.xy)));
        let reach = 2.0 * self.obs.max_r + self.obs.max_clr + 1e-3;
        let mut routes = Routes::new();
        let mut n_items = r.segs.len() + r.vias.len();
        for (m, ar) in &self.added {
            let near = |q: P, rr: f64| q.0 >= bb[0] - reach - rr && q.0 <= bb[2] + reach + rr && q.1 >= bb[1] - reach - rr && q.1 <= bb[3] + reach + rr;
            let segs: Vec<Seg> = ar.segs.iter().filter(|s| near(s.a, dist(s.a, s.b)) || near(s.b, 0.0)).cloned().collect();
            let vias: Vec<NewVia> = ar.vias.iter().filter(|v| near(v.xy, 0.0)).cloned().collect();
            if m == net || (segs.is_empty() && vias.is_empty()) {
                continue;
            }
            n_items += segs.len() + vias.len();
            routes.insert(m.clone(), NetRoute { segs, vias });
        }
        // this net's own earlier new vias: hole-to-hole holds within one net too
        let mut mine = r.clone();
        if let Some(ar) = self.added.get(net) {
            for v in ar.vias.iter().filter(|v| v.xy.0 >= bb[0] - reach && v.xy.0 <= bb[2] + reach && v.xy.1 >= bb[1] - reach && v.xy.1 <= bb[3] + reach) {
                if !mine.vias.iter().any(|x| dist(x.xy, v.xy) < 1e-6) {
                    mine.vias.push(v.clone());
                    n_items += 1;
                }
            }
        }
        routes.insert(net.into(), mine.clone());
        self.ctx.budget.spend(40 * n_items as u64);
        let bad = check_new_copper(&self.obs, &routes, &self.rules);
        if bad.is_empty() {
            return true;
        }
        // an earlier new via of this net that is not part of the candidate may only fail against fixed copper the
        // round's obstacles still hold (it was legal when added): only the candidate's own copper decides
        if bad.len() == 1 && bad.contains_key(net) && mine.vias.len() > r.vias.len() {
            let mut only = Routes::new();
            for (m, x) in &routes {
                only.insert(m.clone(), if m == net { r.clone() } else { x.clone() });
            }
            return check_new_copper(&self.obs, &only, &self.rules).is_empty() && self.own_vias_ok(net, &r);
        }
        false
    }

    /// hole-to-hole between the candidate's vias and this round's earlier new vias of the net
    fn own_vias_ok(&self, net: &str, r: &NetRoute) -> bool {
        let Some(ar) = self.added.get(net) else { return true };
        for v in &r.vias {
            for w in &ar.vias {
                let d = dist(v.xy, w.xy);
                if d > 1e-6 && d - v.drill / 2.0 - w.drill / 2.0 < self.rules.hole_to_hole - 1e-6 {
                    return false;
                }
            }
        }
        true
    }

    /// a new track forms an acute angle with another track at a joint of exactly two tracks
    fn acute(&self, nc: &NetC, c: &Cand) -> bool {
        for t in &c.add_t {
            for e in [t.a, t.b] {
                let ke = knm(e);
                let inc: Vec<(f64, f64)> = nc
                    .t
                    .iter()
                    .filter(|u| u.l == t.l)
                    .filter_map(|u| {
                        if knm(u.a) == ke {
                            Some((u.b.0 - u.a.0, u.b.1 - u.a.1))
                        } else if knm(u.b) == ke {
                            Some((u.a.0 - u.b.0, u.a.1 - u.b.1))
                        } else {
                            None
                        }
                    })
                    .collect();
                if inc.len() == 2 {
                    let ((ax, ay), (bx, by)) = (inc[0], inc[1]);
                    let (la, lb) = ((ax * ax + ay * ay).sqrt(), (bx * bx + by * by).sqrt());
                    if la > 1e-9 && lb > 1e-9 && (ax * bx + ay * by) / (la * lb) > 1e-6 {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Keep candidate `c` on `net` when it is better, legal and keeps connectivity.
    fn commit(&mut self, net: &str, c: Cand, tag: &'static str) -> bool {
        *self.cnt.tried.entry(tag).or_default() += 1;
        let nc = self.nets[net].with(&c);
        self.ctx.budget.spend(2 * nc.t.len() as u64 + 1);
        let mt = metrics(&nc);
        let key = if self.scored.contains(net) { self.total(Some((net, &mt))) } else { self.tot };
        if !better(&key, &self.tot) {
            return false;
        }
        if self.acute(&nc, &c) {
            return false;
        }
        if !self.legal(net, &c) {
            return false;
        }
        let before = self.part(net);
        let after = self.part_of(net, &nc);
        if !not_finer(&before, &after) {
            return false;
        }
        let r = self.route_of(&c);
        let e = self.added.entry(net.into()).or_default();
        e.segs.extend(r.segs);
        e.vias.extend(r.vias);
        self.nets.insert(net.into(), nc);
        self.part.insert(net.into(), after);
        if self.scored.contains(net) {
            self.met.insert(net.into(), mt);
        }
        self.tot = key;
        *self.cnt.accepted.entry(tag).or_default() += 1;
        true
    }

    // -------------------------------------------------------------------------------------------- chains

    fn at_via(nc: &NetC, p: P, l: usize) -> bool {
        nc.v.iter().any(|v| v.span.contains(&l) && dist(v.xy, p) <= v.d / 2.0 + 1e-6)
    }

    fn in_fixed(&self, net: &str, p: P, l: usize) -> bool {
        let q = Shape::Point(p);
        self.fixed.get(net).map(|fs| fs.iter().any(|it| it.layer == Some(l) && q.distance(&it.shape) - it.r <= 1e-6)).unwrap_or(false)
    }

    fn chains(&self, net: &str, nc: &NetC) -> Vec<Chain> {
        let mut inc: BTreeMap<(usize, i64, i64), Vec<usize>> = BTreeMap::new();
        for (i, t) in nc.t.iter().enumerate() {
            let (a, b) = (knm(t.a), knm(t.b));
            inc.entry((t.l, a.0, a.1)).or_default().push(i);
            inc.entry((t.l, b.0, b.1)).or_default().push(i);
        }
        self.ctx.budget.spend(4 * nc.t.len() as u64 + 1);
        let mut stop: BTreeMap<(usize, i64, i64), bool> = BTreeMap::new();
        for (k, ts) in &inc {
            let p = nc.t[ts[0]].a;
            let p = if knm(p) == (k.1, k.2) { p } else { nc.t[ts[0]].b };
            let s = ts.len() != 2
                || ts.iter().any(|&i| nc.t[i].fixed || nc.t[i].mid.is_some())
                || (nc.t[ts[0]].w - nc.t[ts[1]].w).abs() > 1e-9
                || Self::at_via(nc, p, k.0)
                || self.in_fixed(net, p, k.0);
            stop.insert(*k, s);
        }
        let mut seen = vec![false; nc.t.len()];
        let mut out = vec![];
        for (k, ts) in &inc {
            if !stop[k] {
                continue;
            }
            for &t0 in ts {
                if seen[t0] || nc.t[t0].fixed || nc.t[t0].mid.is_some() {
                    continue;
                }
                let t = &nc.t[t0];
                let start = if knm(t.a) == (k.1, k.2) { t.a } else { t.b };
                let mut pts = vec![start];
                let mut tr = vec![];
                let mut cur = t0;
                let mut at = start;
                loop {
                    seen[cur] = true;
                    let c = &nc.t[cur];
                    let nxt = if knm(c.a) == knm(at) { c.b } else { c.a };
                    pts.push(nxt);
                    tr.push(cur);
                    let kk = (c.l, knm(nxt).0, knm(nxt).1);
                    if stop.get(&kk).copied().unwrap_or(true) {
                        break;
                    }
                    let Some(&n2) = inc[&kk].iter().find(|&&i| i != cur) else { break };
                    if seen[n2] {
                        break;
                    }
                    cur = n2;
                    at = nxt;
                }
                out.push(Chain { l: t.l, w: t.w, pts, tr });
            }
        }
        out
    }

    // -------------------------------------------------------------------------------------------- via moves

    fn via_moves(&mut self, net: &str) {
        let mut guard = 0;
        'again: loop {
            guard += 1;
            if guard > 4 * self.nets[net].v.len() + 8 || !self.live() {
                return;
            }
            let nc = self.nets[net].clone();
            for vi in 0..nc.v.len() {
                if !self.live() {
                    return;
                }
                let v = nc.v[vi].clone();
                if v.fixed {
                    continue;
                }
                let pk = knm(v.xy);
                // (a) the via alone
                if !self.failed.contains(&(net.into(), "via-drop", pk.0, pk.1, 0)) {
                    if self.commit(net, Cand { rm_v: vec![vi], ..Default::default() }, "via-drop") {
                        continue 'again;
                    }
                    self.failed.insert((net.into(), "via-drop", pk.0, pk.1, 0));
                }
                // chains that end on the via, per layer
                let chains = self.chains(net, &nc);
                let mut by_l: BTreeMap<usize, Vec<&Chain>> = BTreeMap::new();
                for ch in &chains {
                    let ends = [ch.pts[0], *ch.pts.last().unwrap()];
                    if ends.iter().any(|&e| dist(e, v.xy) <= v.d / 2.0 + 1e-6) && v.span.contains(&ch.l) {
                        by_l.entry(ch.l).or_default().push(ch);
                    }
                }
                // (c) one side's chains to the other layer, same geometry
                if by_l.len() == 2 {
                    let ls: Vec<usize> = by_l.keys().cloned().collect();
                    for (from, to) in [(ls[1], ls[0]), (ls[0], ls[1])] {
                        if !self.routing.contains(&to) || self.failed.contains(&(net.into(), "via-layer", pk.0, pk.1, from as i64)) {
                            continue;
                        }
                        let mut c = Cand { rm_v: vec![vi], ..Default::default() };
                        for ch in &by_l[&from] {
                            c.rm_t.extend(ch.tr.iter().cloned());
                            for w in ch.pts.windows(2) {
                                c.add_t.push(Tr { a: w[0], b: w[1], l: to, w: ch.w, mid: None, orig: None, fixed: false });
                            }
                        }
                        c.rm_t.sort_unstable();
                        c.rm_t.dedup();
                        if self.commit(net, c, "via-layer") {
                            continue 'again;
                        }
                        self.failed.insert((net.into(), "via-layer", pk.0, pk.1, from as i64));
                    }
                }
                // (b) maze re-route of what the via and its chains joined
                if self.opt.maze && !by_l.is_empty() && !self.failed.contains(&(net.into(), "via-maze", pk.0, pk.1, 0)) {
                    let mut rm_t: Vec<usize> = by_l.values().flat_map(|cs| cs.iter().flat_map(|c| c.tr.iter().cloned())).collect();
                    rm_t.sort_unstable();
                    rm_t.dedup();
                    if self.maze_replace(net, rm_t, vec![vi], true, "via-maze") {
                        continue 'again;
                    }
                    self.failed.insert((net.into(), "via-maze", pk.0, pk.1, 0));
                }
            }
            return;
        }
    }

    // -------------------------------------------------------------------------------------------- maze

    /// Remove tracks `rm_t` and vias `rm_v` of `net` and join again, with a Lee maze in a window around them, the
    /// pieces of the one connected group that the removal split. `vias`: the maze may place vias (at a cost above
    /// any detour in the window).
    fn maze_replace(&mut self, net: &str, rm_t: Vec<usize>, rm_v: Vec<usize>, vias: bool, tag: &'static str) -> bool {
        if self.routing.is_empty() {
            return false;
        }
        let nc = self.nets[net].clone();
        let probe = Cand { rm_t: rm_t.clone(), rm_v: rm_v.clone(), ..Default::default() };
        let rest = nc.with(&probe);
        let before = self.part(net);
        let items = self.items(net, &rest);
        self.ctx.budget.spend(4 * items.len() as u64 + 1);
        let lab = labels(&items);
        let nf = before.len();
        // the before-group the removal split, and its pieces after
        let mut split: Option<usize> = None;
        let mut m: BTreeMap<usize, usize> = BTreeMap::new();
        for i in 0..nf {
            match m.get(&before[i]) {
                Some(&a) if a != lab[i] => {
                    split = Some(before[i]);
                    break;
                }
                Some(_) => {}
                None => {
                    m.insert(before[i], lab[i]);
                }
            }
        }
        let Some(g0) = split else {
            // nothing split: the plain removal (rarely better than what via-drop already tried)
            return self.commit(net, probe, tag);
        };
        let pieces: BTreeSet<usize> = (0..nf).filter(|&i| before[i] == g0).map(|i| lab[i]).collect();
        if pieces.len() > 4 {
            return false;
        }
        // window: the removed copper, grown
        let rpts: Vec<P> = rm_t.iter().flat_map(|&i| [nc.t[i].a, nc.t[i].b]).chain(rm_v.iter().map(|&i| nc.v[i].xy)).collect();
        if rpts.is_empty() {
            return false;
        }
        let bb = bbox_pts(rpts.into_iter());
        let w = self.rules.width(net);
        let pitch = (w + self.rules.clr(net, "")) / 2.0;
        let grow = (8.0 * pitch).max(0.25 * ((bb[2] - bb[0]).max(bb[3] - bb[1])));
        let ob = self.ctx_board_bbox();
        let win = [(bb[0] - grow).max(ob[0]), (bb[1] - grow).max(ob[1]), (bb[2] + grow).min(ob[2]), (bb[3] + grow).min(ob[3])];
        if win[2] <= win[0] || win[3] <= win[1] {
            return false;
        }
        let cells = ((win[2] - win[0]) / pitch + 2.0) * ((win[3] - win[1]) / pitch + 2.0) * self.routing.len() as f64;
        if cells > 2.0e6 {
            return false;
        }
        // obstacles near the window: the board's, without this net's tracks / vias, plus its live copper and the
        // round's new copper of other nets
        let reach = self.obs.max_r + self.obs.max_clr + w + 1.0;
        let mut loc: Vec<Item> = self
            .obs_tree
            .locate_in_envelope_intersecting(&env(win, reach))
            .map(|e| e.data)
            .collect::<BTreeSet<usize>>()
            .into_iter()
            .map(|i| &self.obs.items[i])
            .filter(|it| !(it.net == net && it.refd.is_empty() && matches!(it.kind, IKind::Track | IKind::Via | IKind::Hole)))
            .cloned()
            .collect();
        for it in &items {
            if it.refd.is_empty() && matches!(it.kind, IKind::Track | IKind::Via) {
                loc.push(it.clone());
            }
        }
        for v in &rest.v {
            loc.push(Item { shape: Shape::Point(v.xy), r: v.drill / 2.0, net: net.into(), layer: None, kind: IKind::Hole, refd: String::new(), tag: Some("via".into()), clr: None });
        }
        for (m, ar) in &self.added {
            if m == net {
                continue;
            }
            for s in &ar.segs {
                let b2 = bbox_pts([s.a, s.b].into_iter());
                if b2[2] < win[0] - reach || b2[0] > win[2] + reach || b2[3] < win[1] - reach || b2[1] > win[3] + reach {
                    continue;
                }
                if let Some(l) = self.layers.iter().position(|x| *x == s.layer) {
                    loc.push(Item { shape: Shape::seg(s.a, s.b), r: s.w / 2.0, net: m.clone(), layer: Some(l), kind: IKind::Track, refd: String::new(), tag: None, clr: None });
                }
            }
            for v in &ar.vias {
                if v.xy.0 < win[0] - reach || v.xy.0 > win[2] + reach || v.xy.1 < win[1] - reach || v.xy.1 > win[3] + reach {
                    continue;
                }
                for l in 0..self.layers.len() {
                    loc.push(Item { shape: Shape::Point(v.xy), r: v.d / 2.0, net: m.clone(), layer: Some(l), kind: IKind::Via, refd: String::new(), tag: None, clr: None });
                }
                loc.push(Item { shape: Shape::Point(v.xy), r: v.drill / 2.0, net: m.clone(), layer: None, kind: IKind::Hole, refd: String::new(), tag: None, clr: None });
            }
        }
        // the board edge: only its segments near the window. The grid blocks cells within the copper-to-edge band
        // of them, which separates the inside from the outside within the window (the terminals are inside), so the
        // point-in-outline test of every cell is not needed; the exact check (`legal`) uses the full outline anyway
        let clear = self.rules.copper_edge + w + 2.0 * pitch + 1e-3;
        let mut edge: Vec<Shape> = vec![];
        for e in &self.template.edge {
            if let Shape::Line(v) = e {
                for q in v.windows(2) {
                    let b2 = bbox_pts([q[0], q[1]].into_iter());
                    if b2[2] >= win[0] - clear && b2[0] <= win[2] + clear && b2[3] >= win[1] - clear && b2[1] <= win[3] + clear {
                        edge.push(Shape::Line(vec![q[0], q[1]]));
                    }
                }
            }
        }
        let plane_cells = cells / self.routing.len().max(1) as f64;
        let cost = 20 * loc.len() as u64 + cells as u64 + (plane_cells * edge.len() as f64 / 4.0) as u64 + self.template.edge.len() as u64;
        if !self.afford(cost) {
            return false;
        }
        let mut lo = self.template.clone();
        lo.edge = edge;
        lo.inside.clear();
        lo.keepouts.retain(|(gs, _)| {
            gs.iter().any(|g| {
                let (x0, y0, x1, y1) = g.bbox();
                x1 >= win[0] - reach && x0 <= win[2] + reach && y1 >= win[1] - reach && y0 <= win[3] + reach
            })
        });
        lo.add(loc);
        let names: Vec<String> = self.routing.iter().map(|&l| self.layers[l].clone()).collect();
        let mut g = Grid::new(win, &self.rules, &lo, &[net.to_string()], &names, None);
        if !vias || !self.rules.via_type_ok("through") {
            for vm in g.vmask.iter_mut() {
                vm.iter_mut().for_each(|v| *v = BLOCK);
            }
        }
        let (k, ni) = (g.cls_of[net], g.ni[net]);
        let mut mz = Maze::new(&g);
        // terminal cells of each piece
        let mut comps: Vec<Vec<usize>> = vec![];
        for p in &pieces {
            let mut cs: BTreeSet<usize> = BTreeSet::new();
            for (i, it) in items.iter().enumerate() {
                if lab[i] != *p || it.kind == IKind::Hole || it.layer.is_none() {
                    continue;
                }
                let Some(li) = g.lmap.iter().position(|&x| Some(x) == it.layer) else { continue };
                cs.extend(g.copper_cells(it, li).into_iter().filter(|&f| mz.usable(k, ni, f)));
            }
            if cs.is_empty() {
                return false;
            }
            comps.push(cs.into_iter().collect());
        }
        let via_cost = if vias { 2.0 * (g.nx + g.ny) as f64 } else { 1e9 };
        let mut tree: Vec<usize> = comps.remove(0);
        let mut paths = vec![];
        while !comps.is_empty() {
            for c in &comps {
                c.iter().for_each(|&f| mz.tgt[f] = true);
            }
            let path = mz.search(k, ni, &tree, via_cost, self.ctx);
            for c in &comps {
                c.iter().for_each(|&f| mz.tgt[f] = false);
            }
            let Some(path) = path else { return false };
            let end = *path.last().unwrap();
            let Some(j) = comps.iter().position(|c| c.contains(&end)) else { return false };
            tree.extend(path.iter().cloned());
            tree.extend(comps.remove(j));
            paths.push(path);
        }
        let route = realise(&g, k, &paths);
        let mut c = probe;
        for s in &route.segs {
            let Some(l) = self.layers.iter().position(|x| *x == s.layer) else { return false };
            c.add_t.push(Tr { a: s.a, b: s.b, l, w: s.w, mid: None, orig: None, fixed: false });
        }
        let all: Vec<usize> = (0..self.layers.len()).collect();
        for v in &route.vias {
            c.add_v.push(Vi { xy: v.xy, d: v.d, drill: v.drill, span: all.clone(), orig: None, fixed: false });
        }
        drop(mz);
        self.commit(net, c, tag)
    }

    fn ctx_board_bbox(&self) -> [f64; 4] {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for s in &self.template.edge {
            let (x0, y0, x1, y1) = s.bbox();
            b = [b[0].min(x0), b[1].min(y0), b[2].max(x1), b[3].max(y1)];
        }
        if !b[0].is_finite() {
            return [-1e6, -1e6, 1e6, 1e6];
        }
        b
    }

    // -------------------------------------------------------------------------------------------- straighten

    /// greedy 45 degree shortcuts on every chain of `net`, then detour re-routes and dangling chains
    fn straighten_net(&mut self, net: &str) {
        const JMAX: usize = 24;
        let mut guard = 0;
        'again: loop {
            guard += 1;
            if guard > 4 * self.nets[net].t.len() + 8 || !self.live() {
                return;
            }
            let nc = self.nets[net].clone();
            let chains = self.chains(net, &nc);
            for ch in &chains {
                let k = ch.tr.len();
                // dangling chain: one end touches nothing but this chain
                let dangling = |p: P| {
                    let kp = knm(p);
                    nc.t.iter().filter(|t| t.l == ch.l && (knm(t.a) == kp || knm(t.b) == kp)).count() == 1 && !Self::at_via(&nc, p, ch.l) && !self.in_fixed(net, p, ch.l)
                };
                if dangling(ch.pts[0]) || dangling(ch.pts[k]) {
                    let pk = knm(ch.pts[0]);
                    if !self.failed.contains(&(net.into(), "prune", pk.0, pk.1, ch.l as i64)) {
                        if self.commit(net, Cand { rm_t: ch.tr.clone(), ..Default::default() }, "prune") {
                            continue 'again;
                        }
                        self.failed.insert((net.into(), "prune", pk.0, pk.1, ch.l as i64));
                    }
                }
                if k < 2 {
                    continue;
                }
                for i in 0..k - 1 {
                    let pk = knm(ch.pts[i]);
                    if self.failed.contains(&(net.into(), "shortcut", pk.0, pk.1, knm(*ch.pts.last().unwrap()).0)) {
                        continue;
                    }
                    for j in (i + 2..=(i + JMAX).min(k)).rev() {
                        if !self.live() {
                            return;
                        }
                        for df in [true, false] {
                            let q = path45(ch.pts[i], ch.pts[j], df);
                            let q: Vec<P> = q.into_iter().map(snap_pt).collect();
                            let mut c = Cand { rm_t: ch.tr[i..j].to_vec(), ..Default::default() };
                            for w in q.windows(2) {
                                if dist(w[0], w[1]) > 1e-9 {
                                    c.add_t.push(Tr { a: w[0], b: w[1], l: ch.l, w: ch.w, mid: None, orig: None, fixed: false });
                                }
                            }
                            // a shortcut that keeps the geometry is no shortcut
                            if c.add_t.len() >= j - i {
                                continue;
                            }
                            if self.commit(net, c, "shortcut") {
                                continue 'again;
                            }
                        }
                    }
                    self.failed.insert((net.into(), "shortcut", pk.0, pk.1, knm(*ch.pts.last().unwrap()).0));
                }
            }
            // detours: a chain much longer than the 45 degree distance of its ends, re-routed without vias
            if self.opt.maze {
                for ch in &chains {
                    let (a, b) = (ch.pts[0], *ch.pts.last().unwrap());
                    let (dx, dy) = ((a.0 - b.0).abs(), (a.1 - b.1).abs());
                    let d45 = dx.max(dy) + (std::f64::consts::SQRT_2 - 1.0) * dx.min(dy);
                    let len: f64 = ch.pts.windows(2).map(|w| dist(w[0], w[1])).sum();
                    if ch.tr.len() < 3 || len <= 1.25 * d45 + 2.0 * ch.w {
                        continue;
                    }
                    let pk = knm(a);
                    if self.failed.contains(&(net.into(), "detour", pk.0, pk.1, knm(b).0)) || !self.live() {
                        continue;
                    }
                    if self.maze_replace(net, ch.tr.clone(), vec![], false, "detour") {
                        continue 'again;
                    }
                    self.failed.insert((net.into(), "detour", pk.0, pk.1, knm(b).0));
                }
            }
            return;
        }
    }

    // -------------------------------------------------------------------------------------------- rubber band

    /// pull every chain of `net` taut (module doc, `rubber-band`)
    fn rubber_band_net(&mut self, net: &str) {
        const JMAX: usize = 32;
        const TS: [f64; 4] = [1.0, 0.5, 0.25, 0.125];
        let mut guard = 0;
        'again: loop {
            guard += 1;
            if guard > 8 * self.nets[net].t.len() + 16 || !self.live() {
                return;
            }
            let nc = self.nets[net].clone();
            let chains = self.chains(net, &nc);
            let mk = |a: P, b: P, ch: &Chain| Tr { a, b, l: ch.l, w: ch.w, mid: None, orig: None, fixed: false };
            for ch in &chains {
                let k = ch.tr.len();
                if k < 2 {
                    continue;
                }
                let last = knm(ch.pts[k]);
                // (a) straight shortcuts, farthest first
                for i in 0..k - 1 {
                    let pk = knm(ch.pts[i]);
                    let key = (net.to_string(), "rb-shortcut", pk.0, pk.1, last.0.wrapping_mul(31).wrapping_add(last.1));
                    if self.failed.contains(&key) {
                        continue;
                    }
                    for j in (i + 2..=(i + JMAX).min(k)).rev() {
                        if !self.live() {
                            return;
                        }
                        let (a, b) = (ch.pts[i], ch.pts[j]);
                        if dist(a, b) <= 1e-9 {
                            continue;
                        }
                        let c = Cand { rm_t: ch.tr[i..j].to_vec(), add_t: vec![mk(a, b, ch)], ..Default::default() };
                        if self.commit(net, c, "rb-shortcut") {
                            continue 'again;
                        }
                    }
                    self.failed.insert(key);
                }
                // (b) vertex slides toward the chord of the neighbours
                for i in 1..k {
                    let (p0, p, p1) = (ch.pts[i - 1], ch.pts[i], ch.pts[i + 1]);
                    let pk = knm(p);
                    let key = (net.to_string(), "rb-slide", pk.0, pk.1, ch.l as i64);
                    if self.failed.contains(&key) {
                        continue;
                    }
                    let q = closest_on_seg(p, p0, p1);
                    if dist(p, q) > 1e-4 {
                        for t in TS {
                            if !self.live() {
                                return;
                            }
                            let np = snap_pt((p.0 + t * (q.0 - p.0), p.1 + t * (q.1 - p.1)));
                            if knm(np) == pk || dist(np, p0) <= 1e-9 || dist(np, p1) <= 1e-9 {
                                continue;
                            }
                            let c = Cand { rm_t: vec![ch.tr[i - 1], ch.tr[i]], add_t: vec![mk(p0, np, ch), mk(np, p1, ch)], ..Default::default() };
                            if self.commit(net, c, "rb-slide") {
                                continue 'again;
                            }
                        }
                    }
                    self.failed.insert(key);
                }
            }
            return;
        }
    }

    // -------------------------------------------------------------------------------------------- skew

    fn worst_pair(&self) -> Option<(String, String, f64)> {
        let mut best: Option<(String, String, f64)> = None;
        for (p, n) in &self.pairs {
            let s = (self.len_of(p, None) - self.len_of(n, None)).abs();
            if best.as_ref().map(|b| s > b.2).unwrap_or(true) {
                let (long, short) = if self.len_of(p, None) >= self.len_of(n, None) { (p, n) } else { (n, p) };
                best = Some((long.clone(), short.clone(), s));
            }
        }
        best
    }

    fn skew_tune(&mut self) {
        for _ in 0..64 {
            if !self.live() {
                return;
            }
            let Some((long, short, s)) = self.worst_pair() else { return };
            if s < 1e-4 {
                return;
            }
            let k0 = self.tot;
            if self.nets.contains_key(&long) {
                self.straighten_net(&long);
            }
            if self.nets.contains_key(&short) && !better(&self.tot, &k0) {
                self.bump(&short);
            }
            if !better(&self.tot, &k0) {
                return;
            }
        }
    }

    /// one bump on a straight track of `net` (the shorter member of the worst pair); true if one was kept
    fn bump(&mut self, net: &str) -> bool {
        let nc = self.nets[net].clone();
        let Some((long, _, s)) = self.worst_pair() else { return false };
        let clr = self.rules.clr(net, "");
        let mut ts: Vec<usize> = (0..nc.t.len()).filter(|&i| !nc.t[i].fixed && nc.t[i].mid.is_none()).collect();
        self.ctx.event(&self.opt.name, "bump", serde_json::json!({"long": long, "short": net, "skew": s, "tracks": nc.t.len(), "mutable": ts.len(),
            "longest": ts.iter().map(|&i| dist(nc.t[i].a, nc.t[i].b)).fold(0.0, f64::max)}));
        // longest first, ties by index
        ts.sort_by(|&a, &b| dist(nc.t[b].a, nc.t[b].b).partial_cmp(&dist(nc.t[a].a, nc.t[a].b)).unwrap().then(a.cmp(&b)));
        for &i in ts.iter().take(12) {
            let t = &nc.t[i];
            let bw = 2.0 * (t.w + clr);
            let len = dist(t.a, t.b);
            if len < bw + 2.0 * t.w {
                continue;
            }
            let u = ((t.b.0 - t.a.0) / len, (t.b.1 - t.a.1) / len);
            let n = (-u.1, u.0);
            let mid = ((t.a.0 + t.b.0) / 2.0, (t.a.1 + t.b.1) / 2.0);
            let mut h = s / 2.0;
            while h >= (t.w / 4.0).min(s / 2.0) && self.live() {
                for side in [1.0, -1.0] {
                    let p1 = snap_pt((mid.0 - u.0 * bw / 2.0, mid.1 - u.1 * bw / 2.0));
                    let p4 = snap_pt((mid.0 + u.0 * bw / 2.0, mid.1 + u.1 * bw / 2.0));
                    let p2 = snap_pt((p1.0 + side * n.0 * h, p1.1 + side * n.1 * h));
                    let p3 = snap_pt((p4.0 + side * n.0 * h, p4.1 + side * n.1 * h));
                    let pts = [t.a, p1, p2, p3, p4, t.b];
                    let mut c = Cand { rm_t: vec![i], ..Default::default() };
                    for w in pts.windows(2) {
                        c.add_t.push(Tr { a: w[0], b: w[1], l: t.l, w: t.w, mid: None, orig: None, fixed: false });
                    }
                    if self.commit(net, c, "bump") {
                        return true;
                    }
                }
                h /= 2.0;
            }
        }
        false
    }

    // -------------------------------------------------------------------------------------------- output

    fn edits(&self, m: &Model) -> Option<Edits> {
        let mut rip: Vec<String> = vec![];
        let mut routes = Routes::new();
        let mut any = false;
        for (net, nc) in &self.nets {
            let keep_t: BTreeSet<usize> = nc.t.iter().filter_map(|t| t.orig).collect();
            let keep_v: BTreeSet<usize> = nc.v.iter().filter_map(|v| v.orig).collect();
            for (i, t) in m.tracks.iter().enumerate().filter(|(_, t)| &t.net == net) {
                if !keep_t.contains(&i) {
                    rip.push(t.uuid.clone()?);
                    any = true;
                }
            }
            for (i, v) in m.vias.iter().enumerate().filter(|(_, v)| &v.net == net) {
                if !keep_v.contains(&i) {
                    rip.push(v.uuid.clone()?);
                    any = true;
                }
            }
            let segs: Vec<Seg> = nc.t.iter().filter(|t| t.orig.is_none()).map(|t| Seg { layer: self.layers[t.l].clone(), a: t.a, b: t.b, w: t.w }).collect();
            let vias: Vec<NewVia> = nc.v.iter().filter(|v| v.orig.is_none()).map(|v| NewVia { xy: v.xy, d: v.d, drill: v.drill, layers: None }).collect();
            if !segs.is_empty() || !vias.is_empty() {
                any = true;
                routes.insert(net.clone(), NetRoute { segs, vias });
            }
        }
        any.then(|| Edits { engine: "post-opt".into(), rip_mode: "none".into(), rip_uuids: rip, routes, no_merge: true, ..Default::default() })
    }
}

impl PostOpt {
    fn round(&self, b: &Board, ctx: &Ctx, cnt: Counts, reserve: u64) -> (Option<Board>, Counts, usize) {
        let mut e = Eng::new(b, ctx, self, cnt, reserve);
        let acc0: u64 = e.cnt.accepted.values().sum();
        let nets: Vec<String> = e.nets.iter().filter(|(_, nc)| nc.t.iter().any(|t| !t.fixed) || nc.v.iter().any(|v| !v.fixed)).map(|(n, _)| n.clone()).collect();
        if self.vias {
            for n in &nets {
                if !e.live() {
                    break;
                }
                e.via_moves(n);
            }
        }
        if self.skew {
            e.skew_tune();
        }
        if self.straighten {
            // nets of the worst pair are left to skew-tune (shortening the shorter member would add skew)
            for n in &nets {
                if !e.live() {
                    break;
                }
                e.straighten_net(n);
            }
        }
        if self.rubber_band {
            for n in &nets {
                if !e.live() {
                    break;
                }
                e.rubber_band_net(n);
            }
        }
        let acc: u64 = e.cnt.accepted.values().sum::<u64>() - acc0;
        let out = if acc > 0 { e.edits(b.model()).and_then(|ed| b.try_apply(&ed).ok()) } else { None };
        (out, e.cnt, acc as usize)
    }
}

impl Stage for PostOpt {
    fn name(&self) -> &str {
        &self.name
    }
    fn kind(&self) -> Kind {
        Kind::Post
    }
    fn run(&self, b: &Board, ctx: &Ctx) -> anyhow::Result<Board> {
        let m = b.model();
        if m.tracks.is_empty() && m.vias.is_empty() {
            return Ok(b.clone());
        }
        let s_in = score::fast(b, ctx);
        // the final check scores the output once more
        let reserve = cost_units(b) + cost_units(b) / 4;
        let mut cur = b.clone();
        let mut cnt = Counts::default();
        let mut rounds = 0;
        for _ in 0..self.max_rounds {
            if ctx.budget.exhausted() || ctx.budget.remaining() <= reserve + cost_units(&cur) {
                break;
            }
            rounds += 1;
            let (out, c2, acc) = self.round(&cur, ctx, cnt, reserve);
            cnt = c2;
            match out {
                Some(o) if acc > 0 => cur = o,
                _ => break,
            }
        }
        if cur.hash() == b.hash() {
            ctx.event(&self.name, "polish", serde_json::json!({"rounds": rounds, "tried": cnt.tried, "accepted": cnt.accepted, "kept": false}));
            return Ok(b.clone());
        }
        let s_out = score::fast(&cur, ctx);
        let worse_net = s_out.per_net.iter().any(|(n, u)| *u > s_in.per_net.get(n).copied().unwrap_or(0));
        let ok = s_out.unrouted <= s_in.unrouted && !worse_net && s_out.cmp(&s_in) != std::cmp::Ordering::Greater;
        ctx.event(
            &self.name,
            "polish",
            serde_json::json!({"rounds": rounds, "tried": cnt.tried, "accepted": cnt.accepted, "kept": ok,
                "before": {"vias": s_in.vias, "skew": s_in.skew, "bends": s_in.bends, "length": s_in.length, "unrouted": s_in.unrouted},
                "after": {"vias": s_out.vias, "skew": s_out.skew, "bends": s_out.bends, "length": s_out.length, "unrouted": s_out.unrouted}}),
        );
        Ok(if ok { cur } else { b.clone() })
    }
}

// ------------------------------------------------------------------------------------------------ tests

#[cfg(test)]
mod tests {
    use super::*;
    use crate::zoo::fixtures;
    use serde_json::json;

    fn tracks(v: serde_json::Value) -> Vec<Track> {
        serde_json::from_value(v).unwrap()
    }

    fn run(stage: &PostOpt, m: Model) -> (Board, Board) {
        let b = Board::new(m);
        let ctx = Ctx::plain(0);
        let out = stage.run(&b, &ctx).unwrap();
        let (_, ev) = crate::zoo::guard::legality(&b, &out, &ctx.rules(&out));
        assert!(ev.is_empty(), "illegal: {ev:?}");
        (b, out)
    }

    fn sc(b: &Board) -> score::Score {
        (*score::fast(b, &Ctx::plain(0))).clone()
    }

    /// SIG1 of `two_nets` (pads at (10.825, 10) and (19.175, 10), F.Cu) routed F -> via -> B -> via -> F
    fn via_detour() -> Model {
        let mut m = fixtures::two_nets();
        m.tracks = tracks(json!([
            {"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [12.0, 10.0], "w": 0.2},
            {"net": "SIG1", "layer": "B.Cu", "a": [12.0, 10.0], "b": [18.0, 10.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [18.0, 10.0], "b": [19.175, 10.0], "w": 0.2}
        ]));
        m.vias = serde_json::from_value(json!([
            {"net": "SIG1", "x": 12.0, "y": 10.0, "d": 0.6, "drill": 0.3, "type": "through", "top": "F.Cu", "bot": "B.Cu"},
            {"net": "SIG1", "x": 18.0, "y": 10.0, "d": 0.6, "drill": 0.3, "type": "through", "top": "F.Cu", "bot": "B.Cu"}
        ]))
        .unwrap();
        m
    }

    /// Evidence harness (not part of the suite): `POLISH_EV_BOARDS` = comma-separated model JSONs,
    /// `POLISH_EV_ALGOS` (default `incumbent-v2,tile-solve+w,line-probe+w`), `POLISH_EV_OUT` = JSON-lines file,
    /// `POLISH_EV_BUDGET` (2e8; the polish gets a tenth of it on top), `POLISH_EV_PAR` (4). Each router run and the
    /// polish run of its output are guarded arena runs (`arena::run_one`).
    #[test]
    #[ignore]
    fn evidence() {
        use crate::zoo::arena::{run_one, wrap_entries, RunCfg, STD_WRAP};
        use crate::zoo::registry::registry;
        use rayon::prelude::*;
        let Ok(boards) = std::env::var("POLISH_EV_BOARDS") else { return };
        let algos = std::env::var("POLISH_EV_ALGOS").unwrap_or_else(|_| "incumbent-v2,tile-solve+w,line-probe+w".into());
        let out = std::env::var("POLISH_EV_OUT").unwrap();
        let budget: f64 = std::env::var("POLISH_EV_BUDGET").ok().and_then(|s| s.parse().ok()).unwrap_or(2e8);
        let par: usize = std::env::var("POLISH_EV_PAR").ok().and_then(|s| s.parse().ok()).unwrap_or(4);
        let reg = registry();
        let mut entries = vec![];
        for a in algos.split(',') {
            match a.strip_suffix("+w") {
                Some(base) => entries.extend(wrap_entries(&[reg.get(base).unwrap()], STD_WRAP).unwrap()),
                None => entries.push(reg.get(a).unwrap().clone()),
            }
        }
        let polish = reg.get("polish").unwrap().clone();
        let rc = RunCfg { cfg: Arc::new(crate::config::Config::default()), budget: budget as u64, wall_s: Some(180.0), never_worse: crate::zoo::guard::NeverWorse::Soft };
        let rp = RunCfg { budget: (budget / 10.0) as u64, ..rc.clone() };
        let jobs: Vec<(String, usize)> = boards.split(',').flat_map(|p| (0..entries.len()).map(move |i| (p.to_string(), i))).collect();
        let pool = rayon::ThreadPoolBuilder::new().num_threads(par).build().unwrap();
        let rows: Vec<serde_json::Value> = pool.install(|| {
            jobs.par_iter()
                .map(|(p, i)| {
                    let b = Board::load(std::path::Path::new(p)).unwrap();
                    let e = &entries[*i];
                    let ir = Arc::new(crate::zoo::IrCache::new());
                    let (r1, routed, _) = run_one(e, p, &b, 0, &rc, &ir);
                    let ir2 = Arc::new(crate::zoo::IrCache::new());
                    let (r2, _, _) = run_one(&polish, p, &routed, 0, &rp, &ir2);
                    let ev: Vec<&serde_json::Value> = r2.log.iter().filter(|v| v["event"] == "polish" || v["event"] == "bump").collect();
                    let row = json!({"board": p, "algo": e.name, "before": r1.score, "after": r2.score, "wall_route": r1.wall_s, "wall_polish": r2.wall_s,
                        "polish_used": r2.used, "polish_budget": r2.budget, "guard_events": r2.events.len(), "regressed": r2.regressed, "polish": ev});
                    eprintln!("{} {}: vias {} -> {}, bends {} -> {}", p, e.name, r1.score.vias, r2.score.vias, r1.score.bends, r2.score.bends);
                    row
                })
                .collect()
        });
        let s: String = rows.iter().map(|r| format!("{r}\n")).collect();
        std::fs::write(out, s).unwrap();
    }

    #[test]
    fn via_min_moves_a_via_to_via_chain_to_one_layer() {
        let (b, out) = run(&PostOpt::via_min(), via_detour());
        let (s0, s1) = (sc(&b), sc(&out));
        assert_eq!(s0.unrouted, 0);
        assert_eq!(s1.unrouted, 0);
        assert_eq!((s0.vias, s1.vias), (2, 0), "{:?}", out.model().tracks);
    }

    #[test]
    fn input_copper_is_kept_unless_all() {
        // KiCad-like uuids: copper of the input board
        let mut m = via_detour();
        for (i, t) in m.tracks.iter_mut().enumerate() {
            t.uuid = Some(format!("00000000-0000-4000-8000-00000000000{i}"));
        }
        for (i, v) in m.vias.iter_mut().enumerate() {
            v.uuid = Some(format!("00000000-0000-4000-8000-00000000001{i}"));
        }
        let (b, out) = run(&PostOpt::via_min(), m.clone());
        assert_eq!(b.hash(), out.hash());
        let (_, out) = run(&PostOpt::polish_all(), m);
        assert_eq!(sc(&out).vias, 0);
    }

    #[test]
    fn a_needed_via_stays() {
        // the B.Cu chain crosses a foreign F.Cu track: it cannot move to F.Cu and the vias are needed
        let mut m = via_detour();
        m.tracks.extend(tracks(json!([{"net": "FAST_A", "layer": "F.Cu", "a": [15.0, 5.0], "b": [15.0, 15.0], "w": 0.2, "locked": true}])));
        let (b, out) = run(&PostOpt::polish(), m);
        let (s0, s1) = (sc(&b), sc(&out));
        assert_eq!(s1.unrouted, s0.unrouted);
        assert_eq!(s1.vias, 2);
    }

    #[test]
    fn straighten_removes_a_staircase() {
        let mut m = fixtures::two_nets();
        // SIG1 from (10.825, 10) to (19.175, 10) with a staircase detour through y = 12
        m.tracks = tracks(json!([
            {"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [12.0, 10.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [12.0, 10.0], "b": [12.0, 11.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [12.0, 11.0], "b": [13.0, 11.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [13.0, 11.0], "b": [13.0, 12.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [13.0, 12.0], "b": [17.0, 12.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [17.0, 12.0], "b": [17.0, 10.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [17.0, 10.0], "b": [19.175, 10.0], "w": 0.2}
        ]));
        let (b, out) = run(&PostOpt::straighten(), m);
        let (s0, s1) = (sc(&b), sc(&out));
        assert_eq!(s1.unrouted, 0);
        assert!(s1.bends < s0.bends, "bends {} -> {}", s0.bends, s1.bends);
        assert!(s1.length < s0.length);
    }

    /// SIG1 of `two_nets` routed around an L-shaped detour through y = 12 and y = 14
    fn detour_net() -> Model {
        let mut m = fixtures::two_nets();
        m.tracks = tracks(json!([
            {"net": "SIG1", "layer": "F.Cu", "a": [10.825, 10.0], "b": [12.0, 11.175], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [12.0, 11.175], "b": [12.0, 14.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [12.0, 14.0], "b": [17.0, 14.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [17.0, 14.0], "b": [17.0, 12.0], "w": 0.2},
            {"net": "SIG1", "layer": "F.Cu", "a": [17.0, 12.0], "b": [19.175, 10.0], "w": 0.2}
        ]));
        m
    }

    /// connected components of the pads of every net through its copper (independent of the engine's `labels`)
    fn pad_groups(m: &Model) -> BTreeMap<String, usize> {
        let b = Board::new(m.clone());
        let s = sc(&b);
        s.per_net.into_iter().collect()
    }

    #[test]
    fn rubber_band_pulls_a_detour_taut() {
        let (b, out) = run(&PostOpt::rubber_band(), detour_net());
        let (s0, s1) = (sc(&b), sc(&out));
        assert_eq!(s1.unrouted, 0);
        assert!(s1.bends < s0.bends, "bends {} -> {}", s0.bends, s1.bends);
        assert!(s1.length < s0.length - 3.0, "length {} -> {}", s0.length, s1.length);
        // the ends of the net are still on its pads
        let ends: BTreeSet<(i64, i64)> = out.model().tracks.iter().filter(|t| t.net == "SIG1").flat_map(|t| [knm(t.a), knm(t.b)]).collect();
        assert!(ends.contains(&knm((10.825, 10.0))) && ends.contains(&knm((19.175, 10.0))));
    }

    #[test]
    fn rubber_band_keeps_clearance_around_an_obstacle() {
        // a foreign pad (no net) sits on the straight line between the SIG1 pads: the band wraps it, never through it
        let mut m = detour_net();
        let mut f: crate::model::Footprint = serde_json::from_value(json!({"ref": "X1", "x": 15.0, "y": 10.5, "side": "F", "bbox": [14.0, 9.0, 16.0, 12.0],
            "pads": [{"num": "1", "net": "", "x": 15.0, "y": 10.5, "w": 2.0, "h": 3.0, "layers": ["F.Cu"], "type": "smd",
                      "poly": [[14.0, 9.0], [16.0, 9.0], [16.0, 12.0], [14.0, 12.0]]}]})).unwrap();
        f.locked = true;
        m.footprints.push(f);
        let (b, out) = run(&PostOpt::rubber_band(), m);
        let (s0, s1) = (sc(&b), sc(&out));
        assert_eq!(s1.unrouted, 0);
        assert!(s1.length < s0.length, "length {} -> {}", s0.length, s1.length);
        assert_eq!(pad_groups(out.model()), pad_groups(b.model()));
        // independent clearance check of every SIG1 track against the GND pad (clearance 0.2, half width 0.1)
        let pad = Shape::Poly(vec![(14.0, 9.0), (16.0, 9.0), (16.0, 12.0), (14.0, 12.0)], vec![]);
        for t in out.model().tracks.iter().filter(|t| t.net == "SIG1") {
            assert!(Shape::seg(t.a, t.b).distance(&pad) - 0.1 >= 0.2 - 1e-6, "{t:?}");
        }
    }

    #[test]
    fn rubber_band_is_deterministic_and_never_worse_on_fixtures() {
        for (name, m) in fixtures::all().into_iter().chain([("detour", detour_net())]) {
            let b = Board::new(m);
            let o1 = PostOpt::rubber_band().run(&b, &Ctx::plain(1)).unwrap();
            let o2 = PostOpt::rubber_band().run(&b, &Ctx::plain(7)).unwrap();
            assert_eq!(o1.hash(), o2.hash(), "{name}");
            assert!(sc(&o1).cmp(&sc(&b)) != std::cmp::Ordering::Greater, "{name}");
            assert_eq!(sc(&o1).per_net, sc(&b).per_net, "{name}");
        }
    }

    #[test]
    fn rubber_band_leaves_input_copper_alone() {
        // the same detour as input copper (KiCad uuids): not touched unless all_copper
        let mut m = detour_net();
        for (i, t) in m.tracks.iter_mut().enumerate() {
            t.uuid = Some(format!("00000000-0000-4000-8000-00000000000{i}"));
        }
        let b = Board::new(m);
        let out = PostOpt::rubber_band().run(&b, &Ctx::plain(0)).unwrap();
        assert_eq!(out.hash(), b.hash());
    }

    #[test]
    fn straighten_prunes_a_dangling_chain() {
        let mut m = fixtures::routed();
        m.tracks.extend(tracks(json!([{"net": "SIG1", "layer": "F.Cu", "a": [15.0, 10.0], "b": [15.0, 13.0], "w": 0.2}, {"net": "SIG1", "layer": "F.Cu", "a": [15.0, 13.0], "b": [16.0, 13.0], "w": 0.2}])));
        let (b, out) = run(&PostOpt::straighten(), m);
        assert!(sc(&out).length < sc(&b).length - 3.0);
        assert_eq!(sc(&out).unrouted, 0);
    }

    #[test]
    fn skew_tune_lengthens_the_shorter_member() {
        // pair D_P / D_N: D_P straight 8.35 mm, D_N with a detour of 4 mm
        let mut m = fixtures::two_nets();
        m.nets.insert("D_P".into(), m.nets["SIG1"].clone());
        m.nets.insert("D_N".into(), m.nets["SIG1"].clone());
        let pads = |y: f64, net: &str| json!({"ref": format!("R{net}"), "x": 15.0, "y": y, "side": "F", "bbox": [9.0, y - 0.6, 21.0, y + 0.6],
            "pads": [{"num": "1", "net": net, "x": 10.825, "y": y, "w": 0.8, "h": 0.95, "layers": ["F.Cu"], "type": "smd"},
                     {"num": "2", "net": net, "x": 19.175, "y": y, "w": 0.8, "h": 0.95, "layers": ["F.Cu"], "type": "smd"}]});
        m.footprints.push(serde_json::from_value(pads(16.0, "D_P")).unwrap());
        m.footprints.push(serde_json::from_value(pads(20.0, "D_N")).unwrap());
        m.tracks = tracks(json!([
            {"net": "D_P", "layer": "F.Cu", "a": [10.825, 16.0], "b": [19.175, 16.0], "w": 0.2},
            {"net": "D_N", "layer": "F.Cu", "a": [10.825, 20.0], "b": [13.0, 20.0], "w": 0.2},
            {"net": "D_N", "layer": "F.Cu", "a": [13.0, 20.0], "b": [13.0, 22.0], "w": 0.2},
            {"net": "D_N", "layer": "F.Cu", "a": [13.0, 22.0], "b": [17.0, 22.0], "w": 0.2},
            {"net": "D_N", "layer": "F.Cu", "a": [17.0, 22.0], "b": [17.0, 20.0], "w": 0.2},
            {"net": "D_N", "layer": "F.Cu", "a": [17.0, 20.0], "b": [19.175, 20.0], "w": 0.2}
        ]));
        let (b, out) = run(&PostOpt::skew_tune(), m);
        let (s0, s1) = (sc(&b), sc(&out));
        assert!((s0.skew - 4.0).abs() < 1e-3, "{}", s0.skew);
        assert!(s1.skew < 0.5, "skew {} -> {}", s0.skew, s1.skew);
        assert_eq!(s1.unrouted, s0.unrouted);
    }

    #[test]
    fn skew_tune_adds_a_bump_when_nothing_can_be_shortened() {
        // D_P straight over 14 mm, D_N straight over 8.35 mm: only a bump on D_N reduces the skew
        let mut m = fixtures::two_nets();
        m.nets.insert("D_P".into(), m.nets["SIG1"].clone());
        m.nets.insert("D_N".into(), m.nets["SIG1"].clone());
        let fp = |y: f64, net: &str, x1: f64| json!({"ref": format!("R{net}"), "x": 15.0, "y": y, "side": "F", "bbox": [6.0, y - 0.6, 24.0, y + 0.6],
            "pads": [{"num": "1", "net": net, "x": 8.0, "y": y, "w": 0.8, "h": 0.95, "layers": ["F.Cu"], "type": "smd"},
                     {"num": "2", "net": net, "x": x1, "y": y, "w": 0.8, "h": 0.95, "layers": ["F.Cu"], "type": "smd"}]});
        m.footprints.push(serde_json::from_value(fp(16.0, "D_P", 22.0)).unwrap());
        m.footprints.push(serde_json::from_value(fp(22.0, "D_N", 16.35)).unwrap());
        m.tracks = tracks(json!([
            {"net": "D_P", "layer": "F.Cu", "a": [8.0, 16.0], "b": [22.0, 16.0], "w": 0.2},
            {"net": "D_N", "layer": "F.Cu", "a": [8.0, 22.0], "b": [16.35, 22.0], "w": 0.2}
        ]));
        let (b, out) = run(&PostOpt::skew_tune(), m);
        let (s0, s1) = (sc(&b), sc(&out));
        assert!((s0.skew - 5.65).abs() < 1e-3, "{}", s0.skew);
        assert!(s1.skew < 0.1, "skew {} -> {}", s0.skew, s1.skew);
        assert_eq!(s1.bends, s0.bends + 4);
        assert_eq!(s1.unrouted, s0.unrouted);
    }

    #[test]
    fn deterministic_and_never_worse_on_fixtures() {
        for (name, m) in fixtures::all() {
            let b = Board::new(m);
            let o1 = PostOpt::polish().run(&b, &Ctx::plain(1)).unwrap();
            let o2 = PostOpt::polish().run(&b, &Ctx::plain(1)).unwrap();
            assert_eq!(o1.hash(), o2.hash(), "{name}");
            assert!(sc(&o1).cmp(&sc(&b)) != std::cmp::Ordering::Greater, "{name}");
        }
    }

    #[test]
    fn metrics_match_the_scorer() {
        let b = Board::new(via_detour());
        let ctx = Ctx::plain(0);
        let opt = PostOpt::polish();
        let e = Eng::new(&b, &ctx, &opt, Counts::default(), 0);
        let s = sc(&b);
        assert_eq!(e.tot.vias as usize, s.vias);
        assert_eq!(e.tot.bends as usize, s.bends);
        assert!((e.tot.len - s.length).abs() < 1e-3);
    }
}
