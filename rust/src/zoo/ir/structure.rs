//! IR: routing structure of a board detected from its geometry — differential pairs, buses, fly-by chains
//! (used by the `pair-route`, `bus-route` and `fly-by` stages, `zoo/stages/structured.rs`).
//!
//! Everything is derived from pads and footprints; net names are a weak hint only (one of several ways to confirm
//! a geometric pair candidate), net classes give the pair width / gap.
//!
//! * **Pads, adjacency.** Per footprint, a pad's neighbour distance `nn` is the distance to its nearest other pad
//!   of the footprint; pads `a`, `b` are *adjacent* when they share a copper layer and `|ab| <= 1.15 max(nn(a),
//!   nn(b))` (the pad pitch of that footprint, whatever it is).
//! * **Pair candidates.** Two signal nets, each with exactly one pad on footprints `A` and `B` (`A != B`), whose pads
//!   are adjacent on `A` and on `B` (necessary). A candidate is *accepted* when the names pair by P/N (`name`:
//!   `route::diffpair::detect`, `DP`/`DM`, or one P/N / +/- character apart, `GP3`/`GN3`) or both nets are in the
//!   same non-majority net class with a differential-pair gap in which every signal net has a pair candidate
//!   (`class`). Geometry alone (`iso`: the candidate is the
//!   only one of both nets) is recorded but not sufficient: on the train boards it accepted address / data bit
//!   neighbours, regulator feedback / supply pins and PLL supply pairs (most `iso`-only candidates were false).
//!   Accepted candidates are matched greedily (name first), a net in at most one pair. Width / gap: the net class `dp_width` / `dp_gap` when present, else the class track width and
//!   clearance; the gap is never below the clearance between the two nets.
//! * **Buses.** For every footprint pair `(A, B)`, the signal nets not in a pair or chain with exactly one pad on each.
//!   Pads are ordered by their projection on the principal axis of their pad set on each end; the longest
//!   subsequence that is monotone in both orders (increasing or decreasing) is the bus when it has at least
//!   `min_bus` nets. `planar`: the straight pad-to-pad chords of the members do not cross (one layer can hold the
//!   bus in order); otherwise the orders are reversed somewhere and the bus needs a layer change. `peripheral`:
//!   every member pad lies on the outer ring of its footprint's pad field (within one pad pitch of the pad
//!   bounding box) on both ends; a bus into the interior of an area array is left to escape routing.
//! * **Chains (fly-by)** (detected before buses). Signal nets not in a pair whose pads touch at least `min_chain_fps`
//!   IC-scale footprints (>= `CHAIN_MIN_PADS` pads; passives, resistor networks and small connectors are extra
//!   terminals and ignored), one
//!   pad on each; nets with the same footprint set form a group of at least `min_chain_nets`. The visiting order is
//!   the shortest open path over the footprint centres that starts at the footprint with the most pads (the
//!   controller of a fly-by topology): exhaustive for up to 7 footprints, nearest-neighbour beyond.

use std::collections::{BTreeMap, BTreeSet};

use crate::geom::{dist, segs_cross, P};
use crate::model::Model;
use crate::zoo::{derive, Board, Ctx, Ir};

/// A footprint takes part in a fly-by chain only with at least this many pads (controller / memory scale ICs):
/// with 4 (any multi-pin part) chains through connectors and 8-pad resistor networks were detected on the train
/// boards, and routing them as daisy chains cost the general router more than it gained.
pub const CHAIN_MIN_PADS: usize = 16;

#[derive(Clone, Debug, PartialEq)]
pub struct StructParams {
    pub min_bus: usize,
    pub min_chain_fps: usize,
    pub min_chain_nets: usize,
}

impl Default for StructParams {
    fn default() -> Self {
        StructParams { min_bus: 4, min_chain_fps: 3, min_chain_nets: 4 }
    }
}

/// A pad by (footprint index, pad index) into `Model::footprints`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PadId {
    pub fp: usize,
    pub pad: usize,
}

#[derive(Clone, Debug)]
pub struct Pair {
    pub p: String,
    pub n: String,
    /// pads of (p, n) on the first end footprint
    pub a: [PadId; 2],
    /// pads of (p, n) on the second end footprint
    pub b: [PadId; 2],
    pub w: f64,
    pub gap: f64,
    /// why it was accepted: "name", "iso", "class" (the class has a dp width / gap of its own)
    pub evidence: Vec<&'static str>,
}

#[derive(Clone, Debug)]
pub struct Bus {
    /// members, in pad order along end A
    pub nets: Vec<String>,
    pub a: Vec<PadId>,
    pub b: Vec<PadId>,
    pub planar: bool,
    pub peripheral: bool,
}

#[derive(Clone, Debug)]
pub struct Chain {
    pub nets: Vec<String>,
    /// footprints in visiting order
    pub fps: Vec<usize>,
    /// per net, its pad on each footprint of `fps` (same order)
    pub pads: Vec<Vec<PadId>>,
}

#[derive(Clone, Debug, Default)]
pub struct Structure {
    pub pairs: Vec<Pair>,
    pub buses: Vec<Bus>,
    pub chains: Vec<Chain>,
    /// pair candidates seen (geometric), before acceptance
    pub pair_candidates: usize,
}

impl Ir for Structure {
    type Params = StructParams;
    fn build(b: &Board, ctx: &Ctx, p: &StructParams) -> Structure {
        let rules = ctx.rules(b);
        detect(b.model(), &rules, p)
    }
}

pub fn pad_xy(m: &Model, id: PadId) -> P {
    let pd = &m.footprints[id.fp].pads[id.pad];
    (pd.x, pd.y)
}

/// Names that pair by a P/N suffix (weak hint).
pub fn names_pair(a: &str, b: &str) -> bool {
    let v = vec![a.to_string(), b.to_string()];
    if !crate::route::diffpair::detect(&v).is_empty() {
        return true;
    }
    for (x, y) in [(a, b), (b, a)] {
        if let (Some(s1), Some(s2)) = (x.strip_suffix("DP"), y.strip_suffix("DM")) {
            if s1 == s2 {
                return true;
            }
        }
    }
    // the same name but for one P/N (+/-) character not inside a word (`GP3`/`GN3`, `TXP_0`/`TXN_0`)
    let (ca, cb): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    if ca.len() == cb.len() {
        let diff: Vec<usize> = (0..ca.len()).filter(|&i| ca[i] != cb[i]).collect();
        if diff.len() == 1 {
            let i = diff[0];
            let pair = |x: char, y: char| matches!((x, y), ('P', 'N') | ('N', 'P') | ('+', '-') | ('-', '+') | ('p', 'n') | ('n', 'p'));
            let lower_word = |j: Option<&char>| j.map(|c| c.is_ascii_lowercase()).unwrap_or(false);
            if pair(ca[i], cb[i]) && !lower_word(if i > 0 { ca.get(i - 1) } else { None }) && !lower_word(ca.get(i + 1)) {
                return true;
            }
        }
    }
    false
}

/// (positive, negative) order of a name pair: P / + / DP first.
fn polarity(a: &str, b: &str) -> bool {
    let (ca, cb): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    if let Some(i) = (0..ca.len().min(cb.len())).find(|&i| ca[i] != cb[i]) {
        return matches!(ca[i], 'P' | 'p' | '+');
    }
    true
}

fn shares_layer(m: &Model, a: PadId, b: PadId) -> bool {
    let la = &m.footprints[a.fp].pads[a.pad].layers;
    let lb = &m.footprints[b.fp].pads[b.pad].layers;
    la.iter().any(|l| l.ends_with(".Cu") && lb.contains(l))
}

/// Principal axis (unit vector) of a point set (covariance eigenvector; x axis for a degenerate set).
fn principal_axis(pts: &[P]) -> P {
    let n = pts.len().max(1) as f64;
    let (mx, my) = (pts.iter().map(|p| p.0).sum::<f64>() / n, pts.iter().map(|p| p.1).sum::<f64>() / n);
    let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
    for p in pts {
        sxx += (p.0 - mx) * (p.0 - mx);
        syy += (p.1 - my) * (p.1 - my);
        sxy += (p.0 - mx) * (p.1 - my);
    }
    let th = 0.5 * (2.0 * sxy).atan2(sxx - syy);
    if sxx + syy < 1e-12 {
        return (1.0, 0.0);
    }
    (th.cos(), th.sin())
}

/// Longest subsequence of `v` that is strictly increasing (O(n^2), n is small). Returns indices into `v`.
fn lis(v: &[usize]) -> Vec<usize> {
    let n = v.len();
    if n == 0 {
        return vec![];
    }
    let mut len = vec![1usize; n];
    let mut prev = vec![usize::MAX; n];
    for i in 0..n {
        for j in 0..i {
            if v[j] < v[i] && len[j] + 1 > len[i] {
                len[i] = len[j] + 1;
                prev[i] = j;
            }
        }
    }
    let mut best = 0;
    for i in 0..n {
        if len[i] > len[best] {
            best = i;
        }
    }
    let mut out = vec![best];
    while prev[*out.last().unwrap()] != usize::MAX {
        out.push(prev[*out.last().unwrap()]);
    }
    out.reverse();
    out
}

pub fn detect(m: &Model, rules: &crate::rules::Rules, p: &StructParams) -> Structure {
    let kinds = derive::net_kinds(m);
    let signal: BTreeSet<String> = kinds.iter().filter(|(_, k)| **k == derive::NetKind::Signal).map(|(n, _)| n.clone()).collect();
    // net -> footprint -> pads
    let mut at: BTreeMap<String, BTreeMap<usize, Vec<usize>>> = BTreeMap::new();
    for (fi, f) in m.footprints.iter().enumerate() {
        for (pi, pd) in f.pads.iter().enumerate() {
            if !pd.net.is_empty() && signal.contains(&pd.net) && pd.layers.iter().any(|l| l.ends_with(".Cu")) {
                at.entry(pd.net.clone()).or_default().entry(fi).or_default().push(pi);
            }
        }
    }
    let one = |n: &str, fp: usize| -> Option<PadId> {
        let v = at.get(n)?.get(&fp)?;
        (v.len() == 1).then(|| PadId { fp, pad: v[0] })
    };
    // nearest-neighbour distance per pad
    let mut nn: Vec<Vec<f64>> = vec![];
    for f in &m.footprints {
        let mut v = vec![f64::INFINITY; f.pads.len()];
        for i in 0..f.pads.len() {
            for j in 0..f.pads.len() {
                if i != j {
                    let d = dist((f.pads[i].x, f.pads[i].y), (f.pads[j].x, f.pads[j].y));
                    if d > 1e-6 && d < v[i] {
                        v[i] = d;
                    }
                }
            }
        }
        nn.push(v);
    }
    let adjacent = |a: PadId, b: PadId| -> bool {
        if a.fp != b.fp || a.pad == b.pad || !shares_layer(m, a, b) {
            return false;
        }
        let d = dist(pad_xy(m, a), pad_xy(m, b));
        d > 1e-6 && d <= 1.15 * nn[a.fp][a.pad].max(nn[b.fp][b.pad])
    };

    // ---- pair candidates
    let mut cands: BTreeMap<(String, String), (usize, usize)> = BTreeMap::new();
    for (fa, f) in m.footprints.iter().enumerate() {
        for i in 0..f.pads.len() {
            for j in (i + 1)..f.pads.len() {
                let (n1, n2) = (&f.pads[i].net, &f.pads[j].net);
                if n1 == n2 || !signal.contains(n1) || !signal.contains(n2) {
                    continue;
                }
                let (a1, a2) = (PadId { fp: fa, pad: i }, PadId { fp: fa, pad: j });
                if one(n1, fa).is_none() || one(n2, fa).is_none() || !adjacent(a1, a2) {
                    continue;
                }
                let f1: BTreeSet<usize> = at[n1].keys().cloned().collect();
                for &fb in at[n2].keys() {
                    if fb <= fa || !f1.contains(&fb) {
                        continue;
                    }
                    if let (Some(b1), Some(b2)) = (one(n1, fb), one(n2, fb)) {
                        if adjacent(b1, b2) {
                            let key = if n1 < n2 { (n1.clone(), n2.clone()) } else { (n2.clone(), n1.clone()) };
                            cands.entry(key).or_insert((fa, fb));
                        }
                    }
                }
            }
        }
    }
    let mut partners: BTreeMap<&str, usize> = BTreeMap::new();
    for (a, b) in cands.keys() {
        *partners.entry(a.as_str()).or_default() += 1;
        *partners.entry(b.as_str()).or_default() += 1;
    }
    let majority_class = {
        let mut c: BTreeMap<&str, usize> = BTreeMap::new();
        for n in &signal {
            *c.entry(m.nets.get(n).map(|x| x.class.as_str()).unwrap_or("Default")).or_default() += 1;
        }
        c.into_iter().max_by_key(|(k, v)| (*v, std::cmp::Reverse(k.to_string()))).map(|(k, _)| k.to_string()).unwrap_or_default()
    };
    // a class is evidence only when every signal net in it has a pair candidate inside the class (a class made for
    // pairs, not a byte lane or an address group that happens to have its own dp settings)
    let class_of = |n: &str| m.nets.get(n).map(|x| x.class.clone()).unwrap_or_default();
    let mut class_ok: BTreeMap<String, bool> = BTreeMap::new();
    for n in &signal {
        class_ok.entry(class_of(n)).or_insert(true);
    }
    let mut has_partner: BTreeSet<&str> = BTreeSet::new();
    for (a, b) in cands.keys() {
        if class_of(a) == class_of(b) {
            has_partner.insert(a.as_str());
            has_partner.insert(b.as_str());
        }
    }
    for n in &signal {
        if !has_partner.contains(n.as_str()) {
            class_ok.insert(class_of(n), false);
        }
    }
    let mut scored: Vec<(i32, (String, String), (usize, usize), Vec<&'static str>)> = vec![];
    for ((a, b), fps) in &cands {
        let mut ev = vec![];
        if names_pair(a, b) {
            ev.push("name");
        }
        let ca = m.nets.get(a).map(|x| x.class.clone()).unwrap_or_default();
        let cb = m.nets.get(b).map(|x| x.class.clone()).unwrap_or_default();
        if ca == cb && ca != majority_class && class_ok.get(&ca).copied().unwrap_or(false) && m.netclasses.get(&ca).map(|c| c.dp_gap.is_some()).unwrap_or(false) {
            ev.push("class");
        }
        // geometry alone (two adjacent pins running together, `iso`) is not enough: on the train boards it paired
        // address / data bits, regulator feedback and supply pins (see the module doc)
        if ev.is_empty() {
            continue;
        }
        if partners[a.as_str()] == 1 && partners[b.as_str()] == 1 {
            ev.push("iso");
        }
        let s = if ev.contains(&"name") { 0 } else { 1 };
        scored.push((s, (a.clone(), b.clone()), *fps, ev));
    }
    scored.sort();
    let mut used: BTreeSet<String> = BTreeSet::new();
    let mut pairs = vec![];
    for (_, (a, b), (fa, fb), ev) in scored {
        if used.contains(&a) || used.contains(&b) {
            continue;
        }
        // polarity by name when it says so (P / + / DP first), else name order
        let (pn, nn_) = match crate::route::diffpair::detect(&[a.clone(), b.clone()]).first() {
            Some((x, y)) => (x.clone(), y.clone()),
            None if a.ends_with("DM") => (b.clone(), a.clone()),
            None if !polarity(&a, &b) => (b.clone(), a.clone()),
            None => (a.clone(), b.clone()),
        };
        let cls = m.nets.get(&pn).map(|x| x.class.clone()).unwrap_or_else(|| "Default".into());
        let nc = m.netclasses.get(&cls);
        let w = nc.and_then(|c| c.dp_width).unwrap_or_else(|| rules.width(&pn)).max(rules.setup.get("min_track").copied().unwrap_or(0.0));
        let clr = rules.clr(&pn, &nn_);
        let gap = nc.and_then(|c| c.dp_gap).unwrap_or(clr).max(clr);
        pairs.push(Pair {
            a: [one(&pn, fa).unwrap(), one(&nn_, fa).unwrap()],
            b: [one(&pn, fb).unwrap(), one(&nn_, fb).unwrap()],
            p: pn,
            n: nn_,
            w,
            gap,
            evidence: ev,
        });
        used.insert(a);
        used.insert(b);
    }

    // ---- chains
    let multi: Vec<bool> = m.footprints.iter().map(|f| f.pads.len() >= CHAIN_MIN_PADS).collect();
    let mut by_set: BTreeMap<Vec<usize>, Vec<String>> = BTreeMap::new();
    for (n, fps) in &at {
        if used.contains(n) {
            continue;
        }
        let big: Vec<usize> = fps.keys().cloned().filter(|&f| multi[f]).collect();
        if big.len() >= p.min_chain_fps && big.iter().all(|f| fps[f].len() == 1) {
            by_set.entry(big).or_default().push(n.clone());
        }
    }
    let mut chains = vec![];
    let mut in_chain: BTreeSet<String> = BTreeSet::new();
    for (set, nets) in by_set {
        if nets.len() < p.min_chain_nets {
            continue;
        }
        let order = chain_order(m, &set);
        let pads: Vec<Vec<PadId>> = nets.iter().map(|n| order.iter().map(|&f| one(n, f).unwrap()).collect()).collect();
        in_chain.extend(nets.iter().cloned());
        chains.push(Chain { nets, fps: order, pads });
    }
    // ---- buses
    let mut by_fp: BTreeMap<(usize, usize), Vec<String>> = BTreeMap::new();
    for (n, fps) in &at {
        if used.contains(n) || in_chain.contains(n) {
            continue;
        }
        let ones: Vec<usize> = fps.iter().filter(|(_, v)| v.len() == 1).map(|(f, _)| *f).collect();
        for i in 0..ones.len() {
            for j in (i + 1)..ones.len() {
                by_fp.entry((ones[i], ones[j])).or_default().push(n.clone());
            }
        }
    }
    // pad field bbox / pitch per footprint (peripheral test)
    let ring = |id: PadId| -> bool {
        let f = &m.footprints[id.fp];
        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for pd in &f.pads {
            x0 = x0.min(pd.x);
            y0 = y0.min(pd.y);
            x1 = x1.max(pd.x);
            y1 = y1.max(pd.y);
        }
        let pitch = nn[id.fp][id.pad];
        let (x, y) = pad_xy(m, id);
        let e = if pitch.is_finite() { pitch * 1.05 } else { f64::INFINITY };
        x - x0 <= e || x1 - x <= e || y - y0 <= e || y1 - y <= e
    };
    let mut buses = vec![];
    let mut in_bus: BTreeSet<String> = BTreeSet::new();
    // larger groups first, then footprint order
    let mut groups: Vec<((usize, usize), Vec<String>)> = by_fp.into_iter().filter(|(_, v)| v.len() >= p.min_bus).collect();
    groups.sort_by(|x, y| y.1.len().cmp(&x.1.len()).then(x.0.cmp(&y.0)));
    for ((fa, fb), nets) in groups {
        let nets: Vec<String> = nets.into_iter().filter(|n| !in_bus.contains(n)).collect();
        if nets.len() < p.min_bus {
            continue;
        }
        let pa: Vec<P> = nets.iter().map(|n| pad_xy(m, one(n, fa).unwrap())).collect();
        let pb: Vec<P> = nets.iter().map(|n| pad_xy(m, one(n, fb).unwrap())).collect();
        let (ua, ub) = (principal_axis(&pa), principal_axis(&pb));
        let proj = |q: P, u: P| q.0 * u.0 + q.1 * u.1;
        let mut ia: Vec<usize> = (0..nets.len()).collect();
        ia.sort_by(|&i, &j| proj(pa[i], ua).partial_cmp(&proj(pa[j], ua)).unwrap().then(i.cmp(&j)));
        let mut rank_b = vec![0usize; nets.len()];
        let mut ib: Vec<usize> = (0..nets.len()).collect();
        ib.sort_by(|&i, &j| proj(pb[i], ub).partial_cmp(&proj(pb[j], ub)).unwrap().then(i.cmp(&j)));
        for (r, &i) in ib.iter().enumerate() {
            rank_b[i] = r;
        }
        let seq: Vec<usize> = ia.iter().map(|&i| rank_b[i]).collect();
        let inc = lis(&seq);
        let rev: Vec<usize> = seq.iter().map(|&r| nets.len() - 1 - r).collect();
        let dec = lis(&rev);
        let pick = if dec.len() > inc.len() { dec } else { inc };
        if pick.len() < p.min_bus {
            continue;
        }
        let members: Vec<usize> = pick.iter().map(|&k| ia[k]).collect();
        let mut planar = true;
        for x in 0..members.len() {
            for y in (x + 1)..members.len() {
                let (i, j) = (members[x], members[y]);
                if segs_cross(pa[i], pb[i], pa[j], pb[j]) {
                    planar = false;
                }
            }
        }
        let a: Vec<PadId> = members.iter().map(|&i| one(&nets[i], fa).unwrap()).collect();
        let b: Vec<PadId> = members.iter().map(|&i| one(&nets[i], fb).unwrap()).collect();
        let peripheral = a.iter().chain(b.iter()).all(|&id| ring(id));
        let names: Vec<String> = members.iter().map(|&i| nets[i].clone()).collect();
        in_bus.extend(names.iter().cloned());
        buses.push(Bus { nets: names, a, b, planar, peripheral });
    }

    Structure { pairs, buses, chains, pair_candidates: cands.len() }
}

/// Shortest open path over the footprints of `set` starting at the one with the most pads.
fn chain_order(m: &Model, set: &[usize]) -> Vec<usize> {
    let c = |f: usize| (m.footprints[f].x, m.footprints[f].y);
    let start = *set.iter().max_by_key(|&&f| (m.footprints[f].pads.len(), std::cmp::Reverse(f))).unwrap();
    let rest: Vec<usize> = set.iter().cloned().filter(|&f| f != start).collect();
    let len = |ord: &[usize]| -> f64 {
        let mut s = dist(c(start), c(ord[0]));
        for w in ord.windows(2) {
            s += dist(c(w[0]), c(w[1]));
        }
        s
    };
    if rest.len() <= 6 {
        // all permutations (Heap's algorithm), first strictly shorter wins: deterministic
        let mut best = rest.clone();
        let mut bl = len(&best);
        let mut a = rest.clone();
        let n = a.len();
        let mut cnt = vec![0usize; n];
        let mut i = 0;
        while i < n {
            if cnt[i] < i {
                if i % 2 == 0 {
                    a.swap(0, i);
                } else {
                    a.swap(cnt[i], i);
                }
                let l = len(&a);
                if l < bl - 1e-9 {
                    bl = l;
                    best = a.clone();
                }
                cnt[i] += 1;
                i = 0;
            } else {
                cnt[i] = 0;
                i += 1;
            }
        }
        let mut out = vec![start];
        out.extend(best);
        return out;
    }
    let mut out = vec![start];
    let mut left = rest;
    while !left.is_empty() {
        let cur = c(*out.last().unwrap());
        let (k, _) = left.iter().enumerate().fold((0, f64::INFINITY), |acc, (k, &f)| {
            let d = dist(cur, c(f));
            if d < acc.1 {
                (k, d)
            } else {
                acc
            }
        });
        out.push(left.remove(k));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lis_and_axis() {
        assert_eq!(lis(&[0, 1, 2, 3]), vec![0, 1, 2, 3]);
        assert_eq!(lis(&[3, 2, 1, 0]).len(), 1);
        assert_eq!(lis(&[0, 2, 1, 3]).len(), 3);
        let u = principal_axis(&[(0.0, 0.0), (0.0, 1.0), (0.0, 2.0)]);
        assert!(u.0.abs() < 1e-9 && (u.1.abs() - 1.0).abs() < 1e-9);
    }

    #[test]
    fn names() {
        assert!(names_pair("USB_DP", "USB_DM"));
        assert!(names_pair("X_N", "X_P"));
        assert!(!names_pair("SDA", "SCL"));
    }
}
